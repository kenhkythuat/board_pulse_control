#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_now.h"
#include "esp_wifi.h"

#include "driver/gpio.h"

#include "wifi_manager.h"
#include "thingsboard_client.h"

static const char *TAG = "main_app";

// =====================================================
// ===================== USER CONFIG ====================
// =====================================================

// ---------------- WiFi ----------------
#define WIFI_SSID       "Technical IOT"
#define WIFI_PASSWORD   "123456789"

// ---------------- TBMQ ----------------
typedef struct
{
    const char *device_id;
    int number_device;

    const char *mqtt_uri;
    const char *mqtt_user;
    const char *mqtt_pass;
    const char *mqtt_client_id;
} gateway_config_t;

static gateway_config_t s_cfg = {
    .device_id = "gw_000001",
    .number_device = 1,

    .mqtt_uri = "mqtt://161.248.146.170:1883",
    .mqtt_user = "thuanphat",
    .mqtt_pass = "",
    .mqtt_client_id = "apm_000001",
};

// ---------------- Encoder IN ----------------
#define ENC_A               GPIO_NUM_32
#define ENC_B               GPIO_NUM_33

// ---------------- Quadrature OUT ----------------
#define OUT_A               GPIO_NUM_22
#define OUT_B               GPIO_NUM_23

// ---------------- LED status ----------------
#define LED_GPIO            GPIO_NUM_2

// ---------------- Volume / Scale ----------------
#define ML_PER_PULSE        5
#define SCALE_FACTOR        100
#define SCALE_BASE          100

// ---------------- ESPNOW ----------------
#define MY_NODE_ID          1

// ---------------- Timing ----------------
#define TIMEOUT_MS              5000
#define PULSE_BUSY_GAP_MS       10
#define TELEMETRY_PERIOD_MS     5000

// ---------------- Core assignment ----------------
#define CORE_NET                0   // ESPNOW + WiFi + MQTT
#define CORE_ENCODER            1   // encoder + quadrature output

// =====================================================
// ==================== GLOBAL DATA =====================
// =====================================================

typedef struct {
    int dir;
} enc_event_t;

typedef enum {
    PKT_TYPE_CMD = 1,
    PKT_TYPE_ACK = 2
} packet_type_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;
    uint16_t msg_id;
    uint8_t  node_id;
    uint8_t  value;
    uint32_t timestamp_ms;
} espnow_cmd_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;
    uint16_t msg_id;
    uint8_t  node_id;
    uint8_t  status;
    uint32_t timestamp_ms;
} espnow_ack_packet_t;

typedef struct {
    uint8_t src_mac[6];
    espnow_cmd_packet_t pkt;
} rx_event_t;

typedef struct {
    int in_count;
    int out_count;
    int total_ml;
    int acc;
} pulse_data_t;

static QueueHandle_t enc_queue = NULL;
static QueueHandle_t s_rx_queue = NULL;
static SemaphoreHandle_t pulse_mutex = NULL;

static volatile TickType_t last_pulse_tick = 0;
static volatile bool g_request_reset_session = false;

static pulse_data_t g_pulse = {0};

// quadrature state
static uint8_t quad_state = 0;
static const uint8_t quad_table[4][2] = {
    {0, 0},
    {1, 0},
    {1, 1},
    {0, 1}
};

// ISR last states
static int last_A = 0;
static int last_B = 0;

// =====================================================
// ===================== HELPERS ========================
// =====================================================

static inline bool encoder_is_busy(void)
{
    TickType_t now = xTaskGetTickCount();
    return (now - last_pulse_tick) < pdMS_TO_TICKS(PULSE_BUSY_GAP_MS);
}

static inline void quad_step(int dir)
{
    if (dir > 0) {
        quad_state = (quad_state + 1) & 0x03;
    } else {
        quad_state = (quad_state + 3) & 0x03;
    }

    gpio_set_level(OUT_A, quad_table[quad_state][0]);
    gpio_set_level(OUT_B, quad_table[quad_state][1]);
}

static void pulse_data_reset_locked(void)
{
    g_pulse.in_count = 0;
    g_pulse.out_count = 0;
    g_pulse.total_ml = 0;
    g_pulse.acc = 0;
}

static void led_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    gpio_set_level(LED_GPIO, 0);
}

static void blink_led_once(uint32_t on_ms)
{
    gpio_set_level(LED_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(on_ms));
    gpio_set_level(LED_GPIO, 0);
}

// =====================================================
// ===================== GPIO INIT ======================
// =====================================================

static void gpio_init_all(void)
{
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    ESP_ERROR_CHECK(gpio_config(&in));

    gpio_config_t out = {
        .pin_bit_mask = (1ULL << OUT_A) | (1ULL << OUT_B),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&out));

    gpio_set_level(OUT_A, quad_table[quad_state][0]);
    gpio_set_level(OUT_B, quad_table[quad_state][1]);

    last_A = gpio_get_level(ENC_A);
    last_B = gpio_get_level(ENC_B);

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
}

// =====================================================
// ===================== ENCODER ISR ====================
// =====================================================

static void IRAM_ATTR encoder_isr(void *arg)
{
    int A = gpio_get_level(ENC_A);
    int B = gpio_get_level(ENC_B);

    int dir = 0;

    if (A != last_A) {
        dir = (A == B) ? 1 : -1;
        last_A = A;
    } else if (B != last_B) {
        dir = (A != B) ? 1 : -1;
        last_B = B;
    }

    if (dir != 0 && enc_queue != NULL) {
        enc_event_t evt = { .dir = dir };
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSendFromISR(enc_queue, &evt, &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken) {
            portYIELD_FROM_ISR();
        }
    }
}

// =====================================================
// ====================== ESPNOW ========================
// =====================================================

static esp_err_t ensure_peer_exists(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
    }

    uint8_t primary_channel = 1;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_channel(&primary_channel, &second);

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
    peer.channel = primary_channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;

    return esp_now_add_peer(&peer);
}

static void send_ack_to_master(const uint8_t *master_mac, uint16_t msg_id, uint8_t node_id)
{
    esp_err_t err = ensure_peer_exists(master_mac);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Add peer for ACK failed: %s", esp_err_to_name(err));
        return;
    }

    espnow_ack_packet_t ack = {
        .type = PKT_TYPE_ACK,
        .msg_id = msg_id,
        .node_id = node_id,
        .status = 1,
        .timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL)
    };

    err = esp_now_send(master_mac, (const uint8_t *)&ack, sizeof(ack));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ACK send failed: %s", esp_err_to_name(err));
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len)
{
    if (recv_info == NULL || data == NULL || data_len != sizeof(espnow_cmd_packet_t)) {
        return;
    }

    if (data[0] != PKT_TYPE_CMD) {
        return;
    }

    if (s_rx_queue == NULL) {
        return;
    }

    rx_event_t evt = {0};
    memcpy(evt.src_mac, recv_info->src_addr, 6);
    memcpy(&evt.pkt, data, sizeof(espnow_cmd_packet_t));

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(s_rx_queue, &evt, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

static void espnow_init_slave(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(espnow_recv_cb));

    uint8_t mac[6];
    uint8_t ch = 1;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    esp_wifi_get_channel(&ch, &second);

    ESP_LOGI(TAG,
             "ESPNOW ready | node=%d | STA MAC=%02X:%02X:%02X:%02X:%02X:%02X | wifi_channel=%u",
             MY_NODE_ID,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ch);
}

// =====================================================
// ================== APP COMMAND HANDLE =================
// =====================================================
// value = 1: mode 1 (chỉ blink)
// value = 2: mode 2 (blink)
// value = 9: reset session pulse
// bạn có thể đổi mapping này theo ý bạn

static void handle_mode_command(uint8_t value)
{
    switch (value) {
        case 1:
            ESP_LOGI(TAG, "ESPNOW CMD => MODE 1");
            blink_led_once(80);
            break;

        case 2:
            ESP_LOGI(TAG, "ESPNOW CMD => MODE 2");
            blink_led_once(80);
            break;

        case 9:
            ESP_LOGI(TAG, "ESPNOW CMD => RESET SESSION");
            g_request_reset_session = true;
            blink_led_once(120);
            break;

        default:
            ESP_LOGW(TAG, "Unknown ESPNOW value=%u", value);
            break;
    }
}

// =====================================================
// ==================== TASK ENCODER ====================
// ==================== CORE 1 ==========================
// =====================================================

static void encoder_task(void *arg)
{
    enc_event_t evt;
    last_pulse_tick = xTaskGetTickCount();

    while (1) {
        if (xQueueReceive(enc_queue, &evt, pdMS_TO_TICKS(20)) == pdTRUE) {
            last_pulse_tick = xTaskGetTickCount();

            if (pulse_mutex && xSemaphoreTake(pulse_mutex, portMAX_DELAY) == pdTRUE) {
                g_pulse.in_count += evt.dir;
                g_pulse.total_ml += evt.dir * ML_PER_PULSE;
                g_pulse.acc += evt.dir * SCALE_FACTOR;

                if (g_pulse.acc >= SCALE_BASE) {
                    quad_step(1);
                    g_pulse.acc -= SCALE_BASE;
                    g_pulse.out_count++;
                } else if (g_pulse.acc <= -SCALE_BASE) {
                    quad_step(-1);
                    g_pulse.acc += SCALE_BASE;
                    g_pulse.out_count--;
                }

                xSemaphoreGive(pulse_mutex);
            }
        }

        // reset session từ lệnh ESPNOW
        if (g_request_reset_session) {
            if (pulse_mutex && xSemaphoreTake(pulse_mutex, portMAX_DELAY) == pdTRUE) {
                pulse_data_reset_locked();
                xSemaphoreGive(pulse_mutex);
            }
            g_request_reset_session = false;
        }

        // timeout session
        if ((xTaskGetTickCount() - last_pulse_tick) > pdMS_TO_TICKS(TIMEOUT_MS)) {
            if (pulse_mutex && xSemaphoreTake(pulse_mutex, portMAX_DELAY) == pdTRUE) {
                if (g_pulse.in_count != 0 || g_pulse.out_count != 0 ||
                    g_pulse.total_ml != 0 || g_pulse.acc != 0) {
                    pulse_data_reset_locked();
                }
                xSemaphoreGive(pulse_mutex);
            }

            last_pulse_tick = xTaskGetTickCount();
        }
    }
}

// =====================================================
// ==================== TASK ESPNOW RX ==================
// ==================== CORE 0 ==========================
// =====================================================

static void rx_task(void *arg)
{
    rx_event_t evt;

    while (1) {
        if (xQueueReceive(s_rx_queue, &evt, portMAX_DELAY) == pdTRUE) {

            // Nhường ưu tiên cho encoder nếu vừa có xung
            while (encoder_is_busy()) {
                vTaskDelay(pdMS_TO_TICKS(1));
            }

            if (evt.pkt.node_id != MY_NODE_ID) {
                continue;
            }

            handle_mode_command(evt.pkt.value);
            send_ack_to_master(evt.src_mac, evt.pkt.msg_id, MY_NODE_ID);
        }
    }
}

// =====================================================
// ==================== TASK TELEMETRY ==================
// ==================== CORE 0 ==========================
// =====================================================

static void send_data_task(void *pvParameters)
{
    while (1) {
        if (wifi_manager_is_connected() && thingsboard_client_is_connected()) {

            pulse_data_t snapshot = {0};

            if (pulse_mutex && xSemaphoreTake(pulse_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                snapshot = g_pulse;
                xSemaphoreGive(pulse_mutex);
            }

            char payload[256];

            int pulse_raw = snapshot.in_count;
            int pulse_multiplier = ML_PER_PULSE;   // hiện đang tính theo ml/pulse
            int pulse_total = snapshot.total_ml;   // ml
            const char *device_status = "ok";

            // giữ theo mẫu bạn đang dùng
            long ts = 1730970000;

            snprintf(payload, sizeof(payload),
                     "{\"ts\":%ld,"
                     "\"data\":{"
                     "\"pulse_raw\":%d,"
                     "\"pulse_multiplier\":%d,"
                     "\"pulse_total\":%d,"
                     "\"out_count\":%d,"
                     "\"device_status\":\"%s\""
                     "}}",
                     ts,
                     pulse_raw,
                     pulse_multiplier,
                     pulse_total,
                     snapshot.out_count,
                     device_status);

            thingsboard_client_send_telemetry(payload);

        } else {
            ESP_LOGW(TAG, "WiFi or MQTT not connected yet");
        }

        vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

// =====================================================
// ==================== OPTIONAL MONITOR ================
// ==================== CORE 0 ==========================
// =====================================================
// Chỉ log chậm, không log từng xung
static void monitor_task(void *arg)
{
    while (1) {
        pulse_data_t snapshot = {0};

        if (pulse_mutex && xSemaphoreTake(pulse_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            snapshot = g_pulse;
            xSemaphoreGive(pulse_mutex);
        }

        ESP_LOGI(TAG,
                 "Pulse monitor | in=%d out=%d total_ml=%d",
                 snapshot.in_count,
                 snapshot.out_count,
                 snapshot.total_ml);

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

// =====================================================
// ======================== MAIN ========================
// =====================================================

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "System start");

    enc_queue = xQueueCreate(256, sizeof(enc_event_t));
    s_rx_queue = xQueueCreate(16, sizeof(rx_event_t));
    pulse_mutex = xSemaphoreCreateMutex();

    if (enc_queue == NULL || s_rx_queue == NULL || pulse_mutex == NULL) {
        ESP_LOGE(TAG, "Create queue/mutex failed");
        return;
    }

    gpio_init_all();
    led_init();

    // Gắn ISR sau khi queue đã sẵn sàng
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_A, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_B, encoder_isr, NULL));

    // 1) Kết nối WiFi
    wifi_manager_init_sta(WIFI_SSID, WIFI_PASSWORD);
    wifi_manager_wait_connected();

    // 2) ESPNOW dùng chung interface STA đã connect WiFi
    espnow_init_slave();

    // 3) Kết nối TBMQ
    thingsboard_client_init(
        s_cfg.mqtt_uri,
        s_cfg.mqtt_user,
        s_cfg.mqtt_pass,
        s_cfg.mqtt_client_id);

    // 4) Task chia core rõ ràng
    xTaskCreatePinnedToCore(encoder_task, "encoder_task", 4096, NULL, 10, NULL, CORE_ENCODER);
    xTaskCreatePinnedToCore(rx_task, "rx_task", 4096, NULL, 4, NULL, CORE_NET);
    xTaskCreatePinnedToCore(send_data_task, "send_data_task", 4096, NULL, 3, NULL, CORE_NET);

    // bật nếu muốn xem log chậm mỗi 5 giây
    xTaskCreatePinnedToCore(monitor_task, "monitor_task", 3072, NULL, 1, NULL, CORE_NET);
}