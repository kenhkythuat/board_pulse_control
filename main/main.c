#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "nvs_flash.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_now.h"
#include "esp_wifi.h"

#include "driver/gpio.h"
#include "soc/gpio_struct.h"

#include "wifi_manager.h"
#include "thingsboard_client.h"

#include <stdlib.h>
#include "cJSON.h"

#define TBMQ_CMD_TOPIC "tbmq/gw_pulse_001/node_001/command"
#define TBMQ_ACK_TOPIC "tbmq/gw_pulse_001/node_001/ack"

static const char *TAG = "main_app";

// =====================================================
// ===================== USER CONFIG ====================
// =====================================================

// WiFi
#define WIFI_SSID "Technical IOT"
#define WIFI_PASSWORD "123456789"

// TBMQ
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

// Encoder input
#define ENC_A GPIO_NUM_32
#define ENC_B GPIO_NUM_33

// Quadrature output
#define OUT_A GPIO_NUM_22
#define OUT_B GPIO_NUM_23

// LED
#define LED_GPIO GPIO_NUM_2

// Scale / volume
#define ML_PER_PULSE 5
#define SCALE_FACTOR_DEFAULT 100
#define SCALE_BASE_DEFAULT 100

static volatile int g_scale_factor = SCALE_FACTOR_DEFAULT;
static volatile int g_scale_base = SCALE_BASE_DEFAULT;
static portMUX_TYPE g_pulse_mux = portMUX_INITIALIZER_UNLOCKED;

// Timing
#define TIMEOUT_MS 5000
#define PULSE_BUSY_GAP_MS 10
#define TELEMETRY_PERIOD_MS 5000

// ESPNOW
#define MY_NODE_ID 1

// Core
#define CORE_NET 0
#define CORE_ENCODER 1

// =====================================================
// ===================== ESPNOW TYPES ===================
// =====================================================

typedef enum
{
    PKT_TYPE_CMD = 1,
    PKT_TYPE_ACK = 2
} packet_type_t;

typedef struct __attribute__((packed))
{
    uint8_t type;
    uint16_t msg_id;
    uint8_t node_id;
    uint8_t value;
    uint32_t timestamp_ms;
} espnow_cmd_packet_t;

typedef struct __attribute__((packed))
{
    uint8_t type;
    uint16_t msg_id;
    uint8_t node_id;
    uint8_t status;
    uint32_t timestamp_ms;
} espnow_ack_packet_t;

typedef struct
{
    uint8_t src_mac[6];
    espnow_cmd_packet_t pkt;
} rx_event_t;

// =====================================================
// ===================== LIVE DATA ======================
// =====================================================

typedef struct
{
    volatile int in_count;  // số bước vào đã nhận
    volatile int out_count; // số bước quadrature đã phát
    volatile int total_ml;  // ml tích lũy
    volatile int acc;       // bộ tích scale
} pulse_live_t;

static pulse_live_t g_pulse = {0};

static QueueHandle_t s_rx_queue = NULL;

static volatile TickType_t g_last_pulse_tick = 0;
static volatile bool g_request_reset_session = false;

// quadrature state
static volatile uint8_t quad_state = 0;

// 00 -> 10 -> 11 -> 01
static const uint8_t quad_table[4][2] = {
    {0, 0},
    {1, 0},
    {1, 1},
    {0, 1}};

// encoder last states
static volatile int last_A = 0;
static volatile int last_B = 0;

// =====================================================
// ===================== FAST GPIO ======================
// =====================================================

static inline int IRAM_ATTR gpio_get_level_fast(gpio_num_t pin)
{
    if (pin < 32)
    {
        return (GPIO.in >> pin) & 0x1;
    }
    else
    {
        return (GPIO.in1.data >> (pin - 32)) & 0x1;
    }
}

static inline void IRAM_ATTR gpio_set_level_fast_out22_23(int a, int b)
{
    uint32_t set_mask = 0;
    uint32_t clr_mask = 0;

    if (a)
        set_mask |= (1U << OUT_A);
    else
        clr_mask |= (1U << OUT_A);
    if (b)
        set_mask |= (1U << OUT_B);
    else
        clr_mask |= (1U << OUT_B);

    GPIO.out_w1ts = set_mask;
    GPIO.out_w1tc = clr_mask;
}

static inline void IRAM_ATTR quad_step_fast(int dir)
{
    if (dir > 0)
    {
        quad_state = (quad_state + 1) & 0x03;
    }
    else
    {
        quad_state = (quad_state + 3) & 0x03;
    }

    gpio_set_level_fast_out22_23(
        quad_table[quad_state][0],
        quad_table[quad_state][1]);
}

// =====================================================
// ===================== HELPERS ========================
// =====================================================

static inline bool encoder_is_busy(void)
{
    TickType_t now = xTaskGetTickCount();
    return (now - g_last_pulse_tick) < pdMS_TO_TICKS(PULSE_BUSY_GAP_MS);
}

static void led_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    gpio_set_level(LED_GPIO, 0);
}

static void blink_led_once(uint32_t on_ms)
{
    gpio_set_level(LED_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(on_ms));
    gpio_set_level(LED_GPIO, 0);
}

static void pulse_reset_all(void)
{
    // tắt ngắt ngắn gọn để reset sạch
    gpio_intr_disable(ENC_A);
    gpio_intr_disable(ENC_B);

    g_pulse.in_count = 0;
    g_pulse.out_count = 0;
    g_pulse.total_ml = 0;
    g_pulse.acc = 0;
    quad_state = 0;

    gpio_set_level_fast_out22_23(
        quad_table[quad_state][0],
        quad_table[quad_state][1]);

    last_A = gpio_get_level_fast(ENC_A);
    last_B = gpio_get_level_fast(ENC_B);
    g_last_pulse_tick = xTaskGetTickCount();

    gpio_intr_enable(ENC_A);
    gpio_intr_enable(ENC_B);
}

static void pulse_scale_set(int factor, int base)
{
    portENTER_CRITICAL(&g_pulse_mux);
    g_scale_factor = factor;
    g_scale_base = base;
    portEXIT_CRITICAL(&g_pulse_mux);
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
        .intr_type = GPIO_INTR_ANYEDGE};
    ESP_ERROR_CHECK(gpio_config(&in));

    gpio_config_t out = {
        .pin_bit_mask = (1ULL << OUT_A) | (1ULL << OUT_B),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&out));

    last_A = gpio_get_level_fast(ENC_A);
    last_B = gpio_get_level_fast(ENC_B);

    gpio_set_level_fast_out22_23(
        quad_table[quad_state][0],
        quad_table[quad_state][1]);

    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
}

// =====================================================
// ===================== HOT ISR PATH ===================
// =====================================================

static void IRAM_ATTR encoder_isr(void *arg)
{
    int A = gpio_get_level_fast(ENC_A);
    int B = gpio_get_level_fast(ENC_B);

    int dir = 0;

    if (A != last_A)
    {
        dir = (A == B) ? 1 : -1;
        last_A = A;
    }
    else if (B != last_B)
    {
        dir = (A != B) ? 1 : -1;
        last_B = B;
    }

    if (dir == 0)
    {
        return;
    }

    g_last_pulse_tick = xTaskGetTickCountFromISR();

    // cập nhật input
    g_pulse.in_count += dir;
    g_pulse.total_ml += dir * ML_PER_PULSE;

    // scale và PHÁT NGAY quadrature output
    int scale_factor;
    int scale_base;
    portENTER_CRITICAL_ISR(&g_pulse_mux);
    scale_factor = g_scale_factor;
    scale_base = g_scale_base;
    portEXIT_CRITICAL_ISR(&g_pulse_mux);


    g_pulse.acc += dir * scale_factor;

    if (g_pulse.acc >= scale_base)
    {
        quad_step_fast(1);
        g_pulse.acc -= scale_base;
        g_pulse.out_count++;
    }
    else if (g_pulse.acc <= -scale_base)
    {
        quad_step_fast(-1);
        g_pulse.acc += scale_base;
        g_pulse.out_count--;
    }
}

// =====================================================
// ====================== ESPNOW ========================
// =====================================================

static esp_err_t ensure_peer_exists(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac))
    {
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
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Add peer for ACK failed: %s", esp_err_to_name(err));
        return;
    }

    espnow_ack_packet_t ack = {
        .type = PKT_TYPE_ACK,
        .msg_id = msg_id,
        .node_id = node_id,
        .status = 1,
        .timestamp_ms = (uint32_t)(esp_timer_get_time() / 1000ULL)};

    err = esp_now_send(master_mac, (const uint8_t *)&ack, sizeof(ack));
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "ACK send failed: %s", esp_err_to_name(err));
    }
}

static void espnow_recv_cb(const esp_now_recv_info_t *recv_info, const uint8_t *data, int data_len)
{
    if (recv_info == NULL || data == NULL || data_len != sizeof(espnow_cmd_packet_t))
    {
        return;
    }

    if (data[0] != PKT_TYPE_CMD)
    {
        return;
    }

    if (s_rx_queue == NULL)
    {
        return;
    }

    rx_event_t evt = {0};
    memcpy(evt.src_mac, recv_info->src_addr, 6);
    memcpy(&evt.pkt, data, sizeof(espnow_cmd_packet_t));

    BaseType_t hp_task_woken = pdFALSE;
    xQueueSendFromISR(s_rx_queue, &evt, &hp_task_woken);
    if (hp_task_woken)
    {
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

    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, mac));
    ESP_ERROR_CHECK(esp_wifi_get_channel(&ch, &second));

    ESP_LOGI(TAG,
             "ESPNOW ready | node=%d | MAC=%02X:%02X:%02X:%02X:%02X:%02X | ch=%u",
             MY_NODE_ID,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ch);
}

// =====================================================
// ==================== COMMAND HANDLE ==================
// =====================================================

static void handle_mode_command(uint8_t value)
{
    switch (value)
    {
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
// =================== CORE 1 TASKS =====================
// =====================================================

static void encoder_maint_task(void *arg)
{
    g_last_pulse_tick = xTaskGetTickCount();

    while (1)
    {
        if (g_request_reset_session)
        {
            pulse_reset_all();
            g_request_reset_session = false;
        }

        if ((xTaskGetTickCount() - g_last_pulse_tick) > pdMS_TO_TICKS(TIMEOUT_MS))
        {
            if (g_pulse.in_count != 0 || g_pulse.out_count != 0 ||
                g_pulse.total_ml != 0 || g_pulse.acc != 0)
            {
                pulse_reset_all();
            }
            else
            {
                g_last_pulse_tick = xTaskGetTickCount();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// =====================================================
// =================== CORE 0 TASKS =====================
// =====================================================

static void rx_task(void *arg)
{
    rx_event_t evt;

    while (1)
    {
        if (xQueueReceive(s_rx_queue, &evt, portMAX_DELAY) == pdTRUE)
        {

            while (encoder_is_busy())
            {
                vTaskDelay(pdMS_TO_TICKS(1));
            }

            if (evt.pkt.node_id != MY_NODE_ID)
            {
                continue;
            }

            handle_mode_command(evt.pkt.value);
            send_ack_to_master(evt.src_mac, evt.pkt.msg_id, MY_NODE_ID);
        }
    }
}

static void send_data_task(void *pvParameters)
{
    while (1)
    {
        if (wifi_manager_is_connected() && thingsboard_client_is_connected())
        {

            // snapshot nhanh, chấp nhận sai số tức thời rất nhỏ nếu đang có cạnh
            int in_count = g_pulse.in_count;
            int out_count = g_pulse.out_count;
            int total_ml = g_pulse.total_ml;

            char payload[256];

            int pulse_raw = in_count;
            int pulse_multiplier = (g_scale_factor * 100) / g_scale_base; // percent
            int pulse_total = total_ml;          // ml
            const char *device_status = "ok";
            long ts = 1730970000;

            snprintf(payload, sizeof(payload),
                     "{\"ts\":%ld,\"data\":{\"pulse_raw\":%d,\"pulse_multiplier\":%d,\"pulse_total\":%d,\"out_count\":%d,\"device_status\":\"%s\"}}",
                     ts,
                     pulse_raw,
                     pulse_multiplier,
                     pulse_total,
                     out_count,
                     device_status);

            thingsboard_client_send_telemetry(payload);
        }
        else
        {
            ESP_LOGW(TAG, "WiFi or MQTT not connected yet");
        }

        vTaskDelay(pdMS_TO_TICKS(TELEMETRY_PERIOD_MS));
    }
}

static void monitor_task(void *arg)
{
    while (1)
    {
        ESP_LOGI(TAG, "Pulse monitor | in=%d out=%d ml=%d acc=%d scale=%d/%d",
                 g_pulse.in_count,
                 g_pulse.out_count,
                 g_pulse.total_ml,
                 g_pulse.acc,
                 g_scale_factor,
                 g_scale_base);

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
static long get_ts_sec(void)
{
    return (long)(esp_timer_get_time() / 1000000ULL);
}

static void publish_ack_ok(const char *ack_to)
{
    char payload[160];
    snprintf(payload, sizeof(payload),
             "{\"ts\":%ld,\"ack_to\":\"%s\",\"result\":\"ok\"}",
             get_ts_sec(), ack_to);

    thingsboard_client_publish(TBMQ_ACK_TOPIC, payload, 1, 0);
}

static void publish_ack_error(const char *ack_to, const char *desc)
{
    char payload[256];
    snprintf(payload, sizeof(payload),
             "{\"ts\":%ld,\"ack_to\":\"%s\",\"result\":\"error\",\"description\":\"%s\"}",
             get_ts_sec(), ack_to, desc);

    thingsboard_client_publish(TBMQ_ACK_TOPIC, payload, 1, 0);
}
static void handle_set_pulse_multiplier_cmd(cJSON *param)
{
    if (param == NULL) {
        publish_ack_error("set_pulse_multiplier", "missing param");
        return;
    }

    cJSON *multiplier = cJSON_GetObjectItem(param, "multiplier");
    if (!cJSON_IsNumber(multiplier)) {
        publish_ack_error("set_pulse_multiplier", "invalid multiplier");
        return;
    }

    int new_multiplier = multiplier->valueint;

    if (new_multiplier <= 0 || new_multiplier > 100000) {
        publish_ack_error("set_pulse_multiplier", "invalid multiplier");
        return;
    }

    // MQTT/web gui sends integer percent, for example 98 means 98/100.
    pulse_scale_set(new_multiplier, 100);

    ESP_LOGI(TAG, "Updated pulse scale = %d/%d", g_scale_factor, g_scale_base);
    publish_ack_ok("set_pulse_multiplier");
}

static void handle_set_pulse_scale_cmd(cJSON *param)
{
    if (param == NULL) {
        publish_ack_error("set_pulse_scale", "missing param");
        return;
    }

    cJSON *factor = cJSON_GetObjectItem(param, "factor");
    cJSON *base = cJSON_GetObjectItem(param, "base");
    cJSON *percent = cJSON_GetObjectItem(param, "percent");

    int new_factor = 0;
    int new_base = 0;

    if (cJSON_IsNumber(factor) && cJSON_IsNumber(base)) {
        new_factor = factor->valueint;
        new_base = base->valueint;
    } else if (cJSON_IsNumber(percent)) {
        new_factor = percent->valueint;
        new_base = 100;
    } else {
        publish_ack_error("set_pulse_scale", "need factor/base or percent");
        return;
    }

    if (new_factor < 0 || new_base <= 0 || new_factor > 100000 || new_base > 100000) {
        publish_ack_error("set_pulse_scale", "invalid scale");
        return;
    }

    pulse_scale_set(new_factor, new_base);

    ESP_LOGI(TAG, "Updated pulse scale = %d/%d", g_scale_factor, g_scale_base);
    publish_ack_ok("set_pulse_scale");
}

static void process_command_message(const char *topic, const char *data, int data_len)
{
    if (topic == NULL || data == NULL || data_len <= 0) {
        return;
    }

    if (strcmp(topic, TBMQ_CMD_TOPIC) != 0) {
        return;
    }

    char *json_buf = calloc(1, data_len + 1);
    if (json_buf == NULL) {
        publish_ack_error("unknown", "no memory");
        return;
    }

    memcpy(json_buf, data, data_len);
    json_buf[data_len] = '\0';

    cJSON *root = cJSON_Parse(json_buf);
    free(json_buf);

    if (root == NULL) {
        publish_ack_error("unknown", "invalid json");
        return;
    }

    cJSON *cmd = cJSON_GetObjectItem(root, "cmd");
    cJSON *param = cJSON_GetObjectItem(root, "param");

    if (!cJSON_IsString(cmd) || cmd->valuestring == NULL) {
        cJSON_Delete(root);
        publish_ack_error("unknown", "missing cmd");
        return;
    }

    if (strcmp(cmd->valuestring, "set_pulse_multiplier") == 0) {
        handle_set_pulse_multiplier_cmd(param);
    } else if (strcmp(cmd->valuestring, "set_pulse_scale") == 0) {
        handle_set_pulse_scale_cmd(param);
    } else {
        publish_ack_error(cmd->valuestring, "unsupported cmd");
    }

    cJSON_Delete(root);
}
static void tbmq_message_callback(const char *topic, const char *data, int data_len)
{
    process_command_message(topic, data, data_len);
}

// =====================================================
// ======================== MAIN ========================
// =====================================================

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_LOGI(TAG, "System start");

    s_rx_queue = xQueueCreate(16, sizeof(rx_event_t));
    if (s_rx_queue == NULL)
    {
        ESP_LOGE(TAG, "Create rx queue failed");
        return;
    }

    gpio_init_all();
    led_init();

    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_A, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_B, encoder_isr, NULL));

    wifi_manager_init_sta(WIFI_SSID, WIFI_PASSWORD);
    wifi_manager_wait_connected();

    espnow_init_slave();

    thingsboard_client_init(
        s_cfg.mqtt_uri,
        s_cfg.mqtt_user,
        s_cfg.mqtt_pass,
        s_cfg.mqtt_client_id);
        thingsboard_client_set_message_callback(tbmq_message_callback);
thingsboard_client_subscribe(TBMQ_CMD_TOPIC, 1);

    xTaskCreatePinnedToCore(encoder_maint_task, "encoder_maint_task", 3072, NULL, 8, NULL, CORE_ENCODER);
    xTaskCreatePinnedToCore(rx_task, "rx_task", 4096, NULL, 4, NULL, CORE_NET);
    xTaskCreatePinnedToCore(send_data_task, "send_data_task", 4096, NULL, 3, NULL, CORE_NET);
    xTaskCreatePinnedToCore(monitor_task, "monitor_task", 3072, NULL, 1, NULL, CORE_NET);
}



