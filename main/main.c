#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "esp_err.h"

#include "driver/gpio.h"

// =====================================================
// ================== USER CONFIG =======================
// =====================================================

// ---------- Encoder input ----------
#define ENC_A               GPIO_NUM_32
#define ENC_B               GPIO_NUM_33

// ---------- Quadrature output ----------
#define OUT_A               GPIO_NUM_22
#define OUT_B               GPIO_NUM_23

// ---------- Status LED ----------
#define LED_GPIO            GPIO_NUM_2

// ---------- ESPNOW ----------
#define ESPNOW_CHANNEL      1
#define MY_NODE_ID          1

// ---------- Volume / Scale ----------
#define ML_PER_PULSE        5       // 1 pulse input = 5 ml
#define SCALE_FACTOR        100
#define SCALE_BASE          100

// ---------- Timeout session ----------
#define TIMEOUT_MS          5000

// =====================================================
// ================== LOG TAG ===========================
// =====================================================
static const char *TAG = "ENC_ESPNOW_SLAVE";

// =====================================================
// ================== GLOBALS ===========================
// =====================================================
static QueueHandle_t enc_queue = NULL;
static QueueHandle_t s_rx_queue = NULL;

static volatile TickType_t last_pulse_tick = 0;
static int total_ml = 0;

// =====================================================
// ================== ESPNOW TYPES ======================
// =====================================================
typedef enum {
    PKT_TYPE_CMD = 1,
    PKT_TYPE_ACK = 2
} packet_type_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;          // PKT_TYPE_CMD
    uint16_t msg_id;
    uint8_t  node_id;
    uint8_t  value;
    uint32_t timestamp_ms;
} espnow_cmd_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;          // PKT_TYPE_ACK
    uint16_t msg_id;
    uint8_t  node_id;
    uint8_t  status;        // 1 = OK
    uint32_t timestamp_ms;
} espnow_ack_packet_t;

typedef struct {
    uint8_t src_mac[6];
    espnow_cmd_packet_t pkt;
} rx_event_t;

// =====================================================
// ================== ENCODER TYPES =====================
// =====================================================
typedef struct {
    int dir;
} enc_event_t;

// =====================================================
// ================== QUADRATURE ========================
// =====================================================
static uint8_t quad_state = 0;

static const uint8_t quad_table[4][2] = {
    {0, 0},
    {1, 0},
    {1, 1},
    {0, 1}
};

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

// =====================================================
// ================== LED ===============================
// =====================================================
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
// ================== ENCODER ISR =======================
// =====================================================
static int last_A = 0;
static int last_B = 0;

void IRAM_ATTR encoder_isr(void *arg)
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
// ================== GPIO INIT =========================
// =====================================================
static void gpio_init_all(void)
{
    // Encoder inputs
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE
    };
    ESP_ERROR_CHECK(gpio_config(&in));

    // Quadrature outputs
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << OUT_A) | (1ULL << OUT_B),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&out));

    // init output state
    gpio_set_level(OUT_A, quad_table[quad_state][0]);
    gpio_set_level(OUT_B, quad_table[quad_state][1]);

    last_A = gpio_get_level(ENC_A);
    last_B = gpio_get_level(ENC_B);

    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_A, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_B, encoder_isr, NULL));
}

// =====================================================
// ================== ESPNOW ============================
// =====================================================
static void wifi_init_for_espnow(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
}

static esp_err_t ensure_peer_exists(const uint8_t *mac)
{
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
    }

    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
    peer.channel = ESPNOW_CHANNEL;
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
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "ACK sent: msg_id=%u node_id=%u", ack.msg_id, ack.node_id);
    } else {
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
}

// =====================================================
// ================== APP ACTION ========================
// =====================================================
// Bạn sửa chỗ này theo nhu cầu thực tế nếu muốn ESPNOW
// điều khiển reset volume, đổi scale, bật mode...
static void handle_mode_command(uint8_t value)
{
    switch (value) {
        case 1:
            ESP_LOGI(TAG, "=> Execute MODE 1 for node %d", MY_NODE_ID);
            blink_led_once(100);
            break;

        case 2:
            ESP_LOGI(TAG, "=> Execute MODE 2 for node %d", MY_NODE_ID);
            blink_led_once(100);
            break;

        default:
            ESP_LOGW(TAG, "Unknown value=%u", value);
            break;
    }
}

// =====================================================
// ================== TASK: ESPNOW RX ===================
// =====================================================
static void rx_task(void *arg)
{
    rx_event_t evt;

    while (1) {
        if (xQueueReceive(s_rx_queue, &evt, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG,
                     "RX from %02X:%02X:%02X:%02X:%02X:%02X | msg_id=%u node_id=%u value=%u ts=%" PRIu32,
                     evt.src_mac[0], evt.src_mac[1], evt.src_mac[2],
                     evt.src_mac[3], evt.src_mac[4], evt.src_mac[5],
                     evt.pkt.msg_id, evt.pkt.node_id, evt.pkt.value, evt.pkt.timestamp_ms);

            if (evt.pkt.node_id != MY_NODE_ID) {
                ESP_LOGI(TAG, "Ignore packet: my node=%d, packet node=%d",
                         MY_NODE_ID, evt.pkt.node_id);
                continue;
            }

            handle_mode_command(evt.pkt.value);
            send_ack_to_master(evt.src_mac, evt.pkt.msg_id, MY_NODE_ID);
        }
    }
}

// =====================================================
// ================== TASK: ENCODER =====================
// =====================================================
static void encoder_task(void *arg)
{
    enc_event_t evt;

    int acc = 0;
    int in_count = 0;
    int out_count = 0;

    last_pulse_tick = xTaskGetTickCount();

    while (1) {
        if (xQueueReceive(enc_queue, &evt, pdMS_TO_TICKS(50)) == pdTRUE) {
            last_pulse_tick = xTaskGetTickCount();

            in_count += evt.dir;
            total_ml += evt.dir * ML_PER_PULSE;

            acc += evt.dir * SCALE_FACTOR;

            if (acc >= SCALE_BASE) {
                quad_step(1);
                acc -= SCALE_BASE;
                out_count++;
            } else if (acc <= -SCALE_BASE) {
                quad_step(-1);
                acc += SCALE_BASE;
                out_count--;
            }

            printf("IN: %d | OUT: %d | Volume: %.3f L\r\n",
                   in_count,
                   out_count,
                   total_ml / 1000.0f);
        }

        // timeout session
        if ((xTaskGetTickCount() - last_pulse_tick) > pdMS_TO_TICKS(TIMEOUT_MS)) {
            if (in_count != 0 || out_count != 0 || total_ml != 0 || acc != 0) {
                printf("=== NEW SESSION (timeout %d ms) ===\r\n", TIMEOUT_MS);

                in_count = 0;
                out_count = 0;
                total_ml = 0;
                acc = 0;
            }

            // tránh lặp reset liên tục
            last_pulse_tick = xTaskGetTickCount();
        }
    }
}

// =====================================================
// ================== MAIN ==============================
// =====================================================
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    enc_queue = xQueueCreate(100, sizeof(enc_event_t));
    s_rx_queue = xQueueCreate(10, sizeof(rx_event_t));

    if (enc_queue == NULL || s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queues");
        return;
    }

    gpio_init_all();
    led_init();

    wifi_init_for_espnow();
    espnow_init_slave();

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, mac));
    ESP_LOGI(TAG, "Slave node=%d MAC=%02X:%02X:%02X:%02X:%02X:%02X",
             MY_NODE_ID, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    xTaskCreate(encoder_task, "encoder_task", 4096, NULL, 6, NULL);
    xTaskCreate(rx_task, "rx_task", 4096, NULL, 4, NULL);
}