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

#include "driver/gpio.h"

#define ESPNOW_CHANNEL  1
#define MY_NODE_ID      1
#define LED_GPIO        GPIO_NUM_2

static const char *TAG = "ESPNOW_SLAVE";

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

static QueueHandle_t s_rx_queue = NULL;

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

static void blink_led_once(void)
{
    gpio_set_level(LED_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(LED_GPIO, 0);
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

            if (evt.pkt.value == 1) {
                ESP_LOGI(TAG, "=> Execute MODE 1 for node %d", MY_NODE_ID);
                blink_led_once();
            } else if (evt.pkt.value == 2) {
                ESP_LOGI(TAG, "=> Execute MODE 2 for node %d", MY_NODE_ID);
                blink_led_once();
            } else {
                ESP_LOGW(TAG, "Unknown value=%u", evt.pkt.value);
            }

            send_ack_to_master(evt.src_mac, evt.pkt.msg_id, MY_NODE_ID);
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_rx_queue = xQueueCreate(10, sizeof(rx_event_t));
    if (s_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return;
    }

    wifi_init_for_espnow();
    led_init();
    espnow_init_slave();

    uint8_t mac[6];
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, mac));
    ESP_LOGI(TAG, "Slave node=%d MAC=%02X:%02X:%02X:%02X:%02X:%02X",
             MY_NODE_ID, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    xTaskCreate(rx_task, "rx_task", 4096, NULL, 4, NULL);
}