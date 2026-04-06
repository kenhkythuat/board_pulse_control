#include "thingsboard_client.h"

#include <string.h>
#include "mqtt_client.h"
#include "esp_log.h"
#include "esp_event.h"

static const char *TAG = "tb_client";
static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static bool s_mqtt_connected = false;

// Topic telemetry, bạn có thể đổi nếu hệ thống TBMQ của bạn yêu cầu topic khác
static const char *TB_TELEMETRY_TOPIC = "tbmq/gw_pulse_001/node_001/telemetry";

static void mqtt_event_handler(void *handler_args,
                               esp_event_base_t base,
                               int32_t event_id,
                               void *event_data)
{
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_mqtt_connected = true;
            ESP_LOGI(TAG, "MQTT connected");
            break;

        case MQTT_EVENT_DISCONNECTED:
            s_mqtt_connected = false;
            ESP_LOGW(TAG, "MQTT disconnected");
            break;

        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT published, msg_id=%d", event->msg_id);
            break;

        case MQTT_EVENT_ERROR:
            s_mqtt_connected = false;
            ESP_LOGE(TAG, "MQTT event error");
            break;

        default:
            break;
    }
}

void thingsboard_client_init(const char *broker_uri,
                             const char *username,
                             const char *password,
                             const char *client_id)
{
    esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = broker_uri,
        .credentials.username = username,
        .credentials.authentication.password = password,
        .credentials.client_id = client_id,
        .session.keepalive = 60,
        .network.disable_auto_reconnect = false,
    };

    s_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    if (s_mqtt_client == NULL) {
        ESP_LOGE(TAG, "Failed to init MQTT client");
        return;
    }

    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        s_mqtt_client,
        ESP_EVENT_ANY_ID,
        mqtt_event_handler,
        NULL));

    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt_client));

    ESP_LOGI(TAG, "MQTT start requested");
}

bool thingsboard_client_is_connected(void)
{
    return s_mqtt_connected;
}

int thingsboard_client_send_telemetry(const char *json_payload)
{
    if (s_mqtt_client == NULL) {
        ESP_LOGE(TAG, "MQTT client is NULL");
        return -1;
    }

    if (!s_mqtt_connected) {
        ESP_LOGW(TAG, "MQTT not connected, skip publish");
        return -1;
    }

    int msg_id = esp_mqtt_client_publish(
        s_mqtt_client,
        TB_TELEMETRY_TOPIC,
        json_payload,
        0,
        1,
        0
    );

    if (msg_id < 0) {
        ESP_LOGE(TAG, "Failed to publish telemetry");
    } else {
        ESP_LOGI(TAG, "Telemetry published: %s", json_payload);
    }

    return msg_id;
}