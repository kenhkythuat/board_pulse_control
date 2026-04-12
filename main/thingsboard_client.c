#include "thingsboard_client.h"

#include <string.h>
#include "mqtt_client.h"
#include "esp_log.h"
#include "esp_event.h"
#include "board_identity.h"

static const char *TAG = "tb_client";
static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static bool s_mqtt_connected = false;

// Topic telemetry mặc định
static char s_telemetry_topic[BOARD_TOPIC_MAX_LEN] = {0};

// lưu callback app đăng ký
static thingsboard_message_cb_t s_message_cb = NULL;

// nếu muốn auto subscribe lại sau reconnect thì lưu topic ở đây
#define MAX_SUB_TOPIC_LEN 128
static char s_sub_topic[MAX_SUB_TOPIC_LEN] = {0};
static int s_sub_qos = 1;

void thingsboard_client_configure_telemetry_topic(void)
{
    int written = board_topic_build(s_telemetry_topic, sizeof(s_telemetry_topic), "telemetry");
    if (written < 0 || written >= (int)sizeof(s_telemetry_topic)) {
        ESP_LOGE(TAG, "Telemetry topic build failed");
        s_telemetry_topic[0] = '\0';
        return;
    }

    ESP_LOGI(TAG, "Telemetry topic=%s", s_telemetry_topic);
}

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

            // auto subscribe lại sau reconnect nếu đã có topic
            if (s_sub_topic[0] != '\0') {
                int msg_id = esp_mqtt_client_subscribe(s_mqtt_client, s_sub_topic, s_sub_qos);
                ESP_LOGI(TAG, "Re-subscribed topic=%s msg_id=%d", s_sub_topic, msg_id);
            }
            break;

        case MQTT_EVENT_DISCONNECTED:
            s_mqtt_connected = false;
            ESP_LOGW(TAG, "MQTT disconnected");
            break;

        case MQTT_EVENT_SUBSCRIBED:
            ESP_LOGI(TAG, "MQTT subscribed, msg_id=%d", event->msg_id);
            break;

        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT published, msg_id=%d", event->msg_id);
            break;

        case MQTT_EVENT_DATA:
            ESP_LOGI(TAG, "MQTT data received, topic_len=%d data_len=%d",
                     event->topic_len, event->data_len);

            if (s_message_cb != NULL && event->topic != NULL && event->data != NULL) {
                char topic_buf[128] = {0};
                int copy_len = event->topic_len;

                if (copy_len >= (int)sizeof(topic_buf)) {
                    copy_len = sizeof(topic_buf) - 1;
                }

                memcpy(topic_buf, event->topic, copy_len);
                topic_buf[copy_len] = '\0';

                s_message_cb(topic_buf, event->data, event->data_len);
            }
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

    if (s_telemetry_topic[0] == '\0') {
        ESP_LOGE(TAG, "Telemetry topic is empty");
        return -1;
    }

    int msg_id = esp_mqtt_client_publish(
        s_mqtt_client,
        s_telemetry_topic,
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

int thingsboard_client_publish(const char *topic,
                               const char *payload,
                               int qos,
                               int retain)
{
    if (s_mqtt_client == NULL) {
        ESP_LOGE(TAG, "MQTT client is NULL");
        return -1;
    }

    if (!s_mqtt_connected) {
        ESP_LOGW(TAG, "MQTT not connected, skip publish topic=%s", topic ? topic : "NULL");
        return -1;
    }

    if (topic == NULL || payload == NULL) {
        ESP_LOGE(TAG, "Invalid publish args");
        return -1;
    }

    int msg_id = esp_mqtt_client_publish(
        s_mqtt_client,
        topic,
        payload,
        0,
        qos,
        retain
    );

    if (msg_id < 0) {
        ESP_LOGE(TAG, "Failed to publish topic=%s", topic);
    } else {
        ESP_LOGI(TAG, "Published topic=%s payload=%s", topic, payload);
    }

    return msg_id;
}

int thingsboard_client_subscribe(const char *topic, int qos)
{
    if (s_mqtt_client == NULL) {
        ESP_LOGE(TAG, "MQTT client is NULL");
        return -1;
    }

    if (topic == NULL) {
        ESP_LOGE(TAG, "Subscribe topic is NULL");
        return -1;
    }

    // lưu lại để reconnect auto subscribe lại
    memset(s_sub_topic, 0, sizeof(s_sub_topic));
    strncpy(s_sub_topic, topic, sizeof(s_sub_topic) - 1);
    s_sub_qos = qos;

    if (!s_mqtt_connected) {
        ESP_LOGW(TAG, "MQTT not connected yet, subscribe will be done after connect");
        return 0;
    }

    int msg_id = esp_mqtt_client_subscribe(s_mqtt_client, topic, qos);
    if (msg_id < 0) {
        ESP_LOGE(TAG, "Failed to subscribe topic=%s", topic);
    } else {
        ESP_LOGI(TAG, "Subscribe requested topic=%s msg_id=%d", topic, msg_id);
    }

    return msg_id;
}

void thingsboard_client_set_message_callback(thingsboard_message_cb_t cb)
{
    s_message_cb = cb;
}