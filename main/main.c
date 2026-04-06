#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_log.h"

#include "wifi_manager.h"
#include "thingsboard_client.h"

static const char *TAG = "main_app";

// =========================
// WiFi config
// =========================
#define WIFI_SSID "Technical IOT"
#define WIFI_PASSWORD "123456789"

// =========================
// TBMQ config theo mẫu bạn đưa
// =========================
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

static void send_data_task(void *pvParameters)
{
    int temperature = 25;
    int humidity = 60;

    while (1)
    {
        if (wifi_manager_is_connected() && thingsboard_client_is_connected())
        {
            char payload[128];

            int pulse_raw = 12560;
            int pulse_multiplier = 10;
            int pulse_total = pulse_raw * pulse_multiplier;
            const char *device_status = "ok";

            // timestamp giả (hardcode)
            long ts = 1730970000;

            snprintf(payload, sizeof(payload),
                     "{\"ts\":%ld,\"data\":{\"pulse_raw\":%d,\"pulse_multiplier\":%d,\"pulse_total\":%d,\"device_status\":\"%s\"}}",
                     ts,
                     pulse_raw,
                     pulse_multiplier,
                     pulse_total,
                     device_status);

            thingsboard_client_send_telemetry(payload);

            temperature++;
            humidity++;

            if (temperature > 35)
                temperature = 25;
            if (humidity > 80)
                humidity = 60;
        }
        else
        {
            ESP_LOGW(TAG, "WiFi or MQTT not connected yet");
        }

        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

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

    // 1. Kết nối WiFi
    wifi_manager_init_sta(WIFI_SSID, WIFI_PASSWORD);
    wifi_manager_wait_connected();

    // 2. Kết nối TBMQ qua MQTT username/password/client_id
    thingsboard_client_init(
        s_cfg.mqtt_uri,
        s_cfg.mqtt_user,
        s_cfg.mqtt_pass,
        s_cfg.mqtt_client_id);

    // 3. Task gửi dữ liệu định kỳ
    xTaskCreate(send_data_task, "send_data_task", 4096, NULL, 5, NULL);
}