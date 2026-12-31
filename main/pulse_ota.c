#include "pulse_ota.h"

#include <inttypes.h>
#include <string.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "espnow_link.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#define OTA_BASE "https://raw.githubusercontent.com/kenhkythuat/board_pulse_control/port/esp32c3/OTA"
#define OTA_MANIFEST_URL OTA_BASE "/version.json"
#define OTA_FIRMWARE_URL OTA_BASE "/file.bin"
#define OTA_NVS "pulse_ota"
#define OTA_HTTP_TIMEOUT_MS 10000

static const char *TAG = "pulse_ota";

typedef struct {
    char body[1024];
    size_t used;
    bool overflow;
} manifest_body_t;

typedef struct {
    char version[sizeof(((esp_app_desc_t *)0)->version)];
    int size;
} manifest_t;

typedef struct {
    uint32_t token;
    uint32_t target_offset;
    uint8_t result;
    char version[sizeof(((esp_app_desc_t *)0)->version)];
} ota_record_t;

static esp_err_t save_record(const ota_record_t *record)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(OTA_NVS, NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(nvs, "request_v1", record, sizeof(*record));
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}

static esp_err_t on_manifest_data(esp_http_client_event_t *event)
{
    if (event->event_id == HTTP_EVENT_ON_DATA && event->data_len > 0) {
        manifest_body_t *buffer = event->user_data;
        if ((size_t)event->data_len >= sizeof(buffer->body) - buffer->used) {
            buffer->overflow = true;
            return ESP_FAIL;
        }
        memcpy(buffer->body + buffer->used, event->data, event->data_len);
        buffer->used += event->data_len;
    }
    return ESP_OK;
}

static esp_err_t fetch_manifest(manifest_t *manifest, size_t slot_size)
{
    manifest_body_t response = {0};
    const esp_http_client_config_t config = {
        .url = OTA_MANIFEST_URL,
        .event_handler = on_manifest_data,
        .user_data = &response,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .disable_auto_redirect = true,
        .timeout_ms = OTA_HTTP_TIMEOUT_MS,
    };
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == NULL) return ESP_ERR_NO_MEM;
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK || status != 200 || response.overflow) {
        ESP_LOGW(TAG, "Manifest HTTP %d: %s", status, esp_err_to_name(err));
        return err == ESP_OK ? ESP_ERR_INVALID_RESPONSE : err;
    }

    cJSON *json = cJSON_ParseWithLengthOpts(response.body, response.used + 1, NULL, true);
    const cJSON *version = cJSON_GetObjectItemCaseSensitive(json, "version");
    const cJSON *url = cJSON_GetObjectItemCaseSensitive(json, "firmware_url");
    const cJSON *size = cJSON_GetObjectItemCaseSensitive(json, "size");
    bool valid = cJSON_IsObject(json) && cJSON_IsString(version) && version->valuestring &&
                 strlen(version->valuestring) < sizeof(manifest->version) &&
                 cJSON_IsString(url) && url->valuestring &&
                 strcmp(url->valuestring, OTA_FIRMWARE_URL) == 0 &&
                 cJSON_IsNumber(size) && size->valueint > 0 &&
                 size->valuedouble == size->valueint && (size_t)size->valueint <= slot_size;
    if (valid) {
        strlcpy(manifest->version, version->valuestring, sizeof(manifest->version));
        manifest->size = size->valueint;
    }
    cJSON_Delete(json);
    return valid ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

static bool parse_version(const char *text, uint32_t parts[4])
{
    for (unsigned i = 0; i < 4; ++i) {
        if (*text < '0' || *text > '9') return false;
        do {
            uint32_t digit = *text++ - '0';
            if (parts[i] > (UINT32_MAX - digit) / 10U) return false;
            parts[i] = parts[i] * 10U + digit;
        } while (*text >= '0' && *text <= '9');
        if (*text == '\0') return i > 0;
        if (*text++ != '.') return false;
    }
    return false;
}

static bool deadline_passed(int64_t deadline)
{
    return esp_timer_get_time() >= deadline;
}

uint8_t pulse_ota_run(uint32_t token, bool (*idle)(void))
{
    const esp_app_desc_t *running = esp_app_get_description();
    const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
    if (target == NULL) return PULSE_OTA_IMAGE_ERROR;
    manifest_t manifest = {0};
    esp_err_t err = fetch_manifest(&manifest, target->size);
    uint32_t current[4] = {0}, remote[4] = {0};
    if (err != ESP_OK || !parse_version(running->version, current) ||
        !parse_version(manifest.version, remote)) {
        return PULSE_OTA_MANIFEST_ERROR;
    }
    ESP_LOGI(TAG, "Current=%s remote=%s", running->version, manifest.version);
    bool newer = false;
    for (unsigned i = 0; i < 4; ++i) {
        if (remote[i] != current[i]) {
            newer = remote[i] > current[i];
            break;
        }
    }
    if (!newer) return PULSE_OTA_NO_NEW;
    if (!idle()) return PULSE_OTA_BUSY;

    const esp_http_client_config_t http = {
        .url = OTA_FIRMWARE_URL,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .disable_auto_redirect = true,
        .timeout_ms = OTA_HTTP_TIMEOUT_MS,
    };
    const esp_https_ota_config_t config = {.http_config = &http};
    esp_https_ota_handle_t ota = NULL;
    int64_t deadline = esp_timer_get_time() + INT64_C(90000000);
    err = esp_https_ota_begin(&config, &ota);
    if (err != ESP_OK) goto failed;
    int image_size = esp_https_ota_get_image_size(ota);
    if (image_size > 0 && image_size != manifest.size) {
        err = ESP_ERR_INVALID_SIZE;
        goto failed;
    }
    esp_app_desc_t image;
    err = esp_https_ota_get_img_desc(ota, &image);
    if (err != ESP_OK) goto failed;
    if (strncmp(image.project_name, running->project_name, sizeof(image.project_name)) != 0 ||
        strncmp(image.version, manifest.version, sizeof(image.version)) != 0) {
        err = ESP_ERR_INVALID_VERSION;
        goto failed;
    }
    do {
        if (!idle()) {
            esp_https_ota_abort(ota);
            return PULSE_OTA_BUSY;
        }
        if (deadline_passed(deadline)) {
            err = ESP_ERR_TIMEOUT;
            goto failed;
        }
        err = esp_https_ota_perform(ota);
    } while (err == ESP_ERR_HTTPS_OTA_IN_PROGRESS);
    if (err != ESP_OK) goto failed;
    if (!esp_https_ota_is_complete_data_received(ota) ||
        esp_https_ota_get_image_len_read(ota) != manifest.size) {
        err = ESP_ERR_INVALID_SIZE;
        goto failed;
    }
    if (!idle()) {
        esp_https_ota_abort(ota);
        return PULSE_OTA_BUSY;
    }
    ota_record_t pending = {
        .token = token, .target_offset = target->address, .result = PULSE_OTA_PENDING,
    };
    strlcpy(pending.version, manifest.version, sizeof(pending.version));
    err = save_record(&pending);
    if (err != ESP_OK) goto failed;
    err = esp_https_ota_finish(ota);
    ota = NULL;
    if (err != ESP_OK) {
        ota_record_t failure = pending;
        failure.result = PULSE_OTA_IMAGE_ERROR;
        (void)save_record(&failure);
        goto failed;
    }
    ESP_LOGI(TAG, "Installed %s in %s; waiting for idle before restart",
             manifest.version, target->label);
    while (!idle()) vTaskDelay(pdMS_TO_TICKS(50));
    esp_restart();
    return PULSE_OTA_BOOT_ERROR;

failed:
    if (ota != NULL) esp_https_ota_abort(ota);
    ESP_LOGE(TAG, "OTA image failed: %s", esp_err_to_name(err));
    return PULSE_OTA_IMAGE_ERROR;
}

uint32_t pulse_ota_check_boot(bool self_test_ok)
{
    ota_record_t record = {0};
    nvs_handle_t nvs;
    if (nvs_open(OTA_NVS, NVS_READONLY, &nvs) == ESP_OK) {
        size_t size = sizeof(record);
        if (nvs_get_blob(nvs, "request_v1", &record, &size) != ESP_OK ||
            size != sizeof(record)) record.token = 0;
        nvs_close(nvs);
    }

    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running && esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        if (!self_test_ok || esp_ota_mark_app_valid_cancel_rollback() != ESP_OK) {
            ESP_LOGE(TAG, "OTA boot self-test failed; rolling back");
            (void)esp_ota_mark_app_invalid_rollback_and_reboot();
            self_test_ok = false;
        }
    }
    if (record.token == 0 || (record.token & ~PULSE_OTA_TOKEN_MASK) != 0) return 0;
    if (record.result == PULSE_OTA_PENDING) {
        if (!running || running->address != record.target_offset ||
            strncmp(esp_app_get_description()->version, record.version, sizeof(record.version)) != 0) {
            record.result = PULSE_OTA_ROLLBACK;
        } else {
            record.result = self_test_ok ? PULSE_OTA_DONE : PULSE_OTA_BOOT_ERROR;
        }
        esp_err_t err = save_record(&record);
        ESP_LOGI(TAG, "OTA boot token=%" PRIu32 " result=%u version=%s (%s)",
                 record.token, (unsigned)record.result, esp_app_get_description()->version,
                 esp_err_to_name(err));
    }
    return record.token | ((uint32_t)record.result << 24);
}
