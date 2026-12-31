#include "wifi_manager.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "lwip/sockets.h"
#include "nvs.h"

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define WIFI_PORTAL_SAVED_BIT BIT2
#define WIFI_MAX_RETRY 10
#define PAIRED_PORTAL_TIMEOUT_MS 300000U
#define PAIRED_WIFI_TRIAL_MS 20000U
#define PAIRED_AP_SSID "ESP32-Pulse-Setup"
#define PAIRED_AP_PASSWORD "PulseSetup"

#define WIFI_CFG_NAMESPACE "wifi_cfg"
#define WIFI_CFG_KEY_SSID "ssid"
#define WIFI_CFG_KEY_PASS "pass"
#define WIFI_CFG_KEY_PORTAL "portal"
#define WIFI_CFG_KEY_CREDENTIALS "credentials"

typedef struct {
    char ssid[33];
    char password[65];
} stored_credentials_t;

#define CONFIG_PORTAL_AP_SSID "ESP32-WIFI-CONFIG"
#define CONFIG_PORTAL_AP_PASS ""
#define CONFIG_PORTAL_CHANNEL 1
#define CONFIG_PORTAL_MAX_CONN 4

static const char *TAG = "wifi_manager";

static EventGroupHandle_t s_wifi_event_group;
static httpd_handle_t s_http_server = NULL;
static int s_retry_num = 0;
static bool s_wifi_connected = false;
static bool s_portal_mode = false;
static bool s_netif_ready = false;
static bool s_event_loop_ready = false;
static bool s_wifi_driver_ready = false;
static esp_netif_t *s_sta_netif = NULL;
static esp_netif_t *s_ap_netif = NULL;
static bool s_paired_portal;
static TickType_t s_paired_started;

static void ensure_stack_ready(void);
static bool load_saved_credentials(char *ssid, size_t ssid_size, char *password, size_t password_size);
static esp_err_t save_credentials(const char *ssid, const char *password);
static bool read_portal_boot_flag(void);
static esp_err_t set_portal_boot_flag(bool enabled);
static esp_err_t stop_http_server(void);
static esp_err_t start_http_server(void);
static esp_err_t wifi_event_handler_register_once(void);
static esp_err_t stop_wifi_if_needed(void);
static esp_err_t send_config_page(httpd_req_t *req);
static bool extract_query_value(const char *query, const char *key, char *out, size_t out_size);

static void wifi_event_handler(void *arg,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    if (__atomic_load_n(&s_paired_portal, __ATOMIC_ACQUIRE)) {
        if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP &&
                   ((ip_event_got_ip_t *)event_data)->esp_netif == s_sta_netif) {
            xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        }
        return;
    }
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START)
    {
        ESP_LOGI(TAG, "WiFi started, connecting...");
        esp_wifi_connect();
    }
    else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        s_wifi_connected = false;

        if (s_portal_mode)
        {
            return;
        }

        const wifi_event_sta_disconnected_t *event = event_data;
        if (event != NULL)
        {
            ESP_LOGW(TAG, "STA disconnected | ssid='%.*s' bssid=%02X:%02X:%02X:%02X:%02X:%02X reason=%u rssi=%d",
                     (int)event->ssid_len, (const char *)event->ssid,
                     event->bssid[0], event->bssid[1], event->bssid[2],
                     event->bssid[3], event->bssid[4], event->bssid[5],
                     (unsigned)event->reason, (int)event->rssi);
        }

        if (s_retry_num < WIFI_MAX_RETRY)
        {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGW(TAG, "Retry connecting to AP... (%d/%d)", s_retry_num, WIFI_MAX_RETRY);
        }
        else
        {
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
            ESP_LOGE(TAG, "Connect to AP failed");
        }
    }
    else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
        s_wifi_connected = true;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void ensure_stack_ready(void)
{
    if (!s_netif_ready)
    {
        ESP_ERROR_CHECK(esp_netif_init());
        s_netif_ready = true;
    }

    if (!s_event_loop_ready)
    {
        esp_err_t err = esp_event_loop_create_default();
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        {
            ESP_ERROR_CHECK(err);
        }
        s_event_loop_ready = true;
    }

    if (s_sta_netif == NULL)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
    }

    if (s_ap_netif == NULL)
    {
        s_ap_netif = esp_netif_create_default_wifi_ap();
    }

    if (s_wifi_event_group == NULL)
    {
        s_wifi_event_group = xEventGroupCreate();
    }

    if (!s_wifi_driver_ready)
    {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));
        ESP_ERROR_CHECK(wifi_event_handler_register_once());
        s_wifi_driver_ready = true;
    }
}

static esp_err_t wifi_event_handler_register_once(void)
{
    static bool registered = false;
    if (registered)
    {
        return ESP_OK;
    }

    esp_err_t err = esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    if (err != ESP_OK) return err;
    err = esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
    if (err != ESP_OK) {
        (void)esp_event_handler_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler);
        return err;
    }
    registered = true;
    return ESP_OK;
}

void wifi_manager_init(void)
{
    ensure_stack_ready();
}

static bool load_saved_credentials(char *ssid, size_t ssid_size, char *password, size_t password_size)
{
    if (ssid == NULL || password == NULL || ssid_size == 0 || password_size == 0)
    {
        return false;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_CFG_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK)
    {
        return false;
    }

    size_t ssid_len = ssid_size;
    size_t pass_len = password_size;
    stored_credentials_t record;
    size_t size = sizeof(record);
    err = nvs_get_blob(handle, WIFI_CFG_KEY_CREDENTIALS, &record, &size);
    if (err == ESP_OK && size == sizeof(record) && record.ssid[0] &&
        memchr(record.ssid, 0, sizeof(record.ssid)) &&
        memchr(record.password, 0, sizeof(record.password))) {
        bool fits = strlcpy(ssid, record.ssid, ssid_size) < ssid_size &&
                    strlcpy(password, record.password, password_size) < password_size;
        nvs_close(handle);
        return fits;
    }

    err = nvs_get_str(handle, WIFI_CFG_KEY_SSID, ssid, &ssid_len);
    if (err != ESP_OK || ssid[0] == '\0')
    {
        nvs_close(handle);
        return false;
    }

    err = nvs_get_str(handle, WIFI_CFG_KEY_PASS, password, &pass_len);
    if (err == ESP_ERR_NVS_NOT_FOUND)
    {
        password[0] = '\0';
        err = ESP_OK;
    }

    nvs_close(handle);
    return err == ESP_OK;
}

static esp_err_t save_credentials(const char *ssid, const char *password)
{
    if (ssid == NULL || ssid[0] == '\0' || password == NULL)
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        return err;
    }

    stored_credentials_t record = {0};
    if (strlcpy(record.ssid, ssid, sizeof(record.ssid)) >= sizeof(record.ssid) ||
        strlcpy(record.password, password, sizeof(record.password)) >= sizeof(record.password)) {
        nvs_close(handle);
        return ESP_ERR_INVALID_SIZE;
    }
    err = nvs_set_blob(handle, WIFI_CFG_KEY_CREDENTIALS, &record, sizeof(record));
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}

static bool read_portal_boot_flag(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_CFG_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK)
    {
        return false;
    }

    uint8_t value = 0;
    err = nvs_get_u8(handle, WIFI_CFG_KEY_PORTAL, &value);
    nvs_close(handle);
    return err == ESP_OK && value == 1;
}

static esp_err_t set_portal_boot_flag(bool enabled)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(WIFI_CFG_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        return err;
    }

    err = nvs_set_u8(handle, WIFI_CFG_KEY_PORTAL, enabled ? 1 : 0);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

void wifi_manager_prepare_boot_info(const char *default_ssid,
                                    const char *default_password,
                                    wifi_manager_boot_info_t *boot_info)
{
    if (boot_info == NULL)
    {
        return;
    }

    memset(boot_info, 0, sizeof(*boot_info));

    if (load_saved_credentials(boot_info->ssid, sizeof(boot_info->ssid),
                               boot_info->password, sizeof(boot_info->password)))
    {
        boot_info->credentials_saved = true;
    }
    else
    {
        if (default_ssid != NULL)
        {
            strlcpy(boot_info->ssid, default_ssid, sizeof(boot_info->ssid));
        }
        if (default_password != NULL)
        {
            strlcpy(boot_info->password, default_password, sizeof(boot_info->password));
        }
    }

    ESP_LOGI(TAG, "WiFi config source=%s | SSID='%s'",
             boot_info->credentials_saved ? "saved" : "default", boot_info->ssid);

    boot_info->portal_mode = read_portal_boot_flag() || boot_info->ssid[0] == '\0';
    boot_info->started = boot_info->ssid[0] != '\0';

    if (boot_info->portal_mode)
    {
        ESP_ERROR_CHECK(set_portal_boot_flag(false));
    }
}

bool wifi_manager_has_saved_credentials(void)
{
    char ssid[33] = {0};
    char password[65] = {0};
    return load_saved_credentials(ssid, sizeof(ssid), password, sizeof(password));
}

bool wifi_manager_request_config_portal_on_next_boot(void)
{
    return set_portal_boot_flag(true) == ESP_OK;
}

bool wifi_manager_check_hold_low_ms(gpio_num_t gpio_num, uint32_t hold_ms)
{
    if (gpio_get_level(gpio_num) != 0)
    {
        return false;
    }

    const TickType_t poll_delay = pdMS_TO_TICKS(50);
    const TickType_t required_ticks = pdMS_TO_TICKS(hold_ms);
    TickType_t held_ticks = 0;

    while (held_ticks < required_ticks)
    {
        vTaskDelay(poll_delay);
        if (gpio_get_level(gpio_num) != 0)
        {
            return false;
        }
        held_ticks += poll_delay;
    }

    return true;
}

void wifi_manager_start_sta(const char *ssid, const char *password)
{
    ensure_stack_ready();
    s_portal_mode = false;
    s_wifi_connected = false;
    s_retry_num = 0;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);

    ESP_ERROR_CHECK(stop_http_server());
    ESP_ERROR_CHECK(stop_wifi_if_needed());

    wifi_config_t wifi_config = {0};
    strlcpy((char *)wifi_config.sta.ssid, ssid, sizeof(wifi_config.sta.ssid));
    strlcpy((char *)wifi_config.sta.password, password, sizeof(wifi_config.sta.password));

    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "wifi_start_sta finished for SSID '%s'", ssid);
}

static esp_err_t send_config_page(httpd_req_t *req)
{
    static const char response[] =
        "<!DOCTYPE html>"
        "<html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>ESP32 WiFi Config</title>"
        "<style>"
        "body{font-family:Arial,sans-serif;background:#f4f7fb;margin:0;padding:24px;color:#1b2430;}"
        ".card{max-width:420px;margin:0 auto;background:#fff;padding:24px;border-radius:16px;box-shadow:0 10px 30px rgba(0,0,0,.08);}"
        "h1{margin-top:0;font-size:24px;}label{display:block;margin:14px 0 6px;font-weight:600;}"
        "input{width:100%;padding:12px;border:1px solid #c8d1dc;border-radius:10px;box-sizing:border-box;}"
        "button{margin-top:18px;width:100%;padding:12px;border:none;border-radius:10px;background:#0b6bcb;color:#fff;font-size:16px;font-weight:700;}"
        "p{line-height:1.5;color:#51606f;}"
        "</style></head><body><div class='card'>"
        "<h1>Cau hinh WiFi</h1>"
        "<p>Ket noi dien thoai vao WiFi ESP32, sau do nhap SSID va mat khau mang can dung.</p>"
        "<form method='post' action='/save'>"
        "<label for='ssid'>WiFi SSID</label><input id='ssid' name='ssid' maxlength='32' required>"
        "<label for='password'>WiFi Password</label><input id='password' name='password' type='password' maxlength='64'>"
        "<button type='submit'>Kiem tra va luu</button>"
        "</form></div></body></html>";

    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);
}

static bool request_targets_setup_ap(httpd_req_t *req)
{
    struct sockaddr_storage local = {0};
    socklen_t len = sizeof(local);
    esp_netif_ip_info_t ip;
    if (esp_netif_get_ip_info(s_ap_netif, &ip) != ESP_OK || ip.ip.addr == 0 ||
        getsockname(httpd_req_to_sockfd(req), (struct sockaddr *)&local, &len) != 0) {
        return false;
    }
    if (local.ss_family == AF_INET && len >= sizeof(struct sockaddr_in)) {
        const struct sockaddr_in *addr = (const struct sockaddr_in *)&local;
        return addr->sin_addr.s_addr == ip.ip.addr;
    }
#if CONFIG_LWIP_IPV6
    /* ESP-IDF HTTPD uses a dual-stack listener when IPv6 is enabled. */
    if (local.ss_family == AF_INET6 && len >= sizeof(struct sockaddr_in6)) {
        static const uint8_t mapped_prefix[12] = { [10] = 0xff, [11] = 0xff };
        const struct sockaddr_in6 *addr = (const struct sockaddr_in6 *)&local;
        const uint8_t *raw = (const uint8_t *)&addr->sin6_addr;
        return memcmp(raw, mapped_prefix, sizeof(mapped_prefix)) == 0 &&
               memcmp(raw + sizeof(mapped_prefix), &ip.ip.addr, sizeof(ip.ip.addr)) == 0;
    }
#endif
    return false;
}

static esp_err_t config_root_get_handler(httpd_req_t *req)
{
    if (__atomic_load_n(&s_paired_portal, __ATOMIC_ACQUIRE) && !request_targets_setup_ap(req)) {
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use setup AP");
    }
    return send_config_page(req);
}

static esp_err_t favicon_get_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    return httpd_resp_send(req, NULL, 0);
}

static int hex_to_int(char c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    c = (char)tolower((unsigned char)c);
    if (c >= 'a' && c <= 'f')
    {
        return 10 + (c - 'a');
    }
    return -1;
}

static void url_decode_inplace(char *text)
{
    char *src = text;
    char *dst = text;

    while (*src != '\0')
    {
        if (*src == '+')
        {
            *dst++ = ' ';
            src++;
        }
        else if (*src == '%' && src[1] != '\0' && src[2] != '\0' &&
                 isxdigit((unsigned char)src[1]) && isxdigit((unsigned char)src[2]))
        {
            int hi = hex_to_int(src[1]);
            int lo = hex_to_int(src[2]);
            *dst++ = (char)((hi << 4) | lo);
            src += 3;
        }
        else
        {
            *dst++ = *src++;
        }
    }

    *dst = '\0';
}

static bool extract_form_value(const char *body, const char *key, char *out, size_t out_size)
{
    if (body == NULL || key == NULL || out == NULL || out_size == 0)
    {
        return false;
    }

    char pattern[24];
    snprintf(pattern, sizeof(pattern), "%s=", key);

    const char *start = strstr(body, pattern);
    if (start == NULL)
    {
        return false;
    }

    start += strlen(pattern);
    const char *end = strchr(start, '&');
    size_t len = (end == NULL) ? strlen(start) : (size_t)(end - start);
    if (len >= out_size)
    {
        len = out_size - 1;
    }

    memcpy(out, start, len);
    out[len] = '\0';
    url_decode_inplace(out);
    return true;
}

static bool extract_query_value(const char *query, const char *key, char *out, size_t out_size)
{
    return extract_form_value(query, key, out, out_size);
}

static bool decode_paired_field(const char *body, const char *key, char *out, size_t capacity)
{
    size_t key_len = strlen(key);
    for (const char *start = body; *start;) {
        const char *end = strchr(start, '&');
        if (end == NULL) end = start + strlen(start);
        if ((size_t)(end - start) > key_len && start[key_len] == '=' &&
            memcmp(start, key, key_len) == 0) {
            size_t len = 0;
            for (const char *p = start + key_len + 1; p < end; ++p) {
                unsigned char value = *p;
                if (value == '%') {
                    if (end - p < 3) return false;
                    int hi = hex_to_int(p[1]), lo = hex_to_int(p[2]);
                    if (hi < 0 || lo < 0) return false;
                    value = (unsigned char)((hi << 4) | lo);
                    p += 2;
                } else if (value == '+') {
                    value = ' ';
                }
                if (value == 0 || len >= capacity - 1U) return false;
                out[len++] = (char)value;
            }
            out[len] = '\0';
            return true;
        }
        start = *end ? end + 1 : end;
    }
    return false;
}

static TickType_t paired_portal_remaining(void)
{
    TickType_t elapsed = xTaskGetTickCount() - s_paired_started;
    TickType_t limit = pdMS_TO_TICKS(PAIRED_PORTAL_TIMEOUT_MS);
    return elapsed < limit ? limit - elapsed : 0;
}

static esp_err_t paired_save_post_handler(httpd_req_t *req)
{
    if (!request_targets_setup_ap(req)) {
        return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "Use setup AP");
    }
    if (req->method != HTTP_POST) {
        return httpd_resp_send_err(req, HTTPD_405_METHOD_NOT_ALLOWED, "Use POST");
    }
    char body[384];
    if (!req->content_len || req->content_len >= sizeof(body)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid form length");
    }
    size_t count = 0;
    while (count < req->content_len && paired_portal_remaining()) {
        int n = httpd_req_recv(req, body + count, req->content_len - count);
        if (n <= 0) break;
        count += (size_t)n;
    }
    if (count != req->content_len || memchr(body, 0, count)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid form");
    }
    body[count] = '\0';
    stored_credentials_t credentials = {0};
    if (!decode_paired_field(body, "ssid", credentials.ssid, sizeof(credentials.ssid)) ||
        !credentials.ssid[0] ||
        !decode_paired_field(body, "password", credentials.password, sizeof(credentials.password))) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid credentials");
    }
    size_t pass_len = strlen(credentials.password);
    if ((pass_len && pass_len < 8) ||
        (pass_len == 64 && strspn(credentials.password, "0123456789abcdefABCDEF") != 64)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid password length or format");
    }
    if (!paired_portal_remaining() || (xEventGroupGetBits(s_wifi_event_group) & WIFI_PORTAL_SAVED_BIT)) {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Session closed");
    }

    wifi_config_t candidate = {0};
    memcpy(candidate.sta.ssid, credentials.ssid, strlen(credentials.ssid));
    memcpy(candidate.sta.password, credentials.password, pass_len);
    candidate.sta.threshold.authmode = pass_len ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    candidate.sta.pmf_cfg.capable = true;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &candidate);
    if (err == ESP_OK) err = esp_wifi_connect();
    EventBits_t bits = 0;
    if (err == ESP_OK) {
        TickType_t budget = paired_portal_remaining();
        TickType_t trial = pdMS_TO_TICKS(PAIRED_WIFI_TRIAL_MS);
        bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                   pdFALSE, pdFALSE, budget < trial ? budget : trial);
    }
    bool verified = (bits & WIFI_CONNECTED_BIT) && !(bits & WIFI_FAIL_BIT) && paired_portal_remaining();
    if (verified) err = save_credentials(credentials.ssid, credentials.password);
    if (esp_wifi_disconnect() == ESP_OK && !(bits & WIFI_FAIL_BIT)) {
        (void)xEventGroupWaitBits(s_wifi_event_group, WIFI_FAIL_BIT, pdFALSE, pdFALSE,
                                  pdMS_TO_TICKS(500));
    }
    if (!verified || err != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, "text/html");
        return httpd_resp_sendstr(req, "Wi-Fi check or save failed. <a href='/'>Try again</a>");
    }
    esp_err_t response = httpd_resp_sendstr(req, "Wi-Fi verified and saved.");
    xEventGroupSetBits(s_wifi_event_group, WIFI_PORTAL_SAVED_BIT);
    return response;
}

static esp_err_t config_save_post_handler(httpd_req_t *req)
{
    if (__atomic_load_n(&s_paired_portal, __ATOMIC_ACQUIRE)) {
        return paired_save_post_handler(req);
    }
    char ssid[33] = {0};
    char password[65] = {0};

    if (req->method == HTTP_GET)
    {
        char query[256] = {0};
        if (httpd_req_get_url_query_len(req) <= 0 ||
            httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
            !extract_query_value(query, "ssid", ssid, sizeof(ssid)))
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ssid");
            return ESP_FAIL;
        }
        extract_query_value(query, "password", password, sizeof(password));
    }
    else
    {
        char body[256] = {0};
        int total_len = req->content_len;
        int received_total = 0;

        if (total_len <= 0 || total_len >= (int)sizeof(body))
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body");
            return ESP_FAIL;
        }

        while (received_total < total_len)
        {
            int received = httpd_req_recv(req, body + received_total, total_len - received_total);
            if (received <= 0)
            {
                httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "read body failed");
                return ESP_FAIL;
            }
            received_total += received;
        }

        body[received_total] = '\0';

        if (!extract_form_value(body, "ssid", ssid, sizeof(ssid)))
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "missing ssid");
            return ESP_FAIL;
        }
        extract_form_value(body, "password", password, sizeof(password));
    }

    if (save_credentials(ssid, password) != ESP_OK)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "save failed");
        return ESP_FAIL;
    }

    static const char response[] =
        "<!DOCTYPE html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width,initial-scale=1'>"
        "<title>Saved</title></head><body>"
        "<h2>Da luu cau hinh WiFi</h2>"
        "<p>ESP32 dang khoi dong lai de ket noi mang moi...</p>"
        "</body></html>";

    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, response, HTTPD_RESP_USE_STRLEN);

    ESP_LOGI(TAG, "Saved WiFi credentials for SSID '%s'", ssid);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();
    return ESP_OK;
}

static esp_err_t start_http_server(void)
{
    if (s_http_server != NULL)
    {
        return ESP_OK;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 8;
    config.stack_size = 8192;

    esp_err_t err = httpd_start(&s_http_server, &config);
    if (err != ESP_OK)
    {
        return err;
    }

    httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = config_root_get_handler,
        .user_ctx = NULL};

    httpd_uri_t save = {
        .uri = "/save",
        .method = HTTP_ANY,
        .handler = config_save_post_handler,
        .user_ctx = NULL};

    httpd_uri_t favicon = {
        .uri = "/favicon.ico",
        .method = HTTP_GET,
        .handler = favicon_get_handler,
        .user_ctx = NULL};

    err = httpd_register_uri_handler(s_http_server, &root);
    if (err == ESP_OK) err = httpd_register_uri_handler(s_http_server, &save);
    if (err == ESP_OK) err = httpd_register_uri_handler(s_http_server, &favicon);
    if (err != ESP_OK) (void)stop_http_server();
    return err;
}

static esp_err_t stop_http_server(void)
{
    if (s_http_server == NULL)
    {
        return ESP_OK;
    }

    esp_err_t err = httpd_stop(s_http_server);
    s_http_server = NULL;
    return err;
}

void wifi_manager_start_config_portal(void)
{
    ensure_stack_ready();
    s_portal_mode = true;
    s_wifi_connected = false;
    s_retry_num = 0;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);

    ESP_ERROR_CHECK(stop_wifi_if_needed());

    wifi_config_t ap_config = {0};
    strlcpy((char *)ap_config.ap.ssid, CONFIG_PORTAL_AP_SSID, sizeof(ap_config.ap.ssid));
    ap_config.ap.ssid_len = strlen(CONFIG_PORTAL_AP_SSID);
    ap_config.ap.channel = CONFIG_PORTAL_CHANNEL;
    ap_config.ap.max_connection = CONFIG_PORTAL_MAX_CONN;
    ap_config.ap.authmode = WIFI_AUTH_OPEN;
    ap_config.ap.pmf_cfg.required = false;

    if (CONFIG_PORTAL_AP_PASS[0] != '\0')
    {
        strlcpy((char *)ap_config.ap.password, CONFIG_PORTAL_AP_PASS, sizeof(ap_config.ap.password));
        ap_config.ap.authmode = WIFI_AUTH_WPA2_PSK;
    }

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(start_http_server());

    esp_netif_ip_info_t ip_info;
    ESP_ERROR_CHECK(esp_netif_get_ip_info(s_ap_netif, &ip_info));
    ESP_LOGI(TAG, "Config portal started | SSID=%s | IP=" IPSTR,
             CONFIG_PORTAL_AP_SSID, IP2STR(&ip_info.ip));
}

esp_err_t wifi_manager_prepare_paired_portal(void)
{
    if (s_wifi_event_group == NULL) s_wifi_event_group = xEventGroupCreate();
    if (s_wifi_event_group == NULL) return ESP_ERR_NO_MEM;
    if (s_sta_netif == NULL) s_sta_netif = esp_netif_create_default_wifi_sta();
    if (s_ap_netif == NULL) s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_sta_netif == NULL || s_ap_netif == NULL) return ESP_ERR_NO_MEM;
    __atomic_store_n(&s_paired_portal, true, __ATOMIC_RELEASE);
    return wifi_event_handler_register_once();
}

esp_err_t wifi_manager_run_paired_portal(void)
{
    if (s_wifi_event_group == NULL || s_ap_netif == NULL || s_sta_netif == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = wifi_event_handler_register_once();
    if (err != ESP_OK) return err;

    uint8_t channel = CONFIG_PORTAL_CHANNEL;
    wifi_second_chan_t secondary = WIFI_SECOND_CHAN_NONE;
    (void)esp_wifi_get_channel(&channel, &secondary);
    wifi_config_t ap = {0};
    memcpy(ap.ap.ssid, PAIRED_AP_SSID, sizeof(PAIRED_AP_SSID) - 1U);
    memcpy(ap.ap.password, PAIRED_AP_PASSWORD, sizeof(PAIRED_AP_PASSWORD));
    ap.ap.ssid_len = sizeof(PAIRED_AP_SSID) - 1U;
    ap.ap.channel = channel;
    ap.ap.max_connection = CONFIG_PORTAL_MAX_CONN;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;

    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT | WIFI_PORTAL_SAVED_BIT);
    s_paired_started = xTaskGetTickCount();
    err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err == ESP_OK) err = esp_wifi_set_config(WIFI_IF_AP, &ap);
    if (err == ESP_OK) err = start_http_server();
    if (err == ESP_OK) {
        esp_netif_ip_info_t ip;
        err = esp_netif_get_ip_info(s_ap_netif, &ip);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Pulse Wi-Fi setup: SSID=%s IP=" IPSTR, PAIRED_AP_SSID, IP2STR(&ip.ip));
            EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_PORTAL_SAVED_BIT,
                                                   pdFALSE, pdFALSE, paired_portal_remaining());
            err = bits & WIFI_PORTAL_SAVED_BIT ? ESP_OK : ESP_ERR_TIMEOUT;
        }
    }

    (void)stop_http_server();
    (void)esp_wifi_disconnect();
    esp_err_t restore = esp_wifi_set_mode(WIFI_MODE_STA);
    if (restore != ESP_OK) err = restore;
    /* Leave the paired event handling active so STA never auto-connects. */
    return err;
}

esp_err_t wifi_manager_connect_paired_saved(void)
{
    if (s_wifi_event_group == NULL ||
        !__atomic_load_n(&s_paired_portal, __ATOMIC_ACQUIRE)) {
        return ESP_ERR_INVALID_STATE;
    }
    wifi_manager_boot_info_t saved = {0};
    if (!load_saved_credentials(saved.ssid, sizeof(saved.ssid),
                                saved.password, sizeof(saved.password))) {
        return ESP_ERR_NOT_FOUND;
    }
    wifi_config_t config = {0};
    memcpy(config.sta.ssid, saved.ssid, strlen(saved.ssid));
    memcpy(config.sta.password, saved.password, strlen(saved.password));
    config.sta.threshold.authmode = saved.password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    config.sta.pmf_cfg.capable = true;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &config);
    if (err == ESP_OK) err = esp_wifi_connect();
    if (err != ESP_OK) return err;
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                          pdFALSE, pdFALSE, pdMS_TO_TICKS(20000));
    if (bits & WIFI_FAIL_BIT) return ESP_FAIL;
    return (bits & WIFI_CONNECTED_BIT) ? ESP_OK : ESP_ERR_TIMEOUT;
}

void wifi_manager_disconnect_paired(void)
{
    if (s_wifi_event_group == NULL) return;
    xEventGroupClearBits(s_wifi_event_group, WIFI_FAIL_BIT);
    if (esp_wifi_disconnect() == ESP_OK) {
        (void)xEventGroupWaitBits(s_wifi_event_group, WIFI_FAIL_BIT,
                                  pdFALSE, pdFALSE, pdMS_TO_TICKS(1500));
    }
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
}

bool wifi_manager_is_config_portal_mode(void)
{
    return s_portal_mode;
}

bool wifi_manager_is_connected(void)
{
    return s_wifi_connected;
}

void wifi_manager_wait_connected(void)
{
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE,
        pdFALSE,
        portMAX_DELAY);

    if (bits & WIFI_CONNECTED_BIT)
    {
        ESP_LOGI(TAG, "Connected to WiFi successfully");
    }
    else if (bits & WIFI_FAIL_BIT)
    {
        ESP_LOGE(TAG, "Failed to connect WiFi");
    }
    else
    {
        ESP_LOGW(TAG, "Unexpected WiFi event");
    }
}

static esp_err_t stop_wifi_if_needed(void)
{
    esp_err_t err = esp_wifi_stop();
    if (err == ESP_OK || err == ESP_ERR_WIFI_NOT_STARTED || err == ESP_ERR_WIFI_MODE)
    {
        return ESP_OK;
    }
    return err;
}
