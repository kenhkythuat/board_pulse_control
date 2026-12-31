#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include <stdbool.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "espnow_link.h"

#include "driver/gpio.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_reg.h"
#include "esp_rom_sys.h"

#include "wifi_manager.h"
#include "pulse_ota.h"
#include "thingsboard_client.h"
#include "board_identity.h"

#include <stdlib.h>
#include "cJSON.h"

static const char *TAG = "main_app";
static char s_tbmq_cmd_topic[BOARD_TOPIC_MAX_LEN] = {0};
static char s_tbmq_ack_topic[BOARD_TOPIC_MAX_LEN] = {0};

// =====================================================
// ===================== USER CONFIG ====================
// =====================================================

// WiFi
#define WIFI_SSID "Technical IOT"
#define WIFI_PASSWORD "123456879"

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
    .device_id = BOARD_DEVICE_ID,
    .number_device = 1,
    .mqtt_uri = "mqtt://161.248.146.170:1883",
    .mqtt_user = "thuanphat",
    .mqtt_pass = "123456789",
    .mqtt_client_id = "node_pulse_003",
};

// Encoder input and quadrature output
#if CONFIG_IDF_TARGET_ESP32C3
#define ENC_A GPIO_NUM_3
#define ENC_B GPIO_NUM_4
#define OUT_A GPIO_NUM_5
#define OUT_B GPIO_NUM_7
#else
#define ENC_A GPIO_NUM_32
#define ENC_B GPIO_NUM_33
#define OUT_A GPIO_NUM_22
#define OUT_B GPIO_NUM_23
#endif
#define ENC_PULL_UP GPIO_PULLUP_ENABLE
#define ENC_PULL_DOWN GPIO_PULLDOWN_DISABLE

// LED
#define LED_GPIO GPIO_NUM_2
#if CONFIG_IDF_TARGET_ESP32C3
#define CONFIG_BUTTON_GPIO GPIO_NUM_9
#else
#define CONFIG_BUTTON_GPIO GPIO_NUM_0
#endif

// Scale / volume
#define ML_PER_PULSE_NUM 25
#define ML_PER_PULSE_DEN 10
#define SCALE_FACTOR_DEFAULT 100
#define SCALE_BASE_DEFAULT 100
#define MODE_COUNT 3
#define MODE_INDEX_MIN 1 
#define MODE_INDEX_MAX MODE_COUNT
#define MODE_1_MULTIPLIER_DEFAULT 0
#define MODE_2_MULTIPLIER_DEFAULT 50
#define MODE_3_MULTIPLIER_DEFAULT 80
#define CURRENT_MODE_DEFAULT 1
#define MODE_1_TIMER_SEC_DEFAULT 0
#define MODE_2_TIMER_SEC_DEFAULT 0
#define MODE_3_TIMER_SEC_DEFAULT 0
#define MODE_3_AUTO_SWITCH_DEFAULT 1
#define SWAP_PLUSE_DEFAULT 1
#define NVS_NAMESPACE "pulse_cfg"
#define NVS_CONFIG_VERSION 7

static volatile int g_scale_factor = SCALE_FACTOR_DEFAULT;
static volatile int g_scale_base = SCALE_BASE_DEFAULT;
static portMUX_TYPE g_pulse_mux = portMUX_INITIALIZER_UNLOCKED;
static int g_mode_multipliers[MODE_COUNT] = {
    MODE_1_MULTIPLIER_DEFAULT,
    MODE_2_MULTIPLIER_DEFAULT,
    MODE_3_MULTIPLIER_DEFAULT};
static int g_mode_timers_sec[MODE_COUNT] = {
    MODE_1_TIMER_SEC_DEFAULT,
    MODE_2_TIMER_SEC_DEFAULT,
    MODE_3_TIMER_SEC_DEFAULT};
static volatile int g_current_mode = CURRENT_MODE_DEFAULT;
static volatile TickType_t g_mode_enter_tick = 0;
static int g_mode3_auto_switch_enabled = MODE_3_AUTO_SWITCH_DEFAULT;
static volatile int g_swap_pluse_enabled = SWAP_PLUSE_DEFAULT;

// Timing
#define TIMEOUT_MS 5000
#define PULSE_BUSY_GAP_MS 10
#define KEEP_ALIVE_PERIOD_MS 60000
#define CONFIG_BUTTON_HOLD_MS 5000
#define PULSE_DEBUG_LOG_PERIOD_MS 1000
#define OUT_STEP_GAP_US 500

// ESPNOW

// Core
#define CORE_NET 0
#if CONFIG_FREERTOS_UNICORE
#define CORE_ENCODER 0
#else
#define CORE_ENCODER 1
#endif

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

typedef struct
{
    int in_count;
    int out_count;
    int total_ml;
} pulse_session_snapshot_t;

static void publish_pulse_session_telemetry(const pulse_session_snapshot_t *snapshot);
static void publish_keep_alive_telemetry(void);
static bool build_runtime_topics(void);
static void config_button_task(void *arg);
static void output_drain_task(void *arg);

static volatile TickType_t g_last_pulse_tick = 0;
static volatile TickType_t g_last_debug_log_tick = 0;
static volatile bool g_request_reset_session = false;
static portMUX_TYPE g_output_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int g_pending_out_steps = 0;
static bool s_output_step_active;
static TaskHandle_t s_output_drain_task_handle = NULL;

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
static volatile uint8_t last_enc_state = 0;

// Preserve the original input direction convention:
// 00 -> 01 -> 11 -> 10 -> 00 is positive.
static const DRAM_ATTR int8_t enc_transition_table[4][4] = {
    {0, 1, -1, 0},
    {-1, 0, 0, 1},
    {1, 0, 0, -1},
    {0, -1, 1, 0}};

// =====================================================
// ===================== FAST GPIO ======================
// =====================================================

static inline int IRAM_ATTR gpio_get_level_fast(gpio_num_t pin)
{
    return gpio_ll_get_level(&GPIO, pin);
}

static inline void IRAM_ATTR gpio_set_level_fast_ab(int a, int b)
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

    REG_WRITE(GPIO_OUT_W1TS_REG, set_mask);
    REG_WRITE(GPIO_OUT_W1TC_REG, clr_mask);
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

    gpio_set_level_fast_ab(
        quad_table[quad_state][0],
        quad_table[quad_state][1]);
}

static inline void IRAM_ATTR queue_output_steps_from_isr(int dir, int steps)
{
    if (steps <= 0)
    {
        return;
    }

    portENTER_CRITICAL_ISR(&g_output_mux);
    g_pending_out_steps += dir * steps;
    portEXIT_CRITICAL_ISR(&g_output_mux);

    if (s_output_drain_task_handle != NULL)
    {
        BaseType_t hp_task_woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_output_drain_task_handle, &hp_task_woken);
        if (hp_task_woken)
        {
            portYIELD_FROM_ISR();
        }
    }
}

// =====================================================
// ===================== HELPERS ========================
// =====================================================

static inline bool encoder_is_busy(void)
{
    TickType_t now = xTaskGetTickCount();
    return (now - g_last_pulse_tick) < pdMS_TO_TICKS(PULSE_BUSY_GAP_MS);
}

static inline int pulse_count_to_ml(int pulse_count)
{
    if (pulse_count >= 0)
    {
        return (pulse_count * ML_PER_PULSE_NUM) / ML_PER_PULSE_DEN;
    }

    return -(((-pulse_count) * ML_PER_PULSE_NUM) / ML_PER_PULSE_DEN);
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

static void config_button_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << CONFIG_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE};
    ESP_ERROR_CHECK(gpio_config(&io_conf));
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

    portENTER_CRITICAL(&g_output_mux);
    g_pending_out_steps = 0;
    quad_state = 0;

    gpio_set_level_fast_ab(
        quad_table[quad_state][0],
        quad_table[quad_state][1]);
    portEXIT_CRITICAL(&g_output_mux);

    last_A = gpio_get_level_fast(ENC_A);
    last_B = gpio_get_level_fast(ENC_B);
    last_enc_state = (last_A << 1) | last_B;
    g_last_pulse_tick = xTaskGetTickCount();
    g_last_debug_log_tick = g_last_pulse_tick;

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

static bool is_valid_mode_index(int mode)
{
    return mode >= MODE_INDEX_MIN && mode <= MODE_INDEX_MAX;
}

static bool is_valid_multiplier_percent(int multiplier)
{
    return multiplier >= 0 && multiplier <= 100;
}

static bool is_valid_mode_timer_sec(int timer_sec)
{
    return timer_sec >= 0 && timer_sec <= 86400;
}

static bool is_valid_switch_mode(int switch_mode)
{
    return switch_mode == 0 || switch_mode == 1;
}

static esp_err_t save_mode_multiplier_to_nvs(int mode, int multiplier)
{
    if (!is_valid_mode_index(mode))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed while saving mode %d multiplier: %s",
                 mode,
                 esp_err_to_name(err));
        return err;
    }

    char key[16];
    snprintf(key, sizeof(key), "mode_%d_mul", mode);
    err = nvs_set_i32(handle, key, multiplier);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS save failed key=%s value=%d: %s",
                 key,
                 multiplier,
                 esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static esp_err_t save_current_mode_to_nvs(int mode)
{
    if (!is_valid_mode_index(mode))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed while saving current mode: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = nvs_set_i32(handle, "current_mode", mode);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS save failed key=current_mode value=%d: %s",
                 mode,
                 esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static esp_err_t save_mode_timer_to_nvs(int mode, int timer_sec)
{
    if (!is_valid_mode_index(mode))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed while saving mode %d timer: %s",
                 mode,
                 esp_err_to_name(err));
        return err;
    }

    char key[20];
    snprintf(key, sizeof(key), "mode_%d_timer", mode);
    err = nvs_set_i32(handle, key, timer_sec);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS save failed key=%s value=%d: %s",
                 key,
                 timer_sec,
                 esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static esp_err_t save_mode3_auto_switch_to_nvs(int enabled)
{
    if (!is_valid_switch_mode(enabled))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed while saving mode 3 auto switch: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = nvs_set_i32(handle, "m3_auto_switch", enabled);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS save failed key=m3_auto_switch value=%d: %s",
                 enabled,
                 esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static esp_err_t save_swap_pluse_to_nvs(int enabled)
{
    if (!is_valid_switch_mode(enabled))
    {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS open failed while saving swap_pluse: %s",
                 esp_err_to_name(err));
        return err;
    }

    err = nvs_set_i32(handle, "swap_pluse", enabled);
    if (err == ESP_OK)
    {
        err = nvs_commit(handle);
    }
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "NVS save failed key=swap_pluse value=%d: %s",
                 enabled,
                 esp_err_to_name(err));
    }
    nvs_close(handle);
    return err;
}

static void apply_mode_scale(int mode)
{
    int multiplier = g_mode_multipliers[mode - 1];
    pulse_scale_set(100 + multiplier, 100);
}

static void load_mode_config_from_nvs(void)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "NVS open failed, using defaults: %s", esp_err_to_name(err));
        apply_mode_scale(g_current_mode);
        return;
    }

    int32_t cfg_version = 0;
    err = nvs_get_i32(handle, "cfg_version", &cfg_version);
    if (err != ESP_OK || cfg_version != NVS_CONFIG_VERSION)
    {
        ESP_LOGW(TAG, "Migrating pulse multiplier config to version %d", NVS_CONFIG_VERSION);

        for (int mode = MODE_INDEX_MIN; mode <= MODE_INDEX_MAX; mode++)
        {
            char key[16];
            snprintf(key, sizeof(key), "mode_%d_mul", mode);
            ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(handle, key, g_mode_multipliers[mode - 1]));
        }

        ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(handle, "swap_pluse", g_swap_pluse_enabled));
        ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_set_i32(handle, "cfg_version", NVS_CONFIG_VERSION));
        ESP_ERROR_CHECK_WITHOUT_ABORT(nvs_commit(handle));
    }

    for (int mode = MODE_INDEX_MIN; mode <= MODE_INDEX_MAX; mode++)
    {
        char key[20];
        int32_t value = g_mode_multipliers[mode - 1];
        snprintf(key, sizeof(key), "mode_%d_mul", mode);
        err = nvs_get_i32(handle, key, &value);
        if (err == ESP_OK && is_valid_multiplier_percent((int)value))
        {
            g_mode_multipliers[mode - 1] = (int)value;
        }

        value = g_mode_timers_sec[mode - 1];
        snprintf(key, sizeof(key), "mode_%d_timer", mode);
        err = nvs_get_i32(handle, key, &value);
        if (err == ESP_OK && is_valid_mode_timer_sec((int)value))
        {
            g_mode_timers_sec[mode - 1] = (int)value;
        }
    }

    int32_t current_mode = g_current_mode;
    err = nvs_get_i32(handle, "current_mode", &current_mode);
    if (err == ESP_OK && is_valid_mode_index((int)current_mode))
    {
        g_current_mode = (int)current_mode;
    }

    int32_t mode3_auto_switch = g_mode3_auto_switch_enabled;
    err = nvs_get_i32(handle, "m3_auto_switch", &mode3_auto_switch);
    if (err == ESP_OK && is_valid_switch_mode((int)mode3_auto_switch))
    {
        g_mode3_auto_switch_enabled = (int)mode3_auto_switch;
    }

    int32_t swap_pluse = g_swap_pluse_enabled;
    err = nvs_get_i32(handle, "swap_pluse", &swap_pluse);
    if (err == ESP_OK && is_valid_switch_mode((int)swap_pluse))
    {
        g_swap_pluse_enabled = (int)swap_pluse;
    }

    nvs_close(handle);
    apply_mode_scale(g_current_mode);
    g_mode_enter_tick = xTaskGetTickCount();

    ESP_LOGI(TAG, "Loaded mode config | current=%d m1=%d m2=%d m3=%d t1=%d t2=%d t3=%d m3_auto_switch=%d swap_pluse=%d",
             g_current_mode,
             g_mode_multipliers[0],
             g_mode_multipliers[1],
             g_mode_multipliers[2],
             g_mode_timers_sec[0],
             g_mode_timers_sec[1],
             g_mode_timers_sec[2],
             g_mode3_auto_switch_enabled,
             g_swap_pluse_enabled);
}

static esp_err_t set_current_mode(int mode)
{
    if (!is_valid_mode_index(mode))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = save_current_mode_to_nvs(mode);
    if (err != ESP_OK) return err;
    g_current_mode = mode;
    g_mode_enter_tick = xTaskGetTickCount();
    apply_mode_scale(mode);
    return ESP_OK;
}

static esp_err_t set_mode_multiplier_percent(int mode, int multiplier)
{
    if (!is_valid_mode_index(mode) || !is_valid_multiplier_percent(multiplier))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = save_mode_multiplier_to_nvs(mode, multiplier);
    if (err != ESP_OK) return err;
    g_mode_multipliers[mode - 1] = multiplier;

    if (g_current_mode == mode)
    {
        apply_mode_scale(mode);
    }

    return ESP_OK;
}

static esp_err_t set_mode_timer_sec(int mode, int timer_sec)
{
    if (!is_valid_mode_index(mode) || !is_valid_mode_timer_sec(timer_sec))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = save_mode_timer_to_nvs(mode, timer_sec);
    if (err == ESP_OK) g_mode_timers_sec[mode - 1] = timer_sec;
    return err;
}

static esp_err_t set_mode3_auto_switch_enabled(int enabled)
{
    if (!is_valid_switch_mode(enabled))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = save_mode3_auto_switch_to_nvs(enabled);
    if (err == ESP_OK) g_mode3_auto_switch_enabled = enabled;
    return err;
}

static esp_err_t set_swap_pluse_enabled(int enabled)
{
    if (!is_valid_switch_mode(enabled))
    {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = save_swap_pluse_to_nvs(enabled);
    if (err == ESP_OK) g_swap_pluse_enabled = enabled;
    return err;
}

// =====================================================
// ===================== GPIO INIT ======================
// =====================================================

static void gpio_init_all(void)
{
    gpio_config_t in = {
        .pin_bit_mask = (1ULL << ENC_A) | (1ULL << ENC_B),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = ENC_PULL_UP,
        .pull_down_en = ENC_PULL_DOWN,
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
    last_enc_state = (last_A << 1) | last_B;

    gpio_set_level_fast_ab(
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
    uint8_t enc_state = (A << 1) | B;

    int dir = enc_transition_table[last_enc_state][enc_state];
    last_enc_state = enc_state;
    last_A = A;
    last_B = B;

    if (dir == 0)
    {
        return;
    }

    g_last_pulse_tick = xTaskGetTickCountFromISR();

    // cập nhật input
    g_pulse.in_count += dir;

    // scale và đưa bước output vào queue phát có nhịp ổn định
    int scale_factor;
    int scale_base;
    portENTER_CRITICAL_ISR(&g_pulse_mux);
    scale_factor = g_scale_factor;
    scale_base = g_scale_base;
    portEXIT_CRITICAL_ISR(&g_pulse_mux);

    g_pulse.acc += dir * scale_factor;

    int out_steps = 0;
    while (g_pulse.acc >= scale_base)
    {
        g_pulse.acc -= scale_base;
        out_steps++;
    }

    while (g_pulse.acc <= -scale_base)
    {
        g_pulse.acc += scale_base;
        out_steps--;
    }

    if (out_steps != 0)
    {
        int out_dir = (out_steps > 0) ? 1 : -1;
        int steps_abs = (out_steps > 0) ? out_steps : -out_steps;

        queue_output_steps_from_isr(out_dir, steps_abs);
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
             BOARD_NODE_ID,
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], ch);
}

static TaskHandle_t s_wifi_setup_task;
static uint32_t s_wifi_setup_status;
static uint32_t s_ota_status;
static bool s_ota_ready;
#define OTA_TASK_REQUEST UINT32_C(0x80000000)

static bool pulse_idle_for_ota(void)
{
    portENTER_CRITICAL(&g_output_mux);
    bool idle = !encoder_is_busy() && !s_output_step_active &&
                g_pending_out_steps == 0 && g_pulse.in_count == 0 &&
                g_pulse.out_count == 0 && g_pulse.acc == 0;
    portEXIT_CRITICAL(&g_output_mux);
    return idle;
}

static void paired_wifi_setup_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t token;
        if (xTaskNotifyWait(0, 0, &token, portMAX_DELAY) != pdTRUE) continue;
        bool ota = (token & OTA_TASK_REQUEST) != 0;
        token &= ~OTA_TASK_REQUEST;
        espnow_link_pause_satellite(true);
        TickType_t start = xTaskGetTickCount();
        while (!espnow_link_satellite_is_paused() &&
               xTaskGetTickCount() - start < pdMS_TO_TICKS(3000)) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (ota) {
            uint8_t result = PULSE_OTA_BUSY;
            if (espnow_link_satellite_is_paused() && pulse_idle_for_ota()) {
                esp_err_t err = wifi_manager_connect_paired_saved();
                if (err == ESP_OK) {
                    result = pulse_ota_run(token, pulse_idle_for_ota);
                } else {
                    ESP_LOGW(TAG, "Pulse OTA Wi-Fi: %s", esp_err_to_name(err));
                    result = PULSE_OTA_WIFI_ERROR;
                }
                wifi_manager_disconnect_paired();
            }
            __atomic_store_n(&s_ota_status, token | ((uint32_t)result << 24), __ATOMIC_RELEASE);
            espnow_link_pause_satellite(false);
            ESP_LOGI(TAG, "Pulse OTA token=%" PRIu32 " result=%u", token, (unsigned)result);
            continue;
        }
        esp_err_t err = espnow_link_satellite_is_paused() ?
                        wifi_manager_run_paired_portal() : ESP_ERR_TIMEOUT;
        uint32_t state = err == ESP_OK ? PULSE_WIFI_SETUP_DONE : PULSE_WIFI_SETUP_FAILED;
        __atomic_store_n(&s_wifi_setup_status, token | state, __ATOMIC_RELEASE);
        espnow_link_pause_satellite(false);
        ESP_LOGI(TAG, "Pulse Wi-Fi setup finished: %s", esp_err_to_name(err));
    }
}

static esp_err_t handle_pulse_config(pulse_config_field_t field, bool write,
                                     uint32_t *value)
{
    uint32_t ota = __atomic_load_n(&s_ota_status, __ATOMIC_ACQUIRE);
    if (field == PULSE_OTA) {
        if (!write) {
            *value = ota;
            return ESP_OK;
        }
        uint32_t token = *value;
        if (token == 0 || (token & ~PULSE_OTA_TOKEN_MASK)) return ESP_ERR_INVALID_ARG;
        if (!__atomic_load_n(&s_ota_ready, __ATOMIC_ACQUIRE)) return ESP_ERR_INVALID_STATE;
        if ((ota & PULSE_OTA_TOKEN_MASK) == token) {
            *value = ota;
            return ESP_OK;
        }
        uint32_t wifi = __atomic_load_n(&s_wifi_setup_status, __ATOMIC_ACQUIRE);
        if (!pulse_idle_for_ota() || (ota >> 24) == PULSE_OTA_PENDING ||
            (wifi & ~PULSE_WIFI_SETUP_TOKEN_MASK) == PULSE_WIFI_SETUP_PENDING) {
            *value = token | ((uint32_t)PULSE_OTA_BUSY << 24);
            return ESP_OK;
        }
        *value = token | ((uint32_t)PULSE_OTA_PENDING << 24);
        __atomic_store_n(&s_ota_status, *value, __ATOMIC_RELEASE);
        xTaskNotify(s_wifi_setup_task, token | OTA_TASK_REQUEST, eSetValueWithOverwrite);
        return ESP_OK;
    }
    if (write && (ota >> 24) == PULSE_OTA_PENDING) return ESP_ERR_INVALID_STATE;
    if (write && (encoder_is_busy() || g_pending_out_steps != 0 ||
                  g_pulse.in_count != 0 || g_pulse.out_count != 0)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (field == PULSE_WIFI_SETUP) {
        uint32_t current = __atomic_load_n(&s_wifi_setup_status, __ATOMIC_ACQUIRE);
        if (!write) {
            *value = current;
            return ESP_OK;
        }
        uint32_t token = *value;
        if (token == 0 || (token & ~PULSE_WIFI_SETUP_TOKEN_MASK)) return ESP_ERR_INVALID_ARG;
        if (s_wifi_setup_task == NULL) return ESP_ERR_NOT_SUPPORTED;
        if ((current & PULSE_WIFI_SETUP_TOKEN_MASK) == token) {
            *value = current;
            return ESP_OK;
        }
        if ((current & ~PULSE_WIFI_SETUP_TOKEN_MASK) == PULSE_WIFI_SETUP_PENDING) {
            return ESP_ERR_INVALID_STATE;
        }
        *value = token | PULSE_WIFI_SETUP_PENDING;
        __atomic_store_n(&s_wifi_setup_status, *value, __ATOMIC_RELEASE);
        xTaskNotify(s_wifi_setup_task, token, eSetValueWithOverwrite);
        return ESP_OK;
    }
    unsigned mode;
    uint32_t current;
    if (field >= PULSE_MULTIPLIER_1 && field <= PULSE_MULTIPLIER_3) {
        mode = (unsigned)field - PULSE_MULTIPLIER_1 + 1U;
        current = (uint32_t)g_mode_multipliers[mode - 1U];
        if (write && *value > 100U) return ESP_ERR_INVALID_ARG;
        if (write && *value != current)
            return set_mode_multiplier_percent((int)mode, (int)*value);
    } else if (field >= PULSE_TIMER_1 && field <= PULSE_TIMER_3) {
        mode = (unsigned)field - PULSE_TIMER_1 + 1U;
        current = (uint32_t)g_mode_timers_sec[mode - 1U];
        if (write && *value > 86400U) return ESP_ERR_INVALID_ARG;
        if (write && *value != current)
            return set_mode_timer_sec((int)mode, (int)*value);
    } else if (field == PULSE_MODE) {
        current = (uint32_t)g_current_mode;
        if (write && (*value < 1U || *value > MODE_COUNT))
            return ESP_ERR_INVALID_ARG;
        if (write && *value != current) return set_current_mode((int)*value);
    } else if (field == PULSE_AUTO_SWITCH || field == PULSE_SWAP) {
        current = field == PULSE_AUTO_SWITCH ?
            (uint32_t)g_mode3_auto_switch_enabled : (uint32_t)g_swap_pluse_enabled;
        if (write && *value > 1U) return ESP_ERR_INVALID_ARG;
        if (write && *value != current)
            return field == PULSE_AUTO_SWITCH ?
                set_mode3_auto_switch_enabled((int)*value) :
                set_swap_pluse_enabled((int)*value);
    } else {
        return ESP_ERR_INVALID_ARG;
    }
    *value = current;
    return ESP_OK;
}

static esp_err_t start_paired_radio(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif init");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(), TAG, "event loop init");
    wifi_init_config_t config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&config), TAG, "Wi-Fi init");
    esp_err_t portal_err = wifi_manager_prepare_paired_portal();
    if (portal_err != ESP_OK) {
        ESP_LOGW(TAG, "Pulse Wi-Fi portal unavailable: %s", esp_err_to_name(portal_err));
    }
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "Wi-Fi storage");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "Wi-Fi mode");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "Wi-Fi start");
    ESP_RETURN_ON_ERROR(esp_wifi_set_ps(WIFI_PS_NONE), TAG, "Wi-Fi power save");
    espnow_link_set_config_handler(handle_pulse_config);
    return espnow_link_start(true);
}

// =====================================================
// ==================== COMMAND HANDLE ==================
// =====================================================

static void handle_mode_command(uint8_t value)
{
    esp_err_t err = ESP_OK;

    switch (value)
    {
    case 1:
    case 2:
    case 3:
        err = set_current_mode((int)value);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "Set mode %u failed: %s", value, esp_err_to_name(err));
            break;
        }

        ESP_LOGI(TAG, "ESPNOW CMD => MODE %u | increase=%d%% scale=%d/100",
                 value,
                 g_mode_multipliers[value - 1],
                 100 + g_mode_multipliers[value - 1]);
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

static void output_drain_task(void *arg)
{
    while (1)
    {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        while (1)
        {
            int out_dir = 0;

            portENTER_CRITICAL(&g_output_mux);
            if (g_pending_out_steps > 0)
            {
                g_pending_out_steps--;
                out_dir = 1;
            }
            else if (g_pending_out_steps < 0)
            {
                g_pending_out_steps++;
                out_dir = -1;
            }
            s_output_step_active = out_dir != 0;
            portEXIT_CRITICAL(&g_output_mux);

            if (out_dir == 0)
            {
                break;
            }

            esp_rom_delay_us(OUT_STEP_GAP_US);
            int physical_dir = g_swap_pluse_enabled ? -out_dir : out_dir;

            portENTER_CRITICAL(&g_output_mux);
            quad_step_fast(physical_dir);
            g_pulse.out_count += out_dir;
            g_pulse.total_ml = pulse_count_to_ml(g_pulse.out_count);
            s_output_step_active = false;
            portEXIT_CRITICAL(&g_output_mux);
        }
    }
}

static void encoder_maint_task(void *arg)
{
    g_last_pulse_tick = xTaskGetTickCount();
    g_last_debug_log_tick = g_last_pulse_tick;

    while (1)
    {
        if (g_request_reset_session)
        {
            pulse_reset_all();
            g_request_reset_session = false;
        }

        if ((xTaskGetTickCount() - g_last_pulse_tick) > pdMS_TO_TICKS(TIMEOUT_MS))
        {
            if (g_pending_out_steps != 0)
            {
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }

            if (g_pulse.in_count != 0 || g_pulse.out_count != 0 ||
                g_pulse.total_ml != 0 || g_pulse.acc != 0)
            {
                pulse_session_snapshot_t snapshot = {
                    .in_count = g_pulse.in_count,
                    .out_count = g_pulse.out_count,
                    .total_ml = pulse_count_to_ml(g_pulse.out_count)};

                ESP_LOGI(TAG, "Pulse session done | mode=%d in=%d out=%d ml=%d scale=%d/%d",
                         g_current_mode,
                         snapshot.in_count,
                         snapshot.out_count,
                         snapshot.total_ml,
                         g_scale_factor,
                         g_scale_base);

                publish_pulse_session_telemetry(&snapshot);
                pulse_reset_all();
            }
            else
            {
                g_last_pulse_tick = xTaskGetTickCount();
            }
        }
        else if (g_pulse.in_count != 0 || g_pulse.out_count != 0)
        {
            TickType_t now = xTaskGetTickCount();
            if ((now - g_last_debug_log_tick) > pdMS_TO_TICKS(PULSE_DEBUG_LOG_PERIOD_MS))
            {
                int enc_a = gpio_get_level_fast(ENC_A);
                int enc_b = gpio_get_level_fast(ENC_B);

                ESP_LOGI(TAG, "Pulse live | mode=%d in=%d out=%d pending=%d acc=%d scale=%d/%d swap_pluse=%d enc=%d%d",
                         g_current_mode,
                         g_pulse.in_count,
                         g_pulse.out_count,
                         g_pending_out_steps,
                         g_pulse.acc,
                         g_scale_factor,
                         g_scale_base,
                         g_swap_pluse_enabled,
                         enc_a,
                         enc_b);
                g_last_debug_log_tick = now;
            }
        }

        if (g_current_mode == 3 && g_mode_timers_sec[2] > 0 && g_mode3_auto_switch_enabled)
        {
            TickType_t elapsed = xTaskGetTickCount() - g_mode_enter_tick;
            if (elapsed >= pdMS_TO_TICKS(g_mode_timers_sec[2] * 1000))
            {
                ESP_LOGI(TAG, "Mode 3 timeout after %d s, switching back to mode 2", g_mode_timers_sec[2]);
                if (set_current_mode(2) != ESP_OK)
                {
                    ESP_LOGE(TAG, "Auto switch mode 3 -> mode 2 failed");
                }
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

            if (evt.pkt.node_id != BOARD_NODE_ID)
            {
                continue;
            }

            handle_mode_command(evt.pkt.value);
            send_ack_to_master(evt.src_mac, evt.pkt.msg_id, BOARD_NODE_ID);
        }
    }
}

static void keep_alive_task(void *arg)
{
    while (1)
    {
        publish_keep_alive_telemetry();
        vTaskDelay(pdMS_TO_TICKS(KEEP_ALIVE_PERIOD_MS));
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

    thingsboard_client_publish(s_tbmq_ack_topic, payload, 1, 0);
}

static void publish_ack_error(const char *ack_to, const char *desc)
{
    char payload[256];
    snprintf(payload, sizeof(payload),
             "{\"ts\":%ld,\"ack_to\":\"%s\",\"result\":\"error\",\"description\":\"%s\"}",
             get_ts_sec(), ack_to, desc);

    thingsboard_client_publish(s_tbmq_ack_topic, payload, 1, 0);
}

static void publish_ack_esp_error(const char *ack_to, const char *prefix, esp_err_t err)
{
    char desc[96];
    snprintf(desc, sizeof(desc), "%s: %s", prefix, esp_err_to_name(err));
    publish_ack_error(ack_to, desc);
}

static const char *wifi_rssi_json_value(char *value, size_t size)
{
    int rssi;
    if (esp_wifi_sta_get_rssi(&rssi) != ESP_OK)
    {
        return "null";
    }

    snprintf(value, size, "%d", rssi);
    return value;
}

static void publish_pulse_session_telemetry(const pulse_session_snapshot_t *snapshot)
{
    if (snapshot == NULL)
    {
        return;
    }

    if (!wifi_manager_is_connected() || !thingsboard_client_is_connected())
    {
        ESP_LOGW(TAG, "Skip session telemetry: WiFi or MQTT not connected");
        return;
    }

    char payload[448];
    char rssi_value[16];
    int pulse_multiplier = g_mode_multipliers[g_current_mode - 1];
    const char *device_status = "ok";

    // Omitting ts lets the server assign the authoritative timestamp.
    snprintf(payload, sizeof(payload),
             "{\"data\":{\"pulse_raw\":%d,\"pulse_multiplier\":%d,\"pulse_total\":%d,\"out_count\":%d,\"current_mode\":%d,\"mode_1_multiplier\":%d,\"mode_2_multiplier\":%d,\"mode_3_multiplier\":%d,\"mode_3_auto_switch\":%d,\"swap_pluse\":%d,\"wifi_rssi_dbm\":%s,\"device_status\":\"%s\"}}",
             snapshot->in_count,
             pulse_multiplier,
             snapshot->total_ml,
             snapshot->out_count,
             g_current_mode,
             g_mode_multipliers[0],
             g_mode_multipliers[1],
             g_mode_multipliers[2],
             g_mode3_auto_switch_enabled,
             g_swap_pluse_enabled,
             wifi_rssi_json_value(rssi_value, sizeof(rssi_value)),
             device_status);

    thingsboard_client_send_telemetry(payload);
}

static bool build_runtime_topics(void)
{
    int cmd_written = board_topic_build(s_tbmq_cmd_topic, sizeof(s_tbmq_cmd_topic), "command");
    int ack_written = board_topic_build(s_tbmq_ack_topic, sizeof(s_tbmq_ack_topic), "ack");

    if (cmd_written < 0 || cmd_written >= (int)sizeof(s_tbmq_cmd_topic) ||
        ack_written < 0 || ack_written >= (int)sizeof(s_tbmq_ack_topic))
    {
        ESP_LOGE(TAG, "Failed to build MQTT topics");
        return false;
    }

    ESP_LOGI(TAG, "Configured board identity | device=%s node=%03d", BOARD_DEVICE_ID, BOARD_NODE_ID);
    ESP_LOGI(TAG, "Command topic=%s", s_tbmq_cmd_topic);
    ESP_LOGI(TAG, "Ack topic=%s", s_tbmq_ack_topic);
    return true;
}

static void publish_keep_alive_telemetry(void)
{
    if (!wifi_manager_is_connected() || !thingsboard_client_is_connected())
    {
        ESP_LOGW(TAG, "Skip keep-alive telemetry: WiFi or MQTT not connected");
        return;
    }

    char payload[256];
    char rssi_value[16];
    int pulse_multiplier = g_mode_multipliers[g_current_mode - 1];

    // Omitting ts lets the server assign the authoritative timestamp.
    snprintf(payload, sizeof(payload),
             "{\"data\":{\"keep_alive\":1,\"pulse_multiplier\":%d,\"current_mode\":%d,\"mode_3_auto_switch\":%d,\"swap_pluse\":%d,\"wifi_rssi_dbm\":%s,\"device_status\":\"ok\"}}",
             pulse_multiplier,
             g_current_mode,
             g_mode3_auto_switch_enabled,
             g_swap_pluse_enabled,
             wifi_rssi_json_value(rssi_value, sizeof(rssi_value)));

    thingsboard_client_send_telemetry(payload);
}

static void handle_set_mode_device_cmd(const char *ack_to, cJSON *param)
{
    if (param == NULL) {
        publish_ack_error(ack_to, "missing param");
        return;
    }

    cJSON *mode = cJSON_GetObjectItem(param, "mode");
    if (!cJSON_IsNumber(mode)) {
        publish_ack_error(ack_to, "invalid mode");
        return;
    }

    int new_mode = mode->valueint;
    if (!is_valid_mode_index(new_mode)) {
        publish_ack_error(ack_to, "invalid mode");
        return;
    }

    esp_err_t err = set_current_mode(new_mode);
    if (err != ESP_OK) {
        publish_ack_esp_error(ack_to, "save current mode failed", err);
        return;
    }

    ESP_LOGI(TAG, "MQTT CMD => MODE %d | increase=%d%% scale=%d/100",
             new_mode,
             g_mode_multipliers[new_mode - 1],
             100 + g_mode_multipliers[new_mode - 1]);
    blink_led_once(80);
    publish_ack_ok(ack_to);
}

static void handle_set_switch_mode_cmd(const char *ack_to, cJSON *param)
{
    if (param == NULL) {
        publish_ack_error(ack_to, "missing param");
        return;
    }

    cJSON *switch_mode = cJSON_GetObjectItem(param, "switch mode");
    if (switch_mode == NULL) {
        switch_mode = cJSON_GetObjectItem(param, "switch_mode");
    }
    if (!cJSON_IsNumber(switch_mode)) {
        publish_ack_error(ack_to, "invalid switch mode");
        return;
    }

    int enabled = switch_mode->valueint;
    if (!is_valid_switch_mode(enabled)) {
        publish_ack_error(ack_to, "invalid switch mode");
        return;
    }

    esp_err_t err = set_mode3_auto_switch_enabled(enabled);
    if (err != ESP_OK) {
        publish_ack_esp_error(ack_to, "save switch mode failed", err);
        return;
    }

    ESP_LOGI(TAG, "MQTT CMD => MODE 3 AUTO SWITCH %s", enabled ? "ON" : "OFF");
    publish_ack_ok(ack_to);
}

static void handle_set_swap_pluse_cmd(const char *ack_to, cJSON *param)
{
    if (param == NULL) {
        publish_ack_error(ack_to, "missing param");
        return;
    }

    cJSON *swap_pluse = cJSON_GetObjectItem(param, "swap_pluse");
    if (swap_pluse == NULL) {
        swap_pluse = cJSON_GetObjectItem(param, "swap_pulse");
    }
    if (!cJSON_IsNumber(swap_pluse)) {
        publish_ack_error(ack_to, "invalid swap_pluse");
        return;
    }

    int enabled = swap_pluse->valueint;
    if (!is_valid_switch_mode(enabled)) {
        publish_ack_error(ack_to, "invalid swap_pluse");
        return;
    }

    esp_err_t err = set_swap_pluse_enabled(enabled);
    if (err != ESP_OK) {
        publish_ack_esp_error(ack_to, "save swap_pluse failed", err);
        return;
    }

    ESP_LOGI(TAG, "MQTT CMD => SWAP PLUSE %d | output_order=%s",
             enabled,
             enabled ? "B-before-A" : "A-before-B");
    publish_ack_ok(ack_to);
}

static void handle_set_mode_pulse_multiplier_cmd(int mode, const char *ack_to, cJSON *param)
{
    if (param == NULL) {
        publish_ack_error(ack_to, "missing param");
        return;
    }
    cJSON *multiplier = cJSON_GetObjectItem(param, "multiplier");
    if (!cJSON_IsNumber(multiplier)) {
        publish_ack_error(ack_to, "invalid multiplier");
        return;
    }
    int new_multiplier = multiplier->valueint;
    if (!is_valid_multiplier_percent(new_multiplier)) {
        publish_ack_error(ack_to, "invalid multiplier");
        return;
    }
    esp_err_t err = set_mode_multiplier_percent(mode, new_multiplier);
    if (err != ESP_OK) {
        publish_ack_esp_error(ack_to, "save mode config failed", err);
        return;
    }
    ESP_LOGI(TAG,
             "Updated mode %d increase = %d%% | current_mode=%d scale=%d/%d",
             mode,
             g_mode_multipliers[mode - 1],
             g_current_mode,
             g_scale_factor,
             g_scale_base);
    publish_ack_ok(ack_to);
}

static void handle_set_mode_timer_cmd(int mode, const char *ack_to, cJSON *param)
{
    if (param == NULL) {
        publish_ack_error(ack_to, "missing param");
        return;
    }

    cJSON *timer = cJSON_GetObjectItem(param, "timer_sec");
    if (timer == NULL) {
        timer = cJSON_GetObjectItem(param, "timer");
    }
    if (timer == NULL) {
        timer = cJSON_GetObjectItem(param, "multiplier");
    }
    if (!cJSON_IsNumber(timer)) {
        publish_ack_error(ack_to, "invalid timer_sec");
        return;
    }

    int new_time_sec = timer->valueint;
    if (!is_valid_mode_timer_sec(new_time_sec)) {
        publish_ack_error(ack_to, "invalid timer_sec");
        return;
    }

    esp_err_t err = set_mode_timer_sec(mode, new_time_sec);
    if (err != ESP_OK) {
        publish_ack_esp_error(ack_to, "save mode timer failed", err);
        return;
    }

    ESP_LOGI(TAG, "Updated mode %d timer = %d s", mode, g_mode_timers_sec[mode - 1]);
    publish_ack_ok(ack_to);
}

static void process_command_message(const char *topic, const char *data, int data_len)
{
    if (topic == NULL || data == NULL || data_len <= 0) {
        return;
    }

    if (strcmp(topic, s_tbmq_cmd_topic) != 0) {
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

    if (strcmp(cmd->valuestring, "set_mode_device") == 0) {
        handle_set_mode_device_cmd("set_mode_device", param);
    } else if (strcmp(cmd->valuestring, "set_switch mode") == 0 ||
               strcmp(cmd->valuestring, "set_switch_mode") == 0) {
        handle_set_switch_mode_cmd("set_switch mode", param);
    } else if (strcmp(cmd->valuestring, "set_swap_pluse") == 0 ||
               strcmp(cmd->valuestring, "set_swap_pulse") == 0) {
        handle_set_swap_pluse_cmd("set_swap_pluse", param);
    } else if (strcmp(cmd->valuestring, "mode_1_set_pulse_multiplier") == 0) {
        handle_set_mode_pulse_multiplier_cmd(1, "mode_1_set_pulse_multiplier", param);
    } else if (strcmp(cmd->valuestring, "mode_2_set_pulse_multiplier") == 0) {
        handle_set_mode_pulse_multiplier_cmd(2, "mode_2_set_pulse_multiplier", param);
    } else if (strcmp(cmd->valuestring, "mode_3_set_pulse_multiplier") == 0) {
        handle_set_mode_pulse_multiplier_cmd(3, "mode_3_set_pulse_multiplier", param);
    } else if (strcmp(cmd->valuestring, "set_timer_mode_1") == 0) {
        handle_set_mode_timer_cmd(1, "set_timer_mode_1", param);
    } else if (strcmp(cmd->valuestring, "set_timer_mode_2") == 0) {
        handle_set_mode_timer_cmd(2, "set_timer_mode_2", param);
    } else if (strcmp(cmd->valuestring, "set_timer_mode_3") == 0) {
        handle_set_mode_timer_cmd(3, "set_timer_mode_3", param);
    } else {
        publish_ack_error(cmd->valuestring, "unsupported cmd");
    }

    cJSON_Delete(root);
}
static void tbmq_message_callback(const char *topic, const char *data, int data_len)
{
    process_command_message(topic, data, data_len);
}

static void restart_for_wifi_config(void)
{
#if CONFIG_IDF_TARGET_ESP32C3
    // Release the boot strap before restarting.
    while (gpio_get_level(CONFIG_BUTTON_GPIO) == 0)
    {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
#endif
    esp_restart();
}

static void config_button_task(void *arg)
{
    while (1)
    {
        if (wifi_manager_check_hold_low_ms(CONFIG_BUTTON_GPIO, CONFIG_BUTTON_HOLD_MS))
        {
            ESP_LOGW(TAG, "GPIO%d held low for %d ms, switching to WiFi config portal",
                     CONFIG_BUTTON_GPIO, CONFIG_BUTTON_HOLD_MS);
            blink_led_once(200);
            if (wifi_manager_request_config_portal_on_next_boot())
            {
                vTaskDelay(pdMS_TO_TICKS(200));
                restart_for_wifi_config();
            }
            ESP_LOGE(TAG, "Failed to set config portal boot flag");
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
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

    load_mode_config_from_nvs();
    gpio_init_all();
    led_init();
    BaseType_t output_ok = xTaskCreatePinnedToCore(output_drain_task, "output_drain_task", 2048,
                                                  NULL, 10, &s_output_drain_task_handle, CORE_ENCODER);

    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_A, encoder_isr, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(ENC_B, encoder_isr, NULL));

    BaseType_t encoder_ok = xTaskCreatePinnedToCore(encoder_maint_task, "encoder_maint_task", 3072,
                                                   NULL, 8, NULL, CORE_ENCODER);
    if (xTaskCreate(paired_wifi_setup_task, "pulse_wifi_setup", 10240, NULL, 4,
                    &s_wifi_setup_task) != pdPASS) {
        ESP_LOGW(TAG, "Pulse Wi-Fi setup task unavailable");
    }
    ret = start_paired_radio();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Paired ESP-NOW unavailable: %s", esp_err_to_name(ret));
    }
    bool self_test_ok = ret == ESP_OK && espnow_link_is_started() &&
                        s_wifi_setup_task != NULL && output_ok == pdPASS && encoder_ok == pdPASS;
    __atomic_store_n(&s_ota_status, pulse_ota_check_boot(self_test_ok), __ATOMIC_RELEASE);
    __atomic_store_n(&s_ota_ready, self_test_ok, __ATOMIC_RELEASE);
}




