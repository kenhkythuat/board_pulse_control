#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <stdbool.h>
#include "esp_err.h"
#include "driver/gpio.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bool started;
    bool credentials_saved;
    bool portal_mode;
    char ssid[33];
    char password[65];
} wifi_manager_boot_info_t;

void wifi_manager_init(void);
void wifi_manager_prepare_boot_info(const char *default_ssid,
                                    const char *default_password,
                                    wifi_manager_boot_info_t *boot_info);
void wifi_manager_start_sta(const char *ssid, const char *password);
void wifi_manager_start_config_portal(void);
/* Uses the running radio; returns with STA disconnected. */
esp_err_t wifi_manager_run_paired_portal(void);
esp_err_t wifi_manager_prepare_paired_portal(void);
esp_err_t wifi_manager_connect_paired_saved(void);
void wifi_manager_disconnect_paired(void);
bool wifi_manager_is_config_portal_mode(void);
bool wifi_manager_has_saved_credentials(void);
bool wifi_manager_request_config_portal_on_next_boot(void);
bool wifi_manager_check_hold_low_ms(gpio_num_t gpio_num, uint32_t hold_ms);
bool wifi_manager_is_connected(void);
void wifi_manager_wait_connected(void);

#ifdef __cplusplus
}
#endif

#endif // WIFI_MANAGER_H
