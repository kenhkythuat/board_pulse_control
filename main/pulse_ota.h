#pragma once

#include <stdbool.h>
#include <stdint.h>

// Caller owns the Wi-Fi connection for the duration of the update.
uint8_t pulse_ota_run(uint32_t token, bool (*idle)(void));
uint32_t pulse_ota_check_boot(bool self_test_ok);
