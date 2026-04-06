#ifndef THINGSBOARD_CLIENT_H
#define THINGSBOARD_CLIENT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void thingsboard_client_init(const char *broker_uri,
                             const char *username,
                             const char *password,
                             const char *client_id);

bool thingsboard_client_is_connected(void);

int thingsboard_client_send_telemetry(const char *json_payload);

#ifdef __cplusplus
}
#endif

#endif