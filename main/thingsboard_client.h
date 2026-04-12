#ifndef THINGSBOARD_CLIENT_H
#define THINGSBOARD_CLIENT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*thingsboard_message_cb_t)(const char *topic,
                                         const char *data,
                                         int data_len);

void thingsboard_client_init(const char *broker_uri,
                             const char *username,
                             const char *password,
                             const char *client_id);

void thingsboard_client_configure_telemetry_topic(void);

bool thingsboard_client_is_connected(void);

int thingsboard_client_send_telemetry(const char *json_payload);

// publish topic bất kỳ
int thingsboard_client_publish(const char *topic,
                               const char *payload,
                               int qos,
                               int retain);

// subscribe topic bất kỳ
int thingsboard_client_subscribe(const char *topic, int qos);

// đăng ký callback nhận message
void thingsboard_client_set_message_callback(thingsboard_message_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif