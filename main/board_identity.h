#ifndef BOARD_IDENTITY_H
#define BOARD_IDENTITY_H

#include <stdio.h>

#define BOARD_DEVICE_ID "gw_pulse_001"
#define BOARD_NODE_ID 2

#define BOARD_TOPIC_MAX_LEN 96

static inline int board_topic_build(char *buffer, size_t buffer_size, const char *suffix)
{
    if (buffer == NULL || suffix == NULL || buffer_size == 0)
    {
        return -1;
    }

    return snprintf(buffer,
                    buffer_size,
                    "tbmq/%s/node_%03d/%s",
                    BOARD_DEVICE_ID,
                    BOARD_NODE_ID,
                    suffix);
}

#endif
