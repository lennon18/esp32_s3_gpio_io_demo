#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef void (*tcp_command_callback_t)(const char *payload,
                                       size_t payload_length);

#define TCP_COMM_DISCOVERY_PORT 5000
#define TCP_COMM_DEFAULT_TCP_PORT 8888

typedef enum {
    TCP_COMM_STATE_WAIT_WIFI = 0,
    TCP_COMM_STATE_AUTH_REQUIRED,
    TCP_COMM_STATE_DISCOVERING,
    TCP_COMM_STATE_CONNECTING,
    TCP_COMM_STATE_AUTHENTICATING,
    TCP_COMM_STATE_ONLINE,
    TCP_COMM_STATE_RECONNECT_BACKOFF,
} tcp_comm_state_t;

/* UDP discovery finds the robot master, then ESP32 keeps a TCP client link. */
void tcp_comm_start(tcp_command_callback_t command_callback);
bool tcp_comm_is_connected(void);
tcp_comm_state_t tcp_comm_get_state(void);
const char *tcp_comm_state_name(tcp_comm_state_t state);

void tcp_comm_publish_command_state(const char *cmd_id,
                                    const char *state);

/* Queue one status report now; if offline, it will be sent after reconnect. */
void tcp_comm_publish_status_now(void);
