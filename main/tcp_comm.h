#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef void (*tcp_command_callback_t)(const char *payload,
                                       size_t payload_length);

#define TCP_COMM_DISCOVERY_PORT 5000
#define TCP_COMM_DEFAULT_TCP_PORT 8888

/* UDP discovery finds the robot master, then ESP32 keeps a TCP client link. */
void tcp_comm_start(tcp_command_callback_t command_callback);
bool tcp_comm_is_connected(void);

void tcp_comm_publish_reply(const char *cmd_id,
                            const char *stage,
                            const char *code);

/* Queue one status report now; if offline, it will be sent after reconnect. */
void tcp_comm_publish_status_now(void);
