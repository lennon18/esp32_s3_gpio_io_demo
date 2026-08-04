#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef void (*mqtt_command_callback_t)(const char *payload,
                                        size_t payload_length,
                                        bool retained,
                                        int qos);

/* Broker URI 为空时安全跳过 MQTT，不影响本地串口控制。 */
void mqtt_comm_start(mqtt_command_callback_t command_callback);
bool mqtt_comm_is_connected(void);

void mqtt_comm_publish_reply(const char *cmd_id,
                             const char *stage,
                             const char *code);

/* 立即发布一次状态；未连接时记录强制发布标记，重连后自动补发。 */
void mqtt_comm_publish_status_now(void);
