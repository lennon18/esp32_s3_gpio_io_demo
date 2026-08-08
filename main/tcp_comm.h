#pragma once

#include <stdbool.h>
#include <stddef.h>

typedef void (*tcp_command_callback_t)(const char *payload,
                                       size_t payload_length);

/* 服务器地址为空时安全跳过 TCP，不影响本地串口控制。 */
void tcp_comm_start(tcp_command_callback_t command_callback);
bool tcp_comm_is_connected(void);

void tcp_comm_publish_reply(const char *cmd_id,
                            const char *stage,
                            const char *code);

/* 立即排队一次状态；未连接时记录标记，重连后自动补发。 */
void tcp_comm_publish_status_now(void);
