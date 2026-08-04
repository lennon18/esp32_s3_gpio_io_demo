#pragma once

#include <stdbool.h>
#include <stddef.h>

/* 初始化命令去重缓存，并启动门控制状态机。 */
void command_router_init(void);

/* MQTT command topic 的消息入口。 */
void command_router_handle_mqtt(const char *payload,
                                size_t payload_length,
                                bool retained,
                                int qos);

/*
 * 串口命令入口。
 * 返回 true 表示命令已识别；false 表示调用方应打印帮助。
 */
bool command_router_handle_serial(const char *line);
