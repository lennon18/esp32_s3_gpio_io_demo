#pragma once

#include <stdbool.h>

/*
 * WiFi STA 模块对外接口。
 *
 * STA 指 ESP32-S3 作为“客户端”连接路由器。
 * WiFi 名称和密码从 sdkconfig 读取，由 idf.py menuconfig 配置。
 */

/* 启动 WiFi 并开始连接路由器。重复调用不会重复初始化。 */
void wifi_sta_start(void);

/* 返回当前是否已经拿到路由器分配的 IP。 */
bool wifi_sta_is_connected(void);
