#pragma once

#include <stdint.h>

#define APP_WIFI_SSID_MAX_LEN 32
#define APP_WIFI_PASSWORD_MAX_LEN 64
#define APP_MQTT_URI_MAX_LEN 127
#define APP_MQTT_CREDENTIAL_MAX_LEN 64
#define APP_DEVICE_ID_MAX_LEN 32

/*
 * 运行配置先使用 menuconfig 默认值，再尝试用 NVS 的 door_cfg 命名空间覆盖。
 * NVS 中没有对应键时不会报错，继续使用安全默认值。
 */
typedef struct {
    char wifi_ssid[APP_WIFI_SSID_MAX_LEN + 1];
    char wifi_password[APP_WIFI_PASSWORD_MAX_LEN + 1];
    uint32_t wifi_retry_log_interval;

    char mqtt_broker_uri[APP_MQTT_URI_MAX_LEN + 1];
    char mqtt_username[APP_MQTT_CREDENTIAL_MAX_LEN + 1];
    char mqtt_password[APP_MQTT_CREDENTIAL_MAX_LEN + 1];
    char device_id[APP_DEVICE_ID_MAX_LEN + 1];
    uint32_t mqtt_status_interval_ms;
    uint32_t mqtt_reconnect_ms;

    uint32_t direction_switch_delay_ms;
} app_config_t;

void app_config_init(void);
const app_config_t *app_config_get(void);
