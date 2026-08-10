#pragma once

#include <stdbool.h>
#include <stdint.h>

#define APP_WIFI_SSID_MAX_LEN 32
#define APP_WIFI_PASSWORD_MAX_LEN 64
#define APP_TCP_SERVER_HOST_MAX_LEN 64
#define APP_DEVICE_ID_MAX_LEN 32

/*
 * 运行配置先使用 menuconfig 默认值，再尝试用 NVS 的 door_cfg 命名空间覆盖。
 * NVS 中没有对应键时不会报错，继续使用安全默认值。
 */
typedef struct {
    char wifi_ssid[APP_WIFI_SSID_MAX_LEN + 1];
    char wifi_password[APP_WIFI_PASSWORD_MAX_LEN + 1];
    uint32_t wifi_retry_log_interval;

    char tcp_server_host[APP_TCP_SERVER_HOST_MAX_LEN + 1];
    uint32_t tcp_server_port;
    char device_id[APP_DEVICE_ID_MAX_LEN + 1];
    uint32_t tcp_status_interval_ms;
    uint32_t tcp_reconnect_ms;

    uint32_t direction_switch_delay_ms;
    uint32_t motion_failsafe_timeout_ms;
    uint32_t limit_active_level;
    uint32_t limit_debounce_ms;

    bool right_door_enabled;
    bool left_open_uses_a;
    bool right_open_uses_a;
    uint32_t left_open_speed_percent;
    uint32_t left_close_speed_percent;
    uint32_t right_open_speed_percent;
    uint32_t right_close_speed_percent;
    uint32_t left_open_timeout_ms;
    uint32_t left_close_timeout_ms;
    uint32_t right_open_timeout_ms;
    uint32_t right_close_timeout_ms;

    bool estop_enabled;
    uint32_t estop_gpio;
    uint32_t estop_active_level;
    uint32_t estop_debounce_ms;

    bool current_protection_enabled;
    uint32_t current_sense_gpio;
    uint32_t current_baseline_samples;
    uint32_t current_baseline_max_spread;
    uint32_t current_startup_blank_ms;
    uint32_t overcurrent_threshold_raw;
    uint32_t anti_pinch_threshold_raw;
    uint32_t hard_overcurrent_threshold_raw;
    uint32_t overcurrent_duration_ms;
    uint32_t anti_pinch_reverse_ms;
} app_config_t;

void app_config_init(void);
const app_config_t *app_config_get(void);
bool app_config_is_valid(void);
