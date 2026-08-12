#include "app_config.h"

#include <stdbool.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "comm_auth.h"
#include "esp_err.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "app_config";
static const char *NVS_NAMESPACE = "door_cfg";

#define SAFE_OPEN_CURRENT_THRESHOLD_RAW 800U
#define SAFE_PINCH_CURRENT_THRESHOLD_RAW 500U
#define SAFE_HARD_CURRENT_THRESHOLD_RAW 1400U

#ifndef CONFIG_DOOR_MOTION_FAILSAFE_TIMEOUT_MS
#define CONFIG_DOOR_MOTION_FAILSAFE_TIMEOUT_MS 60000
#endif

static app_config_t s_config;
static bool s_initialized;
static bool s_configuration_valid;

static void copy_string(char *destination,
                        size_t destination_size,
                        const char *source)
{
    if (destination_size == 0) {
        return;
    }

    snprintf(destination, destination_size, "%s", source != NULL ? source : "");
}

static void load_nvs_string(nvs_handle_t handle,
                            const char *key,
                            char *destination,
                            size_t destination_size)
{
    size_t required_size = destination_size;
    esp_err_t err = nvs_get_str(handle, key, destination, &required_size);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return;
    }
    if (err == ESP_ERR_NVS_INVALID_LENGTH) {
        ESP_LOGW(TAG, "NVS key %s is too long, using menuconfig default", key);
        s_configuration_valid = false;
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS key %s read failed: %s", key, esp_err_to_name(err));
        s_configuration_valid = false;
    }
}

static void load_nvs_u32(nvs_handle_t handle,
                         const char *key,
                         uint32_t *value,
                         uint32_t minimum,
                         uint32_t maximum)
{
    uint32_t loaded = 0;
    esp_err_t err = nvs_get_u32(handle, key, &loaded);

    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS key %s read failed: %s", key, esp_err_to_name(err));
        s_configuration_valid = false;
        return;
    }
    if (loaded < minimum || loaded > maximum) {
        ESP_LOGW(TAG, "NVS key %s=%lu is outside allowed range, ignored",
                 key,
                 (unsigned long)loaded);
        s_configuration_valid = false;
        return;
    }

    *value = loaded;
}

static void sanitize_effective_config(void)
{
    if (s_config.hard_overcurrent_threshold_raw >
            s_config.overcurrent_threshold_raw &&
        s_config.hard_overcurrent_threshold_raw >
            s_config.anti_pinch_threshold_raw) {
        return;
    }

    ESP_LOGE(TAG,
             "invalid current threshold relationship; restoring safe defaults");
    s_configuration_valid = false;
    s_config.overcurrent_threshold_raw =
        SAFE_OPEN_CURRENT_THRESHOLD_RAW;
    s_config.anti_pinch_threshold_raw =
        SAFE_PINCH_CURRENT_THRESHOLD_RAW;
    s_config.hard_overcurrent_threshold_raw =
        SAFE_HARD_CURRENT_THRESHOLD_RAW;
}

static bool string_is_hex(const char *value)
{
    for (const unsigned char *p = (const unsigned char *)value;
         *p != '\0';
         ++p) {
        if (!isxdigit(*p)) {
            return false;
        }
    }
    return true;
}

static bool wifi_credentials_are_valid(const char *ssid,
                                       const char *password,
                                       bool require_ssid)
{
    if (ssid == NULL || password == NULL) {
        return false;
    }

    size_t ssid_length = strnlen(ssid, APP_WIFI_SSID_MAX_LEN + 1U);
    size_t password_length =
        strnlen(password, APP_WIFI_PASSWORD_MAX_LEN + 1U);
    if (ssid_length > APP_WIFI_SSID_MAX_LEN ||
        password_length > APP_WIFI_PASSWORD_MAX_LEN ||
        (require_ssid && ssid_length == 0U)) {
        return false;
    }

    return password_length == 0U ||
           (password_length >= 8U && password_length <= 63U) ||
           (password_length == 64U && string_is_hex(password));
}

static void sanitize_network_config(void)
{
    size_t password_length = strlen(s_config.wifi_password);
    bool credentials_valid = wifi_credentials_are_valid(
        s_config.wifi_ssid,
        s_config.wifi_password,
        false);

    if (s_config.wifi_ssid[0] == '\0' && password_length != 0) {
        ESP_LOGE(TAG,
                 "WiFi password configured without an SSID; WiFi disabled");
        s_config.wifi_password[0] = '\0';
        s_configuration_valid = false;
    } else if (!credentials_valid) {
        ESP_LOGE(TAG,
                 "WiFi password must be empty, 8-63 characters, or a 64-digit hexadecimal PSK; WiFi disabled");
        s_config.wifi_ssid[0] = '\0';
        s_config.wifi_password[0] = '\0';
        s_configuration_valid = false;
    }

    if (s_config.comm_psk[0] != '\0' &&
        !comm_auth_key_is_valid(s_config.comm_psk)) {
        ESP_LOGE(TAG,
                 "communication PSK must be exactly 64 hexadecimal characters; network commands disabled");
        s_config.comm_psk[0] = '\0';
    }

}

static esp_err_t persist_effective_config(nvs_handle_t handle)
{
#define SAVE_CONFIG_VALUE(operation)          \
    do {                                      \
        esp_err_t save_err = (operation);     \
        if (save_err != ESP_OK) {             \
            return save_err;                  \
        }                                     \
    } while (0)

    SAVE_CONFIG_VALUE(nvs_set_str(handle, "wifi_ssid", s_config.wifi_ssid));
    SAVE_CONFIG_VALUE(nvs_set_str(handle, "wifi_pass", s_config.wifi_password));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "wifi_retry", s_config.wifi_retry_log_interval));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "tcp_port", s_config.tcp_server_port));
    SAVE_CONFIG_VALUE(nvs_set_str(handle, "comm_psk", s_config.comm_psk));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "status_ms", s_config.tcp_status_interval_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "reconnect_ms", s_config.tcp_reconnect_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "switch_ms", s_config.direction_switch_delay_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "failsafe_ms", s_config.motion_failsafe_timeout_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "limit_level", s_config.limit_active_level));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "limit_db_ms", s_config.limit_debounce_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "left_open_a", s_config.left_open_uses_a ? 1U : 0U));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "right_open_a", s_config.right_open_uses_a ? 1U : 0U));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "left_open_pwm", s_config.left_open_speed_percent));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "left_close_pwm", s_config.left_close_speed_percent));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "right_open_pwm", s_config.right_open_speed_percent));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "right_close_pwm", s_config.right_close_speed_percent));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "left_open_ms", s_config.left_open_timeout_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "left_close_ms", s_config.left_close_timeout_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "right_open_ms", s_config.right_open_timeout_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "right_close_ms", s_config.right_close_timeout_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "estop_enable", s_config.estop_enabled ? 1U : 0U));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "estop_gpio", s_config.estop_gpio));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "estop_level", s_config.estop_active_level));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "estop_db_ms", s_config.estop_debounce_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "current_enable", s_config.current_protection_enabled ? 1U : 0U));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "current_gpio", s_config.current_sense_gpio));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "base_samples", s_config.current_baseline_samples));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "base_spread", s_config.current_baseline_max_spread));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "start_blank_ms", s_config.current_startup_blank_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "over_raw", s_config.overcurrent_threshold_raw));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "pinch_raw", s_config.anti_pinch_threshold_raw));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "hard_raw", s_config.hard_overcurrent_threshold_raw));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "over_time_ms", s_config.overcurrent_duration_ms));
    SAVE_CONFIG_VALUE(nvs_set_u32(handle, "pinch_rev_ms", s_config.anti_pinch_reverse_ms));

#undef SAVE_CONFIG_VALUE
    return nvs_commit(handle);
}

void app_config_init(void)
{
    if (s_initialized) {
        return;
    }
    s_configuration_valid = true;

    copy_string(s_config.wifi_ssid,
                sizeof(s_config.wifi_ssid),
                CONFIG_DOOR_WIFI_SSID);
    copy_string(s_config.wifi_password,
                sizeof(s_config.wifi_password),
                CONFIG_DOOR_WIFI_PASSWORD);
    s_config.wifi_retry_log_interval = CONFIG_DOOR_WIFI_MAX_RETRY;

    s_config.tcp_server_port = CONFIG_DOOR_TCP_SERVER_PORT;
    copy_string(s_config.comm_psk,
                sizeof(s_config.comm_psk),
                CONFIG_DOOR_COMM_PSK);
    s_config.tcp_status_interval_ms = CONFIG_DOOR_TCP_STATUS_INTERVAL_MS;
    s_config.tcp_reconnect_ms = CONFIG_DOOR_TCP_RECONNECT_MS;
    s_config.direction_switch_delay_ms = CONFIG_DOOR_DIRECTION_SWITCH_DELAY_MS;
    s_config.motion_failsafe_timeout_ms = CONFIG_DOOR_MOTION_FAILSAFE_TIMEOUT_MS;
    s_config.limit_active_level = CONFIG_DOOR_LIMIT_ACTIVE_LEVEL;
    s_config.limit_debounce_ms = CONFIG_DOOR_LIMIT_DEBOUNCE_MS;
    s_config.right_door_enabled = CONFIG_DOOR_RIGHT_ENABLED != 0;
    s_config.left_open_uses_a = CONFIG_DOOR_LEFT_OPEN_USES_A != 0;
    s_config.right_open_uses_a = CONFIG_DOOR_RIGHT_OPEN_USES_A != 0;
    s_config.left_open_speed_percent = CONFIG_DOOR_LEFT_OPEN_SPEED_PERCENT;
    s_config.left_close_speed_percent = CONFIG_DOOR_LEFT_CLOSE_SPEED_PERCENT;
    s_config.right_open_speed_percent = CONFIG_DOOR_RIGHT_OPEN_SPEED_PERCENT;
    s_config.right_close_speed_percent = CONFIG_DOOR_RIGHT_CLOSE_SPEED_PERCENT;
    s_config.left_open_timeout_ms = CONFIG_DOOR_LEFT_OPEN_TIMEOUT_MS;
    s_config.left_close_timeout_ms = CONFIG_DOOR_LEFT_CLOSE_TIMEOUT_MS;
    s_config.right_open_timeout_ms = CONFIG_DOOR_RIGHT_OPEN_TIMEOUT_MS;
    s_config.right_close_timeout_ms = CONFIG_DOOR_RIGHT_CLOSE_TIMEOUT_MS;
    s_config.estop_enabled = CONFIG_DOOR_ESTOP_ENABLED != 0;
    s_config.estop_gpio = CONFIG_DOOR_ESTOP_GPIO;
    s_config.estop_active_level = CONFIG_DOOR_ESTOP_ACTIVE_LEVEL;
    s_config.estop_debounce_ms = CONFIG_DOOR_ESTOP_DEBOUNCE_MS;
    s_config.current_protection_enabled =
        CONFIG_DOOR_CURRENT_PROTECTION_ENABLED != 0;
    s_config.current_sense_gpio = CONFIG_DOOR_CURRENT_SENSE_GPIO;
    s_config.current_baseline_samples = CONFIG_DOOR_CURRENT_BASELINE_SAMPLES;
    s_config.current_baseline_max_spread =
        CONFIG_DOOR_CURRENT_BASELINE_MAX_SPREAD;
    s_config.current_startup_blank_ms =
        CONFIG_DOOR_CURRENT_STARTUP_BLANK_MS;
    s_config.overcurrent_threshold_raw =
        CONFIG_DOOR_OVERCURRENT_THRESHOLD_RAW;
    s_config.anti_pinch_threshold_raw =
        CONFIG_DOOR_ANTI_PINCH_THRESHOLD_RAW;
    s_config.hard_overcurrent_threshold_raw =
        CONFIG_DOOR_HARD_OVERCURRENT_THRESHOLD_RAW;
    s_config.overcurrent_duration_ms =
        CONFIG_DOOR_OVERCURRENT_DURATION_MS;
    s_config.anti_pinch_reverse_ms =
        CONFIG_DOOR_ANTI_PINCH_REVERSE_MS;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGE(TAG,
                 "NVS requires maintenance; automatic erase is disabled to preserve command history");
    }
    ESP_ERROR_CHECK(err);

    nvs_handle_t handle;
    err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        load_nvs_string(handle, "wifi_ssid",
                        s_config.wifi_ssid, sizeof(s_config.wifi_ssid));
        load_nvs_string(handle, "wifi_pass",
                        s_config.wifi_password, sizeof(s_config.wifi_password));
        load_nvs_u32(handle, "wifi_retry",
                     &s_config.wifi_retry_log_interval, 1, 100);
        load_nvs_u32(handle, "tcp_port",
                     &s_config.tcp_server_port, 1, 65535);
        load_nvs_string(handle, "comm_psk",
                        s_config.comm_psk, sizeof(s_config.comm_psk));
        load_nvs_u32(handle, "status_ms",
                     &s_config.tcp_status_interval_ms, 1000, 60000);
        load_nvs_u32(handle, "reconnect_ms",
                     &s_config.tcp_reconnect_ms, 1000, 60000);
        load_nvs_u32(handle, "switch_ms",
                     &s_config.direction_switch_delay_ms, 200, 5000);
        load_nvs_u32(handle, "failsafe_ms",
                     &s_config.motion_failsafe_timeout_ms, 0, 300000);
        load_nvs_u32(handle, "limit_level",
                     &s_config.limit_active_level, 0, 1);
        load_nvs_u32(handle, "limit_db_ms",
                     &s_config.limit_debounce_ms, 20, 50);

        uint32_t left_open_uses_a = s_config.left_open_uses_a ? 1U : 0U;
        uint32_t right_open_uses_a = s_config.right_open_uses_a ? 1U : 0U;
        load_nvs_u32(handle, "left_open_a",
                     &left_open_uses_a, 0, 1);
        load_nvs_u32(handle, "right_open_a",
                     &right_open_uses_a, 0, 1);
        s_config.left_open_uses_a = left_open_uses_a != 0U;
        s_config.right_open_uses_a = right_open_uses_a != 0U;

        load_nvs_u32(handle, "left_open_pwm",
                     &s_config.left_open_speed_percent, 1, 100);
        load_nvs_u32(handle, "left_close_pwm",
                     &s_config.left_close_speed_percent, 1, 100);
        load_nvs_u32(handle, "right_open_pwm",
                     &s_config.right_open_speed_percent, 1, 100);
        load_nvs_u32(handle, "right_close_pwm",
                     &s_config.right_close_speed_percent, 1, 100);
        load_nvs_u32(handle, "left_open_ms",
                     &s_config.left_open_timeout_ms, 1000, 60000);
        load_nvs_u32(handle, "left_close_ms",
                     &s_config.left_close_timeout_ms, 1000, 60000);
        load_nvs_u32(handle, "right_open_ms",
                     &s_config.right_open_timeout_ms, 1000, 60000);
        load_nvs_u32(handle, "right_close_ms",
                     &s_config.right_close_timeout_ms, 1000, 60000);

        uint32_t estop_enabled = s_config.estop_enabled ? 1U : 0U;
        uint32_t current_enabled =
            s_config.current_protection_enabled ? 1U : 0U;
        load_nvs_u32(handle, "estop_enable",
                     &estop_enabled, 0, 1);
        load_nvs_u32(handle, "estop_gpio",
                     &s_config.estop_gpio, 0, 48);
        load_nvs_u32(handle, "estop_level",
                     &s_config.estop_active_level, 0, 1);
        load_nvs_u32(handle, "estop_db_ms",
                     &s_config.estop_debounce_ms, 20, 50);
        load_nvs_u32(handle, "current_enable",
                     &current_enabled, 0, 1);
        s_config.estop_enabled = estop_enabled != 0U;
        s_config.current_protection_enabled = current_enabled != 0U;

        load_nvs_u32(handle, "current_gpio",
                     &s_config.current_sense_gpio, 1, 10);
        load_nvs_u32(handle, "base_samples",
                     &s_config.current_baseline_samples, 16, 256);
        load_nvs_u32(handle, "base_spread",
                     &s_config.current_baseline_max_spread, 10, 1000);
        load_nvs_u32(handle, "start_blank_ms",
                     &s_config.current_startup_blank_ms, 200, 300);
        load_nvs_u32(handle, "over_raw",
                     &s_config.overcurrent_threshold_raw, 1, 4095);
        load_nvs_u32(handle, "pinch_raw",
                     &s_config.anti_pinch_threshold_raw, 1, 4095);
        load_nvs_u32(handle, "hard_raw",
                     &s_config.hard_overcurrent_threshold_raw, 1, 4095);
        load_nvs_u32(handle, "over_time_ms",
                     &s_config.overcurrent_duration_ms, 10, 1000);
        load_nvs_u32(handle, "pinch_rev_ms",
                     &s_config.anti_pinch_reverse_ms, 500, 1000);
        ESP_LOGI(TAG, "runtime configuration loaded from NVS");
    } else {
        ESP_LOGE(TAG, "NVS namespace %s open failed: %s",
                  NVS_NAMESPACE,
                  esp_err_to_name(err));
        ESP_ERROR_CHECK(err);
        return;
    }

    sanitize_network_config();
    sanitize_effective_config();
    err = persist_effective_config(handle);
    nvs_close(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "effective configuration could not be saved to NVS: %s",
                 esp_err_to_name(err));
    }
    ESP_ERROR_CHECK(err);

    s_initialized = true;
    ESP_LOGI(TAG,
             "config ready: valid=%s, auth=%s, WiFi SSID=%s, TCP discovery=UDP:%u/TCP:%lu, right_door=%s",
             s_configuration_valid ? "yes" : "no",
             app_config_comm_auth_ready() ? "ready" : "not_configured",
             s_config.wifi_ssid[0] != '\0' ? s_config.wifi_ssid : "<empty>",
             5000U,
             (unsigned long)s_config.tcp_server_port,
             s_config.right_door_enabled ? "enabled" : "disabled");
}

const app_config_t *app_config_get(void)
{
    return &s_config;
}

bool app_config_is_valid(void)
{
    return s_initialized && s_configuration_valid;
}

esp_err_t app_config_save_network(const char *ssid, const char *password)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!wifi_credentials_are_valid(ssid, password, true)) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_str(handle, "wifi_ssid", ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(handle, "wifi_pass", password);
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t app_config_clear_network_override(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }

    esp_err_t ssid_err = nvs_erase_key(handle, "wifi_ssid");
    esp_err_t password_err = nvs_erase_key(handle, "wifi_pass");
    if (ssid_err != ESP_OK && ssid_err != ESP_ERR_NVS_NOT_FOUND) {
        err = ssid_err;
    } else if (password_err != ESP_OK &&
               password_err != ESP_ERR_NVS_NOT_FOUND) {
        err = password_err;
    } else {
        err = nvs_commit(handle);
    }

    nvs_close(handle);
    return err;
}

esp_err_t app_config_save_comm_psk(const char *psk_hex)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!comm_auth_key_is_valid(psk_hex)) {
        return ESP_ERR_INVALID_ARG;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_str(handle, "comm_psk", psk_hex);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

esp_err_t app_config_clear_comm_psk(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_erase_key(handle, "comm_psk");
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

bool app_config_comm_auth_ready(void)
{
    return comm_auth_key_is_valid(s_config.comm_psk);
}
