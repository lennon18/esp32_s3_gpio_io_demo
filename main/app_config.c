#include "app_config.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "app_config";
static const char *NVS_NAMESPACE = "door_cfg";

static app_config_t s_config;
static bool s_initialized;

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
        return;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS key %s read failed: %s", key, esp_err_to_name(err));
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
        return;
    }
    if (loaded < minimum || loaded > maximum) {
        ESP_LOGW(TAG, "NVS key %s=%lu is outside allowed range, ignored",
                 key,
                 (unsigned long)loaded);
        return;
    }

    *value = loaded;
}

void app_config_init(void)
{
    if (s_initialized) {
        return;
    }

    copy_string(s_config.wifi_ssid,
                sizeof(s_config.wifi_ssid),
                CONFIG_DOOR_WIFI_SSID);
    copy_string(s_config.wifi_password,
                sizeof(s_config.wifi_password),
                CONFIG_DOOR_WIFI_PASSWORD);
    s_config.wifi_retry_log_interval = CONFIG_DOOR_WIFI_MAX_RETRY;

    copy_string(s_config.mqtt_broker_uri,
                sizeof(s_config.mqtt_broker_uri),
                CONFIG_DOOR_MQTT_BROKER_URI);
    copy_string(s_config.mqtt_username,
                sizeof(s_config.mqtt_username),
                CONFIG_DOOR_MQTT_USERNAME);
    copy_string(s_config.mqtt_password,
                sizeof(s_config.mqtt_password),
                CONFIG_DOOR_MQTT_PASSWORD);
    copy_string(s_config.device_id,
                sizeof(s_config.device_id),
                CONFIG_DOOR_DEVICE_ID);
    s_config.mqtt_status_interval_ms = CONFIG_DOOR_MQTT_STATUS_INTERVAL_MS;
    s_config.mqtt_reconnect_ms = CONFIG_DOOR_MQTT_RECONNECT_MS;
    s_config.direction_switch_delay_ms = CONFIG_DOOR_DIRECTION_SWITCH_DELAY_MS;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    nvs_handle_t handle;
    err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        load_nvs_string(handle, "wifi_ssid",
                        s_config.wifi_ssid, sizeof(s_config.wifi_ssid));
        load_nvs_string(handle, "wifi_pass",
                        s_config.wifi_password, sizeof(s_config.wifi_password));
        load_nvs_string(handle, "mqtt_uri",
                        s_config.mqtt_broker_uri, sizeof(s_config.mqtt_broker_uri));
        load_nvs_string(handle, "mqtt_user",
                        s_config.mqtt_username, sizeof(s_config.mqtt_username));
        load_nvs_string(handle, "mqtt_pass",
                        s_config.mqtt_password, sizeof(s_config.mqtt_password));
        load_nvs_string(handle, "device_id",
                        s_config.device_id, sizeof(s_config.device_id));
        load_nvs_u32(handle, "status_ms",
                     &s_config.mqtt_status_interval_ms, 1000, 60000);
        load_nvs_u32(handle, "switch_ms",
                     &s_config.direction_switch_delay_ms, 200, 5000);
        nvs_close(handle);
        ESP_LOGI(TAG, "runtime configuration loaded from NVS");
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "NVS namespace %s open failed: %s",
                 NVS_NAMESPACE,
                 esp_err_to_name(err));
    }

    if (s_config.device_id[0] == '\0') {
        copy_string(s_config.device_id,
                    sizeof(s_config.device_id),
                    "medicine_cabinet_01");
    }

    s_initialized = true;
    ESP_LOGI(TAG,
             "config ready: device_id=%s, WiFi SSID=%s, MQTT=%s",
             s_config.device_id,
             s_config.wifi_ssid[0] != '\0' ? s_config.wifi_ssid : "<empty>",
             s_config.mqtt_broker_uri[0] != '\0' ? s_config.mqtt_broker_uri : "<disabled>");
}

const app_config_t *app_config_get(void)
{
    return &s_config;
}
