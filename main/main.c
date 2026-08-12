#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "cJSON.h"
#include "command_router.h"
#include "door_common.h"
#include "door_controller.h"
#include "door_safety.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "left_door.h"
#include "oled_display.h"
#include "right_door.h"
#include "tcp_comm.h"
#include "wifi_sta.h"

/*
 * main.c 只负责编排模块：
 * 1. 初始化配置、GPIO/PWM、OLED 和安全控制器；
 * 2. 启动 Wi-Fi、机器人 TCP 长连接；
 * 3. 把串口文本交给统一命令路由。
 *
 * 电机动作、安全互锁、TCP JSON 和状态上报分别由独立模块负责。
 */

static const char *TAG = "door_main";

#define SERIAL_COMMAND_MAX_LEN 255
#define SERIAL_TASK_STACK 4096
#define SERIAL_TASK_PRIORITY 5

static void print_serial_help(void)
{
    ESP_LOGI(TAG,
             "commands: status, netstatus, netcfg show|set|reset|auth|auth-reset, safety, open_left, close_left, open_right, close_right, open_all, close_all, stop, reset, oledtest");
    if (app_config_get()->right_door_enabled) {
        ESP_LOGI(TAG,
                 "dual-door mode: left=GPIO1/2/3 limits=GPIO8/9, right=GPIO4/5/6 limits=GPIO10/11");
    } else {
        ESP_LOGI(TAG,
                 "left-door mode: right motor and GPIO10/11 limits are disabled");
    }
}

static void restart_after_network_change(void)
{
    ESP_LOGI(TAG, "network configuration saved; restarting controller");
    vTaskDelay(pdMS_TO_TICKS(200));
    esp_restart();
}

static bool handle_network_config_command(const char *line)
{
    if (strcmp(line, "netcfg show") == 0) {
        const app_config_t *config = app_config_get();
        ESP_LOGI(TAG,
                 "network config: ssid=%s, password=%s, auth=%s, tcp_state=%s",
                 config->wifi_ssid[0] != '\0' ? config->wifi_ssid : "<empty>",
                 config->wifi_password[0] != '\0' ? "configured" : "open",
                 app_config_comm_auth_ready() ? "configured" : "not_configured",
                 tcp_comm_state_name(tcp_comm_get_state()));
        return true;
    }

    if (strcmp(line, "netcfg reset") == 0) {
        if (door_controller_is_busy()) {
            ESP_LOGW(TAG, "network reset rejected while a door is moving");
            return true;
        }

        esp_err_t err = app_config_clear_network_override();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "network reset failed: %s", esp_err_to_name(err));
            return true;
        }
        restart_after_network_change();
        return true;
    }

    if (strcmp(line, "netcfg auth-reset") == 0) {
        if (door_controller_is_busy()) {
            ESP_LOGW(TAG, "authentication reset rejected while a door is moving");
            return true;
        }

        esp_err_t err = app_config_clear_comm_psk();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "authentication reset failed: %s", esp_err_to_name(err));
            return true;
        }
        restart_after_network_change();
        return true;
    }

    static const char auth_prefix[] = "netcfg auth ";
    if (strncmp(line, auth_prefix, sizeof(auth_prefix) - 1U) == 0) {
        if (door_controller_is_busy()) {
            ESP_LOGW(TAG, "authentication update rejected while a door is moving");
            return true;
        }

        const char *json = line + sizeof(auth_prefix) - 1U;
        cJSON *root = cJSON_Parse(json);
        const cJSON *psk = root != NULL
                               ? cJSON_GetObjectItemCaseSensitive(root, "psk")
                               : NULL;
        if (!cJSON_IsObject(root) || !cJSON_IsString(psk)) {
            ESP_LOGE(TAG,
                     "usage: netcfg auth {\"psk\":\"64 hexadecimal characters\"}");
            cJSON_Delete(root);
            return true;
        }

        esp_err_t err = app_config_save_comm_psk(cJSON_GetStringValue(psk));
        cJSON_Delete(root);
        if (err != ESP_OK) {
            ESP_LOGE(TAG,
                     "authentication key rejected: expected 64 hexadecimal characters: %s",
                     esp_err_to_name(err));
            return true;
        }
        restart_after_network_change();
        return true;
    }

    static const char prefix[] = "netcfg set ";
    if (strncmp(line, prefix, sizeof(prefix) - 1U) != 0) {
        return false;
    }

    if (door_controller_is_busy()) {
        ESP_LOGW(TAG, "network update rejected while a door is moving");
        return true;
    }

    const char *json = line + sizeof(prefix) - 1U;
    cJSON *root = cJSON_Parse(json);
    const cJSON *ssid = root != NULL
                            ? cJSON_GetObjectItemCaseSensitive(root, "ssid")
                            : NULL;
    const cJSON *password = root != NULL
                                ? cJSON_GetObjectItemCaseSensitive(root,
                                                                   "password")
                                : NULL;
    if (!cJSON_IsObject(root) || !cJSON_IsString(ssid) ||
        !cJSON_IsString(password)) {
        ESP_LOGE(TAG,
                 "usage: netcfg set {\"ssid\":\"Router24G\",\"password\":\"12345678\"}");
        cJSON_Delete(root);
        return true;
    }

    esp_err_t err = app_config_save_network(cJSON_GetStringValue(ssid),
                                             cJSON_GetStringValue(password));
    cJSON_Delete(root);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "network update rejected: invalid SSID/password or NVS error: %s",
                 esp_err_to_name(err));
        return true;
    }

    restart_after_network_change();
    return true;
}

static void serial_command_task(void *arg)
{
    (void)arg;

    char line[SERIAL_COMMAND_MAX_LEN + 1];
    size_t length = 0;
    bool last_was_cr = false;

    print_serial_help();

    while (1) {
        int character = fgetc(stdin);
        if (character == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (character == '\r' || character == '\n') {
            if (character == '\n' && last_was_cr) {
                last_was_cr = false;
                continue;
            }

            last_was_cr = character == '\r';
            if (length == 0) {
                continue;
            }

            line[length] = '\0';
            length = 0;
            if (strncmp(line, "netcfg", 6U) == 0 ||
                strstr(line, "\"password\"") != NULL) {
                ESP_LOGI(TAG, "serial input: netcfg command <credentials redacted>");
            } else {
                ESP_LOGI(TAG, "serial input: %s", line);
            }

            if (handle_network_config_command(line)) {
                continue;
            }

            if (strcmp(line, "oledtest") == 0 ||
                strcmp(line, "displaytest") == 0) {
                if (door_controller_is_busy()) {
                    ESP_LOGW(TAG,
                             "OLED test rejected while a door is moving");
                } else {
                    door_controller_stop_now();
                    oled_display_run_self_test();
                }
                continue;
            }

            if (strcmp(line, "netstatus") == 0) {
                ESP_LOGI(TAG,
                         "network: wifi=%s, tcp=%s, tcp_state=%s, discovery_udp=%u, default_tcp=%u, config_valid=%s, auth=%s",
                         wifi_sta_is_connected() ? "connected" : "disconnected",
                         tcp_comm_is_connected() ? "ready" : "not_ready",
                         tcp_comm_state_name(tcp_comm_get_state()),
                         TCP_COMM_DISCOVERY_PORT,
                         TCP_COMM_DEFAULT_TCP_PORT,
                         app_config_is_valid() ? "yes" : "no",
                         app_config_comm_auth_ready() ? "configured" : "not_configured");
                continue;
            }

            if (strcmp(line, "safety") == 0) {
                if (door_controller_is_busy()) {
                    ESP_LOGW(TAG, "safety diagnostic rejected while a door is moving");
                    continue;
                }

                int current_delta = 0;
                esp_err_t current_result =
                    door_safety_read_current_delta(&current_delta);
                ESP_LOGI(TAG,
                         "safety: config_valid=%s, estop_ready=%s, estop_active=%s, current_ready=%s, baseline=%d, delta=%d, read=%s",
                         app_config_is_valid() ? "yes" : "no",
                         door_safety_estop_is_ready() ? "yes" : "no",
                         door_safety_estop_is_active() ? "yes" : "no",
                         door_safety_current_is_ready() ? "yes" : "no",
                         door_safety_current_baseline_raw(),
                         current_delta,
                         esp_err_to_name(current_result));
                continue;
            }

            if (!command_router_handle_serial(line)) {
                ESP_LOGW(TAG, "unknown command: %s", line);
                print_serial_help();
            }
            continue;
        }

        last_was_cr = false;

        if (character == '\b' || character == 0x7F) {
            if (length > 0) {
                length--;
            }
            continue;
        }

        if (length < SERIAL_COMMAND_MAX_LEN) {
            line[length++] = (char)character;
        } else {
            length = 0;
            ESP_LOGW(TAG, "serial command too long, dropped");
        }
    }
}

void app_main(void)
{
    /* 上电第一原则：先确保当前电机输出停止，再做可能耗时的 NVS 初始化。 */
    door_hw_init_pair(&g_left_door, &g_right_door);
    door_stop(&g_left_door);
    door_stop(&g_right_door);
    app_config_init();
    door_safety_init(&g_left_door, &g_right_door);

    oled_display_init();
    oled_display_show_message("门控系统", "准备就绪", "等待命令");

    /*
     * 控制器初始化时只读取四个限位确定初始状态，
     * 不会在上电后自动执行开门或关门。
     */
    command_router_init();

    wifi_sta_start();
    tcp_comm_start(command_router_handle_tcp);

    BaseType_t created = xTaskCreate(serial_command_task,
                                     "serial_command",
                                     SERIAL_TASK_STACK,
                                     NULL,
                                     SERIAL_TASK_PRIORITY,
                                     NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_LOGI(TAG, "medicine cabinet controller started");

    /* 业务由各 FreeRTOS 任务执行，app_main 保持存活即可。 */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
