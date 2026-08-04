#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "command_router.h"
#include "door_common.h"
#include "door_controller.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "left_door.h"
#include "mqtt_comm.h"
#include "oled_display.h"
#include "right_door.h"
#include "wifi_sta.h"

/*
 * main.c 只负责编排模块：
 * 1. 初始化配置、GPIO/PWM、OLED 和安全控制器；
 * 2. 启动 Wi-Fi、MQTT；
 * 3. 把串口文本交给统一命令路由。
 *
 * 电机动作、安全互锁、MQTT JSON 和状态上报分别由独立模块负责。
 */

static const char *TAG = "door_main";

#define SERIAL_COMMAND_MAX_LEN 95
#define SERIAL_TASK_STACK 4096
#define SERIAL_TASK_PRIORITY 5

static void print_serial_help(void)
{
    ESP_LOGI(TAG,
             "commands: status, lopen, lclose, ropen, rclose, stop, reset, oledtest");
    ESP_LOGI(TAG,
             "safety: open/close dual-door commands are disabled; only one motor may run");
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
            ESP_LOGI(TAG, "serial input: %s", line);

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
    /* 上电第一原则：先配置硬件并确保两路电机输出全部为停止。 */
    app_config_init();
    door_hw_init(&g_left_door, &g_right_door);
    door_stop_all(&g_left_door, &g_right_door);

    oled_display_init();
    oled_display_show_message("门控系统", "准备就绪", "等待命令");

    /*
     * 控制器初始化时只读取四个限位确定初始状态，
     * 不会在上电后自动执行开门或关门。
     */
    command_router_init();

    wifi_sta_start();
    mqtt_comm_start(command_router_handle_mqtt);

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
