#include "right_door.h"

#include "app_config.h"

/*
 * 右门硬件接线：
 * GPIO4 = PWM 调速
 * GPIO5 = A 方向控制
 * GPIO6 = B 方向控制
 * GPIO10 = 开门限位，NC 常闭
 * GPIO11 = 关门限位，NC 常闭
 */
#define RIGHT_PWM_GPIO GPIO_NUM_4
#define RIGHT_A_GPIO GPIO_NUM_5
#define RIGHT_B_GPIO GPIO_NUM_6
#define RIGHT_OPEN_LIMIT_GPIO GPIO_NUM_10
#define RIGHT_CLOSE_LIMIT_GPIO GPIO_NUM_11
#define RIGHT_PWM_CHANNEL LEDC_CHANNEL_1

/* 方向、速度和超时由 app_config 的 menuconfig/NVS 参数提供。 */

door_t g_right_door = {
    .name = "RIGHT",
    .pwm_gpio = RIGHT_PWM_GPIO,
    .a_gpio = RIGHT_A_GPIO,
    .b_gpio = RIGHT_B_GPIO,
    .open_limit_gpio = RIGHT_OPEN_LIMIT_GPIO,
    .close_limit_gpio = RIGHT_CLOSE_LIMIT_GPIO,
    .pwm_channel = RIGHT_PWM_CHANNEL,
};

static door_action_t s_right_open_action = {
    .name = "OPEN",
    .limit_gpio = RIGHT_OPEN_LIMIT_GPIO,
};

static door_action_t s_right_close_action = {
    .name = "CLOSE",
    .limit_gpio = RIGHT_CLOSE_LIMIT_GPIO,
};

const door_action_t *right_door_open_action(void)
{
    const app_config_t *config = app_config_get();
    s_right_open_action.speed_percent =
        (int)config->right_open_speed_percent;
    s_right_open_action.a_level = config->right_open_uses_a ? 1 : 0;
    s_right_open_action.b_level = config->right_open_uses_a ? 0 : 1;
    s_right_open_action.timeout_ms =
        (int)config->right_open_timeout_ms;
    return &s_right_open_action;
}

const door_action_t *right_door_close_action(void)
{
    const app_config_t *config = app_config_get();
    s_right_close_action.speed_percent =
        (int)config->right_close_speed_percent;
    s_right_close_action.a_level = config->right_open_uses_a ? 0 : 1;
    s_right_close_action.b_level = config->right_open_uses_a ? 1 : 0;
    s_right_close_action.timeout_ms =
        (int)config->right_close_timeout_ms;
    return &s_right_close_action;
}
