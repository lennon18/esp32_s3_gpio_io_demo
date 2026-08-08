#include "left_door.h"

#include "app_config.h"

/*
 * 左门硬件接线：
 * GPIO1 = PWM 调速
 * GPIO2 = A 方向控制
 * GPIO3 = B 方向控制
 * GPIO8 = 开门限位，NC 常闭
 * GPIO9 = 关门限位，NC 常闭
 */
#define LEFT_PWM_GPIO GPIO_NUM_1
#define LEFT_A_GPIO GPIO_NUM_2
#define LEFT_B_GPIO GPIO_NUM_3
#define LEFT_OPEN_LIMIT_GPIO GPIO_NUM_8
#define LEFT_CLOSE_LIMIT_GPIO GPIO_NUM_9
#define LEFT_PWM_CHANNEL LEDC_CHANNEL_0

/* 方向、速度和超时由 app_config 的 menuconfig/NVS 参数提供。 */

door_t g_left_door = {
    .name = "LEFT",
    .pwm_gpio = LEFT_PWM_GPIO,
    .a_gpio = LEFT_A_GPIO,
    .b_gpio = LEFT_B_GPIO,
    .open_limit_gpio = LEFT_OPEN_LIMIT_GPIO,
    .close_limit_gpio = LEFT_CLOSE_LIMIT_GPIO,
    .pwm_channel = LEFT_PWM_CHANNEL,
};

static door_action_t s_left_open_action = {
    .name = "OPEN",
    .limit_gpio = LEFT_OPEN_LIMIT_GPIO,
};

static door_action_t s_left_close_action = {
    .name = "CLOSE",
    .limit_gpio = LEFT_CLOSE_LIMIT_GPIO,
};

const door_action_t *left_door_open_action(void)
{
    const app_config_t *config = app_config_get();
    s_left_open_action.speed_percent =
        (int)config->left_open_speed_percent;
    s_left_open_action.a_level = config->left_open_uses_a ? 1 : 0;
    s_left_open_action.b_level = config->left_open_uses_a ? 0 : 1;
    s_left_open_action.timeout_ms =
        (int)config->left_open_timeout_ms;
    return &s_left_open_action;
}

const door_action_t *left_door_close_action(void)
{
    const app_config_t *config = app_config_get();
    s_left_close_action.speed_percent =
        (int)config->left_close_speed_percent;
    s_left_close_action.a_level = config->left_open_uses_a ? 0 : 1;
    s_left_close_action.b_level = config->left_open_uses_a ? 1 : 0;
    s_left_close_action.timeout_ms =
        (int)config->left_close_timeout_ms;
    return &s_left_close_action;
}
