#include "right_door.h"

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

/* 右门速度和运行时间在这里改。速度范围 0~100，时间单位 ms。 */
#define RIGHT_OPEN_SPEED_PERCENT 100
#define RIGHT_CLOSE_SPEED_PERCENT 100
#define RIGHT_OPEN_RUN_MS 8000
#define RIGHT_CLOSE_RUN_MS 8000

/* 如果右门实际方向反了，只交换对应动作的 A/B 电平。 */
#define RIGHT_OPEN_A_LEVEL 1
#define RIGHT_OPEN_B_LEVEL 0
#define RIGHT_CLOSE_A_LEVEL 0
#define RIGHT_CLOSE_B_LEVEL 1

door_t g_right_door = {
    .name = "RIGHT",
    .pwm_gpio = RIGHT_PWM_GPIO,
    .a_gpio = RIGHT_A_GPIO,
    .b_gpio = RIGHT_B_GPIO,
    .open_limit_gpio = RIGHT_OPEN_LIMIT_GPIO,
    .close_limit_gpio = RIGHT_CLOSE_LIMIT_GPIO,
    .pwm_channel = RIGHT_PWM_CHANNEL,
};

static const door_action_t s_right_open_action = {
    .name = "OPEN",
    .speed_percent = RIGHT_OPEN_SPEED_PERCENT,
    .a_level = RIGHT_OPEN_A_LEVEL,
    .b_level = RIGHT_OPEN_B_LEVEL,
    .limit_gpio = RIGHT_OPEN_LIMIT_GPIO,
    .timeout_ms = RIGHT_OPEN_RUN_MS,
};

static const door_action_t s_right_close_action = {
    .name = "CLOSE",
    .speed_percent = RIGHT_CLOSE_SPEED_PERCENT,
    .a_level = RIGHT_CLOSE_A_LEVEL,
    .b_level = RIGHT_CLOSE_B_LEVEL,
    .limit_gpio = RIGHT_CLOSE_LIMIT_GPIO,
    .timeout_ms = RIGHT_CLOSE_RUN_MS,
};

const door_action_t *right_door_open_action(void)
{
    return &s_right_open_action;
}

const door_action_t *right_door_close_action(void)
{
    return &s_right_close_action;
}
