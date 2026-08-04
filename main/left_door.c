#include "left_door.h"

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

/* 左门速度和运行时间在这里改。速度范围 0~100，时间单位 ms。 */
#define LEFT_OPEN_SPEED_PERCENT 100
#define LEFT_CLOSE_SPEED_PERCENT 100
#define LEFT_OPEN_RUN_MS 8000
#define LEFT_CLOSE_RUN_MS 8000

/* 如果左门实际方向反了，只交换对应动作的 A/B 电平。 */
#define LEFT_OPEN_A_LEVEL 1
#define LEFT_OPEN_B_LEVEL 0
#define LEFT_CLOSE_A_LEVEL 0
#define LEFT_CLOSE_B_LEVEL 1

door_t g_left_door = {
    .name = "LEFT",
    .pwm_gpio = LEFT_PWM_GPIO,
    .a_gpio = LEFT_A_GPIO,
    .b_gpio = LEFT_B_GPIO,
    .open_limit_gpio = LEFT_OPEN_LIMIT_GPIO,
    .close_limit_gpio = LEFT_CLOSE_LIMIT_GPIO,
    .pwm_channel = LEFT_PWM_CHANNEL,
};

static const door_action_t s_left_open_action = {
    .name = "OPEN",
    .speed_percent = LEFT_OPEN_SPEED_PERCENT,
    .a_level = LEFT_OPEN_A_LEVEL,
    .b_level = LEFT_OPEN_B_LEVEL,
    .limit_gpio = LEFT_OPEN_LIMIT_GPIO,
    .timeout_ms = LEFT_OPEN_RUN_MS,
};

static const door_action_t s_left_close_action = {
    .name = "CLOSE",
    .speed_percent = LEFT_CLOSE_SPEED_PERCENT,
    .a_level = LEFT_CLOSE_A_LEVEL,
    .b_level = LEFT_CLOSE_B_LEVEL,
    .limit_gpio = LEFT_CLOSE_LIMIT_GPIO,
    .timeout_ms = LEFT_CLOSE_RUN_MS,
};

const door_action_t *left_door_open_action(void)
{
    return &s_left_open_action;
}

const door_action_t *left_door_close_action(void)
{
    return &s_left_close_action;
}
