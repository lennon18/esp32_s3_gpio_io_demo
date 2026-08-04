#pragma once

#include <stdbool.h>

#include "driver/gpio.h"
#include "driver/ledc.h"

/*
 * 公共电机控制参数。
 * 10 位 PWM 分辨率对应占空比 0..1023。
 */
#define DOOR_PWM_TIMER LEDC_TIMER_0
#define DOOR_PWM_MODE LEDC_LOW_SPEED_MODE
#define DOOR_PWM_FREQ_HZ 20000
#define DOOR_PWM_RESOLUTION LEDC_TIMER_10_BIT
#define DOOR_PWM_MAX_DUTY 1023

/* 电机软启动参数：每 40ms 增加 10% PWM，减少启动瞬间抖动。 */
#define DOOR_SOFT_START_STEP_PERCENT 10
#define DOOR_SOFT_START_STEP_MS 40

/*
 * NC 常闭限位接线：
 * COM -> GND，NC -> GPIO，ESP32 内部开启上拉。
 * 未按下读 0，按下后 NC 断开，GPIO 被上拉读 1。
 */
#define DOOR_LIMIT_ACTIVE_LEVEL 1
#define DOOR_LIMIT_DEBOUNCE_MS 50
#define DOOR_LIMIT_POLL_MS 10
#define DOOR_LIMIT_WATCH_POLL_MS 20

typedef struct {
    /* 固定硬件配置。 */
    const char *name;
    gpio_num_t pwm_gpio;
    gpio_num_t a_gpio;
    gpio_num_t b_gpio;
    gpio_num_t open_limit_gpio;
    gpio_num_t close_limit_gpio;
    ledc_channel_t pwm_channel;

    /* 最近一次输出状态，用于 status 日志。 */
    int pwm_duty;
    int a_level;
    int b_level;
} door_t;

typedef struct {
    const char *name;
    int speed_percent;
    int a_level;
    int b_level;
    gpio_num_t limit_gpio;
    int timeout_ms;
} door_action_t;

void door_hw_init(door_t *left, door_t *right);

void door_request_stop(void);
void door_clear_stop_request(void);
bool door_stop_requested(void);

bool door_limit_is_active(gpio_num_t gpio);

int door_speed_percent_to_duty(int percent);
void door_set_motor(door_t *door, int pwm_duty, int a_level, int b_level);
void door_stop(door_t *door);
void door_stop_all(door_t *left, door_t *right);
