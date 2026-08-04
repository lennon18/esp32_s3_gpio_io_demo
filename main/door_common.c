#include "door_common.h"

#include <stdatomic.h>

#include "esp_err.h"
#include "esp_log.h"

static const char *TAG = "door_common";

static atomic_bool s_stop_requested = ATOMIC_VAR_INIT(false);

int door_speed_percent_to_duty(int percent)
{
    if (percent < 0) {
        percent = 0;
    } else if (percent > 100) {
        percent = 100;
    }

    return (DOOR_PWM_MAX_DUTY * percent) / 100;
}

void door_request_stop(void)
{
    atomic_store(&s_stop_requested, true);
}

void door_clear_stop_request(void)
{
    atomic_store(&s_stop_requested, false);
}

bool door_stop_requested(void)
{
    return atomic_load(&s_stop_requested);
}

bool door_limit_is_active(gpio_num_t gpio)
{
    return gpio_get_level(gpio) == DOOR_LIMIT_ACTIVE_LEVEL;
}

void door_set_motor(door_t *door, int pwm_duty, int a_level, int b_level)
{
    if (pwm_duty < 0) {
        pwm_duty = 0;
    } else if (pwm_duty > DOOR_PWM_MAX_DUTY) {
        pwm_duty = DOOR_PWM_MAX_DUTY;
    }

    a_level = a_level ? 1 : 0;
    b_level = b_level ? 1 : 0;

    /* 同一电机的两个方向输入绝不能同时有效。 */
    if (pwm_duty > 0 && a_level == 1 && b_level == 1) {
        ESP_LOGE(TAG, "%s invalid direction: A and B are both active", door->name);
        pwm_duty = 0;
        a_level = 0;
        b_level = 0;
    }

    door->pwm_duty = pwm_duty;
    door->a_level = a_level;
    door->b_level = b_level;

    /* 先设置方向，再输出 PWM，避免电机短暂按旧方向启动。 */
    ESP_ERROR_CHECK(gpio_set_level(door->a_gpio, door->a_level));
    ESP_ERROR_CHECK(gpio_set_level(door->b_gpio, door->b_level));

    /*
     * 满速测试时不输出 PWM 波形，直接让 PWM 脚保持高电平。
     * 如果满速仍然抖动，就基本可以排除 PWM 频率导致的问题。
     */
    if (door->pwm_duty >= DOOR_PWM_MAX_DUTY) {
        ESP_ERROR_CHECK(ledc_stop(DOOR_PWM_MODE, door->pwm_channel, 1));
    } else {
        ESP_ERROR_CHECK(ledc_set_duty(DOOR_PWM_MODE, door->pwm_channel, (uint32_t)door->pwm_duty));
        ESP_ERROR_CHECK(ledc_update_duty(DOOR_PWM_MODE, door->pwm_channel));
    }
}

void door_stop(door_t *door)
{
    /*
     * 硬停止：PWM 和 A/B 方向脚全部拉低。
     * 这块电机驱动板不能只靠 PWM=0 停机，否则可能继续运动。
     */
    door->pwm_duty = 0;
    door->a_level = 0;
    door->b_level = 0;

    ESP_ERROR_CHECK(ledc_stop(DOOR_PWM_MODE, door->pwm_channel, 0));
    ESP_ERROR_CHECK(gpio_set_level(door->a_gpio, 0));
    ESP_ERROR_CHECK(gpio_set_level(door->b_gpio, 0));
}

void door_stop_all(door_t *left, door_t *right)
{
    /*
     * 同时停止左右电机：先把两个 PWM 都关掉，再拉低所有方向脚。
     * 这样可以减少左门先停、右门仍然带电时产生的抖动。
     */
    left->pwm_duty = 0;
    left->a_level = 0;
    left->b_level = 0;
    right->pwm_duty = 0;
    right->a_level = 0;
    right->b_level = 0;

    ESP_ERROR_CHECK(ledc_stop(DOOR_PWM_MODE, left->pwm_channel, 0));
    ESP_ERROR_CHECK(ledc_stop(DOOR_PWM_MODE, right->pwm_channel, 0));

    ESP_ERROR_CHECK(gpio_set_level(left->a_gpio, 0));
    ESP_ERROR_CHECK(gpio_set_level(left->b_gpio, 0));
    ESP_ERROR_CHECK(gpio_set_level(right->a_gpio, 0));
    ESP_ERROR_CHECK(gpio_set_level(right->b_gpio, 0));
}

static void configure_pwm_channel(const door_t *door)
{
    ledc_channel_config_t channel = {
        .gpio_num = door->pwm_gpio,
        .speed_mode = DOOR_PWM_MODE,
        .channel = door->pwm_channel,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = DOOR_PWM_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

void door_hw_init(door_t *left, door_t *right)
{
    gpio_config_t dir_gpio = {
        .pin_bit_mask = (1ULL << left->a_gpio) |
                        (1ULL << left->b_gpio) |
                        (1ULL << right->a_gpio) |
                        (1ULL << right->b_gpio),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dir_gpio));

    ledc_timer_config_t pwm_timer = {
        .speed_mode = DOOR_PWM_MODE,
        .timer_num = DOOR_PWM_TIMER,
        .duty_resolution = DOOR_PWM_RESOLUTION,
        .freq_hz = DOOR_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&pwm_timer));

    configure_pwm_channel(left);
    configure_pwm_channel(right);

    gpio_config_t limit_gpio = {
        .pin_bit_mask = (1ULL << left->open_limit_gpio) |
                        (1ULL << left->close_limit_gpio) |
                        (1ULL << right->open_limit_gpio) |
                        (1ULL << right->close_limit_gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&limit_gpio));
}
