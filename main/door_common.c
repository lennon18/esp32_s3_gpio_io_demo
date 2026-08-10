#include "door_common.h"

#include <stdatomic.h>

#include "app_config.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "door_common";

static atomic_bool s_stop_requested = ATOMIC_VAR_INIT(false);
static SemaphoreHandle_t s_motor_mutex;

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
    return gpio_get_level(gpio) ==
           (int)app_config_get()->limit_active_level;
}

void door_set_motor(door_t *door, int pwm_duty, int a_level, int b_level)
{
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);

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

    if (pwm_duty > 0 && door_stop_requested()) {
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

    xSemaphoreGive(s_motor_mutex);
}

void door_stop(door_t *door)
{
    xSemaphoreTake(s_motor_mutex, portMAX_DELAY);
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
    xSemaphoreGive(s_motor_mutex);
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

static void ensure_motor_mutex(void)
{
    if (s_motor_mutex == NULL) {
        s_motor_mutex = xSemaphoreCreateMutex();
        ESP_ERROR_CHECK(s_motor_mutex == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    }
}

static uint64_t door_dir_pin_mask(const door_t *door)
{
    if (door == NULL) {
        return 0;
    }

    return (1ULL << door->a_gpio) | (1ULL << door->b_gpio);
}

static uint64_t door_limit_pin_mask(const door_t *door)
{
    if (door == NULL) {
        return 0;
    }

    return (1ULL << door->open_limit_gpio) |
           (1ULL << door->close_limit_gpio);
}

void door_hw_init_pair(door_t *left, door_t *right)
{
    ensure_motor_mutex();

    gpio_config_t dir_gpio = {
        .pin_bit_mask = door_dir_pin_mask(left) |
                        door_dir_pin_mask(right),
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

    if (left != NULL) {
        configure_pwm_channel(left);
    }
    if (right != NULL) {
        configure_pwm_channel(right);
    }

    gpio_config_t limit_gpio = {
        .pin_bit_mask = door_limit_pin_mask(left) |
                        door_limit_pin_mask(right),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&limit_gpio));
}

void door_hw_init_single(door_t *door)
{
    door_hw_init_pair(door, NULL);
}
