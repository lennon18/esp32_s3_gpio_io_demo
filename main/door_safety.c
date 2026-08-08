#include "door_safety.h"

#include <limits.h>
#include <stdint.h>
#include <stdlib.h>

#include "app_config.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "door_safety";

#define CURRENT_BASELINE_SAMPLE_DELAY_MS 2
#define OLED_SDA_GPIO_NUMBER 12
#define OLED_SCL_GPIO_NUMBER 13

static adc_oneshot_unit_handle_t s_adc_handle;
static adc_unit_t s_adc_unit;
static adc_channel_t s_adc_channel;
static bool s_estop_ready;
static bool s_current_ready;
static int s_current_baseline_raw;

static bool door_uses_gpio(const door_t *door, int gpio)
{
    if (door == NULL) {
        return false;
    }

    return gpio == (int)door->pwm_gpio ||
           gpio == (int)door->a_gpio ||
           gpio == (int)door->b_gpio ||
           gpio == (int)door->open_limit_gpio ||
           gpio == (int)door->close_limit_gpio;
}

static bool gpio_is_reserved(const door_t *left,
                             const door_t *right,
                             int gpio)
{
    return door_uses_gpio(left, gpio) ||
           door_uses_gpio(right, gpio) ||
           gpio == OLED_SDA_GPIO_NUMBER ||
           gpio == OLED_SCL_GPIO_NUMBER;
}

static void init_estop(const door_t *left, const door_t *right)
{
    const app_config_t *config = app_config_get();
    if (!config->estop_enabled) {
        ESP_LOGW(TAG, "emergency-stop input disabled by configuration");
        return;
    }

    int gpio = (int)config->estop_gpio;
    if (!GPIO_IS_VALID_GPIO(gpio) ||
        gpio_is_reserved(left, right, gpio) ||
        (config->current_protection_enabled &&
         gpio == (int)config->current_sense_gpio)) {
        ESP_LOGE(TAG, "invalid or conflicting emergency-stop GPIO%d", gpio);
        return;
    }

    gpio_config_t input = {
        .pin_bit_mask = 1ULL << gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&input);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "emergency-stop GPIO init failed: %s",
                 esp_err_to_name(err));
        return;
    }

    s_estop_ready = true;
    ESP_LOGI(TAG,
             "emergency-stop input ready: GPIO%d, active_level=%lu",
             gpio,
             (unsigned long)config->estop_active_level);
}

static bool current_thresholds_are_valid(void)
{
    const app_config_t *config = app_config_get();
    if (config->hard_overcurrent_threshold_raw <=
            config->overcurrent_threshold_raw ||
        config->hard_overcurrent_threshold_raw <=
            config->anti_pinch_threshold_raw) {
        ESP_LOGE(TAG,
                 "hard current threshold must exceed opening and anti-pinch thresholds");
        return false;
    }
    return true;
}

static void init_current_sensor(const door_t *left, const door_t *right)
{
    const app_config_t *config = app_config_get();
    if (!config->current_protection_enabled) {
        ESP_LOGW(TAG, "ADC current protection disabled by configuration");
        return;
    }

    int gpio = (int)config->current_sense_gpio;
    if (gpio_is_reserved(left, right, gpio) ||
        (config->estop_enabled &&
         gpio == (int)config->estop_gpio) ||
        !current_thresholds_are_valid()) {
        ESP_LOGE(TAG, "invalid or conflicting current-sense GPIO%d", gpio);
        return;
    }

    esp_err_t err = adc_oneshot_io_to_channel(gpio,
                                               &s_adc_unit,
                                               &s_adc_channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d is not an ADC input: %s",
                 gpio,
                 esp_err_to_name(err));
        return;
    }
    if (s_adc_unit != ADC_UNIT_1) {
        ESP_LOGE(TAG,
                 "current-sense GPIO%d must use ADC1 so WiFi cannot interrupt safety sampling",
                 gpio);
        return;
    }

    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = s_adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_config, &s_adc_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC unit init failed: %s", esp_err_to_name(err));
        return;
    }

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    err = adc_oneshot_config_channel(s_adc_handle,
                                     s_adc_channel,
                                     &channel_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC channel init failed: %s", esp_err_to_name(err));
        return;
    }

    int minimum = INT_MAX;
    int maximum = INT_MIN;
    int64_t sum = 0;
    for (uint32_t i = 0; i < config->current_baseline_samples; ++i) {
        int raw = 0;
        err = adc_oneshot_read(s_adc_handle, s_adc_channel, &raw);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "current baseline read failed: %s",
                     esp_err_to_name(err));
            return;
        }
        if (raw < minimum) {
            minimum = raw;
        }
        if (raw > maximum) {
            maximum = raw;
        }
        sum += raw;
        vTaskDelay(pdMS_TO_TICKS(CURRENT_BASELINE_SAMPLE_DELAY_MS));
    }

    int spread = maximum - minimum;
    if (spread > (int)config->current_baseline_max_spread) {
        ESP_LOGE(TAG,
                 "current baseline unstable: min=%d, max=%d, spread=%d",
                 minimum,
                 maximum,
                 spread);
        return;
    }

    s_current_baseline_raw =
        (int)(sum / (int64_t)config->current_baseline_samples);
    s_current_ready = true;
    ESP_LOGI(TAG,
             "current protection ready: GPIO%d ADC%d channel=%d baseline=%d spread=%d",
             gpio,
             (int)s_adc_unit + 1,
             (int)s_adc_channel,
             s_current_baseline_raw,
             spread);
    ESP_LOGW(TAG, "current thresholds must be validated on the real motor and door");
}

void door_safety_init(const door_t *left, const door_t *right)
{
    if (left == NULL) {
        ESP_LOGE(TAG, "door safety initialization received null hardware");
        return;
    }

    init_estop(left, right);
    init_current_sensor(left, right);
}

bool door_safety_estop_is_ready(void)
{
    return !app_config_get()->estop_enabled || s_estop_ready;
}

bool door_safety_estop_is_active(void)
{
    const app_config_t *config = app_config_get();
    if (!config->estop_enabled) {
        return false;
    }
    if (!s_estop_ready) {
        return true;
    }
    return gpio_get_level((gpio_num_t)config->estop_gpio) ==
           (int)config->estop_active_level;
}

bool door_safety_current_is_ready(void)
{
    return !app_config_get()->current_protection_enabled ||
           s_current_ready;
}

esp_err_t door_safety_read_current_delta(int *delta_raw)
{
    if (delta_raw == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!app_config_get()->current_protection_enabled) {
        *delta_raw = 0;
        return ESP_OK;
    }
    if (!s_current_ready || s_adc_handle == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    int raw = 0;
    esp_err_t err = adc_oneshot_read(s_adc_handle, s_adc_channel, &raw);
    if (err != ESP_OK) {
        return err;
    }

    *delta_raw = abs(raw - s_current_baseline_raw);
    return ESP_OK;
}

bool door_safety_current_fault_is_clear(void)
{
    const app_config_t *config = app_config_get();
    if (!config->current_protection_enabled) {
        return true;
    }

    int delta = 0;
    if (door_safety_read_current_delta(&delta) != ESP_OK) {
        return false;
    }
    return delta < (int)config->anti_pinch_threshold_raw &&
           delta < (int)config->overcurrent_threshold_raw;
}

int door_safety_current_baseline_raw(void)
{
    return s_current_baseline_raw;
}
