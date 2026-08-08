#include "door_controller.h"

#include <stdint.h>
#include <stdatomic.h>

#include "app_config.h"
#include "door_common.h"
#include "door_safety.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "left_door.h"
#include "oled_display.h"

static const char *TAG = "door_controller";

#define CONTROLLER_QUEUE_LENGTH 1
#define CONTROLLER_TASK_STACK 5120
#define CONTROLLER_TASK_PRIORITY 7
#define LIMIT_MONITOR_TASK_STACK 3072
#define LIMIT_MONITOR_TASK_PRIORITY 6

/*
 * Field test mode for the current bench setup:
 * - only the single motor output is connected (GPIO1/2/3)
 * - only the single open/close limits are used (GPIO8/9)
 * - second-door limits, emergency-stop GPIO14, and ADC current protection are
 *   ignored so the single motor can be driven directly to its limits.
 *
 * Set this back to 0 before returning to the full two-door safety system.
 */
#define SINGLE_LEFT_DOOR_TEST_MODE 1

typedef struct {
    bool left_open;
    bool left_close;
    bool right_open;
    bool right_close;
    bool estop_active;
    bool inputs_unstable;
} limit_snapshot_t;

typedef struct {
    door_t *door;
    const door_action_t *action;
    bool is_left;
    bool is_opening;
    const char *display_door;
    const char *display_action;
} motion_context_t;

static QueueHandle_t s_motion_queue;
static SemaphoreHandle_t s_controller_mutex;
static door_controller_complete_cb_t s_complete_callback;
static bool s_busy;
static _Atomic TickType_t s_last_motor_stop_tick;
static _Atomic TickType_t s_last_unstable_log_tick;

static bool single_left_door_test_mode(void)
{
    return SINGLE_LEFT_DOOR_TEST_MODE != 0;
}

static limit_snapshot_t read_limits(void)
{
    limit_snapshot_t limits = {
        .left_open = door_limit_is_active(g_left_door.open_limit_gpio),
        .left_close = door_limit_is_active(g_left_door.close_limit_gpio),
        .right_open = false,
        .right_close = false,
        .estop_active = single_left_door_test_mode()
                             ? false
                             : door_safety_estop_is_active(),
        .inputs_unstable = false,
    };
    return limits;
}

static bool door_limits_equal(const limit_snapshot_t *a,
                              const limit_snapshot_t *b)
{
    bool left_equal = a->left_open == b->left_open &&
                      a->left_close == b->left_close;
    if (single_left_door_test_mode()) {
        return left_equal;
    }

    return left_equal &&
           a->right_open == b->right_open &&
           a->right_close == b->right_close;
}

/* 连续稳定 50 ms 后才把限位状态用于启动判断和故障复位。 */
static limit_snapshot_t read_limits_debounced(void)
{
    limit_snapshot_t candidate = read_limits();
    int limit_stable_ms = 0;
    int estop_stable_ms = 0;
    int limit_debounce_ms =
        (int)app_config_get()->limit_debounce_ms;
    int estop_debounce_ms =
        (int)app_config_get()->estop_debounce_ms;
    int maximum_wait_ms =
        2 * (limit_debounce_ms > estop_debounce_ms
                 ? limit_debounce_ms
                 : estop_debounce_ms);
    TickType_t started = xTaskGetTickCount();

    while (limit_stable_ms < limit_debounce_ms ||
           estop_stable_ms < estop_debounce_ms) {
        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS));
        limit_snapshot_t current = read_limits();

        if (door_limits_equal(&candidate, &current)) {
            if (limit_stable_ms < limit_debounce_ms) {
                limit_stable_ms += DOOR_LIMIT_POLL_MS;
            }
        } else {
            candidate.left_open = current.left_open;
            candidate.left_close = current.left_close;
            candidate.right_open = current.right_open;
            candidate.right_close = current.right_close;
            limit_stable_ms = 0;
        }

        if (candidate.estop_active == current.estop_active) {
            if (estop_stable_ms < estop_debounce_ms) {
                estop_stable_ms += DOOR_LIMIT_POLL_MS;
            }
        } else {
            candidate.estop_active = current.estop_active;
            estop_stable_ms = 0;
        }

        if (limit_stable_ms >= limit_debounce_ms &&
            estop_stable_ms >= estop_debounce_ms) {
            break;
        }

        TickType_t now = xTaskGetTickCount();
        if ((now - started) >= pdMS_TO_TICKS(maximum_wait_ms)) {
            candidate.inputs_unstable = true;
            TickType_t last_log = atomic_load(&s_last_unstable_log_tick);
            if (last_log == 0 ||
                (now - last_log) >= pdMS_TO_TICKS(1000)) {
                atomic_store(&s_last_unstable_log_tick, now);
                ESP_LOGE(TAG,
                         "limit/emergency-stop inputs failed to stabilize within %d ms",
                         maximum_wait_ms);
            }
            break;
        }
    }

    return candidate;
}

static bool has_limit_conflict(const limit_snapshot_t *limits)
{
    bool left_conflict = limits->left_open && limits->left_close;
    if (single_left_door_test_mode()) {
        return limits->inputs_unstable || left_conflict;
    }

    return limits->inputs_unstable ||
           left_conflict ||
           (limits->right_open && limits->right_close);
}

static door_position_t position_from_limits(bool open_active,
                                            bool close_active)
{
    if (open_active && close_active) {
        return DOOR_POSITION_FAULT;
    }
    if (open_active) {
        return DOOR_POSITION_OPEN;
    }
    if (close_active) {
        return DOOR_POSITION_CLOSED;
    }
    return DOOR_POSITION_UNKNOWN;
}

static void status_from_limits(const limit_snapshot_t *limits,
                               uint32_t faults)
{
    door_status_snapshot_t previous;
    door_status_get(&previous);

    door_position_t left =
        position_from_limits(limits->left_open, limits->left_close);
    door_position_t right =
        position_from_limits(limits->right_open, limits->right_close);

    if (single_left_door_test_mode()) {
        right = DOOR_POSITION_UNKNOWN;
    }

    if (left == DOOR_POSITION_UNKNOWN &&
        previous.left == DOOR_POSITION_STOPPED) {
        left = DOOR_POSITION_STOPPED;
    }
    if (right == DOOR_POSITION_UNKNOWN &&
        previous.right == DOOR_POSITION_STOPPED) {
        right = DOOR_POSITION_STOPPED;
    }

    if (faults != DOOR_FAULT_NONE) {
        if (limits->left_open && limits->left_close) {
            left = DOOR_POSITION_FAULT;
        }
        if (!single_left_door_test_mode() &&
            limits->right_open && limits->right_close) {
            right = DOOR_POSITION_FAULT;
        }
    }

    door_status_update(left, right, DOOR_MOTOR_STOPPED, faults);
}

static bool get_busy(void)
{
    bool busy;

    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    busy = s_busy;
    xSemaphoreGive(s_controller_mutex);
    return busy;
}

bool door_controller_is_busy(void)
{
    return get_busy();
}

static void set_busy(bool busy)
{
    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    s_busy = busy;
    xSemaphoreGive(s_controller_mutex);
}

static bool motion_context_from_command(door_command_type_t command,
                                        motion_context_t *context)
{
    switch (command) {
    case DOOR_COMMAND_OPEN:
        context->door = &g_left_door;
        context->action = left_door_open_action();
        context->is_left = true;
        context->is_opening = true;
        context->display_door = "单门";
        context->display_action = "开门";
        return true;
    case DOOR_COMMAND_CLOSE:
        context->door = &g_left_door;
        context->action = left_door_close_action();
        context->is_left = true;
        context->is_opening = false;
        context->display_door = "单门";
        context->display_action = "关门";
        return true;
    default:
        return false;
    }
}

static door_result_code_t precheck_motion(
    const door_command_request_t *request)
{
    motion_context_t context;
    if (!motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }
    const app_config_t *config = app_config_get();

    if (single_left_door_test_mode() && !context.is_left) {
        return DOOR_RESULT_INVALID_COMMAND;
    }

    /*
     * 提交命令时使用消抖后的真实限位，而不是只依赖状态缓存。
     * 这样限位线刚刚变化时，也不会用旧的 closed 状态错误放行开门。
     */
    limit_snapshot_t limits = read_limits_debounced();
    uint32_t physical_faults = DOOR_FAULT_NONE;
    if (has_limit_conflict(&limits)) {
        physical_faults |= DOOR_FAULT_LIMIT_CONFLICT;
    }
    if (limits.estop_active) {
        physical_faults |= DOOR_FAULT_ESTOP_ACTIVE;
    }
    if (physical_faults != DOOR_FAULT_NONE) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(&limits, status.faults | physical_faults);
        return limits.estop_active
                   ? DOOR_RESULT_ESTOP_ACTIVE
                   : DOOR_RESULT_LIMIT_CONFLICT;
    }

    door_status_snapshot_t status;
    door_status_get(&status);

    if ((status.faults & DOOR_FAULT_SAFETY_UNAVAILABLE) != 0U) {
        return DOOR_RESULT_SAFETY_UNAVAILABLE;
    }
    if (status.faults != DOOR_FAULT_NONE) {
        return DOOR_RESULT_FAULT_ACTIVE;
    }

    status_from_limits(&limits, status.faults);

    door_position_t current =
        context.is_left
            ? position_from_limits(limits.left_open, limits.left_close)
            : position_from_limits(limits.right_open, limits.right_close);
    door_position_t opposite =
        context.is_left
            ? position_from_limits(limits.right_open, limits.right_close)
            : position_from_limits(limits.left_open, limits.left_close);

    bool target_active = context.is_opening
                             ? (context.is_left ? limits.left_open
                                                : limits.right_open)
                             : (context.is_left ? limits.left_close
                                                : limits.right_close);
    if (target_active) {
        return DOOR_RESULT_OK;
    }

    /* 未知位置时只允许执行关门归位，禁止直接开门。 */
    if (!single_left_door_test_mode() &&
        context.is_opening && current == DOOR_POSITION_UNKNOWN) {
        return DOOR_RESULT_POSITION_UNKNOWN;
    }

    /* 开任意一扇门前，另一扇门必须由关门限位确认处于 closed。 */
    if (!single_left_door_test_mode() &&
        context.is_opening && opposite != DOOR_POSITION_CLOSED) {
        return DOOR_RESULT_INTERLOCK_BLOCKED;
    }

    if (!single_left_door_test_mode()) {
        if (!app_config_is_valid() ||
            !door_safety_estop_is_ready() ||
            !door_safety_current_is_ready()) {
            status_from_limits(
                &limits,
                status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
            return DOOR_RESULT_SAFETY_UNAVAILABLE;
        }

        int current_delta = 0;
        if (door_safety_read_current_delta(&current_delta) != ESP_OK) {
            status_from_limits(
                &limits,
                status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
            return DOOR_RESULT_SAFETY_UNAVAILABLE;
        }
        int precheck_threshold = context.is_opening
                                     ? (int)config->overcurrent_threshold_raw
                                     : (int)config->anti_pinch_threshold_raw;
        if (config->current_protection_enabled &&
            current_delta >= precheck_threshold) {
            status_from_limits(&limits,
                               status.faults | DOOR_FAULT_OVERCURRENT);
            return DOOR_RESULT_OVERCURRENT;
        }
    }

    return DOOR_RESULT_OK;
}

door_result_code_t door_controller_submit(
    const door_command_request_t *request)
{
    if (request == NULL || !door_command_is_motion(request->type)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }

    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    if (s_busy) {
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_BUSY;
    }

    door_result_code_t precheck = precheck_motion(request);
    if (precheck != DOOR_RESULT_OK) {
        xSemaphoreGive(s_controller_mutex);
        return precheck;
    }

    s_busy = true;
    door_clear_stop_request();

    if (xQueueSend(s_motion_queue, request, 0) != pdTRUE) {
        s_busy = false;
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_QUEUE_FULL;
    }

    xSemaphoreGive(s_controller_mutex);
    return DOOR_RESULT_OK;
}

static void update_motion_started(const motion_context_t *context)
{
    door_status_snapshot_t status;
    door_status_get(&status);

    if (context->is_left) {
        status.left = context->is_opening
                          ? DOOR_POSITION_OPENING
                          : DOOR_POSITION_CLOSING;
        status.motor = context->is_opening
                           ? DOOR_MOTOR_LEFT_OPENING
                           : DOOR_MOTOR_LEFT_CLOSING;
    } else {
        status.right = context->is_opening
                           ? DOOR_POSITION_OPENING
                           : DOOR_POSITION_CLOSING;
        status.motor = context->is_opening
                           ? DOOR_MOTOR_RIGHT_OPENING
                           : DOOR_MOTOR_RIGHT_CLOSING;
    }

    door_status_update(status.left,
                       status.right,
                       status.motor,
                       status.faults);
    oled_display_show_door_running(context->display_door,
                                   context->display_action);
}

static void stop_selected_motor(door_t *door)
{
    door_stop(door);
    atomic_store(&s_last_motor_stop_tick, xTaskGetTickCount());
}

static bool wait_direction_switch_delay(void)
{
    const app_config_t *config = app_config_get();
    TickType_t required =
        pdMS_TO_TICKS(config->direction_switch_delay_ms);
    TickType_t elapsed =
        xTaskGetTickCount() - atomic_load(&s_last_motor_stop_tick);

    while (elapsed < required) {
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        if (door_stop_requested()) {
            return false;
        }

        TickType_t remaining = required - elapsed;
        TickType_t slice = pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS);
        vTaskDelay(remaining < slice ? remaining : slice);
        elapsed =
            xTaskGetTickCount() - atomic_load(&s_last_motor_stop_tick);
    }

    return !door_stop_requested();
}

static void finish_motion(const motion_context_t *context,
                          door_result_code_t result)
{
    door_status_snapshot_t status;
    door_status_get(&status);
    status.motor = DOOR_MOTOR_STOPPED;

    door_position_t *position =
        context->is_left ? &status.left : &status.right;

    switch (result) {
    case DOOR_RESULT_OK:
        *position = context->is_opening
                        ? DOOR_POSITION_OPEN
                        : DOOR_POSITION_CLOSED;
        oled_display_show_door_ok(context->display_door,
                                  context->display_action);
        break;
    case DOOR_RESULT_STOPPED:
        *position = DOOR_POSITION_STOPPED;
        oled_display_show_stopped();
        break;
    case DOOR_RESULT_INTERLOCK_BLOCKED:
    case DOOR_RESULT_POSITION_UNKNOWN:
        *position = DOOR_POSITION_STOPPED;
        oled_display_show_stopped();
        break;
    case DOOR_RESULT_LIMIT_CONFLICT: {
        /*
         * 冲突可能发生在当前电机对应门，也可能发生在另一扇门。
         * 按四个真实限位重建位置，准确标出发生冲突的门。
         */
        limit_snapshot_t limits = read_limits();
        status.left =
            position_from_limits(limits.left_open, limits.left_close);
        status.right =
            position_from_limits(limits.right_open, limits.right_close);
        status.faults |= DOOR_FAULT_LIMIT_CONFLICT;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    }
    case DOOR_RESULT_OPEN_TIMEOUT:
        *position = DOOR_POSITION_FAULT;
        status.faults |= DOOR_FAULT_OPEN_TIMEOUT;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    case DOOR_RESULT_CLOSE_TIMEOUT:
        *position = DOOR_POSITION_FAULT;
        status.faults |= DOOR_FAULT_CLOSE_TIMEOUT;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    case DOOR_RESULT_OVERCURRENT:
        *position = DOOR_POSITION_FAULT;
        status.faults |= DOOR_FAULT_OVERCURRENT;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    case DOOR_RESULT_ANTI_PINCH:
        *position = DOOR_POSITION_FAULT;
        status.faults |= DOOR_FAULT_ANTI_PINCH;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    case DOOR_RESULT_ESTOP_ACTIVE:
        *position = DOOR_POSITION_STOPPED;
        status.faults |= DOOR_FAULT_ESTOP_ACTIVE;
        oled_display_show_stopped();
        break;
    case DOOR_RESULT_SAFETY_UNAVAILABLE:
        *position = DOOR_POSITION_FAULT;
        status.faults |= DOOR_FAULT_SAFETY_UNAVAILABLE;
        oled_display_show_door_fault(context->display_door,
                                      context->display_action);
        break;
    default:
        *position = DOOR_POSITION_FAULT;
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
        break;
    }

    door_status_update(status.left,
                       status.right,
                       status.motor,
                       status.faults);
}

static door_result_code_t perform_anti_pinch_reverse(
    const motion_context_t *closing_context)
{
    const app_config_t *config = app_config_get();
    motion_context_t reverse = *closing_context;
    reverse.is_opening = true;
    reverse.action = left_door_open_action();
    reverse.display_action = "ANTI-PINCH";

    limit_snapshot_t initial = read_limits_debounced();
    bool already_open = reverse.is_left
                            ? initial.left_open
                            : initial.right_open;
    bool opposite_closed = reverse.is_left
                               ? initial.right_close
                               : initial.left_close;
    if (initial.estop_active ||
        has_limit_conflict(&initial) ||
        already_open ||
        !opposite_closed) {
        if (initial.estop_active) {
            return DOOR_RESULT_ESTOP_ACTIVE;
        }
        if (has_limit_conflict(&initial)) {
            return DOOR_RESULT_LIMIT_CONFLICT;
        }
        if (!opposite_closed) {
            ESP_LOGW(TAG,
                     "anti-pinch reverse blocked because opposite door is not closed");
        }
        return DOOR_RESULT_ANTI_PINCH;
    }

    if (door_safety_estop_is_active() ||
        !wait_direction_switch_delay()) {
        return door_safety_estop_is_active()
                   ? DOOR_RESULT_ESTOP_ACTIVE
                   : DOOR_RESULT_ANTI_PINCH;
    }

    update_motion_started(&reverse);

    const int target_duty =
        door_speed_percent_to_duty(reverse.action->speed_percent);
    const int ramp_step =
        door_speed_percent_to_duty(DOOR_SOFT_START_STEP_PERCENT);
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t reverse_ticks =
        pdMS_TO_TICKS(config->anti_pinch_reverse_ms);
    const TickType_t limit_debounce_ticks =
        pdMS_TO_TICKS(config->limit_debounce_ms);
    const TickType_t estop_debounce_ticks =
        pdMS_TO_TICKS(config->estop_debounce_ms);
    const TickType_t overcurrent_duration_ticks =
        pdMS_TO_TICKS(config->overcurrent_duration_ms);

    int current_duty = 0;
    int next_ramp_ms = 0;
    bool target_was_active = false;
    bool conflict_was_active = false;
    bool estop_was_active = false;
    bool interlock_was_inactive = false;
    bool overcurrent_was_active = false;
    TickType_t target_active_since = 0;
    TickType_t conflict_active_since = 0;
    TickType_t estop_active_since = 0;
    TickType_t interlock_inactive_since = 0;
    TickType_t overcurrent_active_since = 0;
    door_result_code_t reverse_result = DOOR_RESULT_ANTI_PINCH;

    while ((xTaskGetTickCount() - start_tick) < reverse_ticks) {
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        if (door_stop_requested()) {
            break;
        }

        TickType_t now = xTaskGetTickCount();
        int elapsed_ms =
            (int)pdTICKS_TO_MS(now - start_tick);
        limit_snapshot_t limits = read_limits();

        if (limits.estop_active) {
            if (!estop_was_active) {
                estop_was_active = true;
                estop_active_since = now;
            } else if ((now - estop_active_since) >=
                       estop_debounce_ticks) {
                reverse_result = DOOR_RESULT_ESTOP_ACTIVE;
                break;
            }
        } else {
            estop_was_active = false;
        }

        if (has_limit_conflict(&limits)) {
            if (!conflict_was_active) {
                conflict_was_active = true;
                conflict_active_since = now;
            } else if ((now - conflict_active_since) >=
                       limit_debounce_ticks) {
                reverse_result = DOOR_RESULT_LIMIT_CONFLICT;
                break;
            }
        } else {
            conflict_was_active = false;
        }

        opposite_closed = reverse.is_left
                              ? limits.right_close
                              : limits.left_close;
        if (!opposite_closed) {
            if (!interlock_was_inactive) {
                interlock_was_inactive = true;
                interlock_inactive_since = now;
            } else if ((now - interlock_inactive_since) >=
                       limit_debounce_ticks) {
                ESP_LOGW(TAG,
                         "anti-pinch reverse stopped by opposite-door interlock");
                break;
            }
        } else {
            interlock_was_inactive = false;
        }

        bool open_limit_active = reverse.is_left
                                     ? limits.left_open
                                     : limits.right_open;
        if (open_limit_active) {
            if (!target_was_active) {
                target_was_active = true;
                target_active_since = now;
            } else if ((now - target_active_since) >=
                       limit_debounce_ticks) {
                break;
            }
        } else {
            target_was_active = false;
        }

        int current_delta = 0;
        if (door_safety_read_current_delta(&current_delta) != ESP_OK) {
            reverse_result = DOOR_RESULT_SAFETY_UNAVAILABLE;
            break;
        }
        if (config->current_protection_enabled &&
            current_delta >=
                (int)config->hard_overcurrent_threshold_raw) {
            ESP_LOGE(TAG,
                     "anti-pinch reverse hard overcurrent: delta=%d, threshold=%lu",
                     current_delta,
                     (unsigned long)config->hard_overcurrent_threshold_raw);
            reverse_result = DOOR_RESULT_OVERCURRENT;
            break;
        }

        bool startup_blanking =
            elapsed_ms < (int)config->current_startup_blank_ms;
        bool normal_overcurrent =
            config->current_protection_enabled &&
            !startup_blanking &&
            current_delta >= (int)config->overcurrent_threshold_raw;
        if (normal_overcurrent) {
            if (!overcurrent_was_active) {
                overcurrent_was_active = true;
                overcurrent_active_since = now;
            } else if ((now - overcurrent_active_since) >=
                       overcurrent_duration_ticks) {
                ESP_LOGE(TAG,
                         "anti-pinch reverse sustained overcurrent: delta=%d, threshold=%lu, duration=%lu ms",
                         current_delta,
                         (unsigned long)config->overcurrent_threshold_raw,
                         (unsigned long)config->overcurrent_duration_ms);
                reverse_result = DOOR_RESULT_OVERCURRENT;
                break;
            }
        } else {
            overcurrent_was_active = false;
        }

        if (elapsed_ms >= next_ramp_ms && current_duty < target_duty) {
            current_duty += ramp_step;
            if (current_duty > target_duty) {
                current_duty = target_duty;
            }
            door_set_motor(reverse.door,
                           current_duty,
                           reverse.action->a_level,
                           reverse.action->b_level);
            next_ramp_ms += DOOR_SOFT_START_STEP_MS;
        }

        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS));
    }

    stop_selected_motor(reverse.door);
    return reverse_result;
}

static void report_prestart_failure(const motion_context_t *context,
                                    door_result_code_t result)
{
    limit_snapshot_t limits = read_limits();
    door_status_snapshot_t status;
    door_status_get(&status);

    if (result == DOOR_RESULT_LIMIT_CONFLICT) {
        status.faults |= DOOR_FAULT_LIMIT_CONFLICT;
    } else if (result == DOOR_RESULT_ESTOP_ACTIVE) {
        status.faults |= DOOR_FAULT_ESTOP_ACTIVE;
    } else if (result == DOOR_RESULT_OVERCURRENT) {
        status.faults |= DOOR_FAULT_OVERCURRENT;
    } else if (result == DOOR_RESULT_SAFETY_UNAVAILABLE) {
        status.faults |= DOOR_FAULT_SAFETY_UNAVAILABLE;
    }

    status_from_limits(&limits, status.faults);
    if (result == DOOR_RESULT_INTERLOCK_BLOCKED ||
        result == DOOR_RESULT_STOPPED) {
        oled_display_show_stopped();
    } else {
        oled_display_show_door_fault(context->display_door,
                                     context->display_action);
    }
}

static door_result_code_t execute_motion(
    const door_command_request_t *request)
{
    motion_context_t context;
    if (!motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }
    const app_config_t *config = app_config_get();

    /*
     * The command may wait briefly between the TCP/serial precheck and this
     * task. Recheck every physical condition immediately before any output is
     * enabled so a manually moved opposite door cannot bypass the interlock.
     */
    door_result_code_t execution_check = precheck_motion(request);
    if (execution_check != DOOR_RESULT_OK) {
        ESP_LOGW(TAG,
                 "%s cancelled by execution-time precheck: %s",
                 door_command_name(request->type),
                 door_result_code_name(execution_check));
        return execution_check;
    }

    limit_snapshot_t limits = read_limits_debounced();
    if (has_limit_conflict(&limits)) {
        finish_motion(&context, DOOR_RESULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    bool target_active = context.is_opening
                             ? (context.is_left ? limits.left_open
                                                : limits.right_open)
                             : (context.is_left ? limits.left_close
                                                : limits.right_close);

    /* 已经到达目标位置时不启动电机，直接完成命令。 */
    if (target_active) {
        finish_motion(&context, DOOR_RESULT_OK);
        return DOOR_RESULT_OK;
    }

    if (!wait_direction_switch_delay()) {
        report_prestart_failure(&context, DOOR_RESULT_STOPPED);
        return DOOR_RESULT_STOPPED;
    }

    /* Final stable gate immediately before the first possible PWM update. */
    limits = read_limits_debounced();
    if (door_stop_requested()) {
        report_prestart_failure(&context, DOOR_RESULT_STOPPED);
        return DOOR_RESULT_STOPPED;
    }
    if (!single_left_door_test_mode() && limits.estop_active) {
        report_prestart_failure(&context, DOOR_RESULT_ESTOP_ACTIVE);
        return DOOR_RESULT_ESTOP_ACTIVE;
    }
    if (has_limit_conflict(&limits)) {
        report_prestart_failure(&context, DOOR_RESULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }
    if (!single_left_door_test_mode() && context.is_opening) {
        bool opposite_closed = context.is_left
                                   ? limits.right_close
                                   : limits.left_close;
        if (!opposite_closed) {
            report_prestart_failure(&context,
                                    DOOR_RESULT_INTERLOCK_BLOCKED);
            return DOOR_RESULT_INTERLOCK_BLOCKED;
        }
    }

    target_active = context.is_opening
                        ? (context.is_left ? limits.left_open
                                           : limits.right_open)
                        : (context.is_left ? limits.left_close
                                           : limits.right_close);
    if (target_active) {
        finish_motion(&context, DOOR_RESULT_OK);
        return DOOR_RESULT_OK;
    }

    if (!single_left_door_test_mode()) {
        int prestart_current_delta = 0;
        if (door_safety_read_current_delta(&prestart_current_delta) != ESP_OK) {
            report_prestart_failure(&context,
                                    DOOR_RESULT_SAFETY_UNAVAILABLE);
            return DOOR_RESULT_SAFETY_UNAVAILABLE;
        }
        int prestart_threshold = context.is_opening
                                     ? (int)config->overcurrent_threshold_raw
                                     : (int)config->anti_pinch_threshold_raw;
        if (config->current_protection_enabled &&
            prestart_current_delta >= prestart_threshold) {
            report_prestart_failure(&context, DOOR_RESULT_OVERCURRENT);
            return DOOR_RESULT_OVERCURRENT;
        }
    }

    update_motion_started(&context);

    const int target_duty =
        door_speed_percent_to_duty(context.action->speed_percent);
    int current_duty = 0;
    int elapsed_ms = 0;
    int next_ramp_ms = 0;
    const int ramp_step =
        door_speed_percent_to_duty(DOOR_SOFT_START_STEP_PERCENT);
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t debounce_ticks =
        pdMS_TO_TICKS(app_config_get()->limit_debounce_ms);
    const TickType_t estop_debounce_ticks =
        pdMS_TO_TICKS(config->estop_debounce_ms);
    const TickType_t overcurrent_duration_ticks =
        pdMS_TO_TICKS(config->overcurrent_duration_ms);
    TickType_t target_active_since = 0;
    TickType_t conflict_active_since = 0;
    TickType_t interlock_inactive_since = 0;
    TickType_t estop_active_since = 0;
    TickType_t overcurrent_active_since = 0;
    bool target_was_active = false;
    bool conflict_was_active = false;
    bool interlock_was_inactive = false;
    bool estop_was_active = false;
    bool overcurrent_was_active = false;

    door_result_code_t result = DOOR_RESULT_STOPPED;

    while (1) {
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        if (door_stop_requested()) {
            result = DOOR_RESULT_STOPPED;
            break;
        }

        TickType_t now = xTaskGetTickCount();
        elapsed_ms =
            (int)pdTICKS_TO_MS(now - start_tick);
        limits = read_limits();

        if (!single_left_door_test_mode() && limits.estop_active) {
            if (!estop_was_active) {
                estop_was_active = true;
                estop_active_since = now;
            } else if ((now - estop_active_since) >=
                       estop_debounce_ticks) {
                result = DOOR_RESULT_ESTOP_ACTIVE;
                break;
            }
        } else {
            estop_was_active = false;
        }

        if (has_limit_conflict(&limits)) {
            if (!conflict_was_active) {
                conflict_was_active = true;
                conflict_active_since = now;
            } else if ((now - conflict_active_since) >= debounce_ticks) {
                result = DOOR_RESULT_LIMIT_CONFLICT;
                break;
            }
        } else {
            conflict_was_active = false;
        }

        if (!single_left_door_test_mode() && context.is_opening) {
            bool opposite_closed = context.is_left
                                       ? limits.right_close
                                       : limits.left_close;
            if (!opposite_closed) {
                if (!interlock_was_inactive) {
                    interlock_was_inactive = true;
                    interlock_inactive_since = now;
                } else if ((now - interlock_inactive_since) >=
                           debounce_ticks) {
                    result = DOOR_RESULT_INTERLOCK_BLOCKED;
                    break;
                }
            } else {
                interlock_was_inactive = false;
            }
        }

        target_active = context.is_opening
                            ? (context.is_left ? limits.left_open
                                               : limits.right_open)
                            : (context.is_left ? limits.left_close
                                               : limits.right_close);

        if (target_active) {
            if (!target_was_active) {
                target_was_active = true;
                target_active_since = now;
            } else if ((now - target_active_since) >= debounce_ticks) {
                result = DOOR_RESULT_OK;
                break;
            }
        } else {
            target_was_active = false;
        }

        if (!single_left_door_test_mode()) {
            int current_delta = 0;
            if (door_safety_read_current_delta(&current_delta) != ESP_OK) {
                result = DOOR_RESULT_SAFETY_UNAVAILABLE;
                break;
            }

            bool hard_overcurrent =
                config->current_protection_enabled &&
                current_delta >=
                    (int)config->hard_overcurrent_threshold_raw;
            bool startup_blanking =
                elapsed_ms < (int)config->current_startup_blank_ms;
            int action_threshold = context.is_opening
                                       ? (int)config->overcurrent_threshold_raw
                                       : (int)config->anti_pinch_threshold_raw;
            bool normal_overcurrent =
                config->current_protection_enabled &&
                !startup_blanking &&
                current_delta >= action_threshold;

            if (hard_overcurrent) {
                ESP_LOGE(TAG,
                         "%s hard overcurrent: delta=%d, threshold=%lu",
                         door_command_name(request->type),
                         current_delta,
                         (unsigned long)config->hard_overcurrent_threshold_raw);
                result = context.is_opening
                             ? DOOR_RESULT_OVERCURRENT
                             : DOOR_RESULT_ANTI_PINCH;
                break;
            }
            if (normal_overcurrent) {
                if (!overcurrent_was_active) {
                    overcurrent_was_active = true;
                    overcurrent_active_since = now;
                } else if ((now - overcurrent_active_since) >=
                           overcurrent_duration_ticks) {
                    ESP_LOGE(TAG,
                             "%s sustained overcurrent: delta=%d, threshold=%d, duration=%lu ms",
                             door_command_name(request->type),
                             current_delta,
                             action_threshold,
                             (unsigned long)config->overcurrent_duration_ms);
                    result = context.is_opening
                                 ? DOOR_RESULT_OVERCURRENT
                                 : DOOR_RESULT_ANTI_PINCH;
                    break;
                }
            } else {
                overcurrent_was_active = false;
            }
        }

        if (elapsed_ms >= next_ramp_ms && current_duty < target_duty) {
            current_duty += ramp_step;
            if (current_duty > target_duty) {
                current_duty = target_duty;
            }
            door_set_motor(context.door,
                           current_duty,
                           context.action->a_level,
                           context.action->b_level);
            next_ramp_ms += DOOR_SOFT_START_STEP_MS;
        }

        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS));
    }

    elapsed_ms =
        (int)pdTICKS_TO_MS(xTaskGetTickCount() - start_tick);
    stop_selected_motor(context.door);

    if (result == DOOR_RESULT_ANTI_PINCH) {
        /* Latch the event before the internal safety reversal starts. */
        finish_motion(&context, DOOR_RESULT_ANTI_PINCH);
        door_result_code_t reverse_result =
            perform_anti_pinch_reverse(&context);
        if (reverse_result != DOOR_RESULT_ANTI_PINCH) {
            result = reverse_result;
        }
    }

    finish_motion(&context, result);

    ESP_LOGI(TAG,
             "%s completed: result=%s, elapsed=%d ms",
             door_command_name(request->type),
             door_result_code_name(result),
             elapsed_ms);
    return result;
}

static void controller_task(void *arg)
{
    (void)arg;

    while (1) {
        door_command_request_t request;
        if (xQueueReceive(s_motion_queue,
                          &request,
                          portMAX_DELAY) != pdTRUE) {
            continue;
        }

        ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
        door_result_code_t result = execute_motion(&request);
        set_busy(false);

        if (s_complete_callback != NULL) {
            s_complete_callback(&request, result);
        }
        ESP_ERROR_CHECK(esp_task_wdt_delete(NULL));
    }
}

/*
 * 空闲时持续监视四个限位，使人工移动门体后的状态也能被状态上报发现。
 * 动作执行期间由控制循环以 10 ms 周期负责更高优先级的安全检查。
 */
static void limit_monitor_task(void *arg)
{
    (void)arg;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_WATCH_POLL_MS));
        if (!get_busy()) {
            limit_snapshot_t candidate = read_limits_debounced();
            if (get_busy()) {
                continue;
            }

            door_status_snapshot_t status;
            door_status_get(&status);

            uint32_t detected_faults = DOOR_FAULT_NONE;
            if (has_limit_conflict(&candidate)) {
                detected_faults |= DOOR_FAULT_LIMIT_CONFLICT;
            }
            if (!single_left_door_test_mode() && candidate.estop_active) {
                detected_faults |= DOOR_FAULT_ESTOP_ACTIVE;
            }

            if (detected_faults != DOOR_FAULT_NONE) {
                door_stop(&g_left_door);
                status_from_limits(
                    &candidate,
                    status.faults | detected_faults);
            } else if (status.faults == DOOR_FAULT_NONE) {
                status_from_limits(&candidate, DOOR_FAULT_NONE);
            }
        }
    }
}

void door_controller_stop_now(void)
{
    /*
     * Serialize with command submission. Without this lock a stop received
     * during the debounced precheck could be cleared by the submitting task.
     */
    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    door_request_stop();
    door_stop(&g_left_door);
    atomic_store(&s_last_motor_stop_tick, xTaskGetTickCount());

    door_status_snapshot_t status;
    door_status_get(&status);

    if (status.motor == DOOR_MOTOR_LEFT_OPENING ||
        status.motor == DOOR_MOTOR_LEFT_CLOSING) {
        status.left = DOOR_POSITION_STOPPED;
    } else if (status.motor == DOOR_MOTOR_RIGHT_OPENING ||
               status.motor == DOOR_MOTOR_RIGHT_CLOSING) {
        status.right = DOOR_POSITION_STOPPED;
    }

    door_status_update(status.left,
                       status.right,
                       DOOR_MOTOR_STOPPED,
                       status.faults);
    oled_display_show_stopped();
    ESP_LOGW(TAG, "stop applied to the single motor output");
    xSemaphoreGive(s_controller_mutex);
}

door_result_code_t door_controller_reset_faults(void)
{
    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    if (s_busy) {
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_BUSY;
    }

    limit_snapshot_t limits = read_limits_debounced();
    if (!single_left_door_test_mode() && limits.estop_active) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(&limits,
                           status.faults | DOOR_FAULT_ESTOP_ACTIVE);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_ESTOP_ACTIVE;
    }
    if (has_limit_conflict(&limits)) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(&limits,
                           status.faults | DOOR_FAULT_LIMIT_CONFLICT);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    if (!single_left_door_test_mode() && !app_config_is_valid()) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(
            &limits,
            status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_SAFETY_UNAVAILABLE;
    }

    if (!single_left_door_test_mode() &&
        (!door_safety_estop_is_ready() ||
         !door_safety_current_is_ready())) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(
            &limits,
            status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_SAFETY_UNAVAILABLE;
    }

    if (!single_left_door_test_mode() &&
        !door_safety_current_fault_is_clear()) {
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_OVERCURRENT;
    }

    door_clear_stop_request();
    status_from_limits(&limits, DOOR_FAULT_NONE);
    xSemaphoreGive(s_controller_mutex);
    ESP_LOGI(TAG, "latched faults cleared; no motor action started");
    return DOOR_RESULT_OK;
}

void door_controller_init(door_controller_complete_cb_t complete_callback)
{
    s_complete_callback = complete_callback;
    s_controller_mutex = xSemaphoreCreateMutex();
    s_motion_queue =
        xQueueCreate(CONTROLLER_QUEUE_LENGTH,
                     sizeof(door_command_request_t));
    ESP_ERROR_CHECK(s_controller_mutex == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    ESP_ERROR_CHECK(s_motion_queue == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    door_stop(&g_left_door);
    atomic_store(&s_last_motor_stop_tick, xTaskGetTickCount());

    limit_snapshot_t limits = read_limits_debounced();
    uint32_t faults = DOOR_FAULT_NONE;
    if (has_limit_conflict(&limits)) {
        faults |= DOOR_FAULT_LIMIT_CONFLICT;
    }
    if (!single_left_door_test_mode() && limits.estop_active) {
        faults |= DOOR_FAULT_ESTOP_ACTIVE;
    }
    if (!single_left_door_test_mode() &&
        (!app_config_is_valid() ||
         !door_safety_estop_is_ready() ||
         !door_safety_current_is_ready())) {
        faults |= DOOR_FAULT_SAFETY_UNAVAILABLE;
    }

    door_status_init(
        position_from_limits(limits.left_open, limits.left_close),
        single_left_door_test_mode()
            ? DOOR_POSITION_UNKNOWN
            : position_from_limits(limits.right_open, limits.right_close),
        faults);

    BaseType_t created = xTaskCreate(controller_task,
                                     "door_controller",
                                     CONTROLLER_TASK_STACK,
                                     NULL,
                                     CONTROLLER_TASK_PRIORITY,
                                     NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    created = xTaskCreate(limit_monitor_task,
                          "door_limit_monitor",
                          LIMIT_MONITOR_TASK_STACK,
                          NULL,
                          LIMIT_MONITOR_TASK_PRIORITY,
                          NULL);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_LOGI(TAG,
             "controller ready: door=%s, faults=0x%08lx",
             door_position_name(
                 position_from_limits(limits.left_open, limits.left_close)),
             (unsigned long)faults);
}
