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
#include "right_door.h"

static const char *TAG = "door_controller";

#define CONTROLLER_QUEUE_LENGTH 1
#define CONTROLLER_TASK_STACK 5120
#define CONTROLLER_TASK_PRIORITY 7
#define LIMIT_MONITOR_TASK_STACK 3072
#define LIMIT_MONITOR_TASK_PRIORITY 6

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

typedef struct {
    motion_context_t left;
    motion_context_t right;
    bool is_opening;
    const char *display_action;
} paired_motion_context_t;

static QueueHandle_t s_motion_queue;
static SemaphoreHandle_t s_controller_mutex;
static door_controller_complete_cb_t s_complete_callback;
static bool s_busy;
static _Atomic TickType_t s_last_motor_stop_tick;
static _Atomic TickType_t s_last_unstable_log_tick;

static limit_snapshot_t read_limits(void)
{
    bool right_enabled = app_config_get()->right_door_enabled;
    limit_snapshot_t limits = {
        .left_open = door_limit_is_active(g_left_door.open_limit_gpio),
        .left_close = door_limit_is_active(g_left_door.close_limit_gpio),
        .right_open = right_enabled &&
                      door_limit_is_active(g_right_door.open_limit_gpio),
        .right_close = right_enabled &&
                       door_limit_is_active(g_right_door.close_limit_gpio),
        .estop_active = door_safety_estop_is_active(),
        .inputs_unstable = false,
    };
    return limits;
}

static bool door_limits_equal(const limit_snapshot_t *a,
                              const limit_snapshot_t *b)
{
    return a->left_open == b->left_open &&
           a->left_close == b->left_close &&
           a->right_open == b->right_open &&
           a->right_close == b->right_close;
}

static bool signal_is_stable_active(bool active,
                                    TickType_t now,
                                    TickType_t required_ticks,
                                    bool *was_active,
                                    TickType_t *active_since)
{
    if (!active) {
        *was_active = false;
        return false;
    }

    if (!*was_active) {
        *was_active = true;
        *active_since = now;
        return required_ticks == 0;
    }

    return (now - *active_since) >= required_ticks;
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
    return limits->inputs_unstable ||
           (limits->left_open && limits->left_close) ||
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

static bool motion_target_is_active(const motion_context_t *context,
                                    const limit_snapshot_t *limits)
{
    if (context->is_opening) {
        return context->is_left ? limits->left_open : limits->right_open;
    }
    return context->is_left ? limits->left_close : limits->right_close;
}

static void status_from_limits(const limit_snapshot_t *limits,
                               uint32_t faults)
{
    door_status_snapshot_t previous;
    door_status_get(&previous);

    door_position_t left =
        position_from_limits(limits->left_open, limits->left_close);
    door_position_t right = app_config_get()->right_door_enabled
                                ? position_from_limits(limits->right_open,
                                                       limits->right_close)
                                : DOOR_POSITION_STOPPED;

    /*
     * Endpoint switches can release again after the motor is de-energized.
     * Keep the last confirmed endpoint until another command or limit proves
     * a different position. Initial boot still remains UNKNOWN.
     */
    if (faults == DOOR_FAULT_NONE &&
        left == DOOR_POSITION_UNKNOWN &&
        (previous.left == DOOR_POSITION_OPEN ||
         previous.left == DOOR_POSITION_CLOSED ||
         previous.left == DOOR_POSITION_STOPPED)) {
        left = previous.left;
    }
    if (faults == DOOR_FAULT_NONE &&
        right == DOOR_POSITION_UNKNOWN &&
        (previous.right == DOOR_POSITION_OPEN ||
         previous.right == DOOR_POSITION_CLOSED ||
         previous.right == DOOR_POSITION_STOPPED)) {
        right = previous.right;
    }

    if (faults != DOOR_FAULT_NONE) {
        if (limits->left_open && limits->left_close) {
            left = DOOR_POSITION_FAULT;
        }
        if (limits->right_open && limits->right_close) {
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
    case DOOR_COMMAND_OPEN_LEFT:
        context->door = &g_left_door;
        context->action = left_door_open_action();
        context->is_left = true;
        context->is_opening = true;
        context->display_door = "左门";
        context->display_action = "开门";
        return true;
    case DOOR_COMMAND_CLOSE_LEFT:
        context->door = &g_left_door;
        context->action = left_door_close_action();
        context->is_left = true;
        context->is_opening = false;
        context->display_door = "左门";
        context->display_action = "关门";
        return true;
    case DOOR_COMMAND_OPEN_RIGHT:
        context->door = &g_right_door;
        context->action = right_door_open_action();
        context->is_left = false;
        context->is_opening = true;
        context->display_door = "右门";
        context->display_action = "开门";
        return true;
    case DOOR_COMMAND_CLOSE_RIGHT:
        context->door = &g_right_door;
        context->action = right_door_close_action();
        context->is_left = false;
        context->is_opening = false;
        context->display_door = "右门";
        context->display_action = "关门";
        return true;
    default:
        return false;
    }
}

static bool paired_motion_context_from_command(
    door_command_type_t command,
    paired_motion_context_t *context)
{
    if (context == NULL) {
        return false;
    }

    switch (command) {
    case DOOR_COMMAND_OPEN_ALL:
        context->left = (motion_context_t){
            .door = &g_left_door,
            .action = left_door_open_action(),
            .is_left = true,
            .is_opening = true,
            .display_door = "LEFT",
            .display_action = "OPEN",
        };
        context->right = (motion_context_t){
            .door = &g_right_door,
            .action = right_door_open_action(),
            .is_left = false,
            .is_opening = true,
            .display_door = "RIGHT",
            .display_action = "OPEN",
        };
        context->is_opening = true;
        context->display_action = "OPEN";
        return true;

    case DOOR_COMMAND_CLOSE_ALL:
        context->left = (motion_context_t){
            .door = &g_left_door,
            .action = left_door_close_action(),
            .is_left = true,
            .is_opening = false,
            .display_door = "LEFT",
            .display_action = "CLOSE",
        };
        context->right = (motion_context_t){
            .door = &g_right_door,
            .action = right_door_close_action(),
            .is_left = false,
            .is_opening = false,
            .display_door = "RIGHT",
            .display_action = "CLOSE",
        };
        context->is_opening = false;
        context->display_action = "CLOSE";
        return true;

    default:
        return false;
    }
}

static bool is_paired_motion_command(door_command_type_t command)
{
    return command == DOOR_COMMAND_OPEN_ALL ||
           command == DOOR_COMMAND_CLOSE_ALL;
}

static bool is_right_only_command(door_command_type_t command)
{
    return command == DOOR_COMMAND_OPEN_RIGHT ||
           command == DOOR_COMMAND_CLOSE_RIGHT;
}

static door_command_type_t effective_motion_command(
    door_command_type_t command)
{
    if (app_config_get()->right_door_enabled) {
        return command;
    }

    if (command == DOOR_COMMAND_OPEN_ALL) {
        return DOOR_COMMAND_OPEN_LEFT;
    }
    if (command == DOOR_COMMAND_CLOSE_ALL) {
        return DOOR_COMMAND_CLOSE_LEFT;
    }
    return command;
}

static door_result_code_t precheck_motion(
    const door_command_request_t *request)
{
    paired_motion_context_t pair_context;
    if (paired_motion_context_from_command(request->type, &pair_context)) {
        const app_config_t *config = app_config_get();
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

        door_status_get(&status);

        bool left_target_active = pair_context.is_opening
                                      ? limits.left_open
                                      : limits.left_close;
        bool right_target_active = pair_context.is_opening
                                       ? limits.right_open
                                       : limits.right_close;
        bool left_target_confirmed =
            left_target_active ||
            (pair_context.is_opening
                 ? status.left == DOOR_POSITION_OPEN
                 : status.left == DOOR_POSITION_CLOSED);
        bool right_target_confirmed =
            right_target_active ||
            (pair_context.is_opening
                 ? status.right == DOOR_POSITION_OPEN
                 : status.right == DOOR_POSITION_CLOSED);
        if (left_target_confirmed && right_target_confirmed) {
            return DOOR_RESULT_OK;
        }

        door_position_t left = status.left;
        door_position_t right = status.right;
        if (pair_context.is_opening &&
            ((!left_target_confirmed && left == DOOR_POSITION_UNKNOWN) ||
             (!right_target_confirmed && right == DOOR_POSITION_UNKNOWN))) {
            return DOOR_RESULT_POSITION_UNKNOWN;
        }

        if (!app_config_is_valid() ||
            !door_safety_estop_is_ready()) {
            status_from_limits(
                &limits,
                status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
            return DOOR_RESULT_SAFETY_UNAVAILABLE;
        }

        if (config->current_protection_enabled) {
            ESP_LOGW(TAG,
                     "dual-door motion rejected: shared current sensor cannot protect two motors at once");
            status_from_limits(
                &limits,
                status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
            return DOOR_RESULT_SAFETY_UNAVAILABLE;
        }

        return DOOR_RESULT_OK;
    }

    motion_context_t context;
    if (!motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }
    const app_config_t *config = app_config_get();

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

    door_status_get(&status);

    door_position_t current =
        context.is_left ? status.left : status.right;
    if (motion_target_is_active(&context, &limits)) {
        return DOOR_RESULT_OK;
    }

    /* 未知位置时只允许执行关门归位，禁止直接开门。 */
    if (context.is_opening && current == DOOR_POSITION_UNKNOWN) {
        return DOOR_RESULT_POSITION_UNKNOWN;
    }

    /* 开任意一扇门前，另一扇门必须由关门限位确认处于 closed。 */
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

    return DOOR_RESULT_OK;
}

door_result_code_t door_controller_submit(
    const door_command_request_t *request)
{
    if (request == NULL || !door_command_is_motion(request->type)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }

    if (!app_config_get()->right_door_enabled &&
        is_right_only_command(request->type)) {
        ESP_LOGW(TAG,
                 "%s rejected: right door hardware is disabled",
                 door_command_name(request->type));
        return DOOR_RESULT_INTERLOCK_BLOCKED;
    }

    door_command_request_t effective_request = *request;
    effective_request.type = effective_motion_command(request->type);

    xSemaphoreTake(s_controller_mutex, portMAX_DELAY);
    if (s_busy) {
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_BUSY;
    }

    door_result_code_t precheck = precheck_motion(&effective_request);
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
    reverse.action = reverse.is_left
                         ? left_door_open_action()
                         : right_door_open_action();
    reverse.display_action = "ANTI-PINCH";

    limit_snapshot_t initial = read_limits_debounced();
    bool already_open = reverse.is_left
                            ? initial.left_open
                            : initial.right_open;
    if (initial.estop_active ||
        has_limit_conflict(&initial) ||
        already_open) {
        if (initial.estop_active) {
            return DOOR_RESULT_ESTOP_ACTIVE;
        }
        if (has_limit_conflict(&initial)) {
            return DOOR_RESULT_LIMIT_CONFLICT;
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
    const TickType_t limit_filter_ticks =
        pdMS_TO_TICKS(DOOR_LIMIT_MOTION_FILTER_MS);
    const TickType_t estop_debounce_ticks =
        pdMS_TO_TICKS(config->estop_debounce_ms);
    const TickType_t overcurrent_duration_ticks =
        pdMS_TO_TICKS(config->overcurrent_duration_ms);

    int current_duty = 0;
    int next_ramp_ms = 0;
    bool target_was_active = false;
    bool conflict_was_active = false;
    bool estop_was_active = false;
    bool overcurrent_was_active = false;
    TickType_t target_active_since = 0;
    TickType_t conflict_active_since = 0;
    TickType_t estop_active_since = 0;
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

        bool open_limit_active = reverse.is_left
                                     ? limits.left_open
                                     : limits.right_open;
        bool target_ready = signal_is_stable_active(
            open_limit_active,
            now,
            limit_filter_ticks,
            &target_was_active,
            &target_active_since);
        bool conflict_ready = signal_is_stable_active(
            has_limit_conflict(&limits),
            now,
            limit_filter_ticks,
            &conflict_was_active,
            &conflict_active_since);
        if (target_ready || conflict_ready) {
            stop_selected_motor(reverse.door);
            limit_snapshot_t confirmed = read_limits_debounced();

            if (door_stop_requested()) {
                reverse_result = DOOR_RESULT_STOPPED;
                break;
            }
            if (confirmed.estop_active) {
                reverse_result = DOOR_RESULT_ESTOP_ACTIVE;
                break;
            }
            if (has_limit_conflict(&confirmed)) {
                reverse_result = DOOR_RESULT_LIMIT_CONFLICT;
                break;
            }

            bool target_confirmed = reverse.is_left
                                        ? confirmed.left_open
                                        : confirmed.right_open;
            if (target_confirmed) {
                ESP_LOGI(TAG,
                         "anti-pinch reverse target limit GPIO%d confirmed; motor stopped",
                         (int)reverse.action->limit_gpio);
                break;
            }

            ESP_LOGW(TAG,
                     "anti-pinch reverse ignored transient GPIO%d limit signal",
                     (int)reverse.action->limit_gpio);
            if (!wait_direction_switch_delay()) {
                reverse_result = DOOR_RESULT_STOPPED;
                break;
            }
            current_duty = 0;
            next_ramp_ms = (int)pdTICKS_TO_MS(
                xTaskGetTickCount() - start_tick);
            target_was_active = false;
            conflict_was_active = false;
            continue;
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

static bool paired_target_active(const paired_motion_context_t *context,
                                 const limit_snapshot_t *limits,
                                 bool left)
{
    if (context->is_opening) {
        return left ? limits->left_open : limits->right_open;
    }
    return left ? limits->left_close : limits->right_close;
}

static door_position_t paired_target_position(
    const paired_motion_context_t *context)
{
    return context->is_opening ? DOOR_POSITION_OPEN
                               : DOOR_POSITION_CLOSED;
}

static door_position_t paired_running_position(
    const paired_motion_context_t *context)
{
    return context->is_opening ? DOOR_POSITION_OPENING
                               : DOOR_POSITION_CLOSING;
}

static door_motor_state_t paired_motor_state(
    const paired_motion_context_t *context,
    bool left_running,
    bool right_running)
{
    if (left_running && right_running) {
        return context->is_opening ? DOOR_MOTOR_BOTH_OPENING
                                   : DOOR_MOTOR_BOTH_CLOSING;
    }
    if (left_running) {
        return context->is_opening ? DOOR_MOTOR_LEFT_OPENING
                                   : DOOR_MOTOR_LEFT_CLOSING;
    }
    if (right_running) {
        return context->is_opening ? DOOR_MOTOR_RIGHT_OPENING
                                   : DOOR_MOTOR_RIGHT_CLOSING;
    }
    return DOOR_MOTOR_STOPPED;
}

static void update_paired_motion_status(
    const paired_motion_context_t *context,
    bool left_running,
    bool right_running)
{
    door_status_snapshot_t status;
    door_status_get(&status);

    door_position_t target = paired_target_position(context);
    door_position_t running = paired_running_position(context);
    status.left = left_running ? running : target;
    status.right = right_running ? running : target;
    status.motor = paired_motor_state(context, left_running, right_running);

    door_status_update(status.left,
                       status.right,
                       status.motor,
                       status.faults);
}

static void finish_paired_motion(const paired_motion_context_t *context,
                                 door_result_code_t result)
{
    door_status_snapshot_t status;
    door_status_get(&status);
    status.motor = DOOR_MOTOR_STOPPED;

    if (result == DOOR_RESULT_OK) {
        status.left = paired_target_position(context);
        status.right = paired_target_position(context);
        oled_display_show_door_ok("BOTH", context->display_action);
    } else {
        limit_snapshot_t limits = read_limits();
        status.left = position_from_limits(limits.left_open,
                                           limits.left_close);
        status.right = position_from_limits(limits.right_open,
                                            limits.right_close);

        if (result == DOOR_RESULT_STOPPED ||
            result == DOOR_RESULT_ESTOP_ACTIVE) {
            if (status.left == DOOR_POSITION_UNKNOWN) {
                status.left = DOOR_POSITION_STOPPED;
            }
            if (status.right == DOOR_POSITION_UNKNOWN) {
                status.right = DOOR_POSITION_STOPPED;
            }
        } else {
            if (status.left == DOOR_POSITION_UNKNOWN) {
                status.left = DOOR_POSITION_FAULT;
            }
            if (status.right == DOOR_POSITION_UNKNOWN) {
                status.right = DOOR_POSITION_FAULT;
            }
        }

        switch (result) {
        case DOOR_RESULT_LIMIT_CONFLICT:
            status.faults |= DOOR_FAULT_LIMIT_CONFLICT;
            break;
        case DOOR_RESULT_OPEN_TIMEOUT:
            status.faults |= DOOR_FAULT_OPEN_TIMEOUT;
            break;
        case DOOR_RESULT_CLOSE_TIMEOUT:
            status.faults |= DOOR_FAULT_CLOSE_TIMEOUT;
            break;
        case DOOR_RESULT_ESTOP_ACTIVE:
            status.faults |= DOOR_FAULT_ESTOP_ACTIVE;
            break;
        case DOOR_RESULT_SAFETY_UNAVAILABLE:
            status.faults |= DOOR_FAULT_SAFETY_UNAVAILABLE;
            break;
        default:
            break;
        }

        if (result == DOOR_RESULT_STOPPED ||
            result == DOOR_RESULT_ESTOP_ACTIVE) {
            oled_display_show_stopped();
        } else {
            oled_display_show_door_fault("BOTH", context->display_action);
        }
    }

    door_status_update(status.left,
                       status.right,
                       status.motor,
                       status.faults);
}

static void stop_paired_motor_if_running(door_t *door, bool *running)
{
    if (*running) {
        stop_selected_motor(door);
        *running = false;
    }
}

static door_result_code_t execute_paired_motion(
    const door_command_request_t *request)
{
    paired_motion_context_t context;
    if (!paired_motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }
    const app_config_t *config = app_config_get();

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
        finish_paired_motion(&context, DOOR_RESULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    bool left_running = !paired_target_active(&context, &limits, true);
    bool right_running = !paired_target_active(&context, &limits, false);
    if (!left_running && !right_running) {
        finish_paired_motion(&context, DOOR_RESULT_OK);
        return DOOR_RESULT_OK;
    }

    if (!wait_direction_switch_delay()) {
        finish_paired_motion(&context, DOOR_RESULT_STOPPED);
        return DOOR_RESULT_STOPPED;
    }

    limits = read_limits_debounced();
    if (door_stop_requested()) {
        finish_paired_motion(&context, DOOR_RESULT_STOPPED);
        return DOOR_RESULT_STOPPED;
    }
    if (limits.estop_active) {
        finish_paired_motion(&context, DOOR_RESULT_ESTOP_ACTIVE);
        return DOOR_RESULT_ESTOP_ACTIVE;
    }
    if (has_limit_conflict(&limits)) {
        finish_paired_motion(&context, DOOR_RESULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    left_running = !paired_target_active(&context, &limits, true);
    right_running = !paired_target_active(&context, &limits, false);
    if (!left_running && !right_running) {
        finish_paired_motion(&context, DOOR_RESULT_OK);
        return DOOR_RESULT_OK;
    }

    update_paired_motion_status(&context, left_running, right_running);
    oled_display_show_door_running("BOTH", context.display_action);

    const int left_target_duty =
        door_speed_percent_to_duty(context.left.action->speed_percent);
    const int right_target_duty =
        door_speed_percent_to_duty(context.right.action->speed_percent);
    const int ramp_step =
        door_speed_percent_to_duty(DOOR_SOFT_START_STEP_PERCENT);
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t limit_filter_ticks =
        pdMS_TO_TICKS(DOOR_LIMIT_MOTION_FILTER_MS);
    const TickType_t estop_debounce_ticks =
        pdMS_TO_TICKS(config->estop_debounce_ms);

    int left_duty = 0;
    int right_duty = 0;
    int next_ramp_ms = 0;
    int elapsed_ms = 0;
    bool left_target_was_active = false;
    bool right_target_was_active = false;
    bool conflict_was_active = false;
    bool estop_was_active = false;
    TickType_t left_target_active_since = 0;
    TickType_t right_target_active_since = 0;
    TickType_t conflict_active_since = 0;
    TickType_t estop_active_since = 0;

    door_result_code_t result = DOOR_RESULT_STOPPED;

    while (1) {
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        if (door_stop_requested()) {
            result = DOOR_RESULT_STOPPED;
            break;
        }

        TickType_t now = xTaskGetTickCount();
        elapsed_ms = (int)pdTICKS_TO_MS(now - start_tick);
        if (config->motion_failsafe_timeout_ms > 0U &&
            elapsed_ms >= (int)config->motion_failsafe_timeout_ms) {
            ESP_LOGE(TAG,
                     "%s failsafe timeout after %d ms",
                     door_command_name(request->type),
                     elapsed_ms);
            result = context.is_opening
                         ? DOOR_RESULT_OPEN_TIMEOUT
                         : DOOR_RESULT_CLOSE_TIMEOUT;
            break;
        }

        limits = read_limits();

        if (limits.estop_active) {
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

        bool left_target_active =
            paired_target_active(&context, &limits, true);
        bool right_target_active =
            paired_target_active(&context, &limits, false);
        bool left_target_ready = signal_is_stable_active(
            left_running && left_target_active,
            now,
            limit_filter_ticks,
            &left_target_was_active,
            &left_target_active_since);
        bool right_target_ready = signal_is_stable_active(
            right_running && right_target_active,
            now,
            limit_filter_ticks,
            &right_target_was_active,
            &right_target_active_since);
        bool conflict_ready = signal_is_stable_active(
            has_limit_conflict(&limits),
            now,
            limit_filter_ticks,
            &conflict_was_active,
            &conflict_active_since);
        bool limit_candidate =
            left_target_ready || right_target_ready || conflict_ready;
        if (limit_candidate) {
            bool left_was_running = left_running;
            bool right_was_running = right_running;
            if (left_was_running) {
                stop_selected_motor(context.left.door);
            }
            if (right_was_running) {
                stop_selected_motor(context.right.door);
            }

            limit_snapshot_t confirmed = read_limits_debounced();
            if (door_stop_requested()) {
                left_running = false;
                right_running = false;
                result = DOOR_RESULT_STOPPED;
                break;
            }
            if (confirmed.estop_active) {
                left_running = false;
                right_running = false;
                result = DOOR_RESULT_ESTOP_ACTIVE;
                break;
            }
            if (has_limit_conflict(&confirmed)) {
                left_running = false;
                right_running = false;
                result = DOOR_RESULT_LIMIT_CONFLICT;
                break;
            }

            bool left_confirmed =
                left_was_running &&
                paired_target_active(&context, &confirmed, true);
            bool right_confirmed =
                right_was_running &&
                paired_target_active(&context, &confirmed, false);
            left_running = left_was_running && !left_confirmed;
            right_running = right_was_running && !right_confirmed;

            if (left_confirmed) {
                ESP_LOGI(TAG,
                         "left target limit GPIO%d confirmed; motor stopped",
                         (int)context.left.action->limit_gpio);
            } else if (left_was_running && left_target_active) {
                ESP_LOGW(TAG,
                         "left transient GPIO%d limit signal ignored",
                         (int)context.left.action->limit_gpio);
            }
            if (right_confirmed) {
                ESP_LOGI(TAG,
                         "right target limit GPIO%d confirmed; motor stopped",
                         (int)context.right.action->limit_gpio);
            } else if (right_was_running && right_target_active) {
                ESP_LOGW(TAG,
                         "right transient GPIO%d limit signal ignored",
                         (int)context.right.action->limit_gpio);
            }

            update_paired_motion_status(&context,
                                        left_running,
                                        right_running);
            if (!left_running && !right_running) {
                result = DOOR_RESULT_OK;
                break;
            }
            if (!wait_direction_switch_delay()) {
                result = DOOR_RESULT_STOPPED;
                break;
            }
            left_duty = 0;
            right_duty = 0;
            next_ramp_ms = (int)pdTICKS_TO_MS(
                xTaskGetTickCount() - start_tick);
            left_target_was_active = false;
            right_target_was_active = false;
            conflict_was_active = false;
            continue;
        }

        if (!left_running && !right_running) {
            result = DOOR_RESULT_OK;
            break;
        }

        if (elapsed_ms >= next_ramp_ms) {
            if (left_running && left_duty < left_target_duty) {
                left_duty += ramp_step;
                if (left_duty > left_target_duty) {
                    left_duty = left_target_duty;
                }
                door_set_motor(context.left.door,
                               left_duty,
                               context.left.action->a_level,
                               context.left.action->b_level);
            }
            if (right_running && right_duty < right_target_duty) {
                right_duty += ramp_step;
                if (right_duty > right_target_duty) {
                    right_duty = right_target_duty;
                }
                door_set_motor(context.right.door,
                               right_duty,
                               context.right.action->a_level,
                               context.right.action->b_level);
            }
            next_ramp_ms += DOOR_SOFT_START_STEP_MS;
        }

        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS));
    }

    stop_paired_motor_if_running(context.left.door, &left_running);
    stop_paired_motor_if_running(context.right.door, &right_running);
    finish_paired_motion(&context, result);

    ESP_LOGI(TAG,
             "%s completed: result=%s, elapsed=%d ms",
             door_command_name(request->type),
             door_result_code_name(result),
             elapsed_ms);
    return result;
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
     * enabled so manual movement or new faults cannot bypass safety checks.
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

    bool target_active = motion_target_is_active(&context, &limits);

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
    if (limits.estop_active) {
        report_prestart_failure(&context, DOOR_RESULT_ESTOP_ACTIVE);
        return DOOR_RESULT_ESTOP_ACTIVE;
    }
    if (has_limit_conflict(&limits)) {
        report_prestart_failure(&context, DOOR_RESULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }
    target_active = motion_target_is_active(&context, &limits);
    if (target_active) {
        finish_motion(&context, DOOR_RESULT_OK);
        return DOOR_RESULT_OK;
    }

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

    update_motion_started(&context);

    const int target_duty =
        door_speed_percent_to_duty(context.action->speed_percent);
    int current_duty = 0;
    int elapsed_ms = 0;
    int next_ramp_ms = 0;
    const int ramp_step =
        door_speed_percent_to_duty(DOOR_SOFT_START_STEP_PERCENT);
    const TickType_t start_tick = xTaskGetTickCount();
    const TickType_t limit_filter_ticks =
        pdMS_TO_TICKS(DOOR_LIMIT_MOTION_FILTER_MS);
    const TickType_t estop_debounce_ticks =
        pdMS_TO_TICKS(config->estop_debounce_ms);
    const TickType_t overcurrent_duration_ticks =
        pdMS_TO_TICKS(config->overcurrent_duration_ms);
    TickType_t estop_active_since = 0;
    TickType_t overcurrent_active_since = 0;
    TickType_t target_active_since = 0;
    TickType_t conflict_active_since = 0;
    bool estop_was_active = false;
    bool overcurrent_was_active = false;
    bool target_was_active = false;
    bool conflict_was_active = false;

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
        if (config->motion_failsafe_timeout_ms > 0U &&
            elapsed_ms >= (int)config->motion_failsafe_timeout_ms) {
            ESP_LOGE(TAG,
                     "%s failsafe timeout after %d ms",
                     door_command_name(request->type),
                     elapsed_ms);
            result = context.is_opening
                         ? DOOR_RESULT_OPEN_TIMEOUT
                         : DOOR_RESULT_CLOSE_TIMEOUT;
            break;
        }
        limits = read_limits();

        if (limits.estop_active) {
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

        target_active = motion_target_is_active(&context, &limits);

        bool target_ready = signal_is_stable_active(
            target_active,
            now,
            limit_filter_ticks,
            &target_was_active,
            &target_active_since);
        bool conflict_ready = signal_is_stable_active(
            has_limit_conflict(&limits),
            now,
            limit_filter_ticks,
            &conflict_was_active,
            &conflict_active_since);
        if (target_ready || conflict_ready) {
            stop_selected_motor(context.door);
            limit_snapshot_t confirmed = read_limits_debounced();

            if (door_stop_requested()) {
                result = DOOR_RESULT_STOPPED;
                break;
            }
            if (confirmed.estop_active) {
                result = DOOR_RESULT_ESTOP_ACTIVE;
                break;
            }
            if (has_limit_conflict(&confirmed)) {
                result = DOOR_RESULT_LIMIT_CONFLICT;
                break;
            }
            if (motion_target_is_active(&context, &confirmed)) {
                ESP_LOGI(TAG,
                         "%s target limit GPIO%d confirmed; motor stopped",
                         door_command_name(request->type),
                         (int)context.action->limit_gpio);
                result = DOOR_RESULT_OK;
                break;
            }

            ESP_LOGW(TAG,
                     "%s transient GPIO%d limit signal ignored; resuming",
                     door_command_name(request->type),
                     (int)context.action->limit_gpio);
            if (!wait_direction_switch_delay()) {
                result = DOOR_RESULT_STOPPED;
                break;
            }
            current_duty = 0;
            next_ramp_ms = (int)pdTICKS_TO_MS(
                xTaskGetTickCount() - start_tick);
            target_was_active = false;
            conflict_was_active = false;
            continue;
        }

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
        door_command_request_t effective_request = request;
        effective_request.type = effective_motion_command(request.type);
        door_result_code_t result =
            is_paired_motion_command(effective_request.type)
                ? execute_paired_motion(&effective_request)
                : execute_motion(&effective_request);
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
            if (candidate.estop_active) {
                detected_faults |= DOOR_FAULT_ESTOP_ACTIVE;
            }

            if (detected_faults != DOOR_FAULT_NONE) {
                door_stop(&g_left_door);
                door_stop(&g_right_door);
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
    door_stop(&g_right_door);
    atomic_store(&s_last_motor_stop_tick, xTaskGetTickCount());

    door_status_snapshot_t status;
    door_status_get(&status);

    if (status.motor == DOOR_MOTOR_LEFT_OPENING ||
        status.motor == DOOR_MOTOR_LEFT_CLOSING) {
        status.left = DOOR_POSITION_STOPPED;
    } else if (status.motor == DOOR_MOTOR_RIGHT_OPENING ||
               status.motor == DOOR_MOTOR_RIGHT_CLOSING) {
        status.right = DOOR_POSITION_STOPPED;
    } else if (status.motor == DOOR_MOTOR_BOTH_OPENING ||
               status.motor == DOOR_MOTOR_BOTH_CLOSING) {
        status.left = DOOR_POSITION_STOPPED;
        status.right = DOOR_POSITION_STOPPED;
    }

    door_status_update(status.left,
                       status.right,
                       DOOR_MOTOR_STOPPED,
                       status.faults);
    oled_display_show_stopped();
    ESP_LOGW(TAG, "stop applied to both motor outputs");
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
    if (limits.estop_active) {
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

    if (!app_config_is_valid()) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(
            &limits,
            status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_SAFETY_UNAVAILABLE;
    }

    if (!door_safety_estop_is_ready() ||
        !door_safety_current_is_ready()) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(
            &limits,
            status.faults | DOOR_FAULT_SAFETY_UNAVAILABLE);
        xSemaphoreGive(s_controller_mutex);
        return DOOR_RESULT_SAFETY_UNAVAILABLE;
    }

    if (!door_safety_current_fault_is_clear()) {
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
    door_stop(&g_right_door);
    atomic_store(&s_last_motor_stop_tick, xTaskGetTickCount());

    limit_snapshot_t limits = read_limits_debounced();
    uint32_t faults = DOOR_FAULT_NONE;
    if (has_limit_conflict(&limits)) {
        faults |= DOOR_FAULT_LIMIT_CONFLICT;
    }
    if (limits.estop_active) {
        faults |= DOOR_FAULT_ESTOP_ACTIVE;
    }
    if (!app_config_is_valid() ||
        !door_safety_estop_is_ready() ||
        !door_safety_current_is_ready()) {
        faults |= DOOR_FAULT_SAFETY_UNAVAILABLE;
    }

    door_position_t initial_left =
        position_from_limits(limits.left_open, limits.left_close);
    door_position_t initial_right =
        app_config_get()->right_door_enabled
            ? position_from_limits(limits.right_open, limits.right_close)
            : DOOR_POSITION_STOPPED;
    door_status_init(initial_left, initial_right, faults);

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
             "controller ready: left=%s, right=%s, faults=0x%08lx",
             door_position_name(initial_left),
             app_config_get()->right_door_enabled
                 ? door_position_name(initial_right)
                 : "disabled",
             (unsigned long)faults);
}
