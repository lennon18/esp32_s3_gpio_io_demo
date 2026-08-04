#include "door_controller.h"

#include <stdint.h>

#include "app_config.h"
#include "door_common.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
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
static TickType_t s_last_motor_stop_tick;

static limit_snapshot_t read_limits(void)
{
    limit_snapshot_t limits = {
        .left_open = door_limit_is_active(g_left_door.open_limit_gpio),
        .left_close = door_limit_is_active(g_left_door.close_limit_gpio),
        .right_open = door_limit_is_active(g_right_door.open_limit_gpio),
        .right_close = door_limit_is_active(g_right_door.close_limit_gpio),
    };
    return limits;
}

static bool limits_equal(const limit_snapshot_t *a,
                         const limit_snapshot_t *b)
{
    return a->left_open == b->left_open &&
           a->left_close == b->left_close &&
           a->right_open == b->right_open &&
           a->right_close == b->right_close;
}

/* 连续稳定 50 ms 后才把限位状态用于启动判断和故障复位。 */
static limit_snapshot_t read_limits_debounced(void)
{
    limit_snapshot_t candidate = read_limits();
    int stable_ms = 0;

    while (stable_ms < DOOR_LIMIT_DEBOUNCE_MS) {
        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS));
        limit_snapshot_t current = read_limits();

        if (limits_equal(&candidate, &current)) {
            stable_ms += DOOR_LIMIT_POLL_MS;
        } else {
            candidate = current;
            stable_ms = 0;
        }
    }

    return candidate;
}

static bool has_limit_conflict(const limit_snapshot_t *limits)
{
    return (limits->left_open && limits->left_close) ||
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
    door_position_t left =
        position_from_limits(limits->left_open, limits->left_close);
    door_position_t right =
        position_from_limits(limits->right_open, limits->right_close);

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

static door_result_code_t precheck_motion(
    const door_command_request_t *request)
{
    motion_context_t context;
    if (!motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
    }

    /*
     * 提交命令时使用消抖后的真实限位，而不是只依赖状态缓存。
     * 这样限位线刚刚变化时，也不会用旧的 closed 状态错误放行开门。
     */
    limit_snapshot_t limits = read_limits_debounced();
    if (has_limit_conflict(&limits)) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(&limits,
                           status.faults | DOOR_FAULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    door_status_snapshot_t status;
    door_status_get(&status);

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

    /* 未知位置时只允许执行关门归位，禁止直接开门。 */
    if (context.is_opening && current == DOOR_POSITION_UNKNOWN) {
        return DOOR_RESULT_POSITION_UNKNOWN;
    }

    /* 开任意一扇门前，另一扇门必须由关门限位确认处于 closed。 */
    if (context.is_opening && opposite != DOOR_POSITION_CLOSED) {
        return DOOR_RESULT_INTERLOCK_BLOCKED;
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
    s_last_motor_stop_tick = xTaskGetTickCount();
}

static bool wait_direction_switch_delay(void)
{
    const app_config_t *config = app_config_get();
    TickType_t required =
        pdMS_TO_TICKS(config->direction_switch_delay_ms);
    TickType_t elapsed = xTaskGetTickCount() - s_last_motor_stop_tick;

    while (elapsed < required) {
        if (door_stop_requested()) {
            return false;
        }

        TickType_t remaining = required - elapsed;
        TickType_t slice = pdMS_TO_TICKS(DOOR_LIMIT_POLL_MS);
        vTaskDelay(remaining < slice ? remaining : slice);
        elapsed = xTaskGetTickCount() - s_last_motor_stop_tick;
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

static door_result_code_t execute_motion(
    const door_command_request_t *request)
{
    motion_context_t context;
    if (!motion_context_from_command(request->type, &context)) {
        return DOOR_RESULT_INVALID_COMMAND;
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
        finish_motion(&context, DOOR_RESULT_STOPPED);
        return DOOR_RESULT_STOPPED;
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
    const TickType_t timeout_ticks =
        pdMS_TO_TICKS(context.action->timeout_ms);
    const TickType_t debounce_ticks =
        pdMS_TO_TICKS(DOOR_LIMIT_DEBOUNCE_MS);
    TickType_t target_active_since = 0;
    TickType_t conflict_active_since = 0;
    bool target_was_active = false;
    bool conflict_was_active = false;

    door_result_code_t result = context.is_opening
                                    ? DOOR_RESULT_OPEN_TIMEOUT
                                    : DOOR_RESULT_CLOSE_TIMEOUT;

    while ((xTaskGetTickCount() - start_tick) < timeout_ticks) {
        if (door_stop_requested()) {
            result = DOOR_RESULT_STOPPED;
            break;
        }

        TickType_t now = xTaskGetTickCount();
        elapsed_ms =
            (int)pdTICKS_TO_MS(now - start_tick);
        limits = read_limits();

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

        door_result_code_t result = execute_motion(&request);
        set_busy(false);

        if (s_complete_callback != NULL) {
            s_complete_callback(&request, result);
        }
    }
}

/*
 * 空闲时持续监视四个限位，使人工移动门体后的状态也能被状态上报发现。
 * 动作执行期间由控制循环以 10 ms 周期负责更高优先级的安全检查。
 */
static void limit_monitor_task(void *arg)
{
    (void)arg;
    limit_snapshot_t candidate = read_limits();
    int stable_ms = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(DOOR_LIMIT_WATCH_POLL_MS));
        limit_snapshot_t current = read_limits();

        if (limits_equal(&candidate, &current)) {
            stable_ms += DOOR_LIMIT_WATCH_POLL_MS;
        } else {
            candidate = current;
            stable_ms = 0;
        }

        if (!get_busy() && stable_ms >= DOOR_LIMIT_DEBOUNCE_MS) {
            door_status_snapshot_t status;
            door_status_get(&status);

            if (has_limit_conflict(&candidate)) {
                door_stop_all(&g_left_door, &g_right_door);
                status_from_limits(
                    &candidate,
                    status.faults | DOOR_FAULT_LIMIT_CONFLICT);
            } else if (status.faults == DOOR_FAULT_NONE) {
                status_from_limits(&candidate, DOOR_FAULT_NONE);
            }

            stable_ms = 0;
        }
    }
}

void door_controller_stop_now(void)
{
    door_request_stop();
    door_stop_all(&g_left_door, &g_right_door);
    s_last_motor_stop_tick = xTaskGetTickCount();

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
    ESP_LOGW(TAG, "emergency stop applied to both motor outputs");
}

door_result_code_t door_controller_reset_faults(void)
{
    if (get_busy()) {
        return DOOR_RESULT_BUSY;
    }

    limit_snapshot_t limits = read_limits_debounced();
    if (has_limit_conflict(&limits)) {
        door_status_snapshot_t status;
        door_status_get(&status);
        status_from_limits(&limits,
                           status.faults | DOOR_FAULT_LIMIT_CONFLICT);
        return DOOR_RESULT_LIMIT_CONFLICT;
    }

    door_clear_stop_request();
    status_from_limits(&limits, DOOR_FAULT_NONE);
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

    door_stop_all(&g_left_door, &g_right_door);
    s_last_motor_stop_tick = xTaskGetTickCount();

    limit_snapshot_t limits = read_limits_debounced();
    uint32_t faults = has_limit_conflict(&limits)
                          ? DOOR_FAULT_LIMIT_CONFLICT
                          : DOOR_FAULT_NONE;

    door_status_init(
        position_from_limits(limits.left_open, limits.left_close),
        position_from_limits(limits.right_open, limits.right_close),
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
             "controller ready: left=%s, right=%s, faults=0x%08lx",
             door_position_name(
                 position_from_limits(limits.left_open, limits.left_close)),
             door_position_name(
                 position_from_limits(limits.right_open, limits.right_close)),
             (unsigned long)faults);
}
