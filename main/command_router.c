#include "command_router.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "door_command.h"
#include "door_controller.h"
#include "door_status.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "mqtt_comm.h"

static const char *TAG = "command_router";

#define COMMAND_CACHE_SIZE 16

typedef enum {
    CACHE_STAGE_EMPTY = 0,
    CACHE_STAGE_ACCEPTED,
    CACHE_STAGE_COMPLETED,
    CACHE_STAGE_FAILED,
    CACHE_STAGE_REJECTED,
} cache_stage_t;

typedef struct {
    bool used;
    char cmd_id[DOOR_CMD_ID_MAX_LEN + 1];
    cache_stage_t stage;
    door_result_code_t code;
} command_cache_entry_t;

static SemaphoreHandle_t s_cache_mutex;
static command_cache_entry_t s_cache[COMMAND_CACHE_SIZE];
static size_t s_cache_replace_index;
static uint32_t s_serial_sequence;

static const char *cache_stage_name(cache_stage_t stage)
{
    switch (stage) {
    case CACHE_STAGE_ACCEPTED:
        return "accepted";
    case CACHE_STAGE_COMPLETED:
        return "completed";
    case CACHE_STAGE_FAILED:
        return "failed";
    case CACHE_STAGE_REJECTED:
        return "rejected";
    case CACHE_STAGE_EMPTY:
    default:
        return "rejected";
    }
}

/* 调用方必须持有 s_cache_mutex。 */
static command_cache_entry_t *find_cache_entry_locked(
    const char *cmd_id)
{
    for (size_t i = 0; i < COMMAND_CACHE_SIZE; ++i) {
        if (s_cache[i].used &&
            strcmp(s_cache[i].cmd_id, cmd_id) == 0) {
            return &s_cache[i];
        }
    }

    return NULL;
}

/* 调用方必须持有 s_cache_mutex。 */
static command_cache_entry_t *allocate_cache_entry_locked(
    const char *cmd_id)
{
    for (size_t i = 0; i < COMMAND_CACHE_SIZE; ++i) {
        if (!s_cache[i].used) {
            s_cache[i].used = true;
            snprintf(s_cache[i].cmd_id,
                     sizeof(s_cache[i].cmd_id),
                     "%s",
                     cmd_id);
            return &s_cache[i];
        }
    }

    /*
     * 不覆盖仍在执行的 accepted 项。
     * 正式控制器一次只接受一个动作，因此总能找到可替换的历史项。
     */
    for (size_t checked = 0;
         checked < COMMAND_CACHE_SIZE;
         ++checked) {
        size_t index =
            (s_cache_replace_index + checked) % COMMAND_CACHE_SIZE;
        if (s_cache[index].stage != CACHE_STAGE_ACCEPTED) {
            s_cache_replace_index =
                (index + 1U) % COMMAND_CACHE_SIZE;
            memset(&s_cache[index], 0, sizeof(s_cache[index]));
            s_cache[index].used = true;
            snprintf(s_cache[index].cmd_id,
                     sizeof(s_cache[index].cmd_id),
                     "%s",
                     cmd_id);
            return &s_cache[index];
        }
    }

    return NULL;
}

static void cache_set(const char *cmd_id,
                      cache_stage_t stage,
                      door_result_code_t code)
{
    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    command_cache_entry_t *entry =
        find_cache_entry_locked(cmd_id);

    if (entry == NULL) {
        entry = allocate_cache_entry_locked(cmd_id);
    }
    if (entry != NULL) {
        entry->stage = stage;
        entry->code = code;
    }

    xSemaphoreGive(s_cache_mutex);
}

static bool republish_duplicate_if_found(const char *cmd_id)
{
    cache_stage_t stage = CACHE_STAGE_EMPTY;
    door_result_code_t code = DOOR_RESULT_INTERNAL_ERROR;
    bool found = false;

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    command_cache_entry_t *entry =
        find_cache_entry_locked(cmd_id);
    if (entry != NULL) {
        stage = entry->stage;
        code = entry->code;
        found = true;
    }
    xSemaphoreGive(s_cache_mutex);

    if (found) {
        ESP_LOGW(TAG,
                 "duplicate cmd_id=%s; action will not execute again",
                 cmd_id);
        mqtt_comm_publish_reply(cmd_id,
                                cache_stage_name(stage),
                                door_result_code_name(code));
    }

    return found;
}

static void publish_mqtt_stage(const door_command_request_t *request,
                               cache_stage_t stage,
                               door_result_code_t code)
{
    cache_set(request->cmd_id, stage, code);
    mqtt_comm_publish_reply(request->cmd_id,
                            cache_stage_name(stage),
                            door_result_code_name(code));
}

static void controller_complete_callback(
    const door_command_request_t *request,
    door_result_code_t result)
{
    cache_stage_t stage =
        result == DOOR_RESULT_OK
            ? CACHE_STAGE_COMPLETED
            : CACHE_STAGE_FAILED;

    if (request->source == DOOR_COMMAND_SOURCE_MQTT) {
        publish_mqtt_stage(request, stage, result);
    } else {
        ESP_LOGI(TAG,
                 "serial command %s completed: %s",
                 door_command_name(request->type),
                 door_result_code_name(result));
    }

    mqtt_comm_publish_status_now();
}

static void log_current_status(void)
{
    door_status_snapshot_t status;
    door_status_get(&status);

    ESP_LOGI(TAG,
             "status: left=%s, right=%s, motor=%s, faults=0x%08lx",
             door_position_name(status.left),
             door_position_name(status.right),
             door_motor_state_name(status.motor),
             (unsigned long)status.faults);
}

static void process_mqtt_request(
    const door_command_request_t *request)
{
    if (door_command_is_motion(request->type)) {
        /*
         * 在缓存锁内提交，避免极短动作先 completed、后又被 accepted 覆盖。
         */
        xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
        command_cache_entry_t *entry =
            allocate_cache_entry_locked(request->cmd_id);
        door_result_code_t result =
            door_controller_submit(request);

        if (entry != NULL) {
            entry->stage = result == DOOR_RESULT_OK
                               ? CACHE_STAGE_ACCEPTED
                               : CACHE_STAGE_REJECTED;
            entry->code = result;
        }

        /*
         * 在释放缓存锁之前发布 accepted/rejected。控制任务的完成回调也需要
         * 获取同一把锁，因此可以保证极短动作也不会先发布 completed。
         */
        mqtt_comm_publish_reply(
            request->cmd_id,
            result == DOOR_RESULT_OK ? "accepted" : "rejected",
            door_result_code_name(result));
        xSemaphoreGive(s_cache_mutex);
        return;
    }

    switch (request->type) {
    case DOOR_COMMAND_STOP:
        publish_mqtt_stage(request,
                           CACHE_STAGE_ACCEPTED,
                           DOOR_RESULT_OK);
        door_controller_stop_now();
        publish_mqtt_stage(request,
                           CACHE_STAGE_COMPLETED,
                           DOOR_RESULT_OK);
        mqtt_comm_publish_status_now();
        break;

    case DOOR_COMMAND_RESET_FAULT: {
        door_result_code_t result =
            door_controller_reset_faults();
        if (result != DOOR_RESULT_OK) {
            publish_mqtt_stage(request,
                               CACHE_STAGE_REJECTED,
                               result);
            break;
        }

        publish_mqtt_stage(request,
                           CACHE_STAGE_ACCEPTED,
                           DOOR_RESULT_OK);
        publish_mqtt_stage(request,
                           CACHE_STAGE_COMPLETED,
                           DOOR_RESULT_OK);
        mqtt_comm_publish_status_now();
        break;
    }

    case DOOR_COMMAND_QUERY_STATUS:
        publish_mqtt_stage(request,
                           CACHE_STAGE_ACCEPTED,
                           DOOR_RESULT_OK);
        mqtt_comm_publish_status_now();
        publish_mqtt_stage(request,
                           CACHE_STAGE_COMPLETED,
                           DOOR_RESULT_OK);
        break;

    default:
        publish_mqtt_stage(request,
                           CACHE_STAGE_REJECTED,
                           DOOR_RESULT_INVALID_COMMAND);
        break;
    }
}

static bool validate_cmd_id(const char *cmd_id)
{
    if (cmd_id == NULL) {
        return false;
    }

    size_t length = strlen(cmd_id);
    return length > 0 && length <= DOOR_CMD_ID_MAX_LEN;
}

void command_router_handle_mqtt(const char *payload,
                                size_t payload_length,
                                bool retained,
                                int qos)
{
    cJSON *root =
        cJSON_ParseWithLength(payload, payload_length);
    if (root == NULL || !cJSON_IsObject(root)) {
        ESP_LOGW(TAG, "MQTT command rejected: invalid JSON");
        mqtt_comm_publish_reply("",
                                "rejected",
                                door_result_code_name(
                                    DOOR_RESULT_INVALID_JSON));
        cJSON_Delete(root);
        return;
    }

    cJSON *cmd_id_item =
        cJSON_GetObjectItemCaseSensitive(root, "cmd_id");
    cJSON *command_item =
        cJSON_GetObjectItemCaseSensitive(root, "command");
    const char *cmd_id =
        cJSON_IsString(cmd_id_item)
            ? cJSON_GetStringValue(cmd_id_item)
            : NULL;
    const char *command_name =
        cJSON_IsString(command_item)
            ? cJSON_GetStringValue(command_item)
            : NULL;

    if (!validate_cmd_id(cmd_id)) {
        ESP_LOGW(TAG, "MQTT command rejected: invalid cmd_id");
        mqtt_comm_publish_reply("",
                                "rejected",
                                door_result_code_name(
                                    DOOR_RESULT_INVALID_CMD_ID));
        cJSON_Delete(root);
        return;
    }

    if (retained) {
        cache_set(cmd_id,
                  CACHE_STAGE_REJECTED,
                  DOOR_RESULT_RETAIN_NOT_ALLOWED);
        mqtt_comm_publish_reply(
            cmd_id,
            "rejected",
            door_result_code_name(
                DOOR_RESULT_RETAIN_NOT_ALLOWED));
        cJSON_Delete(root);
        return;
    }

    if (qos != 1) {
        cache_set(cmd_id,
                  CACHE_STAGE_REJECTED,
                  DOOR_RESULT_QOS_1_REQUIRED);
        mqtt_comm_publish_reply(
            cmd_id,
            "rejected",
            door_result_code_name(
                DOOR_RESULT_QOS_1_REQUIRED));
        cJSON_Delete(root);
        return;
    }

    if (republish_duplicate_if_found(cmd_id)) {
        cJSON_Delete(root);
        return;
    }

    door_command_type_t command =
        door_command_from_name(command_name);
    if (command == DOOR_COMMAND_INVALID) {
        cache_set(cmd_id,
                  CACHE_STAGE_REJECTED,
                  DOOR_RESULT_INVALID_COMMAND);
        mqtt_comm_publish_reply(
            cmd_id,
            "rejected",
            door_result_code_name(
                DOOR_RESULT_INVALID_COMMAND));
        cJSON_Delete(root);
        return;
    }

    door_command_request_t request = {
        .type = command,
        .source = DOOR_COMMAND_SOURCE_MQTT,
    };
    snprintf(request.cmd_id,
             sizeof(request.cmd_id),
             "%s",
             cmd_id);

    ESP_LOGI(TAG,
             "MQTT command: cmd_id=%s, command=%s",
             request.cmd_id,
             door_command_name(request.type));
    process_mqtt_request(&request);
    cJSON_Delete(root);
}

static door_command_type_t serial_command_from_line(
    const char *line)
{
    if (strcmp(line, "lopen") == 0 ||
        strcmp(line, "lo") == 0 ||
        strcmp(line, "open_left") == 0) {
        return DOOR_COMMAND_OPEN_LEFT;
    }
    if (strcmp(line, "lclose") == 0 ||
        strcmp(line, "lc") == 0 ||
        strcmp(line, "close_left") == 0) {
        return DOOR_COMMAND_CLOSE_LEFT;
    }
    if (strcmp(line, "ropen") == 0 ||
        strcmp(line, "ro") == 0 ||
        strcmp(line, "open_right") == 0) {
        return DOOR_COMMAND_OPEN_RIGHT;
    }
    if (strcmp(line, "rclose") == 0 ||
        strcmp(line, "rc") == 0 ||
        strcmp(line, "close_right") == 0) {
        return DOOR_COMMAND_CLOSE_RIGHT;
    }
    if (strcmp(line, "stop") == 0 ||
        strcmp(line, "s") == 0) {
        return DOOR_COMMAND_STOP;
    }
    if (strcmp(line, "reset") == 0 ||
        strcmp(line, "reset_fault") == 0) {
        return DOOR_COMMAND_RESET_FAULT;
    }
    if (strcmp(line, "status") == 0 ||
        strcmp(line, "st") == 0 ||
        strcmp(line, "query_status") == 0) {
        return DOOR_COMMAND_QUERY_STATUS;
    }

    return DOOR_COMMAND_INVALID;
}

bool command_router_handle_serial(const char *line)
{
    if (line == NULL) {
        return false;
    }

    if (strcmp(line, "open") == 0 ||
        strcmp(line, "close") == 0 ||
        strcmp(line, "open_all") == 0 ||
        strcmp(line, "close_all") == 0) {
        ESP_LOGW(TAG,
                 "dual-door command disabled: formal safety logic allows only one motor at a time");
        return true;
    }

    door_command_type_t command =
        serial_command_from_line(line);
    if (command == DOOR_COMMAND_INVALID) {
        return false;
    }

    door_command_request_t request = {
        .type = command,
        .source = DOOR_COMMAND_SOURCE_SERIAL,
    };
    s_serial_sequence++;
    snprintf(request.cmd_id,
             sizeof(request.cmd_id),
             "serial-%lu",
             (unsigned long)s_serial_sequence);

    if (door_command_is_motion(command)) {
        door_result_code_t result =
            door_controller_submit(&request);
        ESP_LOGI(TAG,
                 "serial command %s: %s",
                 door_command_name(command),
                 result == DOOR_RESULT_OK
                     ? "accepted"
                     : door_result_code_name(result));
        return true;
    }

    switch (command) {
    case DOOR_COMMAND_STOP:
        door_controller_stop_now();
        ESP_LOGI(TAG, "serial stop completed");
        break;
    case DOOR_COMMAND_RESET_FAULT: {
        door_result_code_t result =
            door_controller_reset_faults();
        ESP_LOGI(TAG,
                 "serial reset_fault: %s",
                 door_result_code_name(result));
        mqtt_comm_publish_status_now();
        break;
    }
    case DOOR_COMMAND_QUERY_STATUS:
        log_current_status();
        mqtt_comm_publish_status_now();
        break;
    default:
        return false;
    }

    return true;
}

void command_router_init(void)
{
    s_cache_mutex = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_cache_mutex == NULL ? ESP_ERR_NO_MEM : ESP_OK);

    door_controller_init(controller_complete_callback);
    ESP_LOGI(TAG, "command router ready; duplicate cache size=%d",
             COMMAND_CACHE_SIZE);
}
