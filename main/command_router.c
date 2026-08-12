#include "command_router.h"

#include <ctype.h>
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
#include "freertos/task.h"
#include "nvs.h"
#include "tcp_comm.h"

static const char *TAG = "command_router";

#define COMMAND_CACHE_SIZE 32
#define COMMAND_HISTORY_VERSION 2
#define COMMAND_REPLY_DEADLINE_MS 200

static const char *COMMAND_HISTORY_NAMESPACE = "cmd_history";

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
    door_command_type_t command;
    cache_stage_t stage;
    door_result_code_t code;
} command_cache_entry_t;

typedef struct __attribute__((packed)) {
    uint8_t version;
    uint8_t stage;
    uint16_t code;
    char cmd_id[DOOR_CMD_ID_MAX_LEN + 1];
    uint8_t command;
} persistent_command_entry_t;

_Static_assert(sizeof(persistent_command_entry_t) == 38U,
               "persistent command entry layout changed");

static SemaphoreHandle_t s_cache_mutex;
static command_cache_entry_t s_cache[COMMAND_CACHE_SIZE];
static size_t s_cache_replace_index;
static uint32_t s_serial_sequence;
static nvs_handle_t s_history_handle;
static bool s_history_ready;

static void history_key(size_t index, char *key, size_t key_size)
{
    snprintf(key, key_size, "cmd_%02u", (unsigned)index);
}

/* Caller must hold s_cache_mutex. */
static bool persist_cache_entry_locked(command_cache_entry_t *entry)
{
    if (!s_history_ready || entry == NULL) {
        return false;
    }

    ptrdiff_t index = entry - s_cache;
    if (index < 0 || index >= COMMAND_CACHE_SIZE) {
        return false;
    }

    persistent_command_entry_t stored = {
        .version = COMMAND_HISTORY_VERSION,
        .stage = (uint8_t)entry->stage,
        .code = (uint16_t)entry->code,
        .command = (uint8_t)entry->command,
    };
    snprintf(stored.cmd_id, sizeof(stored.cmd_id), "%s", entry->cmd_id);

    char key[8];
    history_key((size_t)index, key, sizeof(key));
    esp_err_t err = nvs_set_blob(s_history_handle,
                                 key,
                                 &stored,
                                 sizeof(stored));
    if (err == ESP_OK) {
        err = nvs_commit(s_history_handle);
    }
    if (err != ESP_OK) {
        s_history_ready = false;
        ESP_LOGE(TAG,
                 "command history write failed; robot TCP motion disabled: %s",
                 esp_err_to_name(err));
        return false;
    }
    return true;
}

static void load_command_history(void)
{
    esp_err_t err = nvs_open(COMMAND_HISTORY_NAMESPACE,
                             NVS_READWRITE,
                             &s_history_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG,
                 "command history unavailable; robot TCP motion disabled: %s",
                 esp_err_to_name(err));
        return;
    }

    s_history_ready = true;
    for (size_t i = 0; i < COMMAND_CACHE_SIZE; ++i) {
        char key[8];
        history_key(i, key, sizeof(key));
        size_t size = 0;
        err = nvs_get_blob(s_history_handle, key, NULL, &size);
        if (err == ESP_ERR_NVS_NOT_FOUND) {
            continue;
        }
        if (err != ESP_OK) {
            s_history_ready = false;
            ESP_LOGE(TAG,
                     "command history slot %u cannot be read; robot TCP motion disabled",
                     (unsigned)i);
            return;
        }

        persistent_command_entry_t stored = {0};
        bool migrated = false;
        if (size == sizeof(stored)) {
            err = nvs_get_blob(s_history_handle, key, &stored, &size);
            if (err == ESP_OK && stored.version == 1U) {
                stored.version = COMMAND_HISTORY_VERSION;
                stored.command = (uint8_t)DOOR_COMMAND_INVALID;
                migrated = true;
            }
        } else {
            err = ESP_ERR_INVALID_SIZE;
        }

        if (err != ESP_OK || stored.version != COMMAND_HISTORY_VERSION ||
            stored.stage < CACHE_STAGE_ACCEPTED ||
            stored.stage > CACHE_STAGE_REJECTED ||
            stored.code > DOOR_RESULT_INTERNAL_ERROR ||
            stored.command > DOOR_COMMAND_QUERY_STATUS ||
            stored.cmd_id[0] == '\0' ||
            stored.cmd_id[DOOR_CMD_ID_MAX_LEN] != '\0') {
            s_history_ready = false;
            ESP_LOGE(TAG,
                     "command history slot %u is invalid; robot TCP motion disabled",
                     (unsigned)i);
            return;
        }

        command_cache_entry_t *entry = &s_cache[i];
        entry->used = true;
        snprintf(entry->cmd_id, sizeof(entry->cmd_id), "%s", stored.cmd_id);
        entry->command = (door_command_type_t)stored.command;
        entry->stage = (cache_stage_t)stored.stage;
        entry->code = (door_result_code_t)stored.code;

        if (entry->stage == CACHE_STAGE_ACCEPTED) {
            entry->stage = CACHE_STAGE_FAILED;
            entry->code = DOOR_RESULT_INTERRUPTED;
            if (!persist_cache_entry_locked(entry)) {
                return;
            }
        } else if (migrated && !persist_cache_entry_locked(entry)) {
            return;
        }
    }

    ESP_LOGI(TAG,
             "persistent command history ready; slots=%d",
             COMMAND_CACHE_SIZE);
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
    const char *cmd_id,
    door_command_type_t command)
{
    for (size_t i = 0; i < COMMAND_CACHE_SIZE; ++i) {
        if (!s_cache[i].used) {
            s_cache[i].used = true;
            snprintf(s_cache[i].cmd_id,
                     sizeof(s_cache[i].cmd_id),
                     "%s",
                     cmd_id);
            s_cache[i].command = command;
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
            s_cache[index].command = command;
            return &s_cache[index];
        }
    }

    return NULL;
}

static bool cache_set(const char *cmd_id,
                       door_command_type_t command,
                       cache_stage_t stage,
                      door_result_code_t code)
{
    bool persisted = false;
    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    command_cache_entry_t *entry =
        find_cache_entry_locked(cmd_id);

    if (entry == NULL) {
        entry = allocate_cache_entry_locked(cmd_id, command);
    }
    if (entry != NULL) {
        entry->command = command;
        entry->stage = stage;
        entry->code = code;
        persisted = persist_cache_entry_locked(entry);
    }

    xSemaphoreGive(s_cache_mutex);
    return persisted;
}

static bool republish_duplicate_if_found(const char *cmd_id)
{
    cache_stage_t stage = CACHE_STAGE_EMPTY;
    door_result_code_t code = DOOR_RESULT_INTERNAL_ERROR;
    door_command_type_t command = DOOR_COMMAND_INVALID;
    bool found = false;

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    command_cache_entry_t *entry =
        find_cache_entry_locked(cmd_id);
    if (entry != NULL) {
        stage = entry->stage;
        code = entry->code;
        command = entry->command;
        found = true;
    }
    xSemaphoreGive(s_cache_mutex);

    if (found) {
        ESP_LOGW(TAG,
                 "duplicate cmd_id=%s; action will not execute again",
                 cmd_id);
        door_status_snapshot_t status;
        door_status_get(&status);
        const char *state = "fault";
        if (code == DOOR_RESULT_STOPPED) {
            state = "stopped";
        } else if (code == DOOR_RESULT_OK) {
            if (stage == CACHE_STAGE_ACCEPTED) {
                state = command == DOOR_COMMAND_OPEN_LEFT ||
                                command == DOOR_COMMAND_OPEN_RIGHT ||
                                command == DOOR_COMMAND_OPEN_ALL
                            ? "opening"
                            : command == DOOR_COMMAND_CLOSE_LEFT ||
                                      command == DOOR_COMMAND_CLOSE_RIGHT ||
                                      command == DOOR_COMMAND_CLOSE_ALL
                                  ? "closing"
                                  : "stopped";
            } else if (command == DOOR_COMMAND_OPEN_LEFT ||
                       command == DOOR_COMMAND_OPEN_RIGHT ||
                       command == DOOR_COMMAND_OPEN_ALL) {
                state = "opened";
            } else if (command == DOOR_COMMAND_CLOSE_LEFT ||
                       command == DOOR_COMMAND_CLOSE_RIGHT ||
                       command == DOOR_COMMAND_CLOSE_ALL) {
                state = "closed";
            } else if (status.faults != DOOR_FAULT_NONE) {
                state = "fault";
            } else if (status.motor != DOOR_MOTOR_STOPPED) {
                state = strstr(door_motor_state_name(status.motor),
                               "opening") != NULL
                            ? "opening"
                            : "closing";
            } else if (status.left == DOOR_POSITION_OPEN ||
                       status.right == DOOR_POSITION_OPEN) {
                state = "opened";
            } else if (status.left == DOOR_POSITION_CLOSED) {
                state = "closed";
            } else {
                state = "stopped";
            }
        }
        tcp_comm_publish_command_state(cmd_id, state);
    }

    return found;
}

static const char *command_state(door_command_type_t command,
                                 cache_stage_t stage,
                                 door_result_code_t code)
{
    if (code != DOOR_RESULT_OK) {
        return code == DOOR_RESULT_STOPPED ? "stopped" : "fault";
    }

    bool opening = command == DOOR_COMMAND_OPEN_LEFT ||
                   command == DOOR_COMMAND_OPEN_RIGHT ||
                   command == DOOR_COMMAND_OPEN_ALL;
    bool closing = command == DOOR_COMMAND_CLOSE_LEFT ||
                   command == DOOR_COMMAND_CLOSE_RIGHT ||
                   command == DOOR_COMMAND_CLOSE_ALL;
    if (stage == CACHE_STAGE_ACCEPTED) {
        if (opening) {
            return "opening";
        }
        if (closing) {
            return "closing";
        }
    } else {
        if (opening) {
            return "opened";
        }
        if (closing) {
            return "closed";
        }
    }

    if (command == DOOR_COMMAND_STOP) {
        return "stopped";
    }

    door_status_snapshot_t status;
    door_status_get(&status);
    if (status.faults != DOOR_FAULT_NONE) {
        return "fault";
    }
    if (status.motor != DOOR_MOTOR_STOPPED) {
        return strstr(door_motor_state_name(status.motor), "opening") != NULL
                   ? "opening"
                   : "closing";
    }
    if (status.left == DOOR_POSITION_OPEN ||
        status.right == DOOR_POSITION_OPEN) {
        return "opened";
    }
    if (status.left == DOOR_POSITION_CLOSED) {
        return "closed";
    }
    return "stopped";
}

static void publish_tcp_stage(const door_command_request_t *request,
                              cache_stage_t stage,
                              door_result_code_t code)
{
    cache_set(request->cmd_id, request->type, stage, code);
    tcp_comm_publish_command_state(request->cmd_id,
                                   command_state(request->type,
                                                 stage,
                                                 code));
}

static void controller_complete_callback(
    const door_command_request_t *request,
    door_result_code_t result)
{
    cache_stage_t stage =
        result == DOOR_RESULT_OK
            ? CACHE_STAGE_COMPLETED
            : CACHE_STAGE_FAILED;

    if (request->source == DOOR_COMMAND_SOURCE_TCP) {
        publish_tcp_stage(request, stage, result);
    } else {
        ESP_LOGI(TAG,
                 "serial command %s completed: %s",
                 door_command_name(request->type),
                 door_result_code_name(result));
    }

    tcp_comm_publish_status_now();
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

static void process_tcp_request(
    const door_command_request_t *request)
{
    if (door_command_is_motion(request->type)) {
        /*
         * 在缓存锁内提交，避免极短动作先 completed、后又被 accepted 覆盖。
         */
        xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
        command_cache_entry_t *entry =
            allocate_cache_entry_locked(request->cmd_id, request->type);
        if (entry == NULL) {
            tcp_comm_publish_command_state(request->cmd_id, "fault");
            xSemaphoreGive(s_cache_mutex);
            return;
        }

        /*
         * Persist the id before queueing any motor action. If power is lost
         * after this point, boot recovery converts it to failed/INTERRUPTED.
         */
        entry->stage = CACHE_STAGE_ACCEPTED;
        entry->code = DOOR_RESULT_INTERRUPTED;
        if (!persist_cache_entry_locked(entry)) {
            entry->stage = CACHE_STAGE_REJECTED;
            entry->code = DOOR_RESULT_PERSISTENCE_ERROR;
            tcp_comm_publish_command_state(request->cmd_id, "fault");
            xSemaphoreGive(s_cache_mutex);
            return;
        }

        door_result_code_t result =
            door_controller_submit(request);

        if (entry != NULL) {
            entry->stage = result == DOOR_RESULT_OK
                               ? CACHE_STAGE_ACCEPTED
                               : CACHE_STAGE_REJECTED;
            entry->code = result;
            if (result != DOOR_RESULT_OK) {
                persist_cache_entry_locked(entry);
            }
        }

        /*
         * 在释放缓存锁之前发布 accepted/rejected。控制任务的完成回调也需要
         * 获取同一把锁，因此可以保证极短动作也不会先发布 completed。
         */
        tcp_comm_publish_command_state(
            request->cmd_id,
            command_state(request->type,
                          result == DOOR_RESULT_OK
                              ? CACHE_STAGE_ACCEPTED
                              : CACHE_STAGE_REJECTED,
                          result));
        xSemaphoreGive(s_cache_mutex);
        return;
    }

    switch (request->type) {
    case DOOR_COMMAND_STOP:
        door_controller_stop_now();
        publish_tcp_stage(request,
                          CACHE_STAGE_COMPLETED,
                          DOOR_RESULT_OK);
        tcp_comm_publish_status_now();
        break;

    case DOOR_COMMAND_RESET_FAULT: {
        door_result_code_t result =
            door_controller_reset_faults();
        if (result != DOOR_RESULT_OK) {
            publish_tcp_stage(request,
                              CACHE_STAGE_REJECTED,
                              result);
            break;
        }

        publish_tcp_stage(request,
                          CACHE_STAGE_COMPLETED,
                          DOOR_RESULT_OK);
        tcp_comm_publish_status_now();
        break;
    }

    case DOOR_COMMAND_QUERY_STATUS:
        tcp_comm_publish_status_now();
        publish_tcp_stage(request,
                          CACHE_STAGE_COMPLETED,
                          DOOR_RESULT_OK);
        break;

    default:
        publish_tcp_stage(request,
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
    if (length == 0 || length > DOOR_CMD_ID_MAX_LEN) {
        return false;
    }

    for (const unsigned char *p = (const unsigned char *)cmd_id;
         *p != '\0';
         ++p) {
        bool allowed = (*p >= 'a' && *p <= 'z') ||
                       (*p >= 'A' && *p <= 'Z') ||
                       (*p >= '0' && *p <= '9') ||
                       *p == '-' || *p == '_' || *p == '.';
        if (!allowed) {
            return false;
        }
    }
    return true;
}

void command_router_handle_tcp(const char *payload,
                               size_t payload_length)
{
    TickType_t received_tick = xTaskGetTickCount();
    if (payload == NULL || payload_length == 0) {
        tcp_comm_publish_command_state("", "fault");
        return;
    }

    const char *parse_end = NULL;
    cJSON *root = cJSON_ParseWithLengthOpts(payload,
                                            payload_length,
                                            &parse_end,
                                            false);
    while (parse_end != NULL &&
           parse_end < payload + payload_length &&
           isspace((unsigned char)*parse_end)) {
        parse_end++;
    }
    bool complete_json =
        parse_end == payload + payload_length;
    if (root == NULL || !cJSON_IsObject(root) || !complete_json) {
        ESP_LOGW(TAG, "TCP command rejected: invalid JSON");
        tcp_comm_publish_command_state("", "fault");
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
        ESP_LOGW(TAG, "TCP command rejected: invalid cmd_id");
        tcp_comm_publish_command_state("", "fault");
        cJSON_Delete(root);
        return;
    }

    if (republish_duplicate_if_found(cmd_id)) {
        cJSON_Delete(root);
        return;
    }

    if (cJSON_GetArraySize(root) != 2) {
        cache_set(cmd_id,
                  DOOR_COMMAND_INVALID,
                  CACHE_STAGE_REJECTED,
                  DOOR_RESULT_INVALID_JSON);
        tcp_comm_publish_command_state(cmd_id, "fault");
        cJSON_Delete(root);
        return;
    }

    door_command_type_t command =
        door_command_from_name(command_name);
    if (command == DOOR_COMMAND_INVALID) {
        cache_set(cmd_id,
                  DOOR_COMMAND_INVALID,
                  CACHE_STAGE_REJECTED,
                  DOOR_RESULT_INVALID_COMMAND);
        tcp_comm_publish_command_state(cmd_id, "fault");
        cJSON_Delete(root);
        return;
    }

    door_command_request_t request = {
        .type = command,
        .source = DOOR_COMMAND_SOURCE_TCP,
    };
    snprintf(request.cmd_id,
             sizeof(request.cmd_id),
             "%s",
             cmd_id);

    ESP_LOGI(TAG,
             "TCP command: cmd_id=%s, command=%s",
             request.cmd_id,
             door_command_name(request.type));
    process_tcp_request(&request);

    uint32_t reply_latency_ms = (uint32_t)pdTICKS_TO_MS(
        xTaskGetTickCount() - received_tick);
    if (reply_latency_ms > COMMAND_REPLY_DEADLINE_MS) {
        ESP_LOGE(TAG,
                 "command reply deadline missed: cmd_id=%s, latency=%lu ms",
                 request.cmd_id,
                 (unsigned long)reply_latency_ms);
    }
    cJSON_Delete(root);
}

static door_command_type_t serial_command_from_line(
    const char *line)
{
    if (strcmp(line, "lopen") == 0 ||
        strcmp(line, "lo") == 0 ||
        strcmp(line, "open") == 0 ||
        strcmp(line, "open_left") == 0) {
        return DOOR_COMMAND_OPEN_LEFT;
    }
    if (strcmp(line, "lclose") == 0 ||
        strcmp(line, "lc") == 0 ||
        strcmp(line, "close") == 0 ||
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
    if (strcmp(line, "open_all") == 0 ||
        strcmp(line, "oa") == 0) {
        return DOOR_COMMAND_OPEN_ALL;
    }
    if (strcmp(line, "close_all") == 0 ||
        strcmp(line, "ca") == 0) {
        return DOOR_COMMAND_CLOSE_ALL;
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
        tcp_comm_publish_status_now();
        break;
    }
    case DOOR_COMMAND_QUERY_STATUS:
        log_current_status();
        tcp_comm_publish_status_now();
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

    xSemaphoreTake(s_cache_mutex, portMAX_DELAY);
    load_command_history();
    xSemaphoreGive(s_cache_mutex);

    door_controller_init(controller_complete_callback);
    ESP_LOGI(TAG, "command router ready; duplicate cache size=%d",
             COMMAND_CACHE_SIZE);
}
