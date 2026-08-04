#pragma once

#include <stdbool.h>
#include <stddef.h>

/* MQTT cmd_id 的最大长度，不包含字符串结尾的 '\0'。 */
#define DOOR_CMD_ID_MAX_LEN 32

/* 机器人和串口共用的正式命令类型。 */
typedef enum {
    DOOR_COMMAND_INVALID = 0,
    DOOR_COMMAND_OPEN_LEFT,
    DOOR_COMMAND_OPEN_RIGHT,
    DOOR_COMMAND_CLOSE_LEFT,
    DOOR_COMMAND_CLOSE_RIGHT,
    DOOR_COMMAND_STOP,
    DOOR_COMMAND_RESET_FAULT,
    DOOR_COMMAND_QUERY_STATUS,
} door_command_type_t;

typedef enum {
    DOOR_COMMAND_SOURCE_SERIAL = 0,
    DOOR_COMMAND_SOURCE_MQTT,
} door_command_source_t;

typedef struct {
    char cmd_id[DOOR_CMD_ID_MAX_LEN + 1];
    door_command_type_t type;
    door_command_source_t source;
} door_command_request_t;

/*
 * 回执 code。
 * OK 代表动作成功；其余值用于 rejected 或 failed 回执。
 */
typedef enum {
    DOOR_RESULT_OK = 0,
    DOOR_RESULT_BUSY,
    DOOR_RESULT_FAULT_ACTIVE,
    DOOR_RESULT_INTERLOCK_BLOCKED,
    DOOR_RESULT_LIMIT_CONFLICT,
    DOOR_RESULT_OPEN_TIMEOUT,
    DOOR_RESULT_CLOSE_TIMEOUT,
    DOOR_RESULT_POSITION_UNKNOWN,
    DOOR_RESULT_STOPPED,
    DOOR_RESULT_QUEUE_FULL,
    DOOR_RESULT_INVALID_JSON,
    DOOR_RESULT_INVALID_CMD_ID,
    DOOR_RESULT_INVALID_COMMAND,
    DOOR_RESULT_RETAIN_NOT_ALLOWED,
    DOOR_RESULT_QOS_1_REQUIRED,
    DOOR_RESULT_INTERNAL_ERROR,
} door_result_code_t;

door_command_type_t door_command_from_name(const char *name);
const char *door_command_name(door_command_type_t command);
bool door_command_is_motion(door_command_type_t command);
const char *door_result_code_name(door_result_code_t code);
