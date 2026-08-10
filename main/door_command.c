#include "door_command.h"

#include <string.h>

door_command_type_t door_command_from_name(const char *name)
{
    if (name == NULL) {
        return DOOR_COMMAND_INVALID;
    }

    if (strcmp(name, "open") == 0 ||
        strcmp(name, "open_left") == 0) {
        return DOOR_COMMAND_OPEN_LEFT;
    }
    if (strcmp(name, "close") == 0 ||
        strcmp(name, "close_left") == 0) {
        return DOOR_COMMAND_CLOSE_LEFT;
    }
    if (strcmp(name, "open_right") == 0) {
        return DOOR_COMMAND_OPEN_RIGHT;
    }
    if (strcmp(name, "close_right") == 0) {
        return DOOR_COMMAND_CLOSE_RIGHT;
    }
    if (strcmp(name, "open_all") == 0) {
        return DOOR_COMMAND_OPEN_ALL;
    }
    if (strcmp(name, "close_all") == 0) {
        return DOOR_COMMAND_CLOSE_ALL;
    }
    if (strcmp(name, "stop") == 0) {
        return DOOR_COMMAND_STOP;
    }
    if (strcmp(name, "reset_fault") == 0) {
        return DOOR_COMMAND_RESET_FAULT;
    }
    if (strcmp(name, "query_status") == 0) {
        return DOOR_COMMAND_QUERY_STATUS;
    }

    return DOOR_COMMAND_INVALID;
}

const char *door_command_name(door_command_type_t command)
{
    switch (command) {
    case DOOR_COMMAND_OPEN_LEFT:
        return "open_left";
    case DOOR_COMMAND_CLOSE_LEFT:
        return "close_left";
    case DOOR_COMMAND_OPEN_RIGHT:
        return "open_right";
    case DOOR_COMMAND_CLOSE_RIGHT:
        return "close_right";
    case DOOR_COMMAND_OPEN_ALL:
        return "open_all";
    case DOOR_COMMAND_CLOSE_ALL:
        return "close_all";
    case DOOR_COMMAND_STOP:
        return "stop";
    case DOOR_COMMAND_RESET_FAULT:
        return "reset_fault";
    case DOOR_COMMAND_QUERY_STATUS:
        return "query_status";
    case DOOR_COMMAND_INVALID:
    default:
        return "invalid";
    }
}

bool door_command_is_motion(door_command_type_t command)
{
    return command == DOOR_COMMAND_OPEN_LEFT ||
           command == DOOR_COMMAND_CLOSE_LEFT ||
           command == DOOR_COMMAND_OPEN_RIGHT ||
           command == DOOR_COMMAND_CLOSE_RIGHT ||
           command == DOOR_COMMAND_OPEN_ALL ||
           command == DOOR_COMMAND_CLOSE_ALL;
}

const char *door_result_code_name(door_result_code_t code)
{
    switch (code) {
    case DOOR_RESULT_OK:
        return "OK";
    case DOOR_RESULT_BUSY:
        return "BUSY";
    case DOOR_RESULT_FAULT_ACTIVE:
        return "FAULT_ACTIVE";
    case DOOR_RESULT_INTERLOCK_BLOCKED:
        return "INTERLOCK_BLOCKED";
    case DOOR_RESULT_LIMIT_CONFLICT:
        return "LIMIT_CONFLICT";
    case DOOR_RESULT_OPEN_TIMEOUT:
        return "OPEN_TIMEOUT";
    case DOOR_RESULT_CLOSE_TIMEOUT:
        return "CLOSE_TIMEOUT";
    case DOOR_RESULT_OVERCURRENT:
        return "OVERCURRENT";
    case DOOR_RESULT_ANTI_PINCH:
        return "ANTI_PINCH";
    case DOOR_RESULT_ESTOP_ACTIVE:
        return "ESTOP_ACTIVE";
    case DOOR_RESULT_SAFETY_UNAVAILABLE:
        return "SAFETY_UNAVAILABLE";
    case DOOR_RESULT_POSITION_UNKNOWN:
        return "POSITION_UNKNOWN";
    case DOOR_RESULT_STOPPED:
        return "STOPPED";
    case DOOR_RESULT_QUEUE_FULL:
        return "QUEUE_FULL";
    case DOOR_RESULT_INVALID_JSON:
        return "INVALID_JSON";
    case DOOR_RESULT_INVALID_CMD_ID:
        return "INVALID_CMD_ID";
    case DOOR_RESULT_INVALID_COMMAND:
        return "INVALID_COMMAND";
    case DOOR_RESULT_RETAIN_NOT_ALLOWED:
        return "RETAIN_NOT_ALLOWED";
    case DOOR_RESULT_QOS_1_REQUIRED:
        return "QOS_1_REQUIRED";
    case DOOR_RESULT_INTERRUPTED:
        return "INTERRUPTED";
    case DOOR_RESULT_PERSISTENCE_ERROR:
        return "PERSISTENCE_ERROR";
    case DOOR_RESULT_INTERNAL_ERROR:
    default:
        return "INTERNAL_ERROR";
    }
}
