#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DOOR_POSITION_CLOSED = 0,
    DOOR_POSITION_OPENING,
    DOOR_POSITION_OPEN,
    DOOR_POSITION_CLOSING,
    DOOR_POSITION_STOPPED,
    DOOR_POSITION_UNKNOWN,
    DOOR_POSITION_FAULT,
} door_position_t;

typedef enum {
    DOOR_MOTOR_STOPPED = 0,
    DOOR_MOTOR_LEFT_OPENING,
    DOOR_MOTOR_LEFT_CLOSING,
    DOOR_MOTOR_RIGHT_OPENING,
    DOOR_MOTOR_RIGHT_CLOSING,
    DOOR_MOTOR_BOTH_OPENING,
    DOOR_MOTOR_BOTH_CLOSING,
} door_motor_state_t;

/* 可同时存在多个故障，因此使用位掩码保存。 */
typedef enum {
    DOOR_FAULT_NONE = 0,
    DOOR_FAULT_LIMIT_CONFLICT = 1U << 0,
    DOOR_FAULT_OPEN_TIMEOUT = 1U << 1,
    DOOR_FAULT_CLOSE_TIMEOUT =1U << 2,
    DOOR_FAULT_OVERCURRENT = 1U << 3,
    DOOR_FAULT_ANTI_PINCH = 1U << 4,
    DOOR_FAULT_ESTOP_ACTIVE = 1U << 5,
    DOOR_FAULT_SAFETY_UNAVAILABLE = 1U << 6,
} door_fault_t;

typedef struct {
    door_position_t left;
    door_position_t right;
    door_motor_state_t motor;
    uint32_t faults;
    uint32_t revision;
} door_status_snapshot_t;

/* 必须在读写状态前调用一次。 */
void door_status_init(door_position_t left,
                      door_position_t right,
                      uint32_t faults);

/* 原子更新完整状态；只有内容变化时 revision 才会增加。 */
void door_status_update(door_position_t left,
                        door_position_t right,
                        door_motor_state_t motor,
                        uint32_t faults);

void door_status_get(door_status_snapshot_t *snapshot);

const char *door_position_name(door_position_t position);
const char *door_motor_state_name(door_motor_state_t motor);
const char *door_fault_name(door_fault_t fault);
