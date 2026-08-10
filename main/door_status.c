#include "door_status.h"

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static SemaphoreHandle_t s_status_mutex;
static door_status_snapshot_t s_status;

void door_status_init(door_position_t left,
                      door_position_t right,
                      uint32_t faults)
{
    if (s_status_mutex == NULL) {
        s_status_mutex = xSemaphoreCreateMutex();
        ESP_ERROR_CHECK(s_status_mutex == NULL ? ESP_ERR_NO_MEM : ESP_OK);
    }

    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    s_status.left = left;
    s_status.right = right;
    s_status.motor = DOOR_MOTOR_STOPPED;
    s_status.faults = faults;
    s_status.revision = 1;
    xSemaphoreGive(s_status_mutex);
}

void door_status_update(door_position_t left,
                        door_position_t right,
                        door_motor_state_t motor,
                        uint32_t faults)
{
    xSemaphoreTake(s_status_mutex, portMAX_DELAY);

    if (s_status.left != left ||
        s_status.right != right ||
        s_status.motor != motor ||
        s_status.faults != faults) {
        s_status.left = left;
        s_status.right = right;
        s_status.motor = motor;
        s_status.faults = faults;
        s_status.revision++;
    }

    xSemaphoreGive(s_status_mutex);
}

void door_status_get(door_status_snapshot_t *snapshot)
{
    if (snapshot == NULL) {
        return;
    }

    xSemaphoreTake(s_status_mutex, portMAX_DELAY);
    *snapshot = s_status;
    xSemaphoreGive(s_status_mutex);
}

const char *door_position_name(door_position_t position)
{
    switch (position) {
    case DOOR_POSITION_CLOSED:
        return "closed";
    case DOOR_POSITION_OPENING:
        return "opening";
    case DOOR_POSITION_OPEN:
        return "open";
    case DOOR_POSITION_CLOSING:
        return "closing";
    case DOOR_POSITION_STOPPED:
        return "stopped";
    case DOOR_POSITION_FAULT:
        return "fault";
    case DOOR_POSITION_UNKNOWN:
    default:
        return "unknown";
    }
}

const char *door_motor_state_name(door_motor_state_t motor)
{
    switch (motor) {
    case DOOR_MOTOR_LEFT_OPENING:
        return "left_opening";
    case DOOR_MOTOR_LEFT_CLOSING:
        return "left_closing";
    case DOOR_MOTOR_RIGHT_OPENING:
        return "right_opening";
    case DOOR_MOTOR_RIGHT_CLOSING:
        return "right_closing";
    case DOOR_MOTOR_BOTH_OPENING:
        return "both_opening";
    case DOOR_MOTOR_BOTH_CLOSING:
        return "both_closing";
    case DOOR_MOTOR_STOPPED:
    default:
        return "stopped";
    }
}

const char *door_fault_name(door_fault_t fault)
{
    switch (fault) {
    case DOOR_FAULT_LIMIT_CONFLICT:
        return "LIMIT_CONFLICT";
    case DOOR_FAULT_OPEN_TIMEOUT:
        return "OPEN_TIMEOUT";
    case DOOR_FAULT_CLOSE_TIMEOUT:
        return "CLOSE_TIMEOUT";
    case DOOR_FAULT_OVERCURRENT:
        return "OVERCURRENT";
    case DOOR_FAULT_ANTI_PINCH:
        return "ANTI_PINCH";
    case DOOR_FAULT_ESTOP_ACTIVE:
        return "ESTOP_ACTIVE";
    case DOOR_FAULT_SAFETY_UNAVAILABLE:
        return "SAFETY_UNAVAILABLE";
    case DOOR_FAULT_NONE:
    default:
        return "NONE";
    }
}
