#pragma once

#include <stdbool.h>

#include "door_common.h"
#include "esp_err.h"

void door_safety_init(const door_t *left, const door_t *right);

bool door_safety_estop_is_ready(void);
bool door_safety_estop_is_active(void);

bool door_safety_current_is_ready(void);
esp_err_t door_safety_read_current_delta(int *delta_raw);
bool door_safety_current_fault_is_clear(void);
int door_safety_current_baseline_raw(void);
