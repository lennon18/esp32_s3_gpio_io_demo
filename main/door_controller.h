#pragma once

#include <stdbool.h>

#include "door_command.h"

typedef void (*door_controller_complete_cb_t)(
    const door_command_request_t *request,
    door_result_code_t result);

/* 初始化状态机、命令队列和限位监视任务。 */
void door_controller_init(door_controller_complete_cb_t complete_callback);

/*
 * 提交左门或右门动作。
 * 返回 OK 表示已进入执行队列；其他返回值表示命令应立即 rejected。
 */
door_result_code_t door_controller_submit(
    const door_command_request_t *request);

/* 立即停止两路输出；可以从 TCP 回调或串口任务调用。 */
void door_controller_stop_now(void);

/* 仅在物理故障条件消失且电机空闲时清除锁存故障。 */
door_result_code_t door_controller_reset_faults(void);

bool door_controller_is_busy(void);
