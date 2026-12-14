/**
 * @file sim_control.h
 * @brief MuJoCo 仿真控制接口
 *
 * 从 motor_chassis 读取控制指令，计算 PD + 前馈力矩，写入 MuJoCo ctrl
 */

#ifndef SIM_CONTROL_H
#define SIM_CONTROL_H

#include "sim_feedback.h"  // mj_sim_state_t, robot_config.h

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 从 motor_chassis 读取控制指令 → MuJoCo ctrl (PD 控制)
 *
 * 计算: tau = kp * (q_target - q) - kd * qd + tau_ff
 *
 * @param sim 仿真状态
 */
void sim_read_commands(struct mj_sim_state_t *sim);

#ifdef __cplusplus
}
#endif

#endif // SIM_CONTROL_H
