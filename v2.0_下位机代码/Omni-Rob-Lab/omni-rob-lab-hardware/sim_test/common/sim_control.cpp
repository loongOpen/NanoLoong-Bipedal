/**
 * @file sim_control.cpp
 * @brief MuJoCo 仿真控制实现 (通用)
 *
 * 从 motor_chassis 读取控制指令，计算 PD + 前馈力矩，写入 MuJoCo ctrl
 * CAN 通道映射通过 robot_config.h 的 ACT_TO_CAN_CH 查找表实现
 */

#include "sim_control.h"
#include "base_struct.h"

// ---------------------------------------------------------------------------
// 从 motor_chassis 读取控制指令 → MuJoCo ctrl (PD 控制, 基于 ACT_TO_CAN_CH)
// ---------------------------------------------------------------------------
void sim_read_commands(struct mj_sim_state_t *sim)
{
    mjData *d = sim->data;

    for (int i = 0; i < MJ_NUM_ACTUATORS; i++) {
        int ch = ACT_TO_CAN_CH[i][0];
        int j  = ACT_TO_CAN_CH[i][1];
        int act_id = sim->actuator_id[i];

        // 从 motor_chassis 读取
        float target_q  = motor_chassis[ch][j].set_q / 57.3f;  // deg → rad
        float target_dq  = motor_chassis[ch][j].set_qd / 57.3f;  // deg → rad
        float current_q = d->qpos[sim->joint_qposadr[i]];
        float current_qd = d->qvel[sim->joint_dofadr[i]];
        float ff_torque = motor_chassis[ch][j].set_t;
        float kp = motor_chassis[ch][j].kp *  motor_chassis[ch][j].stiff;
        float kd = motor_chassis[ch][j].kd *  motor_chassis[ch][j].stiff;
        int en_cmd = motor_chassis[ch][j].en_cmd;

        // PD + 前馈力矩: tau = kp*(q_target - q) - kd*qd + tau_ff
        //printf("[%d]target_dq=%f\n",act_id, target_dq);
        float torque = kp * (target_q - current_q) + kd * (target_dq - current_qd) + ff_torque;

        // 写入 MuJoCo ctrl (通用力矩执行器)
        d->ctrl[act_id] = torque * en_cmd;
    }
}
