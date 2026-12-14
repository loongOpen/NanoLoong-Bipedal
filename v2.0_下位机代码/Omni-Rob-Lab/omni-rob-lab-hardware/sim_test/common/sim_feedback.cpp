/**
 * @file sim_feedback.cpp
 * @brief MuJoCo 仿真反馈写入实现 (通用)
 *
 * 从 MuJoCo 读取仿真结果（关节状态、IMU数据）并写回 motor_chassis 和 spi_rx
 * CAN 通道映射通过 robot_config.h 的 ACT_TO_CAN_CH 查找表实现
 */

#include "sim_feedback.h"
#include "base_struct.h"
#include "spi_node.h"  // spi_rx
#include "imu_cmd.h"   // imu_o
#include <math.h>
#include <stdio.h>

// ---------------------------------------------------------------------------
// 从 MuJoCo 写回反馈 → motor_chassis (通用, 基于 ACT_TO_CAN_CH 查找表)
// ---------------------------------------------------------------------------
void sim_write_feedback(struct mj_sim_state_t *sim)
{
    mjData *d = sim->data;

    for (int i = 0; i < MJ_NUM_ACTUATORS; i++) {
        int ch = ACT_TO_CAN_CH[i][0];
        int j  = ACT_TO_CAN_CH[i][1];

        // 关节位置 (rad)
        float q  = d->qpos[sim->joint_qposadr[i]];
        // 关节速度 (rad/s)
        float qd = d->qvel[sim->joint_dofadr[i]];
        // 关节力矩 (Nm) — 从 actuator_force 读取
        float tau = d->actuator_force[sim->actuator_id[i]];

        motor_chassis[ch][j].q_now      = q*57.3;
        motor_chassis[ch][j].q_now_flt   = q*57.3;
        motor_chassis[ch][j].q_now_flt_real = q*57.3;
        motor_chassis[ch][j].qd_now      = qd*57.3;
        motor_chassis[ch][j].qd_now_flt  = qd*57.3;
        motor_chassis[ch][j].t_now       = tau;
        motor_chassis[ch][j].t_now_flt   = tau;

        // 连接状态: 仿真中始终在线
        motor_chassis[ch][j].param.connect = 1;
        motor_chassis[ch][j].param.loss_cnt = 0;
    }
}

// ---------------------------------------------------------------------------
// 从 MuJoCo IMU 传感器写回 → imu_o / spi_rx (通用, 与机器人无关)
// ---------------------------------------------------------------------------
void sim_write_imu(struct mj_sim_state_t *sim)
{
    mjData *d = sim->data;

    // 仿真模式: 强制 IMU 连接状态 (memory_write 会乘以这个值)
    extern int mems_usb_connect;
    mems_usb_connect = 1;

    // 从 MuJoCo 传感器读取 IMU 数据
    // framequat → 四元数 → 转 RPY (att)
    if (sim->sensor_quat_id >= 0) {
        mjtNum quat[4];
        quat[0] = d->sensordata[sim->model->sensor_adr[sim->sensor_quat_id] + 0]; // qw
        quat[1] = d->sensordata[sim->model->sensor_adr[sim->sensor_quat_id] + 1]; // qx
        quat[2] = d->sensordata[sim->model->sensor_adr[sim->sensor_quat_id] + 2]; // qy
        quat[3] = d->sensordata[sim->model->sensor_adr[sim->sensor_quat_id] + 3]; // qz

        // 四元数 → RPY (rad → deg)
        // roll
        float sinr_cosp = 2.0f * (quat[0]*quat[1] + quat[2]*quat[3]);
        float cosr_cosp = 1.0f - 2.0f * (quat[1]*quat[1] + quat[2]*quat[2]);
        float roll = atan2f(sinr_cosp, cosr_cosp);

        // pitch
        float sinp = 2.0f * (quat[0]*quat[2] - quat[3]*quat[1]);
        float pitch = (fabsf(sinp) >= 1.0f) ? copysignf(M_PI/2.0f, sinp) : asinf(sinp);

        // yaw
        float siny_cosp = 2.0f * (quat[0]*quat[3] + quat[1]*quat[2]);
        float cosy_cosp = 1.0f - 2.0f * (quat[2]*quat[2] + quat[3]*quat[3]);
        float yaw = atan2f(siny_cosp, cosy_cosp);

        // 写入 imu_o (deg)
        imu_o.att[0] = roll  * 180.0f / M_PI;
        imu_o.att[1] = pitch * 180.0f / M_PI;
        imu_o.att[2] = yaw   * 180.0f / M_PI;

        // 写入 spi_rx.att_usb (与 Thread_USB_MEMS2 相同格式)
        spi_rx.att_usb[0] =  imu_o.att[0];
        spi_rx.att_usb[1] =  imu_o.att[1];
        spi_rx.att_usb[2] =  imu_o.att[2];
    }

    // gyro → 角速度 (rad/s)
    if (sim->sensor_gyro_id >= 0) {
        int adr = sim->model->sensor_adr[sim->sensor_gyro_id];
        float gx = (float)d->sensordata[adr + 0];
        float gy = (float)d->sensordata[adr + 1];
        float gz = (float)d->sensordata[adr + 2];

        imu_o.gyro[0] = gx * 180.0f / M_PI;  // deg/s
        imu_o.gyro[1] = gy * 180.0f / M_PI;
        imu_o.gyro[2] = gz * 180.0f / M_PI;

        spi_rx.att_rate_usb[0] =  imu_o.gyro[0];
        spi_rx.att_rate_usb[1] =  imu_o.gyro[1];
        spi_rx.att_rate_usb[2] =  imu_o.gyro[2];
    }

    // accelerometer → 线加速度 (m/s^2)
    if (sim->sensor_accel_id >= 0) {
        int adr = sim->model->sensor_adr[sim->sensor_accel_id];
        imu_o.acc[0] = (float)d->sensordata[adr + 0];
        imu_o.acc[1] = (float)d->sensordata[adr + 1];
        imu_o.acc[2] = (float)d->sensordata[adr + 2];

        spi_rx.acc_b_usb[0] = imu_o.acc[0];
        spi_rx.acc_b_usb[1] = imu_o.acc[1];
        spi_rx.acc_b_usb[2] = imu_o.acc[2];
    }
}
