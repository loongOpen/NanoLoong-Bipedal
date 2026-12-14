/**
 * @file sim_feedback.h
 * @brief MuJoCo 仿真反馈接口 (通用)
 *
 * 机器人特定配置通过 robot_config.h 提供 (MJ_NUM_ACTUATORS, ACT_TO_CAN_CH 等)
 */

#ifndef SIM_FEEDBACK_H
#define SIM_FEEDBACK_H

#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include "robot_config.h"

// 仿真状态结构体
struct mj_sim_state_t {
    mjModel *model;
    mjData  *data;

    // 预计算的索引映射
    int joint_qposadr[MJ_NUM_ACTUATORS];   // 关节位置在 qpos 中的地址
    int joint_dofadr[MJ_NUM_ACTUATORS];    // 关节速度在 qvel 中的地址
    int actuator_id[MJ_NUM_ACTUATORS];     // actuator ID

    // 浮动基座索引
    int free_joint_qposadr;
    int free_joint_dofadr;

    // 初始基座高度 (m)
    // 由 param_sim.yaml 的 init_height 覆盖, 未配置时取 robot_config.h 的 INIT_HEIGHT
    float init_height;

    // IMU 传感器索引
    int sensor_quat_id;    // framequat orientation
    int sensor_gyro_id;    // gyro angular-velocity
    int sensor_accel_id;   // accelerometer

    // 运行状态
    volatile int running;

    // 可视化
    GLFWwindow *window;
    mjrContext context;
    int use_viewer;
};

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 从 MuJoCo 写回关节反馈 → motor_chassis
 *
 * 读取关节位置、速度、力矩，写入 motor_chassis 结构体
 */
void sim_write_feedback(struct mj_sim_state_t *sim);

/**
 * @brief 从 MuJoCo IMU 传感器写回 → imu_o / spi_rx
 *
 * 读取 IMU 四元数、角速度、加速度，写入 imu_o 和 spi_rx
 */
void sim_write_imu(struct mj_sim_state_t *sim);

#ifdef __cplusplus
}
#endif

#endif // SIM_FEEDBACK_H
