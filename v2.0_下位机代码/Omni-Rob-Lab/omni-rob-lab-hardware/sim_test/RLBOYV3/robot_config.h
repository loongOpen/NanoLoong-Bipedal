/**
 * @file robot_config.h
 * @brief RLBOYV3 机器人仿真配置 (10DOF 双足)
 *
 * 右腿在前: actuator 0~4 = 右腿, actuator 5~9 = 左腿
 * CAN: can0=右腿, can1=左腿
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "RLBOYV3"
#define MJ_NUM_ACTUATORS     10

// ---- 遥控器转向模式 ----
// 1 = Q/E 控制转向(ch2), 0 = ←/→ 控制转向, Q/E = LB/RB
#define RC_TURN_IS_QE        0

// ---- 浮动基座名称 (XML中定义) ----
#define FREE_JOINT_NAME      "floating_base_joint"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "imu_accel"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/RLBOYV3/Robot/xmls/rl_boyv3_verify.xml"

// ---- MuJoCo 关节名称 (与 XML 一致) ----
static const char *MJ_JOINT_NAMES[] = {
    "right_hip_pitch_joint",  "right_hip_roll_joint",  "right_hip_yaw_joint",
    "right_knee_joint",       "right_foot_pitch_joint",
    "left_hip_pitch_joint",   "left_hip_roll_joint",   "left_hip_yaw_joint",
    "left_knee_joint",        "left_foot_pitch_joint",
};

// ---- MuJoCo 执行器名称 (与 XML 一致) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    "right_hip_pitch_act",    "right_hip_roll_act",    "right_hip_yaw_act",
    "right_knee_act",         "right_foot_act",
    "left_hip_pitch_act",     "left_hip_roll_act",     "left_hip_yaw_act",
    "left_knee_act",          "left_foot_act",
};

// ---- 初始关节位置 ----
static const float HOME_JOINT_POS[] = {
    // 右腿 (actuator 0~4)
    -0.366f, 0.0f, 0.0f, 0.68f, -0.314f,
    // 左腿 (actuator 5~9)
    -0.366f, 0.0f, 0.0f, 0.68f, -0.314f,
};

// ---- 初始悬挂高度 ----
static const float INIT_HEIGHT = 0.48f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0 = 右腿 (5 joints), can1 = 左腿 (5 joints)
static const int ACT_TO_CAN_CH[][2] = {
    {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4},   // 右腿 → can0[0~4]
    {1, 0}, {1, 1}, {1, 2}, {1, 3}, {1, 4},   // 左腿 → can1[0~4]
};

// ---- CAN 映射: {ch, j} → actuator_idx ----
// 查找表: CH_TO_ACT[ch][j] = actuator index
static const int CH_TO_ACT[2][5] = {
    /* ch0 can0: 右腿 */ {0, 1, 2, 3, 4},
    /* ch1 can1: 左腿 */ {5, 6, 7, 8, 9},
};

static inline int chassis_to_mj_act(int ch, int j) {
    if (ch >= 0 && ch < 2 && j >= 0 && j < 5)
        return CH_TO_ACT[ch][j];
    return -1;
}

static inline int channel_joint_count(int ch) {
    return 5;
}

#endif // ROBOT_CONFIG_H
