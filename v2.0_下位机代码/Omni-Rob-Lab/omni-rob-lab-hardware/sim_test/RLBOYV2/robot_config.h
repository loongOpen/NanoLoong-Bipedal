/**
 * @file robot_config.h
 * @brief RLBOYV2 机器人仿真配置 (10DOF 双足)
 *
 * 左腿在前: actuator 0~4 = 左腿, actuator 5~9 = 右腿
 * CAN: can0=左腿, can1=右腿
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "RLBOYV2"
#define MJ_NUM_ACTUATORS     10

// ---- 遥控器转向模式 ----
// 1 = Q/E 控制转向(ch2), 0 = ←/→ 控制转向, Q/E = LB/RB
#define RC_TURN_IS_QE        1

// ---- 浮动基座名称 (XML中定义) ----
#define FREE_JOINT_NAME      "floating_base_joint"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "imu_accel"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/RLBOYV2/Robot/xmls/rl_boyv2.xml"

// ---- MuJoCo 关节名称 (与 XML 一致) ----
static const char *MJ_JOINT_NAMES[] = {
    "J_L0", "J_L1", "J_L2", "J_L3", "J_L4_ankel",
    "J_R0", "J_R1", "J_R2", "J_R3", "J_R4_ankel",
};

// ---- MuJoCo 执行器名称 (与 XML 一致) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    "J_L0_act", "J_L1_act", "J_L2_act", "J_L3_act", "J_L4_act",
    "J_R0_act", "J_R1_act", "J_R2_act", "J_R3_act", "J_R4_act",
};

// ---- 初始关节位置 ----
static const float HOME_JOINT_POS[] = {
    // 左腿 (actuator 0~4)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    // 右腿 (actuator 5~9)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
};

// ---- 初始悬挂高度 ----
static const float INIT_HEIGHT = 0.5f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0 = 左腿 (5 joints), can1 = 右腿 (5 joints)
static const int ACT_TO_CAN_CH[][2] = {
    {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4},   // 左腿 → can0[0~4]
    {1, 0}, {1, 1}, {1, 2}, {1, 3}, {1, 4},   // 右腿 → can1[0~4]
};

// ---- CAN 映射: {ch, j} → actuator_idx ----
// 查找表: CH_TO_ACT[ch][j] = actuator index
static const int CH_TO_ACT[2][5] = {
    /* ch0 can0: 左腿 */ {0, 1, 2, 3, 4},
    /* ch1 can1: 右腿 */ {5, 6, 7, 8, 9},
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
