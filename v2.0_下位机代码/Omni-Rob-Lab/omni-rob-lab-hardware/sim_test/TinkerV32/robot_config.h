/**
 * @file robot_config.h
 * @brief TinkerV32 (tinyRobo6) 机器人仿真配置 (12DOF 双足)
 *
 * 左腿在前: actuator 0~5 = 左腿, actuator 6~11 = 右腿
 * CAN: can0=左腿, can1=右腿 (每腿 6 电机)
 * 关节顺序: J_x0=髋偏航(12Nm), J_x1=髋横滚(12Nm), J_x2=髋俯仰(21Nm),
 *           J_x3=膝(21Nm), J_x4=踝俯仰(8Nm), J_x5=踝横滚(8Nm)
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "TinkerV32"
#define MJ_NUM_ACTUATORS     12

// ---- 遥控器转向模式 ----
// 1 = Q/E 控制转向(ch2), 0 = ←/→ 控制转向, Q/E = LB/RB
#define RC_TURN_IS_QE        0

// ---- 浮动基座名称 (XML中定义) ----
#define FREE_JOINT_NAME      "trunk_freejoint"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "imu_accel"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/TinkerV32/Robot/xmls/tinkerv32_head.xml"

// ---- MuJoCo 关节名称 (与 XML 一致) ----
static const char *MJ_JOINT_NAMES[] = {
    "J_L0", "J_L1", "J_L2", "J_L3", "J_L4", "J_L5",
    "J_R0", "J_R1", "J_R2", "J_R3", "J_R4", "J_R5",
};

// ---- MuJoCo 执行器名称 (与 XML 一致) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    "J_L0_act", "J_L1_act", "J_L2_act", "J_L3_act", "J_L4_act", "J_L5_act",
    "J_R0_act", "J_R1_act", "J_R2_act", "J_R3_act", "J_R4_act", "J_R5_act",
};

// ---- 初始关节位置 (rad, 来自 HOME_KEYFRAME) ----
static const float HOME_JOINT_POS[] = {
    // 左腿 (actuator 0~5)
     0.00f, 0.00f,  0.48f,  0.95f,  0.48f, 0.00f,
    // 右腿 (actuator 6~11)
     0.00f, 0.00f, -0.48f, -0.95f, -0.48f, 0.00f,
};

// ---- 初始悬挂高度 ----
static const float INIT_HEIGHT = 0.41f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0 = 左腿 (6 joints), can1 = 右腿 (6 joints)
static const int ACT_TO_CAN_CH[][2] = {
    {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5},   // 左腿 → can0[0~5]
    {1, 0}, {1, 1}, {1, 2}, {1, 3}, {1, 4}, {1, 5},   // 右腿 → can1[0~5]
};

// ---- CAN 映射: {ch, j} → actuator_idx ----
// 查找表: CH_TO_ACT[ch][j] = actuator index
static const int CH_TO_ACT[2][6] = {
    /* ch0 can0: 左腿 */ {0, 1, 2, 3, 4, 5},
    /* ch1 can1: 右腿 */ {6, 7, 8, 9, 10, 11},
};

static inline int chassis_to_mj_act(int ch, int j) {
    if (ch >= 0 && ch < 2 && j >= 0 && j < 6)
        return CH_TO_ACT[ch][j];
    return -1;
}

static inline int channel_joint_count(int ch) {
    return 6;
}

#endif // ROBOT_CONFIG_H
