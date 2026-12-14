/**
 * @file robot_config.h
 * @brief Lingloong 机器人仿真配置 (28DOF: 12腿 + 2腰 + 14臂)
 *
 * CAN 通道映射: can0=左腿+腰, can1=右腿, can2=左臂(7DOF), can3=右臂(7DOF)
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "Lingloong"
#define MJ_NUM_ACTUATORS     28

// ---- 遥控器转向模式 ----
#define RC_TURN_IS_QE        0

// ---- 浮动基座名称 ----
#define FREE_JOINT_NAME      "floating_base"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "linear-acceleration"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/Lingloong/Robot/LingLong_v2.xml"

// ---- MuJoCo 关节名称 (与 XML 一致) ----
// 顺序: 左腿(0-5), 右腿(6-11), 腰(12-13), 左臂(14-20), 右臂(21-27)
static const char *MJ_JOINT_NAMES[] = {
    // 左腿 (actuator 0-5)
    "left_hip_pitch_joint", "left_hip_roll_joint", "left_hip_yaw_joint",
    "left_knee_joint", "left_ankle_pitch_joint", "left_ankle_roll_joint",
    // 右腿 (actuator 6-11)
    "right_hip_pitch_joint", "right_hip_roll_joint", "right_hip_yaw_joint",
    "right_knee_joint", "right_ankle_pitch_joint", "right_ankle_roll_joint",
    // 腰 (actuator 12-13)
    "waist_yaw_joint", "waist_pitch_joint",
    // 左臂 (actuator 14-20) - 7DOF
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint",
    "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint",
    // 右臂 (actuator 21-27) - 7DOF
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
    "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint",
};

// ---- MuJoCo 执行器名称 (与 XML 一致) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    // 左腿 (actuator 0-5)
    "left_hip_pitch_joint_ctrl", "left_hip_roll_joint_ctrl", "left_hip_yaw_joint_ctrl",
    "left_knee_joint_ctrl", "left_ankle_pitch_joint_ctrl", "left_ankle_roll_joint_ctrl",
    // 右腿 (actuator 6-11)
    "right_hip_pitch_joint_ctrl", "right_hip_roll_joint_ctrl", "right_hip_yaw_joint_ctrl",
    "right_knee_joint_ctrl", "right_ankle_pitch_joint_ctrl", "right_ankle_roll_joint_ctrl",
    // 腰 (actuator 12-13)
    "waist_yaw_joint_ctrl", "waist_pitch_joint_ctrl",
    // 左臂 (actuator 14-20) - 7DOF
    "left_shoulder_pitch_joint_ctrl", "left_shoulder_roll_joint_ctrl", "left_shoulder_yaw_joint_ctrl",
    "left_elbow_joint_ctrl", "left_wrist_roll_joint_ctrl", "left_wrist_pitch_joint_ctrl", "left_wrist_yaw_joint_ctrl",
    // 右臂 (actuator 21-27) - 7DOF
    "right_shoulder_pitch_joint_ctrl", "right_shoulder_roll_joint_ctrl", "right_shoulder_yaw_joint_ctrl",
    "right_elbow_joint_ctrl", "right_wrist_roll_joint_ctrl", "right_wrist_pitch_joint_ctrl", "right_wrist_yaw_joint_ctrl",
};

// ---- 初始关节位置 ----
static const float HOME_JOINT_POS[] = {
    // 左腿 (actuator 0-5)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    // 右腿 (actuator 6-11)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    // 腰 (actuator 12-13)
    0.0f, 0.0f,
    // 左臂 (actuator 14-20)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
    // 右臂 (actuator 21-27)
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
};

// ---- 初始悬挂高度 ----
static const float INIT_HEIGHT = 0.99f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0: 左腿(6) + 腰(2) = 8 joints
// can1: 右腿(6) = 6 joints
// can2: 左臂(7) = 7 joints
// can3: 右臂(7) = 7 joints
static const int ACT_TO_CAN_CH[][2] = {
    // 左腿 → can0[0~5]
    {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5},
    // 右腿 → can1[0~5]
    {1, 0}, {1, 1}, {1, 2}, {1, 3}, {1, 4}, {1, 5},
    // 腰 → can0[6~7]
    {0, 6}, {0, 7},
    // 左臂 → can2[0~6]
    {2, 0}, {2, 1}, {2, 2}, {2, 3}, {2, 4}, {2, 5}, {2, 6},
    // 右臂 → can3[0~6]
    {3, 0}, {3, 1}, {3, 2}, {3, 3}, {3, 4}, {3, 5}, {3, 6},
};

// ---- CAN 映射: {ch, j} → actuator_idx ----
// 查找表: CH_TO_ACT[ch][j] = actuator index  (-1 = 无效)
static const int CH_TO_ACT[4][8] = {
    /* ch0 can0: 左腿+腰   */ { 0,  1,  2,  3,  4,  5, 12, 13},
    /* ch1 can1: 右腿      */ { 6,  7,  8,  9, 10, 11, -1, -1},
    /* ch2 can2: 左臂      */ {14, 15, 16, 17, 18, 19, 20, -1},
    /* ch3 can3: 右臂      */ {21, 22, 23, 24, 25, 26, 27, -1},
};

static inline int chassis_to_mj_act(int ch, int j) {
    if (ch >= 0 && ch < 4 && j >= 0 && j < 8)
        return CH_TO_ACT[ch][j];
    return -1;
}

// 每个 CAN 通道的关节数
static inline int channel_joint_count(int ch) {
    if (ch == 0) return 8;  // 左腿 6 + 腰 2
    if (ch == 1) return 6;  // 右腿 6
    if (ch == 2 || ch == 3) return 7;  // 手臂 7
    return 0;
}

#endif // ROBOT_CONFIG_H
