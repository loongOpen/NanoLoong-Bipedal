/**
 * @file robot_config.h
 * @brief MiniFull (RLBoy mini v1 全自由度版) 机器人仿真配置 (20DOF)
 *
 * 与 Mini (10DOF 纯腿) 的区别: 腰 / 脖子 / 双臂关节全部放开
 *   actuator 0~4   左腿 5
 *   actuator 5     腰 yaw      (can0[5], 14Nm)
 *   actuator 6     脖子 yaw    (can0[6], 5Nm)
 *   actuator 7~11  右腿 5
 *   actuator 12~15 左臂 4 (肩 pitch/roll/yaw + 肘 pitch)
 *   actuator 16~19 右臂 4 (肩 pitch/roll/yaw + 肘 pitch)
 * CAN 通道:
 *   can0 = 左腿 (0~4) + 腰 (5) + 脖子 (6)   [槽位 7 预留]
 *   can1 = 右腿 (0~4)
 *   can2 = 左臂 (0~3)
 *   can3 = 右臂 (0~3)
 * 关节顺序 (与 MJCF 执行器声明顺序一致):
 *   J_x0=髋偏航(DM_6006, 11Nm), J_x1=髋横滚(DM_6006, 11Nm),
 *   J_x2=髋俯仰(DM_8006, 20Nm), J_x3=膝俯仰(DM_8006, 20Nm),
 *   J_x4=踝俯仰(DM_6006, 11Nm)
 *   手臂 / 脖子按 URDF effort 选型 (5Nm), 腰部 14Nm
 * 初始关节角 / 悬挂高度取自 rlboy_constants.py 的 INIT_STATE, 上肢全 0
 * (joint_pos: hip_roll=∓0.05, hip_pitch=-0.18, knee=0.4, ankle=-0.22;
 *  该站姿下脚底最低点距基座 0.41712 m)
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "MiniFull"
#define MJ_NUM_ACTUATORS     20

// ---- 遥控器转向模式 ----
#define RC_TURN_IS_QE        0

// ---- 浮动基座名称 ----
#define FREE_JOINT_NAME      "floating_base_joint"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "imu_accel"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/Mini/Robot/xmls/mini_full.xml"

// ---- MuJoCo 关节名称 (与 XML 一致, 顺序 = 执行器顺序) ----
static const char *MJ_JOINT_NAMES[] = {
    // 左腿 (actuator 0~4) → can0[0~4]
    "left_hip_yaw_joint", "left_hip_roll_joint", "left_hip_pitch_joint",
    "left_knee_pitch_joint", "left_ankle_pitch_joint",
    // 腰 / 脖子 (actuator 5~6) → can0[5] / can0[6]
    "waist_yaw_joint", "head_yaw_joint",
    // 右腿 (actuator 7~11) → can1[0~4]
    "right_hip_yaw_joint", "right_hip_roll_joint", "right_hip_pitch_joint",
    "right_knee_pitch_joint", "right_ankle_pitch_joint",
    // 左臂 (actuator 12~15) → can2[0~3]
    "left_shoulder_pitch_joint", "left_shoulder_roll_joint",
    "left_shoulder_yaw_joint", "left_elbow_pitch_joint",
    // 右臂 (actuator 16~19) → can3[0~3]
    "right_shoulder_pitch_joint", "right_shoulder_roll_joint",
    "right_shoulder_yaw_joint", "right_elbow_pitch_joint",
};

// ---- MuJoCo 执行器名称 (与 XML 一致, 顺序 = 上面的关节顺序) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    // 左腿
    "left_hip_yaw_act", "left_hip_roll_act", "left_hip_pitch_act",
    "left_knee_act", "left_ankle_act",
    // 腰 / 脖子
    "waist_yaw_act", "head_yaw_act",
    // 右腿
    "right_hip_yaw_act", "right_hip_roll_act", "right_hip_pitch_act",
    "right_knee_act", "right_ankle_act",
    // 左臂
    "left_shoulder_pitch_act", "left_shoulder_roll_act",
    "left_shoulder_yaw_act", "left_elbow_act",
    // 右臂
    "right_shoulder_pitch_act", "right_shoulder_roll_act",
    "right_shoulder_yaw_act", "right_elbow_act",
};

// ---- 初始关节位置 (rad), 上肢全 0 = 自然下垂站姿 ----
static const float HOME_JOINT_POS[] = {
    // 左腿
     0.00f, -0.05f, -0.18f,  0.40f, -0.22f,
    // 腰 / 脖子
     0.00f,  0.00f,
    // 右腿
     0.00f,  0.05f, -0.18f,  0.40f, -0.22f,
    // 左臂
     0.00f,  0.00f,  0.00f,  0.00f,
    // 右臂
     0.00f,  0.00f,  0.00f,  0.00f,
};

// ---- 初始悬挂高度 ----
static const float INIT_HEIGHT = 0.425f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0: 左腿(0~4) + 腰[5] + 脖子[6]   (槽位 7 预留)
// can1: 右腿(0~4)
// can2: 左臂(0~3)
// can3: 右臂(0~3)
static const int ACT_TO_CAN_CH[][2] = {
    /* 0~4   */ {0, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4},
    /* 5 腰  */ {0, 5},
    /* 6 脖子*/ {0, 6},
    /* 7~11  */ {1, 0}, {1, 1}, {1, 2}, {1, 3}, {1, 4},
    /* 12~15 */ {2, 0}, {2, 1}, {2, 2}, {2, 3},
    /* 16~19 */ {3, 0}, {3, 1}, {3, 2}, {3, 3},
};

// ---- CAN 映射: {ch, j} → actuator_idx ----
// 查找表: CH_TO_ACT[ch][j] = actuator index  (-1 = 无效)
static const int CH_TO_ACT[4][8] = {
    /* ch0 can0: 左腿 + 腰 + 脖子 */ { 0,  1,  2,  3,  4,  5,  6, -1},
    /* ch1 can1: 右腿              */ { 7,  8,  9, 10, 11, -1, -1, -1},
    /* ch2 can2: 左臂              */ {12, 13, 14, 15, -1, -1, -1, -1},
    /* ch3 can3: 右臂              */ {16, 17, 18, 19, -1, -1, -1, -1},
};

static inline int chassis_to_mj_act(int ch, int j) {
    if (ch >= 0 && ch < 4 && j >= 0 && j < 8)
        return CH_TO_ACT[ch][j];
    return -1;
}

// 每个 CAN 通道的关节数
static inline int channel_joint_count(int ch) {
    if (ch == 0) return 7;  // 左腿 5 + 腰 + 脖子
    if (ch == 1) return 5;  // 右腿 5
    if (ch == 2 || ch == 3) return 4;  // 手臂 4
    return 0;
}

#endif // ROBOT_CONFIG_H
