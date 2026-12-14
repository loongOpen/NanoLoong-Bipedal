/**
 * @file robot_config.h
 * @brief TinkerV4W (Tinker-SDU wheel / nano2.0 轮足) 机器人仿真配置 (10DOF 轮足)
 *
 * 左腿在前: actuator 0~4 = 左腿, actuator 5~9 = 右腿
 * CAN: can0=左腿, can1=右腿 (每腿 5 电机)
 * 关节顺序 (与 MJCF 执行器声明顺序一致):
 *   J_x0=髋偏航 RS00(14Nm), J_x1=髋横滚 RS02(17Nm), J_x2=髋俯仰 RS02(17Nm),
 *   J_x3=膝俯仰 RS02(17Nm), J_x4=驱动轮 RS02(17Nm, 连续关节)
 * 初始关节角 / 悬挂高度取自 mjlab 训练配置 tinker_sdu_wheel_constants.py 的 INIT_STATE
 * (pos z=0.311, hip_roll=∓0.05, hip_pitch=-0.23, knee=0.3, wheel=0)
 *
 * ⚠️ 驱动轮 (actuator 4 / 9) 控制约定 —— 公共仿真代码未做改动:
 *   sim_control.cpp 对所有执行器算 tau = kp*(set_q - q) - kd*qd + set_t。
 *   轮子是连续旋转关节, 位置项无物理意义 (q 随滚动单调累积), 因此:
 *     - 轮子槽位必须 kp=0 (或 stiff=0), 用 set_t 前馈力矩驱动滚动;
 *     - MJCF 中 wheel_drive 的 joint damping 提供等效"速度阻尼"(反电动势),
 *       空载最高轮速 ≈ set_t / damping;
 *     - 若控制侧下发非零 kp, 轮子会被位置项拉住, 表现为"轮子锁死".
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

// ---- 机器人基本信息 ----
#define ROBOT_NAME           "TinkerV4W"
#define MJ_NUM_ACTUATORS     10

// ---- 遥控器转向模式 ----
// 1 = Q/E 控制转向(ch2), 0 = ←/→ 控制转向, Q/E = LB/RB
#define RC_TURN_IS_QE        0

// ---- 浮动基座名称 (XML中定义) ----
#define FREE_JOINT_NAME      "floating_base_joint"

// ---- 加速度计传感器名称 ----
#define ACCEL_SENSOR_NAME    "imu_accel"

// ---- 默认 XML 路径 ----
#define DEFAULT_XML_PATH     "sim_test/TinkerV4W/Robot/xmls/tinker_v4w.xml"

// ---- MuJoCo 关节名称 (与 XML 一致) ----
static const char *MJ_JOINT_NAMES[] = {
    "left_leg_hip_yaw_joint",  "left_leg_hip_roll_joint",  "left_leg_hip_pitch_joint",
    "left_leg_knee_pitch_joint", "left_leg_ankle_pitch_joint",
    "right_leg_hip_yaw_joint", "right_leg_hip_roll_joint", "right_leg_hip_pitch_joint",
    "right_leg_knee_pitch_joint", "right_leg_ankle_pitch_joint",
};

// ---- MuJoCo 执行器名称 (与 XML 一致) ----
static const char *MJ_ACTUATOR_NAMES[] = {
    "left_leg_hip_yaw_act",  "left_leg_hip_roll_act",  "left_leg_hip_pitch_act",
    "left_leg_knee_act",     "left_wheel_act",
    "right_leg_hip_yaw_act", "right_leg_hip_roll_act", "right_leg_hip_pitch_act",
    "right_leg_knee_act",    "right_wheel_act",
};

// ---- 初始关节位置 (rad, 来自 INIT_STATE) ----
static const float HOME_JOINT_POS[] = {
    // 左腿 (actuator 0~4): yaw, roll, pitch, knee, wheel
     0.00f, -0.05f, -0.23f,  0.30f,  0.00f,
    // 右腿 (actuator 5~9): yaw, roll, pitch, knee, wheel
     0.00f,  0.05f, -0.23f,  0.30f,  0.00f,
};

// ---- 初始悬挂高度 (轮接地点在基座下方 0.31091 m) ----
static const float INIT_HEIGHT = 0.311f;

// ---- CAN 映射: actuator_i → {ch, j} ----
// can0 = 左腿 (5 slots, [4]=驱动轮), can1 = 右腿 (5 slots, [4]=驱动轮)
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
