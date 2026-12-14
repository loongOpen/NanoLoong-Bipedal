#include "base_struct.h"

#if ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB

#include "gait_math.h"
#include "locomotion_header.h"
#include "can.h"
#include "sys_time.h"
#include "joint_map.h"
#include "ankle.h"
#include "iopack.h"
#include "onnx.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <cstring>
#include <iostream>
 
Onnx::onnxClass onnx_isaac[4];
Onnx::onnxClass *onnxIsaacPtr[4];

// ============================================================================
// 与 Python tinker_config.py 严格对齐的维度与参数
// ============================================================================
static constexpr int kV32JointNum = 12;
static constexpr int kV32SingleObsDim = 62;
static constexpr int kV32FrameStack = 10;        // matches mjlab history_length
static constexpr int kV32ObsDim = kV32SingleObsDim * kV32FrameStack;  // 620

vecNf(kV32SingleObsDim) obs_v32_now;
vecNf(kV32ObsDim) obs_v32_all,obs_isaac_all_temp;

vecNf(kV32JointNum) action_v32;
vecNf(kV32JointNum) action_v32_old;
vecNf(kV32JointNum) action_v32_filt;
vecNf(kV32JointNum) action_v32_tmp;
vecNf(kV32JointNum) action_v32_out;
static int isaac_model_loaded = 0;
static int isaac_first_loaded = 0;

// 命令平滑状态（与 Python 中的 smooth_rc 对齐）
static float cmd_x = 0.0f;
static float cmd_y = 0.0f;
static float cmd_yaw = 0.0f;

static float smooth_rc = 0.03f;       // 一阶低通系数，时间常数约 667ms
static float dead_zone_rc = 0.01f;

// 观测缩放系数（与 tinker_config.py normalization.obs_scales 对齐）
static float obs_scale_ang_vel = 0.25f;
static float obs_scale_dof_pos = 1.0f;
static float obs_scale_dof_vel = 0.05f;
static float obs_scale_lin_vel = 2.0f;

// 步态与动作参数（与 tinker_config.py 对齐）
static float gait_freq = 1.5f;        // matches mjlab GAIT_FREQ = 1.5 Hz
static float gait_phase = 0.0f;       // modular phase [0, 1)
static float command_threshold = 0.1f; // matches mjlab COMMAND_THRESHOLD
static float clip_obs = 100.0f;       // normalization.clip_observations
static float clip_action = 100.0f;    // normalization.clip_actions
static float action_scale = 0.25f;    // control.action_scale
static float heading_kp = 0.5f;       // 航向闭环增益，对应 Python: 0.5*wrap_to_pi(err)

// ============================================================================
// 姿态指令（posture command）
// 训练: 站立环境（twist 全零）跟随 pitch/roll 指令; 行走环境忽略。
// 部署: 由上位机/遥控器通过 RL_SetPostureCmd() 设置, 默认 (0, 0)。
// height 已固定为 0.42 m（训练中 ranges.height = None, 命令恒为 default）。
// ============================================================================
static float posture_pitch_cmd_target = 0.0f;   // rad, 训练范围 ±0.25
static float posture_roll_cmd_target = 0.0f;    // rad, 训练范围 ±0.2
static float posture_pitch_cmd = 0.0f;          // 平滑后
static float posture_roll_cmd = 0.0f;
static float posture_smooth_rc = 0.05f;         // 姿态指令一阶平滑
static constexpr float kV32DefaultHeight = 0.42f;  // m, 固定高度（与训练一致）

// ============================================================================
// 电机温度观测（motor_temp, [0,1] 归一化）
// 训练: 一阶热模型 P=|tau*omega|, T += (P-(T-T_amb)/tau)*dt/C, 输出 T/80
// 部署: 同款简化热模型; 若无力矩反馈则退化到环境温度 25°C → 0.3125
// ============================================================================
static float motor_temp_v32[kV32JointNum];  // °C
static constexpr float kThermalTau = 30.0f;
static constexpr float kThermalC = 1.0f;
static constexpr float kMaxTemp = 80.0f;
static constexpr float kAmbTemp = 25.0f;

// 默认关节角度（与 tinker_config.py init_state.default_joint_angles 对齐）
// 顺序: J_L0 J_L1 J_L2 J_L3 J_L4 J_L5_ankel J_R0 J_R1 J_R2 J_R3 J_R4 J_R5_ankel
static float isaac_default_dof_pos[kV32JointNum] = {
    0.0f,  0.0f,  0.48f,  0.95f,  0.48f,  0.0f,
    0.0f,  0.0f, -0.48f, -0.95f, -0.48f, 0.0f,
};

// 电机 ID 映射（顺序必须与 default_joint_angles 一致）
static int id_list_isaac[kV32JointNum] = {
    0, 1, 2, 3, 4, 5,        // 左臂 can0 通道 0-5
    10, 11, 12, 13, 14, 15,  // 右臂 can1 通道 10-15
};

// 调试开关: 0=关闭, 1=仅前N步, 2=持续打印关键量
static int debug_level = 1;
static int debug_counter = 0;
static constexpr int debug_max = 50;

// ============================================================================
// 遥控器手势动作参数 (A=单手挥手/B=双臂挥手/X=摇头拒绝/Y=手势舞蹈, 按住生效, 松开停止)
//   注意: RL 行走模式下 B/X 不再触发模式切换, 已在 gait_switch case 18 中屏蔽
// ============================================================================
enum GestureId
{
    GEST_NONE = 0,   // 无手势
    GEST_WAVE_L,     // 单手挥手(左手)
    GEST_WAVE_BOTH,  // 双臂挥手
    GEST_SHAKE_HEAD, // 摇头拒绝
    GEST_DANCE,      // 手势舞蹈(双手交替抬起+头部随节奏摆动)
};

static int   gesture_id = GEST_NONE; // 当前生效手势
static float gesture_t = 0.0f;       // 当前手势已持续时间(s), 波形相位用
static int   gesture_armed = 0;      // 手势解锁标志: 全部松开或按着X(摇头键,也是进RL的键)即解锁
static int   gest_last_id = GEST_NONE; // 最近一个非空手势: 用于短暂丢失后恢复(防按键毛刺)
static float gest_gap_t = 0.0f;        // 手势空档累计(s): 判断是否为短暂丢失

static const float kHandWaveAmp = 95.0f;   // 抬臂幅度(deg): 双手从下垂位(∓65)抬起95°到 ±30(高出水平线30°)
static const float kHandWaveLiftT = 0.5f;  // 抬起用时(s): 先慢慢举手, 到时后进入摆手
static const float kGestureGraceT = 0.4f;  // 手势宽限(s): 期内同一手势恢复则相位连续(实测 B 键按住时原始值为~4Hz脉冲: 1约60ms/0约200ms, 宽限须>脉冲间隙)
static const float kHandWaveWagAmp = 12.0f; // 抬起后摆动幅度(deg)
static const float kHandWaveFreq = 1.2f;    // 抬起后摆动频率(Hz): 放慢, 挥手更自然
static const float kHeadShakeAmp = 40.0f;  // 摇头幅度(deg), 受 ±45 限幅约束
static const float kHeadShakeFreq = 1.5f;  // 摇头频率(Hz)

static const float kDanceAmp = 75.0f;      // 舞蹈抬臂幅度(deg): 双手从下垂位(∓65)交替抬到 ±10(越过水平线10°)
static const float kDanceFreq = 1.4f;      // 舞蹈节奏频率(Hz): 双手交替快慢
static const float kDanceRampT = 0.5f;     // 舞蹈起势平滑时间(s): 从下垂位渐入
static const float kDanceHeadAmp = 20.0f;  // 舞蹈头部摆动幅度(deg): 半速跟随节奏, 受 ±45 限幅约束

static const float kIdleTrigT = 10.0f;     // 无输入触发拟人小动作的时间(s): 10s 内无任何人工指令
static const float kIdleFadeT = 0.4f;      // 拟人动作渐入渐出时间(s): 防起止跳变

// ============================================================================
// 工具函数
// ============================================================================
// 外部接口: 设置期望站立姿态（rad）
void RL_SetPostureCmd(float pitch, float roll)
{
    posture_pitch_cmd_target = LIMIT(pitch, -0.25f, 0.25f);
    posture_roll_cmd_target = LIMIT(roll, -0.2f, 0.2f);
}


static inline float LIMIT_MJ(float x, float min_v, float max_v)
{
    if (x < min_v) return min_v;
    if (x > max_v) return max_v;
    return x;
}

static inline float deadZone(float x, float dz)
{
    return (x > dz || x < -dz) ? x : 0.0f;
}

static inline float wrap_to_pi(float angle)
{
    // 等价于 Python: (angle + np.pi) % (2*np.pi) - np.pi
    float a = fmodf(angle + 3.14159265f, 6.28318531f);
    if (a < 0.0f) a += 6.28318531f;
    return a - 3.14159265f;
}


// 按键滤波: 非对称泄漏积分去抖(按下 +2 / 非按下 -1, 计满6置1, 降到≤1置0)
//   对称 +/-1 在 1/0 高频交替(占空比≈50%)的信号上会在阈值间来回穿越, 导致手势反复 停-启(约20Hz);
//   非对称后占空比≥1/3 即稳定判为按住, 松开(持续0)后约 20ms 释放
static inline int key_filter(int raw_pressed, int *st, int *cnt)
{
    if (raw_pressed)
    {
        if (*cnt < 10)
            (*cnt) += 2;
    }
    else
    {
        if (*cnt > 0)
            (*cnt)--;
    }
    if (*cnt >= 6)
        *st = 1;
    else if (*cnt <= 1)
        *st = 0;
    return *st;
}

// 随机浮点: [lo, hi] 均匀分布(拟人小动作参数随机化用)
static inline float randf(float lo, float hi)
{
    return lo + (hi - lo) * ((float)rand() / (float)RAND_MAX);
}


// ============================================================================
// 投影重力计算: 与 Python rotation.apply([0,0,-1], inverse=True) 对齐
//
// 输入: quat = [qx, qy, qz, qw]  (body 在 world 中的姿态, Hamilton 约定)
// 输出: gravity = R^T * [0, 0, -1]  (即 quat_rotate_inverse)
//
// 推导 (与 IsaacGym 的 quat_rotate_inverse 一致):
//   x = 2*(qw*qy - qx*qz)
//   y = -2*(qw*qx + qy*qz)
//   z = 1 - 2*(qw*qw + qz*qz)
// ============================================================================
void get_projected_gravity(const float quat[4], float gravity[3])
{
    float qx = quat[0];
    float qy = quat[1];
    float qz = quat[2];
    float qw = quat[3];

    gravity[0] = 2.0f * (qw * qy - qx * qz);
    gravity[1] = -2.0f * (qw * qx + qy * qz);
    gravity[2] = 1.0f - 2.0f * (qw * qw + qz * qz);
}

// 旧版 Euler->Quat->Gravity（保留供兼容性检查）
void euler_to_gravity_legacy(const float euler[3], float gravity[3])
{
    float roll  = euler[0];
    float pitch = euler[1];
    float yaw   = euler[2] * 0.0f;  // yaw 不影响重力投影

    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);

    float quat[4];
    quat[0] = sr * cp * cy - cr * sp * sy;  // qx
    quat[1] = cr * sp * cy + sr * cp * sy;  // qy
    quat[2] = cr * cp * sy - sr * sp * cy;  // qz
    quat[3] = cr * cp * cy + sr * sp * sy;  // qw

    get_projected_gravity(quat, gravity);
}

// ============================================================================
// 模型加载
// ============================================================================
void RL_Modle_load_test(void)
{
    printf("[ONNX] Loading Isaac-aligned TinkerV3 All Obs policy...\n");
    onnx_isaac[1].init("Model_LAB/Trot_2/policy_all.onnx", "tinkerv3_all_mjlab_onnx");
    printf("[ONNX] Load OK. obs_dim=%d action_scale=%f kIsaacSingleObsDim=%d\n", kV32ObsDim, action_scale, kV32SingleObsDim);
}

// ============================================================================
// 激活函数
// ============================================================================
void Gait_RL_Active(char rst)
{
    printf("[RL] Activate TinkerV3 All Obs Mjlab-style ONNX!\n");

    vmc_all.gait_mode = G_RL;
    robotwb.exp_att.yaw = robotwb.now_att.yaw;
    robot_param_read();

    vmc_all.rl_gain = 1.0f;
    for (int i = 0; i < 20; i++)
    {
        leg_motor_all.stiff[i] = vmc_all.rl_gain;
        leg_motor_all.stiff_servo[i] = 1.0f;
    }

    vmc_all.att_measure_bias[PITr] = config_gait["vmc_param"]["att_bias_pit"].as<float>();
    vmc_all.att_measure_bias[ROLr] = config_gait["vmc_param"]["att_bias_rol"].as<float>();

    // 每次激活都清空所有状态（修复: 重新激活时不清零会导致脏历史）
    action_v32.setZero();
    action_v32_old.setZero();
    action_v32_filt.setZero();
    action_v32_tmp.setZero();
    action_v32_out.setZero();
    obs_v32_now.setZero();
    obs_v32_all.setZero();

    // Reset motor temperature model to ambient
    for (int i = 0; i < kV32JointNum; i++)
        motor_temp_v32[i] = kAmbTemp;

    // Reset posture command to default (upright)
    posture_pitch_cmd_target = 0.0f;
    posture_roll_cmd_target = 0.0f;
    posture_pitch_cmd = 0.0f;
    posture_roll_cmd = 0.0f;

    isaac_first_loaded = 1;
    debug_counter = 0;
    gait_phase = 0.0f;  // reset gait phase on activation
    gesture_id = GEST_NONE; // 重置手势状态
    gesture_t = 0.0f;
    gesture_armed = 0;      // 解锁标志复位: 松开后(或按X)重新允许触发
    gest_last_id = GEST_NONE;
    gest_gap_t = 0.0f;

    int loaded = 0;
    switch (rst)
    {
        case 1:
            printf("[RL] Start TinkerV3 Mjlab-style All Obs policy init!\n");
            onnxIsaacPtr[1] = &onnx_isaac[1];
            vmc_all.rl_gait_sel = 1;
            vmc_all.rl_model_type = 1;
            loaded = 1;
            break;
        default:
            loaded = 0;
            break;
    }

    if (loaded)
    {
        isaac_model_loaded = 1;
        vmc_all.rl_mode_used = rst + vmc_all.rl_model_type * 100;
        vmc_all.rl_gait_time = 0.0f;
        printf("[RL] Model loaded OK, policy=%d type=%d\n", rst, vmc_all.rl_model_type);
    }
    else
    {
        isaac_model_loaded = 0;
        vmc_all.rl_mode_used = 0;
        printf("[RL] Model load fail!\n");
        ocu.cmd_robot_state = 2;
        vmc_all.gait_mode = STAND_RC;
        Gait_Stand_Active();
    }
}

// ============================================================================
// 主推理循环
// ============================================================================
void Gait_RL_Update_1(float dt)
{
    static float timer = 0.0f;

    if (!isaac_model_loaded)
        return;

    vmc_all.rl_gait_time += dt;
    timer += dt;

    // ========================================================================
    // 1. 读取并限幅目标速度指令（与 Python clip_command 对齐）
    // ========================================================================
    // 注意: vmc_all.tar_spd 是遥控器/上位机输入的目标速度
    // Python: command[0] = np.clip(cmd_x, -0.2, 0.4)
    float cmd_x_target = LIMIT_MJ(vmc_all.tar_spd.x, -0.2f, 0.4f);
    // Python: command[1] = np.clip(cmd_y, -0.15, 0.15)
    // 注意: 如果 y 方向遥控器与训练坐标系相反，这里需要负号
    float cmd_y_target = LIMIT_MJ(-vmc_all.tar_spd.y, -0.15f, 0.15f);

    // 航向控制: 与 Python heading_command=True 对齐
    // Python: command[2] = np.clip(0.5 * wrap_to_pi(target_heading - current_heading), -1.0, 1.0)
    float cmd_yaw_target = 0.0f;
    if (std::fabs(vmc_all.tar_spd.z) > 1.0f)
    {
        // 遥控直接给角速度（deg/s → rad/s）
        cmd_yaw_target = -vmc_all.tar_spd.z / 57.2958f;
        robotwb.exp_att.yaw = robotwb.now_att.yaw;
    }
    else
    {
        // heading 闭环: 0.5 * wrap_to_pi(target - current)
        float yaw_err = wrap_to_pi(robotwb.exp_att.yaw / 57.2958f - robotwb.now_att.yaw / 57.2958f);
        cmd_yaw_target = - yaw_err * heading_kp;
        cmd_yaw_target = LIMIT_MJ(cmd_yaw_target, -1.0f, 1.0f);
    }

    // 一阶低通平滑（与 Python 无显式平滑对比: C++ 实际带平滑）
    cmd_x   = cmd_x   * (1.0f - smooth_rc) + deadZone(cmd_x_target,   dead_zone_rc) * smooth_rc;
    cmd_y   = cmd_y   * (1.0f - smooth_rc) + deadZone(cmd_y_target,   dead_zone_rc) * smooth_rc;
    cmd_yaw = cmd_yaw * (1.0f - smooth_rc) + deadZone(cmd_yaw_target, dead_zone_rc) * smooth_rc;

    RL_SetPostureCmd( vmc_all.tar_att[PITr]/57.3, vmc_all.tar_att[ROLr]/57.3);
    // 姿态指令平滑（站立时由外部设定, 行走时策略会忽略它）
    posture_pitch_cmd = posture_pitch_cmd * (1.0f - posture_smooth_rc)
                      + posture_pitch_cmd_target * posture_smooth_rc;
    posture_roll_cmd  = posture_roll_cmd  * (1.0f - posture_smooth_rc)
                      + posture_roll_cmd_target * posture_smooth_rc;

    float cmd_mag = sqrtf(cmd_x * cmd_x + cmd_y * cmd_y + cmd_yaw * cmd_yaw);
    // ========================================================================
    // 2. 读取关节状态（q, qd）
    // ========================================================================
    float q_now[kV32JointNum];
    float qd_now[kV32JointNum];
    for (int i = 0; i < kV32JointNum; i++)
    {
        q_now[i]  = leg_motor_all.q_now[id_list_isaac[i]]  / 57.2958f;  // deg → rad
        qd_now[i] = leg_motor_all.qd_now[id_list_isaac[i]] / 57.2958f;
    }

    // ========================================================================
    // 3. 读取 IMU 并构建观测
    // ========================================================================
    float omega[3];
    float eu_ang[3];
    float gvec[3];

    // IMU 角速度与姿态: 需要与 URDF body frame 对齐
    // Python: base_ang_vel = data.qvel[3:6]  (body frame angular velocity)
    // Python: projected_gravity = rotation.apply([0,0,-1], inverse=True)
    //
    // 不同 IMU 源有不同的轴符号约定，以下分支基于实际硬件验证。
    // 如果部署效果异常，首先检查: 静止站立时 gvec 是否接近 [0,0,-1]
    if (robotwb.use_usb_imu == 0)
    {
        // 内置 IMU: 假设轴与 URDF 对齐，仅 pitch 需要取反
        omega[0] =  vmc_all.att_rate[ROLr] / 57.2958f;
        omega[1] = -vmc_all.att_rate[PITr] / 57.2958f;
        omega[2] =  vmc_all.att_rate[YAWr] / 57.2958f;

        eu_ang[0] =  vmc_all.att[ROLr] / 57.2958f;
        eu_ang[1] = -vmc_all.att[PITr] / 57.2958f;
        eu_ang[2] =  0.0f;  // yaw 不参与重力计算
    }
    else if (robotwb.use_usb_imu == 1)
    {
        // USB IMU: roll/pitch 符号相反
        omega[0] = -vmc_all.att_rate[ROLr] / 57.2958f;
        omega[1] =  vmc_all.att_rate[PITr] / 57.2958f;
        omega[2] =  vmc_all.att_rate[YAWr] / 57.2958f;

        eu_ang[0] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[ROLr]) / 57.2958f;
        eu_ang[1] =  (vmc_all.att[PITr] + vmc_all.att_measure_bias[PITr]) / 57.2958f;
        eu_ang[2] =  0.0f;
    }
    else
    {
        // 其他 IMU
        omega[0] = -vmc_all.att_rate[PITr] / 57.2958f;
        omega[1] = -vmc_all.att_rate[ROLr] / 57.2958f;
        omega[2] =  vmc_all.att_rate[YAWr] / 57.2958f;

        eu_ang[0] = -(vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.2958f;
        eu_ang[1] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.2958f;
        eu_ang[2] =  0.0f;
    }

     // ========================================================================
    // 3c. 电机温度热模型（与训练 motor_temperature_obs 对齐）
    //     P = |tau * omega|, dT = (P - (T-T_amb)/tau) * dt / C
    //     若无力矩反馈, tau 估计为 0 → 温度退化为环境温度（训练常见工况）
    // ========================================================================
    for (int i = 0; i < kV32JointNum; i++)
    {
        motor_temp_v32[i] = LIMIT(leg_motor_all.motor_temp[id_list_isaac[i]], kAmbTemp, kMaxTemp);
    }
#ifdef SIM
    static int cnt_imu_dbg = 0; 
  
    omega[1] =  vmc_all.att_rate[PITr] / 57.2958f*1;
    omega[0] =  -vmc_all.att_rate[ROLr] / 57.2958f*1;
    omega[2] =  vmc_all.att_rate[YAWr] / 57.2958f*1;

    eu_ang[1] = (vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.2958f*1;
    eu_ang[0] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.2958f*1;
    eu_ang[2] =  0.0f;

    if(cnt_imu_dbg++ % 100 == 0 && 1) {
        printf("\n========== IMU Debug ==========\n");
        printf("use_usb_imu = %d\n", robotwb.use_usb_imu);
        printf("att(raw):   PIT=%8.3f  ROL=%8.3f\n", vmc_all.att[PITr], vmc_all.att[ROLr]);
        printf("omega:      %7.3f  %7.3f  %7.3f\n", omega[0], omega[1], omega[2]);
        printf("eu_ang:     %7.3f  %7.3f  %7.3f\n", eu_ang[0], eu_ang[1], eu_ang[2]);
        printf("===============================\n\n");
    }
#endif
    // 计算投影重力: R^T * [0, 0, -1]
    euler_to_gravity_legacy(eu_ang, gvec);
    //printf("timer=%f\n",timer);
    if(timer>vmc_all.net_run_dt){

            // ========================================================================
            // 4. 构建单步观测 obs_v32_now[0:62]
            // ========================================================================
            // 与最新 env_cfgs.py actor 观测严格对齐（单帧内顺序）:
            //   obs[0:3]    = base_ang_vel * 0.25
            //   obs[3:6]    = projected_gravity
            //   obs[6:9]    = twist commands (vx, vy, wz)
            //   obs[9:12]   = posture_cmd (pitch, roll, height=0.42 固定)
            //   obs[12:24]  = (q - default) * 1.0
            //   obs[24:36]  = dq * 0.05
            //   obs[36:48]  = motor_temp / 80  (归一化 [0,1])
            //   obs[48:60]  = last_action
            //   obs[60:62]  = [sin(2π·phase), cos(2π·phase)]
            // ========================================================================
            obs_v32_now.setZero();

            // Sim2Real: 使用滤波后的 IMU 数据（减少噪声导致的误触发）
            obs_v32_now[0] = omega[0] * obs_scale_ang_vel;
            obs_v32_now[1] = omega[1] * obs_scale_ang_vel;
            obs_v32_now[2] = omega[2] * obs_scale_ang_vel;

            obs_v32_now[3] = gvec[0];
            obs_v32_now[4] = gvec[1];
            obs_v32_now[5] = gvec[2];

            obs_v32_now[6] = cmd_x;    // command scale = 1.0 (matches mjlab)
            obs_v32_now[7] = cmd_y;
            obs_v32_now[8] = cmd_yaw;

            // posture command: 站立时策略跟随 pitch/roll 倾斜; height 恒 0.42 m
            obs_v32_now[9]  = posture_pitch_cmd;
            obs_v32_now[10] = posture_roll_cmd;
            obs_v32_now[11] = kV32DefaultHeight;

            for (int i = 0; i < kV32JointNum; i++)
                obs_v32_now[12 + i] = (q_now[i] - isaac_default_dof_pos[i]) * obs_scale_dof_pos;

            for (int i = 0; i < kV32JointNum; i++)
                obs_v32_now[24 + i] = qd_now[i] * obs_scale_dof_vel;

            // motor temperature (normalized [0,1], T/80)
            for (int i = 0; i < kV32JointNum; i++)
                obs_v32_now[36 + i] = motor_temp_v32[i] / kMaxTemp;

            for (int i = 0; i < kV32JointNum; i++)
                obs_v32_now[48 + i] = action_v32[i];

            // gait phase: advance only when moving (matches mjlab gait_phase_signal)
            // Uses smoothed cmd magnitude with vx,vy only (no dyaw).

            if (cmd_mag > command_threshold) {
                gait_phase += gait_freq * timer;
            }
            
            gait_phase = fmodf(gait_phase, 1.0f);
            obs_v32_now[60] = sinf(gait_phase);
            obs_v32_now[61] = cosf(gait_phase);
           
            //print("cmd_mag=%.2f gait_phase=%.2f\n",cmd_mag,gait_phase);
            // ========================================================================
            // 5. 历史帧堆叠 — term-major ordering (matches mjlab ObservationManager)
            // ========================================================================
            // mjlab: each term's N frames are contiguous, then terms are concatenated.
            //   [ang_vel_t0..t9, gravity_t0..t9, cmd_t0..t9, dof_pos_t0..t9,
            //    dof_vel_t0..t9, actions_t0..t9, gait_phase_t0..t9]
            // Temporal order: oldest (index 0) → newest (index N-1).
            //
            // Shift history: drop oldest frame, shift frames 0..N-2 left.
            for (int f = 0; f < kV32FrameStack - 1; ++f) {
                obs_v32_all.segment(f * kV32SingleObsDim, kV32SingleObsDim) =
                    obs_v32_all.segment((f + 1) * kV32SingleObsDim, kV32SingleObsDim);
            }
            // Insert newest frame at the end (index N-1).
            obs_v32_all.segment((kV32FrameStack - 1) * kV32SingleObsDim, kV32SingleObsDim) = obs_v32_now;

            // clip observations: np.clip(obs, -clip_obs, clip_obs)
            for (int i = 0; i < kV32ObsDim; i++)
                obs_v32_all[i] = LIMIT_MJ(obs_v32_all[i], -clip_obs, clip_obs);

            // Rearrange from frame-major to term-major ordering.
            // Frame-major: [frame_0(47d), frame_1(47d), ..., frame_9(47d)]
            // Term-major:  [term_0(3x10), term_1(3x10), ..., term_6(1x10)]
            {

                static const int term_starts[] = {0, 3, 6, 9, 12, 24, 36, 48, 60};
                static const int term_sizes[]  = {3, 3, 3, 3, 12, 12, 12, 12, 2};
                static constexpr int n_terms = 9;

                vecNf(kV32ObsDim) tmp;
                int out_offset = 0;
                for (int t = 0; t < n_terms; ++t) {
                int ts = term_starts[t];
                int td = term_sizes[t];
                for (int f = 0; f < kV32FrameStack; ++f) {
                    for (int d = 0; d < td; ++d) {
                        tmp[out_offset++] = obs_v32_all[f * kV32SingleObsDim + ts + d];
                    }
                    }
                }
                obs_isaac_all_temp = tmp;
            }

            // ========================================================================
            // 6. ONNX 推理
            // ========================================================================
            onnxIsaacPtr[vmc_all.rl_gait_sel]->in = obs_isaac_all_temp;
            onnxIsaacPtr[vmc_all.rl_gait_sel]->run();
            action_v32 = onnxIsaacPtr[vmc_all.rl_gait_sel]->out;
            action_v32_old = action_v32;

            for (int i = 0; i < kV32JointNum; i++)
                action_v32[i] = LIMIT_MJ(action_v32[i], -clip_action, clip_action);

            timer=0;
    }

    // ========================================================================
    // 8. 动作滤波（C++ 特有，Python sim2sim 无此滤波）
    // ========================================================================
    float filt_omega = vmc_all.rl_flt * dt / 0.001f;
    filt_omega = LIMIT_MJ(filt_omega, 0.0f, 1.0f);
    action_v32_filt = filt_omega * action_v32 + (1.0f - filt_omega) * action_v32_filt;
    //action_isaac_filt = action_isaac;
    for (int i = 0; i < kV32JointNum; i++)
        action_v32_filt[i] = LIMIT_MJ(action_v32_filt[i], -4.0f, 4.0f);

    action_v32_tmp = action_v32_filt;

    // ========================================================================
    // 9. 目标关节角 = default + action * action_scale
    // ========================================================================
    for (int i = 0; i < kV32JointNum; i++)
        action_v32_out[i] = isaac_default_dof_pos[i] + action_v32_tmp[i] * action_scale;

    for (int i = 0; i < kV32JointNum; i++)
        leg_motor_all.q_set[id_list_isaac[i]] = action_v32_out[i] * 57.2958f;
    
    // ========================================================================
    // 10. 头部/手部舵机 + 遥控器手势动作
    //   A=单手挥手(左手)  B=双臂挥手  X=摇头拒绝  Y=手势舞蹈(双手交替+摆头)
    //   手势为按住生效: 按住期间持续摆动, 松开平滑恢复常态
    // ========================================================================
    // --- 手势状态更新: 电平触发 (先对 A/B/X/Y 去抖, 防遥控毛刺导致手势反复启停) ---
    static int ka_st = 0, kb_st = 0, kx_st = 0, ky_st = 0;
    static int ka_cnt = 0, kb_cnt = 0, kx_cnt = 0, ky_cnt = 0;
    // 先归一化(任何正值=按下)再滤波: 部分按键按下时上报值并非 1(如 2 或 1/2 交替),
    // 导致 "==1" 判断永不成立 → 该键完全无反应
    int ka = key_filter(ocu.key_a > 0, &ka_st, &ka_cnt);
    int kb = key_filter(ocu.key_b > 0, &kb_st, &kb_cnt);
    int kx = key_filter(ocu.key_x > 0, &kx_st, &kx_cnt);
    int ky = key_filter(ocu.key_y > 0, &ky_st, &ky_cnt);

    // 按键原始值变化统计(每秒最多一条, 用于排查按键抖动/解码异常)
    static int dkey_a = 0, dkey_b = 0, dkey_x = 0, dkey_y = 0;
    static int chg_a = 0, chg_b = 0, chg_x = 0, chg_y = 0;
    static float chg_t = 0.0f;
    chg_t += dt;
    if (ocu.key_a != dkey_a) { dkey_a = ocu.key_a; chg_a++; }
    if (ocu.key_b != dkey_b) { dkey_b = ocu.key_b; chg_b++; }
    if (ocu.key_x != dkey_x) { dkey_x = ocu.key_x; chg_x++; }
    if (ocu.key_y != dkey_y) { dkey_y = ocu.key_y; chg_y++; }
    if (chg_t > 1.0f)
    {
        chg_t = 0.0f;
        if (chg_a || chg_b || chg_x || chg_y)
            printf("[KEYCHG] changes/1s A=%d B=%d X=%d Y=%d (now A=%d B=%d X=%d Y=%d)\n",
                   chg_a, chg_b, chg_x, chg_y, ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y);
        chg_a = chg_b = chg_x = chg_y = 0;
    }

    //    解锁条件: 手势键(A/B/X/Y)全部松开(正常情况); 或按着X(按X进RL后继续按住X可直接摇头)
    if ((!ka && !kb && !kx && !ky) || kx == 1)
        gesture_armed = 1;

    int gest_req = GEST_NONE;
    if (gesture_armed) // 按住生效, 松开停止(Y 已改为舞蹈手势, 原取消功能由松开代替)
    {
        if (kb == 1)
            gest_req = GEST_WAVE_BOTH;  // 双臂挥手
        else if (ka == 1)
            gest_req = GEST_WAVE_L;     // 单手挥手(左手)
        else if (kx == 1)
            gest_req = GEST_SHAKE_HEAD; // 摇头拒绝
        else if (ky == 1)
            gest_req = GEST_DANCE;      // 手势舞蹈
    }
    if (gest_req != gesture_id)
    {
        // 同一手势短暂丢失(<kGestureGraceT)后恢复: 保留相位, 动作连贯不重新起摆
        int same_resume = (gest_req != GEST_NONE && gesture_id == GEST_NONE &&
                           gest_req == gest_last_id && gest_gap_t < kGestureGraceT);
        gesture_id = gest_req;
        if (!same_resume && gest_req != GEST_NONE)
            gesture_t = 0.0f; // 仅在切换到新手势时重置相位; 回落 NONE 保留相位, 由宽限决定续接或结束
        if (gesture_id != GEST_NONE && !same_resume)
            printf("[GESTURE] start id=%d (1=left-wave 2=both-wave 3=head-shake 4=dance) keyA=%d keyB=%d keyX=%d keyY=%d raw(A=%d B=%d X=%d Y=%d)\n",
                   gesture_id, ka, kb, kx, ky,
                   ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y);
    }
    else if (gesture_id != GEST_NONE)
    {
        gesture_t += dt;
    }

    // 空档计时: 手势为空时累计; 短暂丢失(<kGestureGraceT)期间输出保持原手势, 防止毛刺导致抖动
    if (gesture_id == GEST_NONE)
        gest_gap_t += dt;
    else
    {
        gest_gap_t = 0.0f;
        gest_last_id = gesture_id;
    }
    int gest_out = gesture_id;
    if (gest_out == GEST_NONE && gest_last_id != GEST_NONE && gest_gap_t < kGestureGraceT &&
        gesture_armed)
        gest_out = gest_last_id;

    // 宽限空档内相位继续推进: 脉冲型按键(如B键~4Hz)不再使抬手/摆动"走一下停一下"
    if (gest_out != GEST_NONE && gesture_id == GEST_NONE)
        gesture_t += dt;

    // 真正结束(宽限耗尽、输出回落)才打印 stop; 中间脉冲空档不再刷屏
    static int gest_out_last = GEST_NONE;
    static float gest_run_t = 0.0f;
    if (gest_out != GEST_NONE)
        gest_run_t += dt;
    else if (gest_out_last != GEST_NONE)
    {
        printf("[GESTURE] stop  id=%d total=%.2fs raw(A=%d B=%d X=%d Y=%d)\n",
               gest_out_last, gest_run_t, ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y);
        gest_run_t = 0.0f;
        gesture_t = 0.0f; // 宽限耗尽, 真正结束: 相位清零, 下次从头起势
    }
    gest_out_last = gest_out;

    // 舞蹈手势公共量: 起势平滑(smoothstep), 头部与手部共用
    float dance_ramp = 0.0f;
    if (gest_out == GEST_DANCE)
    {
        dance_ramp = LIMIT(gesture_t / kDanceRampT, 0.0f, 1.0f);
        dance_ramp = dance_ramp * dance_ramp * (3.0f - 2.0f * dance_ramp);
    }

    //头部: 摇头=直接摆动; 舞蹈=随节奏(半速)轻摆; 否则跟随遥控旋钮(LPF)
    if (gest_out == GEST_SHAKE_HEAD)
        leg_motor_all.q_set_servo[0] = kHeadShakeAmp * sinf(2.0f * 3.14159265f * kHeadShakeFreq * gesture_t);
    else if (gest_out == GEST_DANCE)
        leg_motor_all.q_set_servo[0] = kDanceHeadAmp * dance_ramp *
                                       sinf(3.14159265f * kDanceFreq * gesture_t); // 半速(0.5x beat)
    else
        DigitalLPF(ocu.rate_yaw_w * 30, &leg_motor_all.q_set_servo[0], 0.5, dt); // yaw
    leg_motor_all.q_set_servo[0] = LIMIT(leg_motor_all.q_set_servo[0], -45, 45);//head can 2
    //手部: 常态=双手下垂(-65/+65)随步态相位轻摆; 挥手=从下垂位抬起后在抬起位摆动
    float hand_l_tar = -65 +  -10 *sinf(2.0f * 3.14159265f * gait_phase);//left hand can3 常态(下垂)
    float hand_r_tar = 65 +  10 *sinf(2.0f * 3.14159265f * gait_phase);//right hand can3 常态(下垂)
    if (gest_out == GEST_WAVE_L || gest_out == GEST_WAVE_BOTH)
    {
        // 抬臂: 0~kHandWaveLiftT 从下垂位平滑抬起; 之后在抬起位往复摆动
        float lift = LIMIT(gesture_t / kHandWaveLiftT, 0.0f, 1.0f);
        lift = lift * lift * (3.0f - 2.0f * lift); // smoothstep 平滑抬起
        float wag = 0.0f;
        if (gesture_t > kHandWaveLiftT)
            wag = kHandWaveWagAmp * sinf(2.0f * 3.14159265f * kHandWaveFreq * (gesture_t - kHandWaveLiftT));
        if (gest_out == GEST_WAVE_L)
        {
            hand_l_tar = -65.0f + kHandWaveAmp * lift + wag; // 仅左手: 下垂→抬起后摆动
        }
        else
        {
            hand_l_tar = -65.0f + kHandWaveAmp * lift + wag; // 左手抬起摆动
            hand_r_tar = 65.0f - kHandWaveAmp * lift - wag;  // 右手(镜像)
        }
    }
    else if (gest_out == GEST_DANCE)
    {
        // 舞蹈: 双手反相交替抬起-落下(左抬右落), 头部随节奏轻摆, 起势平滑渐入
        float beat = 2.0f * 3.14159265f * kDanceFreq * gesture_t;
        float up_l = 0.5f + 0.5f * sinf(beat); // 左手抬起量 0~1
        float up_r = 0.5f - 0.5f * sinf(beat); // 右手抬起量 0~1(与左手反相)
        hand_l_tar = -65.0f + kDanceAmp * up_l * dance_ramp;
        hand_r_tar = 65.0f - kDanceAmp * up_r * dance_ramp;
    }
    leg_motor_all.q_set_servo[10+1] = LIMIT(hand_l_tar, -80, 80);
    leg_motor_all.q_set_servo[10+2] = LIMIT(hand_r_tar, -80, 80);

    // ========================================================================
    // 11. 无操作拟人小动作: 5s 无任何遥控/按键输入后, 随机做头部+手部动作;
    //     任何输入立即 0.4s 平滑收尾; 手势进行中/未解锁/SDK 模式下不触发
    // ========================================================================
    {
        // 输入检测: 任意按键按下, 或摇杆/旋钮偏离中性
        int any_input = (ocu.key_a || ocu.key_b || ocu.key_x || ocu.key_y || ocu.key_st ||
                         ocu.key_back || ocu.key_ll || ocu.key_rr || ocu.key_lr || ocu.key_ud ||
                         fabsf(ocu.rc_spd_w[Xr]) > 0.08f || fabsf(ocu.rc_spd_w[Yr]) > 0.08f ||
                         fabsf(ocu.rc_att_w[PITr]) > 0.08f || fabsf(ocu.rc_att_w[ROLr]) > 0.08f ||
                         fabsf(ocu.rate_yaw_w) > 0.1f || sdk.sdk_mode);

        static float idle_t = 0.0f;       // 无输入累计时间
        static int   idle_act = 0;        // 当前动作编号(0=无)
        static float idle_act_t = 0.0f;   // 动作已播时间
        static float idle_act_dur = 0.0f; // 动作总时长
        static float idle_pause_t = 0.0f; // 动作间随机休息
        static float p_amp = 0.0f, p_frq = 0.0f, p_phs = 0.0f; // 动作随机参数(幅度/频率/相位)

        if (any_input || !gesture_armed || gest_out != GEST_NONE)
        {
            idle_t = 0.0f;
            idle_pause_t = 0.0f;
            if (idle_act != 0 && idle_act_dur > idle_act_t)
                idle_act_dur = idle_act_t + kIdleFadeT; // 有输入: 0.4s 内平滑收尾
        }
        else
            idle_t += dt;

        if (idle_act != 0) // 动作推进(含被打断的收尾)
        {
            idle_act_t += dt;
            if (idle_act_t >= idle_act_dur)
            {
                idle_act = 0;
                idle_pause_t = (idle_t >= kIdleTrigT) ? randf(0.8f, 2.5f) : 0.0f;
            }
        }
        else if (idle_t >= kIdleTrigT)
        {
            if (idle_pause_t > 0.0f)
                idle_pause_t -= dt;
            else
            {
                // 随机选一个动作, 幅度/频率/相位/时长全部随机, 每次不重样
                static int seeded = 0;
                if (!seeded)
                {
                    seeded = 1;
                    srand((unsigned)time(NULL));
                }
                idle_act = 1 + rand() % 6;
                float amp_lo = 55.0f, amp_hi = 85.0f, f_lo = 1.0f, f_hi = 1.6f;
                if (idle_act == 3)      { amp_lo = 55.0f; amp_hi = 80.0f; f_lo = 0.35f; f_hi = 0.6f; } // 慢速同步起落
                else if (idle_act == 4) { amp_lo = 45.0f; amp_hi = 70.0f; f_lo = 1.0f; f_hi = 1.5f; }  // 交替舞
                else if (idle_act == 5) { amp_lo = 25.0f; amp_hi = 40.0f; f_lo = 1.2f; f_hi = 1.8f; }  // 摇头
                else if (idle_act == 6) { amp_lo = 25.0f; amp_hi = 40.0f; f_lo = 0.3f; f_hi = 0.5f; }  // 缓慢扫视
                p_amp = randf(amp_lo, amp_hi);
                p_frq = randf(f_lo, f_hi);
                p_phs = randf(0.0f, 6.2832f);
                idle_act_t = 0.0f;
                idle_act_dur = randf(2.0f, 3.5f);
                printf("[IDLE] act=%d dur=%.1fs amp=%.0f freq=%.2f\n",
                       idle_act, idle_act_dur, p_amp, p_frq);
            }
        }

        if (idle_act != 0) // 动作输出: 覆盖头部/手部目标(渐入渐出包络防跳变)
        {
            float env = LIMIT(idle_act_t / kIdleFadeT, 0.0f, 1.0f);
            env = env * env * (3.0f - 2.0f * env);
            float env2 = LIMIT((idle_act_dur - idle_act_t) / kIdleFadeT, 0.0f, 1.0f);
            env2 = env2 * env2 * (3.0f - 2.0f * env2);
            env *= env2;
            if (env < 0.0f)
                env = 0.0f;

            float i_hl = 0.0f, i_hr = 0.0f, i_hd = 0.0f; // 相对常态(手∓65/头0)的偏移
            float two_pi = 2.0f * 3.14159265f;
            switch (idle_act)
            {
            case 1: // 左手挥手(先抬后摆)
            case 2: // 右手挥手(镜像)
            {
                float lift = LIMIT(idle_act_t / 0.5f, 0.0f, 1.0f);
                lift = lift * lift * (3.0f - 2.0f * lift);
                float wag = (idle_act_t > 0.5f) ? 12.0f * sinf(two_pi * p_frq * (idle_act_t - 0.5f) + p_phs) : 0.0f;
                if (idle_act == 1)
                    i_hl = p_amp * lift + wag;
                else
                    i_hr = -(p_amp * lift + wag);
                break;
            }
            case 3: // 双手同步缓慢起落(像伸懒腰/打招呼)
            {
                float s = 0.5f - 0.5f * cosf(two_pi * p_frq * idle_act_t + p_phs);
                i_hl = p_amp * s;
                i_hr = -p_amp * s;
                break;
            }
            case 4: // 双手交替舞 + 头部随节奏轻摆
            {
                float beat = two_pi * p_frq * idle_act_t + p_phs;
                i_hl = p_amp * (0.5f + 0.5f * sinf(beat));
                i_hr = -p_amp * (0.5f - 0.5f * sinf(beat));
                i_hd = 15.0f * sinf(0.5f * beat);
                break;
            }
            case 5: // 摇头拒绝
                i_hd = p_amp * sinf(two_pi * p_frq * idle_act_t + p_phs);
                break;
            case 6: // 缓慢左右扫视
                i_hd = p_amp * sinf(two_pi * p_frq * idle_act_t);
                break;
            default:
                break;
            }
            leg_motor_all.q_set_servo[0] = LIMIT(i_hd * env, -45, 45);
            leg_motor_all.q_set_servo[10+1] = LIMIT(-65.0f + i_hl * env, -80, 80);
            leg_motor_all.q_set_servo[10+2] = LIMIT(65.0f + i_hr * env, -80, 80);
        }
    }

    //printf("  leg_motor_all.q_set_servo[10+1]: %.3f\n", leg_motor_all.q_set_servo[10+1]);
}

void Gait_RL_Update_2(float dt)
{
}

#endif
