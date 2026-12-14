#include "base_struct.h"
#if ROBOT_TINKERV4W_ONNX_MJLAB// YH taitan onnx
#include "gait_math.h"
#include "locomotion_header.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "can.h"
#include "sys_time.h"
#include <iostream>
#include "joint_map.h"
#include "ankle.h"
#include "iopack.h"
#include "onnx.h"
#include <iomanip>
#include "log.h"
#include <sys/stat.h>
#include <ctime>

Onnx::onnxClass onnx;
Onnx::onnxClass *onnxPtr;

// ---------------------------------------------------------------------------
// 轮足模型（Mjlab-Velocity-Flat-TinkerSDUWheel）的观测 / 动作契约
//
// obs：每帧 39 维、共 21 帧（time-major）= 819 维
//   [0:3]   command        [vx, height, yaw_rate]；第 2 位是**米制机身高度**
//   [3:6]   base_ang_vel
//   [6:9]   projected_gravity
//   [9:17]  joint_pos(8)   只含 8 个腿关节 —— 轮子角度是无限累积量，不能进观测
//   [17:27] joint_vel(10)  全部 10 个关节（含两个轮子）
//   [27:37] actions(10)
//   [37:39] gait_phase     sin / cos
//
// ⚠️ 机身线速度（base_lin_vel）**不在观测里**。它是训练侧的特权信息（仿真
//   imu_lin_vel 传感器，实机没有），只喂给 critic；策略网络改为从历史窗口自己
//   预测机身速度（DTCN actor 的 vel_head，仅由辅助损失监督），预测值的 detach
//   副本只是 actor MLP 的输入特征，所以部署侧既不需要也不应该填它。
//   旧版（v4.72 及之前）每帧 42 维，开头 3 维恒填 0；v4.73 起该 3 维已删除，
//   所有后续索引整体前移 3。若加载到 882 维的旧模型，下面的宽度自检会
//   直接判定不匹配并拒绝激活（退回 STAND_RC）。
//
// action：10 维
//   [L yaw, L roll, L hip, L knee, R yaw, R roll, R hip, R knee, L wheel, R wheel]
//   腿 = 位置目标（MIT 的 q_des），尺度 = yaml 的 action_scale(0.25) × gains(1/1/1/2)
//        -> yaw/roll/hip 0.25、knee 0.5 [rad per unit]
//   轮 = 速度目标（MIT 的 qd_des），尺度 16.0 [rad/s per unit]（固定，不受 action_scale 影响）
//
// ⚠️ 电机顺序 id_list 是
//      [L yaw, L roll, L hip, L knee, L轮, R yaw, R roll, R hip, R knee, R轮]
//    与动作顺序不同，凡按动作下标取电机都要过 ACT2LEG。
//
// ⚠️ 唯一的可调项是历史帧数 hist_len（训练侧 env_cfgs.py 的
//    DTCN_HISTORY_LENGTH）。三种支持的历史长度对应：11 帧 -> 429 维、
//    21 帧 -> 819 维、51 帧 -> 1989 维。改完必须和导出的 ONNX 一致，
//    否则 Gait_RL_Active 里的宽度自检会拒绝激活（退回 STAND_RC）。
// ---------------------------------------------------------------------------
#define obs_size 39
#define hist_len 21
#define act_size 10
#define leg_size 8
#define RL_AMP 1


int frame_stack = hist_len;
int num_single_obs = obs_size;

vecNf(obs_size) obs1_onnx, obs_now;
vecNf(hist_len *obs_size) obs_all_onnx;
vecNf(act_size) action_onnx, actionOld_onnx, actionTmp_onnx, actionFilt_onnx, actionFilt_out;
vecNf(act_size + 1) action_combined;

float smooth_rc = 0.03;
float dead_zone_rc = 0.01;

float cmd_x = 0.;
float cmd_z = 0.2675; // 机身高度指令 [m]，初值取训练区间中点，避免第一步就是 0 m
float cmd_rate = 0.;

float cmd_x_temp = 0.;
float cmd_z_temp = 0.;
float cmd_rate_temp = 0.;

float eu_ang_scale = 1;
float omega_scale = 0.25;

float pos_scale = 1.0;
float vel_scale = 1.0;
float lin_vel = 1.0;
float ang_vel = 1.0;
#if RL_AMP
    float action_onnx_scale = 1;
#else
    float action_onnx_scale = 0.25;
#endif

int rl_model_loaded = 0;
int first_loaded_model = 0;

// ---------------------------------------------------------------------------
// 电机 id 布局（omni-rob-lab-control / 新硬件）
//
// 本框架的 src/robot_param.cpp 只从 param_gait.yaml 的 imp_param / rl_gait 里读
//   kp / kd / stiff / default_action 的 **0-7 与 10-17**，8 和 9 根本不存在；
//   同仓的 rlboyv2 / rlboyv3 用的也是 0-4 + 10-14。
// 所以：左腿 = 0..4，右腿 = 10..14。
// ⚠️ 若实机接线是 0-4 + 7-11，右腿的 8 / 9 会拿到 kp=kd=stiff=default=0，那两条
//    腿是死的（还会因 default_action=0 让 joint_pos 观测整体偏移）。这种情况
//    必须连 robot_param.cpp 与 yaml 一起改，不能只改这一行。
// ---------------------------------------------------------------------------
int id_list[10] = {0, 1, 2, 3, 4,    10, 11, 12, 13, 14};

// 动作下标 -> id_list 下标（ONNX 输出顺序 -> 电机顺序）
//  动作: [L yaw, L roll, L hip, L knee, R yaw, R roll, R hip, R knee, L轮, R轮]
//  电机: [L yaw, L roll, L hip, L knee, L轮, R yaw, R roll, R hip, R knee, R轮]
static const int ACT2LEG[10] = {0, 1, 2, 3, 5, 6, 7, 8, 4, 9};

// 腿关节动作尺度：**相对倍率**，实际尺度 = vmc_all.action_scale × ACTION_SCALE_GAINS[i]
//   vmc_all.action_scale 来自 param_gait.yaml 的 rl_gait.action_scale（当前 0.25）
//   gains 只表达“本关节是 yaw/roll/hip 的 1 倍还是 2 倍”
//     yaw / roll / hip_pitch = 1 -> 0.25 × 1 = 0.25 rad/单位
//     knee                   = 2 -> 0.25 × 2 = 0.50 rad/单位
//   合起来与训练侧 TINKER_SDU_WHEEL_ACTION_SCALE = (0.25,0.25,0.25,0.5) 完全一致。
// ⚠️ 两边必须成对：yaml 的 rl_gait.action_scale 必须是 0.25。
//   若 yaml 还是旧值 1，乘积会变成 1/2 rad（4 倍），上机必然暴走 ——
//   Gait_RL_Active 里有检查会当场报 [RL][ERROR]。
// ⚠️ 相位-3 曾用 hip_pitch 0.5 / knee 0.9 训过一版，10-20 已回退到 0.25 / 0.5。
static const float ACTION_SCALE_GAINS[leg_size] = {1.0f, 1.0f, 1.0f, 2.0f,
                                                   1.0f, 1.0f, 1.0f, 2.0f};
// 轮子：训练时是速度执行器（kv=3、限幅 17 Nm），动作尺度 16 rad/s per unit。
static const float WHEEL_ACTION_SCALE = 16.0f;
static const float WHEEL_V_MAX = 32.0f; // 部署侧额外限幅 [rad/s] ~ 2.4 m/s

// 训练侧执行器增益（tinker_sdu_wheel_constants.py）：
//   yaw                        kp 8.0,  kd 1.0, 力矩限幅 14 Nm
//   roll / hip_pitch / knee    kp 16.0, kd 1.5, 力矩限幅 17 Nm
//     (kd 1.0 -> 1.5：4 Hz 残余抖动正好落在腿位置环带宽边缘，微分项是那一带唯一的
//      相位超前，实测该频段 ref->q 增益只有 0.09-0.24、相位 -17..-95°；
//      训练侧同步把 joint_pos 的 action_lag 上限放到 3 步 = 60 ms)
//   轮（速度执行器）              kp 0,    kd 3.0 (= 训练 damping), 限幅 17 Nm
//
// ⚠️ PD 参数**以 param_gait.yaml 为准**（2026-10-22 改）：
//   `robot_param_read()` 已经把 imp_param 的 kp_qNN / kd_qNN 读进 leg_motor_all.kp/kd
//   （id 0-7 与 10-17）。这里**不再覆盖**，只在 yaml 缺项（<=0）时用下面的兜底值并打印
//   警告。想改 kp/kd 就改 yaml 的 imp_param，改完重新激活 RL 即可，不用重新编译。
//   对应关系（id_list = [0,1,2,3,4, 10,11,12,13,14]）：
//     左腿 yaw/roll/hip/knee -> kp_q00..q03 / kd_q00..q03
//     左轮                  -> kd_q04（kp 恒为 0：速度环没有位置环）
//     右腿 yaw/roll/hip/knee -> kp_q10..q13 / kd_q10..q13
//     右轮                  -> kd_q14（kp 恒为 0）
//   力矩限幅 max_t 仍然写死（URDF 的 17 Nm / yaw 14 Nm），yaml 里没有这一项。
static const float RL_LEG_KP_DEFAULT[leg_size] = {8.0f, 16.0f, 16.0f, 16.0f,
                                                  8.0f, 16.0f, 16.0f, 16.0f};
static const float RL_LEG_KD_DEFAULT[leg_size] = {1.0f, 1.5f, 1.5f, 1.5f,
                                                  1.0f, 1.5f, 1.5f, 1.5f};
static const float RL_WHEEL_KD_DEFAULT = 3.0f;
static const float RL_WHEEL_T_MAX = 17.0f;

// 动作低通系数 [1/s]（alpha = omega * dt）。当前取 100 = 原工程值，未做调整。
//   参考推导（若以后要对齐训练的等效时间常数）：
//     训练侧 flt_wn=100 @ physics_dt=5 ms -> alpha=0.5 -> 等效 tau = 7.21 ms；
//     部署 dt≈2.07 ms 上 alpha=100*0.00207=0.207 -> 等效 tau = 8.92 ms（慢 1.24 倍，
//     2.44 Hz 处相差约 1.5° 相位）。要严格对齐训练应取 omega≈124（tau≈6.98 ms）。
//   轮速也在滤：训练侧 wheel_vel 的 flt_wn=0（本来不滤），但实机去掉低通后
//     前后晃动反而变大（50 Hz 阶跃指令在 kd*(v_des-v) 上打出力矩尖峰），所以保留。
//     想试“训练一致”的行为把 RL_FILT_OMEGA_WHEEL 改成 0。
static const float RL_FILT_OMEGA_LEG = 100.0f;
static const float RL_FILT_OMEGA_WHEEL = 100.0f;

// 轮子转向：MJCF 里两个驱动轮关节轴同为 +y，动作同号即同向前进。
// 实机若左右电机安装镜像，把对应项改成 -1.0f（只影响轮子的速度指令）。
static const float WHEEL_DIR_SIGN[2] = {1.0f, 1.0f};

// 上机必须为 0：每 2 ms 一次 printf 会挤占控制周期。台架调试时改 1。
#define RL_DEBUG_PRINT 0

// 训练命令范围（tasks/velocity/config/tinker_sdu_wheel/env_cfgs.py 的
// twist_cmd.ranges）：vx ∈ [-1, 2] m/s，yaw_rate ∈ [-1, 1] rad/s。
// 超出这个范围的指令属于分布外，策略的反应没有意义，所以部署侧再夹一次。
static const float VX_CMD_MIN = -1.0f;
static const float VX_CMD_MAX = 2.0f;
static const float YAW_RATE_CMD_MAX = 1.0f;

// 高度指令区间 [m]：取训练命令范围 (0.235, 0.30)。
// 下限由**自碰撞**决定：最小稳定蹲姿是"大腿前摆 ~46° + 膝盖折到地把小腿放平"
// （knee ≈ -2·hip_pitch，使轮心落在 hip_pitch 正下方），无碰撞最低约 0.229 m，
// 取 0.235 留 ~6 mm 余量（见 TRAINING_NOTES §2.18）。摇杆归零位置用中点 0.2675 m。
static const float HEIGHT_CMD_MIN = 0.235f;
static const float HEIGHT_CMD_MAX = 0.30f;
static const float HEIGHT_CMD_MID = 0.5f * (HEIGHT_CMD_MIN + HEIGHT_CMD_MAX);
static const float HEIGHT_CMD_HALF = 0.5f * (HEIGHT_CMD_MAX - HEIGHT_CMD_MIN);

float phase = 0;
float gait_signal[2] = {0};

// 步态相位周期：训练 gait_phase_manager 用的是 cycle_time=0.6 s（相位本身不进奖励，
// 但它出现在观测里，周期不一致会让策略看到错误的相位）。
float cycle_time = 0.6;
int gait_sel = 0;

// 基于 loong_utility-main 的日志类，输出一行 CSV 文本
static Log::logClass g_rl_logger;
static bool g_rl_logger_inited = false;

static inline void initRlLoggerIfNeeded()
{
    if (!g_rl_logger_inited)
    {
        g_rl_logger.init("rl_smartloong"); // 日志文件前缀：log_xxx_rl_smartloong_*.txt
        g_rl_logger_inited = true;
    }
}

// 将数值追加到一行 CSV 字符串中（逗号分隔）
static inline void appendCsvValue(std::string &line, double value)
{
    if (!line.empty())
    {
        line.push_back(',');
    }

    char buf[32];
    int len = std::snprintf(buf, sizeof(buf), "%.6f", value);
    if (len <= 0)
    {
        return;
    }
    if (len >= static_cast<int>(sizeof(buf)))
    {
        len = static_cast<int>(sizeof(buf)) - 1;
    }
    line.append(buf, static_cast<std::size_t>(len));
}

// 欧拉角转四元数 (roll, pitch, yaw) -> (qx, qy, qz, qw)
void eulerToQuaternion(const float euler_radians[3], float quat[4])
{
    float roll = euler_radians[0];  // roll
    float pitch = euler_radians[1]; // pitch
    float yaw = euler_radians[2];   // yaw

    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);

    quat[0] = sr * cp * cy - cr * sp * sy; // qx
    quat[1] = cr * sp * cy + sr * cp * sy; // qy
    quat[2] = cr * cp * sy - sr * sp * cy; // qz
    quat[3] = cr * cp * cy + sr * sp * sy; // qw
}

// 根据四元数计算重力方向向量 (body frame)
void getGravityOrientation(const float quat[4], float gravity[3])
{
    float qx = quat[0];
    float qy = quat[1];
    float qz = quat[2];
    float qw = quat[3];

    gravity[0] = 2.0f * (-qz * qx + qw * qy);       // x
    gravity[1] = -2.0f * (qz * qy + qw * qx);       // y
    gravity[2] = 1.0f - 2.0f * (qw * qw + qz * qz); // z
}

// 欧拉角转重力向量（统一使用 float）
void eulerToGravity(const float euler_radians[3], float gravity[3])
{
    float quat[4];
    eulerToQuaternion(euler_radians, quat);
    getGravityOrientation(quat, gravity);
}

// ============================================================================
// 头部动作手势 (与 rl_tinkerv4_onnx_mjlab.cpp 同款实现)
//   硬件: 头部双自由度舵机 can2 通道0=pitch(限幅±20°) 通道1=yaw(限幅±45°)
//   A=纯摇头 B=纯点头 X=摇头拒绝 Y=舞蹈摆头; 按住生效, 松开平滑恢复常态
//   常态=偏航跟随遥控旋钮、俯仰回中
//   注意: 不能用 ocu.key_*_reg 做边沿检测(主循环 gait_switch 先同步 reg, 边沿恒不成立),
//         故在此用文件级静态变量自行做电平去抖; gait_switch case 18 的 B/X 切换已对 V4/V4W 屏蔽
// ============================================================================
enum GestureId
{
    GEST_NONE = 0,   // 无手势
    GEST_SHAKE_HEAD, // 摇头拒绝
    GEST_DANCE,      // 舞蹈摆头
    GEST_SHAKE_PURE, // 纯摇头(仅偏航)
    GEST_NOD,        // 纯点头(仅俯仰)
};

static int   gesture_id = GEST_NONE;   // 当前生效手势
static float gesture_t = 0.0f;         // 当前手势已持续时间(s), 波形相位用
static int   gesture_armed = 0;        // 手势解锁标志: 手势键全部松开或正按着X(进RL键)即解锁
static int   gest_last_id = GEST_NONE; // 最近一个非空手势: 短暂丢失后恢复用(防按键毛刺)
static float gest_gap_t = 0.0f;        // 手势空档累计(s): 判断是否为短暂丢失

static const float kGestureGraceT = 0.4f;  // 手势宽限(s): 期内同一手势恢复则相位连续(按键为~4Hz脉冲, 宽限须>脉冲间隙)
static const float kHeadShakeAmp = 40.0f;  // 摇头偏航幅度(deg), 受 ±45 限幅约束
static const float kHeadShakeFreq = 1.5f;  // 摇头频率(Hz)
static const float kHeadShakePitAmp = 8.0f; // 摇头叠加俯仰幅度(deg): 二倍频小幅颤动, 避免单调
static const float kHeadNodAmp = 15.0f;    // 纯点头俯仰幅度(deg), 受 kHeadPitLim(±20) 约束
static const float kHeadNodFreq = 1.2f;    // 纯点头频率(Hz)
static const float kDanceHeadAmp = 20.0f;  // 舞蹈偏航摆头幅度(deg): 半速跟随节奏, 受 ±45 限幅约束
static const float kDancePitAmp = 12.0f;   // 舞蹈俯仰点头幅度(deg): 整频随节拍上下点动
static const float kDanceFreq = 1.4f;      // 舞蹈节奏频率(Hz)
static const float kDanceRampT = 0.5f;     // 舞蹈起势平滑时间(s): 从中位渐入
static const float kHeadPitLim = 20.0f;    // 俯仰通用限幅(deg), 按实机头部行程调整

// 按键滤波: 非对称泄漏积分去抖(按下 +2 / 非按下 -1, 计满6置1, 降到≤1置0)
//   遥控按键原始值为 ~4Hz 脉冲信号, 对称去抖会在阈值间来回穿越导致手势反复启停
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

void RL_Modle_load_test(void)
{
    printf("[ONNX] Loading Isaac-aligned TinkerV4W policy...\n");
    onnx.init("Model_LAB/Trot_2/policy.onnx", "tinker_v4w");
    printf("RL_Modle_load_test pass| vmc_all.net_run_dt=%f  vmc_all.rl_gait_duty=%f vmc_all.action_scale=%f\n", vmc_all.net_run_dt, vmc_all.rl_gait_duty, vmc_all.action_scale);
}

void Gait_RL_Active(char rst)
{
    int i = 0;
    // state estimateor
    printf("RL::Activate!\n");
    vmc_all.gait_mode = G_RL;

    robotwb.exp_att.yaw = robotwb.now_att.yaw;
    robot_param_read(); // reset param

    // 控制周期必须是 50 Hz（训练 obs 21 帧 × 0.02 s = 0.42 s 历史），
    // 周期不对时策略看到的历史时间跨度就错了，上机会表现为"抖动/慢半拍"。
    if (fabs(vmc_all.net_run_dt - 0.02f) > 1e-4f)
    {
        printf("[RL][WARN] net_run_dt=%.4f s but training used 0.02 s (50 Hz). "
               "Fix rl_gait.net_run_dt in param_gait.yaml.\n",
               vmc_all.net_run_dt);
    }

    vmc_all.rl_gain = 1.0; // doghome

    for (int i = 0; i < 20; i++)
        leg_motor_all.stiff[i] = vmc_all.rl_gain;
    for (int i = 0; i < 20; i++)
    {
        leg_motor_all.stiff_servo[i] = 1.0;
    }

    // --- RL 专用增益 ---
    // PD 以 param_gait.yaml 为准：robot_param_read() 刚把 imp_param 的 kp_qNN / kd_qNN
    // 读进 leg_motor_all.kp/kd。这里只做两件事：
    //   1) 结构约束：轮子是速度环，kp 必须为 0；
    //   2) 缺项兜底：yaml 里 <=0（没配/写错）时用 *_DEFAULT 并打印警告，避免关节直接软掉。
    // 为了能确认"yaml 改了到底有没有生效"，下面先把 yaml 原值抄一份再打印。
    float kp_yaml[10], kd_yaml[10];
    for (int i = 0; i < 10; i++)
    {
        kp_yaml[i] = leg_motor_all.kp[id_list[i]];
        kd_yaml[i] = leg_motor_all.kd[id_list[i]];
    }
    int fallback_cnt = 0;
    for (int i = 0; i < leg_size; i++)
    {
        int mid = id_list[ACT2LEG[i]];
        if (leg_motor_all.kp[mid] <= 0.0f)
        {
            leg_motor_all.kp[mid] = RL_LEG_KP_DEFAULT[i];
            fallback_cnt++;
        }
        if (leg_motor_all.kd[mid] <= 0.0f)
        {
            leg_motor_all.kd[mid] = RL_LEG_KD_DEFAULT[i];
            fallback_cnt++;
        }
    }
    for (int k = 0; k < 2; k++)
    {
        int mid = id_list[ACT2LEG[leg_size + k]];
        // 轮子是速度执行器：不要位置环，只留速度阻尼（kd 从 yaml 的 kd_q04 / kd_q14 来）。
        leg_motor_all.kp[mid] = 0.0f;
        if (leg_motor_all.kd[mid] <= 0.0f)
        {
            leg_motor_all.kd[mid] = RL_WHEEL_KD_DEFAULT;
            fallback_cnt++;
        }
        leg_motor_all.max_t[mid] = RL_WHEEL_T_MAX;
        leg_motor_all.qd_set[mid] = 0.0f;
        leg_motor_all.set_t[mid] = 0.0f;
    }
    printf("RL::gains src=param_gait.yaml[imp_param] fallback=%d | leg(yaw) kp=%.2f kd=%.2f | leg(hip) kp=%.2f kd=%.2f | wheel kp=0 kd=%.2f t_max=%.0f\n",
           fallback_cnt, leg_motor_all.kp[id_list[0]], leg_motor_all.kd[id_list[0]],
           leg_motor_all.kp[id_list[2]], leg_motor_all.kd[id_list[2]],
           leg_motor_all.kd[id_list[4]], RL_WHEEL_T_MAX);
    if (fallback_cnt)
    {
        printf("[RL][WARN] %d 个 PD 参数在 param_gait.yaml 的 imp_param 里缺失或 <=0，"
               "已用代码兜底值。请补齐 kp_qNN / kd_qNN（NN = 00..03、10..13 腿，04/14 轮）。\n",
               fallback_cnt);
    }
    // 编译时间戳：每次上机先确认这一行是不是刚编译的版本，避免"改了没生效"的假象。
    // 同时把当前的低通设置打印出来（filt_omega 单位 1/s，0 = 关闭）。
    printf("RL::build %s %s | filt_omega(leg)=%.0f wheel_filt_omega=%.0f\n",
           __DATE__, __TIME__, RL_FILT_OMEGA_LEG, RL_FILT_OMEGA_WHEEL);

    // 动作尺度自检：实际腿尺度 = rl_gait.action_scale × ACTION_SCALE_GAINS[i]。
    // 期望 knee 0.50 rad/单位。yaml 里若还是旧值 1，这里乘出来是 2.0（4 倍），
    // 上机会直接把腿甩出去 —— 必须在上机前看见这条报错。
    {
        float eff_knee = vmc_all.action_scale * ACTION_SCALE_GAINS[3];
        if (fabs(eff_knee - 0.50f) > 1e-3f)
        {
            printf("[RL][ERROR] rl_gait.action_scale=%.3f -> knee 动作尺度 %.3f rad/unit，"
                   "期望 0.50。请把 param_gait.yaml 的 rl_gait.action_scale 设为 0.25！\n",
                   vmc_all.action_scale, eff_knee);
        }
        printf("RL::action scale yaml=%.3f  eff leg=[%.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f] wheel=%.1f rad/s\n",
               vmc_all.action_scale,
               vmc_all.action_scale * ACTION_SCALE_GAINS[0], vmc_all.action_scale * ACTION_SCALE_GAINS[1],
               vmc_all.action_scale * ACTION_SCALE_GAINS[2], vmc_all.action_scale * ACTION_SCALE_GAINS[3],
               vmc_all.action_scale * ACTION_SCALE_GAINS[4], vmc_all.action_scale * ACTION_SCALE_GAINS[5],
               vmc_all.action_scale * ACTION_SCALE_GAINS[6], vmc_all.action_scale * ACTION_SCALE_GAINS[7],
               WHEEL_ACTION_SCALE);
    }
    for (int i = 0; i < 10; i++)
    {
        int mid = id_list[i];
        // yaml(...) 是 param_gait.yaml 里写的值，applied(...) 是实际下发给电机的值。
        // 两个括号不一致时会在行尾标出来：轮子 kp 被强制 0、或 yaml 缺项用了兜底值。
        printf("RL::motor act[%d] -> id %2d  yaml(kp=%.2f kd=%.2f) -> applied(kp=%.2f kd=%.2f) stiff=%.2f default=%+7.4f rad%s\n",
               i, mid, kp_yaml[i], kd_yaml[i], leg_motor_all.kp[mid], leg_motor_all.kd[mid],
               leg_motor_all.stiff[mid], vmc_all.default_action[mid],
               (fabs(leg_motor_all.kd[mid] - kd_yaml[i]) > 1e-6f ||
                fabs(leg_motor_all.kp[mid] - kp_yaml[i]) > 1e-6f)
                   ? "  [替补/强制]"
                   : "");
    }

    //    leg_motor_all.arm_mode=0;

    vmc_all.att_measure_bias[PITr] = config_gait["vmc_param"]["att_bias_pit"].as<float>();
    vmc_all.att_measure_bias[ROLr] = config_gait["vmc_param"]["att_bias_rol"].as<float>();

    if (rst != vmc_all.rl_mode_used && rst != 0)
    {
        printf("RL:loaded start=%d\n", rst);

        // 打印模型文件修改日期
        struct stat file_stat;
        const char *model_path = "Model_LAB/Trot_2/policy.onnx";
        if (stat(model_path, &file_stat) == 0)
        {
            char time_buf[64];
            struct tm *tm_info = localtime(&file_stat.st_mtime);
            strftime(time_buf, sizeof(time_buf), "%Y-%m-%d %H:%M:%S", tm_info);
            printf("RL:: Model file: %s  modified: %s\n", model_path, time_buf);
        }
        else
        {
            printf("RL:: WARNING: Cannot stat model file: %s\n", model_path);
        }

        // 重置动作/观测缓冲区（新框架的 onnxClass 没有 reset()，init() 内部自行重建 session）
        // 每次重新加载时清零推理缓冲区
        action_onnx.setZero();
        actionOld_onnx.setZero();
        actionTmp_onnx.setZero();
        actionFilt_out.setZero();
        obs1_onnx.setZero();
        obs_all_onnx.setZero();
        action_combined.setZero();

        printf("action_scale(yaml)=%.3f  gains=%.0f..%.0f  -> leg scale: %.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f  wheel %.1f rad/s\n",
               vmc_all.action_scale, ACTION_SCALE_GAINS[0], ACTION_SCALE_GAINS[3],
               vmc_all.action_scale * ACTION_SCALE_GAINS[0], vmc_all.action_scale * ACTION_SCALE_GAINS[1],
               vmc_all.action_scale * ACTION_SCALE_GAINS[2], vmc_all.action_scale * ACTION_SCALE_GAINS[3],
               vmc_all.action_scale * ACTION_SCALE_GAINS[4], vmc_all.action_scale * ACTION_SCALE_GAINS[5],
               vmc_all.action_scale * ACTION_SCALE_GAINS[6], vmc_all.action_scale * ACTION_SCALE_GAINS[7],
               WHEEL_ACTION_SCALE);

        int loaded = 0;
        switch (rst)
        {
        case 1:
            printf("1:Start Trot initialization!\n");
            loaded = onnx.init("Model_LAB/Trot_2/policy.onnx", "tinker_v4w");
            onnxPtr = &onnx;
            printf("Initialization finished!\n");
            vmc_all.rl_model_type = 2;
            vmc_all.rl_gait_sel = 1;
            break; // tort
        }

        if (loaded)
        {
            // 观测宽度自检：本文件 = 21 帧 × 39 维 = 819 维。
            // onnxClass::run() 要到**第一次推理**才会因为维度不符抛异常，
            // 而那时 RL 已激活、机器人已经站起来。这里提前挡住：不匹配就
            // loaded=0，走下面的 STAND_RC 分支（安全）。
            const int expect = hist_len * obs_size;
            const int got = (int)onnx.in.size();
            printf("RL:: onnx input width=%d, this build expects %d (%d frame x %d dims)\n",
                   got, expect, frame_stack, num_single_obs);
            if (got != expect)
            {
                printf("[RL][ERROR] policy/build mismatch: Model/mjlab_policy.onnx "
                       "takes %d dims but this binary feeds %d. This file is the "
                       "21-frame x 39-dim DTCN history policy (no base_lin_vel). "
                       "A %d-dim model is a different obs contract: 882 = 21 x 42 "
                       "(old, with base_lin_vel) or 42 = single-frame MLP "
                       "(rl_tinker_lingzu_wheel_mlp_mjlab.cpp). RL stays OFF.\n",
                       got, expect, got);
                loaded = 0;
            }
        }

        if (loaded)
        {
            rl_model_loaded = 1;
            first_loaded_model = 1;
            vmc_all.rl_mode_used = rst + vmc_all.rl_model_type * 100;
            printf("RL:: Model policy=%d RELOADED successfully, type=%d!\n", rst, vmc_all.rl_model_type);
        }
        else
        {
            vmc_all.rl_mode_used = 0;
            printf("RL:: Model loaded fail!\n");
            ocu.cmd_robot_state = 2;
            vmc_all.gait_mode = STAND_RC;
            Gait_Stand_Active(); //
        }
    }
    else
    {
        printf("RL:: used old Model policy loaded good!\n");
        vmc_all.rl_commond_rl_rst[0] = 0;
        vmc_all.net_run_dt = config_gait["rl_gait"]["net_run_dt"].as<float>();
        rl_model_loaded = 1;
    }
    vmc_all.rl_gait_time = 0;

    // 重置头部手势状态: 重新激活后需松开手势键(或按着X)重新解锁
    gesture_id = GEST_NONE;
    gesture_t = 0.0f;
    gesture_armed = 0;
    gest_last_id = GEST_NONE;
    gest_gap_t = 0.0f;
}

void Gait_RL_Update_2(float dt) // 2ms
{
    static float timer[10];
    static float timer_rl[10];
    eu_ang_scale = 1;
    omega_scale = 1;
    pos_scale = 1;
    vel_scale = 1;
    lin_vel = 1;
    ang_vel = 1;
    float t1, t2;
    timer[0] += dt;
    timer_rl[0] += dt;
    static int key_a_reg;
    static int stop_flag = 0;
    // 轮速指令 [rad/s]，每个策略周期算一次
    static float wheel_v_cmd[2] = {0, 0};

    vmc_all.rl_gait_time += dt;
    if (timer[0] > vmc_all.net_run_dt && rl_model_loaded)
    { //
        float cmd_x_temp = 0;
        float cmd_z_temp = HEIGHT_CMD_MID;

        // x 方向速度：遥控器同一通道不变
        cmd_x_temp = LIMIT(vmc_all.tar_spd.x, -MAX_SPD_X * 0.8, MAX_SPD_X) + vmc_all.rl_commond_rl_rst[0] +
                     vmc_all.rl_commond_off[4] * vmc_all.rl_commond_off[0] * (vmc_all.gait_mode == G_RL);
        cmd_x_temp = LIMIT(cmd_x_temp, VX_CMD_MIN, VX_CMD_MAX); // 训练命令范围内

        // 高度指令：原来发侧移速度的那一路摇杆，现在映射成机身高度。
        // tar_spd.y 已按 MAX_SPD_Y 归一化，所以 (tar_spd.y / MAX_SPD_Y) ∈ [-1, 1]，
        //   height = 0.2675 + 0.0325 * 归一化量  ->  [0.235, 0.30] m
        // （符号沿用原来的取反：推杆方向按实机标定改）
        float height_norm = LIMIT(-vmc_all.tar_spd.y / MAX_SPD_Y, -1.0f, 1.0f) +
                            vmc_all.rl_commond_off[4] * vmc_all.rl_commond_off[1] * (vmc_all.gait_mode == G_RL);
        height_norm = LIMIT(height_norm, -1.0f, 1.0f);
        cmd_z_temp = LIMIT(HEIGHT_CMD_MID + HEIGHT_CMD_HALF * height_norm, HEIGHT_CMD_MIN, HEIGHT_CMD_MAX);
        // printf("cmd_x_temp=%f cmd_z_temp=%f\n",cmd_x_temp,cmd_z_temp);
        float cmd_rate_temp = 0;
        if (fabs(vmc_all.tar_spd.z) > 1)
        {
            cmd_rate_temp = -vmc_all.tar_spd.z / 57.3 * 1.5;
            robotwb.exp_att.yaw = robotwb.now_att.yaw;
        }
        else
        {
            // 轮足：摇杆居中时**不做航向保持**（原来那句 yaw 保持环对轮足是有害的）。
            // 实测（2026-10-21 机上日志）：站立时机器人本就因俯仰晃动带出 ±42 deg/s 的
            // 偏航，yaw 保持环把"偏航误差"放大成 cmd_rate = -dead(clamp(err,±25°),0.25)*2/57.3，
            // 也就是最高 ±0.87 rad/s 的转向指令（23% 的时间 |cmd|>0.5），这条指令既进观测、
            // 又直接造成左右差速，反过来扰动平衡 —— 0.13 Hz 的偏航来回摆就是这个环。
            // 策略训练时跟的就是"yaw 速度指令"，居中就该是 0；航向保持若要做，应当是
            // 一个独立的慢外环（小增益 + 限幅），不能塞在这里。
            cmd_rate_temp = 0;
            robotwb.exp_att.yaw = robotwb.now_att.yaw; // 参考角随动，避免陈旧期望角
        }
        // printf("cmd_rate_temp=%f\n",cmd_rate_temp);
        cmd_rate_temp = LIMIT(cmd_rate_temp, -MAX_SPD_RAD / 57.3, MAX_SPD_RAD / 57.3);
        cmd_rate_temp = LIMIT(cmd_rate_temp, -YAW_RATE_CMD_MAX, YAW_RATE_CMD_MAX); // 训练命令范围内

        cmd_x = cmd_x * (1 - smooth_rc) + (std::fabs(cmd_x_temp) < dead_zone_rc ? 0.0 : cmd_x_temp) * smooth_rc;
        // 高度不能加死区：死区会把指令拉到 0 m，身体会直接趴下
        cmd_z = cmd_z * (1 - smooth_rc) + cmd_z_temp * smooth_rc;
        cmd_rate = cmd_rate * (1 - smooth_rc) + (std::fabs(cmd_rate_temp) < dead_zone_rc ? 0.0 : cmd_rate_temp) * smooth_rc;

        phase += timer[0] / cycle_time;
        phase = fmod(phase, 1.0f);
#if 1
        // 与训练一致：只有**速度**命令为零时相位才钉在 0。
        // 训练里 gait_phase_manager 用的是 twist 的 [vx, vy, yaw]，高度不参与判断。
        if (abs(cmd_x) < 0.1 && abs(cmd_rate) < 0.1 && phase < 0.1)
        {
            phase = 0;
            stop_flag = 1;
        }
        else
        {
            stop_flag = 0;
        }
#endif

        float gait_rate = 1;
        //        gait_rate=1-LIMIT(dead(MAX(fabs(vmc_all.att[PITr]),fabs(vmc_all.att[ROLr]))*1.25,10)/45.0,0.0,1.0);
        //        gait_rate=LIMIT(gait_rate,0.7,1);
        //        printf("gait_rate=%f\n",gait_rate);

        gait_signal[0] = sin(3.1415926 * 2 * phase);
        gait_signal[1] = cos(3.1415926 * 2 * phase);

        t1 = Get_T_Trig();

        float q_now[10];
        float qd_now[10];
        float tau[10] = {0};
        for (int i = 0; i < 10; i++)
        {
            q_now[i] = leg_motor_all.q_now[id_list[i]];
            qd_now[i] = leg_motor_all.qd_now[id_list[i]];
            tau[i] = leg_motor_all.t_now[id_list[i]];
        }

        float omega[3];
        float eu_ang[3];
        float gvec[3];
#if 0   // tinker inner IMU
        omega[0] = vmc_all.att_rate[ROLr] / 57.3;
        omega[1] = -vmc_all.att_rate[PITr] / 57.3;
        omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = vmc_all.att[ROLr] / 57.3;
        eu_ang[1] = -vmc_all.att[PITr] / 57.3;
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
#elif 1 // outter imu0
        omega[0] = -vmc_all.att_rate[ROLr] / 57.3;
        omega[1] = vmc_all.att_rate[PITr] / 57.3;
        omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = -vmc_all.att[ROLr] / 57.3;
        eu_ang[1] = vmc_all.att[PITr] / 57.3;
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
#else // outter imu1
        omega[0] = vmc_all.att_rate[PITr] / 57.3;
        omega[1] = vmc_all.att_rate[ROLr] / 57.3;
        omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = (vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.3; // x roll
        eu_ang[1] = (vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.3; // y pit
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
        // printf("eu_ang: %.2f, %.2f, %.2f, omega: %.2f,%.2f,%.2f, gvec: %.2f,%.2f,%.2f\n", eu_ang[0], eu_ang[1], eu_ang[2], omega[0], omega[1], omega[2],gvec[0], gvec[1], gvec[2]);
#endif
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
        eulerToGravity(eu_ang, gvec);
        // 新框架的 VMC_ALL 没有 gvec_bias（旧仓库的 ±y 重力偏置）。训练里的 IMU DR 是零均值，
        // 本来就无法补偿装配偏置；装配偏置应该在 att_measure_bias 里标定，而不是在 gvec 上叠。
#if RL_DEBUG_PRINT
        printf("eu_ang: %.2f, %.2f, %.2f, gvec: %.2f,%.2f,%.2f\n", eu_ang[0], eu_ang[1], eu_ang[2], gvec[0], gvec[1], gvec[2]);
#endif

        obs_now << cmd_x * lin_vel,
            cmd_z, // 米制高度，绝不能乘 lin_vel
            cmd_rate * ang_vel,
            omega[0] * ang_vel,
            omega[1] * ang_vel,
            omega[2] * ang_vel,
            gvec[0],
            gvec[1],
            gvec[2],
            // joint_pos(8)：只含腿关节，按动作顺序取电机（ACT2LEG 转换）
            (q_now[ACT2LEG[0]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[0]]]) * pos_scale,
            (q_now[ACT2LEG[1]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[1]]]) * pos_scale,
            (q_now[ACT2LEG[2]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[2]]]) * pos_scale,
            (q_now[ACT2LEG[3]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[3]]]) * pos_scale,
            (q_now[ACT2LEG[4]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[4]]]) * pos_scale,
            (q_now[ACT2LEG[5]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[5]]]) * pos_scale,
            (q_now[ACT2LEG[6]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[6]]]) * pos_scale,
            (q_now[ACT2LEG[7]] / 57.3 - vmc_all.default_action[id_list[ACT2LEG[7]]]) * pos_scale,
            // joint_vel(10)：全部关节，q_now/qd_now 本身就是 id_list（实体）顺序
            (qd_now[0] / 57.3) * vel_scale,
            (qd_now[1] / 57.3) * vel_scale,
            (qd_now[2] / 57.3) * vel_scale,
            (qd_now[3] / 57.3) * vel_scale,
            (qd_now[4] / 57.3) * vel_scale,
            (qd_now[5] / 57.3) * vel_scale,
            (qd_now[6] / 57.3) * vel_scale,
            (qd_now[7] / 57.3) * vel_scale,
            (qd_now[8] / 57.3) * vel_scale,
            (qd_now[9] / 57.3) * vel_scale,
            action_onnx[0] * action_onnx_scale,
            action_onnx[1] * action_onnx_scale,
            action_onnx[2] * action_onnx_scale,
            action_onnx[3] * action_onnx_scale,
            action_onnx[4] * action_onnx_scale,
            action_onnx[5] * action_onnx_scale,
            action_onnx[6] * action_onnx_scale,
            action_onnx[7] * action_onnx_scale,
            action_onnx[8] * action_onnx_scale,
            action_onnx[9] * action_onnx_scale,
            gait_signal[0],
            gait_signal[1];
        obs_all_onnx.head(num_single_obs * (frame_stack - 1)) = obs_all_onnx.tail(num_single_obs * (frame_stack - 1));
        obs_all_onnx.tail(num_single_obs) = obs_now;
        // printf("vmc_all.rl_gait_sel=%d\n",vmc_all.rl_gait_sel);
        onnxPtr->in = obs_all_onnx;
        onnxPtr->run();
        t2 = Get_T_Trig();
        // printf("o-t1=%f t2=%f dt=%f\n", t1, t2, t2 - t1);
        timer[0] = 0;
        // action_combined = onnxPtr->out;
        // action_onnx = action_combined.head(act_size);
        action_onnx =  onnxPtr->out;

        // gait_sel = (int)action_combined[act_size];

        for (int i = 0; i < 10; i++)
        {
            action_onnx[i] = LIMIT(action_onnx[i], -10, 10);
        }

        actionOld_onnx = action_onnx;

#if RL_DEBUG_PRINT
        printf("RL::raw action: %.2f %.2f %.2f %.2f | %.2f %.2f %.2f %.2f | wheel %.2f %.2f\n",
               action_onnx[0], action_onnx[1], action_onnx[2], action_onnx[3],
               action_onnx[4], action_onnx[5], action_onnx[6], action_onnx[7],
               action_onnx[8], action_onnx[9]);
#endif

        // 首次策略步做一次电机映射自检：id_list 与实机接线不一致时，最直观的
        // 现象就是某几条腿的 connect=0（kp/kd/default 全为 0），必须当场报出来。
        static int motor_map_checked = 0;
        if (!motor_map_checked)
        {
            motor_map_checked = 1;
            int missing = 0;
            for (int i = 0; i < 10; i++)
            {
                int mid = id_list[i];
                if (!leg_motor_all.connect_motor[mid])
                    missing++;
            }
            if (missing)
            {
                printf("[RL][ERROR] %d / 10 legs+wheels not connected. Check id_list against "
                       "the CAN wiring: this framework only defines gains/default_action for "
                       "ids 0-7 and 10-17, so the right leg must start at 10, not 7.\n",
                       missing);
            }
            else
            {
                printf("[RL] motor map check: all 10 legs+wheels connected.\n");
            }
        }

        // timer_rl[0] = 0;
        float cmd_temp[3];
        cmd_temp[0] = cmd_x;
        cmd_temp[1] = cmd_z; // 机身高度 [m]
        cmd_temp[2] = cmd_rate;

#if 0
        initRlLoggerIfNeeded();

        static std::string line;
        line.clear();
        if (line.capacity() < 4096)
        {
            line.reserve(4096);
        }

        appendCsvValue(line, vmc_all.rl_gait_time);
        for (int i = 0; i < 2; ++i)
        {
            appendCsvValue(line, gait_signal[i]);
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, actionFilt_onnx[i]); // filtered action
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, q_now[i] / 57.3); // joint_position
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, qd_now[i] / 57.3);
        }
        for (int i = 0; i < 3; ++i)
        {
            appendCsvValue(line, cmd_temp[i]);
        }
        for (int i = 0; i < 3; ++i)
        {
            appendCsvValue(line, omega[i]);
        }
        for (int i = 0; i < 3; ++i)
        {
            appendCsvValue(line, gvec[i]);
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, action_onnx[i]);
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, actionFilt_out[i]); // real motor postion ref
        }
        for (int i = 0; i < 10; ++i)
        {
            appendCsvValue(line, tau[i]); // real motor position
        }

        appendCsvValue(line, timer_rl[0]);
        appendCsvValue(line, dt);
        g_rl_logger.log(line);
#endif
    }
#if RL_DEBUG_PRINT
    printf("vmc_all.rl_gait_time=%f timer[0]=%f\n", vmc_all.rl_gait_time, timer[0]);
    printf("L:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[0]], leg_motor_all.q_now[id_list[1]], leg_motor_all.q_now[id_list[2]], leg_motor_all.q_now[id_list[3]], leg_motor_all.q_now[id_list[4]]);
    // printf("L_ankle:%.2f %.2f\n",q_convert[0][0]*57.3,q_convert[0][1]*57.3);
    printf("R:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[5]], leg_motor_all.q_now[id_list[6]], leg_motor_all.q_now[id_list[7]], leg_motor_all.q_now[id_list[8]], leg_motor_all.q_now[id_list[9]]);
    // printf("r_ankle:%.2f %.2f\n",q_convert[1][0]*57.3,q_convert[1][1]*57.3);b
#endif
    // 动作低通。
    //
    // 训练侧离散化：mjlab 用 alpha = flt_wn * physics_dt = 100 * 0.005 = 0.5，
    // 每 5 ms 一步。alpha=0.5 的粗离散误差很大，等效连续时间常数是
    //     tau = -h / ln(1 - alpha) = 7.21 ms
    // 而不是名义的 1/flt_wn = 10 ms。原来的 filt_omega=100 在 dt=2.074 ms（实测）
    // 上给出 alpha=0.207 -> tau=8.92 ms，比训练慢 1.24 倍（多 1.71 ms 滞后）。
    //
    // filt_omega = 124 是让部署与训练等效对齐的取值：
    //   dt=2.074 ms 时 alpha=0.2572 -> tau=6.98 ms（训练 7.21 ms，快 3%）
    //   在 2.44 Hz 上与训练的相位差只有 0.87°（100 时是 2.55°）
    //   参考：按等效 tau 精确匹配是 120.5，按 2.44 Hz 离散相位精确匹配是 141.6，
    //   124 落在两者之间，偏差都在 1° 以内，实测无感。
    // ⚠️ 这个数字绑在 dt≈2.07 ms 上（alpha = filt_omega*dt 不是步长无关的形式）。
    //   若以后改控制周期，按 tau_目标 反算：filt_omega ≈ (1-exp(-dt/tau))/dt。
    //   dt 抖动（实测 2.074±0.47 ms）会让 tau 在 3% 量级内变化，可接受。
    //   下面的 LIMIT 是防 dt 异常变大时 alpha>1 把滤波器变成过冲/发散。
    //
    // ⚠️ 2026-10-21 修正：训练里 flt_wn 只配在 **joint_pos（8 条腿）** 上，
    //   cfg.actions["wheel_vel"] = JointVelocityActionCfg(...) 没有设 flt_wn，
    //   用的是 BaseActionCfg 的默认 flt_wn=0 —— 也就是说**轮速指令在训练时没有低通**。
    //   之前这里把整条 10 维动作一起滤，等于给轮速凭空加了滞后。
    //   仿真实测（sim2sim_mjlab_tinker_sduwheel.py --wheel_lag）：
    //     wheel 指令滞后 10/15/20 ms -> pitch std 0.049°（与不加滞后相同，安全）
    //                     25 ms      -> pitch std 2.73°，2.9 Hz 极限环
    //                     30 ms      -> pitch std 2.97°，3.2 Hz 极限环
    //   即轮速通道的稳定边界在 20~25 ms 之间。
    //
    // ⚠️ 2026-10-21 实测反转：按训练把轮速改成透传（不加低通）后，实机**前后晃动反而
    //   变大**。原因是实机轮速环比训练模型慢，50 Hz 的阶跃指令会在
    //   tau = kd*(v_des - v) 上打出很大的瞬时力矩尖峰，直接反向摇动机身。
    //   所以这个低通在实机上起的是“削减指令高频能量”的作用，恰好弥补轮速环的滞后。
    //   → 默认保留轮速低通；想复现“训练一致（不滤）”就把 wheel_filt_omega 改成 0。
    static const float filt_omega = RL_FILT_OMEGA_LEG;
    static const float wheel_filt_omega = RL_FILT_OMEGA_WHEEL;
    float filt_alpha = LIMIT(filt_omega * dt, 0.0f, 1.0f);
    for (int i = 0; i < leg_size; i++)
    {
        actionFilt_onnx[i] = filt_alpha * action_onnx[i] + (1 - filt_alpha) * actionFilt_onnx[i];
    }
    float wheel_alpha = LIMIT(wheel_filt_omega * dt, 0.0f, 1.0f);
    for (int i = leg_size; i < act_size; i++)
    {
        actionFilt_onnx[i] = (wheel_filt_omega > 0.0f)
                                 ? wheel_alpha * action_onnx[i] + (1 - wheel_alpha) * actionFilt_onnx[i]
                                 : action_onnx[i];
    }

    actionTmp_onnx = actionFilt_onnx;

#if 0 // disable!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    for (int i = 0; i < 10; i++)
         actionTmp_onnx[i]=0;
#endif

    // 腿：MIT 的 q_des 通道。位置目标 = 默认角 + 绝对尺度 × 滤波后的动作；
    // 绝对尺度与 ONNX 元数据一致，不再乘 vmc_all.action_scale（避免二重缩放）。
    // qd_des 置 0：底层 kd 作用在 (dq_set - dq) 上，置 0 恰好等于训练里的关节阻尼 kd。
    for (int i = 0; i < leg_size; i++)
    {
        int m = ACT2LEG[i]; // 动作下标 -> id_list 下标
        int mid = id_list[m];
        actionFilt_out[i] = actionTmp_onnx[i] * (vmc_all.action_scale * ACTION_SCALE_GAINS[i]) +
                            vmc_all.default_action[mid];
        leg_motor_all.q_set[mid] = actionFilt_out[i] * 57.3f; // rad -> deg
        leg_motor_all.qd_set[mid] = 0.0f;
        leg_motor_all.set_t[mid] = 0.0f;
    }

    // 轮：走**速度通道**（新硬件已透传，见 src/motor_data_convert.cpp 的 dq_set）。
    //   q_set 跟随实测位置、kp=0 -> 位置环不产生力矩，底层退化成
    //   tau = kd * (dq_set - dq)，与训练的 BuiltinVelocityActuator(damping=3.0) 等价。
    //   dq_set 单位与反馈 dq 一致 = deg/s。
    // 注意用**滤波后**的动作：训练里 flt_wn 作用在整条动作向量上（含两个轮子）。
    for (int k = 0; k < 2; k++)
    {
        int i_act = leg_size + k; // 8 = 左轮, 9 = 右轮
        int mid = id_list[ACT2LEG[i_act]];
        wheel_v_cmd[k] = LIMIT(actionTmp_onnx[i_act] * WHEEL_ACTION_SCALE, -WHEEL_V_MAX, WHEEL_V_MAX);
        leg_motor_all.q_set[mid] = leg_motor_all.q_now[mid];
        leg_motor_all.qd_set[mid] = wheel_v_cmd[k] * WHEEL_DIR_SIGN[k] * 57.3f; // rad/s -> deg/s
        leg_motor_all.set_t[mid] = 0.0f;//没有扭矩前前馈
        actionFilt_out[i_act] = wheel_v_cmd[k]; // 仅用于日志
    }

    // ========================================================================
    // 头部舵机(通道0=pitch/通道1=yaw) + 手势按键: A=纯摇头 B=纯点头 X=摇头拒绝 Y=舞蹈摆头 常态=跟随偏航旋钮
    //   每 2ms 执行(不依赖 RL 网络周期); 按住生效, 短暂脉冲丢失由宽限续接相位
    // ========================================================================
    {
        static int ka_st = 0, kb_st = 0, kx_st = 0, ky_st = 0;
        static int ka_cnt = 0, kb_cnt = 0, kx_cnt = 0, ky_cnt = 0;
        // 先归一化(任何正值=按下)再去抖: 部分按键上报值并非 1
        int ka = key_filter(ocu.key_a > 0, &ka_st, &ka_cnt);
        int kb = key_filter(ocu.key_b > 0, &kb_st, &kb_cnt);
        int kx = key_filter(ocu.key_x > 0, &kx_st, &kx_cnt);
        int ky = key_filter(ocu.key_y > 0, &ky_st, &ky_cnt);

        // 解锁条件: 手势键全部松开; 或正按着X(按 X 进 RL 后继续按住可直接摇头)
        if ((!ka && !kb && !kx && !ky) || kx == 1)
            gesture_armed = 1;

        int gest_req = GEST_NONE;
        if (gesture_armed) // 按住生效, 松开停止; 优先级 B>A>X>Y
        {
            if (kb == 1)
                gest_req = GEST_NOD;        // 纯点头(仅俯仰)
            else if (ka == 1)
                gest_req = GEST_SHAKE_PURE; // 纯摇头(仅偏航)
            else if (kx == 1)
                gest_req = GEST_SHAKE_HEAD; // 摇头拒绝(偏航+俯仰颤动)
            else if (ky == 1)
                gest_req = GEST_DANCE;      // 舞蹈摆头
        }
        if (gest_req != gesture_id)
        {
            // 同一手势短暂丢失(<kGestureGraceT)后恢复: 保留相位, 动作连贯不重新起摆
            int same_resume = (gest_req != GEST_NONE && gesture_id == GEST_NONE &&
                               gest_req == gest_last_id && gest_gap_t < kGestureGraceT);
            gesture_id = gest_req;
            // 仅在切换到新手势时重置相位; 回落 NONE 保留相位, 由宽限决定续接或结束
            if (!same_resume && gest_req != GEST_NONE)
                gesture_t = 0.0f;
            if (gesture_id != GEST_NONE && !same_resume)
                printf("[GESTURE] start id=%d (1=head-shake 2=head-dance 3=shake-pure 4=nod) keyA=%d keyB=%d keyX=%d keyY=%d raw(A=%d B=%d X=%d Y=%d)\n",
                       gesture_id, ka, kb, kx, ky, ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y);
        }
        else if (gesture_id != GEST_NONE)
            gesture_t += dt;

        // 空档计时: 手势为空时累计; 短暂丢失期内输出保持原手势, 防毛刺导致抖动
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

        // 宽限空档内相位继续推进: 脉冲型按键不再使摆头"走一下停一下"
        if (gest_out != GEST_NONE && gesture_id == GEST_NONE)
            gesture_t += dt;

        // 真正结束(宽限耗尽、输出回落)才打印 stop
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

        // 头部双自由度输出: q_set_servo[1]=偏航(yaw) q_set_servo[0]=俯仰(pitch)
        //   手势期: 摇头=偏航摆+二倍频颤动; 纯摇头=仅偏航; 纯点头=仅俯仰; 舞蹈=半速扫头+整频点头
        //   常态:  偏航跟随遥控旋钮, 俯仰缓慢回中; 在位 LPF 从手势停下的角度平滑收尾不跳变
        if (gest_out == GEST_SHAKE_HEAD)
        {
            float w = 2.0f * 3.14159265f * kHeadShakeFreq * gesture_t;
            leg_motor_all.q_set_servo[1] = kHeadShakeAmp * sinf(w);
            leg_motor_all.q_set_servo[0] = kHeadShakePitAmp * sinf(2.0f * w); // 二倍频颤动
        }
        else if (gest_out == GEST_SHAKE_PURE)
        {
            // 纯摇头: 仅偏航摆动, 俯仰平滑回中
            leg_motor_all.q_set_servo[1] = kHeadShakeAmp * sinf(2.0f * 3.14159265f * kHeadShakeFreq * gesture_t);
            DigitalLPF(0.0f, &leg_motor_all.q_set_servo[0], 0.5, dt);
        }
        else if (gest_out == GEST_NOD)
        {
            // 纯点头: 仅俯仰点头, 偏航平滑回中
            leg_motor_all.q_set_servo[0] = kHeadNodAmp * sinf(2.0f * 3.14159265f * kHeadNodFreq * gesture_t);
            DigitalLPF(0.0f, &leg_motor_all.q_set_servo[1], 0.5, dt);
        }
        else if (gest_out == GEST_DANCE)
        {
            float dance_ramp = LIMIT(gesture_t / kDanceRampT, 0.0f, 1.0f);
            dance_ramp = dance_ramp * dance_ramp * (3.0f - 2.0f * dance_ramp);
            float beat = 2.0f * 3.14159265f * kDanceFreq * gesture_t;
            leg_motor_all.q_set_servo[1] = kDanceHeadAmp * dance_ramp * sinf(0.5f * beat); // 半速(0.5x beat)扫头
            leg_motor_all.q_set_servo[0] = -kDancePitAmp * dance_ramp * sinf(beat);        // 整频(1x beat)点头
        }
        else
        {
            DigitalLPF(-ocu.rate_yaw_w * 30, &leg_motor_all.q_set_servo[1], 0.5, dt); // yaw 跟随旋钮
            DigitalLPF(0.0f, &leg_motor_all.q_set_servo[0], 0.5, dt);                // pitch 缓慢回中
        }
        leg_motor_all.q_set_servo[1] = LIMIT(leg_motor_all.q_set_servo[1], -45, 45); // head can2 通道1: yaw
        leg_motor_all.q_set_servo[0] = LIMIT(leg_motor_all.q_set_servo[0], -kHeadPitLim, kHeadPitLim); // 通道0: pitch
    }
}

void Gait_RL_Update_1(float dt)
{
}
#endif
