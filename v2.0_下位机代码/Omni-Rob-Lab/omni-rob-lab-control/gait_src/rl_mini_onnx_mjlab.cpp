#include "base_struct.h"
#if ROBOT_MINI_ONNX_MJLAB // YH taitan onnx
#include "gait_math.h"
#include "locomotion_header.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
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

#define obs_size 44
#define act_size 10
#define rnn_hidden_size 256
#define RL_AMP 0

int num_single_obs = obs_size;

vecNf(obs_size) obs1_onnx, obs_now;
vecNf(act_size) action_onnx, actionOld_onnx, actionTmp_onnx, actionFilt_onnx, actionFilt_out;
vecNf(act_size + 1) action_combined;
Eigen::VectorXf est_h_in, act_h_in, est_h_out, act_h_out;
Eigen::VectorXf est_c_in, act_c_in, est_c_out, act_c_out;

static bool use_lstm_policy = true;

float smooth_rc = 0.03;
float dead_zone_rc = 0.01;

float cmd_x = 0.;
float cmd_y = 0.;
float cmd_rate = 0.;

float cmd_x_temp = 0.;
float cmd_y_temp = 0.;
float cmd_rate_temp = 0.;

float eu_ang_scale = 1;
float omega_scale = 0.25;
// float pos_scale = 1.0;
// float vel_scale = 0.05;
// float lin_vel = 2.0;
// float ang_vel = 0.25;
float pos_scale = 1.0;
float vel_scale = 1.0;
float lin_vel = 1.0;
float ang_vel = 1.0;
#if RL_AMP
    float action_onnx_scale = 1;
#else
    float action_onnx_scale = 1;
#endif

int id_list[10] = {0, 1, 2, 3, 4, 10, 11, 12, 13, 14};
int rl_model_loaded = 0;
int first_loaded_model = 0;
//tinker反膝
// float action_scale_gains[10] = {14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 16,
//                                 14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 16};
                                
// float action_scale_gains[10] = {14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 14.0 / 16,
//                                 14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 14.0 / 16};

// float action_scale_gains[10] = {14.0 / 8, 17.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 10,
//                                 14.0 / 8, 17.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 10};

float action_scale_gains[10] = {1, 1, 2, 2, 2, 1, 1, 2, 2, 2};
float phase = 0;
float gait_signal[2] = {0};

float cycle_time = 0.6;
int gait_sel = 0;

float filt_omega = 50;
static float att_rate_flt[3] = {0};

// ============================================================================
// Mini 全身通道分配(实机接线)
//   can0 通道 0-4  左腿 5 关节   → leg_motor_all[0..4]     ┐ RL 策略 10 维输出
//   can0 通道 5    腰部 waist    → leg_motor_all[5]        │ 走 id_list
//   can0 通道 6    脖子 neck     → leg_motor_all[6]        ┘
//   can1 通道 0-4  右腿 5 关节   → leg_motor_all[10..14]
//   can2 通道 0-3  左臂 4 自由度 → leg_motor_all.q_set_servo[0..3]
//   can3 通道 0-3  右臂 4 自由度 → leg_motor_all.q_set_servo[10..13]
// policy.onnx 只输出腿部 10 维, 观测里也没有腰/颈/手臂, 所以本文件末尾
// (Gait_RL_Update_2, 每 2ms)额外接管这些通道:
//   1) 脖子: 随机体遥控转向一起转(跟随遥控器偏航旋钮), 中位取 param_gait.yaml rl_gait.def_act6 (rad)
//   2) 腰部: 固定在进 RL 时锁存的角度, 行走/转向都不动
//   3) 双臂: 自然下垂(肩全 0, 肘 90°/-90°), 并随腿部实测动作左右反相摆臂; 摆臂由通道 0+3 联动
//   4) 按键动作(按住生效, 松开回下垂): A=颈部左右摇头 B=双手舞蹈 X=左手握手 Y=双手抬手舞蹈
//      (B/X 在 gait_switch case 18 里已对本机型屏蔽 stand/trot 切换, 否则按 B 会退出 RL 摔倒)
//      模型热重载: 静止站立时同时按住 A+Y ≥0.3s(行走中不允许, 重载会清 LSTM 隐态导致失稳)
// 输出通路(无需改底层):
//   腰/颈: leg_motor_all.q_set[] → spi_tx.q_set[0][5/6] (can0, motor_data_convert_tx)
//   手臂:  q_set_servo[] → set_motor_t_tinker 3Hz 低通 → q_set_servo_out[] → spi_tx.q_set[2/3][]
//
// 依赖的 yaml 键(值由使用者自己配; 本文件不做软件角度限幅, 行程安全交给电机侧参数):
//   param_gait.yaml  : rl_gait.def_act6(脖子中位, rad); imp_param.kp_q05/kd_q05, kp_q06/kd_q06,
//                      stiff_q05/stiff_q06 (脖子增益当前是 0, 想要它跟着转必须配 kp/kd)
//   param_robot.yaml : servo_param.init_q00..03 / init_q10..13 配 0 (机械零位, 与手臂姿态的基准一致)
//   param_motors.yaml: can0 通道 5/6 的 motor_types / motor_qflag 要按实机腰、颈电机填写(不能留 0)
//   robot_param.type 必须是 5(TINKER_V4), 否则 force_control_and_dis_rl 里没有输出分支, 全程静默
// ============================================================================
#define MINI_CH_WAIST 5  // can0 通道5: 腰部
#define MINI_CH_NECK  6  // can0 通道6: 脖子
#define MINI_ARM_DOF  4  // 单臂自由度(can2/can3 的通道 0-3)
#define MINI_ARM_L    0  // 左臂在 q_set_servo[] 中的起始下标(can2)
#define MINI_ARM_R    10 // 右臂在 q_set_servo[] 中的起始下标(can3)

// ============================================================================
// 腰/颈/双臂接管策略(当前为"简单固定姿态"版, 输出在 Gait_RL_Update_2 末尾)
//   脖子 can0 ch6: 随机体遥控转向一起转 —— 跟随遥控器偏航旋钮 ocu.rate_yaw_w(归一化 ±1, 带 0.1 死区),
//                  中位 = param_gait.yaml rl_gait.def_act6, 一阶低通限速, 松旋钮自动回中
//                  (若要让头跟着上层导航/SDK 的转向指令转, 把 ocu.rate_yaw_w 换成 ocu.rc_rate_b[YAWr])
//   腰部 can0 ch5: 固定不动, 一直保持进 RL 瞬间锁存的角度(行走/转向都不动)
//   双臂 can2/can3: 自然下垂 + 随步态摆臂(左右反相), 从当前位缓慢推到位
//   三路都只做"低通限速/平滑", 不做软件角度限幅
// ============================================================================
static const float kNeckYawGain = 15.0f; // 头随遥控转向的增益(deg): 旋钮满量程 ±1 → 头 ±30°, 与 V3/V4 头部同惯例
static const float kNeckYawSign = -1.0f; // 头的转向方向: 实机上若与机体转向相反就改成 1.0f
static const float kNeckFltHz = 0.5f;    // 头部跟随低通(Hz, <1 时 τ≈1/(2πfc)): 越小转头越柔和

// ---- 手臂姿态: 自然下垂 + 随步态摆臂 ----
// 手臂基准姿态(deg, 相对机械零位的目标角度): 下标 = can2/can3 通道号 = 关节号 0-3
//   [0] 肩侧摆(roll)  [1] 肩前后摆(pitch, 抬臂)  [2] 小臂  [3] 肘(弯曲)
//   实机实测的自然垂臂角度: 左臂 {0, 0, 0, +1.57 rad}、右臂末关节也是同向 90deg
//   → 下表只写左臂值(单位 deg, 与 q_set_servo 同单位), 右臂逐通道符号见 kArmSign
//   注: 1.57 rad 就是 90deg, 别把弧度直接填进这张度表
static const float kArmPoseDeg[MINI_ARM_DOF] = {2.0f, 10.0f, 0.0f, 70.0f};
// 每侧每通道符号(1=与左臂基准同向, -1=反向), 姿态和摆臂都用它:
//   右臂 ch0-2 镜像取反; 末关节(肘, ch3) 实机方向与左臂同向 → +70deg
//   以后哪个通道实机方向反了, 只改这一格符号, 不用动 kArmPoseDeg
static const float kArmSign[2][MINI_ARM_DOF] = {
    {1.0f, 1.0f, 1.0f, 1.0f},     // 左臂
    {-1.0f, -1.0f, -1.0f, 1.0f}   // 右臂: 肘(ch3)与左臂同向
};
// 摆臂方向符号(独立于姿态符号!): 姿态同向不代表摆动同向
//   行走时左右臂必须反相摆动 → 右臂整体取 -1(包括 ch3: 姿态是 +70 与左臂同向, 但摆动反相)
static const float kArmSwingSign[2][MINI_ARM_DOF] = {
    {1.0f, 1.0f, 1.0f, 1.0f},     // 左臂
    {-1.0f, -1.0f, -1.0f, -1.0f}  // 右臂: 摆动与左臂反相(不管姿态符号是什么)
};
static const float kArmFltHz = 0.8f; // 基准姿态到位低通(Hz): 从实测位缓慢推到位, 不突变
// 摆臂: 驱动信号取自腿部实测动作, 不用代码里的 phase
//   原因: Mini 是 LSTM 策略, 腿的节奏由网络内部决定, 代码里的 phase 只是喂给网络的观测,
//   并不保证与实际步频严格同频, 用它驱动手臂会与腿脱节(周期/相位对不上)
//   改成跟随左腿髋关节实测角相对默认角的偏差 → 周期/相位天然与腿对齐, 站立不动时自动不摆
static const int kArmSwingLegIdx = 1;        // 摆臂取 id_list 里第几个关节(1 = 第2个, 髋 pitch)
static const float kArmSwingRefDeg = 15.0f;  // 该关节偏差达到这个角度(deg)就算摆幅满量程
static const float kArmSwingFltHz = 2.0f;    // 摆臂波形低通(Hz): 滤实测角噪声, 同时保住 1~2Hz 步频
//   联动通道: 每通道摆幅比例(带符号), 实机自然摆臂 = 通道0 与 通道3 联动, 通道1/2 不动(比例 0)
//   哪个通道方向反了就把它改成负值, 幅度不等就把它改成 0.5 之类的比例
static const float kArmSwingScale[MINI_ARM_DOF] = {1.0f, 0.0f, 0.0f, 0.7f};
static const float kArmSwingDeg = 22.0f;     // 摆臂幅度(deg, 峰值): 想更大就继续加(20~30 都算自然)
static const float kArmSwingLegSign = 1.0f;  // 相位: +1 = 与同侧腿反相(左手配右脚, 正常行走); -1 = 同侧同步
static float arm_base_flt[14] = {0};         // 基准姿态低通状态, 下标 = q_set_servo 下标

// ============================================================================
// 手臂关节软限位(deg) —— 来自硬件 mini_full.xml 的 joint range, 以【左臂】为准
//   shoulder_pitch ±0.7rad | shoulder_roll 左[-1.5,0.7] | shoulder_yaw ±0.5rad | elbow[-1.0,1.57]
//   右臂是镜像安装, 限位在输出段取反(min/max 互换并变号), 不用另写一张表
//   所有手臂目标(基准姿态 + 步态摆臂 + 手势偏移 + 手势振荡)下发前都 clamp 到这里,
//   否则超过行程会被实机电机硬顶/仿真被 joint range 卡住 → 动作“顶死”看起来不对
// ============================================================================
static const float kArmLimitDeg[MINI_ARM_DOF][2] = {
    {-40.0f, 40.0f},  // ch0 shoulder_pitch  ±0.7 rad (±40.1deg)
    {-85.0f, 40.0f},  // ch1 shoulder_roll   左臂 [-1.5, 0.7] rad, 外展正向只到 40deg
    {-28.0f, 28.0f},  // ch2 shoulder_yaw    ±0.5 rad (±28.6deg)
    {-56.0f, 88.0f},  // ch3 elbow_pitch     [-1.0, 1.57] rad, 各留 1~2deg 余量
};

static float waist_hold_q = 0.0f; // 进 RL 时锁存的腰部角度(deg): 腰固定保持在这里

// ============================================================================
// 按键动作手势(A/B/X/Y) —— 参考 rl_tinkerv4/v4w 的头部手势框架, 但 Mini 只有
//   1 个颈部 DOF(can0 ch6, 左右转) + 双臂各 4 DOF(can2/can3 ch0-3), 所以
//   A = 摇头(颈部左右摆), B = 双手舞蹈, X = 左手握手, Y = 双手抬手舞蹈
// 按键检测: 必须用文件内的电平+去抖, 不能用 ocu.key_*_reg —— 主循环 gait_switch
//   已在 Gait_RL_Update_2 之前同步了 *_reg, 那里的边沿检测恒不成立
//   遥控按键原始值是 ~4Hz 脉冲, 对称去抖会反复启停, 故用非对称泄漏积分
// 行为: 按住生效、松开平滑回到下垂姿态; X 键兼着“进 RL 键”, 按着 X 也视为解锁
// ============================================================================
enum GestureId
{
    GEST_NONE = 0,     // 无手势: 自然下垂 + 随腿摆臂
    GEST_SHAKE_HEAD,   // A: 颈部左右摇
    GEST_ARM_DANCE,    // B: 双手舞蹈(抬臂 + 左右摆)
    GEST_HANDSHAKE_L,  // X: 左手握手(前伸 + 上下握)
    GEST_ARMS_UP,      // Y: 双手抬手舞蹈(高举 + 摆)
    GEST_NUM
};

// 手势期间的手臂静态偏移(deg, 相对下垂姿态 kArmPoseDeg): [手势][通道 0..3]
//   通道语义(按 mini_full.xml 核对, 单位 rad→deg):
//     0 = shoulder_pitch 前后抬落, 行程 ±40deg (负角=向前抬, 正角=向后)
//     1 = shoulder_roll  外展/内收, 左臂 0~+40deg 外展(基准 10deg 已占 10), 负向大步是内收
//     2 = shoulder_yaw   手臂内外旋, ±28.6deg
//     3 = elbow_pitch    肘, 70deg 为自然弯曲, 减小=伸直 (行程 -57~+90deg)
//   ！这里只填“左臂基准值”, 右臂由 kArmSign 镜像
//   ！设计原则: 每个通道最终值(基准+lift±osc)都必须落在 kArmLimitDeg 内, 不能再超行程
static const float kGestLiftDeg[GEST_NUM][MINI_ARM_DOF] = {
    {0.0f,   0.0f, 0.0f,   0.0f},  // NONE
    {0.0f,   0.0f, 0.0f,   0.0f},  // A 摇头: 手臂不参与, 保持下垂摆臂
    {0.0f,  12.0f, 0.0f, -14.0f},  // B 双手舞蹈: 肩稍外展 22deg, 肘 56deg — 动作主体靠振荡+包络
    {-30.0f, 12.0f, 10.0f, -40.0f},// X 左手握手: 前伸 -28deg + 外展 22deg + 内旋 10deg + 肘 30deg
    {-30.0f, 20.0f, 0.0f, -52.0f}, // Y 已改走 kArmsUpSeq 三段序列 → 此行不生效(仅保留作回退参考)
};
// 手势期间的振荡幅度(deg): [手势][通道]  —— 基波幅度
//   峰值核算(含包络 1.3 倍): 实际峰值 ≈ 基准+lift ± (osc×1.3 + harm2)
//   B: ch0 2±30.4 → -28~32 | ch1 22±13.4 → 9~35 | ch2 0±15.6 | ch3 56±24.2 → 32~80
//   Y: ch0 -28±10.5 → -38.5~-17.5 | ch1 30±7 → 23~37 | ch2 0±12.5 | ch3 18±20 → -2~38
static const float kGestOscDeg[GEST_NUM][MINI_ARM_DOF] = {
    {0.0f,  0.0f, 0.0f,  0.0f},
    {0.0f,  0.0f, 0.0f,  0.0f},
    {18.0f, 8.0f, 12.0f, 14.0f}, // B 双手舞蹈: 肩前后摆 + 外展开合 + 转腕 + 肘屈伸
    {12.0f, 0.0f, 0.0f, 10.0f},  // X: pitch -28±12 → -40~-16 | elbow 30±10 → 20~40
    {6.0f, 4.0f, 10.0f, 12.0f},  // Y 已改走序列 → 此行不生效; 调 Y 请改 kArmsUpSeq
};
// ============================================================================
// 手势振荡的“花式”维度 —— 只给需要复杂动作的手势填, 其它手势保持 0 即纯正弦
//   1) kGestHarm2Deg : 叠加 2 倍频谐波, 产生“节奏重音”, 不再是单一正弦往复
//   2) kGestPhaseDeg : 各通道基波错相, 形成波浪/蛇形传动的观感(肘与肩反相、外展滞后等)
//   3) kGestArmPhDeg : 左右臂整体相位差, 0=完整对称, 180=一臂抬一臂落交替
//   4) kGestModHz/Depth : 慢速包络(呼吸感), 幅度按 mod = 1 + depth*sin(2pi*f_mod*t) 慢起慢落
// ============================================================================
static const float kGestHarm2Deg[GEST_NUM][MINI_ARM_DOF] = {
    {0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.0f},
    {7.0f, 3.0f, 0.0f, 6.0f},  // B
    {0.0f, 0.0f, 0.0f, 0.0f},  // X
    {4.0f, 2.0f, 0.0f, 5.0f},  // Y 已改走序列 → 不生效
};
static const float kGestPhaseDeg[GEST_NUM][MINI_ARM_DOF] = {
    {0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 90.0f, 45.0f, 180.0f}, // B: 肘与肩前后摆反相, 外展滞后 1/4 周期, 转腕错 1/8
    {0.0f, 0.0f, 0.0f, 0.0f},
    {0.0f, 90.0f, 45.0f, 180.0f}, // Y 已改走序列 → 不生效
};
static const float kGestArmPhDeg[GEST_NUM] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static const float kGestModHz[GEST_NUM]     = {0.0f, 0.0f, 0.32f, 0.0f, 0.0f}; // [Y] 已改走序列, 不生效
static const float kGestModDepth[GEST_NUM] = {0.0f, 0.0f, 0.30f, 0.0f, 0.0f}; // [Y] 同上
// 手势振荡基波频率(Hz): B 放慢到 0.9 才有“舞蹈”味, X 握手 1.0(1.8 太快像抽搐)
static const float kGestFreqHz[GEST_NUM] = {0.0f, 0.0f, 0.9f, 1.0f, 1.0f};
// 每个手势用哪只手: {左, 右}; 0 = 该手不参与(仍做下垂+随腿摆臂)
static const int kGestUseArm[GEST_NUM][2] = {
    {1, 1}, {1, 1}, {1, 1}, {1, 0}, {1, 1}};

// ============================================================================
// Y(双手抬手舞蹈) 专用 —— 30s 长编舞(20 段 x 1.5s), 手臂 + 腰 + 头三联驱动
//   B = 连续复合波形(基波+谐波+包络), 一直在同一种摆动里起伏;
//   Y = 分段编排: 每段是一拍动作, 20 拍组成 30s 完整舞蹈, 循环播放
//   段内振荡乘 sin² 包络(首尾归 0), 所以任意相位/任意频率都能平滑切段, 不会跳变;
//   静态 lift 的段间变化由 3Hz 低通抹平(≈50ms), 观感是“抬手换姿势”
//   峰值约束(基准 {2,10,0,70} + lift ± (osc+harm2)):
//     手臂: pitch ±40 | roll 0~40 | yaw ±28 | elbow -57~90
//     腰(yaw): ±45.8deg(±0.8rad) → 代码再 clamp ±38
//     头(yaw): ±57.3deg(±1.0rad) → 代码再 clamp ±50(且叠加遥控转向)
// ============================================================================
struct GestSeg
{
    float dur;                 // 本段时长(s)
    float lift[MINI_ARM_DOF];  // 段内手臂静态偏移(deg, 左臂基准)
    float lift_r[MINI_ARM_DOF];// 右臂在 lift 基础上再叠加的偏移(deg): 做出左右不对称姿势
    float osc[MINI_ARM_DOF];   // 段内手臂振荡幅度(deg, 峰值)
    float harm2[MINI_ARM_DOF]; // 段内手臂 2 次谐波幅度(deg)
    float phase[MINI_ARM_DOF]; // 段内手臂各通道相位(deg): pitch/roll 差 90deg 就是画圈
    float hz;                  // 段内手臂振荡频率(Hz)
    float arm_ph;              // 左右臂相位差(deg): 180 = 一臂抬一臂落交替
    float osc_r_scale;         // 右臂振荡缩放: 1=同左臂, 0=右臂静止, -1=与左臂反相
    float waist_lift;          // 腰部 yaw 偏移(deg, 相对进 RL 锁存角)
    float waist_osc;           // 腰部 yaw 振荡幅度(deg)
    float waist_hz;            // 腰部 yaw 振荡频率(Hz)
    float head_lift;           // 头部 yaw 偏移(deg)
    float head_osc;            // 头部 yaw 振荡幅度(deg)
    float head_hz;             // 头部 yaw 振荡频率(Hz)
};
// 30s 编舞(20 段, 长短拍 0.75~2.4s 组合 = 30s): 每段的手臂姿态都不一样
//   长短拍营造律动: 长拍 2.4s(定格展示 单手举/侧平举/扭腰) / 短拍 0.75s(抖手) / 静止拍 0.9s(气口)
//   字段: dur, lift[4](左臂), lift_r[4](右臂额外偏移→左右不对称), osc[4], harm2[4], phase[4],
//         hz, arm_ph, osc_r_scale(右臂振荡: 1同相/0静止/-1反相), 腰(lift,osc,hz), 头(lift,osc,hz)
//   峰值约束: 基准 {2,10,0,70} + lift(+lift_r) ± (osc+harm2) 必须落在
//             pitch ±40 | roll -5~40 | yaw ±28 | elbow -57~88
static const GestSeg kArmsUpSeq[] = {
    // 01 起势抬臂: 双臂对称前举, 头轻抬, 腰微摆
    {1.5f, {-30.0f, 22.0f, 0.0f, -46.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {5.0f, 5.0f, 6.0f, 8.0f}, {2.0f, 2.0f, 0.0f, 3.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 1.0f, 0.0f, 6.0f, 0.5f, 0.0f, 10.0f, 0.5f},
    // 02 左手高举 + 右手垂放摆: 真正的不对称(靠 lift_r 把右手压回垂下)
    {2.4f, {-32.0f, 22.0f, 0.0f, -52.0f}, {30.0f, -20.0f, 0.0f, 52.0f},
     {6.0f, 5.0f, 8.0f, 6.0f}, {2.0f, 2.0f, 0.0f, 3.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 12.0f, 0.67f, 0.0f, 20.0f, 1.33f},
    // 03 右手高举 + 左手垂放(与 02 镜像)
    {2.4f, {-2.0f, 2.0f, 0.0f, 0.0f}, {-30.0f, 20.0f, 0.0f, -52.0f},
     {6.0f, 5.0f, 8.0f, 6.0f}, {2.0f, 2.0f, 0.0f, 3.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 12.0f, 0.67f, 0.0f, 20.0f, 1.33f},
    // 04 双手前伸推掌: pitch 前平举 + 肘半伸 + 外展归 0(手在正前方)
    {1.2f, {-32.0f, -10.0f, 0.0f, -40.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {6.0f, 4.0f, 0.0f, 8.0f}, {2.0f, 1.0f, 0.0f, 3.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 1.0f, 0.0f, 8.0f, 0.5f, 0.0f, 14.0f, 0.5f},
    // 05 侧平举 T 字: 外展到 36deg, 肘伸直, pitch 归中
    {2.4f, {-2.0f, 26.0f, 0.0f, -46.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {3.0f, 3.0f, 0.0f, 4.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 10.0f, 0.67f, 0.0f, 16.0f, 1.33f},
    // 06 双臂画圈: pitch/roll 差 90deg 划圆周
    {1.5f, {-22.0f, 18.0f, 0.0f, -45.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {11.0f, 11.0f, 6.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 90.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 1.0f, 0.0f, 18.0f, 0.5f, 0.0f, 26.0f, 0.5f},
    // 07 跷跷板: 左右臂 180deg 反相, 一臂抬一臂落
    {1.5f, {-28.0f, 20.0f, 0.0f, -42.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {9.0f, 8.0f, 0.0f, 9.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 180.0f, 1.0f, 0.0f, 24.0f, 0.67f, 0.0f, 24.0f, 0.67f},
    // 08 左手划圈 + 右手定住: osc_r_scale=0 让右臂完全不振荡
    {1.5f, {-22.0f, 18.0f, 0.0f, -45.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {11.0f, 11.0f, 6.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 90.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 0.0f, 0.0f, 14.0f, 0.5f, 0.0f, 18.0f, 0.5f},
    // 09 扭腰大摆: 腰到 ±28, 手臂大幅张开
    {1.5f, {-26.0f, 18.0f, 0.0f, -40.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {10.0f, 8.0f, 0.0f, 10.0f}, {4.0f, 1.0f, 0.0f, 4.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 180.0f, 1.0f, 0.0f, 28.0f, 0.67f, 0.0f, 26.0f, 0.67f},
    // 10 合掌前伸: 转腕内旋 15deg + 肘弯到 80deg(双手往中间合)
    {1.2f, {-18.0f, 2.0f, 15.0f, 10.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {5.0f, 4.0f, 4.0f, 6.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 1.0f, 0.0f, 10.0f, 0.67f, 0.0f, 16.0f, 1.33f},
    // 11 快速抖手: 3Hz 高频 + 谐波
    {0.75f, {-16.0f, 22.0f, 0.0f, -30.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {11.0f, 5.0f, 8.0f, 12.0f}, {4.0f, 1.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     3.0f, 0.0f, 1.0f, 0.0f, 10.0f, 1.5f, 0.0f, 14.0f, 1.5f},
    // 12 抖动反相: osc_r_scale=-1 左右手交替抖
    {0.75f, {-16.0f, 22.0f, 0.0f, -30.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {11.0f, 5.0f, 8.0f, 12.0f}, {4.0f, 1.0f, 0.0f, 5.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     3.0f, 0.0f, -1.0f, 0.0f, 12.0f, 1.5f, 0.0f, 18.0f, 1.5f},
    // 13 高举静止拍: 几乎不动, 给视觉一个“定住”的气口
    {0.9f, {-34.0f, 24.0f, 0.0f, -50.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {3.0f, 3.0f, 4.0f, 4.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     0.67f, 0.0f, 1.0f, 0.0f, 8.0f, 0.33f, 0.0f, 10.0f, 0.33f},
    // 14 大幅跷跷板(慢): 摆幅最大的一拍, 单臂从 -36 到 -8
    {1.5f, {-24.0f, 18.0f, 0.0f, -40.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {14.0f, 10.0f, 0.0f, 12.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     0.8f, 180.0f, 1.0f, 0.0f, 24.0f, 0.53f, 0.0f, 24.0f, 0.53f},
    // 15 反向画圈: osc_r_scale=-1 左臂顺时针 / 右臂逆时针
    {1.5f, {-22.0f, 18.0f, 0.0f, -45.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {11.0f, 11.0f, 6.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 90.0f, 0.0f, 0.0f},
     1.0f, 0.0f, -1.0f, 0.0f, 18.0f, 0.5f, 0.0f, 26.0f, 0.5f},
    // 16 单手举落: 右臂定住, 左臂大幅前举
    {1.5f, {-24.0f, 20.0f, 0.0f, -42.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {12.0f, 6.0f, 0.0f, 10.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.0f, 0.0f, 0.0f, 0.0f, 12.0f, 0.67f, 0.0f, 16.0f, 0.67f},
    // 17 外展开合: 以 roll 为主轴, pitch 几乎不动
    {1.5f, {-6.0f, 16.0f, 0.0f, -40.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {4.0f, 12.0f, 0.0f, 6.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 16.0f, 0.67f, 0.0f, 20.0f, 1.33f},
    // 18 举手甩腕: 转腕修幅 16 + 错相 45
    {1.5f, {-30.0f, 20.0f, 0.0f, -48.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {8.0f, 6.0f, 16.0f, 8.0f}, {3.0f, 2.0f, 0.0f, 3.0f}, {0.0f, 90.0f, 45.0f, 180.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 20.0f, 0.67f, 0.0f, 22.0f, 1.33f},
    // 19 放低摆: 肘大幅屈伸, 准备收尾
    {1.5f, {-10.0f, 12.0f, 0.0f, -20.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {12.0f, 6.0f, 10.0f, 10.0f}, {5.0f, 2.0f, 0.0f, 4.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     1.33f, 0.0f, 1.0f, 0.0f, 16.0f, 0.67f, 0.0f, 16.0f, 0.67f},
    // 20 收势: 双手缓降, 腰头归中
    {1.5f, {-4.0f, 6.0f, 0.0f, -10.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     {6.0f, 3.0f, 4.0f, 4.0f}, {0.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 0.0f},
     0.67f, 0.0f, 1.0f, 0.0f, 6.0f, 0.33f, 0.0f, 8.0f, 0.33f},
};
static const int kArmsUpSeqN = (int)(sizeof(kArmsUpSeq) / sizeof(kArmsUpSeq[0]));
static const float kArmsUpSeqTotal = 30.0f; // 20 段之和 = 30s(改 dur 时记得同步这里)

static const float kGestFltHz = 3.0f; // 手势偏移到位低通(Hz): 比下垂姿态的 0.8Hz 快, 动作才跟得上节奏
// Y 长编舞专用: 段间换姿势时 lift 可能跳 60deg, 低通放慢到 2Hz(τ≈80ms)让手柔和过渡、不猛甩;
//               包络留 30% 下限, 段与段之间动作不断流(不再是“动一下停一下”)
static const float kArmsUpFltHz = 2.0f;
static const float kArmsUpEnvMin = 0.30f;
// 手势振荡方向符号(独立于步态摆臂的 kArmSwingSign!):
//   关键区别: 走路摆臂左右臂要【反相】(所以 kArmSwingSign 右臂全 -1),
//   但手势舞蹈/握手是【左右同向摆】, 所以 ch0(肩前后摆) 左右臂必须同号 → 都填 +1
//   实机反馈: B/X/Y 的关节 0 左右臂方向反了 = 数值反号导致物理反相 → 改成同号
//   以后哪个手势的哪个通道方向不对, 就改这一格; 整只手都反就把那一行全取负
static const float kGestOscSign[2][MINI_ARM_DOF] = {
    {1.0f, 1.0f, 1.0f, 1.0f},    // 左臂: 全部与姿态/摆臂同向
    {1.0f, -1.0f, -1.0f, -1.0f}  // 右臂: ch0 与左臂同号(同向摆), ch1/ch3 仍镜像
};

// 摇头(颈部)参数: Mini 颈部只有左右转一个 DOF
static const float kNeckShakeAmp = 28.0f;  // 摇头幅度(deg): head_yaw 行程 ±57.3deg, 留余量取 28
static const float kNeckShakeFreq = 1.5f; // 摇头频率(Hz)
static const float kNeckShakeFltHz = 3.0f; // 摇头时的颈部低通(Hz): 降低到 0.5Hz 会把 1.5Hz 摆幅抹平

static int gesture_id = GEST_NONE;   // 当前生效手势
static float gesture_t = 0.0f;       // 当前手势已持续时间(s), 波形相位用
static int gesture_armed = 0;        // 手势解锁标志: 手势键全部松开或正按着 X 即解锁(防进 RL 瞬间误触)
static int gest_last_id = GEST_NONE; // 最近一个非空手势: 短暂丢失后恢复用(防按键毛刺)
static float gest_gap_t = 0.0f;      // 手势空档累计(s)
static const float kGestureGraceT = 0.4f; // 手势宽限(s): 期内同一手势恢复则相位连续(按键为 ~4Hz 脉冲)

// 按键滤波: 非对称泄漏积分去抖(按下 +2 / 非按下 -1, 计满 6 置 1, 降到 ≤1 置 0)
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

void RL_Modle_load_test(void)
{
    printf("RL_Modle_load_test MINI\n");
    onnx.init("Model_LAB/Trot_2/policy.onnx", "tinker_lingzu");
    printf("RL_Modle_load_test pass| vmc_all.net_run_dt1=%f  vmc_all.rl_gait_duty=%f vmc_all.action_scale=%f\n", vmc_all.net_run_dt1, vmc_all.rl_gait_duty, vmc_all.action_scale);
}

void Gait_RL_Active(char rst)
{
    int i = 0;
    // state estimateor
    printf("RL::Activate!\n");
    vmc_all.gait_mode = G_RL;

    robotwb.exp_att.yaw = robotwb.now_att.yaw;
    robot_param_read(); // reset param

    vmc_all.rl_gain = 1.0; // doghome

    for (int i = 0; i < 20; i++)
        leg_motor_all.stiff[i] = vmc_all.rl_gain;
    for (int i = 0; i < 20; i++)
    {
        leg_motor_all.stiff_servo[i] = 1.0;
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

        // 重置 ONNX session，销毁旧模型，确保重新从磁盘加载
        onnx.reset();

        // 每次重新加载时清零推理缓冲区
        action_onnx.setZero();
        actionOld_onnx.setZero();
        actionTmp_onnx.setZero();
        actionFilt_out.setZero();
        obs1_onnx.setZero();
        action_combined.setZero();
        est_c_in.setZero(rnn_hidden_size);
        act_c_in.setZero(rnn_hidden_size);
        est_c_out.setZero(rnn_hidden_size);
        act_c_out.setZero(rnn_hidden_size);

        est_h_in.setZero(rnn_hidden_size);
        act_h_in.setZero(rnn_hidden_size);
        est_h_out.setZero(rnn_hidden_size);
        act_h_out.setZero(rnn_hidden_size);

        printf("action scales:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
               action_scale_gains[0], action_scale_gains[1], action_scale_gains[2], action_scale_gains[3],
               action_scale_gains[4], action_scale_gains[5], action_scale_gains[6], action_scale_gains[7],
               action_scale_gains[8], action_scale_gains[9]);

        int loaded = 0;
        switch (rst)
        {
            case 1:
            printf("1:Start Trot initialization!\n");
            loaded = onnx.init("Model_LAB/Trot_2/policy.onnx", "tinker_lingzu");
            onnxPtr = &onnx;
            printf("Initialization finished!\n");
            vmc_all.rl_model_type = 2;
            vmc_all.rl_gait_sel = 1;
            break; // tort
            // case 2:
            //     printf("2:Start Stand initialization!\n");
            //     loaded = 1; // onnx[2].init("Model_YH/Stand_2/policy.onnx", "stand_onnx");
            //     onnxPtr[2] = &onnx[2];
            //     printf("Initialization finished Stand!");
            //     vmc_all.rl_model_type = 2;
            //     vmc_all.rl_gait_sel = 2;
            //     break; // stand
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
            rl_model_loaded = 0; // 加载失败必须置 0, 否则后续会用已 reset 的空 session 推理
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

    // ---- 腰/颈/双臂接管: 先锁存当前实测角, 避免激活瞬间跳变(输出在 Gait_RL_Update_2 末尾) ----
    // 腰部固定不动: 就以这一刻的角度为基准, 之后行走/转向都不动
    waist_hold_q = leg_motor_all.q_now[MINI_CH_WAIST];
    leg_motor_all.q_set[MINI_CH_WAIST] = waist_hold_q;

    // 脖子从当前角度起步, 之后由低通平滑跟到"默认角 + 遥控转向量"
    leg_motor_all.q_set[MINI_CH_NECK] = leg_motor_all.q_now[MINI_CH_NECK];

    // 手臂: q_set_servo 先接上当前实测位, 再由低通缓慢推到下垂姿态 kArmPoseDeg
    for (int s = 0; s < 2; s++)
    {
        int base = (s == 0) ? MINI_ARM_L : MINI_ARM_R;
        for (int j = 0; j < MINI_ARM_DOF; j++)
        {
            int idx = base + j;
            if (leg_motor_all.connect_motor_servo[idx])
            {
                leg_motor_all.q_set_servo[idx] = leg_motor_all.q_servo[idx];
                arm_base_flt[idx] = leg_motor_all.q_servo[idx]; // 基准姿态低通状态同步从实测位起步
            }
        }
    }
    // 重置按键手势状态: 重新激活后需松开手势键(或按着 X)重新解锁
    gesture_id = GEST_NONE;
    gesture_t = 0.0f;
    gesture_armed = 0;
    gest_last_id = GEST_NONE;
    gest_gap_t = 0.0f;

    // 手臂姿态调参提示: 下垂角度/摆幅/通道 改上面的 kArmPoseDeg / kArmSwing* 常量
    //   左臂目标 = kArmSign[0][j] * kArmPoseDeg[j], 右臂 = kArmSign[1][j] * kArmPoseDeg[j]
    //   当前配置: 右臂 ch0-2 镜像(-1), 末关节 ch3 与左臂同向 → 右时 = +90deg = +1.57rad
    printf("ARM:: pose(deg) L=[%.1f %.1f %.1f %.1f] R=[%.1f %.1f %.1f %.1f] | swing=%.1f deg scale=[%.2f %.2f %.2f %.2f] legsign=%.0f flt=%.2fHz\n",
           kArmSign[0][0] * kArmPoseDeg[0], kArmSign[0][1] * kArmPoseDeg[1],
           kArmSign[0][2] * kArmPoseDeg[2], kArmSign[0][3] * kArmPoseDeg[3],
           kArmSign[1][0] * kArmPoseDeg[0], kArmSign[1][1] * kArmPoseDeg[1],
           kArmSign[1][2] * kArmPoseDeg[2], kArmSign[1][3] * kArmPoseDeg[3],
           kArmSwingDeg, kArmSwingScale[0], kArmSwingScale[1], kArmSwingScale[2], kArmSwingScale[3],
           kArmSwingLegSign, kArmFltHz);
    // 摆臂驱动源: id_list[kArmSwingLegIdx] = %d (髋 pitch), 偏差满量程 %.1f deg, 波形低通 %.1f Hz
    printf("ARM:: swing src = joint %d (id_list[%d]), ref=%.1f deg, lpf=%.1fHz\n",
           id_list[kArmSwingLegIdx], kArmSwingLegIdx, kArmSwingRefDeg, kArmSwingFltHz);
}

void Gait_RL_Update_2(float dt) // 2ms
{
    static float timer[10];
    static float timer_rl[10];
    static float q_set_servo[14];
    eu_ang_scale = 1;
    omega_scale = 0.25;
    pos_scale = 1;
    vel_scale = 1;
    lin_vel = 1;
    ang_vel = 1;
    float t1, t2;
    timer[0] += dt;
    timer_rl[0] += dt;
    static int key_a_reg;
    static int stop_flag = 0;
#if 0
    if(key_a_reg==0&&ocu.key_a==1){
        if(stop_flag==1){
            stop_flag=0;
        }
        else
            stop_flag=1;
    }
    key_a_reg=ocu.key_a;
#endif
    vmc_all.rl_gait_time += dt;

    // ---- 按键动作手势状态机(A=摇头 B=双手舞蹈 X=左手握手 Y=双手抬手舞蹈) ----
    //   每 2ms 执行, 不依赖网络推理周期; A/B/X 按住生效, Y 是 30s 长编舞→单击自动播完整一轮
    //   短暂脉冲丢失由宽限续接相位
    static int gest_out = GEST_NONE; // 本帧实际生效的手势(含宽限续接), 供下方手臂/颈部输出用
    {
        static int ka_st = 0, kb_st = 0, kx_st = 0, ky_st = 0;
        static int ka_cnt = 0, kb_cnt = 0, kx_cnt = 0, ky_cnt = 0;
        // 先归一化(任何正值=按下)再去抖: 部分遥控按键上报值并非 1
        int ka = key_filter(ocu.key_a > 0, &ka_st, &ka_cnt);
        int kb = key_filter(ocu.key_b > 0, &kb_st, &kb_cnt);
        int kx = key_filter(ocu.key_x > 0, &kx_st, &kx_cnt);
        int ky = key_filter(ocu.key_y > 0, &ky_st, &ky_cnt);

        // 解锁条件: 手势键全部松开; 或正按着 X(按 X 进 RL 后继续按住可直接做动作)
        if ((!ka && !kb && !kx && !ky) || kx == 1)
            gesture_armed = 1;

        int gest_req = GEST_NONE;
        // Y 是 30s 长编舞: 单击就自动播完整一轮(不用一直按 30s), 再按一次/按 A/B/X 可打断
        static int ky_prev = 0;
        static int y_auto = 0;
        static float y_auto_t = 0.0f;
        if (kb == 1 || ka == 1 || kx == 1)
            y_auto = 0; // 其它手势优先级更高, 直接打断 Y 长编舞
        else if (ky == 1 && ky_prev == 0 && !y_auto && gesture_armed)
        {
            y_auto = 1;
            y_auto_t = 0.0f;
            printf("[GESTURE] Y auto-play start (%.1fs routine)\n", kArmsUpSeqTotal);
        }
        if (y_auto)
        {
            y_auto_t += dt;
            if (y_auto_t >= kArmsUpSeqTotal)
            {
                y_auto = 0; // 一轮跳完自动收手
                printf("[GESTURE] Y auto-play done\n");
            }
        }
        ky_prev = ky;

        if (gesture_armed) // 优先级 B>A>X>Y
        {
            if (kb == 1)
                gest_req = GEST_ARM_DANCE;   // B
            else if (ka == 1)
                gest_req = GEST_SHAKE_HEAD;  // A
            else if (kx == 1)
                gest_req = GEST_HANDSHAKE_L; // X
            else if (ky == 1 || y_auto)
                gest_req = GEST_ARMS_UP;     // Y: 按住 或 单击后自动播放整轮
        }
        if (gest_req != gesture_id)
        {
            // 同一手势短暂丢失(<kGestureGraceT)后恢复: 保留相位, 动作连贯不重新起势
            int same_resume = (gest_req != GEST_NONE && gesture_id == GEST_NONE &&
                               gest_req == gest_last_id && gest_gap_t < kGestureGraceT);
            gesture_id = gest_req;
            if (!same_resume && gest_req != GEST_NONE)
                gesture_t = 0.0f; // 切到新手势才重推相位; 回落 NONE 保留相位交给宽限
            if (gesture_id != GEST_NONE && !same_resume)
                printf("[GESTURE] start id=%d (1=shake-head 2=arm-dance 3=handshake-L 4=arms-up) raw(A=%d B=%d X=%d Y=%d)\n",
                       gesture_id, ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y);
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
        gest_out = gesture_id;
        if (gest_out == GEST_NONE && gest_last_id != GEST_NONE && gest_gap_t < kGestureGraceT &&
            gesture_armed)
            gest_out = gest_last_id;

        // 宽限空档内相位继续推进: 脉冲型按键不再使动作"走一下停一下"
        if (gest_out != GEST_NONE && gesture_id == GEST_NONE)
            gesture_t += dt;

        // 真正结束(宽限耗尽、输出回落)才打印 stop, 并清相位让下次从头起势
        static int gest_out_last = GEST_NONE;
        static float gest_run_t = 0.0f;
        if (gest_out != GEST_NONE)
            gest_run_t += dt;
        else if (gest_out_last != GEST_NONE)
        {
            printf("[GESTURE] stop  id=%d total=%.2fs\n", gest_out_last, gest_run_t);
            gest_run_t = 0.0f;
            gesture_t = 0.0f;
        }
        gest_out_last = gest_out;

        // 调参用模型热重载: 静止站立时同时按住 A+Y ≥0.3s → 从磁盘重新加载 policy.onnx
        //   行走中不允许: 重载会重置 session 与 LSTM 隐态, 突然重置会让腿失稳摔倒
        static float reload_hold = 0.0f;
        if (ka && ky && fabs(cmd_x) < 0.05f && fabs(cmd_y) < 0.05f && fabs(cmd_rate) < 0.05f)
            reload_hold += dt;
        else
            reload_hold = 0.0f;
        if (reload_hold > 0.3f)
        {
            reload_hold = 0.0f;
            printf("[GESTURE] hot reload by A+Y (robot standing) → Gait_RL_Active(1)\n");
            Gait_RL_Active(1); // 内部会 onnx.reset() + init() 重新读盘, 并清空手势状态
            return;            // 本帧不再输出
        }
    }


    // 真机 IMU att_rate 高频噪声大(静止时~0.5rad/s), 训练/sim 假设 omega 干净.
    // 在此(2ms/500Hz 调用)用传入 dt=0.002 计算 10Hz 一阶低通, 结果存 static 数组,
    // 供下方推理块(50Hz)内的 omega 读取——滤波采样率 500Hz, 保证滤波特性正确.
    DigitalLPF(vmc_all.att_rate[PITr], &att_rate_flt[PITr], 100.0f, dt);
    DigitalLPF(vmc_all.att_rate[ROLr], &att_rate_flt[ROLr], 100.0f, dt);
    DigitalLPF(vmc_all.att_rate[YAWr], &att_rate_flt[YAWr], 100.0f, dt);

    if (timer[0] > vmc_all.net_run_dt1 && rl_model_loaded)
    { //
        float cmd_x_temp = 0;
        float cmd_y_temp = 0;
        // vmc_all.rl_gait_time += timer[0];

        cmd_x_temp = LIMIT(vmc_all.tar_spd.x, -MAX_SPD_X * 0.5, MAX_SPD_X) + vmc_all.rl_commond_rl_rst[0] +
                     vmc_all.rl_commond_off[4] * vmc_all.rl_commond_off[0] * (vmc_all.gait_mode == G_RL);
        cmd_y_temp = LIMIT(-vmc_all.tar_spd.y, -MAX_SPD_Y, MAX_SPD_Y) +
                     vmc_all.rl_commond_off[4] * vmc_all.rl_commond_off[1] * (vmc_all.gait_mode == G_RL);
        // printf("cmd_x_temp=%f cmd_y_temp=%f\n",cmd_x_temp,cmd_y_temp);
        float cmd_rate_temp = 0;
        if (fabs(vmc_all.tar_spd.z) > 1)
        {
            cmd_rate_temp = -vmc_all.tar_spd.z / 57.3 * 1.5;
            robotwb.exp_att.yaw = robotwb.now_att.yaw;
        }
        else
        {
            // cmd_rate_temp = -dead(limitw(To_180_degrees(robotwb.exp_att.yaw - robotwb.now_att.yaw), -25, 25), 0.25) * 2 / 57.3;
            cmd_rate_temp = 0;
        }
        // printf("cmd_rate_temp=%f\n",cmd_rate_temp);
        cmd_rate_temp = LIMIT(cmd_rate_temp, -MAX_SPD_RAD / 57.3, MAX_SPD_RAD / 57.3);

        cmd_x = cmd_x * (1 - smooth_rc) + (std::fabs(cmd_x_temp) < dead_zone_rc ? 0.0 : cmd_x_temp) * smooth_rc;
        cmd_y = cmd_y * (1 - smooth_rc) + (std::fabs(cmd_y_temp) < dead_zone_rc ? 0.0 : cmd_y_temp) * smooth_rc;
        cmd_rate = cmd_rate * (1 - smooth_rc) + (std::fabs(cmd_rate_temp) < dead_zone_rc ? 0.0 : cmd_rate_temp) * smooth_rc;
        // if (vmc_all.rl_gait_sel == 2 || vmc_all.rl_spd_mask == 1) // stand
        // {
        //     cmd_x = cmd_y = cmd_rate = 0;
        // }

        phase += timer[0] / cycle_time;
        phase = fmod(phase, 1.0f);

#if 1
        if (abs(cmd_x) < 0.1 && abs(cmd_y) < 0.1 && abs(cmd_rate) < 0.1 && phase < 0.1)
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
        omega[0] = att_rate_flt[PITr] / 57.3;
        omega[1] = att_rate_flt[ROLr] / 57.3;
        omega[2] = att_rate_flt[YAWr] / 57.3;
        eu_ang[0] = (vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.3; // x roll
        eu_ang[1] = (vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.3; // y pit
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
#else // outter imu1
        // omega[0] = vmc_all.att_rate[PITr] / 57.3;
        // omega[1] = vmc_all.att_rate[ROLr] / 57.3;
        // omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        omega[0] = -att_rate_flt[PITr] / 57.3;
        omega[1] = -att_rate_flt[ROLr] / 57.3;
        omega[2] = att_rate_flt[YAWr] / 57.3;
        eu_ang[0] = -(vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.3; // x roll
        eu_ang[1] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.3; // y pit
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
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
        // printf("[RL][CMD] tar: x=%.3f y=%.3f yaw=%.3f | cmd: x=%.3f y=%.3f yaw=%.3f | tar_spd: x=%.3f y=%.3f z=%.3f | exp_yaw=%.1f now_yaw=%.1f\n",
        //         cmd_x_target, cmd_y_target, cmd_yaw_target,
        //         cmd_x, cmd_y, cmd_yaw,
        //         vmc_all.tar_spd.x, vmc_all.tar_spd.y, vmc_all.tar_spd.z,
        //         robotwb.exp_att.yaw, robotwb.now_att.yaw);
    }
#endif
        eulerToGravity(eu_ang, gvec);
        // gvec[0] += vmc_all.gvec_bias[0];
        // gvec[1] += vmc_all.gvec_bias[1];
        //printf("eu_ang: %.2f, %.2f, %.2f, gvec: %.2f,%.2f,%.2f\n", eu_ang[0], eu_ang[1], eu_ang[2], gvec[0], gvec[1], gvec[2]);
        // printf("cmd: %.2f, %.2f\n", cmd_x, cmd_rate);
        // printf("eu_ang: %.2f, %.2f, %.2f, omega: %.2f,%.2f,%.2f, gvec: %.2f,%.2f,%.2f\n", eu_ang[0], eu_ang[1], eu_ang[2], omega[0], omega[1], omega[2],gvec[0], gvec[1], gvec[2]);

        obs_now << 0,
            0,
            0,
            cmd_x * lin_vel,
            cmd_y * lin_vel,
            cmd_rate * ang_vel,
            omega[0] * ang_vel,
            omega[1] * ang_vel,
            omega[2] * ang_vel,
            gvec[0],
            gvec[1],
            gvec[2],
            (q_now[0] / 57.3 - vmc_all.default_action[id_list[0]]) * pos_scale,
            (q_now[1] / 57.3 - vmc_all.default_action[id_list[1]]) * pos_scale,
            (q_now[2] / 57.3 - vmc_all.default_action[id_list[2]]) * pos_scale,
            (q_now[3] / 57.3 - vmc_all.default_action[id_list[3]]) * pos_scale,
            (q_now[4] / 57.3 - vmc_all.default_action[id_list[4]]) * pos_scale,
            (q_now[5] / 57.3 - vmc_all.default_action[id_list[5]]) * pos_scale,
            (q_now[6] / 57.3 - vmc_all.default_action[id_list[6]]) * pos_scale,
            (q_now[7] / 57.3 - vmc_all.default_action[id_list[7]]) * pos_scale,
            (q_now[8] / 57.3 - vmc_all.default_action[id_list[8]]) * pos_scale,
            (q_now[9] / 57.3 - vmc_all.default_action[id_list[9]]) * pos_scale,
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

        // RNN policy consumes a single observation frame and carries hidden / cell state across steps.
        // The exported MJLab actor is an LSTM-based recurrent policy, so the deployment must
        // feed obs + est_h_in + act_h_in + est_c_in + act_c_in every control tick and then
        // update both state tensors.
        if (first_loaded_model)
        {
            est_h_in.setZero(rnn_hidden_size);
            act_h_in.setZero(rnn_hidden_size);
            est_h_out.setZero(rnn_hidden_size);
            act_h_out.setZero(rnn_hidden_size);
            est_c_in.setZero(rnn_hidden_size);
            act_c_in.setZero(rnn_hidden_size);
            est_c_out.setZero(rnn_hidden_size);
            act_c_out.setZero(rnn_hidden_size);
            first_loaded_model = 0;
        }

        if (use_lstm_policy)
        {
            onnxPtr->setInputShape(0, {1, obs_size});
            onnxPtr->setInputShape(1, {1, 1, rnn_hidden_size});
            onnxPtr->setInputShape(2, {1, 1, rnn_hidden_size});
            onnxPtr->setInputShape(3, {1, 1, rnn_hidden_size});
            onnxPtr->setInputShape(4, {1, 1, rnn_hidden_size});

            onnxPtr->inVec[0] = obs_now;
            onnxPtr->inVec[1] = est_h_in;
            onnxPtr->inVec[2] = act_h_in;
            onnxPtr->inVec[3] = est_c_in;
            onnxPtr->inVec[4] = act_c_in;
        }
        else
        {
            onnxPtr->setInputShape(0, {1, obs_size});
            onnxPtr->setInputShape(1, {1, 1, rnn_hidden_size});
            onnxPtr->setInputShape(2, {1, 1, rnn_hidden_size});

            onnxPtr->inVec[0] = obs_now;
            onnxPtr->inVec[1] = est_h_in;
            onnxPtr->inVec[2] = act_h_in;
        }

        onnxPtr->run();
        t2 = Get_T_Trig();
        timer[0] = 0;

        action_onnx = onnxPtr->outVec[0];
        est_h_out = onnxPtr->outVec[1];
        act_h_out = onnxPtr->outVec[2];
        est_h_in = est_h_out;
        act_h_in = act_h_out;

        if (use_lstm_policy)
        {
            est_c_out = onnxPtr->outVec[3];
            act_c_out = onnxPtr->outVec[4];
            est_c_in = est_c_out;
            act_c_in = act_c_out;
        }

        // gait_sel = (int)action_combined[act_size];

        for (int i = 0; i < 10; i++)
        {
            action_onnx[i] = LIMIT(action_onnx[i], -20, 20);
        }

        actionOld_onnx = action_onnx;

        // timer_rl[0] = 0;
        float cmd_temp[3];
        cmd_temp[0] = cmd_x;
        cmd_temp[1] = cmd_y;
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
#if 1
    // printf("vmc_all.rl_gait_time=%f timer[0]=%f\n", vmc_all.rl_gait_time, timer[0]);
    // printf("L:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[0]], leg_motor_all.q_now[id_list[1]], leg_motor_all.q_now[id_list[2]], leg_motor_all.q_now[id_list[3]], leg_motor_all.q_now[id_list[4]]);
    // printf("L_ankle:%.2f %.2f\n",q_convert[0][0]*57.3,q_convert[0][1]*57.3);
    // printf("R:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[5]], leg_motor_all.q_now[id_list[6]], leg_motor_all.q_now[id_list[7]], leg_motor_all.q_now[id_list[8]], leg_motor_all.q_now[id_list[9]]);
    // printf("r_ankle:%.2f %.2f\n",q_convert[1][0]*57.3,q_convert[1][1]*57.3);b
#endif
    // float dt_fix = 0.00136;
    actionFilt_onnx = (filt_omega * dt) * action_onnx + (1 - filt_omega * dt) * actionFilt_onnx;

    actionTmp_onnx = actionFilt_onnx;

#if 0 // disable!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
    for (int i = 0; i < 10; i++)
         actionTmp_onnx[i]=0;
#endif
    for (int i = 0; i < 10; i++)
    {
        actionFilt_out[i] = 1 * actionTmp_onnx[i] * vmc_all.action_scale * action_scale_gains[i] + vmc_all.default_action[id_list[i]];
        // actionFilt_out[i] = 1 * actionTmp_onnx[i] * vmc_all.action_scale  + vmc_all.default_action[id_list[i]];

    }

    for (int i = 0; i < 10; i++)
        leg_motor_all.q_set[id_list[i]] = actionFilt_out[i] * 57.3;

    // ========================================================================
    // 腰部(can0 ch5) / 脖子(can0 ch6) / 左臂(can2) / 右臂(can3) 输出接管 —— 简单固定姿态版
    //   RL 的 10 维动作只覆盖双腿, 上面这些通道不在观测/动作里; 不在此显式给指令的话,
    //   它们的 q_set 会一直停在进 RL 前的旧值上(带着 kp 硬拉一个过期目标)。
    //   本段每 2ms 执行, 不依赖网络推理周期。
    //     脖子: 随机体遥控转向一起转(跟随 ocu.rate_yaw_w), 中位 def_act6, 松旋钮自动回中
    //     腰部: 固定在 Gait_RL_Active 锁存的角度, 行走/转向都不动
    //     双臂: 自然下垂(kArmPoseDeg) + 摆臂(kArmSwingDeg × 腿部实测动作, 右臂镜像), 从实测位缓慢推到位
    // ========================================================================
    // ---- (1) 双臂输出: 左臂 can2 → q_set_servo[0..3], 右臂 can3 → q_set_servo[10..13] ----
    //   目标 = 基准下垂姿态(慢速低通到位) + 摆臂分量(跟随腿部实测动作, 左右臂反相)
    //   摆臂按 kArmSwingScale 联动加到通道 0(肩) + 通道 3(肘), 通道 1/2 只保基准姿态
    //   摆臂驱动 = 左腿髋关节实测角相对默认角的偏差, 归一化到 ±1 后再乘摆幅, 所以周期与腿一致
    //   摆臂分量不再过 0.8Hz 低通(会抹平步频), 只过 kArmSwingFltHz 滤噪声; 下游还有 3Hz 低通
    //   只处理通道 0-3(MINI_ARM_DOF), can2/can3 的通道 4 及以上不下发指令
    //   不做软件角度限幅, 行程由电机自身的限位/参数保证
    //   经 set_motor_t_tinker 再做一次 3Hz 低通后 → spi_tx.q_set[2/3][](can2/can3)
    static float arm_swing_sig = 0.0f; // 归一化到 ±1 的摆臂波形(与腿同频)
    const int arm_leg_idx = id_list[kArmSwingLegIdx];
    const float arm_leg_dev = leg_motor_all.q_now[arm_leg_idx] - vmc_all.default_action[arm_leg_idx] * 57.3f;
    DigitalLPF(LIMIT(arm_leg_dev / kArmSwingRefDeg, -1.0f, 1.0f), &arm_swing_sig, kArmSwingFltHz, dt);
    const float arm_swing = kArmSwingLegSign * kArmSwingDeg * arm_swing_sig;
    // 调参用降频打印(0.5s 一次): 看 leg_dev 波形是否跟上腿、幅度是否够(满量程 = kArmSwingRefDeg)
    static int arm_dbg_cnt = 0;
    if (++arm_dbg_cnt >= 250)
    {
        arm_dbg_cnt = 0;
        printf("ARM:: leg_dev(j%d)=%.1f deg sig=%.2f swing=%.1f deg ref=%.0f\n",
               arm_leg_idx, arm_leg_dev, arm_swing_sig, arm_swing, kArmSwingRefDeg);
    }
    //   手势期: 参与手势的手臂改成"下垂姿态 + 手势静态偏移 + 振荡", 此时不再叠加步态摆臂
    //          不参与手势的手臂(如 X 时的右臂)仍保持下垂 + 随腿摆臂
    //   手势结束: 回到 kArmFltHz(0.8Hz)慢慢收垂, 不跳变
    const int gest = gest_out;
    // Y 走三段式序列(B 保持连续复合波形): 先定位当前在第几段、段内已过多久
    const GestSeg *yseq = NULL;
    float yseq_t = 0.0f;
    int yseq_idx = -1;
    if (gest == GEST_ARMS_UP && kArmsUpSeqN > 0 && kArmsUpSeqTotal > 0.0f)
    {
        float cyc = fmodf(gesture_t, kArmsUpSeqTotal);
        if (cyc < 0.0f)
            cyc += kArmsUpSeqTotal;
        for (int i = 0; i < kArmsUpSeqN; i++)
        {
            if (cyc < kArmsUpSeq[i].dur)
            {
                yseq = &kArmsUpSeq[i];
                yseq_idx = i;
                yseq_t = cyc;
                break;
            }
            cyc -= kArmsUpSeq[i].dur;
        }
        if (yseq == NULL) // 浮点尾差兜底: 落在最后一段末尾
        {
            yseq = &kArmsUpSeq[kArmsUpSeqN - 1];
            yseq_idx = kArmsUpSeqN - 1;
            yseq_t = yseq->dur;
        }
    }
    // 段内包络(sin² 提升到 30% 下限): 首尾不归零→动作不断流, 幅度降下来掩盖 lift 跳变
    float yseq_env = 0.0f;
    if (yseq)
    {
        const float s2 = 0.5f - 0.5f * cosf(2.0f * 3.14159265f * yseq_t / yseq->dur);
        yseq_env = kArmsUpEnvMin + (1.0f - kArmsUpEnvMin) * s2;
    }
    for (int s = 0; s < 2; s++)
    {
        const bool arm_in_gest = (gest != GEST_NONE) && (kGestUseArm[gest][s] != 0);
        int base = (s == 0) ? MINI_ARM_L : MINI_ARM_R;
        for (int j = 0; j < MINI_ARM_DOF; j++)
        {
            int idx = base + j;
            if (!leg_motor_all.connect_motor_servo[idx])
                continue; // 电机不在位: 不下发指令
            const float lift_deg = yseq ? (yseq->lift[j] + (s == 1 ? yseq->lift_r[j] : 0.0f))
                                        : kGestLiftDeg[gest][j];
            const float pose_tar = kArmSign[s][j] *
                                   (kArmPoseDeg[j] + (arm_in_gest ? lift_deg : 0.0f));
            DigitalLPF(pose_tar, &arm_base_flt[idx],
                       arm_in_gest ? (yseq ? kArmsUpFltHz : kGestFltHz) : kArmFltHz, dt);
            float arm_tar = arm_base_flt[idx];
            if (arm_in_gest)
            {
                if (yseq) // Y 分段序列: 段内 sin² 包络让首尾归 0, 任意相位/频率都平滑
                {
                    const float DEG2RAD = 0.017453293f;
                    const float r_scale = (s == 1) ? yseq->osc_r_scale : 1.0f;
                    const float amp = yseq->osc[j] * r_scale;
                    const float h2 = yseq->harm2[j] * r_scale;
                    if (amp != 0.0f || h2 != 0.0f)
                    {
                        // 相位 = 基波 + 通道错相(画圈) + 右臂错相(左右交替)
                        const float wt = 2.0f * 3.14159265f * yseq->hz * yseq_t +
                                         yseq->phase[j] * DEG2RAD +
                                         (s == 1 ? yseq->arm_ph * DEG2RAD : 0.0f);
                        arm_tar += kGestOscSign[s][j] * yseq_env *
                                   (amp * sinf(wt) + h2 * sinf(2.0f * wt));
                    }
                }
                else
                {
                    const float osc_amp = kGestOscDeg[gest][j];
                    const float harm_amp = kGestHarm2Deg[gest][j];
                    if (osc_amp != 0.0f || harm_amp != 0.0f)
                    {
                        // 相位 = 基波 + 通道错相 + 右臂整臂错相; 幅度 = (基波 + 2 次谐波) × 慢速包络
                        const float DEG2RAD = 0.017453293f;
                        float w = 2.0f * 3.14159265f * kGestFreqHz[gest] * gesture_t +
                                  kGestPhaseDeg[gest][j] * DEG2RAD +
                                  (s == 1 ? kGestArmPhDeg[gest] * DEG2RAD : 0.0f);
                        float mod = 1.0f;
                        if (kGestModDepth[gest] != 0.0f)
                            mod = 1.0f + kGestModDepth[gest] *
                                            sinf(2.0f * 3.14159265f * kGestModHz[gest] * gesture_t);
                        arm_tar += kGestOscSign[s][j] * mod *
                                   (osc_amp * sinf(w) + harm_amp * sinf(2.0f * w));
                    }
                }
            }
            else if (kArmSwingScale[j] != 0.0f)
                arm_tar += kArmSwingSign[s][j] * arm_swing * kArmSwingScale[j]; // 通道0+3 联动, 左右臂反相
            // 软限位: 右臂镜像安装(min/max 互换并变号), 保证不超行程
            float arm_lo = kArmLimitDeg[j][0];
            float arm_hi = kArmLimitDeg[j][1];
            if (s == 1)
            {
                const float tmp = -arm_lo;
                arm_lo = -arm_hi;
                arm_hi = tmp;
            }
            arm_tar = LIMIT(arm_tar, arm_lo, arm_hi);
            leg_motor_all.q_set_servo[idx] = arm_tar;
        }
    }
    // 手势诊断打印(0.25s 一次): 直接看每通道最终目标值(deg), 用于核对方向/幅度
    //   如果按 B/X/Y 时只有 [GESTURE] start 而没有 GEST:: 行 → 手势没进入输出段
    //   如果连 [GESTURE] start 都没有 → 按键没被识别(看 start 行里的 raw A/B/X/Y)
    static int gest_dbg_cnt = 0;
    if (gest != GEST_NONE)
    {
        if (++gest_dbg_cnt >= 125)
        {
            gest_dbg_cnt = 0;
            printf("GEST:: id=%d seg=%d t=%.2f L=[%.1f %.1f %.1f %.1f] R=[%.1f %.1f %.1f %.1f]\n",
                   gest, yseq_idx, gesture_t,
                   leg_motor_all.q_set_servo[MINI_ARM_L + 0], leg_motor_all.q_set_servo[MINI_ARM_L + 1],
                   leg_motor_all.q_set_servo[MINI_ARM_L + 2], leg_motor_all.q_set_servo[MINI_ARM_L + 3],
                   leg_motor_all.q_set_servo[MINI_ARM_R + 0], leg_motor_all.q_set_servo[MINI_ARM_R + 1],
                   leg_motor_all.q_set_servo[MINI_ARM_R + 2], leg_motor_all.q_set_servo[MINI_ARM_R + 3]);
        }
    }
    else
        gest_dbg_cnt = 0;

    // ---- (2) 脖子(can0 ch6): 常态跟遥控转向; A 键时左右摇头 ----
    //   目标 = rl_gait.def_act6(rad→deg) + kNeckYawSign * 遥控偏航旋钮 × 增益 (+ 摇头振荡), 再一阶低通限速
    //   经 leg_motor_all.q_set[6] → spi_tx.q_set[0][6]; 需 imp_param.kp_q06/kd_q06 非 0 才跟得住
    if (leg_motor_all.connect_motor[MINI_CH_NECK])
    {
        float neck_tar = vmc_all.default_action[MINI_CH_NECK] * 57.3f +
                         kNeckYawSign * ocu.rate_yaw_w * kNeckYawGain;
        float neck_flt_hz = kNeckFltHz;
        if (gest == GEST_SHAKE_HEAD) // A 键: 摇头(在遥控转向基础上叠加, 旋钮回中时就是纯摇头)
        {
            neck_tar += kNeckShakeAmp * sinf(2.0f * 3.14159265f * kNeckShakeFreq * gesture_t);
            neck_flt_hz = kNeckShakeFltHz; // 摇头时用更快的低通, 否则 1.5Hz 摆幅被抹平
        }
        else if (yseq) // Y 舞蹈: 头部按分段编排左右摇(叠加在遥控转向之上)
        {
            neck_tar += yseq->head_lift +
                        yseq_env * yseq->head_osc *
                            sinf(2.0f * 3.14159265f * yseq->head_hz * yseq_t);
            neck_flt_hz = kArmsUpFltHz;
        }
        neck_tar = LIMIT(neck_tar, -50.0f, 50.0f); // head_yaw 行程 ±1.0rad(±57.3deg), 留余量
        DigitalLPF(neck_tar, &leg_motor_all.q_set[MINI_CH_NECK], neck_flt_hz, dt);
    }

    // ---- (3) 腰部(can0 ch5): 常态锁存不动; Y 舞蹈时按分段编排左右扭 ----
    //   目标 = 进 RL 时锁存角度 + 段内 lift/振荡(乘 sin² 包络), 增益来自 imp_param.kp_q05/kd_q05
    if (leg_motor_all.connect_motor[MINI_CH_WAIST])
    {
        float waist_tar = waist_hold_q;
        if (yseq)
            waist_tar += yseq->waist_lift +
                         yseq_env * yseq->waist_osc *
                             sinf(2.0f * 3.14159265f * yseq->waist_hz * yseq_t);
        waist_tar = LIMIT(waist_tar, -38.0f, 38.0f); // waist_yaw 行程 ±0.8rad(±45.8deg), 留余量
        DigitalLPF(waist_tar, &leg_motor_all.q_set[MINI_CH_WAIST],
                   yseq ? kArmsUpFltHz : kGestFltHz, dt);
    }
}

void Gait_RL_Update_1(float dt)
{
}
#endif