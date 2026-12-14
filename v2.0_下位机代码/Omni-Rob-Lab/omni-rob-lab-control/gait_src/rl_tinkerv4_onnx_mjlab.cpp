#include "base_struct.h"
#if ROBOT_TINKERV4_ONNX_MJLAB// YH taitan onnx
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
#include "global_config.h" // getExecutablePath，构造模型绝对路径

Onnx::onnxClass onnx;
Onnx::onnxClass *onnxPtr;

#define obs_size 44
#define hist_len 21
#define act_size 10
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
    float action_onnx_scale = 0.25;
#endif

int id_list[10] = {0, 1, 2, 3, 4, 10, 11, 12, 13, 14};
int rl_model_loaded = 0;
int first_loaded_model = 0;
static bool onnx_session_ready = false;
//tinker反膝
// float action_scale_gains[10] = {14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 16,
//                                 14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 16};
                                
// float action_scale_gains[10] = {14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 14.0 / 16,
//                                 14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 14.0 / 16};

float action_scale_gains[10] = {14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 10,
                                14.0 / 8, 17.0 / 16, 17.0 / 16, 17.0 / 16, 17.0 / 10};
float phase = 0;
float gait_signal[2] = {0};

float cycle_time = 0.6;
int gait_sel = 0;

// ============================================================================
// 头部舵机手势 (参考 V3 allobs 部署, V4 只有头部、无手部):
//   通道: q_set_servo[0]=头部俯仰(pitch ±20°) q_set_servo[1]=头部偏航(yaw ±45°)
//   X=摇头拒绝(左右摆+二倍频颤动)  Y=舞蹈摆头(半速扫头+整频卡拍点头)
//   常态=偏航跟随遥控旋钮、俯仰回中; 按住生效, 松开平滑恢复常态
//   注意: 不能用 ocu.key_*_reg 做边沿检测(主循环 gait_switch 先同步 reg, 边沿恒不成立),
//         故在此用文件级静态变量自行做电平去抖; gait_switch case 18 的 B/X 切换已对 V4 屏蔽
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
static const float kHeadShakePitAmp = 8.0f;  // 摇头叠加俯仰幅度(deg): 二倍频小幅颤动, 避免单调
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
    printf("RL_Modle_load_test TinkerV4\n");
    if (!onnx_session_ready)
    {
        onnx_session_ready = onnx.init("Model_LAB/Trot_2/policy.onnx", "tinker_lingzu");
        if (onnx_session_ready)
        {
            // Complete ONNX Runtime's lazy graph/kernel initialization before
            // the real-time RL control loop is enabled.
            onnx.run();
            printf("RL:: ONNX session preloaded and warmed up\n");
        }
    }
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

        // 打印模型文件修改日期（用可执行文件目录构造绝对路径，避免依赖工作目录）
        std::string model_abs_path = getExecutablePath() + "Model_LAB/Trot_2/policy.onnx";
        struct stat file_stat;
        const char *model_path = model_abs_path.c_str();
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

        // Keep the session loaded by RL_Modle_load_test(). Rebuilding it here
        // blocks the real-time control thread. Only reset policy buffers.
        action_onnx.setZero();
        actionOld_onnx.setZero();
        actionTmp_onnx.setZero();
        actionFilt_onnx.setZero();
        actionFilt_out.setZero();
        obs1_onnx.setZero();
        obs_all_onnx.setZero();
        action_combined.setZero();

        printf("action scales:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
               action_scale_gains[0], action_scale_gains[1], action_scale_gains[2], action_scale_gains[3],
               action_scale_gains[4], action_scale_gains[5], action_scale_gains[6], action_scale_gains[7],
               action_scale_gains[8], action_scale_gains[9]);

        int loaded = 0;
        switch (rst)
        {
        case 1:
            printf("1:Start Trot initialization!\n");
            loaded = onnx_session_ready ? 1 : onnx.init(model_abs_path, "tinker_lingzu");
            onnx_session_ready = (loaded != 0);
            onnxPtr = &onnx;
            printf("Initialization finished!\n");
            vmc_all.rl_model_type = 2;
            vmc_all.rl_gait_sel = 1;
            break; // tort
        }

        if (loaded)
        {
            rl_model_loaded = 1;
            first_loaded_model = 1;
            vmc_all.rl_mode_used = rst + vmc_all.rl_model_type * 100;
            printf("RL:: Model policy=%d ready, preloaded session reused, type=%d!\n", rst, vmc_all.rl_model_type);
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
    if (timer[0] > vmc_all.net_run_dt && rl_model_loaded)
    { //
        float cmd_x_temp = 0;
        float cmd_y_temp = 0;
        // vmc_all.rl_gait_time += timer[0];

        cmd_x_temp = LIMIT(vmc_all.tar_spd.x, -MAX_SPD_X , MAX_SPD_X) + vmc_all.rl_commond_rl_rst[0] +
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
            cmd_rate_temp = 0;
            // robotwb.exp_att.yaw = robotwb.now_att.yaw; 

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
#if 0   // imu =1     
        omega[0] = -vmc_all.att_rate[ROLr] / 57.3;
        omega[1] = vmc_all.att_rate[PITr] / 57.3;
        omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = -vmc_all.att[ROLr] / 57.3;
        eu_ang[1] = vmc_all.att[PITr] / 57.3;
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
#elif 1 // outter imu=1  weixue
        omega[0] = -vmc_all.att_rate[ROLr] / 57.3;
        omega[1] = vmc_all.att_rate[PITr] / 57.3;
        omega[2] = vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = -vmc_all.att[ROLr] / 57.3;
        eu_ang[1] = vmc_all.att[PITr] / 57.3;
        eu_ang[2] = -vmc_all.att[YAWr] / 57.3;
#else // outter imu=3   yuanji
        omega[0] = vmc_all.att_rate[PITr] / 57.3;
        omega[1] = -vmc_all.att_rate[ROLr] / 57.3;
        omega[2] = -vmc_all.att_rate[YAWr] / 57.3;
        eu_ang[0] = (vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.3; // x roll
        eu_ang[1] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.3; // y pit
        eu_ang[2] = vmc_all.att[YAWr] / 57.3;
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
        // printf("eu_ang: %.2f, %.2f, %.2f, gvec: %.2f,%.2f,%.2f\n", eu_ang[0], eu_ang[1], eu_ang[2], gvec[0], gvec[1], gvec[2]);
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
            gait_signal[1]; // 布局: 3保留+3指令+3omega+3gvec+10q+10dq+10action+2相位=44项, 分号必须在末项之后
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
#if 0
    printf("vmc_all.rl_gait_time=%f timer[0]=%f\n", vmc_all.rl_gait_time, timer[0]);
    printf("L:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[0]], leg_motor_all.q_now[id_list[1]], leg_motor_all.q_now[id_list[2]], leg_motor_all.q_now[id_list[3]], leg_motor_all.q_now[id_list[4]]);
    // printf("L_ankle:%.2f %.2f\n",q_convert[0][0]*57.3,q_convert[0][1]*57.3);
    printf("R:%0.1f %0.1f %0.1f %0.1f %0.1f\n", leg_motor_all.q_now[id_list[5]], leg_motor_all.q_now[id_list[6]], leg_motor_all.q_now[id_list[7]], leg_motor_all.q_now[id_list[8]], leg_motor_all.q_now[id_list[9]]);
    // printf("r_ankle:%.2f %.2f\n",q_convert[1][0]*57.3,q_convert[1][1]*57.3);b
#endif
    float filt_omega = 100;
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