#include "base_struct.h"

#if ROBOT_TINKERV3_ONNX_MJLAB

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
#include <cstring>
#include <iostream>
#define USE_DOUBLE_PHASE 1
Onnx::onnxClass onnx_isaac[4];
Onnx::onnxClass *onnxIsaacPtr[4];

// ============================================================================
// 与 Python tinker_config.py 严格对齐的维度与参数
// ============================================================================
static constexpr int kIsaacJointNum = 12;
#if USE_DOUBLE_PHASE
static constexpr int kIsaacSingleObsDim = 47;   // 3+3+3+12+12+12+2(gait_sin) for doub;e phase
#else
static constexpr int kIsaacSingleObsDim = 46;   // 3+3+3+12+12+12+1(gait_sin) for single phase
#endif
static constexpr int kIsaacFrameStack = 10;       // matches mjlab history_length
static constexpr int kIsaacObsDim = kIsaacSingleObsDim * kIsaacFrameStack;

vecNf(kIsaacSingleObsDim) obs_isaac_now;
vecNf(kIsaacObsDim) obs_isaac_all,obs_isaac_all_temp;

vecNf(kIsaacJointNum) action_isaac;
vecNf(kIsaacJointNum) action_isaac_old;
vecNf(kIsaacJointNum) action_isaac_filt;
vecNf(kIsaacJointNum) action_isaac_tmp;
vecNf(kIsaacJointNum) action_isaac_out;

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

// 默认关节角度（与 tinker_config.py init_state.default_joint_angles 对齐）
// 顺序: J_L0 J_L1 J_L2 J_L3 J_L4 J_L5_ankel J_R0 J_R1 J_R2 J_R3 J_R4 J_R5_ankel
static float isaac_default_dof_pos[kIsaacJointNum] = {
    0.0f,  0.0f,  0.48f,  0.95f,  0.48f,  0.0f,
    0.0f,  0.0f, -0.48f, -0.95f, -0.48f, 0.0f,
};

// 电机 ID 映射（顺序必须与 default_joint_angles 一致）
static int id_list_isaac[kIsaacJointNum] = {
    0, 1, 2, 3, 4, 5,        // 左臂 can0 通道 0-5
    10, 11, 12, 13, 14, 15,  // 右臂 can1 通道 10-15
};

// 调试开关: 0=关闭, 1=仅前N步, 2=持续打印关键量
static int debug_level = 1;
static int debug_counter = 0;
static constexpr int debug_max = 50;

// ============================================================================
// 工具函数
// ============================================================================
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
    printf("[ONNX] Loading Isaac-aligned TinkerV3 policy...\n");
    // ONNX 输入 [1, 470] (47 dim × 10 frames, term-major), 输出 [1, 12]
    onnx_isaac[1].init("Model_LAB/Trot_2/policy.onnx", "tinkerv3_mjlab_onnx");
    printf("[ONNX] Load OK. obs_dim=%d action_scale=%f kIsaacSingleObsDim=%d\n", kIsaacObsDim, action_scale,kIsaacSingleObsDim);
}

// ============================================================================
// 激活函数
// ============================================================================
void Gait_RL_Active(char rst)
{
    printf("[RL] Activate TinkerV3 Mjlab-style ONNX!\n");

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
    action_isaac.setZero();
    action_isaac_old.setZero();
    action_isaac_filt.setZero();
    action_isaac_tmp.setZero();
    action_isaac_out.setZero();
    obs_isaac_now.setZero();
    obs_isaac_all.setZero();

    isaac_first_loaded = 1;
    debug_counter = 0;
    gait_phase = 0.0f;  // reset gait phase on activation

    int loaded = 0;
    switch (rst)
    {
        case 1:
            printf("[RL] Start TinkerV3 Mjlab-style  policy init!\n");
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
    float cmd_x_target = LIMIT_MJ(vmc_all.tar_spd.x, -0.2f, 0.6f);
    // Python: command[1] = np.clip(cmd_y, -0.15, 0.15)
    // 注意: 如果 y 方向遥控器与训练坐标系相反，这里需要负号
    float cmd_y_target = LIMIT_MJ(-vmc_all.tar_spd.y, -0.2f, 0.2f);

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
    float cmd_mag = sqrtf(cmd_x * cmd_x + cmd_y * cmd_y + cmd_yaw * cmd_yaw);
    // ========================================================================
    // 2. 读取关节状态（q, qd）
    // ========================================================================
    float q_now[kIsaacJointNum];
    float qd_now[kIsaacJointNum];
    for (int i = 0; i < kIsaacJointNum; i++)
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
            // 4. 构建单步观测 obs_isaac_now[0:47]
            // ========================================================================
            // 与 Python build_one_step_obs 严格对齐:
            //   obs[0:3]   = base_ang_vel * obs_scale_ang_vel
            //   obs[3:6]   = projected_gravity
            //   obs[6:9]   = commands * [lin_vel, lin_vel, ang_vel]
            //   obs[9:21]  = (q - default) * obs_scale_dof_pos
            //   obs[21:33] = dq * obs_scale_dof_vel
            //   obs[33:45] = last_action
            //   obs[45]    = sin(2π * phase) if moving else 0
            // ========================================================================
            obs_isaac_now.setZero();

            obs_isaac_now[0] = omega[0] * obs_scale_ang_vel;
            obs_isaac_now[1] = omega[1] * obs_scale_ang_vel;
            obs_isaac_now[2] = omega[2] * obs_scale_ang_vel;

            obs_isaac_now[3] = gvec[0];
            obs_isaac_now[4] = gvec[1];
            obs_isaac_now[5] = gvec[2];

            obs_isaac_now[6] = cmd_x;    // command scale = 1.0 (matches mjlab)
            obs_isaac_now[7] = cmd_y;
            obs_isaac_now[8] = cmd_yaw;

            for (int i = 0; i < kIsaacJointNum; i++)
                obs_isaac_now[9 + i] = (q_now[i] - isaac_default_dof_pos[i]) * obs_scale_dof_pos;

            for (int i = 0; i < kIsaacJointNum; i++)
                obs_isaac_now[21 + i] = qd_now[i] * obs_scale_dof_vel;

            for (int i = 0; i < kIsaacJointNum; i++)
                obs_isaac_now[33 + i] = action_isaac[i];

            // gait phase: advance only when moving (matches mjlab gait_phase_signal)
            // Uses smoothed cmd magnitude with vx,vy only (no dyaw).

            if (cmd_mag > command_threshold) {
                gait_phase += gait_freq * timer;
            }
            
            gait_phase = fmodf(gait_phase, 1.0f);
            obs_isaac_now[45] = sinf(2.0f * 3.14159265f * gait_phase);//*(cmd_mag > command_threshold);
            #if USE_DOUBLE_PHASE
                obs_isaac_now[46] = cosf(2.0f * 3.14159265f * gait_phase);//*(cmd_mag > command_threshold);
            #endif
           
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
            for (int f = 0; f < kIsaacFrameStack - 1; ++f) {
                obs_isaac_all.segment(f * kIsaacSingleObsDim, kIsaacSingleObsDim) =
                    obs_isaac_all.segment((f + 1) * kIsaacSingleObsDim, kIsaacSingleObsDim);
            }
            // Insert newest frame at the end (index N-1).
            obs_isaac_all.segment((kIsaacFrameStack - 1) * kIsaacSingleObsDim, kIsaacSingleObsDim) = obs_isaac_now;

            // clip observations: np.clip(obs, -clip_obs, clip_obs)
            for (int i = 0; i < kIsaacObsDim; i++)
                obs_isaac_all[i] = LIMIT_MJ(obs_isaac_all[i], -clip_obs, clip_obs);

            // Rearrange from frame-major to term-major ordering.
            // Frame-major: [frame_0(47d), frame_1(47d), ..., frame_9(47d)]
            // Term-major:  [term_0(3x10), term_1(3x10), ..., term_6(1x10)]
            {
                static const int term_starts[] = {0, 3, 6, 9, 21, 33, 45};
                #if USE_DOUBLE_PHASE
                    static const int term_sizes[]  = {3, 3, 3, 12, 12, 12, 2};
                #else
                    static const int term_sizes[]  = {3, 3, 3, 12, 12, 12, 1};
                #endif
                static constexpr int n_terms = 7;

                vecNf(kIsaacObsDim) tmp;
                int out_offset = 0;
                for (int t = 0; t < n_terms; ++t) {
                    int ts = term_starts[t];
                    int td = term_sizes[t];
                    for (int f = 0; f < kIsaacFrameStack; ++f) {
                        for (int d = 0; d < td; ++d) {
                            tmp[out_offset++] = obs_isaac_all[f * kIsaacSingleObsDim + ts + d];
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
            action_isaac = onnxIsaacPtr[vmc_all.rl_gait_sel]->out;
            action_isaac_old = action_isaac;

            for (int i = 0; i < kIsaacJointNum; i++)
                action_isaac[i] = LIMIT_MJ(action_isaac[i], -clip_action, clip_action);

            // ========================================================================
            // 7. 调试打印（帮助 sim2real 诊断）
            // ========================================================================
            if ((debug_level > 0 && debug_counter < debug_max)||0)
            {
                printf("[DEBUG %d] ==============================\n", debug_counter);
                printf("  cmd_target(x,y,yaw): %.3f %.3f %.3f\n", cmd_x_target, cmd_y_target, cmd_yaw_target);
                printf("  cmd_smooth(x,y,yaw): %.3f %.3f %.3f\n", cmd_x, cmd_y, cmd_yaw);
                printf("  omega(body): %.3f %.3f %.3f\n", omega[0], omega[1], omega[2]);
                printf("  gvec(body):  %.3f %.3f %.3f (expect ~[0,0,-1] when flat)\n", gvec[0], gvec[1], gvec[2]);
                printf("  obs_now[0:6]: %.3f %.3f %.3f | %.3f %.3f %.3f\n",
                       obs_isaac_now[0], obs_isaac_now[1], obs_isaac_now[2],
                       obs_isaac_now[3], obs_isaac_now[4], obs_isaac_now[5]);
                printf("  obs_now[6:9]: %.3f %.3f %.3f\n", obs_isaac_now[6], obs_isaac_now[7], obs_isaac_now[8]);
                printf("  action: %.3f %.3f %.3f %.3f %.3f %.3f | %.3f %.3f %.3f %.3f %.3f %.3f\n",
                       action_isaac[0], action_isaac[1], action_isaac[2],
                       action_isaac[3], action_isaac[4], action_isaac[5],
                       action_isaac[6], action_isaac[7], action_isaac[8],
                       action_isaac[9], action_isaac[10], action_isaac[11]);
                debug_counter++;
            }
            timer=0;
    }

    // ========================================================================
    // 8. 动作滤波（C++ 特有，Python sim2sim 无此滤波）
    // ========================================================================
    float filt_omega = vmc_all.rl_flt * dt / 0.001f;
    filt_omega = LIMIT_MJ(filt_omega, 0.0f, 1.0f);
    action_isaac_filt = filt_omega * action_isaac + (1.0f - filt_omega) * action_isaac_filt;
    //action_isaac_filt = action_isaac;
    for (int i = 0; i < kIsaacJointNum; i++)
        action_isaac_filt[i] = LIMIT_MJ(action_isaac_filt[i], -4.0f, 4.0f);

    action_isaac_tmp = action_isaac_filt;

    // ========================================================================
    // 9. 目标关节角 = default + action * action_scale
    // ========================================================================
    for (int i = 0; i < kIsaacJointNum; i++)
        action_isaac_out[i] = isaac_default_dof_pos[i] + action_isaac_tmp[i] * action_scale;

    for (int i = 0; i < kIsaacJointNum; i++)
        leg_motor_all.q_set[id_list_isaac[i]] = action_isaac_out[i] * 57.2958f;
}

void Gait_RL_Update_2(float dt)
{
}

#endif
