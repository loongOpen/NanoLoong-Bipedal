#include "base_struct.h"
#if ROBOT_LINGLOONG_RUNNING || ROBOT_LINGLOONG // YH lite onnx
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
#include "spi_node.h"
#include <fstream>
#include <sstream>
#include <chrono>
#include <ctime>
#include <iomanip>
#include <cstdio>
#include "joint_map.h"
 
Jnt::ankleClass ankle_lite_l(0); // 左+右
Jnt::ankleClass ankle_lite_r(1); // 左+右

#include "onnx.h"
#include <iomanip>

Onnx::onnxClass onnx;
Onnx::onnxClass *onnxPtr;

#define obs_size 56
#define hist_len 21
#define act_size 14
#define arm_size 14
#define hid_size 256

int frame_stack = hist_len;
int num_single_obs = obs_size;

vecNf(obs_size) obs1_onnx, obs_now;
vecNf(hist_len *obs_size) obs_all_onnx;
vecNf(act_size) action_onnx, actionOld_onnx, actionTmp_onnx, actionFilt_onnx, actionFilt_out;
vecNf(arm_size) arm_action;

vecNf(hid_size) h0, c0, est_h0, est_c0;

Eigen::VectorXf ankle_pos(4), ankle_vel(4), ankle_torque(4);

float smooth_rc = 1;
float dead_zone_rc = 0.01;

float cmd_x = 0.;
float cmd_y = 0.;
float cmd_rate = 0.;

float cmd_x_temp = 0.;
float cmd_y_temp = 0.;
float cmd_rate_temp = 0.;

float eu_ang_scale = 1;
float omega_scale = 0.25;
float pos_scale = 1.0;
float vel_scale = 0.05;
float lin_vel = 2.0;
float ang_vel = 0.25;

int rl_model_loaded = 0;
int first_loaded_model = 0;

float ankle_ref_left[2] = {0};
float ankle_ref_right[2] = {0};

float q_now[14] = {0};
float qd_now[14] = {0};

float tau[14] = {0};
float tau_calc[14] = {0};
float qd_exp[14] = {0};
float d_exp[14] = {0};
float delta_q[14] = {0};
// action_scale_gains: torque_max / kps 映射 (14 DOF: 12腿 + 腰yaw/pitch)
// 腰部 = (130/200) * 0.5 = 0.325, 与 Python sim2sim 对齐
float action_scale_gains[14] = {1.1786, 0.4286, 0.8667, 0.5357, 0.9, 0.9,
                                1.1786, 0.4286, 0.8667, 0.5357, 0.9, 0.9,
                                0.325, 0.325};
float phase = 0;
float gait_signal[2] = {0};
int stop_flag = 0;

// 实机 default_joint_angle (rad) - 按电机 ID 索引
// 左腿 0-5: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
// 右腿 6-11: hip_pitch, hip_roll, hip_yaw, knee, ankle_pitch, ankle_roll
// 腰部 16-17: yaw, pitch
float default_action[14] = {
    -0.23, 0.00, 0.00, 0.30, -0.14, 0.00,   // ID 0-5: 左腿
    -0.23, 0.00, 0.00, 0.30, -0.14, 0.00,   // ID 6-11: 右腿
     0.00, 0.00                              // ID 16-17: 腰部 yaw/pitch
};
 
int id_list[14] = {   
    0, 1, 2, 3, 4, 5, 
    10, 11, 12, 13, 14, 15,  // ← 右腿索引错误
    6, 7};  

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
    printf("RL_Modle_load_test Lingloong 14DOF\n");
    onnx.init("Model_LAB/Trot_2/policy.onnx", "lite14_onnx");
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

    vmc_all.att_measure_bias[PITr] = config_gait["vmc_param"]["att_bias_pit"].as<float>();
    vmc_all.att_measure_bias[ROLr] = config_gait["vmc_param"]["att_bias_rol"].as<float>();

    robotwb.arm_control_mode = ARM_JOINT_MODE; //------------dir control for joint
    robotwb.arm_control_sub_mode = ARM_SWING;

    if (rst != vmc_all.rl_mode_used && rst != 0)
    {
        printf("RL:loaded start=%d\n", rst);
        if (!first_loaded_model)
        {
            first_loaded_model = 1;
            action_onnx.setZero();
            action_onnx.setZero();
            actionOld_onnx.setZero();
            actionTmp_onnx.setZero();
            actionFilt_out.setZero();
            obs1_onnx.setZero();
            obs_all_onnx.setZero();
            arm_action.setZero();
        }

        int loaded = 0;
        switch (rst)
        {
        case 1:
            printf("Start initialization!\n");
            loaded = onnx.init("Model_LAB/Trot_2/policy.onnx", "lite14_onnx");
            onnxPtr = &onnx;
            printf("Initialization finished!");
            vmc_all.rl_model_type = 2;
            break; // tort
        }

        if (loaded)
        {
            rl_model_loaded = 1;
            vmc_all.rl_mode_used = rst + vmc_all.rl_model_type * 100;
            printf("RL:: Model policy=%d loaded good type=%d!\n", rst, vmc_all.rl_model_type);
        }
        else
        {
            vmc_all.rl_mode_used = 0;
            printf("RL:: Model loaded fail!\n");
            ocu.cmd_robot_state = 2;
            vmc_all.gait_mode = STAND_RC;
            Gait_Stand_Active(); //
            for (i = 0; i < 14; i++)
                leg_motor_all.q_set_servo[i] = move_joint_to_pos_all(leg_motor_all.q_set_servo[i], leg_motor_all.q_set_servo_init[i], 180, 0.005); // doghome
        }
    }
    else
    {
        printf("RL:: used estited Model policy loaded good!\n");
        vmc_all.rl_commond_rl_rst[0] = 0;
        vmc_all.net_run_dt = config_gait["rl_gait"]["net_run_dt"].as<float>();
        rl_model_loaded = 1;
    }

    vmc_all.rl_gait_time = 0;
}

void Gait_RL_Update_2(float dt) // 2ms
{
    static float timer_rl[10];
    static float q_set_servo[14];
    static int stop_start = 0;
    static float stop_delay = 0;
    float omega[3];
    float eu_ang[3];
    float gvec[3];
    int err_bldc = 0, temp_bldc = 0;
    float t1, t2;

    timer_rl[0] += dt;
    timer_rl[1] += dt;

    vmc_all.rl_gait_time += dt;

    omega[0] = -vmc_all.att_rate[PITr] / 57.3;
    omega[1] = -vmc_all.att_rate[ROLr] / 57.3;
    omega[2] = vmc_all.att_rate[YAWr] / 57.3;
    eu_ang[0] = -vmc_all.att[PITr] / 57.3;
    eu_ang[1] = -vmc_all.att[ROLr] / 57.3;
    eu_ang[2] = -vmc_all.att[YAWr] / 57.3;


#ifdef SIM
    static int cnt_imu_dbg = 0; 
  
    omega[1] =  vmc_all.att_rate[PITr] / 57.2958f*1;
    omega[0] =  -vmc_all.att_rate[ROLr] / 57.2958f*1;
    omega[2] =  vmc_all.att_rate[YAWr] / 57.2958f*1;

    eu_ang[1] = (vmc_all.att[PITr] + vmc_all.att_measure_bias[ROLr]) / 57.2958f*1;
    eu_ang[0] = -(vmc_all.att[ROLr] + vmc_all.att_measure_bias[PITr]) / 57.2958f*1;
    eu_ang[2] =  0.0f;

    if(cnt_imu_dbg++ % 500 == 0 && 1) {
        printf("\n========== IMU Debug LingLoong ==========dt=%f\n",dt);
        printf("use_usb_imu = %d\n", robotwb.use_usb_imu);
        printf("att(raw):   PIT=%8.3f  ROL=%8.3f\n", vmc_all.att[PITr], vmc_all.att[ROLr]);
        printf("omega:      %7.3f  %7.3f  %7.3f\n", omega[0], omega[1], omega[2]);
        printf("eu_ang:     %7.3f  %7.3f  %7.3f\n", eu_ang[0], eu_ang[1], eu_ang[2]);
        printf("===============================\n\n");

            // 降频打印调试信息 (每100次循环打印一次)

        printf("[RL] q_now: %.2f %.2f %.2f | %.2f %.2f %.2f\n",
                q_now[0], q_now[1], q_now[2], q_now[6], q_now[7], q_now[8]);
        printf("[RL] qd_now: %.2f %.2f %.2f | %.2f %.2f %.2f\n",
                qd_now[0], qd_now[1], qd_now[2], qd_now[6], qd_now[7], qd_now[8]);
        printf("[RL] tau: %.2f %.2f %.2f | %.2f %.2f %.2f\n",
                tau[0], tau[1], tau[2], tau[6], tau[7], tau[8]);
    }
#endif

    eulerToGravity(eu_ang, gvec);

    if (timer_rl[0] > vmc_all.net_run_dt && rl_model_loaded)
    { 

        float cmd_x_temp = 0;
        float cmd_y_temp = 0;

        cmd_x_temp = LIMIT(vmc_all.tar_spd.x, -0.5, 0.7);
        cmd_y_temp = LIMIT(-vmc_all.tar_spd.y, -0.2, 0.2);

        float cmd_rate_temp = 0;
        if (fabs(vmc_all.tar_spd.z) > 1)
        {
            cmd_rate_temp = vmc_all.tar_spd.z / 57.3 * 1.5;
            robotwb.exp_att.yaw = robotwb.now_att.yaw;
        }
        else
        {
            cmd_rate_temp = -dead(limitw(To_180_degrees(robotwb.exp_att.yaw - robotwb.now_att.yaw), -25, 25), 0.25) * 1.4 / 57.3;
        }
        cmd_rate_temp = LIMIT(cmd_rate_temp, -MAX_SPD_RAD / 57.3, MAX_SPD_RAD / 57.3);

        cmd_x = cmd_x * (1 - smooth_rc) + (std::fabs(cmd_x_temp) < dead_zone_rc ? 0.0 : cmd_x_temp) * smooth_rc;
        cmd_y = cmd_y * (1 - smooth_rc) + (std::fabs(cmd_y_temp) < dead_zone_rc ? 0.0 : cmd_y_temp) * smooth_rc;
        cmd_rate = cmd_rate * (1 - smooth_rc) + (std::fabs(cmd_rate_temp) < dead_zone_rc ? 0.0 : cmd_rate_temp) * smooth_rc;

        phase += timer_rl[0] / vmc_all.rl_gait_duty;
        phase = fmod(phase, 1.0f);

#if 1
        if (abs(cmd_x) < 0.1 && abs(cmd_y) < 0.1 && abs(cmd_rate) < 0.1)
        {
            if (stop_start == 0)
            {
                printf("stop_start==1\n");
                stop_start = 1;
                stop_delay = 0;
            }
        }
        else
        {
            stop_delay = 0;
            stop_start = 0;
        }

        if (stop_start == 1)
            stop_delay += timer_rl[0];

        if (stop_delay > 1.0 && stop_start == 1)
        {
            stop_start = 2;
            printf("stop_start==2\n");
        }

        if (stop_start == 2 && phase < 0.05)
        {
            printf("Stand trigger!!!\n");
            stop_start = 3;
        }

        if (stop_start == 3)
        {
            phase = 0;
            stop_flag = 1;
            cmd_x = 0;
            cmd_y = 0;
            cmd_rate = 0;
            vmc_all.rl_gait_time = 0;
        }
        else
        {
            stop_flag = 0;
        }
#endif

        gait_signal[0] = sin(3.1415926 * 2 * phase);
        gait_signal[1] = cos(3.1415926 * 2 * phase);
        vmc_all.gait_phase[0] = gait_signal[0];
        vmc_all.gait_phase[1] = gait_signal[1];
        
        for (int i = 0; i < 14; i++)
        {
            q_now[i] = leg_motor_all.q_now[id_list[i]];
            qd_now[i] = leg_motor_all.qd_now[id_list[i]];
            tau[i] = leg_motor_all.t_now[id_list[i]];
        }

    #ifndef SIM //ankle input
        float q_convert[2][2];
        float qd_convert[2][2];
        float tau_convert[2][2];

        ankle_pos << leg_motor_all.q_now[id_list[4]] / 57.3, leg_motor_all.q_now[id_list[5]] / 57.3,
            leg_motor_all.q_now[id_list[10]] / 57.3, leg_motor_all.q_now[id_list[11]] / 57.3;
        ankle_vel << leg_motor_all.qd_now[id_list[4]] / 57.3, leg_motor_all.qd_now[id_list[5]] / 57.3, 
        leg_motor_all.qd_now[id_list[10]] / 57.3, leg_motor_all.qd_now[id_list[11]] / 57.3;
        ankle_torque << leg_motor_all.t_now[id_list[4]], leg_motor_all.t_now[id_list[5]],
            leg_motor_all.t_now[id_list[10]], leg_motor_all.t_now[id_list[11]];

        JntMap::update(ankle_pos, ankle_vel, ankle_torque);

        q_now[4] = ankle_pos(0) * 57.3;
        q_now[5] = ankle_pos(1) * 57.3; // degreed
        q_now[10] = ankle_pos(2) * 57.3;
        q_now[11] = ankle_pos(3) * 57.3;
        qd_now[4] = ankle_vel(0) * 57.3;
        qd_now[5] = ankle_vel(1) * 57.3;
        qd_now[10] = ankle_vel(2) * 57.3;
        qd_now[11] = ankle_vel(3) * 57.3;
        tau[4] =  ankle_torque(0);
        tau[5] =  ankle_torque(1);
        tau[10] = ankle_torque(2);
        tau[11] = ankle_torque(3);
    #endif

        obs_now
            << 
            0,
            0,
            0,
            cmd_x * lin_vel * 1,
            cmd_y * lin_vel * 1,
            cmd_rate * ang_vel * 1,
            gait_signal[0],
            gait_signal[1],
            omega[0] * ang_vel * 1,
            omega[1] * ang_vel * 1,
            omega[2] * ang_vel * 1,
            gvec[0] * 1,
            gvec[1] * 1,
            gvec[2] * 1,
            (q_now[0] / 57.3 - default_action[0]) * pos_scale,
            (q_now[1] / 57.3 - default_action[1]) * pos_scale,
            (q_now[2] / 57.3 - default_action[2]) * pos_scale,
            (q_now[3] / 57.3 - default_action[3]) * pos_scale,
            (q_now[4] / 57.3 - default_action[4]) * pos_scale,
            (q_now[5] / 57.3 - default_action[5]) * pos_scale,
            (q_now[6] / 57.3 - default_action[6]) * pos_scale,
            (q_now[7] / 57.3 - default_action[7]) * pos_scale,
            (q_now[8] / 57.3 - default_action[8]) * pos_scale,
            (q_now[9] / 57.3 - default_action[9]) * pos_scale,
            (q_now[10] / 57.3 - default_action[10]) * pos_scale,
            (q_now[11] / 57.3 - default_action[11]) * pos_scale,
            (q_now[12] / 57.3 - default_action[12]) * pos_scale,
            (q_now[13] / 57.3 - default_action[13]) * pos_scale,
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
            (qd_now[10] / 57.3) * vel_scale,
            (qd_now[11] / 57.3) * vel_scale,
            (qd_now[12] / 57.3) * vel_scale,
            (qd_now[13] / 57.3) * vel_scale,
            action_onnx[0],
            action_onnx[1],
            action_onnx[2],
            action_onnx[3],
            action_onnx[4],
            action_onnx[5],
            action_onnx[6],
            action_onnx[7],
            action_onnx[8],
            action_onnx[9],
            action_onnx[10],
            action_onnx[11],
            action_onnx[12],
            action_onnx[13];
 
        for (int i = 0; i < obs_size; i++)
        {
            obs_now[i] = LIMIT(obs_now[i], -100, 100);
            // NaN 检测
            if (std::isnan(obs_now[i])) {
                static int nan_obs_cnt = 0;
                if (++nan_obs_cnt <= 5) {
                    printf("[RL][WARN] obs_now[%d] is NaN!\n", i);
                }
                obs_now[i] = 0.0f;
            }
        }

        obs_all_onnx.head(num_single_obs * (frame_stack - 1)) = obs_all_onnx.tail(num_single_obs * (frame_stack - 1));
        obs_all_onnx.tail(num_single_obs) = obs_now;

        onnxPtr->in = obs_all_onnx;
        onnxPtr->run();

        action_onnx = onnxPtr->out;

        for (int i = 0; i < 14; i++)
        {
            action_onnx[i] = LIMIT(action_onnx[i], -20, 20);
            // NaN 检测
            if (std::isnan(action_onnx[i])) {
                static int nan_act_cnt = 0;
                if (++nan_act_cnt <= 5) {
                    printf("[RL][WARN] action_onnx[%d] is NaN!\n", i);
                }
                action_onnx[i] = 0.0f;
            }
        }

        actionOld_onnx = action_onnx;

        timer_rl[0] = 0;
    }
    // 低通滤波: rl_flt=0.75 时 filt_omega=1.5→clamp=1.0 (无滤波, 与实机调参一致)
    float filt_omega = vmc_all.rl_flt * dt / 0.001f;
    filt_omega = LIMIT(filt_omega, 0.0f, 1.0f);
    actionFilt_onnx = filt_omega * action_onnx + (1.0f - filt_omega) * actionFilt_onnx;
 
    for (int i = 0; i < 14; i++)
    {
        actionFilt_out[i] = 1* vmc_all.action_scale *  actionFilt_onnx[i] * action_scale_gains[i] + default_action[i];
    }
   // 踝关节限位裁剪: 与 Python sim2sim 对齐
    actionFilt_out[4]  = LIMIT(actionFilt_out[4],  -0.8f, 0.8f);   // 左踝pitch
    actionFilt_out[5]  = LIMIT(actionFilt_out[5],  -0.4f, 0.4f);   // 左踝roll
    actionFilt_out[10] = LIMIT(actionFilt_out[10], -0.8f, 0.8f);   // 右踝pitch
    actionFilt_out[11] = LIMIT(actionFilt_out[11], -0.4f, 0.4f);   // 右踝roll

#ifndef SIM  // 踝关节处理  
    #if 0
        float gait_signal[2] = {0};

        gait_signal[0] = sin(3.1415926 * 0.2 * vmc_all.rl_gait_time / vmc_all.rl_gait_duty);
        gait_signal[1] = cos(3.1415926 * 0.2 * vmc_all.rl_gait_time / vmc_all.rl_gait_duty);

        ankle_ref_left[0] = sign(gait_signal[0]) * 0.5; // gait_signal[0] * 0.1 + 0.1;
        ankle_ref_left[1] = 0;
        ankle_ref_right[0] = sign(gait_signal[0]) * 0.5; // gait_signal[0] * 0.1 + 0.1;
        ankle_ref_right[1] = 0;

        // set_convert[0][0] = 0.3; // pitch
        // set_convert[0][1] = 0;
        // set_convert[1][0] = 0.3; // pitch
        // set_convert[1][1] = 0;
    #endif
    float torque_ankle[4] = {0};
    torque_ankle[0] = leg_motor_all.kp[id_list[4]] * (actionFilt_out[4] - q_now[4] / 57.3) - leg_motor_all.kd[id_list[4]] * qd_now[4] / 57.3;
    torque_ankle[1] = leg_motor_all.kp[id_list[5]] * (actionFilt_out[5] - q_now[5] / 57.3) - leg_motor_all.kd[id_list[5]] * qd_now[5] / 57.3;
    torque_ankle[2] = leg_motor_all.kp[id_list[10]] * (actionFilt_out[10] - q_now[10] / 57.3) - leg_motor_all.kd[id_list[10]] * qd_now[10] / 57.3;
    torque_ankle[3] = leg_motor_all.kp[id_list[11]] * (actionFilt_out[11] - q_now[11] / 57.3) - leg_motor_all.kd[id_list[11]] * qd_now[11] / 57.3;

    ankle_pos << q_now[4] / 57.3, q_now[5] / 57.3, q_now[10] / 57.3, q_now[11] / 57.3;
    ankle_vel << qd_now[4] / 57.3, qd_now[5] / 57.3, qd_now[10] / 57.3, qd_now[11] / 57.3;
    ankle_torque << torque_ankle[0], torque_ankle[1], torque_ankle[2], torque_ankle[3];

    // set_convert[0][0] = LIMIT(actionFilt_out[4], -0.8, 0.8); // pitch
    // set_convert[0][1] = LIMIT(actionFilt_out[5], -0.4, 0.4);
    // set_convert[1][0] = LIMIT(actionFilt_out[10], -0.8, 0.8); // pitch
    // set_convert[1][1] = LIMIT(actionFilt_out[11], -0.4, 0.4);
    actionTmp_onnx = actionFilt_out;
 
    JntMap::dwdate(ankle_pos, ankle_vel, ankle_torque);
    actionFilt_out[4] = ankle_pos(0);
    actionFilt_out[5] = ankle_pos(1);
    actionFilt_out[10] = ankle_pos(2);
    actionFilt_out[11] = ankle_pos(3);

    leg_motor_all.set_t[id_list[4]] = ankle_torque(0);
    leg_motor_all.set_t[id_list[5]] = ankle_torque(1);
    leg_motor_all.set_t[id_list[10]] = ankle_torque(2);
    leg_motor_all.set_t[id_list[11]] = ankle_torque(3);
#endif

    for (int i = 0; i < 14; i++)
        leg_motor_all.q_set[id_list[i]] = actionFilt_out[i] * 57.3;
}

void Gait_RL_Update_1(float dt)
{
}
#endif
