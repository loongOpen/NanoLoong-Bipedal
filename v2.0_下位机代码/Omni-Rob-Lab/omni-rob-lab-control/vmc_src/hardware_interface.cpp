#include "locomotion_header.h"
#include "can.h"
#include "gait_math.h"
#include "spi_node.h"

_LEG_MOTOR_ALL leg_motor_all, arm_motor_all;
char reset_err_flag = 0;
void reset_current_cmd(char id) // 清除电流
{
    for (int i = 0; i < MAX_MEM_CHANNLE; i++)
    {
        leg_motor_all.set_t[i] = 0;
        arm_motor_all.set_t[i] = 0;
    }
}

void CAN_motor_init(void)
{
    char i;

    for (i = 0; i < 4; i++)
    {
        reset_current_cmd(i);
    }

    leg_motor_all.motor_en = arm_motor_all.servo_en = 0;
}

void subscribe_imu_to_webot(robotTypeDef *rob, float dt)
{

    robotwb.IMU_now.pitch = robotwb.IMU_now_o.pitch;
    robotwb.IMU_now.roll = robotwb.IMU_now_o.roll;
    robotwb.IMU_now.yaw = robotwb.IMU_now_o.yaw;
    robotwb.IMU_dot.pitch = robotwb.IMU_dot_o.pitch;
    robotwb.IMU_dot.roll = robotwb.IMU_dot_o.roll;
    robotwb.IMU_dot.yaw = robotwb.IMU_dot_o.yaw;

    vmc_all.att[PITr] = robotwb.IMU_now.pitch;
    vmc_all.att[ROLr] = robotwb.IMU_now.roll;
    vmc_all.att[YAWr] = robotwb.IMU_now.yaw;
    vmc_all.att_rate[PITr] = robotwb.IMU_dot.pitch;
    vmc_all.att_rate[ROLr] = robotwb.IMU_dot.roll;
    vmc_all.att_rate[YAWr] = robotwb.IMU_dot.yaw;

    static float att_rt_use[3] = {0};
    DigitalLPF(vmc_all.att[PITr], &att_rt_use[PITr], 0, dt);
    DigitalLPF(vmc_all.att[ROLr], &att_rt_use[ROLr], 0, dt);
    DigitalLPF(vmc_all.att[YAWr], &att_rt_use[YAWr], 0, dt);

    vmc_all.Rnn_b[0][0] = cosd(-att_rt_use[PITr]) * cosd(-att_rt_use[YAWr]);
    vmc_all.Rnn_b[1][0] = -cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[YAWr]) + sind(-att_rt_use[PITr]) * sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]);
    vmc_all.Rnn_b[2][0] = sind(-att_rt_use[ROLr]) * sind(-att_rt_use[YAWr]) + cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * cosd(-att_rt_use[YAWr]);

    vmc_all.Rnn_b[0][1] = cosd(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);
    vmc_all.Rnn_b[1][1] = cosd(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]) + sind(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);
    vmc_all.Rnn_b[2][1] = -sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]) + cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);

    vmc_all.Rnn_b[0][2] = -sind(-att_rt_use[PITr]);
    vmc_all.Rnn_b[1][2] = sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[PITr]);
    vmc_all.Rnn_b[2][2] = cosd(-att_rt_use[ROLr]) * cosd(-att_rt_use[PITr]);

    mat_trans(vmc_all.Rnn_b, vmc_all.Rb_nn);

    att_rt_use[YAWr] = 0;
    vmc_all.Rn_b[0][0] = cosd(-att_rt_use[PITr]) * cosd(-att_rt_use[YAWr]);
    vmc_all.Rn_b[1][0] = -cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[YAWr]) + sind(-att_rt_use[PITr]) * sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]);
    vmc_all.Rn_b[2][0] = sind(-att_rt_use[ROLr]) * sind(-att_rt_use[YAWr]) + cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * cosd(-att_rt_use[YAWr]);

    vmc_all.Rn_b[0][1] = cosd(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);
    vmc_all.Rn_b[1][1] = cosd(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]) + sind(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);
    vmc_all.Rn_b[2][1] = -sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[YAWr]) + cosd(-att_rt_use[ROLr]) * sind(-att_rt_use[PITr]) * sind(-att_rt_use[YAWr]);

    vmc_all.Rn_b[0][2] = -sind(-att_rt_use[PITr]);
    vmc_all.Rn_b[1][2] = sind(-att_rt_use[ROLr]) * cosd(-att_rt_use[PITr]);
    vmc_all.Rn_b[2][2] = cosd(-att_rt_use[ROLr]) * cosd(-att_rt_use[PITr]);

    mat_trans(vmc_all.Rn_b, vmc_all.Rb_n);
    // convert acc
    Vect3 body_acc, world_acc;
    body_acc.x = vmc_all.acc_b.x = spi_rx.acc_b[1] * 9.81;
    body_acc.y = vmc_all.acc_b.y = spi_rx.acc_b[0] * 9.81;
    body_acc.z = vmc_all.acc_b.z = spi_rx.acc_b[2] * 9.81;

    converV_b_to_nw(body_acc, &world_acc);

    vmc_all.acc_n.x = world_acc.x;
    vmc_all.acc_n.y = world_acc.y;
    vmc_all.acc_n.z = world_acc.z - 9.81;

    att_rt_use[PITr] = 0;
    att_rt_use[ROLr] = 0;
    att_rt_use[YAWr] = 0;  

    vmc_all.acc_nn.x = spi_rx.acc_n[0] * cosd(att_rt_use[YAWr]) - (-spi_rx.acc_n[1]) * sind(att_rt_use[YAWr]);
    vmc_all.acc_nn.y = spi_rx.acc_n[0] * sind(att_rt_use[YAWr]) + (-spi_rx.acc_n[1]) * cosd(att_rt_use[YAWr]);
    vmc_all.acc_nn.z = spi_rx.acc_n[2];

    if (!spi_rx.imu_mems_connect && 1) // fix acc-n use feedback from IMU onboard
    {
        vmc_all.acc_n = vmc_all.acc_nn;
    }
    // printf("body  acc=%f %f %f\n",vmc_all.acc_b.x,vmc_all.acc_b.y,vmc_all.acc_b.z);
    // printf("world acc=%f %f %f\n",vmc_all.acc_n.x,vmc_all.acc_n.y,vmc_all.acc_n.z);

    robotwb.now_att = robotwb.IMU_now;
    robotwb.now_rate = robotwb.IMU_dot;
}

void readAllMotorPos(robotTypeDef *rob, float dt)//channle mapping rx
{
    //----------------ARM
    rob->arm_q[0][0] = leg_motor_all.q_servo[0] / 57.3; // conver to rad
    rob->arm_q[0][1] = leg_motor_all.q_servo[1] / 57.3;
    rob->arm_q[0][2] = leg_motor_all.q_servo[2] / 57.3; // doghome
    rob->arm_q[0][3] = leg_motor_all.q_servo[3] / 57.3;
    rob->arm_q[0][4] = leg_motor_all.q_servo[4] / 57.3;
    rob->arm_q[0][5] = leg_motor_all.q_servo[5] / 57.3;
    rob->arm_q[0][6] = leg_motor_all.q_servo[6] / 57.3;

    rob->arm_dq[0][0] = leg_motor_all.qd_servo[0] / 57.3;
    rob->arm_dq[0][1] = leg_motor_all.qd_servo[1] / 57.3;
    rob->arm_dq[0][2] = leg_motor_all.qd_servo[2] / 57.3;
    rob->arm_dq[0][3] = leg_motor_all.qd_servo[3] / 57.3;
    rob->arm_dq[0][4] = leg_motor_all.qd_servo[4] / 57.3;
    rob->arm_dq[0][5] = leg_motor_all.qd_servo[5] / 57.3;
    rob->arm_dq[0][6] = leg_motor_all.qd_servo[6] / 57.3;

    rob->arm_t[0][0] = leg_motor_all.t_servo[0];
    rob->arm_t[0][1] = leg_motor_all.t_servo[1];
    rob->arm_t[0][2] = leg_motor_all.t_servo[2];
    rob->arm_t[0][3] = leg_motor_all.t_servo[3];
    rob->arm_t[0][4] = leg_motor_all.t_servo[4];
    rob->arm_t[0][5] = leg_motor_all.t_servo[5];
    rob->arm_t[0][6] = leg_motor_all.t_servo[6];

    // 012 arm   345arm
    rob->arm_q[1][0] = leg_motor_all.q_servo[10] / 57.3; // conver to rad
    rob->arm_q[1][1] = leg_motor_all.q_servo[11] / 57.3;
    rob->arm_q[1][2] = leg_motor_all.q_servo[12] / 57.3; // doghome
    rob->arm_q[1][3] = leg_motor_all.q_servo[13] / 57.3;
    rob->arm_q[1][4] = leg_motor_all.q_servo[14] / 57.3;
    rob->arm_q[1][5] = leg_motor_all.q_servo[15] / 57.3;
    rob->arm_q[1][6] = leg_motor_all.q_servo[16] / 57.3;

    rob->arm_dq[1][0] = leg_motor_all.qd_servo[10] / 57.3;
    rob->arm_dq[1][1] = leg_motor_all.qd_servo[11] / 57.3;
    rob->arm_dq[1][2] = leg_motor_all.qd_servo[12] / 57.3;
    rob->arm_dq[1][3] = leg_motor_all.qd_servo[13] / 57.3;
    rob->arm_dq[1][4] = leg_motor_all.qd_servo[14] / 57.3;
    rob->arm_dq[1][5] = leg_motor_all.qd_servo[15] / 57.3;
    rob->arm_dq[1][6] = leg_motor_all.qd_servo[16] / 57.3;

    rob->arm_t[1][0] = leg_motor_all.t_servo[10];
    rob->arm_t[1][1] = leg_motor_all.t_servo[11];
    rob->arm_t[1][2] = leg_motor_all.t_servo[12];
    rob->arm_t[1][3] = leg_motor_all.t_servo[13];
    rob->arm_t[1][4] = leg_motor_all.t_servo[14];
    rob->arm_t[1][5] = leg_motor_all.t_servo[15];
    rob->arm_t[1][6] = leg_motor_all.t_servo[16];

    // 012 arm   345arm
    for (int i = 0; i < 7; i++)
    {
        rob->arm_q_reg[0][i] = rob->arm_q[0][i];
        rob->arm_q_reg[1][i] = rob->arm_q[1][i];
    }
}

void set_motor_t_tinker(int id, float dt) // only arm
{
    static int cnt_p = 0;

    float temp_in[20] = {0};
    // printf("set motor rltinker: %.2f,%.2f,%.2f,%.2f\n", leg_motor_all.q_set_servo[1], leg_motor_all.q_set_servo[2], leg_motor_all.q_set_servo[3], leg_motor_all.q_set_servo[4]);
    // if (gait_ww.state_gait >= 2)
    // {                                                                             // head control
    //     DigitalLPF(ocu.rc_att_w[PITr] * 60, &leg_motor_all.q_set[5], 0.1, 0.005); // pitch
    //     leg_motor_all.q_set[5] = LIMIT(leg_motor_all.q_set[5], -30, 50);
    //     DigitalLPF(ocu.rate_yaw_w * 45, &leg_motor_all.q_set[6], 0.1, 0.005); // yaw
    //     leg_motor_all.q_set[6] = LIMIT(leg_motor_all.q_set[6], -90, 90);
    //     // printf("head=%f %f\n",leg_motor_all.q_set[5],leg_motor_all.q_set[6]);
    // }
    for (int i = 0; i < 20; i++)
    {
        temp_in[i] = leg_motor_all.q_set_servo[i] + leg_motor_all.q_set_servo_off[i];
        DigitalLPF(temp_in[i] / leg_motor_all.arm_q_scale, &leg_motor_all.q_set_servo_out[i], 3, dt);
    }
}

void set_motor_t_rlboy(int id, float dt) // only arm
{
    static int cnt_p = 0;

    float temp_in[14] = {0};
    // printf("set motor rlboy: %.2f,%.2f,%.2f,%.2f\n", leg_motor_all.q_set_servo[1], leg_motor_all.q_set_servo[2], leg_motor_all.q_set_servo[3], leg_motor_all.q_set_servo[4]);

    for (int i = 0; i < 14; i++)
    {
        temp_in[i] = leg_motor_all.q_set_servo[i] + leg_motor_all.q_set_servo_off[i];
        DigitalLPF(temp_in[i] / leg_motor_all.arm_q_scale, &leg_motor_all.q_set_servo_out[i], 3, dt);
    }
    set_motor_arm(dt);
}

void set_motor_t_rl_lite(int id, float dt) // only arm
{
    static float timer[5] = {0};
    static int cnt_p = 0;
    float temp_in[14] = {0};
    float q_set_servo[14] = {0};
    float arm_timer_signal[2] = {0};
    float flt_rate = dead(LIMIT(fabs(vmc_all.tar_spd.x) / MAX_SPD_X * 1.5, 0, 1), 0.2);
    printf("set_motor_t_rl_lite\n");
    timer[1] += dt;

    if (ocu.vr_connect && ocu.vr_enable)
    {
        robotwb.arm_control_mode = ARM_JOINT_MODE;
        robotwb.arm_control_sub_mode = ARM_SDK_JOINT_VR; // enable VR control
    }

    if (timer[1] > 0.01 && gait_ww.state_gait == 2)
    {
        arm_timer_signal[0] = sin(3.1415926 * 2 * vmc_all.rl_gait_time / vmc_all.rl_gait_duty);
        arm_timer_signal[1] = cos(3.1415926 * 2 * vmc_all.rl_gait_time / vmc_all.rl_gait_duty);
        // printf("robotwb.arm_control_mode=%d robotwb.arm_control_sub_mode=%d\n",robotwb.arm_control_mode,robotwb.arm_control_sub_mode);
        if (robotwb.arm_control_mode == ARM_POS_MODE) //-----------pose mode
            force_control_and_dis_arm(timer[1]);   // ik 位力混控 from exp_pose to arm_q_exp -force_imp_controller.cpp
        else
        { //------------------------------------------------joint mode
            float phase_left = 0;
            float phase_right = 0;
            switch (robotwb.arm_control_sub_mode)
            {
            case ARM_SWING: // swing arm
                if (vmc_all.gait_phase[0] < 0.0)
                {
                    phase_left = vmc_all.gait_phase[0] * 0.5;
                    phase_right = -vmc_all.gait_phase[0];
                }
                else
                {
                    phase_left = vmc_all.gait_phase[0];
                    phase_right = -vmc_all.gait_phase[0] * 0.5;
                }
                robotwb.arm_q_exp[0][0] = 10; //
                robotwb.arm_q_exp[0][1] = 0;
                robotwb.arm_q_exp[0][2] = 0;
                robotwb.arm_q_exp[0][3] = 60;
                robotwb.arm_q_exp[0][4] = 0;
                robotwb.arm_q_exp[0][5] = 0;
                robotwb.arm_q_exp[0][6] = 0;
                // right
                robotwb.arm_q_exp[1][0] = 10; //
                robotwb.arm_q_exp[1][1] = 0;
                robotwb.arm_q_exp[1][2] = 0;
                robotwb.arm_q_exp[1][3] = 60;
                robotwb.arm_q_exp[1][4] = 0;
                robotwb.arm_q_exp[1][5] = 0;
                robotwb.arm_q_exp[1][6] = 0;

                break;
            case ARM_SDK_JOINT_VR: // vr
                // Left
                robotwb.arm_q_exp[0][1] = -ocu.vr_l_arm[0]; //
                robotwb.arm_q_exp[0][2] = -ocu.vr_l_arm[1]; //
                robotwb.arm_q_exp[0][3] = -ocu.vr_l_arm[2]; //
                robotwb.arm_q_exp[0][4] = ocu.vr_l_arm[3];  //
                // right
                robotwb.arm_q_exp[1][1] = ocu.vr_r_arm[0];  //
                robotwb.arm_q_exp[1][2] = ocu.vr_r_arm[1];  //
                robotwb.arm_q_exp[1][3] = ocu.vr_r_arm[2];  //
                robotwb.arm_q_exp[1][4] = -ocu.vr_r_arm[3]; //

                printf("vr controlling! arm= 1:%.1f, 2:%.1f, 3:%.1f, 4:%.1f\n",
                       ocu.vr_l_arm[0], ocu.vr_l_arm[1], ocu.vr_l_arm[2], ocu.vr_l_arm[3]);
                if (ocu.vr_connect == 0 || ocu.vr_enable == 0)
                {
                    printf("Loss VR:%d %d\n", ocu.vr_connect, ocu.vr_enable);
                    robotwb.arm_control_sub_mode = ARM_SWING;
                    robotwb.arm_control_mode = ARM_JOINT_MODE;
                }
                break;
            }
        }
        timer[1] = 0;
    }
    
    set_motor_arm(dt);
}

void set_motor_arm(float dt)
{ // input degree
    //--arm
    static float timer_slow = 0;
    float dy_tau_out[2][7] = {0.0};
    float arm_q_exp_me[2][7] = {0.0};
    float arm_q_exp_now[2][7] = {0.0};
    float q_in[2][7] = {0.0};
    float qd_in[2][7] = {0.0};
    float qdd_in[2][7] = {0.0};
    float q_des_in[2][7] = {0.0};
    float qd_des_in[2][7] = {0.0};
    float qdd_des_in[2][7] = {0.0};
    // float Kdiag[7]={0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    float Kdiag[7] = {100.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0};
    float power[7] = {0.0};
    float Ddiag[7] = {1.0, 0.6, 0.6, 0.6, 0.1, 0.1, 0.1};
    float out_flt[7] = {0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01};

    if (robotwb.reset_arm[0] == 1 || robotwb.reset_arm[1] == 1)
    {
        out_flt[0] = 0.05;
        out_flt[1] = 0.05;
        out_flt[2] = 0.05;
        out_flt[3] = 0.05;
        out_flt[4] = 0.05;
        out_flt[5] = 0.05;
        out_flt[6] = 0.05;
    }

    if (robotwb.arm_control_mode == ARM_JOINT_MODE && robotwb.arm_control_sub_mode == ARM_SDK_JOINT && gait_ww.state_gait == 2 && vmc_all.gait_mode != SOFT_ARM)
    { // joint sdk mode
        float rate_all = 0.1;
        for (int i = 0; i < 7; i++)
        {
            robotwb.arm_q_exp[0][i] = robotwb.arm_q_exp_sdk[0][i];
            robotwb.arm_q_exp[1][i] = robotwb.arm_q_exp_sdk[1][i];
            out_flt[i] = rate_all;
        }
    }

    //---------------------------q_exp flt to servo flt output
    if (leg_motor_all.slow_arm == 1)
    {
        out_flt[0] = 0.05;
        out_flt[1] = 0.05;
        out_flt[2] = 0.05;
        out_flt[3] = 0.05;
        out_flt[4] = 0.05;
        out_flt[5] = 0.05;
        out_flt[6] = 0.05;
        timer_slow += dt;
        if (timer_slow > 4)
        {
            timer_slow = 0;
            leg_motor_all.slow_arm = 0;
            printf("Arm slow finish!\n");
        }
    }

    if (robotwb.arm_control_sub_mode != ARM_DIR_JOINT && gait_ww.state_gait == 2 && vmc_all.gait_mode != SOFT_ARM)
    {
        // printf("q_exp flt to servo\n");
        for (int i = 0; i < 7; i++)
        {
            robotwb.arm_q_exp_flt[0][i] = out_flt[i] * (robotwb.arm_q_exp[0][i]) + (1 - out_flt[i]) * robotwb.arm_q_exp_flt[0][i];
            leg_motor_all.q_set_servo[i] = robotwb.arm_q_exp_flt[0][i] + robotwb.arm_q_off[0][i];

            robotwb.arm_q_exp_flt[1][i] = out_flt[i] * (robotwb.arm_q_exp[1][i]) + (1 - out_flt[i]) * robotwb.arm_q_exp_flt[1][i];
            leg_motor_all.q_set_servo[i + 10] = robotwb.arm_q_exp_flt[1][i] + robotwb.arm_q_off[1][i];
        }
    }
    //----------------------------servo to output wite angle
    for (int i = 0; i < 20; i++)
        leg_motor_all.q_set_servo_out[i] = (leg_motor_all.q_set_servo[i] + leg_motor_all.q_set_servo_off[i]) / leg_motor_all.arm_q_scale;

    if (robotwb.type == LING_LOONG)//dynamic feedfoward for arm
    {
        for (size_t i = 0; i < 10; i++)
        {
            arm_q_exp_me[0][i] = (leg_motor_all.q_set_servo_out[i]) / 57.3;
            arm_q_exp_me[1][i] = (leg_motor_all.q_set_servo_out[i + 10]) / 57.3;

            arm_q_exp_now[0][i] = leg_motor_all.q_servo[i] / 57.3;
            arm_q_exp_now[1][i] = leg_motor_all.q_servo[i + 10] / 57.3;
            qd_in[0][i] = leg_motor_all.qd_servo[i] / 57.3;
            qd_in[1][i] = leg_motor_all.qd_servo[i + 10] / 57.3;
            qdd_in[0][i] = leg_motor_all.qdd_servo[i] / 57.3;
            qdd_in[1][i] = leg_motor_all.qdd_servo[i + 10] / 57.3;
        }

        for (size_t i = 0; i < 2; i++)
            rbdl_joint_impedance_standard(arm_q_exp_now[i], qd_in[i], qdd_in[i], arm_q_exp_me[i], qd_des_in[i], qdd_des_in[i], Kdiag, Ddiag, dy_tau_out[i]);

        for (size_t i = 0; i < 7; i++)
        {
    #if 1 // 不使用动力学，仅使用PD
            leg_motor_all.t_set_servo[i] =  0;
            leg_motor_all.t_set_servo[i + 10] = 0;
    #else
            leg_motor_all.t_set_servo[i] = dy_tau_out[0][i] * leg_motor_all.servo_en * 1;
            leg_motor_all.t_set_servo[i + 10] = dy_tau_out[1][i] * leg_motor_all.servo_en * 1;
    #endif
        }
    }
}

void update_cmd_arm(void) //
{
    static int key_st_reg = 0, key_x_reg = 0, key_a_reg = 0, key_b_reg = 0, aux_smart_reg = 0, key_selet_reg = 0;
    static int rc_interuped = 0;
    static float rc_interuped_cnt = 0;

    if (gait_ww.state_gait == 2 && vmc_all.gait_mode != SOFT_ARM)
    {
        key_x_reg = ocu.key_x;
        key_b_reg = ocu.key_b;
        float rc_scale = 2;

        if (robotwb.rc_input_sel == 0 && robotwb.arm_control_mode == ARM_POS_MODE)
        { // arm can control
            for (int i = 0; i < 2; i++)
            {
                if (1)
                { // yaokong
                    robotwb.arm_vpos_h_exp[i].x = dead(ocu.rc_spd_w[0], 0.1);
                    robotwb.arm_vpos_h_exp[i].y = dead(-ocu.rc_spd_w[1], 0.1);
                    robotwb.arm_vpos_h_exp[i].z = 0;

                    robotwb.arm_epos_h_exp[i].x += dead(robotwb.arm_vpos_h_exp[i].x, 0.03) * 0.0005 * rc_scale;
                    robotwb.arm_epos_h_exp[i].y += dead(robotwb.arm_vpos_h_exp[i].y, 0.2) * 0.0005 * rc_scale;

                    if (ocu.key_back)
                    { // fuwei
                        robotwb.reset_arm[0] = 1;
                        robotwb.reset_arm[1] = 1;
                        robotwb.arm_att_h_exp[i].x = 0;
                        robotwb.arm_att_h_exp[i].y = -90.0;
                        robotwb.arm_att_h_exp[i].z = 0;
                        robotwb.arm_epos_h_exp[i].x = DEFAULT_X; //
                        robotwb.arm_epos_h_exp[i].y = DEFAULT_Y; //
                        robotwb.arm_epos_h_exp[i].z = DEFAULT_Z; //

                        robotwb.waist_q_set = 0;
                        printf("reset att ocu.key_back\n");
                    }
                }
            }
        }

        static int key_up_reg = 0;
        static int flag_cap = 0;
        if (ocu.key_ud == 1 & key_up_reg == 0)
        {
            if (flag_cap)
                robotwb.cap_set[0] = robotwb.cap_set[1] = 1;
            else
                robotwb.cap_set[0] = robotwb.cap_set[1] = 0.05;

            flag_cap = !flag_cap;
        }
        key_up_reg = ocu.key_ud;
    }
}
