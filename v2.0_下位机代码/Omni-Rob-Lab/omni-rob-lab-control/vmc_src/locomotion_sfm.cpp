#include "locomotion_header.h"
#include "base_struct.h"
#include "gait_math.h"
#include "can.h"
#include "spi_node.h"
#include <iostream>
#include <fstream>
#include <vector>
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <stdarg.h>
#include "global_config.h"
#include "diag_log.h"
int isFirstWrite = 0;

Gait_Mode gait_ww;
VMC_ALL vmc_all;
_OCU ocu;
_SDK sdk;
robotTypeDef robotwb;

float MIN_Z = -0.1;
float MAX_Z = -0.19;
float MIN_Y = -0.1;
float MAX_Y = -0.1;
float MIN_X = -0.15;
float MAX_X = 0.15;
float MAX_SPD = 0;

float MAX_SPD_X = 0.4;
float MAX_SPD_Y = 0.15;
float MAX_SPD_RAD = 35;
char state_pass = 1;
char stand_force_enable_flag[5] = {0};
float soft_weight[2] = {0.8, 0.8};

// 获取 Motion 目录路径（相对可执行文件位置）
inline std::string GetMotionDir()
{
    std::string exe_dir = getExecutablePath();
    return exe_dir;
}

static std::string motion_dir = GetMotionDir();

void vmc_param_init(void)
{
    int i, j;
    float scale_x = 1;
    float scale_z = 20;
    float pos_gain_scale_st = 1;
    float pos_gain_scale_sw = 1;
    printf("Robot::vmc_param_init\n");
    robotwb.mess_payload = 0;
    //------------------------机械参数-------------------------
    vmc_all.gait_mode = IDLE;
    vmc_all.mess = config_robot["robot_param"]["Mess"].as<float>(); //;
    if (vmc_all.param.leg_type == LOOP || vmc_all.param.leg_type == PARALE_LOOP)
    {
        MIN_Z = -sind(10) * vmc_all.l1 - sind(20) * vmc_all.l2; // 0.04;
        MAX_Z = -sind(75) * vmc_all.l1 - sind(75) * vmc_all.l2; // 0.09;

        MIN_Y = -sind(55) * (vmc_all.l1 + vmc_all.l2) * 0.8; // 0.06;
        MAX_Y = sind(55) * (vmc_all.l1 + vmc_all.l2) * 0.8;
        MIN_X = -sind(65) * vmc_all.l2;
        MAX_X = sind(65) * vmc_all.l2;
    }
    else
    { // 并联
        MIN_Z = -(cosd(40) * vmc_all.l2 - cosd(60) * vmc_all.l1);
        MAX_Z = -(sind(66) * vmc_all.l1 + sind(70) * vmc_all.l2);

        MIN_X = -vmc_all.l1 * 1.15;
        MAX_X = vmc_all.l1 * 1.15;
        MIN_Y = -vmc_all.l1 * 1.15;
        MAX_Y = vmc_all.l1 * 1.15;
    }

    float temp[10];
    temp[0] = cosd(45) * vmc_all.l1 + cosd(45) * vmc_all.l2;
    temp[1] = cosd(65) * vmc_all.l1 + cosd(65) * vmc_all.l2;

    vmc_all.param.MAX_PIT = LIMIT(atan2(temp[0] - temp[1], vmc_all.H) * 57.3 * 1, -25, 25);
    vmc_all.param.MAX_ROL = LIMIT(atan2(temp[0] - temp[1], vmc_all.W) * 57.3 * 0.5, -25, 25);

    temp[0] = cosd(45) * vmc_all.l1;
    temp[1] = sind(45) * vmc_all.l1;
    vmc_all.param.MAX_YAW = LIMIT(90 - atan2(vmc_all.H + 2 * temp[1], 2 * temp[0]) * 57.3, -45, 45) * 0.7;
    printf("Param Setting::MAX_PIT=%f MAX_ROL=%f MAX_YAW=%f\n", vmc_all.param.MAX_PIT, vmc_all.param.MAX_ROL, vmc_all.param.MAX_YAW);
    //----------------------------------------------------------------------------------------
    robotwb.vect3_zero.x = robotwb.vect3_zero.y = robotwb.vect3_zero.z = 0;
    gait_ww.state_gait = 0;
    sdk.sdk_mode = 0;
    // 参数
    robot_param_read();

    robotwb.base_z = 0;
}

void reset_tar_pos(char sel)
{ // now set is degree
    int i;
    for (int i = 0; i < 7; i++)
    {
        robotwb.arm_q_exp_flt[sel][i] = robotwb.arm_q_exp[sel][i] = robotwb.arm_q[sel][i] * 57.3; // out is degree/input is rad
    }

    for (int i = 0; i < 20; i++)
    {
        leg_motor_all.q_set[i] = leg_motor_all.q_set[i] = leg_motor_all.q_now[i];
        leg_motor_all.set_t_flt[i] = leg_motor_all.set_t[i] = 0;
        leg_motor_all.q_set_servo_flt[i] = leg_motor_all.q_set_servo[i] = leg_motor_all.q_servo[i];
        leg_motor_all.t_set_servo[i] = 0;
    }

    robotwb.arm_base_height_exp_flt[sel] = robotwb.arm_base_height_exp[sel] = robotwb.arm_base_height[sel];

    robotwb.arm_att_n_exp[sel] = robotwb.arm_att_n[sel];
    robotwb.arm_att_h_exp_flt[sel].x = robotwb.arm_att_h_exp[sel].x = 0;
    robotwb.arm_att_h_exp_flt[sel].y = robotwb.arm_att_h_exp[sel].y = -90;
    robotwb.arm_att_h_exp_flt[sel].z = robotwb.arm_att_h_exp[sel].z = 0;

    robotwb.arm_epos_n_exp[sel] = robotwb.arm_epos_n[sel];
    robotwb.arm_epos_h_exp_reg[sel] = robotwb.arm_epos_h_exp_flt[sel] = robotwb.arm_epos_h_exp[sel] = robotwb.arm_epos_h[sel];
    robotwb.arm_epos_b_exp[sel] = robotwb.arm_epos_b[sel];
    robotwb.arm_epos_ny_exp[sel] = robotwb.arm_epos_ny[sel];

    robotwb.reset_arm[0] = 0;
    robotwb.reset_arm[1] = 0;
    //    printf("reset hip:%f %f %f| %f %f %f\n",robotwb.arm_att_h_exp.x,robotwb.arm_att_h_exp.y,robotwb.arm_att_h_exp.z,
    //           robotwb.arm_epos_h_exp.x,robotwb.arm_epos_h_exp.y,robotwb.arm_epos_h_exp.z);
}

void vmc_reset(void)
{
    int i = 0;
    vmc_all.param.soft_weight = 1;
    vmc_all.tar_att[YAWr] = vmc_all.att_ctrl[YAWr];

    vmc_all.att_trig[0] = vmc_all.att_ctrl[0] = vmc_all.att[0];
    vmc_all.att_trig[1] = vmc_all.att_ctrl[1] = vmc_all.att[1];
    vmc_all.att_trig[2] = vmc_all.att_ctrl[2] = vmc_all.att[2];
    vmc_all.att_vm_b[PITr] = vmc_all.att_vm_b[ROLr] = vmc_all.att_vm_b[YAWr] = 0;
    vmc_all.att_rate_vm[PITr] = vmc_all.att_rate_vm[ROLr] = vmc_all.att_rate_vm[YAWr] = 0;
    vmc_all.att_rate_ctrl[PITr] = vmc_all.att_rate_ctrl[ROLr] = vmc_all.att_rate_ctrl[YAWr] = 0;

    vmc_all.pos.z = 0;
    vmc_all.pos_n.z = 0;
    vmc_all.body_spd[Xr] = vmc_all.body_spd[Yr] = vmc_all.body_spd[Zr] = 0;
    vmc_all.spd_n.x = vmc_all.spd_n.y = vmc_all.spd_n.z = 0;
}

// -------------------------- 诊断：保护/使能快照（仅读快照，不改任何行为）--------------------------
// 在状态/使能被修改前记录全部并存条件：connect_dvi / 在线电机数 / robot_protect / 步态 / IMU 姿态 /
// 遥控关机 key_ud / SBUS 断电 / 变更前后使能值。多条件并存时通过 reason_mask 全部保留。
// robot_protect 由调用方传入（它是 locomotion_sfm 的局部变量，safe_check 内尚未赋值时传 1）。
static void diag_snapshot_protection(int event, int reason_mask, int en_before, int en_after, int robot_protect)
{
    int cnt_online = 0;
    for (int k = 0; k < 20; k++)
        if (leg_motor_all.connect_motor[k]) cnt_online++;
    int64_t v0 = DIAG_PACK8(spi_rx.connect_dvi ? 1 : 0,
                            robot_protect ? 1 : 0,
                            cnt_online,
                            gait_ww.state_gait,
                            (int)vmc_all.gait_mode,
                            en_before, en_after,
                            ocu.sbus_power_off ? 1 : 0);
    double pitch = robotwb.now_att.pitch;
    double roll  = robotwb.now_att.roll;
    int64_t yaw  = (int64_t)(robotwb.now_att.yaw * 1000.0);
    diag_emit(SRC_CTL_SFM, event, -1, -1, reason_mask,
              pitch, roll, (double)ocu.key_ud,
              v0, yaw, 0);
}

char safe_check(float dt)
{
    char i = 0;
    int cnt_temp=0;
    float att_norm=0;
    static float att_norm_reg=0;
    static float timer_imu_loss=0;
    static float timer_imu[3] = {0};
    static float timer_q_safe[4] = {0};
    static bool printed_att_fault = false;  // 姿态故障打印标志
    static int s_att_trig_prev = 0;    // 诊断：姿态保护 0->1 边沿
    static int s_motor_trig_prev = 0;  // 诊断：掉电机保护 0->1 边沿
    dt = LIMIT(dt, 0, 0.0055);

    // printf("safe pit:%f %f rol:%f %f\n",robotwb.exp_att.pitch,robotwb.now_att.pitch,robotwb.exp_att.roll,robotwb.now_att.roll);
    if (fabs(robotwb.exp_att.pitch - robotwb.now_att.pitch) > SAFE_PITCH)
    {
        timer_imu[0] += dt;
    }
    else
        timer_imu[0] = 0;

    if (fabs(robotwb.exp_att.roll - robotwb.now_att.roll) > SAFE_ROLL)
    {
        timer_imu[1] += dt;
    }
    else
        timer_imu[1] = 0;

    if ((timer_imu[0] > SAFE_T || timer_imu[1] > SAFE_T) && ocu.cmd_robot_state > 2 && vmc_all.gait_mode != SAFE_HOLD && vmc_all.gait_mode != STAND_RC)
    {
        if(!printed_att_fault) {
            printf("Protect::Att too big cause falling! pitch=%f roll=%f\n",robotwb.now_att.pitch,robotwb.now_att.roll);
            printed_att_fault = true;
        }
        if (s_att_trig_prev == 0) {   // 诊断：仅在进入姿态保护的上升沿记一次
            diag_snapshot_protection(EV_PROTECT_TRIG, RSN_ATT_BIG,
                                     leg_motor_all.motor_en ? 1 : 0, leg_motor_all.motor_en ? 1 : 0, 1);
            s_att_trig_prev = 1;
        }
        return 1;
    }
    printed_att_fault = false;  // 恢复正常后重置
    s_att_trig_prev = 0;         // 诊断：姿态条件解除，重置边沿
    // Hardware check
    for(int i=0;i<20;i++){
        if(leg_motor_all.connect_motor[i])
            cnt_temp++;
    }

    if(leg_motor_all.motor_en&&cnt_temp<5)
    {
        printf("Protect::motor loss| %d%d%d%d%d%d%d-%d%d%d%d%d%d%d\n",
                leg_motor_all.connect_motor[0],
                leg_motor_all.connect_motor[1],
                leg_motor_all.connect_motor[2],
                leg_motor_all.connect_motor[3],
                leg_motor_all.connect_motor[4],
                leg_motor_all.connect_motor[5],
                leg_motor_all.connect_motor[6],

                leg_motor_all.connect_motor[10],
                leg_motor_all.connect_motor[11],
                leg_motor_all.connect_motor[12],
                leg_motor_all.connect_motor[13],
                leg_motor_all.connect_motor[14],
                leg_motor_all.connect_motor[15],
                leg_motor_all.connect_motor[16]);
        if (s_motor_trig_prev == 0) {   // 诊断：仅在进入掉电机保护的上升沿记一次
            diag_snapshot_protection(EV_PROTECT_TRIG, RSN_MOTOR_LOSS, 1, 1, 1);
            s_motor_trig_prev = 1;
        }
        return 1;
    }

    att_norm=sqrt(vmc_all.att[0]*vmc_all.att[0]+vmc_all.att[1]*vmc_all.att[1]+vmc_all.att[2]*vmc_all.att[2]);

#ifndef SIM
    // // 仿真模式下 IMU 数据可能不更新，跳过此保护
    // if(att_norm!=att_norm_reg)
    //     timer_imu_loss=0;
    // else
    //     timer_imu_loss+=dt;
    // if(leg_motor_all.motor_en&&timer_imu_loss>2.5)
    // {
    //     static int cnt_imu = 0;
    //     if(cnt_imu++ % 1000 == 0)  // 降频打印
    //         printf("Protect::imu loss, data no changing for time=%f\n",timer_imu_loss);
    //     return 1;
    // }
    // att_norm_reg=att_norm;
#endif
    s_motor_trig_prev = 0;   // 诊断：本帧未触发任何保护，重置掉电机边沿
    return 0;
}

void appendFloatToFile(const std::vector<float> &floatNumbers, const std::string &filename)
{
    // 以追加模式打开文件
    std::ofstream outFile(filename, std::ios::app);
    // 检查文件是否成功打开
    if (!outFile)
    {
        std::cerr << "无法打开文件进行写入" << std::endl;
        return;
    }

    // 将浮点数写入文件
    for (float num : floatNumbers)
    {
        outFile << num << " ";
    }
    outFile << std::endl;
    // 关闭文件
    outFile.close();

    // std::cout << "浮点数已成功追加写入文件" << std::endl;
}

int readNextLine(const std::string &filename, int &currentLine, float floatNumbers[12])
{
    std::ifstream inFile(filename);

    // 检查文件是否成功打开
    if (!inFile)
    {
        std::cerr << "无法打开文件: " << filename << std::endl;
        return -1;
    }

    std::string line;
    int lineCount = 0;

    // 跳过前面的行
    while (lineCount < currentLine && std::getline(inFile, line))
    {
        ++lineCount;
    }

    // 读取当前行
    if (std::getline(inFile, line))
    {
        currentLine++;
        // printf("currentLine=%d\n",currentLine);
        std::istringstream lineStream(line);
        std::string data;
        std::vector<float> rowData;

        while (lineStream >> data)
        {
            try
            {
                float value = std::stof(data);
                rowData.push_back(value);
            }
            catch (const std::invalid_argument &e)
            {
                std::cerr << "转换错误: 无效的浮点数 '" << data << "'" << std::endl;
            }
            catch (const std::out_of_range &e)
            {
                std::cerr << "转换错误: 浮点数超出范围 '" << data << "'" << std::endl;
            }
        }

        // 将数据分配给变量
        if (rowData.size() >= 14 - 1)
        {
            for (int i = 0; i < 14; i++)
                floatNumbers[i] = rowData[i];
        }
    }
    else
    {
        std::cerr << "没有更多的行可以读取" << std::endl;
        // 关闭文件
        inFile.close();
        return -1;
    }

    // 关闭文件
    inFile.close();
    return 1;
}

void clearFloatFile(const std::string &path)
{
    std::ofstream file(path, std::ios::trunc);
    file.close();
}

void recorder_controller(float dt)
{
    static float timer_grasp = 0;
    static int ocu_a_reg = 0, ocu_ud_reg = 0, ocu_key_reg = 0, ocu_x_reg, ocu_back_reg = 0, ocu_key_b_reg, ocu_key_x_reg;
    static int init = 0;
    static int cnt_p = 0;
    static END_POS arm_att_b_grasp_app_reg;
    static float put_dis = 0;
    static float timer_put = 0;
    static int lsm_record = 0;
    static float pose_check[3] = {0.225, -0.29, 0.18};
    static int currentLine = 0;
    float dis_z = 0, dis = 0;
    static float timer_lsm = 0;
    static std::string filename_play;
    static int vr_play = 1;
    static int box_flag = 0;
    static int last_action_num = 0;
    int read_finish = 0;

    if (!init)
    {
        init = 1;
        lsm_record = 0;
        isFirstWrite = 0;
    }

    if ((ocu.key_ud == -1 && !ocu_ud_reg))
    {
        printf("Stop record\n");
        lsm_record = 0;
        timer_grasp = 0;
        isFirstWrite = 0;
        timer_lsm = 0;
        leg_motor_all.servo_en = 0;
        nav_rx.en_record = 0;
    }

    std::vector<float> floatNumbers1 = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    float floatNumbers[14];

    // printf("ocu.vr_record %d, ocu.vr_play %d, gait_ww.state_gait %d:\n", ocu.vr_record, ocu.vr_play, gait_ww.state_gait);
    switch (lsm_record)
    {
    case 0:
        if (ocu.vr_record != 0 && ocu.vr_play == 0) // && gait_ww.state_gait == 2)
        {
            timer_lsm += dt;
        }
        else
            timer_lsm = 0;
        if (timer_lsm > 5) // delay for wait
        {
            switch (ocu.vr_record)
            {
            case 1:
                clearFloatFile(motion_dir + "/Motion/1.txt");
                break;
            case 2:
                clearFloatFile(motion_dir + "/Motion/2.txt");
                break;
            case 3:
                clearFloatFile(motion_dir + "/Motion/3.txt");
                break;
            case 4:
                clearFloatFile(motion_dir + "/Motion/4.txt");
                break;
            case 5:
                clearFloatFile(motion_dir + "/Motion/5.txt");
                break;
            case 6:
                clearFloatFile(motion_dir + "/Motion/6.txt");
                break;
            case 7:
                clearFloatFile(motion_dir + "/Motion/7.txt");
                break;
            case 8:
                clearFloatFile(motion_dir + "/Motion/8.txt");
                break;
            case 9:
                clearFloatFile(motion_dir + "/Motion/9.txt");
                break;
            }

            printf("Start Arm Joint  record=%d\n", ocu.vr_record);
            lsm_record++;
        }
        break;
    case 1:
        // 持续写入浮点数到文件
        floatNumbers1[0] = leg_motor_all.q_servo[0] / 57.3;
        floatNumbers1[1] = leg_motor_all.q_servo[1] / 57.3;
        floatNumbers1[2] = leg_motor_all.q_servo[2] / 57.3; 
        floatNumbers1[3] = leg_motor_all.q_servo[3] / 57.3;
        floatNumbers1[4] = leg_motor_all.q_servo[4] / 57.3;
        floatNumbers1[5] = leg_motor_all.q_servo[5] / 57.3;     
        floatNumbers1[6] = leg_motor_all.q_servo[6] / 57.3;
        
        floatNumbers1[7] = leg_motor_all.q_servo[10] / 57.3;
        floatNumbers1[8] = leg_motor_all.q_servo[11] / 57.3;
        floatNumbers1[9] = leg_motor_all.q_servo[12] / 57.3; 
        floatNumbers1[10] = leg_motor_all.q_servo[13] / 57.3;
        floatNumbers1[11] = leg_motor_all.q_servo[14] / 57.3;
        floatNumbers1[12] = leg_motor_all.q_servo[15] / 57.3;     
        floatNumbers1[13] = leg_motor_all.q_servo[16] / 57.3;

        switch (ocu.vr_record)
        {
        case 1:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/1.txt");
            break;
        case 2:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/2.txt");
            break;
        case 3:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/3.txt");
            break;
        case 4:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/4.txt");
            break;
        case 5:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/5.txt");
            break;
        case 6:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/6.txt");
            break;
        case 7:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/7.txt");
            break;
        case 8:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/8.txt");
            break;
        case 9:
            appendFloatToFile(floatNumbers1, motion_dir + "/Motion/9.txt");
            break;
        }

        printf("ocu.vr_record=%d| q_record=%.1f %.1f %.1f dt=%f\n", ocu.vr_record, leg_motor_all.q_servo[0], leg_motor_all.q_servo[1], leg_motor_all.q_servo[2], dt);

        if (ocu.vr_record == 0 || ocu.key_a == 1 || ocu.key_ud == -1)
        {
            timer_grasp = 0;
            lsm_record++;
            timer_lsm = 0;
            isFirstWrite = 0;
            printf("Stop Arm Joint  Record\n");
        }
        break;
    case 2:
        if (ocu.vr_record == 0)
        {
            lsm_record = 0;
            printf("Stop Arm Joint  Finsh\n");
        }
        break;
    }
    //---------------------------------------------------------------------------play--------------------------------------------------------------
    // printf("arm sdk::%d %d\n",nav_tx.request_gait,sdk.sdk_mode);
    switch (leg_motor_all.servo_replay_mode)
    {
    case 0:

        if (nav_tx.request_gait >= 200 && nav_tx.request_gait <= 210 && sdk.sdk_mode == 1 && ocu.vr_record == 0 && gait_ww.state_gait == 2 && vmc_all.gait_mode != SAFE_HOLD && vmc_all.gait_mode != STAND_RC) // sdk mode
        {
            ocu.vr_play = LIMIT(nav_tx.request_gait - 200, 0, 10);
            if (last_action_num != ocu.vr_play)
            {
                last_action_num = ocu.vr_play;
                leg_motor_all.servo_replay_mode++;
                currentLine = 0;
                printf("Start SDK Replay=%d\n", ocu.vr_play);
                robotwb.arm_control_mode = ARM_JOINT_MODE;
                robotwb.arm_control_sub_mode = ARM_SDK_JOINT;
                cout << motion_dir << endl;
            }
        }
        else if ((ocu.key_back != 0 || ocu.vr_play != 0) && ocu.vr_record == 0 && gait_ww.state_gait == 2 && vmc_all.gait_mode != SAFE_HOLD && vmc_all.gait_mode != STAND_RC) // key mode
        {                                                                                                                                                                     // start play
            leg_motor_all.servo_replay_mode++;
            currentLine = 0;
            printf("Start OCU and Key Replay=%d\n", ocu.vr_play);
            cout << motion_dir << endl;
            if (ocu.key_back != 0)
            {
                leg_motor_all.servo_replay_mode = 10;
                if (ocu.key_back == 1)
                {
                    box_flag = 1;
                    vr_play = 1;
                }
                else if (ocu.key_back == 2)
                {
                    vr_play = 2;
                    box_flag = 0;
                }
                else
                    vr_play = 2;
            }

            robotwb.arm_control_mode = ARM_JOINT_MODE;
            robotwb.arm_control_sub_mode = ARM_SDK_JOINT;
        }
        break;
    case 1: // replay sdk----------------------
        if (sdk.sdk_mode == 1)
            ocu.vr_play = LIMIT(nav_tx.request_gait - 200, 0, 10);

        switch (ocu.vr_play)
        {
        case 1:
            read_finish = readNextLine(motion_dir + "/Motion/1.txt", currentLine, floatNumbers);
            break;
        case 2:
            read_finish = readNextLine(motion_dir + "/Motion/2.txt", currentLine, floatNumbers);
            break;
        case 3:
            read_finish = readNextLine(motion_dir + "/Motion/3.txt", currentLine, floatNumbers);
            break;
        case 4:
            read_finish = readNextLine(motion_dir + "/Motion/4.txt", currentLine, floatNumbers);
            break;
        case 5:
            read_finish = readNextLine(motion_dir + "/Motion/5.txt", currentLine, floatNumbers);
            break;
        case 6:
            read_finish = readNextLine(motion_dir + "/Motion/6.txt", currentLine, floatNumbers);
            break;
        case 7:
            read_finish = readNextLine(motion_dir + "/Motion/7.txt", currentLine, floatNumbers);
            break;
        case 8:
            read_finish = readNextLine(motion_dir + "/Motion/8.txt", currentLine, floatNumbers);
            break;
        case 9:
            read_finish = readNextLine(motion_dir + "/Motion/9.txt", currentLine, floatNumbers);
            break;
        case 10:
            read_finish = readNextLine(motion_dir + "/Motion/10.txt", currentLine, floatNumbers);
            break;
        }

        // printf("filename_play=%d\n",currentLine);

        if (read_finish == -1)
        {
            leg_motor_all.servo_replay_mode++;
        }
        else
        {
            for (int i = 0; i < 7; i++)
            {
                if (floatNumbers[i] != 0)
                    robotwb.arm_q_exp_sdk[0][i] = floatNumbers[i] * 57.3;
                if (floatNumbers[i + 7] != 0)
                    robotwb.arm_q_exp_sdk[1][i] = floatNumbers[i + 7] * 57.3;
            }
        }
        if (ocu.vr_play == 0 || ocu.key_a == 1 || ocu.key_ud == -1 || nav_tx.request_gait == 255 || (last_action_num != ocu.vr_play))
        {
            printf("Replay Arm Joint  Stop!!!\n");
            leg_motor_all.servo_replay_mode = 3;
        }
        break;
    case 2:
#if 1 // dir skip finish wait
        leg_motor_all.servo_replay_mode = 3;
#else
        if (sdk.sdk_mode == 1)
            ocu.vr_play = LIMIT(nav_tx.request_gait - 200, 0, 10);

        if (ocu.vr_play == 0 || ocu.key_a == 1 || ocu.key_ud == -1 || nav_tx.request_gait == 255)
        {
            printf("Replay Stop!!!\n");
            leg_motor_all.servo_replay_mode = 3;
        }
#endif
        break;
    case 3:
        printf("Relay Arm Joint  Done\n");
        if (ocu.vr_play == 0 || nav_tx.request_gait == 255 || 1)
        {
            leg_motor_all.servo_replay_mode = 0;
            robotwb.arm_control_mode = ARM_JOINT_MODE;
            robotwb.arm_control_sub_mode = ARM_SWING;
            leg_motor_all.slow_arm = 1;
        }
        break;

    case 10: // replay2 by key----------------------------------
        // vr_play=1;
        // printf("filename_play2=%d idle=%d\n",currentLine,ocu.vr_play);

        switch (vr_play)
        {
        case 1:
            read_finish = readNextLine(motion_dir + "/Motion/1.txt", currentLine, floatNumbers);
            break;
        case 2:
            read_finish = readNextLine(motion_dir + "/Motion/2.txt", currentLine, floatNumbers);
            break;
        case 3:
            read_finish = readNextLine(motion_dir + "/Motion/3.txt", currentLine, floatNumbers);
            break;
        case 4:
            read_finish = readNextLine(motion_dir + "/Motion/4.txt", currentLine, floatNumbers);
            break;
        case 5:
            read_finish = readNextLine(motion_dir + "/Motion/5.txt", currentLine, floatNumbers);
            break;
        case 6:
            read_finish = readNextLine(motion_dir + "/Motion/6.txt", currentLine, floatNumbers);
            break;
        case 7:
            read_finish = readNextLine(motion_dir + "/Motion/7.txt", currentLine, floatNumbers);
            break;
        case 8:
            read_finish = readNextLine(motion_dir + "/Motion/8.txt", currentLine, floatNumbers);
            break;
        case 9:
            read_finish = readNextLine(motion_dir + "/Motion/9.txt", currentLine, floatNumbers);
            break;  
        case 10:
            read_finish = readNextLine(motion_dir + "/Motion/10.txt", currentLine, floatNumbers);
            break;
        }

        if (read_finish == -1)
        {
            leg_motor_all.servo_replay_mode++;
            printf("Replay Arm Joint Done2!!!\n");
        }
        else
        {
            for (int i = 0; i < 7; i++)
            {
                if (floatNumbers[i] != 0)
                    robotwb.arm_q_exp_sdk[0][i] = floatNumbers[i] * 57.3;
                if (floatNumbers[i + 7] != 0)
                    robotwb.arm_q_exp_sdk[1][i] = floatNumbers[i + 7] * 57.3;
            }
        }

        if ((ocu.key_a == 1 || ocu.key_ud == -1))
        {
            printf("Replay Arm Joint  Stop2!!!\n");
            leg_motor_all.servo_replay_mode = 0;
            robotwb.arm_control_mode = ARM_JOINT_MODE;
            robotwb.arm_control_sub_mode = ARM_SWING;
            leg_motor_all.slow_arm = 1;
        }
        break;
    case 11:
        if (ocu.key_a == 1 || ocu.key_ud == -1)
        {
            if (box_flag == 1 && 0)
            {
                leg_motor_all.servo_replay_mode++;
            }
            else
            {
                printf("Replay done3!!!\n");
                leg_motor_all.servo_replay_mode = 0;
                robotwb.arm_control_mode = ARM_JOINT_MODE;
                robotwb.arm_control_sub_mode = ARM_SWING;
                leg_motor_all.slow_arm = 1;
            }
        }
        break;
    default:
        leg_motor_all.servo_replay_mode = 0;
        break;
    }
    ocu_x_reg = ocu.key_x;
    ocu_key_reg = ocu.key_st;
    ocu_back_reg = ocu.key_back;
    ocu_a_reg = ocu.key_a;
    ocu_key_b_reg = ocu.key_b;
    ocu_ud_reg = ocu.key_ud;
}

//--------------------------------------------------主步态状态机------------------------------------------------
char sit_down_flag = 0;
float tau_block_init = 10.68; // 3.2
float sdk_input_check = 0;
int get_new_sdk_input = 0;
void locomotion_sfm(float dt)
{
    int i, j;
    char robot_protect = 0;
    static int test_state = 0;
    static char temp_q_rst_flag = 0, temp_err_rst_flag = 0;
    char temp_flag[20] = {0};
    static char q_init_done[20] = {0};
    static float q_init_done_timer[20] = {0};
    static int init = 0;
    static char ocu_key_ud_reg;
    static float timer[10] = {0};
    static char flip_flag = 0;
    static int motor_power_on = 0;
    // printf("key st %d, key back %d, key x %d,key a %d, key b %d, key ud %d\n", ocu.key_st, ocu.key_back, ocu.key_x, ocu.key_a, ocu.key_b, ocu.key_ud);

    if (!init)
    {
        init = 1;
        printf("VMC Param Initing!!!!!!!\n");
        vmc_param_init();
    }

    if ((fabs(sdk.cmd_vx) > 0.01 || fabs(sdk.cmd_vy) > 0.01 || fabs(sdk.cmd_vyaw) > 0.01) && sdk.sdk_mode == 1)
    {
        sdk_input_check += dt;
        if (sdk_input_check > 1)
        {
            get_new_sdk_input = 1;
            sdk_input_check = 0;
            printf("SDK::Input Updated!\n");
        }
    }
    else
        sdk_input_check = get_new_sdk_input = 0;

    switch (gait_ww.state_gait)
    {
    case 0:
        reset_tar_pos(0);
        reset_tar_pos(1);

        if (ocu.key_x || ocu.key_b || get_new_sdk_input)
            timer[0] += dt;
        else
            timer[0] = 0;

        if (timer[0] > 1.0)
        {

            if (leg_motor_all.connect_motor[0] && leg_motor_all.connect_motor[10])
            {
                printf("Motor Initing.....%d %d\n",
                leg_motor_all.connect_motor[0],leg_motor_all.connect_motor[10]);

                if (ocu.key_x == 1)
                    leg_motor_all.motor_en = 1; // 开始能 for leg
                leg_motor_all.servo_en = 1;     // 开始能 for arm
                diag_snapshot_protection(EV_EN_ON, 0, 0, leg_motor_all.motor_en ? 1 : 0, robot_protect);   // 诊断：上使能

                motor_power_on = 1;
                timer[0] = timer[1] = 0;
                vmc_all.param.soft_weight = 1;
                vmc_all.gait_mode = IDLE;
                gait_ww.state_gait++;
                sit_down_flag = 0; // 进站立标志位
                robotwb.beep_state = BEEP_BLDC_ZERO_INIT;
                reset_tar_pos(0);
                reset_tar_pos(1);
                for (i = 0; i < 20; i++)
                { // 复位状态 for smooth
                    leg_motor_all.stiff[i] = leg_motor_all.stiff_init;
                }

                robotwb.arm_control_sub_mode = ARM_DIR_JOINT; //------------dir control for joint
            }
            else
            {
                timer[0] = 0;
                printf("Motor Loss=%d %d\n", leg_motor_all.connect_motor[0], leg_motor_all.connect_motor[10]);
            }
        }
        break;

    case 1: // motor init reset
        timer[0] += dt;

        if (timer[0] > 0.1)
        {
            for (i = 0; i < 20; i++)
            {
                leg_motor_all.q_set[i] = move_joint_to_pos_all(leg_motor_all.q_set[i], leg_motor_all.q_init[i], 5 + timer[0] * 40, dt);        // doghome
                leg_motor_all.q_set_servo[i] = move_joint_to_pos_all(leg_motor_all.q_set_servo[i], leg_motor_all.q_set_servo_init[i], 90, dt); // doghome
            }
        }
        else
        {
            for (i = 0; i < 20; i++)
            { // 复位状态 for smooth
                leg_motor_all.q_set[i] = leg_motor_all.q_now[i];
                leg_motor_all.q_set_servo[i] = leg_motor_all.q_servo[i];
            }
        }

        if (timer[0] > 3.5 && state_pass && 1)
        { // 可强制结束 Lock now angle

            printf("Motor Initing Done All!!\n");
            gait_ww.state_gait++;

            reset_tar_pos(0);
            reset_tar_pos(1);
            robotwb.beep_state = 0;
            for (i = 0; i < 20; i++)
            { // 复位状态 for smooth
                leg_motor_all.stiff[i] = leg_motor_all.stiff_init;
            }
            nav_rx.en_record=1;//auto record doghome
        }
        break;

    case 2: // 步态线程------------------------<<
        gait_switch(dt);

        switch (vmc_all.gait_mode)
        {
        case STAND_RC:
            Gait_Stand_Update(dt);
            break;
        case G_RL:
            switch (vmc_all.rl_model_type)
            {
            case 1:
                Gait_RL_Update_1(dt); // rl_model_type==1
                break;
            case 2:
                Gait_RL_Update_2(dt); // rl_model_type==2
                break;
            //more other rl model
            }
            break;
        case SAFE_HOLD:
            Gait_Safe_Hold_Update(dt);
            break;
        case PROTECT:
            Gait_Protect_Update(dt);
            break;
        case RECOVER:
            Gait_Recovery_Update(dt);
            break;
        default:
            break;
        }
        break;
    }

    robot_protect = safe_check(dt);

    if (robot_protect == 1 && gait_ww.state_gait >= 2)
    {
        diag_snapshot_protection(EV_PROTECT_ENTER, RSN_ROBOT_PROTECT,
                                 leg_motor_all.motor_en ? 1 : 0, 0, robot_protect);   // 诊断：改 gait_mode/motor_en 前
        vmc_all.gait_mode = SOFT;
        vmc_all.falling[0] = 1;
        vmc_all.falling[1] = 0; // timer
        ocu.cmd_robot_state = 99;
#if EN_DAMP_PROTECT == 0
        leg_motor_all.servo_en = 0;
        leg_motor_all.motor_en = 0;

        for (i = 0; i < 20; i++)
        { // 复位状态 for smooth
            leg_motor_all.q_set[i] = leg_motor_all.q_now[i];
            leg_motor_all.q_set_servo[i] = leg_motor_all.q_servo[i];
        }
#endif
        gait_ww.state_gait = 0; // reset main state
        ocu.cmd_robot_state = 0;
        robotwb.arm_control_mode = ARM_JOINT_MODE;
        robotwb.arm_control_sub_mode = ARM_SWING;
        printf("Soft-Mode Interupted::Falling!!! robot_protect=%d\n", robot_protect);
#if EN_DAMP_PROTECT == 1
        Gait_Protect_Active(); // hold current pose
#endif
    }

    {
        // 诊断：断使能三条件并存全部记录，仅在上升沿记一次（不改原 if 判定）
        int c_dvi0 = (spi_rx.connect_dvi == 0);
        int c_key  = (ocu.key_ud <= -1 && ocu_key_ud_reg == 0);
        int c_sbus = (ocu.sbus_power_off && gait_ww.state_gait <= 2);
        int dis_now = (c_dvi0 || c_key || c_sbus) ? 1 : 0;
        static int prev_dis = 0;
        if (dis_now && !prev_dis) {
            int rm = (c_dvi0 ? RSN_CONNECT_DVI0 : 0) |
                     (c_key  ? RSN_KEY_UD : 0) |
                     (c_sbus ? RSN_SBUS_OFF : 0);
            diag_snapshot_protection(EV_DISABLE_POWER, rm, leg_motor_all.motor_en ? 1 : 0, 0, robot_protect);
        }
        prev_dis = dis_now;
    }
    if (spi_rx.connect_dvi == 0 || (ocu.key_ud <= -1 && ocu_key_ud_reg == 0) || (ocu.sbus_power_off && gait_ww.state_gait <= 2))
    { // Disable Power 断使能
        vmc_all.tar_spd.x = vmc_all.tar_spd.y = vmc_all.tar_spd.z = 0;
        vmc_all.param.tar_spd_use_rc.x = vmc_all.param.tar_spd_use_rc.y = vmc_all.param.tar_spd_use_rc.z = 0;
        ocu.cmd_robot_state = 0;
        vmc_all.gait_mode = IDLE;
        leg_motor_all.motor_en = 0;
        leg_motor_all.servo_en = 0;
        if (spi_rx.connect_dvi == 0)
        {
            static int cnt_usb = 0;
            if(cnt_usb++ % 1000 == 0)
                printf("Safety Power Off::USB-Can Loss !!!!!!!\n");
        }
        if (gait_ww.state_gait != 0)
        {
            static int cnt_protect = 0;
            if(cnt_protect++ % 1000 == 0)
                printf("Safety Power Off::Robot_Protect=%d!!!!!!!\n", robot_protect);
        }
        for (i = 0; i < 4; i++)
        {
            reset_current_cmd(i);
        }

        for (i = 0; i < 20; i++)
        { // 复位状态 for smooth
            leg_motor_all.q_set[i] = leg_motor_all.q_now[i];
            leg_motor_all.q_set_servo[i] = leg_motor_all.q_servo[i];
        }
        gait_ww.state_gait = 0; // reset main state
        // reset sdk
        sdk_input_check = get_new_sdk_input = 0;
        if (ocu.key_ud == -1)
            sdk.sdk_mode = 0;

        robotwb.arm_control_mode = ARM_JOINT_MODE;
        robotwb.arm_control_sub_mode = ARM_DIR_JOINT;
    }
    ocu_key_ud_reg = ocu.key_ud;
}

float soft_param[2] = {0.75, 0.6};
float z_init_spd = 2; // 站立初始化速度
float init_end_z = 0;
char gait_switch(float dt) // moshi Remote 主步态切换状态机--------------------------------------------------------
{
    char i;
    static char param_change = 0;
    static char sdk_mode_reg = 0;
    static char stand_switch_trig = 0;
    static float t, t_rst[3], timer[5], t_fall, t_fall_self_right = 0;
    static char state, rst_state, soft_start_state, fall_state, t_um;
    static float couch_z = 0;
    char auto_switch = 0;
    float att_use[3], err[2];
    float tar_acc_cog[3] = {0};
    static float tar_spd_reg[3] = {0};
    static float timer_trot_protect = 0;
    static float timer_auto_switch = 0;
    static float auto_sit_down_t = 0;
    static char auto_sit_down = 0;
    static int safe_hold_cnt = 0;
    static float timer_safe_hold = 0;
    float z_err = 0;

    att_use[ROLr] = vmc_all.att_ctrl[ROLr];
    err[ROLr] = vmc_all.tar_att[ROLr] - att_use[ROLr];

    tar_acc_cog[Xr] = (vmc_all.tar_spd.x - tar_spd_reg[Xr]) / dt;
    tar_acc_cog[Yr] = (vmc_all.tar_spd.y - tar_spd_reg[Yr]) / dt;
    tar_acc_cog[Zr] = (vmc_all.tar_spd.z - tar_spd_reg[Zr]) / dt;

    tar_spd_reg[Xr] = vmc_all.tar_spd.x;
    tar_spd_reg[Yr] = vmc_all.tar_spd.y;
    tar_spd_reg[Zr] = vmc_all.tar_spd.z;
#if 1
    if (ocu.key_back != ocu.key_back_reg && (ocu.cmd_robot_state == 11 || ocu.cmd_robot_state == 18))
    {
        printf("Key hold sleep cnt=%d\n", safe_hold_cnt);
        safe_hold_cnt++;
    }
    if (safe_hold_cnt != 0)
        timer_safe_hold += dt;
    if (timer_safe_hold > 10)
    {
        timer_safe_hold = safe_hold_cnt = 0;
    }
#endif
    //---------------------------OCU 模式-------------------------------
    if (((ocu.connect == 1) || sdk.sdk_mode == 1 || ocu.esp32_connect))
    {
        switch (ocu.cmd_robot_state) // moshi
        {
        case 0:          //
            vmc_reset(); //
            ocu.cmd_robot_state = 1;
            t_fall_self_right = 0;
            param_change = 0;
            vmc_all.unmove = 1;

            printf("Gait Machine Active!\n");
            break;
        case 1: //
            vmc_all.unmove = 1;
            ocu.cmd_robot_state = 2;
            reset_tar_pos(0);
            reset_tar_pos(1);                       //

            vmc_all.gait_mode = STAND_RC;
            Gait_Stand_Active();

            auto_sit_down_t = 0;
            auto_sit_down = 0;
            init_end_z = vmc_all.pos_n.z;
            couch_z = vmc_all.tar_pos.z = robotwb.exp_pos_n.z = init_end_z;
            printf("ST height=%f\n", init_end_z);
#if 1
            for (int i = 0; i < 2; i++) // arm epos reset pose
            {
                robotwb.arm_att_h_exp[i].x = 0;
                robotwb.arm_att_h_exp[i].y = -90.0;
                robotwb.arm_att_h_exp[i].z = 0;
                robotwb.arm_epos_h_exp[i].x = DEFAULT_X; //
                robotwb.arm_epos_h_exp[i].y = DEFAULT_Y; //
                robotwb.arm_epos_h_exp[i].z = DEFAULT_Z; //
            }
#endif
            break;
        case 2:                                       // Stand RC mode-------------------------------
            if (ocu.key_x == 1 && ocu.key_x_reg == 0) // Key-X -> RL
            {
                if ((vmc_all.att[PITr]) < 10)
                {
                    ocu.cmd_robot_state = 18;
                    Gait_RL_Active(1); // RL Tort
                    auto_sit_down = auto_sit_down_t = 0;
                    timer_auto_switch = 0;
                    safe_hold_cnt = 0;
                }
                else
                {
                    printf("ERR:: Gait_RL_Active att pitch too big need small than 10 degree!\n");
                }
            }
            break;
        case 18: // RL Locomotion-------------------------------
            if (ocu.key_ll) //
                vmc_all.tar_pos.z += dt * 0.05;
            if (ocu.key_rr)
                vmc_all.tar_pos.z -= dt * 0.05;

            if (sdk.sdk_mode == 1)
            {
                if (sdk.cmd_z != 0)
                    vmc_all.tar_pos.z = sdk.cmd_z;
                else
                    vmc_all.tar_pos.z += dt * sdk.cmd_vz;
            }

            // V4/V4W/Mini: B/X 键让位给各 rl_*.cpp 内部的动作手势(文件内电平检测),
            // 屏蔽此处的按键沿切换, 否则按 X 会反复重挂 RL 激活、按 B 会切出站立
            // (Mini 没有 stand 模型: Gait_RL_Active(2) 会走 loaded=0 分支直接退出 RL → 行走中摔倒)
            {
#if ROBOT_TINKERV4_ONNX_MJLAB || ROBOT_TINKERV4W_ONNX_MJLAB || ROBOT_MINI_ONNX_MJLAB
                const bool rl_stand_btn_trig = false;
                const bool rl_trot_btn_trig = false;
#else
                const bool rl_stand_btn_trig = (ocu.key_b == 1 && ocu.key_b_reg == 0);
                const bool rl_trot_btn_trig = (ocu.key_x == 1 && ocu.key_x_reg == 0);
#endif

                if ((rl_stand_btn_trig ||
                     (timer_auto_switch > 0.35 && vmc_all.rl_mode_used == 1) ||
                     (sdk.sdk_mode == 1 && sdk.gait_mode == STAND_RC)) &&
                    vmc_all.rl_mode_used != 0)
                {
                    stand_switch_trig = 0;
                    timer_auto_switch = 0;
                    safe_hold_cnt = 0;
                    Gait_RL_Active(2); // RL stand
                }

                if ((rl_trot_btn_trig ||
                     (timer_auto_switch > 0.15 && vmc_all.rl_mode_used == 2) ||
                     (sdk.sdk_mode == 1 && sdk.gait_mode == G_RL)) &&
                    vmc_all.rl_mode_used != 0)
                {
                    timer_auto_switch = 0;
                    safe_hold_cnt = 0;
                    Gait_RL_Active(1); // RL trot
                }
            }

            if (safe_hold_cnt > 4 && 1) // safe hold for sleep
            {
                ocu.cmd_robot_state = 11;
                Gait_Safe_Hold_Active();
                auto_sit_down = auto_sit_down_t = 0;
                timer_auto_switch = 0;
                safe_hold_cnt = 0;
            }

            if (fabs(vmc_all.att_ctrl[ROLr]) > SAFE_ROLL)
                t_fall_self_right += dt;
            else
                t_fall_self_right = 0;

            if (t_fall_self_right > 0.05 && 0)
            {
                Gait_Recovery_Active();
                ocu.cmd_robot_state = 12;
            }
            break;

        case 11:  // safe_hold to RL gait
            if (safe_hold_cnt > 2) // Key-X -> RL
            {
                if ((vmc_all.att[PITr]) < 10)
                {
                    ocu.cmd_robot_state = 18;
                    Gait_RL_Active(1); // RL Tort
                    auto_sit_down = auto_sit_down_t = 0;
                    timer_auto_switch = 0;
                    safe_hold_cnt = 0;
                }
                else
                {
                    printf("ERR:: Gait_RL_Active att pitch too big need small than 10 degree!\n");
                }
            }
            break;
        //-------------------------
        case 12: // 自恢复
          
        
            break;
        //-------------------soft  Key-Y
        case 99:
#if defined(SIM) || EN_DAMP_PROTECT == 0
#ifndef SIM
            // 仿真模式不执行 soft power off
            if (vmc_all.param.soft_weight < 0.5)
                vmc_all.param.soft_weight -= soft_weight[1] * dt;
            else
                vmc_all.param.soft_weight -= soft_weight[0] * dt;

            if (vmc_all.param.soft_weight < 0.02)
            {
                printf("Auto-Power Off!!!\n");
                ocu.key_ud = -2;
            }
            // printf("vmc_all.param.soft_weight=%f\n",vmc_all.param.soft_weight);
            vmc_all.param.soft_weight = limitw(vmc_all.param.soft_weight, 0.0, 0.75);
#endif
#endif
            break;
        }

        if (((ocu.key_ud == -1 && ocu.key_ud_reg == 0)))
        { // Disable Power high-level
            vmc_all.tar_spd.x = vmc_all.tar_spd.y = vmc_all.tar_spd.z = 0;
            vmc_all.param.tar_spd_use_rc.x = vmc_all.param.tar_spd_use_rc.y = vmc_all.param.tar_spd_use_rc.z = 0;
            ocu.cmd_robot_state = 0;
            vmc_all.gait_mode = IDLE;
            sit_down_flag = 0; // 进站立标志位
            init_end_z = fabs(MAX_Z) * 0.36;
            vmc_all.param.soft_weight = 1;

            reset_tar_pos(0);
            reset_tar_pos(1);
            gait_ww.state_gait = 0; // reset main state
            printf("Safe-Mode Interupted!!!\n");
        }

        //================================================
        sdk_mode_reg = sdk.sdk_mode;
        ocu.key_ud_reg = ocu.key_ud;
        ocu.key_lr_reg = ocu.key_lr;
        ocu.key_x_reg = ocu.key_x;
        ocu.key_y_reg = ocu.key_y;
        ocu.key_a_reg = ocu.key_a;
        ocu.key_b_reg = ocu.key_b;
        ocu.key_ll_reg = ocu.key_ll;
        ocu.key_rr_reg = ocu.key_rr;
        ocu.key_st_reg = ocu.key_st;
        ocu.key_back_reg = ocu.key_back;
    }
    return 1;
}
