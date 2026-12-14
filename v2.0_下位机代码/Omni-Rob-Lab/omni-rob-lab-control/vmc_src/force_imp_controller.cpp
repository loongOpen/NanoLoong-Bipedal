#include "can.h"
#include "locomotion_header.h"
#include "gait_math.h"
// ===== 轨迹整形（带 dt 保护、梯形积分、统一差分、抗尖峰）=====
float q_last[2][7];
float dq_last[2][7];
float q_out_last[2][7];
float ddq_last[2][7];
float dq_pre_filt_last[2][7];

void smooth_ik(const float q_out[7], float q_cmd[7], float dt, const int arm) {
    for (int i = 0; i < 7; ++i) {
        // 1. 差分算速度
        float dq = (q_out[i] - q_last[arm][i]) / dt;

        // 2. 限幅 (防止速度过大)
        float dq_max = 90.0f * M_PI/180.0f; // 提高上限一点
        if (dq > dq_max) dq = dq_max;
        if (dq < -dq_max) dq = -dq_max;

        // 3. 梯形积分 (用当前速度 dq 和上一次速度 dq_last 的平均值积分)
        q_cmd[i] = q_last[arm][i] + 0.5f * (dq + dq_last[arm][i]) * dt;

        // 4. 更新状态
        q_last[arm][i] = q_cmd[i];
        dq_last[arm][i] = dq;
    }
}

void init_smooth_ik(void) {
    for (int arm = 0; arm < 2; arm++)
    {
        for (int i = 0; i < 7; i++) {
            q_last[arm][i] = robotwb.arm_q[arm][i]; // 用实际位置初始化
            q_out_last[arm][i] = robotwb.arm_q[arm][i];
            dq_last[arm][i] = 0.0f;     // 初速度设为0
            ddq_last[arm][i] = 0.0f;
            dq_pre_filt_last[arm][i] = 0.0f;
        }
    }
}

void ik_hip_protect(END_POS* eepos)
{
    if(eepos->x<0.1)
        eepos->x=0.1;
    if(eepos->x>0.4)
        eepos->x=0.4;
    if(eepos->y>0.4)
        eepos->y=0.4;
    if(eepos->y<-0.25)
        eepos->y=-0.25;
    if(eepos->z>0.0)
        eepos->z=0.0;
    if(eepos->z<-0.36)
        eepos->z=-0.36;
}

void force_control_and_dis_rl(float dt) // 底层==>位力混控制  强化学习！！
{
    int i=0;
    // Tinker 系列（V2/V3/V4 双足/V4W 轮足）电机都落在 can0/can1 的 0-7 与 10-17 通道，
    // 上肢走 20 通道的伺服低通，共用同一条输出通路 set_motor_t_tinker。
    // ⚠ 缺本分支时 RL 算完也不会下发任何电机指令，且全程静默无报错。
    if (robotwb.type == TINKER || robotwb.type == TINKERV3 ||
        robotwb.type == TINKER_V4 || robotwb.type == TINKER_V4W)
        set_motor_t_tinker(i,dt); // CAN底层输出赋值
    else if (robotwb.type == RL_BOY)
        set_motor_t_rlboy(i,dt); // CAN底层输出赋值值
    else if (robotwb.type == LING_LOONG)
        set_motor_t_rl_lite(i,dt); // CAN底层输出赋值
    else
    {
        // 本函数按控制周期高频调用，未知机型只报一次，避免刷屏
        static int warn_once = 0;
        if (!warn_once)
        {
            warn_once = 1;
            printf("[WARN] force_control_and_dis_rl: unknown robotwb.type=%d, no motor output path!\n", (int)robotwb.type);
        }
    }
}

void force_control_and_dis_arm(float dt)//底层==>位力混控制 for ARM
{
    float kp_gain[2]={0.01,0.01};
    float kp_gain_pos[3]={0.01,0.01,0.01};
    float kp_gain_att[3]={0.01,0.01,0.01};
    static int slow_flag=0;
    static float slow_timer=0;
    static float rst_force_reset[2]={0};

    if(slow_flag==1){
        slow_timer+=dt;
        kp_gain_pos[0]=0.05;
        kp_gain_pos[1]=0.05;
        kp_gain_pos[2]=0.05;
        kp_gain_att[0]=0.05;
        kp_gain_att[1]=0.05;
        kp_gain_att[2]=0.05;

        if(slow_timer>6){
            slow_timer=0;
            slow_flag=0;
            printf("Force slow- Finish !!!!!!!!!!!!\n");
        }
    }

    if(gait_ww.state_gait==2&&robotwb.arm_control_mode==ARM_POS_MODE){//--------------IK pose mode
        for(int i=0;i<2;i++){
           if( !robotwb.reset_arm[i]){//------------------
               kp_gain_pos[0]=1.0;
               kp_gain_pos[1]=1.0;
               kp_gain_pos[2]=1.0;
               kp_gain_att[0]=1.0;
               kp_gain_att[1]=1.0;
               kp_gain_att[2]=1.0;
           }else{
               kp_gain_pos[0]=0.01;
               kp_gain_pos[1]=0.01;
               kp_gain_pos[2]=0.01;
               kp_gain_att[0]=0.01;
               kp_gain_att[1]=0.01;
               kp_gain_att[2]=0.01;
           }

            if( robotwb.arm_control_sub_mode == ARM_SDK_POS&&vmc_all.gait_mode!=SOFT_ARM)//-------------sdk input epos quest or VLA ****
            {
                float gain_all=3.0;//3.0
                kp_gain_pos[0]=0.1*gain_all;
                kp_gain_pos[1]=0.1*gain_all;
                kp_gain_pos[2]=0.1*gain_all;
                kp_gain_att[0]=0.1*gain_all;
                kp_gain_att[1]=0.1*gain_all;
                kp_gain_att[2]=0.1*gain_all;

                robotwb.arm_epos_h_exp[i].x=robotwb.arm_epos_h_exp_sdk[i].x;
                robotwb.arm_epos_h_exp[i].y=robotwb.arm_epos_h_exp_sdk[i].y;
                robotwb.arm_epos_h_exp[i].z=robotwb.arm_epos_h_exp_sdk[i].z;
                robotwb.arm_att_h_exp[i].x=robotwb.arm_att_b_exp_sdk[i].x;
                robotwb.arm_att_h_exp[i].y=robotwb.arm_att_b_exp_sdk[i].y;
                robotwb.arm_att_h_exp[i].z=robotwb.arm_att_b_exp_sdk[i].z;

                robotwb.cap_set[i]=LIMIT(robotwb.cap_set_sdk[i],0,1);
            }

            ik_hip_protect(&robotwb.arm_epos_h_exp[i]);
            //IK output
            if(robotwb.reset_arm[i]){
                rst_force_reset[i]+=dt;
                float dis=sqrt(pow(robotwb.arm_epos_h_exp[i].x-robotwb.arm_epos_h[i].x,2)
                               +pow(robotwb.arm_epos_h_exp[i].y-robotwb.arm_epos_h[i].y,2));
                if(dis<0.01||rst_force_reset[i]>7){
                    rst_force_reset[i]=0;
                    robotwb.reset_arm[i]=0;
                    printf("Rearm_att_b_expset done!\n");
                }
            }

            robotwb.arm_epos_h_exp_flt[i].x+=LIMIT(robotwb.arm_epos_h_exp[i].x-robotwb.arm_epos_h_exp_flt[i].x,-0.1,0.1)*kp_gain_pos[0];
            robotwb.arm_epos_h_exp_flt[i].y+=LIMIT(robotwb.arm_epos_h_exp[i].y-robotwb.arm_epos_h_exp_flt[i].y,-0.1,0.1)*kp_gain_pos[1];
            robotwb.arm_epos_h_exp_flt[i].z+=LIMIT(robotwb.arm_epos_h_exp[i].z-robotwb.arm_epos_h_exp_flt[i].z,-0.1,0.1)*kp_gain_pos[2];
#if 0
      printf("arm_l:%f %f %f|%f %f %f\n",robotwb.arm_epos_h_exp_flt[0].x,
              robotwb.arm_epos_h_exp_flt[0].y,robotwb.arm_epos_h_exp_flt[0].z,
              robotwb.arm_att_h_exp_flt[0].x,robotwb.arm_att_h_exp_flt[0].y,
              robotwb.arm_att_h_exp_flt[0].z);
      printf("arm_r:%f %f %f|%f %f %f\n",robotwb.arm_epos_h_exp_flt[1].x,
              robotwb.arm_epos_h_exp_flt[1].y,robotwb.arm_epos_h_exp_flt[1].z,
              robotwb.arm_att_h_exp_flt[1].x,robotwb.arm_att_h_exp_flt[1].y,
              robotwb.arm_att_h_exp_flt[1].z);
#endif
            robotwb.arm_att_h_exp_flt[i] = rpyStepTowardsSlerp_ZYX(robotwb.arm_att_h_exp_flt[i], robotwb.arm_att_h_exp[i]);

            END_POS end_pos;
            end_pos.x=robotwb.arm_epos_h_exp_flt[i].x;
            end_pos.y=robotwb.arm_epos_h_exp_flt[i].y;
            end_pos.z=robotwb.arm_epos_h_exp_flt[i].z+robotwb.base_z;
            END_POS end_att;

            end_att.x=robotwb.arm_att_h_exp_flt[i].x/57.3;
            end_att.y=robotwb.arm_att_h_exp_flt[i].y/57.3;
            end_att.z=robotwb.arm_att_h_exp_flt[i].z/57.3;
//            printf("ik_p:%.2f %.2f %.2f\n",end_pos.x,end_pos.y,end_pos.z);
//            printf("ik_a:%.2f %.2f %.2f\n",end_att.x*57.3,end_att.y*57.3,end_att.z*57.3);

            float q_cmd[7]={0};
            float q_out[7]={0};
            float arm_angle=-0.5;//in rad bixingjiao

            ik_rbdl7(end_pos,end_att,arm_angle,robotwb.arm_q, q_out,i);
            smooth_ik(q_out, q_cmd, dt, i);

            robotwb.arm_q_exp[i][0] = q_cmd[0]*57.3;//
            robotwb.arm_q_exp[i][1] = q_cmd[1]*57.3;//
            robotwb.arm_q_exp[i][2] = q_cmd[2]*57.3;//
            robotwb.arm_q_exp[i][3] = q_cmd[3]*57.3;//
            robotwb.arm_q_exp[i][4] = q_cmd[4]*57.3;//
            robotwb.arm_q_exp[i][5] = q_cmd[5]*57.3;//
            robotwb.arm_q_exp[i][6] = q_cmd[6]*57.3;//
          }
    }
    else
    {
        init_smooth_ik();
    }
}
