#include "locomotion_header.h"
#include "math.h"
#include "gait_math.h"

//正运动学7Dof Arm
char estimate_end_state_7dof(char arm,float dt)//
{

    float q_in[7];
    END_POS end_pos_now,end_att_now;
    q_in[0]=robotwb.arm_q[arm][0];//in rad read from hardware
    q_in[1]=robotwb.arm_q[arm][1];
    q_in[2]=robotwb.arm_q[arm][2];
    q_in[3]=robotwb.arm_q[arm][3];
    q_in[4]=robotwb.arm_q[arm][4];
    q_in[5]=robotwb.arm_q[arm][5];
    q_in[6]=robotwb.arm_q[arm][6];

    fk_rbdl7(q_in, &end_pos_now, &end_att_now);

#if 1
    static int cnt_p=0;
    if(cnt_p++>250&&1&&arm==1){cnt_p=0;
        // printf("rbl:pos=x=%.3f y=%.3f z=%.3f| att=x=%.3f y=%.3f z=%.3f\n",end_pos_now.x,end_pos_now.y,end_pos_now.z,end_att_now.x*57.3,end_att_now.y*57.3,end_att_now.z*57.3);
        // printf("q_now:%.1f %.1f %.1f %.1f %.1f %.1f %.1f\n",q_in[0]*57.3,q_in[1]*57.3,q_in[2]*57.3,q_in[3]*57.3,q_in[4]*57.3,q_in[5]*57.3,q_in[6]*57.3);
       // printf("   :%f %f %f\n",end_att_now.x,end_att_now.y,end_att_now.z);
//        printf("Down:robotwb.arm_base_tau=%f %f\n",
//               robotwb.arm_base_tau[0],robotwb.arm_base_tau[1]);
    }
#endif
    if(end_att_now.x<-90)
        end_att_now.x=180+end_att_now.x;
    if(end_att_now.y>90)
        end_att_now.y=180-end_att_now.y;
    if(end_att_now.y<-90)
        end_att_now.y=-(180+end_att_now.y);
    end_pos_now.z-=robotwb.base_z;

    robotwb.arm_epos_h[arm]=end_pos_now;
    robotwb.arm_att_h[arm]=end_att_now;

//    printf("att %f %f %f\n",end_att_now.x,end_att_now.y,end_att_now.z);
//    printf("pos %f %f %f\n",end_pos_now.x,end_pos_now.y,end_pos_now.z);
    robotwb.arm_epos_b[arm].x=robotwb.arm_epos_h[arm].x+robotwb.tf_b2h.x;
    robotwb.arm_epos_b[arm].y=robotwb.arm_epos_h[arm].y+robotwb.tf_b2h.y;
    robotwb.arm_epos_b[arm].z=robotwb.arm_epos_h[arm].z+robotwb.tf_b2h.z;

    float dis[2];
    dis[arm]=sqrt(robotwb.arm_epos_b[arm].x*robotwb.arm_epos_b[arm].x
                  +robotwb.arm_epos_b[arm].y*robotwb.arm_epos_b[arm].y);
    dis[arm]=dead(dis[arm],0.35);

    robotwb.arm_att_h[arm]=end_att_now;
    robotwb.arm_att_b[arm]=robotwb.arm_att_h[arm];
    robotwb.arm_att_n[arm]=robotwb.arm_att_b[arm];

    robotwb.arm_epos_n[arm].x = robotwb.Rb_n_noyaw[0][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n_noyaw[0][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n_noyaw[0][2] * robotwb.arm_epos_b[arm].z;
    robotwb.arm_epos_n[arm].y = robotwb.Rb_n_noyaw[1][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n_noyaw[1][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n_noyaw[1][2] * robotwb.arm_epos_b[arm].z;
    robotwb.arm_epos_n[arm].z = robotwb.Rb_n_noyaw[2][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n_noyaw[2][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n_noyaw[2][2] * robotwb.arm_epos_b[arm].z;

    robotwb.arm_epos_ny[arm].x = robotwb.Rb_n[0][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n[0][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n[0][2] * robotwb.arm_epos_b[arm].z;
    robotwb.arm_epos_ny[arm].y = robotwb.Rb_n[1][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n[1][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n[1][2] * robotwb.arm_epos_b[arm].z;
    robotwb.arm_epos_ny[arm].z = robotwb.Rb_n[2][0] * robotwb.arm_epos_b[arm].x
            + robotwb.Rb_n[2][1] * robotwb.arm_epos_b[arm].y
            + robotwb.Rb_n[2][2] * robotwb.arm_epos_b[arm].z;

#if 0
    printf("pos  hx=%.2f hy=%.2f hz=%.2f\n",  robotwb.arm_epos_h.x, robotwb.arm_epos_h.y, robotwb.arm_epos_h.z);
    printf("body bx=%.2f by=%.2f bz=%.2f\n",  robotwb.arm_epos_b.x,robotwb.arm_epos_b.y,robotwb.arm_epos_b.z);
    printf("n    nx=%.2f ny=%.2f nz=%.2f\n",  robotwb.arm_epos_n.x,robotwb.arm_epos_n.y,robotwb.arm_epos_n.z);
    printf("ny   nx=%.2f ny=%.2f nz=%.2f\n",  robotwb.arm_epos_ny.x,robotwb.arm_epos_ny.y,robotwb.arm_epos_ny.z);
#endif
    static float spd_est_cnt=0;
    float end_sample_dt=0.005;
    spd_est_cnt+=dt;

    if (spd_est_cnt > end_sample_dt) {
        float d_x = (robotwb.arm_epos_h[arm].x - robotwb.arm_epos_h_reg[arm].x) / spd_est_cnt;
        float d_y = (robotwb.arm_epos_h[arm].y - robotwb.arm_epos_h_reg[arm].y) / spd_est_cnt;
        float d_z = (robotwb.arm_epos_h[arm].z - robotwb.arm_epos_h_reg[arm].z) / spd_est_cnt;

        robotwb.arm_vpos_h[arm].x = LIMIT(d_x, -5, 5);
        robotwb.arm_vpos_h[arm].y = LIMIT(d_y, -5, 5);
        robotwb.arm_vpos_h[arm].z = LIMIT(d_z, -5, 5);
        robotwb.arm_epos_h_reg[arm].x = robotwb.arm_epos_h[arm].x;
        robotwb.arm_epos_h_reg[arm].y = robotwb.arm_epos_h[arm].y;
        robotwb.arm_epos_h_reg[arm].z = robotwb.arm_epos_h[arm].z;
        spd_est_cnt = 0;
    }

    DigitalLPF(robotwb.arm_vpos_h[arm].x, &robotwb.arm_vpos_h_flt[arm].x, 200, dt);
    DigitalLPF(robotwb.arm_vpos_h[arm].y, &robotwb.arm_vpos_h_flt[arm].y, 200, dt);
    DigitalLPF(robotwb.arm_vpos_h[arm].z, &robotwb.arm_vpos_h_flt[arm].z, 200, dt);

    robotwb.arm_vpos_b[arm]=robotwb.arm_vpos_h_flt[arm];

    robotwb.arm_vpos_n[arm].x = robotwb.Rb_n_noyaw[0][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n_noyaw[0][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n_noyaw[0][2] * robotwb.arm_vpos_b[arm].z;
    robotwb.arm_vpos_n[arm].y = robotwb.Rb_n_noyaw[1][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n_noyaw[1][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n_noyaw[1][2] * robotwb.arm_vpos_b[arm].z;
    robotwb.arm_vpos_n[arm].z = robotwb.Rb_n_noyaw[2][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n_noyaw[2][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n_noyaw[2][2] * robotwb.arm_vpos_b[arm].z;

    robotwb.arm_vpos_ny[arm].x = robotwb.Rb_n[0][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n[0][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n[0][2] * robotwb.arm_vpos_b[arm].z;
    robotwb.arm_vpos_ny[arm].y = robotwb.Rb_n[1][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n[1][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n[1][2] * robotwb.arm_vpos_b[arm].z;
    robotwb.arm_vpos_ny[arm].z = robotwb.Rb_n[2][0] * robotwb.arm_vpos_b[arm].x
            + robotwb.Rb_n[2][1] * robotwb.arm_vpos_b[arm].y
            + robotwb.Rb_n[2][2] * robotwb.arm_vpos_b[arm].z;
#if 0
    printf("vel  hx=%.2f hy=%.2f hz=%.2f\n",  robotwb.arm_vpos_h.x, robotwb.arm_vpos_h.y, robotwb.arm_vpos_h.z);
    printf("body bx=%.2f by=%.2f bz=%.2f\n",  robotwb.arm_vpos_b.x,robotwb.arm_vpos_b.y,robotwb.arm_vpos_b.z);
    printf("n    nx=%.2f ny=%.2f nz=%.2f\n",  robotwb.arm_vpos_n.x,robotwb.arm_vpos_n.y,robotwb.arm_vpos_n.z);
    printf("ny   nx=%.2f ny=%.2f nz=%.2f\n",  robotwb.arm_vpos_ny.x,robotwb.arm_vpos_ny.y,robotwb.arm_vpos_ny.z);
#endif

#if EN_ROTATE_END_COMPASS_EST&&1//旋转速度补偿
    Vect3 Hip_b;
    Vect3 com;
    com.x = com.y = com.z = 0;
    Hip_b.x = com.x - robotwb.arm_epos_b[arm].x;
    Hip_b.y = com.y - robotwb.arm_epos_b[arm].y;
    Hip_b.z = com.z - robotwb.arm_epos_b[arm].z;

    Vect3 w_b;
    w_b.x = vmc_all.att_rate_trig[ROLr] * 0.0173 * 1;
    w_b.y = vmc_all.att_rate_trig[PITr] * 0.0173 * 1;
    w_b.z = vmc_all.att_rate_trig[YAWr] * 0.0173 * 1;
    float w_cross_b[3][3] = { 0 };
     vect3_2_cross(w_b, w_cross_b);
    Vect3 hip_rotate_spd_b, hip_rotate_spd_n;

    matrx33_mult_vect3(w_cross_b, Hip_b, &hip_rotate_spd_b);
    converV_b_to_n(hip_rotate_spd_b.x, hip_rotate_spd_b.y, hip_rotate_spd_b.z,
        &hip_rotate_spd_n.x, &hip_rotate_spd_n.y, &hip_rotate_spd_n.z);//转换速度直接输出到IMP  控制频率不够目前？？

    robotwb.arm_vpos_n[arm].x -= hip_rotate_spd_n.x;
    robotwb.arm_vpos_n[arm].y -= hip_rotate_spd_n.y;
    robotwb.arm_vpos_n[arm].z -= hip_rotate_spd_n.z;
#endif

    //head pose
    END_POS head_att_off_h,head_att_off;
    head_att_off_h.x=robotwb.head_tf_h2head.zz;
    head_att_off_h.y=0;
    head_att_off_h.z=0;
    float att_rt_head[3];
    att_rt_head[0]=0;
    att_rt_head[1]=robotwb.head_att_exp[1];//pitch
    att_rt_head[2]=robotwb.head_att_exp[0];//yaw
    converV_n_to_b_w_yaw_temp(att_rt_head,
            head_att_off_h.x,head_att_off_h.y,head_att_off_h.z,
            &head_att_off.x,&head_att_off.y,&head_att_off.z);
   // printf("headp=%f %f %f\n",head_att_off.x,head_att_off.y,head_att_off.z);
    robotwb.head_pos_h.x=robotwb.head_tf_h2head.x+head_att_off.x;
    robotwb.head_pos_h.y=robotwb.head_tf_h2head.y+head_att_off.y;
    robotwb.head_pos_h.z=robotwb.head_tf_h2head.z+head_att_off.z+robotwb.arm_base_height[robotwb.head_arm_sel];

    robotwb.head_pos_b.x=robotwb.head_pos_h.x+robotwb.tf_b2h.x;
    robotwb.head_pos_b.y=robotwb.head_pos_h.y+robotwb.tf_b2h.y;
    robotwb.head_pos_b.z=robotwb.head_pos_h.z+robotwb.tf_b2h.z;

    robotwb.head_pos_n.x = robotwb.Rb_n[0][0] * robotwb.head_pos_b.x
            + robotwb.Rb_n[0][1] * robotwb.head_pos_b.y
            + robotwb.Rb_n[0][2] * robotwb.head_pos_b.z;
    robotwb.head_pos_n.y = robotwb.Rb_n[1][0] * robotwb.head_pos_b.x
            + robotwb.Rb_n[1][1] * robotwb.head_pos_b.y
            + robotwb.Rb_n[1][2] * robotwb.head_pos_b.z;
    robotwb.head_pos_n.z = robotwb.Rb_n[2][0] * robotwb.head_pos_b.x
            + robotwb.Rb_n[2][1] * robotwb.head_pos_b.y
            + robotwb.Rb_n[2][2] * robotwb.head_pos_b.z;

    return 0;
}


