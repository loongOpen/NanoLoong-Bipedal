#ifndef __BASE_STRUCT_H__
#define __BASE_STRUCT_H__
#include "math.h"

typedef unsigned short uint16_t;
typedef unsigned char  uint8_t;
typedef uint16_t u16;
typedef uint8_t  u8;
typedef signed short int int16_t;
typedef int16_t s16;

//机器人类型/步态常量(值与 control 侧枚举一致)
#define MOCO12_ANYMAL 10
#define M_SAFE 0
#define TROT 1
#define STAND_RC 4
#define STAND_IMU  5
#define LOOP 1

//坐标轴/姿态角索引
#define Xr 0
#define Yr 1
#define Zr 2
#define PITr 0
#define ROLr 1
#define YAWr 2

typedef struct 
{
	float x;
	float y;
	float z;
	float zz;
}END_POS;

typedef struct 
{ 
  float pos_now[3];
	float spd_now[3];
	float acc_now[3];
	float Tsw;//=0.25;
	float leg_dis;//=0.5;
	float leg_h;//=0.25;
	float spd_lift;//=0.8;
	float max_spd;//=leg_dis/Tsw;
	float limit_spd;//= max_spd*4;
  char flag[3];
	float T12;//=Tsw*0.2;
	float T45;//=T12;
	float T23;//=(Tsw-T12*2)/2;
	float T34;//=T23;

	float p1[3],p2[3],p3[3],p4[3],p5[3];
	float v1[3],v2[3],v3[3],v4[3],v5[3];
	float a1[3],a2[3],a3[3],a4[3],a5[3];
	float a12[3],b12[3],g12[3];
	float a23[3],b23[3],g23[3];
	float a34[3],b34[3],g34[3];
	float a45[3],b45[3],g45[3];
}END_PLANNER;

typedef struct 
{
  char id,trig_state,ground_state,invert_knee;
	char q_now_use_tar;
	int invert_knee_epos[2];
	float sita1_off,sita2_off,sita3_off;
	float spd_dj[3];
	float lift_spd,td_spd;
	float delta_h,delta_h_att_off;
	float kp_trig;
	float time_trig;
	float spd_est_cnt;
	END_POS tar_epos,tar_epos_b,tar_epos_n,tar_epos_n_reg,tar_epos_h,tar_epos_h_reg;
	int sita_flag[4],sita_flag_ocu[4];				
	float st_time_used;
	float sw_time_used;
	END_PLANNER end_planner;
}PARAM;

typedef struct 
{
	float l1,l2,l3,l4,r;
	float tar_sita1,tar_sita2,tar_sita3;
	float sita1,sita2,sita3,sita;
	float dsita1,dsita2,dsita3,dsita;
	float sita_reg[3];
	END_POS epos,epos_b,epos_n,epos_reg,epos_regn,epos_vm;
	END_POS spd,spd_n,spd_b,spd_o;
	END_POS tar_epos_h,tar_epos_h_reg,tar_epos,tar_epos_n,tar_spd,tar_pos;
	END_POS st_pos,epos_td_n,epos_lf_n,epos_sw_end_n;
	END_POS epos_td_hn,epos_lf_hn;
	END_POS epos_spdd_n,epos_spdd_b;
	END_POS epos_sw_st_n,epos_sw_st_b;
	END_POS epos_nn;
	END_POS odom_st;
	float tar_h,h,delta_ht;
	float jacobi33[9],ijacobi33[9];
	float jacobi22[4],ijacobi22[4];
	char ground,ground_s,is_touch;
	float ground_force[3];
	float force[3],force_b[3],force_n[3],force_cmd[3];
	int flag_fb,flag_rl;
	float cnt_ss;
	PARAM param;
}VMC;

typedef struct 
{
	float pid_pit[3];
	float pid_rol[3];
	float pid_yaw[3];
	float pid_vx[3];
	float pid_vy[3];
	float pid_posxy[3];
	float pid_posz[3];
	float move_com_off[2];
	float move_att_off[2];
	float leg_off[2];
	float side_off[2],side_off_stand[2],side_off_walk[2];
	float stance_xy_kp[2];
	float stance_zoff_kp;
	float stance_time[2];
	float swing_hight;
	float swing_spdkp[2];
	float posz_idle[3];
	float slip_p[3];
	float ground_seek_spd;
}PARAM_VMC;

typedef struct 
{
	PARAM_VMC param_vmc,param_vmc_default;
	float test_pos_flt[3],test_att_flt[3];
	int leg_dof;
	int leg_type;
	int robot_type;
	int dj_type;
	int rc_type;
	int robot_mode;
	float sw_com_off[3];
	float cof_off_all[4];
	float end_sample_dt;
	float gain_control_x,move_check_x;
	float safe_sita[3];
	END_POS gait_sw_end_reg_n[4];
	char trot_sw_end_flag[4];
	char param_save,cmd_use_ocu,send_mask;
	char stand_trot_switch_flag;
	char stand_switch_flag[2];
	char stand_switch_cnt[2];
	float ground_force[4][3];
	float encoder_spd[2];
	float cog_off_use[4];
	END_POS tar_spd_use[2],tar_spd_use_rc;
	float MAX_Z,MIN_Z,MAX_X,MIN_X,MAX_Y,MIN_Y,MAX_PIT,MAX_ROL,MAX_YAW;
	char en_gait_switch,en_fall_protect;
	char have_cmd,have_cmd_rc[2],have_cmd_sdk[2][4],en_sdk;
	char control_mode,rc_mode[2];
	char cal_flag[5];
	char smart_control_mode[3];//pos/spd   high  att/rad
	int key[10];
	int rc_input[10];
}PARAM_ALL;

typedef struct 
{
	u8 key_right;		 
	float version[2];
	char your_key[3];
	int lisence_test[3];
	int your_key_all;
	int board_id[4]; 
	int gait_mode, gait_mode_reg;
	float sita_test[5];
	//---------------------------------------
	char trot_state,trot_phase;
	u8 ground[2][4];
	END_POS tar_pos,tar_spd,tar_spd_rc;
	float tar_att[3],tar_att_rate[3],tar_att_off[3],tar_att_bias[3],ground_off[2];
	//------------------------------------------
	float kp_trig[2];
	float cog_off[6],off_leg_dis[3];
	//
  float l1,l2,l3,l4,W,H,mess;
	float gait_time[4];
	float gait_alfa;//0~1
	float delay_time[3],gait_delay_time,stance_time,stance_time_auto;
	//
	float att_trig[4],att_ctrl[4],att_rate_trig[3],att_rate_ctrl[3],att[3],att_rate[3],att_vm_b[3],att_vm[3],att_rate_vm[3],att_vmo[3],acc[4];
	float ground_att[3],ground_att_est[3],ground_att_cmd[3];
	float body_spd[4];
	END_POS pos,pos_n,pos_n_fp,pos_vm_leg,pos_vm_leg_n;
	END_POS cog_pos_n,zmp_pos_n,cog_spd_n,zmp_spd_n;
	
	END_POS spd,spd_n;
	END_POS acc_n,acc_b;
	
	END_POS odom_st,ankle_pos_n[4];
	float yaw_force,exp_yaw_rate;
	float Rb_n[3][3];
	float Rn_b[3][3];
	float acc_norm;
	char ground_num,ground_num_touch,leg_power,power_state;
	char use_ground_sensor_new;
	u8 err,unmove,hand_hold,fall,fly,fall_self;
	PARAM_ALL param;
}VMC_ALL;

extern VMC vmc[4];
extern VMC_ALL vmc_all;

typedef struct{
 char en_record;
}_RECORD;

typedef struct{
	char connect;
	int loss_cnt;
	char mode;
	char up_mode;
	float rc_spd_b[3],rc_rate_b[3];
	
	char cmd_robot_state;
	float rc_spd_w[2],rc_att_w[2],rate_yaw_w;
	int key_ud,key_lr,key_x,key_y,key_a,key_b,key_ll,key_rr,key_st,key_back,key_ud_reg,key_lr_reg,key_x_reg,key_y_reg,key_a_reg,key_b_reg,key_ll_reg,key_rr_reg,key_st_reg,key_back_reg;
	float curve[20];
	
	char sbus_conncect;
	char sbus_power_sw,sbus_power_sw_reg;
	int sbus_rc_main[4];
	int sbus_rc_main_reg[4];
	int sbus_mode,sbus_mode_reg;
	int sbus_mode_e,sbus_mode_e_reg;
	float sbus_height,sbus_height_reg;
	int sbus_aux[4];
	int sbus_aux_reg[4];

    int vr_connect;
    int vr_record;
    int vr_play;
    int vr_enable;
    float vr_l_arm[8];
    float vr_r_arm[8];
    float vr_head[3];
    float vr_body[4];
    float vr_vel[3];
    int vr_key[4];
  _RECORD record;
}_OCU;
extern _OCU ocu;

typedef struct 
{
  float x;
	float y;
	float z;
}xyz_f_t;

typedef struct 
{ 
	s16 x;
	s16 y;
	s16 z;

}xyz_s16_t;

typedef struct 
{ 
	char Acc_CALIBRATE;
	char Gyro_CALIBRATE;
	char Cali_3d;
    xyz_s16_t Acc_I16;
	xyz_s16_t Gyro_I16;
	xyz_f_t imu_pos;
	xyz_f_t imu_att;
	xyz_f_t gps_pos;
	xyz_f_t Acc;
	xyz_f_t Acc_rt;
	xyz_f_t Gyro;
	xyz_f_t Gyro_deg;
	xyz_f_t Gyro_deg_rt;
	xyz_f_t Mag,Mag_rt,Mago,Mago_rt;
	xyz_f_t Acc_Offset;
	xyz_f_t Acc_Scale;
	xyz_f_t Gyro_Offset;
	xyz_f_t Gyro_Scale;
	xyz_f_t Gyro_Auto_Offset;
	xyz_f_t Gain_3d;
	xyz_f_t Off_3d;
 	char Mag_CALIBRATE,Mag_Have_Param,Mag_ERR,Mag_update;
	xyz_s16_t Mag_Adc,Mag_Adc_o;			//采样值
	xyz_f_t   Mag_Offset,Mag_Offseto;		//偏移值
	xyz_f_t   Mag_Offset_c,Mag_Offset_co;		//偏移值
	xyz_f_t   Mag_Gain,Mag_Gaino;		//偏移值
	xyz_f_t 	Mag_Gain_c,Mag_Gain_co;			//比例缩放	
	xyz_f_t 	Mag_Val,Mag_Val_t,Mag_Valo,Mag_Val_to;			//纠正后的值
	float hmlOneMAG,hmlOneACC;
  float Yaw_Mag;
	float Ftempreature;
}_MEMS;

extern _MEMS mems;

//-----------------------------------------------------------------
typedef struct {
char connect;
int loss_cnt;
char ros_connect;
char mode;
char mode_ros;
char power_off;
char gait_mode;
float rc_spd_cmd[3];
float rc_pos_cmd[3];
float rc_att_cmd[3];
float rc_att_rate_cmd[3];
}_SDK;

extern _SDK moco_sdk;

void simple_test(float dt);
#endif 
