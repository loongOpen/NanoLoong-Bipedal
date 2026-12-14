#ifndef __BASE_STRUCT_H__
#define __BASE_STRUCT_H__
#include "math.h"
#include <stdint.h>

// 机器人选择
#define ROBOT_RLBOYV2_ONNX_MJLAB 0 // 0.8m 半身        足端1自由度
#define ROBOT_RLBOYV3_ONNX_MJLAB 0 // 1.2m 半身 18Dof  足端2自由度

#define ROBOT_LINGLOONG 0          // 灵龙 14DOF 马拉松版本
#define ROBOT_LINGLOONG_ONNX_MJLAB 0 // 灵龙2.0 带腰部

#define ROBOT_TINKERV3_ONNX 0 // Himloco isacc gym
#define ROBOT_TINKERV3_ONNX_MJLAB 0 //OpenDoll 
#define ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB 0 //OpenDoll att temp obs

#define ROBOT_TINKERV4_ONNX_MJLAB  1 // 双足
#define ROBOT_TINKERV4W_ONNX_MJLAB 0 // 轮足

#define ROBOT_MINI_ONNX_MJLAB      0 // 全身双足
// 机型宏互斥自检：gait_src 下每个 rl_*.cpp 都整体被 #if ROBOT_XXX 包裹，且各自都定义了
// 同名的全局符号（onnx / id_list / Gait_RL_Active / Gait_RL_Update_1..2 ...），
// 同时打开两个宏会在链接期报重复定义，因此必须且只能有一个置 1。
#if (ROBOT_RLBOYV2_ONNX_MJLAB + ROBOT_RLBOYV3_ONNX_MJLAB + \
     ROBOT_LINGLOONG + ROBOT_LINGLOONG_ONNX_MJLAB + \
     ROBOT_TINKERV3_ONNX + ROBOT_TINKERV3_ONNX_MJLAB + ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB + \
     ROBOT_TINKERV4_ONNX_MJLAB + ROBOT_TINKERV4W_ONNX_MJLAB + \
     ROBOT_MINI_ONNX_MJLAB) > 1
#error "多个 ROBOT_xxx 机型宏同时置 1：请在 vmc_inc/base_struct.h 中只保留一个为 1"
#endif

// 共享内存定义
#define MAX_MEM_CHANNELS 6// 共享内存通道：0~3 普通电机，4~5 特殊执行器
#define MAX_MEM_CHANNLE  8//for share memory max-channle=*4  should same to control task!!! same to MAX_MOTOR_NUM

#define EN_DAMP_PROTECT 0
// robot type （与 Param/param_robot.yaml 的 robot_param.type 数值一一对应）
#define TINKER       0
#define TINKERV3     1
#define RL_BOY       2
#define LING_LOONG   3
#define LING_LOONG_H 4
#define TINKER_V4    5 // TinkerV4 双足 mjlab
#define TINKER_V4W   6 // TinkerV4W 轮足 mjlab
// arm reset pose
#define DEFAULT_X 0.25
#define DEFAULT_Y -0.05
#define DEFAULT_Z -0.25
//--------------------------------VMC库宏定义----------------------------------
#define MIN_SPD_ST 0.003
#define MIN_SPD_ST_RAD 1
#define MAX_FSPD 0.58 // m/s
//-------------------------------机器人物理参数----------------------
#define SAFE_PITCH 60
#define SAFE_ROLL 60
#define SAFE_T 0.10 // s
//-----------------------------------------数学参数--------------------
#define PI 3.14159267
#define DEG_TO_RAD PI / 180

// 坐标/姿态索引
#define Xr 0
#define Yr 1
#define Zr 2
#define PITr 0
#define ROLr 1
#define YAWr 2

// 通用类型别名（基于 stdint.h）
typedef uint16_t u16;
typedef uint8_t u8;
typedef int8_t s8;
typedef int16_t s16;

extern float MAX_SPD, MAX_SPD_X, MAX_SPD_Y, MAX_SPD_RAD, MIN_Z, MAX_Z, MIN_X, MAX_X, MIN_Y, MAX_Y;

typedef struct
{
  float x;
  float y;
  float z;
} Vect3;

typedef struct
{
  float x;
  float y;
  float z;
  float zz;
} END_POS;

enum Gait_mode
{
  IDLE = 0,
  STAND_RC,
  RECOVER,
  G_RL,
  SOFT,
  SOFT_ARM,
  SAFE_HOLD,
  PROTECT
};

enum Leg_type
{
  PARALE = 0,
  LOOP,
  PARALE_LOOP
};

typedef struct
{
  int leg_dof;
  enum Leg_type leg_type;
  float soft_weight;

  char stand_trot_switch_flag;
  char stand_switch_flag[2];
  char stand_switch_cnt[2];

  END_POS tar_spd_use_rc;
  float MAX_PIT, MAX_ROL, MAX_YAW;
  char have_cmd_rc[2];
} PARAM_ALL;

typedef struct
{
  char rl_mode_used;
  int gait_mode;
  int reset_trot_flag;
  int falling[2];
  //------------------------------------------
  float l1, l2, W, H, mess;
  float att_trig[4], att_ctrl[4], att_rate_trig[3], att_rate_ctrl[3], att[3];
  float att_rate[3], att_vm_b[3], att_rate_vm[3];
  float ground_att_est[3];
  float body_spd[4];
  float tar_att[3];
  float att_measure_bias[3];
  END_POS tar_spd, tar_pos;
  END_POS pos, pos_n;
  END_POS cog_pos_n;

  END_POS spd_n;
  END_POS acc_n, acc_nn, acc_b;

  float Rb_n[3][3];
  float Rn_b[3][3];
  float Rb_nn[3][3];
  float Rnn_b[3][3];
  float Rn_b_noroll[3][3];
  u8 unmove, fall_self;
  //-------------rl
  int rl_model_type;
  int rl_gait_sel;
  float rl_flt,rl_gait_timer;
  float rl_commond_off[5];
  float rl_commond_rl_rst[3];
  float action_scale;
  float net_run_dt;
  float net_run_dt1; // LSTM/RNN 策略独立的推理周期(默认随 net_run_dt)
  float default_action[20];
  float rl_gain;
  float rl_gait_time;
  float rl_gait_duty;
  float gait_phase[2];
  float gvec_bias[3]; // 重力方向观测偏置(部分策略用于 IMU 零偏补偿)
  PARAM_ALL param;
} VMC_ALL;

extern VMC_ALL vmc_all;

//---------------------------------------------------------------------------------------------------
typedef struct
{
  char connect;
  int loss_cnt;
  char mode;
  char up_mode;
  char auto_mode;
  float rc_spd_b[3], rc_rate_b[3];

  char cmd_robot_state;
  float rc_spd_w[2], rc_att_w[2], rate_yaw_w;
  int key_ud, key_lr, key_x, key_y, key_a, key_b, key_ll, key_rr, key_st, key_back, key_ud_reg, key_lr_reg, key_x_reg, key_y_reg, key_a_reg, key_b_reg, key_ll_reg, key_rr_reg, key_st_reg, key_back_reg;
  float curve[20];

  char sbus_conncect;
  char sbus_power_sw, sbus_power_sw_reg;
  int sbus_rc_main[4];
  int sbus_rc_main_reg[4];
  int sbus_mode, sbus_mode_reg;
  int sbus_mode_e, sbus_mode_e_reg;
  float sbus_height, sbus_height_reg;
  float sbus_ch[6];
  int sbus_aux[6];
  int sbus_aux_reg[6];
  int sbus_cal_motor_zero;
  int sbus_motor_init, sbus_motor_init_reg;
  int sbus_cal_mems;
  int sbus_control_mode, sbus_control_mode_reg;
  int sbus_height_switch, sbus_height_switch_reg;
  int sbus_power_off, sbus_power_off_reg;
  int sbus_power_switch;
  int sbus_smart_en;
  int sbus_gait_sel;
  int sbus_auto_forward;
  int sbus_trig_aux_left;
  int sbus_trig_aux_right;
  float sbus_height_rate;
  float sbus_spd_rate[3];
  int cnt_zero_cal;

  // yunzhuo
  int key_a_yun, key_b_yun, key_c_yun, key_d_yun;
  int sel_e_yun, sel_f_yun;
  float rc_g_yun, rc_h_yun;

  // esp32
  char esp32_connect;
  // vr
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
  int connect_lock;
} _OCU;
extern _OCU ocu;

//-----------------------------------------机器结构体--------------------------------------------
typedef struct
{
  float roll;  // 横滚，x轴
  float pitch; // 俯仰，y轴
  float yaw;   // 偏航，z轴
  float yaw_off;
} eulerAngleTypeDef;

// 机器人结构体 包含整个机器人的所有信息
typedef struct
{
  char type;
  char use_usb_imu;
  char beep_state;
  Vect3 vect3_zero;
  eulerAngleTypeDef IMU_now, IMU_now_o; // 机器人当前欧拉角
  eulerAngleTypeDef IMU_dot, IMU_dot_o; // 机器人欧拉角速度

  eulerAngleTypeDef exp_att;
  eulerAngleTypeDef now_att;
  eulerAngleTypeDef now_rate;
  Vect3 exp_spd_n;
  Vect3 exp_pos_n;
  Vect3 cog_acc_n;
  Vect3 cog_acc_b;

  float mess_payload;
  float Rb_n[3][3];
  float Rn_b[3][3];
  float Rn_b_noroll[3][3];
  float Rn_g[3][3], Rg_n[3][3];

  //--
  int gait_mode;
  int arm_control_mode;
  int arm_control_sub_mode;
  int reset_arm[2];
  //-----------------------
  int head_arm_sel;
  //---------------------
  int rc_input_sel; // 0-arm 1-wheel

  END_POS arm_epos_h_exp_sdk[2], arm_att_b_exp_sdk[2];
  END_POS arm_epos_h_exp[2], arm_epos_h_exp_flt[2], arm_epos_h_exp_reg[2];
  END_POS arm_epos_h[2], arm_epos_h_reg[2];

  END_POS arm_att_h_exp[2], arm_att_h_exp_flt[2];
  END_POS arm_att_h[2];

  END_POS arm_epos_b_exp[2];
  END_POS arm_epos_b[2];
  END_POS arm_att_b[2];

  END_POS arm_epos_n_exp[2];
  END_POS arm_epos_n[2];

  END_POS arm_epos_ny_exp[2];
  END_POS arm_epos_ny[2];

  END_POS arm_att_n_exp[2];
  END_POS arm_att_n[2];

  END_POS arm_vpos_h_exp[2];
  END_POS arm_vpos_h[2], arm_vpos_h_flt[2];
  END_POS arm_vpos_b[2];
  END_POS arm_vpos_n[2], arm_vpos_ny[2];

  END_POS tf_b2h;

  END_POS head_tf_h2head, head_pos_h, head_pos_b, head_pos_n;

  float arm_q_exp_sdk[2][7];
  float arm_q_exp[2][7];
  float arm_q_exp_flt[2][7];

  float base_z;

  float head_att_exp[2];
  float waist_q_set;
  float cap_set[2];
  float cap_set_sdk[2];

  float arm_base_height_exp[2];
  float arm_base_height_exp_flt[2];
  float arm_base_height[2], arm_base_tau[2];

  float arm_q[2][7];
  float arm_dq[2][7];
  float arm_q_reg[2][7];
  float arm_t[2][7];
  float arm_q_off[2][7];

  float Rb_n_noyaw[3][3];
} robotTypeDef;
extern robotTypeDef robotwb;

#endif
