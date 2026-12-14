#ifndef __CAN1_H
#define __CAN1_H
#include "base_struct.h"
#define MOTOR_MODE_POS 0
#define MOTOR_MODE_T 1
#define MOTOR_MODE_CURRENT 2
//ARM
#define ARM_SWING     0
#define ARM_SDK_JOINT_VR  1
#define ARM_SDK_JOINT  2
#define ARM_SDK_POS_VR    3
#define ARM_SDK_POS  4
#define ARM_RC_POS  5
#define ARM_DIR_JOINT 6
//Robot
#define ARM_POS_MODE   0
#define ARM_JOINT_MODE 1

void motor_data_convert_rx(float dt);
void motor_data_convert_tx(float dt);

typedef struct
{
    char connect, connect_motor[20], connect_motor_servo[20];
    char motor_type[20],motor_qflag[20];
    char ready[20], reset_imu, reset_q_div[20], reset_q_div_servo[20];
    int loss_cnt;
    char reset_q, reset_err;
    char motor_en, motor_en_reg;
    char servo_en;
    char motor_mode, motor_mode_reg;
    char slow_arm;
    char err_flag[20];
    float motor_temp_servo[20],motor_temp[20];
    float bat_v;
    float q_now[20], qd_now[20], qdd_now[20];
    float q_now_b[20];
    float q_set[20], qd_set[20], qdd_set[20];
    float t_now[20];
    float q_safe[20];
    float q_init[20];
    float q_reset[20];
    float set_t[20], set_t_flt[20];
    float max_t[20];
    float kp[20], ki[20], kd[20];
    float kp_servo[20], ki_servo[20], kd_servo[20];
    float kp_auto[20], ki_auto[20], kd_auto[20];
    float q_max[20], q_min[20], q_off[20];
    float stiff[20], stiff_servo[20];
    float q_servo[20], qd_servo[20], qdd_servo[20], t_servo[20],q_servo_off[20];
    float q_set_servo[20], q_set_servo_flt[20],q_set_servo_out[20], t_set_servo[20];
    float q_set_servo_init[20];
    float q_reset_servo[20];
    float q_set_servo_off[20];
    float q_servo_max[20], q_servo_min[20];
    float cap_scale[2];
    int servo_flag[20];
    float stiff_init;
    float stiff_stand;
    float arm_q_scale;
    char servo_replay_mode;
} _LEG_MOTOR_ALL;
extern _LEG_MOTOR_ALL leg_motor_all;
extern char reset_err_flag;
void CAN_motor_init(void);
void reset_current_cmd(char id);
#endif
