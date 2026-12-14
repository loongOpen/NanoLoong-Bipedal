#ifndef __LOCOMOITON_H__
#define __LOCOMOITON_H__
#include "base_struct.h"
#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include <pthread.h>
extern pthread_mutex_t lock;
extern pthread_mutex_t lock_mpc;
extern YAML::Node config_robot;
extern YAML::Node config_gait;

typedef struct
{
    int state_gait;
    int auto_switch, auto_mode;
    float switch_timer[3];
}Gait_Mode;

extern Gait_Mode gait_ww;
//----------------------------------------------------rbdl
int fk_rbdl(float q_in[6],END_POS* end_pos,END_POS* end_att);
int ik_rbdl(END_POS end_pos,END_POS end_att,float q_out[6],char sel);
int fk_rbdl7(float q_in[7],END_POS* end_pos,END_POS* end_att);
int ik_rbdl7(END_POS end_pos,END_POS end_att,float arm_angle,float q_in[2][7], float q_out[7],char sel);
int rbdl_inverse_dynamics(float q_in[7], float qd_in[7], float qdd_in[7], float tau_out[7]);
int rbdl_inverse_dynamics_matrix(float q_in[7], float qd_in[7], float qdd_in[7], float tau_out[7]);
int rbdl_joint_impedance_standard(
    const float q_in[7],         // 实际关节角度
    const float qd_in[7],        // 实际关节速度
    const float qdd_in[7],       // 实际关节加速度 (外部差分估计得到)
    const float q_des_in[7],     // 期望关节角度
    const float qd_des_in[7],    // 期望关节速度
    const float qdd_des_in[7],   // 期望关节加速度
    const float Kdiag[7],        // 刚度参数
    const float Ddiag[7],        // 阻尼参数
    float       tau_out[7]       // 输出力矩
);

int rbdl_end_effector_compensator_with_elbow_impedance_p(
    const float q[7],
    const float qd[7],
    END_POS Pdes_in,          // 若结构体成员是 double，建议改成 float 成员
    END_POS Rdes_eulZYX,      // 同上
    const float Kp6[6],
    const float Kd6[6],
    float arm_angle,
    float dt,
    float tau_out[7]
);

int wbc_single_arm_qpoases_p(
    const float  q_in[7],
    const float  qd_in[7],
    END_POS      Pdes_in,           // 末端位置目标（世界系）
    END_POS      Rdes_eulZYX,       // 末端姿态目标（ZYX）
    const float  Kp6[6],            // 主任务 PD（在任务空间生成 xdd_cmd）
    const float  Kd6[6],
    float        arm_angle,         // 几何肘目标的臂型角
    float        dt,                // 控制周期
    float        tau_out[7]
);

void impedance_solver_pos(const END_POS& X_r, const END_POS& dX_r,const END_POS& X, const END_POS& dX,END_POS& X_d,float K_d, float B_d, float F_max, float alpha);
END_POS rpyStepTowardsSlerp_ZYX(END_POS old_eul,END_POS new_eul);
//----------------------------------------------VMC controller---------------------
void reset_servo_interge(void);
//---------------------------------------------Force IMP controller----------------------
void force_control_and_dis_stand(float dt);
void force_control_and_dis_rl(float dt);
void force_control_and_dis_arm(float dt);
//---------------------------------------------state estimator-------------------------
void reset_robot_statement(void);
void state_estimator(float dt);
//---------------------------------------------hardware interface---------------------
void subscribe_imu_to_webot(robotTypeDef *rob, float dt);
void subscribe_webot_to_vmc(float dt);
void publish_vmc_to_webot(float dt);
void readAllMotorPos(robotTypeDef *rob, float dt);
void set_motor_arm(float dt);
void set_motor_t_tinker(int id,float dt);
void set_motor_t_rlboy(int id,float dt);
void set_motor_t_rl_lite(int id,float dt);
void update_cmd_arm(void);
void reset_tar_pos(char leg_sel_trig);
//---------------------------------------------locomotion SFM--------------------------
typedef struct
{
    char sdk_connect;
    char input_sel;
    int sdk_loss_cnt;
    char sdk_mode;
    char gait_mode;
    char cmd_power;
    char trig_mode;
    float cmd_vx;
    float cmd_vy;
    float cmd_vz;
    float cmd_vyaw;
    float cmd_x, cmd_y, cmd_z;
    float cmd_pit;
    float cmd_rol;
    float cmd_yaw;
    int cmd_pwm[12];
    float cmd_angle[4][3];
    END_POS trig_end_cmd[4];
} _SDK;
extern _SDK sdk;

extern char stand_force_enable_flag[5];
void vmc_param_init(void);
char safe_check(float dt);
void locomotion_sfm(float dt);
void servo_controller(float dt);
char gait_switch(float dt);
char gait_switch_sbus(float dt);

void Gait_Stand_Active(void);
void Gait_Stand_Update(float dt);

void RL_Modle_load_test(void);
void Gait_RL_Active(char rst);
void Gait_RL_Update_1(float dt);
void Gait_RL_Update_2(float dt);

void Gait_Recovery_Active(void);
void Gait_Recovery_Falling(float dt);
void Gait_Recovery_Update(float dt);

void Gait_Safe_Hold_Active(void);
void Gait_Safe_Hold_Update(float dt);

void  Gait_Protect_Active(void);
void  Gait_Protect_Update(float dt);

float move_joint_to_pos_all(float now, float tar_angle, float max_spd, float dt);
void robot_param_read(void);
void recorder_controller(float dt);

//=============================SDK API
typedef struct
{
    char check;
    END_POS pos_tar;
    END_POS pos;
    float att[3];
    float att_tar[3];
} _TAR_WAY_POINT;
extern _TAR_WAY_POINT sdk_tar_way_point_uwb;

typedef struct
{
    char enable;
    END_POS tar_pos;
    END_POS tar_spd;
    float tar_att[3];
} _SDK_CONTROL;
extern _SDK_CONTROL sdk_control;

#define MEMS_RIGHT_BEEP 0
#define MEMS_ERROR_BEEP 1
#define START_BEEP 2
#define BAT_ERO_BEEP 3
#define RC_ERO_BEEP 4
#define BEEP_ONE 5
#define BEEP_TWO 6
#define BEEP_THREE 7
#define BEEP_STATE 8
#define BEEP_GPS_SAVE 9
#define BEEP_HML_CAL 10
#define BEEP_MISSION 11
#define MEMS_WAY_UPDATE 12
#define MEMS_GPS_RIGHT 14
#define BEEP_DJ_CAL1 15
#define BEEP_DJ_CAL2 16

#define BEEP_BLDC_ZERO_CAL 17
#define BEEP_BLDC_ZERO_INIT 18
#define BEEP_BLDC_GAIT_SWITCH 19
#define BEEP_BLDC_STATE 20
#define BEEP_BLDC_RESET_ERR 21
#endif
