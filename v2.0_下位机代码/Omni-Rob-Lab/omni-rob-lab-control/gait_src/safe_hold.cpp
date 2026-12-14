#include "gait_math.h"
#include "locomotion_header.h"
#include "can.h"
#include "spi_node.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

void  Gait_Safe_Hold_Active(void)
{
    int i = 0;
    vmc_all.gait_mode=SAFE_HOLD;

    for(i=0;i<20;i++){
        leg_motor_all.stiff[i]=leg_motor_all.stiff_stand;
    }
    robotwb.arm_control_sub_mode  = ARM_DIR_JOINT;
    leg_motor_all.servo_replay_mode = 0;
    printf("Activate Gait_Safe_hold!!\n");
}


void  Gait_Safe_Hold_Update(float dt)
{
#if 1
    //out put for PD stand
    for(int i=0;i<20;i++){
        leg_motor_all.q_set[i]=move_joint_to_pos_all(leg_motor_all.q_set[i],leg_motor_all.q_init[i],90,dt);//doghome
        leg_motor_all.q_set_servo[i] = move_joint_to_pos_all(leg_motor_all.q_set_servo[i], leg_motor_all.q_set_servo_init[i]*0, 90, dt); // doghome
    }
#endif
}

//-----------------------------------------------------------------------------------------------------------------------------------------------------------------

void  Gait_Protect_Active(void)
{
    int i = 0;
    vmc_all.gait_mode=PROTECT;

    for(i=0;i<20;i++){
        leg_motor_all.stiff[i]=leg_motor_all.stiff_stand;
    }

    leg_motor_all.servo_replay_mode = 0;
    printf("Activate Protect!!\n");
}


void  Gait_Protect_Update(float dt)
{
#if 0
    //out put for PD stand
    for(int i=0;i<14;i++){
        leg_motor_all.q_set[i]=move_joint_to_pos_all(leg_motor_all.q_set[i],leg_motor_all.q_init[i],90,dt);//doghome
        leg_motor_all.q_set_servo[i] = move_joint_to_pos_all(leg_motor_all.q_set_servo[i], leg_motor_all.q_set_servo_init[i]*0, 90, dt); // doghome
    }
#endif
}
