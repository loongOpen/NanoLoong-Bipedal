#include "gait_math.h"
#include "locomotion_header.h"
#include "can.h"
#include "spi_node.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

void  Gait_Stand_Active(void)
{
    int i = 0;
    vmc_all.gait_mode=STAND_RC;

    for(i=0;i<14;i++){
        leg_motor_all.q_set[i]=leg_motor_all.q_init[i];//doghome
        leg_motor_all.stiff[i]=leg_motor_all.stiff_stand;
    }
    robotwb.arm_control_sub_mode  = ARM_DIR_JOINT; //------------dir control for joint
    leg_motor_all.servo_replay_mode = 0;
    printf("Activate Gait_Stand_RC!!\n");
}


void  Gait_Stand_Update(float dt)
{
#if ARM_USE_CORE==0
    //out put for PD stand
    for(int i=0;i<14;i++){
        leg_motor_all.q_set[i]=move_joint_to_pos_all(leg_motor_all.q_set[i],leg_motor_all.q_init[i],180,dt);//doghome
        leg_motor_all.q_set_servo[i] = move_joint_to_pos_all(leg_motor_all.q_set_servo[i], leg_motor_all.q_set_servo_init[i], 180, dt); // doghome
    }
#endif
}
