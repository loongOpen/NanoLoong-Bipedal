#include "gait_math.h"
#include "locomotion_header.h"
#include "can.h"
#include "spi_node.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

float k_roll_reset=1.5;
char self_right_state=0;
static float timer_self_reset[5]={0};
float side_press_safe_45[3]={120,45,-35};
float side_free_safe_45[3]={60,110,-3};

float side_press_reset_1[3]={120,110,-35};
float side_free_reset_1[3]={60,110,-3};

float side_press_reset_2[3]={120,110,0};
float side_free_reset_2[3]={90,50,-3};

float side_press_reset_3[3]={120,90,0};
float side_free_reset_3[3]={120,35,-3};

float side_press_reset_4[3]={130,35,-3};
float side_free_reset_4[3]={130,35,-3};

float side_press_reset_5[3]={95,30,-3};
float side_free_reset_5[3]={95,30,-3};

float k_self_right_p=35;
float max_spd_reset=66;


float move_joint_to_pos_all(float now, float tar_angle, float max_spd,float dt)
{

    float err = 0;
    float out = 0;

    err = (tar_angle - now);

    out = now + LIMIT(err*k_self_right_p, -max_spd, max_spd) / 2.*dt;

    return out;
}


void  Gait_Recovery_Active(void)
{
	int i=0;
    vmc_all.gait_mode=RECOVER;
	vmc_all.fall_self=1;
    robotwb.arm_control_sub_mode  = ARM_DIR_JOINT; //------------dir control for joint
	for(i=0;i<5;i++)
		timer_self_reset[i]=0;
	self_right_state=0;
}

void  Gait_Recovery_Falling(float dt)
{
	char i=0;
	float side_left_safe[3]={0,0,0};
	float side_right_safe[3]={0,0,0};
	float k_att=LIMIT(fabs(vmc_all.att_ctrl[ROLr])/45,0,1)*k_roll_reset;

	if(vmc_all.att_ctrl[ROLr]<0)
	{
        side_left_safe[0]=side_free_safe_45[0];//
        side_left_safe[1]=side_free_safe_45[1];//
        side_left_safe[2]=side_free_safe_45[2]*k_att;//
		
        side_right_safe[0]=side_press_safe_45[0];//
        side_right_safe[1]=side_press_safe_45[1];//
        side_right_safe[2]=side_press_safe_45[2]*k_att;//
	}else
	{	
        side_right_safe[0]=side_free_safe_45[0];//
        side_right_safe[1]=side_free_safe_45[1];//
        side_right_safe[2]=side_free_safe_45[2]*k_att;//
		
        side_left_safe[0]=side_press_safe_45[0];//
        side_left_safe[1]=side_press_safe_45[1];//
        side_left_safe[2]=side_press_safe_45[2]*k_att;//

	}

}	

void  Gait_Recovery_Update(float dt)
{

}	
