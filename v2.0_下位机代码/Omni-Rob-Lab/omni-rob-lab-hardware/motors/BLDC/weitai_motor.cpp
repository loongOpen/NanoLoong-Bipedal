#include "base_struct.h"
#include <unistd.h>
#include <sys_time.h>
#define MAX_MOTOR_NUM_WEITAI    4

#define Actr_Enable             0x01
#define Actr_Disable            0x00
#define Block                   0x01
#define Unblock                 0x00
#define WA_Current_Mode			0x01
#define WA_Velocity_Mode			0x02
#define WA_Position_Mode			0x03
#define WA_Profile_Position_Mode	0X06
#define WA_Profile_Velocity_Mode	0X07
#define WA_Homing_Mode				0X08
#define R1_Heartbeat			0x00
#define R1_Mode					0x55
#define R1_LastState			0xB0
#define R1_CurrentFilterState	0X71
#define R1_VelocityFilterState	0x75
#define R1_PositionFilterState	0x79
#define R1_PositionLimitState	0x8B
#define R1_PowerState			0x2B
#define R2_Voltage				0x45
#define R2_Current_Max			0x53
#define R2_CurrentFilterValue	0x73
#define R2_VelocityFilterValue	0x77
#define R2_PositionFilterValue	0x7B
#define R2_MotorTemp			0x5F
#define R2_InverterTemp			0x60
#define R2_InverterProtectTemp	0x62
#define R2_InverterRecoverTemp	0x64
#define R2_MotorProtectTemp		0x6C
#define R2_MotorRecoverTemp		0x6E
#define R2_Error				0xFF
#define R3_Current				0x04
#define R3_Velocity				0x05
#define R3_Position				0x06
#define R3_CurrentFilterP		0x15
#define R3_CurrentFilterI		0x16
#define R3_VelocityFilterP		0x17
#define R3_VelocityFilterI		0x18
#define R3_PositionFilterP		0x19
#define R3_PositionFilterI		0x1A
#define R3_PositionFilterD		0X1B
#define R3_PPMaxVelocity		0x1C
#define R3_PPMaxAcceleration	0x1D
#define R3_PPMaxDeceleration	0x1E
#define R3_PVMaxVelocity		0x22
#define R3_PVMaxAcceleration	0x23
#define R3_PVMaxDeceleration	0x24
#define R3_CurrentFilterLimitL	0x34
#define R3_CurrentFilterLimitH	0x35
#define R3_VelocityFilterLimitL	0x36
#define R3_VelocityFilterLimitH	0x37
#define R3_PositionFilterLimitL	0x38
#define R3_PositionFilterLimitH	0x39
#define R3_CurrentLimit			0x59
#define R3_VelocityLimit		0x5B
#define R3_Inertia				0x7D
#define R3_PositionLimitH		0x85
#define R3_PositionLimitL		0x86
#define R3_PositionOffset		0x8A
#define R3_HomingCurrentLimitL	0x92
#define R3_HomingCurrentLimitH	0x93
#define R3_BlockEngy			0x7F
#define R4_CVP					0x94
#define R5_ShakeHands			0x02
#define W1_Mode					0x07
#define W1_CurrentFilterState	0X70
#define W1_VelocityFilterState	0x74
#define W1_PositionFilterState	0x78
#define W1_PositionLimitState	0x8C
#define W1_PowerState			0x2A
#define W2_CurrentFilterValue	0x72
#define W2_VelocityFilterValue	0x76
#define W2_PositionFilterValue	0x7A
#define W2_InverterProtectTemp	0x61
#define W2_InverterRecoverTemp	0x63
#define W2_MotorProtectTemp		0x6B
#define W2_MotorRecoverTemp		0x6D
#define W3_Current				0x08
#define W3_Velocity				0x09
#define W3_Position				0x0A
#define W3_CurrentFilterP		0x0E
#define W3_CurrentFilterI		0x0F
#define W3_VelocityFilterP		0x10
#define W3_VelocityFilterI		0x11
#define W3_PositionFilterP		0x12
#define W3_PositionFilterI		0x13
#define W3_PositionFilterD		0X14
#define W3_PPMaxVelocity		0x1F
#define W3_PPMaxAcceleration	0x20
#define W3_PPMaxDeceleration	0x21
#define W3_PVMaxVelocity		0x25
#define W3_PVMaxAcceleration	0x26
#define W3_PVMaxDeceleration	0x27
#define W3_CurrentFilterLimitL	0x2E
#define W3_CurrentFilterLimitH	0x2F
#define W3_VelocityFilterLimitL	0x30
#define W3_VelocityFilterLimitH	0x31
#define W3_PositionFilterLimitL	0x32
#define W3_PositionFilterLimitH	0x33
#define W3_CurrentLimit			0x58
#define W3_VelocityLimit		0x5A
#define W3_PositionLimitH		0x83
#define W3_PositionLimitL		0x84
#define W3_HomingValue			0x87
#define W3_PositionOffset		0x89
#define W3_HomingCurrentLimitL	0x90
#define W3_HomingCurrentLimitH	0x91
#define W3_BlockEngy			0x7E
#define W4_ClearError			0xFE
#define W4_ClearHome			0x88
#define W4_Save					0x0D
#define W5_ChangeID				0x3D
#define Velocity_Max	6000.0f
#define BlkEngy_WAl	75.225f
#define Profile_WAl	960.0f
#define IQ8				256.0f
#define IQ10			1024.0f
#define IQ24			16777216.0f
#define IQ30			1073741824.0f

typedef struct
{
    uint8_t CanPort;
    uint8_t Retry;
}CAN_Handler_t;

typedef struct
{
    uint16_t Error_Code;
    uint8_t WARN_OVER_VOLT;
    uint8_t WARN_UNDER_VOLT;
    uint8_t WARN_LOCK_ROTOR;
    uint8_t WARN_OVER_TEMP;
    uint8_t WARN_RW_PARA;
    uint8_t WARN_MUL_CIRCLE;
    uint8_t WARN_TEMP_SENSOR_INV;
    uint8_t WARN_CAN_BUS;
    uint8_t WARN_TEMP_SENSOR_MTR;
    uint8_t WARN_OVER_STEP;
    uint8_t WARN_DRV_PROTEC;
    uint8_t WARN_DVICE;
}WA_Warn_t;

typedef struct
{
    uint8_t ID;
    uint8_t Mode;
    uint8_t Current_Filter_State;
    uint8_t Velocity_Filter_State;
    uint8_t Position_Filter_State;
    uint8_t Position_Limit_State;
    uint8_t Power_State;

    uint8_t R_Mode;
    uint8_t R_Last_State;
    uint8_t R_Current_Filter_State;
    uint8_t R_Velocity_Filter_State;
    uint8_t R_Position_Filter_State;
    uint8_t R_Position_Limit_State;
    uint8_t R_Power_State;

    float Current_Filter_Value;
    float Velocity_Filter_Value;
    float Position_Filter_Value;
    float Inverter_Protect_Temp;
    float Inverter_Recover_Temp;
    float Motor_Protect_Temp;
    float Motor_Recover_Temp;

    uint8_t R_Current_Filter_Value;
    uint8_t R_Velocity_Filter_Value;
    uint8_t R_Position_Filter_Value;
    uint8_t R_Inverter_Protect_Temp;
    uint8_t R_Inverter_Recover_Temp;
    uint8_t R_Motor_Protect_Temp;
    uint8_t R_Motor_Recover_Temp;
    uint8_t R_Voltage;
    uint8_t R_Current_Max;
    uint8_t R_Motor_Temp;
    uint8_t R_Inverter_Temp;
    uint8_t R_Error_Code;

    float Current_Real;				//
    float Velocity_Real;			//
    float Position_Real;			//
    float Current_Filter_P;			//
    float Current_Filter_I;			//
    float Velocity_Filter_P;		//
    float Velocity_Filter_I;		//
    float Position_Filter_P;		//
    float Position_Filter_I;		//
    //float Position_Filter_D;		//
    float PP_Max_Velocity;			//    ֵ
    float PP_Max_Acceleration;		//   ֵ
    float PP_Max_Deceleration;		//    ֵ
    float PV_Max_Velocity;			//   ֵ
    float PV_Max_Acceleration;		//  ֵ
    float PV_Max_Deceleration;		//   ֵ
    //float Current_Filter_Limit_L;	//
    //float Current_Filter_Limit_H;	//
    float Velocity_Filter_Limit_L;	//
    float Velocity_Filter_Limit_H;	//
    float Position_Filter_Limit_L;	//
    float Position_Filter_Limit_H;	//
    float Position_Limit_H;			//ִ
    float Position_Limit_L;			//ִ
    float Current_Limit;			//
    float Velocity_Limit;
    float Homing_Value;
    float Position_Offset;
    float Homing_Current_Limit_L;
    float Homing_Current_Limit_H;
    float Blocked_Energy;

    uint8_t R_Current_Real;
    uint8_t R_Velocity_Real;
    uint8_t R_Position_Real;
    uint8_t R_Current_Filter_P;
    uint8_t R_Current_Filter_I;
    uint8_t R_Velocity_Filter_P;
    uint8_t R_Velocity_Filter_I;
    uint8_t R_Position_Filter_P;
    uint8_t R_Position_Filter_I;
    //uint8_t R_Position_Filter_D;
    uint8_t R_PP_Max_Velocity;
    uint8_t R_PP_Max_Acceleration;
    uint8_t R_PP_Max_Deceleration;
    uint8_t R_PV_Max_Velocity;
    uint8_t R_PV_Max_Acceleration;
    uint8_t R_PV_Max_Deceleration;
    //uint8_t R_Current_Filter_Limit_L;
    //uint8_t R_Current_Filter_Limit_H;
    uint8_t R_Velocity_Filter_Limit_L;
    uint8_t R_Velocity_Filter_Limit_H;
    uint8_t R_Position_Filter_Limit_L;
    uint8_t R_Position_Filter_Limit_H;
    uint8_t R_Position_Limit_H;
    uint8_t R_Position_Limit_L;
    uint8_t R_Current_Limit;
    uint8_t R_Velocity_Limit;
    uint8_t R_Homing_Value;
    uint8_t R_Position_Offset;
    uint8_t R_Homing_Current_Limit_L;
    uint8_t R_Homing_Current_Limit_H;
    uint8_t R_Blocked_Energy;
    uint8_t R_CVP;
    uint8_t R_Serial_Num;
    uint8_t W_ClearHome;

}Para_Cache_t;

typedef struct
{
    uint8_t ID;						//
    uint8_t Serial_Num[6];			//
    uint8_t Save_State;				//
    uint8_t Online_State;			//
    uint8_t Update_State;			//
    CAN_Handler_t* Can;				//
    Para_Cache_t paraCache;			//

    uint8_t Mode;					//
    uint8_t Last_State;				//
    uint8_t Current_Filter_State;	//
    uint8_t Velocity_Filter_State;	//
    uint8_t Position_Filter_State;	//
    uint8_t Position_Limit_State;	//
    uint8_t Power_State;			//
    float Voltage;					//
    float Current_Max;				//
    float Current_Filter_Value;		//
    float Velocity_Filter_Value;	//
    float Position_Filter_Value;	//
    float Motor_Temp;				//
    float Inverter_Temp;			//
    float Inverter_Protect_Temp;	//
    float Inverter_Recover_Temp;	//      ָ
    float Motor_Protect_Temp;		//
    float Motor_Recover_Temp;		//    ָ

    float Current_Real;				//
    float Velocity_Real;			//
    float Position_Real;			//
    float Current_Filter_P;			//
    float Current_Filter_I;			//
    float Velocity_Filter_P;		//
    float Velocity_Filter_I;		//
    float Position_Filter_P;		//
    float Position_Filter_I;		//
    //float Position_Filter_D;		//
    float PP_Max_Velocity;			//  ֵ
    float PP_Max_Acceleration;		//    ֵ
    float PP_Max_Deceleration;		//   ֵ
    float PV_Max_Velocity;			//    ֵ
    float PV_Max_Acceleration;		//     ֵ
    float PV_Max_Deceleration;		//     ֵ
    float Velocity_Filter_Limit_L;	//
    float Velocity_Filter_Limit_H;	//
    float Position_Filter_Limit_L;	//
    float Position_Filter_Limit_H;	//
    float Position_Limit_H;			//ִ
    float Position_Limit_L;			//ִ
    float Current_Limit;			//
    float Velocity_Limit;
    float Homing_Value;				//ִ
    float Position_Offset;			//ִ
    float Homing_Current_Limit_L;	//
    float Homing_Current_Limit_H;	//
    float Blocked_Energy;			//
}WA_Handler_t;

#define POSE_MODE 0
float rmp_flt_wt=0.2;
float max_rmp_wt[MAX_MOTOR_NUM] = {0};
float max_rmp_wt_flt[MAX_MOTOR_NUM] = {0};
float kp_vel_wt[MAX_MOTOR_NUM]={10.0,10.0,10.0,15.0};
float limit_vel_wt[MAX_MOTOR_NUM]={100,100,100,150};
float test_rmp[MAX_MOTOR_NUM]={0,0,0,0};

static float To_180_degrees_wt(float x)
{
    return (x>180?(x-360):(x<-180?(x+360):x));
}

void wt_motor_search(int socket_can,int node_id){
    int can_id;
    uint8_t dlc=1;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=0x02;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	  //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
        TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);

    usleep(1*1000);
}

void can_set_motor_pos_mode_wt(int socket_can,int node_id){
    int can_id;
    uint8_t dlc=2;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=W1_Mode;
    data[1]=WA_Position_Mode;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;//0x200;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
        TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);

    usleep(1*1000);
}

void can_set_motor_vel_mode_wt(int socket_can,int node_id){
    int can_id;
    uint8_t dlc=2;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=W1_Mode;
    data[1]=WA_Velocity_Mode;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;   	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
    usleep(1*1000);
}

void wt_motor_mode_en(int socket_can,int node_id,int enable){
    int can_id;
    uint8_t dlc=2;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=W1_PowerState;
    if(enable==1)
        data[1]=Actr_Enable;
    else
        data[1]=Actr_Disable;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);

    usleep(1*1000);
}

void wt_motor_mode_lock(int socket_can,int node_id,int enable){
    int can_id;
    uint8_t dlc=2;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=0xF4;
    if(enable==0)
        data[1]=Actr_Enable;
    else
        data[1]=Actr_Disable;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
    usleep(1*1000);
}

char data_can_wt_send(int socket_can, motor_measure_t *ptr){// vel mode
    int q_flag=1;
    float set_q;
    int can_id;
    int node_id=ptr->param.id;
    //printf("socket_can=%d node_id=%d %d\n",socket_can,node_id,ptr->param.id);
    uint8_t data[8]={0};

    if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;
    if(ptr->cmd_mode==2)
        ptr->set_q=LIMIT(ptr->set_q_test+ptr->set_q_test_bias,-180,180);

    #if 1
        float temp=0;
        if(ptr->param.q_reset_angle==180){
            if(ptr->set_q>=-180&&ptr->set_q<=-0){
                if(ptr->param.q_flag)
                    temp= 180-fabs(ptr->set_q);
                else
                    temp= -(180-fabs(ptr->set_q));
            }else if(ptr->set_q<=180&&ptr->set_q>=0){
                if(!ptr->param.q_flag)
                    temp= 180-fabs(ptr->set_q);
                else
                    temp= -(180-fabs(ptr->set_q));
            }
        }else{//-------------------------------------
            temp=q_flag*(ptr->set_q-ptr->param.q_reset_angle);
        }
        set_q=temp;
    #endif

    ptr->param.set_q=set_q;//for record

    max_rmp_wt[ptr->param.id]=LIMIT(( set_q-ptr->q_now_flt)*kp_vel_wt[ptr->param.id],-ptr->max_t,ptr->max_t)*10;
    //max_rmp_wt[ptr->param.id]= test_rmp[ptr->param.id];//test cmd
    max_rmp_wt_flt[ptr->param.id]=max_rmp_wt[ptr->param.id]*rmp_flt_wt +(1-rmp_flt_wt)*max_rmp_wt_flt[ptr->param.id];
    //printf("id=%d out=%f q_now_flt=%f q_now=%f\n",ptr->param.id,max_rmp_wt[ptr->param.id],ptr->q_now_flt,ptr->q_now);
    uint8_t TxBuf[8];
    int32_t temp_wt;
    #if POSE_MODE
        uint8_t cmd = W3_Position;
        temp_wt = set_q* 100.0/360.0 * IQ24;
    #else
        uint8_t cmd = W3_Velocity;
        if((cmd == W3_Velocity)||(cmd == W3_VelocityLimit))
        temp_wt = max_rmp_wt_flt[ptr->param.id] / Velocity_Max * IQ24;
    #endif

    TxBuf[0] = cmd;
    TxBuf[1] = (uint8_t)(temp_wt>>24);
    TxBuf[2] = (uint8_t)(temp_wt>>16);
    TxBuf[3] = (uint8_t)(temp_wt>>8);
    TxBuf[4] = (uint8_t)(temp_wt>>0);

    uint8_t dlc=5;        // 数据长度

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=TxBuf[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
    //printf("socket_can=%d\n",socket_can);
  return 0;
}

char data_can_wt_stop_send(int socket_can,motor_measure_t *ptr){// vel mode
    int q_flag=1;
    float set_q;
    int can_id;
    int node_id=ptr->param.id;
    uint8_t data[8]={0};

    max_rmp_wt_flt[ptr->param.id]=0;
    uint8_t TxBuf[8];
    int32_t temp_wt;
    #if POSE_MODE
        uint8_t cmd = W3_Position;
        temp_wt = set_q* 100.0/360.0 * IQ24;
    #else
        uint8_t cmd = W3_Velocity;
        if((cmd == W3_Velocity)||(cmd == W3_VelocityLimit))
        temp_wt = max_rmp_wt_flt[ptr->param.id] / Velocity_Max * IQ24;
    #endif

    TxBuf[0] = cmd;
    TxBuf[1] = (uint8_t)(temp_wt>>24);
    TxBuf[2] = (uint8_t)(temp_wt>>16);
    TxBuf[3] = (uint8_t)(temp_wt>>8);
    TxBuf[4] = (uint8_t)(temp_wt>>0);

    uint8_t dlc=5;        // 数据长度

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=TxBuf[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
  return 0;
}

void wt_save_data_e2ro(int socket_can,uint8_t node_id)
{
    int can_id;
    uint8_t dlc=1;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=W4_ClearError;

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
    usleep(3*1000);
}

//清零的流程;需要先把偏置值清除，在进行标零操作
void wt_clear_offset (uint8_t node_id)
{
//		can_frame_t tx_frame;
//    uint8_t data[4];
//		can_convert_to_big_endian(0, data);
//		can_build_write_frame(node_id, ADDR_POSITION_OFFSET, data, &tx_frame);
//		if(node_id<7){
//				CAN1_Send_Msg(tx_frame.data,tx_frame.dlc,tx_frame.can_id+1);
//		}
//		else{
//				CAN2_Send_Msg(tx_frame.data,tx_frame.dlc,tx_frame.can_id+1-7);
//		}
}

void wt_set_pos_zero (uint8_t node_id,float current_position_degree)
{
//		can_frame_t tx_frame;
//    uint8_t data[4];
//		int32_t pulses = can_degrees_to_pulses(current_position_degree);
//		can_convert_to_big_endian(-pulses, data);
//		can_build_write_frame(node_id, ADDR_POSITION_OFFSET, data, &tx_frame);
//		if(node_id<7){
//				CAN1_Send_Msg(tx_frame.data,tx_frame.dlc,tx_frame.can_id+1);
//		}
//		else{
//				CAN2_Send_Msg(tx_frame.data,tx_frame.dlc,tx_frame.can_id+1-7);
//		}
}

char data_can_sample_only_wt(int socket_can,motor_measure_t *ptr){
    int can_id;
    int node_id=ptr->param.id;
    uint8_t dlc=1;        // 数据长度
    uint8_t data[8]={0};    // 数据域
    data[0]=R3_Position;//0x06

    CanTxMsg TxMessage;
    TxMessage.IDE = 0x00;
    TxMessage.StdId=node_id+1;
    TxMessage.RTR = 0x00;
    TxMessage.DLC = dlc;
    TxMessage.ExtId=0x00;//
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    for(int i=0;i<8;i++)
      TxMessage.Data[i]=data[i];
    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
    return 0;
}

void data_can_wt_anal(motor_measure_t *ptr,uint8_t buf_rx[8],uint8_t can_id)//
{
    char i;
    char sum = 0;
    float dt= Get_Cycle_T(ptr->param.id+50);
    float t_temp=0;
    uint16_t _cnt=0,cnt_reg;
    int inv_q_flag=1;
    if(ptr->param.q_flag)
        inv_q_flag=1;
    else
        inv_q_flag=-1;

    //data anal
    int32_t temp;
    float RxData;

    temp  = ((int32_t)buf_rx[1])<<24;
    temp |= ((int32_t)buf_rx[2])<<16;
    temp |= ((int32_t)buf_rx[3])<<8;
    temp |= ((int32_t)buf_rx[4])<<0;

    if((buf_rx[0] == R3_Velocity)||(buf_rx[0] == R3_VelocityLimit))
        RxData = (float)temp / IQ24 * Velocity_Max;

    else if(buf_rx[0] == R3_BlockEngy)
        RxData = (float)temp / BlkEngy_WAl;
    else
        RxData = (float)temp / IQ24; //pose

    WA_Handler_t pWA;
    switch(buf_rx[0])
    {
        case R3_Current:
            pWA.Current_Real = RxData;
            pWA.paraCache.R_Current_Real = Actr_Enable;
            break;

        case R3_Velocity:
            pWA.Velocity_Real = RxData;
            pWA.paraCache.R_Velocity_Real = Actr_Enable;
            break;

        case R3_Position:	//------------------
            pWA.Position_Real = RxData;
            pWA.paraCache.R_Position_Real = Actr_Enable;

            float degrees = pWA.Position_Real*360 / 100;
            ptr->param.connect=1;
            ptr->param.loss_cnt=0;
            ptr->param.rx_dt=dt;

            ptr->param.total_angle_out=	 degrees;
            ptr->t_now_flt= 0*ptr->param.t_inv_flag_measure*inv_q_flag;

            ptr->param.cnt_rotate=(int)(ptr->param.total_angle_out)/180;
            float total_angle_out_single=fmod(
            (float)(ptr->param.total_angle_out),360);
            ptr->param.total_angle_out_single=total_angle_out_single;

            ptr->q_now=inv_q_flag*To_180_degrees_wt(ptr->param.total_angle_out_single);
            ptr->q_now_flt=To_180_degrees_wt(ptr->param.total_angle_out_single);
            ptr->qd_now_flt=ptr->qd_now=To_180_degrees_wt(ptr->q_now-ptr->param.q_now_reg)/dt;

            ptr->param.q_now_reg=ptr->q_now;
            ptr->param.qd_now_reg=ptr->qd_now;
            break;
    }
}

int wt_delay=150;//300
float test_cmd_wt[2]={0.4,90};
int wt_connect_cnt;
int en_wt_out=0;
int en_test_wt=0;
#if 1
void wt_bldc_thread(int can_channle,char en_all,float dt)//can1
{
    char i=0;
    static char state_reg[4]={0};
    static float auto_off_t_wt=99;
    static float timer_sin=0;
    static int reg_cmd_mode;
    static int init=0;
    static float t_sys=0;

    if(init == 0)
    {
        init=1;
        for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
            motor_chassis[can_channle][i].param.id=i;
            //
            wt_motor_search(can_channle,i);
            usleep(1*1000);
            #if POSE_MODE
            can_set_motor_pos_mode_wt(can_channle,i);
            #else
            can_set_motor_vel_mode_wt(can_channle,i);
            #endif
            usleep(1*1000);
            wt_motor_mode_en(can_channle,i,0);
            usleep(1*1000);
            wt_motor_mode_lock(can_channle,i,1);
        }
    }

    t_sys+=dt;
    if(t_sys>2){
        t_sys=0;
        if(en_wt_out==0){
            for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
                #if POSE_MODE
                can_set_motor_pos_mode_wt(can_channle,i);
                #else
                can_set_motor_vel_mode_wt(can_channle,i);
                #endif
                usleep(1*1000);
                wt_motor_search(can_channle,i);
            }
        }
    }

    //---------------------------------------------
    for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
        data_can_sample_only_wt(can_channle,&motor_chassis[can_channle][i]);
        usleep(wt_delay);
        if(en_wt_out==2)//send command
        {
            data_can_wt_send(can_channle,&motor_chassis[can_channle][i]);
            usleep(wt_delay);
        }else{
            data_can_wt_stop_send(can_channle,&motor_chassis[can_channle][i]);
            usleep(wt_delay);
        }
    }
    //printf("en_wt_out=%d\n",en_wt_out);
    switch(en_wt_out)
    {
        case 0:
            auto_off_t_wt+=dt;
            if(auto_off_t_wt>0.5&&1)
            {
                auto_off_t_wt=0;
            }else if(en_test_wt||en_all)
            {
                for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
                    wt_motor_mode_lock(can_channle,i,0);//unlock-0
                    usleep(1*1000);
                    wt_motor_mode_en(can_channle,i,1);
                }
                en_wt_out++;
                auto_off_t_wt=0;
            }
        break;
        case 1://enalbe delay
            auto_off_t_wt+=dt;
            if(auto_off_t_wt>0.5&&1)//
            {
                auto_off_t_wt=0;
                en_wt_out++;
            }
            for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
                wt_motor_mode_lock(can_channle,i,0);//unlock-0
                usleep(1*1000);
                wt_motor_mode_en(can_channle,i,1);
            }
        break;
        case 2://enabling
            if(!en_test_wt&&!en_all)//disable
            {
                for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
                    wt_motor_mode_en(can_channle,i,0);
                    usleep(1*1000);
                    wt_motor_mode_lock(can_channle,i,1);//unlock-0
                }
                en_wt_out=0;
            }

            if(motor_chassis[can_channle][0].param.connect==0)
            {
                for(i=0;i<MAX_MOTOR_NUM_WEITAI;i++){
                    wt_motor_mode_en(can_channle,i,0);//disable
                    usleep(1*1000);
                    wt_motor_mode_lock(can_channle,i,1);//unlock-0
                }
                en_wt_out++;//go to protect
            }
        break;
        case 3://loss protect---------------------------------
            if(motor_chassis[can_channle][0].param.connect==1&&en_all==0)
            {
                en_wt_out=0;
            }
        break;
    }
}
#endif
