#include "base_struct.h"
#include <unistd.h>
#include <sys_time.h>

char en_test_rv=0;
char en_rv_out=0;
int rv_delay=150*0;
float test_cmd_rv[2]={0.4,90};
int rv_connect_cnt=0;
float auto_off_t_rv=99;
float dt_rt=0;
float POS_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-12.5f,-12.5f,-12.5f};
float POS_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM]  ={12.5f,12.5f,12.5f};
float SPD_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-38.2f,-38.2f,-38.2f};
float SPD_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={38.2f,38.2f,38.2f};
float KP_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={0.0f,0.0f,0.0f};
float KP_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={500.0f,500.0f,500.0f};
float KD_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={0.0f,0.0f,0.0f};
float KD_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={5.0f,5.0f,5.0f};
float T_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-12.0f,-12.0f,-12.0f};
float T_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={12.0f,12.0f,12.0f};
float I_MIN[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-12.0f,-12.0f,-12.0f};
float I_MAX[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={12.0f,12.0f,12.0f};
float k_t_i[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={1.0f,1.0f,1.0f};

MotorCommFbd motor_comm_fbd;
OD_Motor_Msg rv_motor_msg[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
uint16_t motor_id_check=0;

float To_180_degrees_rv(float x)
{
    return (x>180?(x-360):(x<-180?(x+360):x));
}

float fmaxf(float x, float y){
    /// Returns maximum of x, y ///
    return (((x)>(y))?(x):(y));
    }

float fminf(float x, float y){
    /// Returns minimum of x, y ///
    return (((x)<(y))?(x):(y));
    }

float fmaxf3(float x, float y, float z){
    /// Returns maximum of x, y, z ///
    return (x > y ? (x > z ? x : z) : (y > z ? y : z));
    }

float fminf3(float x, float y, float z){
    /// Returns minimum of x, y, z ///
    return (x < y ? (x < z ? x : z) : (y < z ? y : z));
    }

void limit_norm(float *x, float *y, float limit){
    /// Scales the lenght of vector (x, y) to be <= limit ///
    float norm = sqrt(*x * *x + *y * *y);
    if(norm > limit){
        *x = *x * limit/norm;
        *y = *y * limit/norm;
        }
    }

int float_to_uint_rv(float x, float x_min, float x_max, int bits){
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
    }

float uint_to_float_rv(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }

union F32
{
    float v_float;
    unsigned int v_int;
    unsigned char buf[4];
}f32;

void float32_to_float16(float *float32,unsigned short int *float16)
{
    unsigned short int temp=0;
    f32.v_float=*float32;
    temp=(f32.buf[3]&0x7F)<<1|((f32.buf[2]&0x80)>>7);
    temp-=112;
    *float16=temp<<10|(f32.buf[2]&0x7F)<<3|f32.buf[1]>>5;
    *float16 |= ((f32.v_int & 0x80000000) >> 16);
}

void float16_to_float32(unsigned short int *float16,float *float32)
{
    unsigned short int temp2=0;
    f32.v_int=0;
    temp2=(((*float16&0x7C00)>>10)+112);
    f32.buf[3]=temp2>>1;
    f32.buf[2]=((temp2&0x01)<<7)|(*float16&0x03FC)>>3;
    f32.buf[1]=(*float16&0x03)<<6;
    f32.v_int |= ((*float16 & 0x8000) << 16);
    *float32=f32.v_float;
}

union RV_TypeConvert
{
    float to_float;
    int to_int;
    unsigned int to_uint;
    uint8_t buf[4];
}rv_type_convert;

union RV_TypeConvert2
{
    int16_t to_int16;
    uint16_t to_uint16;
    uint8_t buf[2];
}rv_type_convert2;

// This function use in ask communication mode.
/*
motor_id:1~0x7FE
kp:0~500
kd:0~50
pos:-12.5rad~12.5rad
spd:-18rad/s~18rad/s
tor:-30Nm~30Nm
*/
void send_motor_ctrl_cmd(char socket_can, uint16_t motor_id,float kp,float kd,float pos,float spd,float tor)//0~14
{
    uint8_t mbox;
    uint16_t i=0;
    int kp_int;
    int kd_int;
    int pos_int;
    int spd_int;
    int tor_int;

    CanTxMsg TxMessage;
    TxMessage.IDE = CAN_ID_STD;
    if(motor_id<7)
        TxMessage.StdId=0x00+motor_id+1;	 //
    else
        TxMessage.StdId=0x00+motor_id+1-7;

    TxMessage.RTR = CAN_RTR_DATA;
    TxMessage.DLC = 8;
    TxMessage.ExtId=0x00;//0x200;	 //
    TxMessage.IDE=0;		  //
    TxMessage.RTR=0;		  //
    if(kp>KP_MAX[socket_can][motor_id]) kp=KP_MAX[socket_can][motor_id];
        else if(kp<KP_MIN[socket_can][motor_id]) kp=KP_MIN[socket_can][motor_id];
    if(kd>KD_MAX[socket_can][motor_id] ) kd=KD_MAX[socket_can][motor_id];
        else if(kd<KD_MIN[socket_can][motor_id]) kd=KD_MIN[socket_can][motor_id];
    if(pos>POS_MAX[socket_can][motor_id])	pos=POS_MAX[socket_can][motor_id];
        else if(pos<POS_MIN[socket_can][motor_id]) pos=POS_MIN[socket_can][motor_id];
    if(spd>SPD_MAX[socket_can][motor_id])	spd=SPD_MAX[socket_can][motor_id];
        else if(spd<SPD_MIN[socket_can][motor_id]) spd=SPD_MIN[socket_can][motor_id];
    if(tor>T_MAX[socket_can][motor_id])	tor=T_MAX[socket_can][motor_id];
        else if(tor<T_MIN[socket_can][motor_id]) tor=T_MIN[socket_can][motor_id];

    kp_int = float_to_uint_rv(kp, KP_MIN[socket_can][motor_id], KP_MAX[socket_can][motor_id], 12);
    kd_int = float_to_uint_rv(kd, KD_MIN[socket_can][motor_id], KD_MAX[socket_can][motor_id], 9);
    pos_int = float_to_uint_rv(pos, POS_MIN[socket_can][motor_id], POS_MAX[socket_can][motor_id], 16);
    spd_int = float_to_uint_rv(spd, SPD_MIN[socket_can][motor_id], SPD_MAX[socket_can][motor_id], 12);
    tor_int = float_to_uint_rv(tor, T_MIN[socket_can][motor_id], T_MAX[socket_can][motor_id], 12);

    TxMessage.Data[0]=0x00|(kp_int>>7);//kp5
    TxMessage.Data[1]=((kp_int&0x7F)<<1)|((kd_int&0x100)>>8);//kp7+kd1
    TxMessage.Data[2]=kd_int&0xFF;
    TxMessage.Data[3]=pos_int>>8;
    TxMessage.Data[4]=pos_int&0xFF;
    TxMessage.Data[5]=spd_int>>4;
    TxMessage.Data[6]=(spd_int&0x0F)<<4|(tor_int>>8);
    TxMessage.Data[7]=tor_int&0xff;

    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
}

//-----------------------------------------------½âÂë
void data_can_rv_anal(motor_measure_t *ptr,float q_rx,float v_rx,float t_rx)//feedback
{
    char i;
    char sum = 0;
    float dt= Get_Cycle_T(100+ptr->param.id);
    float t_temp=0;
    uint16_t _cnt=0,cnt_reg;
    int16_t _temp;
    int inv_q_flag=1;
    if(!ptr->param.q_flag)
        inv_q_flag=-1;
        //id=buf_rx[0];
        ptr->param.connect=1;
        ptr->param.loss_cnt=0;
        ptr->param.rx_dt=dt;

        ptr->param.total_angle_out=	q_rx*57.3;
        ptr->t_now_flt=ptr->param.real_current=t_rx*ptr->param.t_inv_flag_measure*inv_q_flag;
        ptr->param.cnt_rotate=(int)(ptr->param.total_angle_out)/180;
        float total_angle_out_single=fmod(
        (float)(ptr->param.total_angle_out),360);
        ptr->param.total_angle_out_single=total_angle_out_single;

        ptr->q_now=inv_q_flag*To_180_degrees_rv(ptr->param.total_angle_out_single);
        ptr->q_now_flt=To_180_degrees_rv(ptr->q_now+ptr->param.q_reset_angle);
#if 1//use data can data
        ptr->qd_now_flt=ptr->qd_now=inv_q_flag*v_rx*57.3;
#else
        ptr->qd_now_flt=ptr->qd_now=To_180_degrees_rv(ptr->q_now-ptr->param.q_now_reg)/dt;//½ÇËÙ¶ÈÎ¢·Ö  Ê¹ÓÃTD£¿
        //ptr->qd_now_flt=Moving_Median(ptr->param.id,3,ptr->qd_now);
#endif
        ptr->param.q_now_reg=ptr->q_now;
        ptr->param.qd_now_reg=ptr->qd_now;
}

void RV_can_data_repack(char socket_can, CanRxMsg *RxMessage,uint8_t comm_mode)
{
    uint8_t motor_id_t=0;
    uint8_t ack_status=0;
    int pos_int=0;
    int spd_int=0;
    int cur_int=0;
    if(RxMessage->StdId==0x7FF)
    {
        if(RxMessage->Data[2]!=0x01)//determine whether it is a motor feedback instruction
            return;			//it is not a motor feedback instruction
        if((RxMessage->Data[0]==0xff)&&(RxMessage->Data[1]==0xFF))
        {
            motor_comm_fbd.motor_id=RxMessage->Data[3]<<8|RxMessage->Data[4];
            motor_comm_fbd.motor_fbd=0x01;
        }
        else if((RxMessage->Data[0]==0x80)&&(RxMessage->Data[1]==0x80))//inquire failed
        {
            motor_comm_fbd.motor_id=0;
            motor_comm_fbd.motor_fbd=0x80;
        }
        else if((RxMessage->Data[0]==0x7F)&&(RxMessage->Data[1]==0x7F))//reset ID succeed
        {
            motor_comm_fbd.motor_id=1;
            motor_comm_fbd.motor_fbd=0x05;
        }
        else
        {
            motor_comm_fbd.motor_id=RxMessage->Data[0]<<8|RxMessage->Data[1];
            motor_comm_fbd.motor_fbd=RxMessage->Data[3];
        }
    }
    else if(comm_mode==0x00)//Response mode
    {
        ack_status=RxMessage->Data[0]>>5;
        motor_id_t=RxMessage->StdId-1;
        motor_id_check=RxMessage->StdId;
        if(motor_id_t>=0){
            rv_motor_msg[socket_can][motor_id_t].motor_id=motor_id_t;
            if(ack_status==1)//response frame 1 ----->rx here
            {
                pos_int=RxMessage->Data[1]<<8|RxMessage->Data[2];
                spd_int=RxMessage->Data[3]<<4|(RxMessage->Data[4]&0xF0)>>4;
                cur_int=(RxMessage->Data[4]&0x0F)<<8|RxMessage->Data[5];
                int id=rv_motor_msg[socket_can][motor_id_t].motor_id;//0~7

                rv_motor_msg[socket_can][id].angle_actual_rad=uint_to_float_rv(pos_int,POS_MIN[socket_can][id],POS_MAX[socket_can][id],16);
                rv_motor_msg[socket_can][id].speed_actual_rad=uint_to_float_rv(spd_int,SPD_MIN[socket_can][id],SPD_MAX[socket_can][id],12);
                rv_motor_msg[socket_can][id].current_actual_float=uint_to_float_rv(cur_int,I_MIN[socket_can][id],I_MAX[socket_can][id],12);
                rv_motor_msg[socket_can][id].temperature=(RxMessage->Data[6]-50)/2;
                rv_motor_msg[socket_can][id].error=RxMessage->Data[0]&0x1F;

                data_can_rv_anal(&motor_chassis[socket_can][id],
                rv_motor_msg[socket_can][id].angle_actual_rad,
                rv_motor_msg[socket_can][id].speed_actual_rad,
                rv_motor_msg[socket_can][id].current_actual_float*k_t_i[socket_can][id]);

                motor_chassis[socket_can][id].motor.temperature=rv_motor_msg[socket_can][id].temperature;
                motor_chassis[socket_can][id].motor.err_code=rv_motor_msg[socket_can][id].error;
            }
        }
    }
}
//---------------
uint8_t rv_motor_mode_en(char socket_can, char id,char en)
{
    float kp=0;
    float kd=0;
    float pos=0;
    float spd=0;
    float tor=0;
    if(en)
        send_motor_ctrl_cmd(socket_can,id, kp, kd, pos, spd, 0.1);
    else
        send_motor_ctrl_cmd(socket_can,id, kp, kd, pos, spd, 0.0);
  return 0;
}

char data_can_rv_send(char socket_can,motor_measure_t *ptr)
{
    uint8_t canbuft1[8]={0};
/// limit data to be within bounds ///
    int q_flag=1;
    if(ptr->param.q_flag)
        q_flag = 1;
    else
        q_flag = -1;
    float set_q;
    #if 1
    float temp=0;

    if(ptr->cmd_mode==2)
        ptr->set_q=LIMIT(ptr->set_q_test+ptr->set_q_test_bias,-180,180);

    if(ptr->param.q_reset_angle==180)
    {
        if(ptr->set_q>=-180&&ptr->set_q<=-0)
        {
            if(ptr->param.q_flag)
                temp= 180-fabs(ptr->set_q);
            else
                temp= -(180-fabs(ptr->set_q));
        }
        else if(ptr->set_q<=180&&ptr->set_q>=0)
        {
            if(!ptr->param.q_flag)
                temp= 180-fabs(ptr->set_q);
            else
                temp= -(180-fabs(ptr->set_q));
        }
    }
    else
    {
        if(ptr->set_q>=-180&&ptr->set_q<=-0){
            if(!ptr->param.q_flag)
                temp= fabs(ptr->set_q);
            else
                temp= -(fabs(ptr->set_q));
        }else if(ptr->set_q<=180&&ptr->set_q>=0){
            if(ptr->param.q_flag)
                temp= fabs(ptr->set_q);
            else
                temp= -(fabs(ptr->set_q));
        }
    }

    set_q=temp;
    #endif
    ptr->param.set_q=set_q;//for record

    float set_dq=q_flag*ptr->set_qd;
    float set_t=q_flag*ptr->set_t;

    float p_des =  set_q/57.3;
    float v_des =  set_dq/57.3;
    float kp = ptr->stiff*ptr->kp;
    float kd = ptr->stiff*ptr->kd;
    float t_ff = LIMIT(set_t,-ptr->max_t,ptr->max_t); //

    t_ff = LIMIT(t_ff,-ptr->max_t*0.7,ptr->max_t*0.7); //20251226 limit ankle

    if(ptr->param.usb_cmd_mode==2)//
       kp=kd=v_des=0;

    if(ptr->param.control_mode==1)//
    {
        kp=0;
    }
    send_motor_ctrl_cmd(socket_can,ptr->param.id, kp, kd, p_des, v_des, t_ff);

  return 0;
}

char data_can_sample_only_rv(char socket_can,motor_measure_t *ptr)//
{
    uint8_t canbuft1[8];
/// limit data to be within bounds ///
    int q_flag=1;
        if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;
    float set_q=q_flag*To_180_degrees_rv(ptr->set_q-To_180_degrees_rv(ptr->param.q_reset_angle));
    ptr->param.set_q=set_q;
    send_motor_ctrl_cmd(socket_can,ptr->param.id, 0, 0, 0, 0, 0);
  return 0;
}


uint8_t mit_rv_pos_zero(char socket_can,char id)
{
    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage;
    TxMessage.StdId=0x7ff;
    TxMessage.ExtId=0x00;
    TxMessage.IDE=0;
    TxMessage.RTR=0;
    TxMessage.DLC=4;
    TxMessage.Data[0] = 0x00;
    TxMessage.Data[1] = 0x00+id+1;
    TxMessage.Data[2] = 0x00;
    TxMessage.Data[3] = 0x03;

    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
  return 0;
}

void mit_bldc_thread_rv(char socket_can,char en_all,float dt)
{
    char i=0;
    static char state_reg[4]={0};
    static float timer_sin=0;
    static int reg_cmd_mode;
    static int flag_can_switch=0;

    for(i=0;i<MAX_MOTOR_NUM;i++)
    {
        motor_chassis[socket_can][i].param.id=i;
        switch(motor_chassis[socket_can][i].motor.type)
        {
            case EC_10020_24 :// A10020-24 150Nm  18 EC_10020_12, EC_10020_24, EC_6408, EC_8112, EC_8116
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =50.0f;//50
                T_MIN[socket_can][i] =-300.0f;
                T_MAX[socket_can][i] = 300.0f;
                I_MIN[socket_can][i] =-140.0f;
                I_MAX[socket_can][i] = 140.0f;
                k_t_i[socket_can][i]= 2.6f;
            break;
            case EC_6408 ://6408  60Nm  19
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =5.0f;
                T_MIN[socket_can][i] =-60.0f;
                T_MAX[socket_can][i] = 60.0f;
                I_MIN[socket_can][i] =-60.0f;
                I_MAX[socket_can][i] = 60.0f;
                k_t_i[socket_can][i]= 2.35f;
            break;
            case EC_8112 ://8112 90Nm  20
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =5.0f;
                T_MIN[socket_can][i] =-90.0f;
                T_MAX[socket_can][i] = 90.0f;
                I_MIN[socket_can][i] =-60.0f;
                I_MAX[socket_can][i] = 60.0f;
                k_t_i[socket_can][i]= 2.1;
            break;
            case EC_8116://8116 150Nm
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =5.0f;
                T_MIN[socket_can][i] =-150.0f;
                T_MAX[socket_can][i] = 150.0f;
                I_MIN[socket_can][i] =-70.0f;
                I_MAX[socket_can][i] = 70.0f;
                k_t_i[socket_can][i]= 2.35;
            break;
            case EC_10020_12 :// A10020-12 150Nm  18
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =50.0f;//50
                T_MIN[socket_can][i] =-150.0f;
                T_MAX[socket_can][i] = 150.0f;
                I_MIN[socket_can][i] =-70.0f;
                I_MAX[socket_can][i] = 70.0f;
                k_t_i[socket_can][i]= 2.5f;
            break;
            default://6408  60Nm
                POS_MIN[socket_can][i] =-12.5f;
                POS_MAX[socket_can][i] = 12.5f;
                SPD_MIN[socket_can][i] =-18.0f;
                SPD_MAX[socket_can][i] = 18.0f;
                KP_MIN[socket_can][i] =0.0f;
                KP_MAX[socket_can][i] =500.0f;
                KD_MIN[socket_can][i] =0.0f;
                KD_MAX[socket_can][i] =5.0f;
                T_MIN[socket_can][i] =-60.0f;
                T_MAX[socket_can][i] = 60.0f;
                I_MIN[socket_can][i] =-60.0f;
                I_MAX[socket_can][i] = 60.0f;
                k_t_i[socket_can][i]= 2.35f;
            break;
        }
    }

    for(i=0;i<MAX_MOTOR_NUM;i++)
    {
        if(en_rv_out==2)
        {
            if(motor_chassis[socket_can][i].param.connect){
                data_can_rv_send(socket_can,&motor_chassis[socket_can][i]);
                usleep(rv_delay);// 300us = 0.3ms
            }
        }
        else//
        {
            data_can_sample_only_rv(socket_can,&motor_chassis[socket_can][i]);
            //printf("channle=%d send=%d\n",channle,i);
            usleep(rv_delay);
        }
    }

    for(i=0;i<MAX_MOTOR_NUM;i++)
    {
        if((motor_chassis[socket_can][i].reset_q==1||motor_chassis[socket_can][i].cal_div==1)&&motor_chassis[socket_can][i].reset_q_lock==0)
        {
            mit_rv_pos_zero(socket_can,i);
            usleep(rv_delay);
            motor_chassis[socket_can][i].reset_q_lock=1;
            motor_chassis[socket_can][i].reset_q_cnt=0;
            motor_chassis[socket_can][i].reset_q=0;
        }
        if(motor_chassis[socket_can][i].reset_q_lock==1)
        {
                mit_rv_pos_zero(socket_can,i);
                usleep(rv_delay);
                motor_chassis[socket_can][i].reset_q_cnt++;
                if(motor_chassis[socket_can][i].reset_q_cnt>3)
                {
                    motor_chassis[socket_can][i].reset_q_cnt=0;
                    motor_chassis[socket_can][i].reset_q_lock=2;
                }
        }
        if(motor_chassis[socket_can][i].reset_q_lock==2)
        {
             motor_chassis[socket_can][i].reset_q_delay_timer+=dt;
             if(motor_chassis[socket_can][i].reset_q_delay_timer>3.5)
             {
                 motor_chassis[socket_can][i].reset_q_delay_timer=0;
                 motor_chassis[socket_can][i].reset_q_lock=0;
                 motor_chassis[socket_can][i].reset_q=0;
                 motor_chassis[socket_can][i].reset_q_cnt=0;
             }
        }
    }

    dt_rt=dt;
    switch(en_rv_out)//--
    {
        case 0://
            auto_off_t_rv+=dt;
            if(auto_off_t_rv>0.5&&1)//
            {
                auto_off_t_rv=0;
                for(i=0;i<MAX_MOTOR_NUM;i++)
                {
                    rv_motor_mode_en(socket_can,i,0);
                    usleep(rv_delay);
                }
            }
            else if(en_test_rv||en_all)
            {
                for(i=0;i<MAX_MOTOR_NUM;i++)
                {
                    rv_motor_mode_en(socket_can,i,1);
                    usleep(rv_delay);
                }
                en_rv_out++;
                auto_off_t_rv=0;
            }
        break;
        case 1://
            auto_off_t_rv+=dt;
            if(auto_off_t_rv>0.5&&1)//
            {
                auto_off_t_rv=0;
                en_rv_out++;
            }
            for(i=0;i<MAX_MOTOR_NUM;i++){
                rv_motor_mode_en(socket_can,i,1);//
                usleep(rv_delay);   //
            }
        break;
        case 2://
            if(!en_test_rv&&!en_all)//
            {
                for(i=0;i<MAX_MOTOR_NUM;i++){
                    rv_motor_mode_en(socket_can,i,0);
                    usleep(rv_delay);
                }
                en_rv_out=0;
            }
        break;
        default:
            auto_off_t_rv=0;
        break;
    }
}
