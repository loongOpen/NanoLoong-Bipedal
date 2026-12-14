#include "base_struct.h"
#include <unistd.h>
#include <sys_time.h>
char en_test=0;
char en_mit_out=0;
int mit_delay=130*1;
int mit_connect_cnt=0;
float test_cmd[2]={3.5,25};
float P_MIN_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-12.5f,-12.5f,-12.5f};
float P_MAX_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM]  ={12.5f,12.5f,12.5f};
float V_MIN_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-38.2f,-38.2f,-38.2f};
float V_MAX_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={38.2f,38.2f,38.2f};
float KP_MIN_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={0.0f,0.0f,0.0f};
float KP_MAX_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={500.0f,500.0f,500.0f};
float KD_MIN_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={0.0f,0.0f,0.0f};
float KD_MAX_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={5.0f,5.0f,5.0f};
float T_MIN_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={-12.0f,-12.0f,-12.0f};
float T_MAX_CAN_MIT[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={12.0f,12.0f,12.0f};
float T_2_CU[MAX_CAN_CHANNELS][MAX_MOTOR_NUM] ={1.0f,1.0f,1.0f};

static float To_180_degrees(float x)
{
    return (x>180?(x-360):(x<-180?(x+360):x));
}

float fmaxf_mit(float x, float y){
    /// Returns maximum of x, y ///
    return (((x)>(y))?(x):(y));
    }

float fminf_mit(float x, float y){
    /// Returns minimum of x, y ///
    return (((x)<(y))?(x):(y));
    }

int float_to_uint_mit(float x, float x_min, float x_max, int bits){
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    x=LIMIT(x,x_min,x_max);
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
    }

float uint_to_float_mit(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}

uint16_t float_to_uint_gim(float v,float v_min,float v_max,uint32_t width)
{
    float temp;
    int32_t utemp;
    temp=((v-v_min)/(v_max-v_min))*((float)width);
    utemp=(int32_t)temp;
    if(utemp<0)utemp=0;
    if(utemp>width)utemp=width;
    return utemp;
}

uint8_t mit_motor_mode_en(char socket_can, char id,char en){
    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage;

    TxMessage.StdId=0x00+id+1;
    TxMessage.ExtId=0x00;
    TxMessage.IDE=0;
    TxMessage.RTR=0;
    TxMessage.DLC=8;
    TxMessage.Data[0] = 0xFF;
    TxMessage.Data[1] = 0xFF;
    TxMessage.Data[2] = 0xFF;
    TxMessage.Data[3] = 0xFF;
    TxMessage.Data[4] = 0xFF;
    TxMessage.Data[5] = 0xFF;
    TxMessage.Data[6] = 0xFF;
    if(en)
        TxMessage.Data[7] = 0xFC;
    else
        TxMessage.Data[7] = 0xFD;

    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);

  return 0;
}

uint8_t mit_set_pos_zero( char socket_can, char id){
    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage;

    TxMessage.StdId=0x00+id+1;
    TxMessage.ExtId=0x00;
    TxMessage.IDE=0;
    TxMessage.RTR=0;
    TxMessage.DLC=8;
    TxMessage.Data[0] = 0xFF;
    TxMessage.Data[1] = 0xFF;
    TxMessage.Data[2] = 0xFF;
    TxMessage.Data[3] = 0xFF;
    TxMessage.Data[4] = 0xFF;
    TxMessage.Data[5] = 0xFF;
    TxMessage.Data[6] = 0xFF;
    TxMessage.Data[7] = 0xFE;

    can_channel_send(socket_can, TxMessage.StdId, TxMessage.Data, TxMessage.DLC);
  return 0;
}

int qd_mid_f_mit=3;
uint16_t int_temp;
float over_reg1[1000]={0};
float over_reg2[1000]={0};
float over_reg3[1000]={0};
int over_cnt1=0;
int over_cnt2=0;
int over_cnt3=0;
int en_over_save1=0;
int en_over_save2=0;
int en_over_save3=0;
float t_check_over=12;
float err_dead=1.2;
void data_can_mit_anal(char channle,motor_measure_t *ptr,uint8_t buf_rx[8])
{
    char i;
    char sum = 0;
    float dt= Get_Cycle_T(50+channle*MAX_MOTOR_NUM+ptr->param.id);
    float t_temp=0;
    uint16_t _cnt=0,cnt_reg;

    int inv_q_flag=1;
    if(!ptr->param.q_flag)
        inv_q_flag=-1;

    ptr->param.connect=1;
    ptr->param.loss_cnt=0;
    ptr->param.rx_dt=dt;

    uint16_t p_int = (buf_rx[1]<<8)|buf_rx[2];
    uint16_t v_int = (buf_rx[3]<<4)|(buf_rx[4]>>4);
    uint16_t i_int = ((buf_rx[4]&0xF)<<8)|buf_rx[5];

    p_int = (buf_rx[1]<<8)|buf_rx[2];
    v_int = (buf_rx[3]<<4)|(buf_rx[4]>>4);
    i_int = ((buf_rx[4]&0xF)<<8)|buf_rx[5];

    ptr->param.total_angle_out=	 uint_to_float_mit(p_int, P_MIN_CAN_MIT[channle][ptr->param.id], P_MAX_CAN_MIT[channle][ptr->param.id], 16)*57.3;
    ptr->t_now_flt= ptr->t_now = uint_to_float_mit(i_int, -T_MAX_CAN_MIT[channle][ptr->param.id], T_MAX_CAN_MIT[channle][ptr->param.id], 12)*inv_q_flag;

    ptr->param.cnt_rotate=(int)(ptr->param.total_angle_out)/180;
    float total_angle_out_single=fmod(
    (float)(ptr->param.total_angle_out),360);
    ptr->param.total_angle_out_single=total_angle_out_single;

    ptr->q_now=To_180_degrees(ptr->param.total_angle_out_single)*inv_q_flag;
    ptr->q_now_flt=To_180_degrees(ptr->q_now+ptr->param.q_reset_angle);

    float temp_spd=uint_to_float_mit(v_int,V_MIN_CAN_MIT[channle][ptr->param.id],V_MAX_CAN_MIT[channle][ptr->param.id],12);
    ptr->qd_now_flt=ptr->qd_now=temp_spd*57.3*inv_q_flag;

//    ptr->qd_now=To_180_degrees(ptr->q_now-ptr->param.q_now_reg)/dt;
//    ptr->qd_now_flt=0.1*ptr->qd_now+0.9*ptr->qd_now_flt;
    ptr->param.q_now_reg=ptr->q_now;
    ptr->param.qd_now_reg=ptr->qd_now;
#if CAN_DEBUG_LEVEL==1
    printf("rx_channle=%d id=%d q=%.2f dq=%.2f tau=%.3f\n",channle,ptr->param.id,ptr->q_now,ptr->qd_now,ptr->t_now);
#endif
}

float v_des_ff[MAX_MOTOR_NUM];
float t_des_ff[MAX_MOTOR_NUM];
float k_spd_all=5;//butler new
char data_can_mit_send(char socket_can, motor_measure_t *ptr){//
    uint8_t canbuft_mit1[MAX_MOTOR_NUM]={0};
    int q_flag=1;
    float set_q;

    if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;

    if(ptr->cmd_mode==2)
        ptr->set_q=LIMIT(ptr->set_q_test+ptr->set_q_test_bias,-180,180);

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

    ptr->param.set_q=set_q;//for record

    float set_dq=q_flag*ptr->set_qd/57.3;
    float set_t=q_flag*ptr->set_t;

    float p_des = fminf_mit(fmaxf_mit(P_MIN_CAN_MIT[socket_can][ptr->param.id], set_q/57.3), P_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float v_des = fminf_mit(fmaxf_mit(V_MIN_CAN_MIT[socket_can][ptr->param.id], set_dq), V_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kp = fminf_mit(fmaxf_mit(KP_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kp), KP_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kd = fminf_mit(fmaxf_mit(KD_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kd), KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float t_ff = fminf_mit(fmaxf_mit(T_MIN_CAN_MIT[socket_can][ptr->param.id],LIMIT(set_t,-ptr->max_t,ptr->max_t)), T_MAX_CAN_MIT[socket_can][ptr->param.id]); //×îÖÕ·¢ËÍµÄÁ¦¾ØÇ°À¡
    t_des_ff[ptr->param.id]=t_ff;
    if(ptr->param.usb_cmd_mode==2)//
       kp=kd=v_des=0;

    if(ptr->param.control_mode==1){//
        kp=0;
        kd=LIMIT(kd,KD_MIN_CAN_MIT[socket_can][ptr->param.id],KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
        v_des_ff[ptr->param.id]=v_des=LIMIT(set_dq*k_spd_all,V_MIN_CAN_MIT[socket_can][ptr->param.id],V_MAX_CAN_MIT[socket_can][ptr->param.id]);//butler
    }

    /// convert floats to unsigned ints ///
    uint16_t p_int = float_to_uint_mit(p_des, P_MIN_CAN_MIT[socket_can][ptr->param.id], P_MAX_CAN_MIT[socket_can][ptr->param.id], 16);
    uint16_t v_int = float_to_uint_mit(v_des, V_MIN_CAN_MIT[socket_can][ptr->param.id], V_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t kp_int = float_to_uint_mit(kp, KP_MIN_CAN_MIT[socket_can][ptr->param.id], KP_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t kd_int = float_to_uint_mit(kd, KD_MIN_CAN_MIT[socket_can][ptr->param.id], KD_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t t_int = float_to_uint_mit(t_ff, T_MIN_CAN_MIT[socket_can][ptr->param.id], T_MAX_CAN_MIT[socket_can][ptr->param.id], 12);

    canbuft_mit1[0] = p_int>>8;
    canbuft_mit1[1] = p_int&0xFF;
    canbuft_mit1[2] = v_int>>4;
    canbuft_mit1[3] = ((v_int&0xF)<<4)|(kp_int>>8);
    canbuft_mit1[4] = kp_int&0xFF;
    canbuft_mit1[5] = kd_int>>4;
    canbuft_mit1[6] = ((kd_int&0xF)<<4)|(t_int>>8);
    canbuft_mit1[7] = t_int&0xff;

    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage1;
    TxMessage1.StdId=0x00+ptr->param.id+1;
    TxMessage1.ExtId=0x00;
    TxMessage1.IDE=0;
    TxMessage1.RTR=0;
    TxMessage1.DLC=8;
    TxMessage1.Data[0] = canbuft_mit1[0];
    TxMessage1.Data[1] = canbuft_mit1[1];
    TxMessage1.Data[2] = canbuft_mit1[2];
    TxMessage1.Data[3] = canbuft_mit1[3];
    TxMessage1.Data[4] = canbuft_mit1[4];
    TxMessage1.Data[5] = canbuft_mit1[5];
    TxMessage1.Data[6] = canbuft_mit1[6];
    TxMessage1.Data[7] = canbuft_mit1[7];
    //printf("sent mit=%d p_des=%f stiff=%f kp=%f kd =%f ptr->set_t=%f t_ff=%f\n",ptr->param.id,p_des*57.3,ptr->stiff,kp,kd,ptr->set_t,t_ff);
    can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC);
  return 0;
}

float v_des_limit=1.5;
char data_can_pos_send(char socket_can, motor_measure_t *ptr){
    uint8_t canbuft_mit1[MAX_MOTOR_NUM]={0};
    int q_flag=1;
    float set_q;

    if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;
    if(ptr->cmd_mode==2)
        ptr->set_q=LIMIT(ptr->set_q_test+ptr->set_q_test_bias,-180,180);

    ptr->param.set_q=set_q;//for record

    float set_dq=q_flag*ptr->set_qd/57.3;
    float set_t=q_flag*ptr->set_t;

    float p_des = fminf_mit(fmaxf_mit(P_MIN_CAN_MIT[socket_can][ptr->param.id], set_q/57.3), P_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float v_des = fminf_mit(fmaxf_mit(V_MIN_CAN_MIT[socket_can][ptr->param.id], set_dq), V_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kp = fminf_mit(fmaxf_mit(KP_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kp), KP_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kd = fminf_mit(fmaxf_mit(KD_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kd), KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float t_ff = fminf_mit(fmaxf_mit(T_MIN_CAN_MIT[socket_can][ptr->param.id],LIMIT(set_t,-ptr->max_t,ptr->max_t)), T_MAX_CAN_MIT[socket_can][ptr->param.id]);
    t_des_ff[ptr->param.id]=t_ff;
    if(ptr->param.usb_cmd_mode==2)//
       kp=kd=v_des=0;

    if(ptr->param.control_mode==1){//
        kp=0;
        kd=LIMIT(kd,KD_MIN_CAN_MIT[socket_can][ptr->param.id],KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
        v_des_ff[ptr->param.id]=v_des=LIMIT(set_dq*k_spd_all,V_MIN_CAN_MIT[socket_can][ptr->param.id],V_MAX_CAN_MIT[socket_can][ptr->param.id]);//butler
    }

    /// convert floats to unsigned ints ///
    v_des=kd;
  //v_des=v_des_limit;

    uint8_t *pbuf, *vbuf;
    pbuf=(uint8_t*)&p_des;
    vbuf=(uint8_t*)&v_des;

    canbuft_mit1[0] = *pbuf;
    canbuft_mit1[1] = *(pbuf+1);
    canbuft_mit1[2] = *(pbuf+2);
    canbuft_mit1[3] = *(pbuf+3);

    canbuft_mit1[4] = *vbuf;
    canbuft_mit1[5] = *(vbuf+1);
    canbuft_mit1[6] = *(vbuf+2);
    canbuft_mit1[7] = *(vbuf+3);

    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage1;
    TxMessage1.StdId=0x100+ptr->param.id+1;	 //
    TxMessage1.ExtId=0x00;//
    TxMessage1.IDE=0;		  //
    TxMessage1.RTR=0;		  //
    TxMessage1.DLC=8;							 //
    TxMessage1.Data[0] = canbuft_mit1[0];//
    TxMessage1.Data[1] = canbuft_mit1[1];
    TxMessage1.Data[2] = canbuft_mit1[2];
    TxMessage1.Data[3] = canbuft_mit1[3];
    TxMessage1.Data[4] = canbuft_mit1[4];
    TxMessage1.Data[5] = canbuft_mit1[5];
    TxMessage1.Data[6] = canbuft_mit1[6];
    TxMessage1.Data[7] = canbuft_mit1[7];

    can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC);
  return 0;
}

char data_can_tau_pos_send(char socket_can, motor_measure_t *ptr){//
    uint8_t canbuft_mit1[MAX_MOTOR_NUM]={0};
    int q_flag=1;
    float set_q;

    if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;
    if(ptr->cmd_mode==2)
        ptr->set_q=LIMIT(ptr->set_q_test+ptr->set_q_test_bias,-180,180);

    ptr->param.set_q=set_q;//for record

    float set_dq=q_flag*ptr->set_qd/57.3;
    float set_t=q_flag*ptr->set_t;

    float p_des = fminf_mit(fmaxf_mit(P_MIN_CAN_MIT[socket_can][ptr->param.id], set_q/57.3), P_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float v_des = fminf_mit(fmaxf_mit(V_MIN_CAN_MIT[socket_can][ptr->param.id], set_dq), V_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kp = fminf_mit(fmaxf_mit(KP_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kp), KP_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kd = fminf_mit(fmaxf_mit(KD_MIN_CAN_MIT[socket_can][ptr->param.id], ptr->stiff*ptr->kd), KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float t_ff = fminf_mit(fmaxf_mit(T_MIN_CAN_MIT[socket_can][ptr->param.id],LIMIT(set_t,-ptr->max_t,ptr->max_t)), T_MAX_CAN_MIT[socket_can][ptr->param.id]); //×îÖÕ·¢ËÍµÄÁ¦¾ØÇ°À¡
    t_des_ff[ptr->param.id]=t_ff;
    if(ptr->param.usb_cmd_mode==2)//idle mode 
       kp=kd=v_des=0;

    if(ptr->param.control_mode==1){//spd mode
        kp=0;
        kd=LIMIT(kd,KD_MIN_CAN_MIT[socket_can][ptr->param.id],KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
        v_des_ff[ptr->param.id]=v_des=LIMIT(set_dq*k_spd_all,V_MIN_CAN_MIT[socket_can][ptr->param.id],V_MAX_CAN_MIT[socket_can][ptr->param.id]);//butler
    }

    /// convert floats to unsigned ints ///
    v_des=v_des_limit;

    uint8_t *pbuf, *vbuf, *ibuf;
    uint16_t uint16_t_vel = v_des*100;
    uint16_t uint16_t_cur  = t_ff*T_2_CU[socket_can][ptr->param.id]*10000;

    pbuf=(uint8_t*)&p_des;
    vbuf=(uint8_t*)&uint16_t_vel;
    ibuf=(uint8_t*)&uint16_t_cur;

    canbuft_mit1[0] = *pbuf;
    canbuft_mit1[1] = *(pbuf+1);
    canbuft_mit1[2] = *(pbuf+2);
    canbuft_mit1[3] = *(pbuf+3);

    canbuft_mit1[4] = *vbuf;
    canbuft_mit1[5] = *(vbuf+1);

    canbuft_mit1[6] = *ibuf;
    canbuft_mit1[7] = *(ibuf+1);

    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage1;
    TxMessage1.StdId=0x300+ptr->param.id+1;

    TxMessage1.ExtId=0x00;
    TxMessage1.IDE=0;
    TxMessage1.RTR=0;
    TxMessage1.DLC=8;
    TxMessage1.Data[0] = canbuft_mit1[0];
    TxMessage1.Data[1] = canbuft_mit1[1];
    TxMessage1.Data[2] = canbuft_mit1[2];
    TxMessage1.Data[3] = canbuft_mit1[3];
    TxMessage1.Data[4] = canbuft_mit1[4];
    TxMessage1.Data[5] = canbuft_mit1[5];
    TxMessage1.Data[6] = canbuft_mit1[6];
    TxMessage1.Data[7] = canbuft_mit1[7];

    can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC);
  return 0;
}

char data_can_sample_only(char socket_can, motor_measure_t *ptr){
    uint8_t canbuft1[8];
/// limit data to be within bounds ///
    int q_flag=1;
    if(ptr->param.q_flag)
        q_flag=1;
    else
        q_flag=-1;
    float set_q=q_flag*To_180_degrees(ptr->set_q-To_180_degrees(ptr->param.q_reset_angle));
    ptr->param.set_q=set_q;

    float p_des = fminf_mit(fmaxf_mit(P_MIN_CAN_MIT[socket_can][ptr->param.id], set_q/57.3), P_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float v_des = fminf_mit(fmaxf_mit(V_MIN_CAN_MIT[socket_can][ptr->param.id], 0/57.3), V_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kp = fminf_mit(fmaxf_mit(KP_MIN_CAN_MIT[socket_can][ptr->param.id],  0), KP_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float kd = fminf_mit(fmaxf_mit(KD_MIN_CAN_MIT[socket_can][ptr->param.id],  0), KD_MAX_CAN_MIT[socket_can][ptr->param.id]);
    float t_ff = fminf_mit(fmaxf_mit(T_MIN_CAN_MIT[socket_can][ptr->param.id], 0), T_MAX_CAN_MIT[socket_can][ptr->param.id]);
    /// convert floats to unsigned ints ///
    uint16_t p_int = float_to_uint_mit(p_des, P_MIN_CAN_MIT[socket_can][ptr->param.id], P_MAX_CAN_MIT[socket_can][ptr->param.id], 16);
    uint16_t v_int = float_to_uint_mit(v_des, V_MIN_CAN_MIT[socket_can][ptr->param.id], V_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t kp_int = float_to_uint_mit(kp, KP_MIN_CAN_MIT[socket_can][ptr->param.id], KP_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t kd_int = float_to_uint_mit(kd, KD_MIN_CAN_MIT[socket_can][ptr->param.id], KD_MAX_CAN_MIT[socket_can][ptr->param.id], 12);
    uint16_t t_int = float_to_uint_mit(t_ff, T_MIN_CAN_MIT[socket_can][ptr->param.id], T_MAX_CAN_MIT[socket_can][ptr->param.id], 12);

    canbuft1[0] = p_int>>8;
    canbuft1[1] = p_int&0xFF;
    canbuft1[2] = v_int>>4;
    canbuft1[3] = ((v_int&0xF)<<4)|(kp_int>>8);
    canbuft1[4] = kp_int&0xFF;
    canbuft1[5] = kd_int>>4;
    canbuft1[6] = ((kd_int&0xF)<<4)|(t_int>>8);
    canbuft1[7] = t_int&0xff;

    uint8_t mbox;
    uint16_t i=0;
    CanTxMsg TxMessage1;

    TxMessage1.StdId=0x00+ptr->param.id+1;
    TxMessage1.ExtId=0x00;
    TxMessage1.IDE=0;
    TxMessage1.RTR=0;
    TxMessage1.DLC=8;
    TxMessage1.Data[0] = canbuft1[0];
    TxMessage1.Data[1] = canbuft1[1];
    TxMessage1.Data[2] = canbuft1[2];
    TxMessage1.Data[3] = canbuft1[3];
    TxMessage1.Data[4] = canbuft1[4];
    TxMessage1.Data[5] = canbuft1[5];
    TxMessage1.Data[6] = canbuft1[6];
    TxMessage1.Data[7] = canbuft1[7];
    //printf("can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC)\n");
    can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC);

  return 0;
}

//
void data_can_agicap_anal(char channle, motor_measure_t *ptr,uint8_t buf_rx[8])//
{
    char i;
    char sum = 0;
    float dt= Get_Cycle_T(ptr->param.id+50);
    float t_temp=0;
    uint16_t _cnt=0,cnt_reg;

    ptr->param.connect=1;
    ptr->param.loss_cnt=0;
    ptr->param.rx_dt=dt;

    ptr->q_now_flt=ptr->q_now=LIMIT((float)buf_rx[2] / 254.0,0,1)*180;
    ptr->qd_now_flt=ptr->qd_now=LIMIT((float)buf_rx[3] / 254.0,0,1)*180;
    ptr->t_now_flt=ptr->t_now=LIMIT((float)buf_rx[4] / 254.0,0,1)*100.0f;
}


float force_agi_cap=1;
float velocity_agi_cap=1;
float set_q_agi_cap=90;
char data_can_cap_agi_send(int socket_can, motor_measure_t *ptr){//
    char canbuft_mit1[20]={0};
    float position;
    uint8_t data[8] = {0};
    position = fabs(ptr->set_q)/150.;
    //position = fabs(set_q_agi_cap)/180.;//simple test
    uint8_t pos = LIMIT(position,0,1) * 255.0f;
    uint8_t vel = LIMIT(velocity_agi_cap,0,1) * 255.0f;
    uint8_t frc = LIMIT(force_agi_cap,0,1) * 255.0f;

    canbuft_mit1[0] = 0x00;          //
    canbuft_mit1[1] = pos;           //
    canbuft_mit1[2] = vel;           //
    canbuft_mit1[3] = frc;           //
    canbuft_mit1[4] = 0xFF;          //
    canbuft_mit1[5] = 0xFF;          //
    canbuft_mit1[6] = 0;//(position < 0.5f) ? 0x01 : 0x00;  //
    canbuft_mit1[7] = 0x00;          //

    char mbox;
    unsigned int i=0;
    CanTxMsg TxMessage1;
    TxMessage1.StdId=8;
    TxMessage1.ExtId=0x00;//0x200;	 // ÉèÖÃÀ©Õ¹±êÊ¾·û£¨29Î»£©
    TxMessage1.IDE=0;		  // Ê¹ÓÃÀ©Õ¹±êÊ¶·û
    TxMessage1.RTR=0;		  // ÏûÏ¢ÀàÐÍÎªÊý¾ÝÖ¡£¬Ò»Ö¡8Î»
    TxMessage1.DLC=8;							 // ·¢ËÍÁ½Ö¡ÐÅÏ¢
    TxMessage1.Data[0] = canbuft_mit1[0];
    TxMessage1.Data[1] = canbuft_mit1[1];
    TxMessage1.Data[2] = canbuft_mit1[2];
    TxMessage1.Data[3] = canbuft_mit1[3];
    TxMessage1.Data[4] = canbuft_mit1[4];
    TxMessage1.Data[5] = canbuft_mit1[5];
    TxMessage1.Data[6] = canbuft_mit1[6];
    TxMessage1.Data[7] = canbuft_mit1[7];

    can_channel_send(socket_can, TxMessage1.StdId, TxMessage1.Data, TxMessage1.DLC);
  return 0;
}

//
void mit_bldc_thread(char channle,char en_all,float dt)
{
    char i=0;
    static int flag_can_switch=0;
    static float auto_off_t=99;
    static float timer_sin=0;
    static int reg_cmd_mode;
    static int spi_link_flag[MAX_CAN_CHANNELS]={0};
    static float spi_link_timer[MAX_CAN_CHANNELS]={0};
    static int cap_init_lstm[MAX_CAN_CHANNELS]={0};
    static float cap_init_timer[MAX_CAN_CHANNELS]={0};

    for(i=0;i<MAX_MOTOR_NUM;i++){
        motor_chassis[channle][i].param.id=i;
        switch(motor_chassis[channle][i].motor.type){
            case DM_3508:
            P_MIN_CAN_MIT[channle][i] =-12.566f;
            P_MAX_CAN_MIT[channle][i]  =12.566f;
            V_MIN_CAN_MIT[channle][i] =-50.0f;
            V_MAX_CAN_MIT[channle][i] = 50.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-5.0f;
            T_MAX_CAN_MIT[channle][i] = 5.0f;

            T_2_CU[channle][i] =  0.5439;
            break;
            case DM_J4310:
            P_MIN_CAN_MIT[channle][i] =-12.5f;
            P_MAX_CAN_MIT[channle][i]  =12.5f;
            V_MIN_CAN_MIT[channle][i] =-30.0f;
            V_MAX_CAN_MIT[channle][i] = 30.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-10.0f;
            T_MAX_CAN_MIT[channle][i] = 10.0f;

            T_2_CU[channle][i] =  0.945;
            break;
            case DM_J4340:
            P_MIN_CAN_MIT[channle][i] =-12.5f;
            P_MAX_CAN_MIT[channle][i]  =12.5f;
            V_MIN_CAN_MIT[channle][i] =-8.0f;
            V_MAX_CAN_MIT[channle][i] = 8.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-28.0f;
            T_MAX_CAN_MIT[channle][i] = 28.0f;

            T_2_CU[channle][i] =  4.074;
            break;
            case DM_6006://
            P_MIN_CAN_MIT[channle][i] =-12.5f;
            P_MAX_CAN_MIT[channle][i]  =12.5f;
            V_MIN_CAN_MIT[channle][i] =-45.0f;
            V_MAX_CAN_MIT[channle][i] = 45.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-12.0f;
            T_MAX_CAN_MIT[channle][i] = 12.0f;

            T_2_CU[channle][i] =  0.7308;
            break;
            case DM_8006 ://
            P_MIN_CAN_MIT[channle][i] =-12.5f;
            P_MAX_CAN_MIT[channle][i]  =12.5f;
            V_MIN_CAN_MIT[channle][i] =-45.0f;
            V_MAX_CAN_MIT[channle][i] = 45.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-120.0f;
            T_MAX_CAN_MIT[channle][i] = 120.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            case DM_6248P://
            P_MIN_CAN_MIT[channle][i] =-12.566f;
            P_MAX_CAN_MIT[channle][i]  =12.566f;
            V_MIN_CAN_MIT[channle][i] =-20.0f;
            V_MAX_CAN_MIT[channle][i] = 20.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-120.0f;
            T_MAX_CAN_MIT[channle][i] = 120.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            case LZ_RS00://
            P_MIN_CAN_MIT[channle][i] =-12.57f;
            P_MAX_CAN_MIT[channle][i]  =12.57f;
            V_MIN_CAN_MIT[channle][i] =-33.0f;
            V_MAX_CAN_MIT[channle][i] = 33.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-14.0f;
            T_MAX_CAN_MIT[channle][i] = 14.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            case LZ_RS02://
            P_MIN_CAN_MIT[channle][i] =-12.57f;
            P_MAX_CAN_MIT[channle][i]  =12.57f;
            V_MIN_CAN_MIT[channle][i] =-44.0f;
            V_MAX_CAN_MIT[channle][i] = 44.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-17.0f;
            T_MAX_CAN_MIT[channle][i] = 17.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            case LZ_RS06://
            P_MIN_CAN_MIT[channle][i] =-12.57f;
            P_MAX_CAN_MIT[channle][i]  =12.57f;
            V_MIN_CAN_MIT[channle][i] =-50.0f;
            V_MAX_CAN_MIT[channle][i] = 50.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =5000.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =100.0f;

            T_MIN_CAN_MIT[channle][i] =-36.0f;
            T_MAX_CAN_MIT[channle][i] = 36.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            case LZ_EL05://
            P_MIN_CAN_MIT[channle][i] =-12.57f;
            P_MAX_CAN_MIT[channle][i]  =12.57f;
            V_MIN_CAN_MIT[channle][i] =-50.0f;
            V_MAX_CAN_MIT[channle][i] = 50.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-6.0f;
            T_MAX_CAN_MIT[channle][i] = 6.0f;

            T_2_CU[channle][i] =  1.020;
            break;
            default:
            P_MIN_CAN_MIT[channle][i] =-12.5f;
            P_MAX_CAN_MIT[channle][i]  =12.5f;
            V_MIN_CAN_MIT[channle][i] =-30.0f;
            V_MAX_CAN_MIT[channle][i] = 30.0f;
            KP_MIN_CAN_MIT[channle][i] =0.0f;
            KP_MAX_CAN_MIT[channle][i] =500.0f;
            KD_MIN_CAN_MIT[channle][i] =0.0f;
            KD_MAX_CAN_MIT[channle][i] =5.0f;

            T_MIN_CAN_MIT[channle][i] =-10.0f;
            T_MAX_CAN_MIT[channle][i] = 10.0f;

            T_2_CU[channle][i] =  1;
            break;
            }
        }

//-------------------------------------------------------------------
        if(spi_link_flag[channle]==0&&en_all==0&&motor_chassis[channle][7].motor.type==AGICAP){
            if(motor_chassis[channle][7].param.connect)
                spi_link_timer[channle]+=dt;
            can_init_sel(channle);
            usleep(1000*10);
        }else
            spi_link_timer[channle]=0;

        if(spi_link_timer[channle]>2){//----------wait for cap
            spi_link_timer[channle]=0;
            spi_link_flag[channle]=1;
            printf("data_can_cap_agi_send(channle=[%d]) connect!!!\n",channle);
        }

        if(motor_chassis[channle][7].motor.type==AGICAP){
            data_can_cap_agi_send(channle,&motor_chassis[channle][7]);//cap 0
            usleep(500);
            if(spi_link_flag[channle]==1&&en_all==0&&(motor_chassis[channle][7].param.connect==0)){
                printf("spi_link_flag(channle=[%d]) loss!!!\n",channle);

                spi_link_timer[channle]=0;
                spi_link_flag[channle]=0;
                cap_init_lstm[channle]=0;

                can_init();//-----------------------------
            }
        }else
            spi_link_flag[channle]=1;//no cap mode


        if(spi_link_flag[channle]==1){//------------------need repower robot 48V
            if(motor_chassis[channle][7].motor.type==AGICAP){
                switch(cap_init_lstm[channle]){
                    case 0:
                        cap_init_lstm[channle]++;
                    break;
                    case 1:
                        motor_chassis[channle][7].set_q=10;

                        cap_init_timer[channle]+=dt;
                    if(cap_init_timer[channle]>2){
                        cap_init_timer[channle]=0;
                        cap_init_lstm[channle]++;
                    }
                    break;
                    case 2:
                        motor_chassis[channle][7].set_q=90;

                        cap_init_timer[channle]+=dt;
                    if(cap_init_timer[channle]>2){
                        cap_init_timer[channle]=0;
                        cap_init_lstm[channle]++;
                    }
                    break;
                    case 3:
                        motor_chassis[channle][7].set_q=10;
                        cap_init_timer[channle]+=dt;
                    if(cap_init_timer[channle]>2){
                        cap_init_timer[channle]=0;
                        cap_init_lstm[channle]++;
                    }
                    break;
                }
            }
            //sin test mode
            timer_sin+=dt*test_cmd[0];
            mit_connect_cnt=0;
            for(i=0;i<MAX_MOTOR_NUM;i++){
                if(motor_chassis[channle][i].param.connect)
                    mit_connect_cnt++;
                if(reg_cmd_mode!=motor_chassis[channle][0].cmd_mode||!en_all){
                    motor_chassis[channle][i].set_q_test_bias=motor_chassis[channle][i].q_now_flt;
                    timer_sin=0;
                }
                if(motor_chassis[channle][i].cmd_mode==2){
                    motor_chassis[channle][i].set_q_test=sin(timer_sin)*test_cmd[1];
                }
            }
            reg_cmd_mode=motor_chassis[channle][0].cmd_mode;
            //reset q mode
            for(i=0;i<MAX_MOTOR_NUM;i++){
                if((motor_chassis[channle][i].reset_q==1||motor_chassis[channle][i].cal_div==1)&&motor_chassis[channle][i].reset_q_lock==0){
                        printf("!!!chanle=%d motor[%d] reset!!!!\n",channle,i);
                        mit_set_pos_zero(channle,i);
                        usleep(mit_delay);
                        motor_chassis[channle][i].reset_q_lock=1;
                        motor_chassis[channle][i].reset_q_cnt=0;
                        motor_chassis[channle][i].reset_q=0;
                }
                if(motor_chassis[channle][i].reset_q_lock==1)
                {
                        mit_set_pos_zero(channle,i);
                        usleep(mit_delay);
                        motor_chassis[channle][i].reset_q_cnt++;
                        if(motor_chassis[channle][i].reset_q_cnt>1)
                        {
                            motor_chassis[channle][i].reset_q_cnt=0;
                            motor_chassis[channle][i].reset_q_lock=2;
                        }
                }
                if(motor_chassis[channle][i].reset_q_lock==2)
                {
                     motor_chassis[channle][i].reset_q_delay_timer+=dt;
                     if(motor_chassis[channle][i].reset_q_delay_timer>3.5)
                     {
                         motor_chassis[channle][i].reset_q_delay_timer=0;
                         motor_chassis[channle][i].reset_q_lock=0;
                         motor_chassis[channle][i].reset_q=0;
                         motor_chassis[channle][i].reset_q_cnt=0;
                         motor_chassis[channle][i].cal_div=0;
                         motor_chassis[channle][i].reset_q=0;
                     }
                }
            }
            //mit mode
            for(i=0;i<MAX_MOTOR_NUM;i++)
            {
                if(en_mit_out==2)
                {
                    if(motor_chassis[channle][i].param.connect){
                        data_can_mit_send(channle,&motor_chassis[channle][i]);
                        usleep(mit_delay);// 300us = 0.3ms
                    }
                }
                else//
                {
                    data_can_sample_only(channle,&motor_chassis[channle][i]);
                    usleep(mit_delay);
                }
            }
            //lsm mode
            switch(en_mit_out)
            {
                case 0://
                auto_off_t+=dt;
                if(auto_off_t>0.5&&1)
                    {
                        auto_off_t=0;
                        for(i=0;i<MAX_MOTOR_NUM;i++){
                            mit_motor_mode_en(channle,i,0);
                            usleep(mit_delay);
                        }
                    }else if(en_test||en_all)
                    {
                        for(i=0;i<MAX_MOTOR_NUM;i++){
                            mit_motor_mode_en(channle,i,1);
                            usleep(mit_delay);
                        }
                        en_mit_out++;
                        auto_off_t=0;
                    }
                break;
                case 1:
                    auto_off_t+=dt;
                    if(auto_off_t>0.05&&1)//
                    {
                        auto_off_t=0;
                        en_mit_out++;
                    }
                    for(i=0;i<MAX_MOTOR_NUM;i++){
                        mit_motor_mode_en(channle,i,1);
                        usleep(mit_delay);
                    }
                break;
                case 2://
                    if(!en_test&&!en_all)//
                    {
                        for(i=0;i<MAX_MOTOR_NUM;i++){
                            mit_motor_mode_en(channle,i,0);
                            usleep(mit_delay);
                        }
                        en_mit_out=0;
                    }
                break;
            }
    }
}
