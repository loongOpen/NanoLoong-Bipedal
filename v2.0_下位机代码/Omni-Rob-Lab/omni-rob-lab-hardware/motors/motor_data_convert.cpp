#include "base_struct.h"
#include <unistd.h>
#include "spi_node.h"
#include "spi.h"

// 声明raw controller数据结构
typedef struct {
    int16_t ch[4];
    uint16_t key_state;
} raw_controller_data_t;

// 声明USB remote数据变量
extern raw_controller_data_t raw_controller_data;

//---RLBOYV3
void motor_data_convert(float dt){
    //can0---left leg--------------------------------------------
    for (int i = 0; i < MAX_CAN_CHANNELS; i++)
    {
        for (int j = 0; j < MAX_MEM_CHANNLE; j++)
        {
            spi_rx.q[i][j]=motor_chassis[i][j].q_now-motor_chassis[i][j].q_now_off;
            spi_rx.dq[i][j]=motor_chassis[i][j].qd_now;
            spi_rx.tau[i][j]=motor_chassis[i][j].t_now;
            spi_rx.connect_motor[i][j]=motor_chassis[i][j].param.connect;
            motor_chassis[i][j].en_cmd=spi_tx.en_motor;
            motor_chassis[i][j].set_q=spi_tx.q_set[i][j]+motor_chassis[i][j].q_now_off;
            motor_chassis[i][j].set_qd=spi_tx.dq_set[i][j];
            motor_chassis[i][j].set_t=spi_tx.tau_ff[i][j];
            motor_chassis[i][j].kp=spi_tx.kp[i][j];
            motor_chassis[i][j].kd=spi_tx.kd[i][j];
            motor_chassis[i][j].stiff=spi_tx.stiff[i][j];
#if 0
        if(fast_motor_cal==0)
            motor_chassis[i][j].cal_div=spi_tx.reser_q_div[i][j];
#endif
        }
    }

    const bool left_hand_enabled = (motor_chassis[0][7].motor.type == LINK_HAND);
#if MAX_CAN_CHANNELS >= 2
    const bool right_hand_enabled = (motor_chassis[1][7].motor.type == LINK_HAND);
#else
    const bool right_hand_enabled = false;
#endif
    
    for (int j = 0; j < MAX_MEM_CHANNLE; j++)
    {
        if (!left_hand_enabled) {
            spi_rx.q[HAND_MEM_LEFT_CHANNEL][j] = 0;
            spi_rx.dq[HAND_MEM_LEFT_CHANNEL][j] = 0;
            spi_rx.tau[HAND_MEM_LEFT_CHANNEL][j] = 0;
            spi_rx.temp[HAND_MEM_LEFT_CHANNEL][j] = 0;
            spi_rx.connect_motor[HAND_MEM_LEFT_CHANNEL][j] = 0;
            spi_rx.err[HAND_MEM_LEFT_CHANNEL][j] = 0;
        }
        if (!right_hand_enabled) {
            spi_rx.q[HAND_MEM_RIGHT_CHANNEL][j] = 0;
            spi_rx.dq[HAND_MEM_RIGHT_CHANNEL][j] = 0;
            spi_rx.tau[HAND_MEM_RIGHT_CHANNEL][j] = 0;
            spi_rx.temp[HAND_MEM_RIGHT_CHANNEL][j] = 0;
            spi_rx.connect_motor[HAND_MEM_RIGHT_CHANNEL][j] = 0;
            spi_rx.err[HAND_MEM_RIGHT_CHANNEL][j] = 0;
        }
    }

    //-----------------remote
    if(use_usb_rc){
        // 填充 ocu (SIM 和硬件模式共用)
        ocu.connect=1;
        ocu.key_st=((raw_controller_data.key_state)&(1<<5)) == 0?0:1;
        ocu.key_back=((raw_controller_data.key_state)&(1<<12)) == 0?0:1;
        ocu.key_x=((raw_controller_data.key_state)&(1<<3)) == 0?0:1;
        ocu.key_a=((raw_controller_data.key_state)&(1<<0)) == 0?0:1;
        ocu.key_b=((raw_controller_data.key_state)&(1<<1)) == 0?0:1;
        ocu.key_y=((raw_controller_data.key_state)&(1<<4)) == 0?0:1;
        ocu.key_ll=((raw_controller_data.key_state)&(1<<14)) == 0?0:1;
        ocu.key_rr=((raw_controller_data.key_state)&(1<<15)) == 0?0:1;
        ocu.key_lr=((raw_controller_data.key_state)&(1<<10)) == 0?0:1;
        ocu.key_ud=((raw_controller_data.key_state)&(1<<6)) == 0?0:(int8_t)-1;
#ifdef SIM
        ocu.rc_spd_w[0]=(float)raw_controller_data.ch[1]/128;
        ocu.rc_spd_w[1]=(float)raw_controller_data.ch[0]/128;
        ocu.rate_yaw_w=(float)raw_controller_data.ch[2]/128;
#else
        ocu.rc_spd_w[0]=-(float)raw_controller_data.ch[1]/128;
        ocu.rc_spd_w[1]=(float)raw_controller_data.ch[0]/128;
        ocu.rate_yaw_w=(float)raw_controller_data.ch[2]/128;
#endif
#if 1
        // 仿真模式: 打印遥控器数据 (每秒一次)
        // 注意: spi_tx 由共享内存 (控制程序) 提供, 不从虚拟遥控器写入
        static int print_cnt = 0;
        if (++print_cnt >= 500) {
            print_cnt = 0;
            printf("[RC] st=%d back=%d a=%d b=%d x=%d y=%d ll=%d rr=%d | spd=[%.2f,%.2f] yaw=%.2f | en=%d\n",
                ocu.key_st, ocu.key_back, ocu.key_a, ocu.key_b, ocu.key_x, ocu.key_y,
                ocu.key_ll, ocu.key_rr,
                ocu.rc_spd_w[0], ocu.rc_spd_w[1], ocu.rate_yaw_w,
                spi_tx.en_motor);
        }
    }
#endif
}

