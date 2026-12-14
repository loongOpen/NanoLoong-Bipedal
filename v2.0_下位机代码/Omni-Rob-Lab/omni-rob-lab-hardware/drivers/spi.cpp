#include <stdint.h>
#include <fcntl.h>
#include <errno.h>
#include <string.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <asm/ioctl.h>
#include <linux/spi/spidev.h>
#include <unistd.h>
#include "spi.h"
#include "spi_node.h"
#include "imu_cmd.h"
#include "sys_time.h"
#if 0//odroid
static const char *spiDev0 = "/dev/spidev0.0" ;
static const char *spiDev1 = "/dev/spidev0.1" ;
#else//Digua
static const char *spiDev0 = "/dev/spidev1.0" ;
static const char *spiDev1 = "/dev/spidev1.1" ;
#endif
static uint8_t spiBPW = 8 ;
static uint16_t spiDelay = 0 ;
static uint32_t spiSpeeds [2] ;
static int spiFds [2] ;

uint32_t speed = 2000000; // coolpi 5M
#define DELAY_SPI 2000 // us 500Hz
#define SPI_SEND_MAX 170 // equal to stm32 spi send cnt all
/*

* SPIDataRW:

* Write and Read a block of data over the SPI bus.

* Note the data ia being read into the transmit buffer, so will

* overwrite it!

* This is also a full-duplex operation.

*********************************************************************************

*********************************************************************************/

int SPIDataRW (int channel, uint8_t *tx_data, uint8_t *rx_data, int len)

{

int i = 0;
struct spi_ioc_transfer spi ;

channel &= 1 ;

memset (&spi, 0, sizeof (spi)) ;

spi.tx_buf = (unsigned long)tx_data ;
spi.rx_buf = (unsigned long)rx_data ;
spi.len = len ;
spi.delay_usecs = spiDelay ;
spi.speed_hz = spiSpeeds [channel] ;
spi.bits_per_word = spiBPW ;

return ioctl (spiFds [channel], SPI_IOC_MESSAGE(1), &spi) ; //SPI_IOC_MESSAGE(1)的1表示spi_ioc_transfer的数量
}



int SPISetupMode (int channel, int speed, int mode)
{
int fd ;

if ((fd = open (channel == 0 ? spiDev0 : spiDev1, O_RDWR)) < 0)
{
printf("Unable to open SPI device: %s\n", strerror (errno)) ;
return -1;
}

spiSpeeds [channel] = speed ;
spiFds [channel] = fd ;

if (ioctl (fd, SPI_IOC_WR_MODE, &mode) < 0)

{
printf("Can't set spi mode: %s\n", strerror (errno)) ;
return -1;
}

if (ioctl (fd, SPI_IOC_RD_MODE, &mode) < 0)
{
printf("Can't get spi mode: %s\n", strerror (errno)) ;
return -1;
}


if (ioctl (fd, SPI_IOC_WR_BITS_PER_WORD, &spiBPW) < 0)
{
printf("Can't set bits per word: %s\n", strerror (errno)) ;
return -1;
}

if (ioctl (fd, SPI_IOC_RD_BITS_PER_WORD, &spiBPW) < 0)
{
printf("Can't get bits per word: %s\n", strerror (errno)) ;
return -1;
}


if (ioctl (fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0)
{
printf("Can't set max speed hz: %s\n", strerror (errno));
return -1;
}


if (ioctl (fd, SPI_IOC_RD_MAX_SPEED_HZ, &speed) < 0)
{
printf("Can't get max speed hz: %s\n", strerror (errno));
return -1;
}

return fd ;
}

int SPISetup (int channel, int speed)
{
return SPISetupMode (channel, speed, SPI_MODE_0) ;
}

//--

static void setDataInt_spi(int i)
{
    spi_tx_buf[spi_tx_cnt++] = ((i << 24) >> 24);
    spi_tx_buf[spi_tx_cnt++] = ((i << 16) >> 24);
    spi_tx_buf[spi_tx_cnt++] = ((i << 8) >> 24);
    spi_tx_buf[spi_tx_cnt++] = (i >> 24);
}

static void setDataFloat_spi(float f)
{
    int i = *(int *)&f;
    spi_tx_buf[spi_tx_cnt++] = ((i << 24) >> 24);
    spi_tx_buf[spi_tx_cnt++] = ((i << 16) >> 24);
    spi_tx_buf[spi_tx_cnt++] = ((i << 8) >> 24);
    spi_tx_buf[spi_tx_cnt++] = (i >> 24);
}

static void setDataFloat_spi_int(float f, float size)
{
    int16_t _temp;
    _temp = f * size;
    spi_tx_buf[spi_tx_cnt++] = BYTE1(_temp);
    spi_tx_buf[spi_tx_cnt++] = BYTE0(_temp);
}

float floatFromData_spi(unsigned char *data, int *anal_cnt)
{
    int i = 0x00;
    i |= (*(data + *anal_cnt + 3) << 24);
    i |= (*(data + *anal_cnt + 2) << 16);
    i |= (*(data + *anal_cnt + 1) << 8);
    i |= (*(data + *anal_cnt + 0));

    *anal_cnt += 4;
    return *(float *)&i;
}

static float floatFromData_spi_int(unsigned char *data, int *anal_cnt, float size)
{
    float temp = 0;
    temp = (float)((int16_t)(*(data + *anal_cnt + 0) << 8) | *(data + *anal_cnt + 1)) / size;
    *anal_cnt += 2;
    return temp;
}

char charFromData_spi(unsigned char *data, int *anal_cnt)
{
    int temp = *anal_cnt;
    *anal_cnt += 1;
    return *(data + temp);
}

static int intFromData_spi(unsigned char *data, int *anal_cnt)
{
    int i = 0x00;
    i |= (*(data + *anal_cnt + 3) << 24);
    i |= (*(data + *anal_cnt + 2) << 16);
    i |= (*(data + *anal_cnt + 1) << 8);
    i |= (*(data + *anal_cnt + 0));
    *anal_cnt += 4;
    return i;
}

float To_180_degrees(float x)
{
    return (x > 180 ? (x - 360) : (x < -180 ? (x + 360) : x));
}

void can_board_send(char sel) // 发送到单片机
{
    int i;
    static float t_temp = 0;
    char id = 0;
    char sum_t = 0, _cnt = 0;
    static char bldc_id_sel = 0;
    spi_tx_cnt = 0;

    spi_tx_buf[spi_tx_cnt++] = 0xFE;
    spi_tx_buf[spi_tx_cnt++] = 0xFC;
    spi_tx_buf[spi_tx_cnt++] = sel;
    spi_tx_buf[spi_tx_cnt++] = 0;

    switch (sel)
    {

    case 50: // 发送OCU配置
        //--------------------Param From OCU-------------
        setDataFloat_spi_int(mems.imu_pos.x, 1000);
        setDataFloat_spi_int(mems.imu_pos.y, 1000);
        setDataFloat_spi_int(mems.imu_pos.z, 1000);
        setDataFloat_spi_int(mems.imu_att.x, CAN_POS_DIV);
        setDataFloat_spi_int(mems.imu_att.y, CAN_POS_DIV);
        setDataFloat_spi_int(mems.imu_att.z, CAN_POS_DIV);
        setDataFloat_spi_int(mems.gps_pos.x, 1000);
        setDataFloat_spi_int(mems.gps_pos.y, 1000);
        setDataFloat_spi_int(mems.gps_pos.z, 1000);
        spi_tx_buf[spi_tx_cnt++] = mems.Acc_CALIBRATE;
        spi_tx_buf[spi_tx_cnt++] = mems.Gyro_CALIBRATE;
        spi_tx_buf[spi_tx_cnt++] = mems.Mag_CALIBRATE;

        break;
//    case 51: // 发送System配置
//        spi_tx_buf[spi_tx_cnt++] = local_ip1;
//        spi_tx_buf[spi_tx_cnt++] = local_ip2;
//        for (int id = 0; id < 14; id++)
//        {
//            setDataFloat_spi_int(spi_tx.kp_servo[id], CAN_GAIN_DIV_P_M);
//            setDataFloat_spi_int(spi_tx.kd_servo[id], CAN_GAIN_DIV_D_M);
//        }
//        break;
////----------------------------------20251211----------------------------------------------------------
//    case 60:
//        for (int id = 0; id < 14; id++)
//        {
//            setDataFloat_spi_int(spi_tx.q_set[id], CAN_POS_DIV);
//            setDataFloat_spi_int(LIMIT(spi_tx.tau_ff[id],-70,70)*force_protect, CAN_T_DIV);
//            setDataFloat_spi_int(spi_tx.q_set_servo[id], CAN_POS_DIV);
//            setDataFloat_spi_int(LIMIT(spi_tx.tau_ff_servo[id],-70,70)*force_protect, CAN_T_DIV);
//        }
//        break;
//    case 61:
//        spi_tx_buf[spi_tx_cnt++] = spi_tx.en_motor * 100 *force_protect + spi_tx.en_servo*force_protect* 10 + spi_tx.reset_err;
//        printf("%d %d\n",spi_tx.en_motor,spi_tx.en_motor * 100 *force_protect + spi_tx.en_servo*force_protect* 10 + spi_tx.reset_err );
//        spi_tx_buf[spi_tx_cnt++] = mems.Acc_CALIBRATE * 100 + mems.Gyro_CALIBRATE * 10 + mems.Mag_CALIBRATE;
//        spi_tx_buf[spi_tx_cnt++] = spi_tx.beep_state;

//        for (int id = 0; id < 14; id++)
//        {
//            setDataFloat_spi_int(spi_tx.q_reset[id], CAN_POS_DIV);
//            setDataFloat_spi_int(spi_tx.stiff[id], CAN_F_DIV);
//            spi_tx_buf[spi_tx_cnt++] = spi_tx.reser_q_div[id];
//            setDataFloat_spi_int(spi_tx.q_reset_servo[id], CAN_POS_DIV);
//            setDataFloat_spi_int(spi_tx.stiff_servo[id], CAN_F_DIV);
//            spi_tx_buf[spi_tx_cnt++] = spi_tx.reser_q_div_servo[id];
//        }

//        break;
//    case 62:
//        spi_tx_buf[spi_tx_cnt++] = local_ip1;
//        spi_tx_buf[spi_tx_cnt++] = local_ip2;

//        for (int id = 0; id < 14; id++)
//        {
//            setDataFloat_spi_int(spi_tx.kp[id], CAN_GAIN_DIV_P_M);
//            setDataFloat_spi_int(spi_tx.kd[id], CAN_GAIN_DIV_D_M);
//            setDataFloat_spi_int(spi_tx.kp_servo[id], CAN_GAIN_DIV_P_M);
//            setDataFloat_spi_int(spi_tx.kd_servo[id], CAN_GAIN_DIV_D_M);
//        }
//        break;
//    default:
        break;
    }

    spi_tx_buf[3] = (spi_tx_cnt)-4;
    for (i = 0; i < spi_tx_cnt; i++)
        sum_t += spi_tx_buf[i];
    spi_tx_buf[spi_tx_cnt++] = sum_t;

    if (spi_tx_cnt > SPI_SEND_MAX)
        printf("spi_tx_cnt=%d over flow!!!\n", spi_tx_cnt);
    spi_tx_cnt_show = spi_tx_cnt;
}

int slave_rx(uint8_t *data_buf, int num) // 接收解码--------------spi from stm32
{
    static int cnt_p = 0;
    static int cnt_err_sum = 0;
    uint8_t id;
    uint8_t sum = 0;
    uint8_t i;
    uint8_t temp;
    int anal_cnt = 4;
    static int spi_connect_local=0;
    for (i = 0; i < (num - 1); i++)
        sum += *(data_buf + i);
    if (!(sum == *(data_buf + num - 1)))
    {
        printf("spi sum err=%d sum_cal=0x%X sum=0x%X !!\n", cnt_err_sum++, sum, *(data_buf + num - 1));
        return 0;
    }
    if (!(*(data_buf) == 0xFF && *(data_buf + 1) == 0xFB))
    {
        printf("spi head err!!\n");
        return 0;
    }
    if (*(data_buf + 2) == 28) //------------------14 Sevo type leg+arm+ocu  20251210
    {
        spi_loss_cnt = 0;
        if (spi_connect_local == 0)
        {
            printf("Hardware::Hardware SPI-STM32 Link3-Sbus Tinker14!!!=%d!!!\n", spi_connect);
            spi_connect_local = 1;
        }

        ocu.connect = charFromData_spi(spi_rx_buf, &anal_cnt);  // 1  1
        ocu.key_st = charFromData_spi(spi_rx_buf, &anal_cnt);   // 1
        ocu.key_back = charFromData_spi(spi_rx_buf, &anal_cnt); // 1
        ocu.key_lr = charFromData_spi(spi_rx_buf, &anal_cnt);   // 1

        ocu.key_ud = charFromData_spi(spi_rx_buf, &anal_cnt); // 1  2
        ocu.key_x = charFromData_spi(spi_rx_buf, &anal_cnt);  // 1
        ocu.key_a = charFromData_spi(spi_rx_buf, &anal_cnt);  // 1
        ocu.key_b = charFromData_spi(spi_rx_buf, &anal_cnt);  // 1

        ocu.key_y = charFromData_spi(spi_rx_buf, &anal_cnt);                 // 1
        ocu.key_ll = charFromData_spi(spi_rx_buf, &anal_cnt);                // 1 3
        ocu.key_rr = charFromData_spi(spi_rx_buf, &anal_cnt);                // 1
        ocu.rc_spd_w[0] = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 100); // 2 |1

        ocu.rc_spd_w[1] = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 100); // 2 4
        ocu.rc_att_w[0] = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 100); // 2

        ocu.rc_att_w[1] = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 100); // 2 5
        ocu.rate_yaw_w = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 100);  // 2

        spi_rx.heart_cnt = floatFromData_spi_int(spi_rx_buf, &anal_cnt, 1);  // 2
    }
    return 1;
}

void transfer(int fd, int sel) // 发送
{
    static uint8_t state, rx_cnt;
    static uint8_t _data_len2 = 0, _data_cnt2 = 0;
    int ret;
    uint8_t data = 0;

    can_board_send(sel);
    // printf("before1\n");
    ret = SPIDataRW(0, spi_tx_buf, rx, SPI_SEND_MAX); // 向总线中写入7个数据
    if (ret < 1)
    {
        printf("SPI Reopen!\n");
        SPISetup(0, speed); // printf("can't send spi message\n");
    }
    else
    {
        // printf("ret=%d\n",ret);
        for (int i = 0; i < SPI_SEND_MAX; i++)
        {
            data = rx[i];
            if (state == 0 && data == 0xFF)
            {
                state = 1;
                spi_rx_buf[0] = data;
            }
            else if (state == 1 && data == 0xFB)
            {
                state = 2;
                spi_rx_buf[1] = data;
            }
            else if (state == 2 && data > 0 && data < 0XF1)
            {
                state = 3;
                spi_rx_buf[2] = data;
            }
            else if (state == 3 && data < SPI_BUF_SIZE)
            {
                state = 4;
                spi_rx_buf[3] = data;
                _data_len2 = data;
                _data_cnt2 = 0;
            }
            else if (state == 4 && _data_len2 > 0)
            {
                _data_len2--;
                spi_rx_buf[4 + _data_cnt2++] = data;
                if (_data_len2 == 0)
                    state = 5;
            }
            else if (state == 5)
            {
                state = 0;
                spi_rx_buf[4 + _data_cnt2] = data;
                spi_rx_cnt = 4;
                slave_rx(spi_rx_buf, _data_cnt2 + 5);
            }
            else
                state = 0;
            // printf("%02x ",rx[i]);
        }
        // printf("\n");
    }
    // printf("after2\n");
}


void *Thread_SPI(void *) // 内存管理线程
{
    static float timer_spi1 = 0, timer_spi2 = 0;
    static int cnt = 0;
    static int timer_1s = 0;
    static int timer_1m = 0;
    static int timer_1h = 0;
    static float timer_cnt = 0;
    static int send_flag = 0;
    static int protect_lsm=0;
    float sys_dt = 0;
    int i = 0, memory_update = 0;
    int flag = 0;
    int fd = 0;
    int get_ip = 0;
    char buf_mem[MEM_SIZE] = {1, 2};
    Cycle_Time_Init();
    fd = SPISetup(0, speed); // 初始化SPI通道0，并设置为最大速度500000hz
    if (fd == -1)
        printf("init spi failed!\n");
    int cnt_icon = 0;
    int cnt_p=0;
    while (1)
    {
        sys_dt = Get_Cycle_T(7);
        if(spi_connect)
            timer_cnt += sys_dt;
        if (timer_cnt > 1)
        {
            timer_cnt = 0;
            timer_1s++;
            if (timer_1s > 60)
            {
                timer_1s = 0;
                timer_1m++;
            }
            if (timer_1m > 60)
            {
                timer_1m = 0;
                timer_1h++;
            }
            cnt_icon++;

            printf("Hardware::SPI Still Online at hour-%d min-%d sec-%d spi_cnt=%d\n", timer_1h, timer_1m, timer_1s, spi_tx_cnt_show);
//            printf("Leg BLDC::%d%d%d%d%d%d%d | %d%d%d%d%d%d%d\n",
//                    spi_rx.connect_motor[0],
//                    spi_rx.connect_motor[1],
//                    spi_rx.connect_motor[2],
//                    spi_rx.connect_motor[3],
//                    spi_rx.connect_motor[4],
//                    spi_rx.connect_motor[5],
//                    spi_rx.connect_motor[6],
//                    spi_rx.connect_motor[7],
//                    spi_rx.connect_motor[8],
//                    spi_rx.connect_motor[9],
//                    spi_rx.connect_motor[10],
//                    spi_rx.connect_motor[11],
//                    spi_rx.connect_motor[12],
//                    spi_rx.connect_motor[13]
//                    );
//            printf("Arm BLDC::%d%d%d%d%d%d%d | %d%d%d%d%d%d%d\n",
//                    spi_rx.connect_servo[0],
//                    spi_rx.connect_servo[1],
//                    spi_rx.connect_servo[2],
//                    spi_rx.connect_servo[3],
//                    spi_rx.connect_servo[4],
//                    spi_rx.connect_servo[5],
//                    spi_rx.connect_servo[6],
//                    spi_rx.connect_servo[7],
//                    spi_rx.connect_servo[8],
//                    spi_rx.connect_servo[9],
//                    spi_rx.connect_servo[10],
//                    spi_rx.connect_servo[11],
//                    spi_rx.connect_servo[12],
//                    spi_rx.connect_servo[13]
//                    );
            for (int i = 0; i < cnt_icon; i++)
                printf("*");
            printf("\n");
            if (cnt_icon > 4)
                cnt_icon = 0;
        }

        spi_loss_cnt += sys_dt;
        if (spi_loss_cnt > 1.0 && spi_connect == 1)
        {
            spi_loss_cnt = 0;
            spi_connect = 0;
            printf("Hardware::Hardware SPI-STM32 Loss!!!\n");
        }

//        switch(protect_lsm){
//            case 0:
//                if(spi_tx.en_motor||spi_tx.en_servo)
//                    protect_lsm++;
//            break;
//            case 1:
//                if(spi_tx.en_motor==0||spi_tx.en_servo==0)
//                    protect_lsm=0;
//                if(spi_connect==0||mem_connect==0){
//                    printf("---------------------------Warning!!!mem_connect=%d spi_connect=%d-----------------------------\n",mem_connect,spi_connect);
//                    protect_lsm++;
//                }
//            break;
//            case 2:
//                if(spi_tx.en_motor==0&&spi_tx.en_servo==0&&spi_connect==1&&mem_connect==1)
//                {
//                    printf("------------------------------------Warning!!! reset disable------------------------------\n");
//                    protect_lsm=0;
//                    force_protect=1;
//                }else{
//                    for(int i=0;i<14;i++){
//                        spi_tx.tau_ff[i]=0;
//                        spi_tx.tau_ff_servo[i]=0;
//                        force_protect=0;
//                    }
//                }
//            break;
//        }
        //-------SPI CAN发送
        timer_spi1 += sys_dt;
        timer_spi2 += sys_dt;

        if (timer_spi1 > 0.5 && 1)//kp kd stiff
        {
            timer_spi1 = 0;
            if (flag == 0)
            {
                flag = 1;
                transfer(fd, 61);
            }
            else
            {
                flag = 0;
                transfer(fd, 62);
            }
        }
        else
            transfer(fd, 60); // leg+arm

        if(cnt_p++>2000){cnt_p=0;
            printf("imu=%d:att=%.2f %.2f %.2f| rate=%.2f %.2f %.2f\n",use_usb_imu,imu_o.att[0],imu_o.att[1],imu_o.att[2],
                    imu_o.gyro[0],imu_o.gyro[1],imu_o.gyro[2]);
        }
        usleep(DELAY_SPI);
    }
    close(fd);
    return 0;
}