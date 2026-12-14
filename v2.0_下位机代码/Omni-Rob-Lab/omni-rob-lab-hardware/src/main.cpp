#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <getopt.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/types.h>
#include <linux/spi/spidev.h>
#include <string.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <stdio.h>
#include <unistd.h>
#include <stdio.h>
#include <sys/time.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <time.h>
#include "comm.h"
#include "spi_node.h"
#include "spi.h"
#include "sys_time.h"
#include <pthread.h>
#include <yaml-cpp/yaml.h>
#include <yaml-cpp/node/parse.h>
#include "imu_cmd.h"
#include "rs232.h"
#include <ifaddrs.h>
#include <arpa/inet.h>
#include <iostream>
#include <string>
#include <vector>
#include <sstream>
#include <chrono>
#include "base_struct.h"
#include "global_config.h"
#include "diag_log.h"

#ifdef SIM
#include "mujoco_sim_thread.h"
#endif
// 声明全局运行标志
extern std::atomic<bool> running;
// 声明raw controller线程
void *Thread_USB_RC(void *);
void *Thread_Audio(void *);
void *Thread_Hand(void *);
void cleanupRawController();
// ps -ef | grep hardware_task
// kill －9 324
_MEMS mems;

#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#define MEM_SPI 0001
#define MEM_SIZE 2048

static pthread_t g_hand_thread;
static bool g_hand_thread_running = false;
static pthread_t g_gripper_thread;
static bool g_gripper_thread_running = false;

float spi_loss_cnt = 0;
int spi_connect = 0;
float dri_loss_cnt = 0;
int dri_connect = 0;
float mems_usb_loss_cnt = 0;
int mems_usb_connect = 0;
int use_usb_imu = 0;
int use_usb_rc = 0;
int use_spi = 0;
int use_audio = 0;
int fast_motor_cal = 0;
using namespace std;
std::string local_ip;
float local_ip1 = 0;
float local_ip2 = 0;

_SPI_RX spi_rx;
_SPI_TX spi_tx;
_OCU ocu;
uint8_t spi_tx_buf[SPI_BUF_SIZE] = {0};
uint8_t spi_rx_buf[SPI_BUF_SIZE] = {0};
int spi_tx_cnt_show = 0;
int spi_tx_cnt = 0;
int spi_rx_cnt = 0;

uint8_t usb_tx_buf[SPI_BUF_SIZE] = {0};
uint8_t usb_rx_buf[SPI_BUF_SIZE] = {0};
int usb_tx_cnt = 0;
int usb_rx_cnt = 0;

char audio_tag_rx[AUDIO_TAG_LEN] = {0};
char local_ip_rx[LOCAL_IP_RX_LEN + 1] = {0};

uint8_t tx[SPI_BUF_SIZE] = {};
uint8_t rx[ARRAY_SIZE(tx)] = {};
int force_protect=1;
int audio_state = 0;

// ---------- 灵巧手：固定槽位 motor_chassis[0][7]、[1][7]；接口名见 base_struct.h；can_init 在检测到 LINK_HAND 时配置 SocketCAN ----------
#ifndef HAND_MAIN_OVERRIDE_SET_Q
#define HAND_MAIN_OVERRIDE_SET_Q 1
#endif
// 中间段增益：可编译期覆盖 HAND_MAIN_GAIN_CAN4_LEFT / CAN5_RIGHT（命名沿用）；未定义时兼容旧宏 CAN2/CAN3
#ifndef HAND_MAIN_GAIN_CAN4_LEFT
#ifdef HAND_MAIN_GAIN_CAN2_LEFT
#define HAND_MAIN_GAIN_CAN4_LEFT HAND_MAIN_GAIN_CAN2_LEFT
#else
#define HAND_MAIN_GAIN_CAN4_LEFT 0.6f
#endif
#endif
#ifndef HAND_MAIN_GAIN_CAN5_RIGHT
#ifdef HAND_MAIN_GAIN_CAN3_RIGHT
#define HAND_MAIN_GAIN_CAN5_RIGHT HAND_MAIN_GAIN_CAN3_RIGHT
#else
#define HAND_MAIN_GAIN_CAN5_RIGHT 0.6f
#endif
#endif
// 上电后时间线（steady_clock，仅当 HAND_MAIN_OVERRIDE_SET_Q=1）：
//   [0, phase0) → 左右 set_q 均为 1.0f；[phase0, phase1) → 中间段增益；之后 → 1.0f（仅 ch0[7]/ch1[7] 为 LINK_HAND 时参与；接口 HAND_MAIN_CAN_IF_*）
#ifndef HAND_MAIN_FULL_GAIN_HOLD_SEC
#define HAND_MAIN_FULL_GAIN_HOLD_SEC 5.0f
#endif
#ifndef HAND_MAIN_RESUME_GAIN_FULL_AFTER_SEC
#define HAND_MAIN_RESUME_GAIN_FULL_AFTER_SEC 10.0f
#endif

std::string getLocalIP()
{
    struct ifaddrs *ifaddr, *ifa;
    std::string ip;
    if (getifaddrs(&ifaddr) == -1)
        return "";

    for (ifa = ifaddr; ifa != nullptr; ifa = ifa->ifa_next)
    {
        if (ifa->ifa_addr == nullptr || ifa->ifa_addr->sa_family != AF_INET)
            continue;
        sockaddr_in *sa = (sockaddr_in *)ifa->ifa_addr;
        char ipStr[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &sa->sin_addr, ipStr, INET_ADDRSTRLEN);
        if (std::string(ipStr) != "127.0.0.1")
        {
            ip = ipStr;
            break;
        }
    }
    freeifaddrs(ifaddr);

    // 使用split函数将IP地址字符串分割成各个部分
    std::istringstream iss(ip);
    std::vector<std::string> ip_parts;
    std::string part;

    while (std::getline(iss, part, '.'))
    {
        ip_parts.push_back(part);
    }

    // 检查是否至少有两个部分
    if (ip_parts.size() >= 2)
    {
        // 提取最后两位
        std::string part3 = ip_parts[ip_parts.size() - 2]; // 倒数第二位
        std::string part4 = ip_parts[ip_parts.size() - 1]; // 最后一位

        // 将它们转换为float类型
        float float_part3 = std::stof(part3);
        float float_part4 = std::stof(part4);
        local_ip1 = float_part3;
        local_ip2 = float_part4;
    }
    else
    {
        std::cerr << "IP地址格式不正确，部分不足" << std::endl;
    }
    return ip;
}

//----------------------------------------------------------------------------
int mem_connect = 0;
float mem_loss_cnt = 0;
struct shareMemory
{
    int flag = 0; // 作为一个标志，非0：表示可读，0表示可写
    unsigned char szMsg[MEM_SIZE];
};
struct shareMemory shareMemory_spi;

unsigned char mem_write_buf[MEM_SIZE];
unsigned char mem_read_buf[MEM_SIZE];
int mem_write_cnt = 0;
static void setDataFloat_mem(float f)
{
    int i = *(int *)&f;
    mem_write_buf[mem_write_cnt++] = ((i << 24) >> 24);
    mem_write_buf[mem_write_cnt++] = ((i << 16) >> 24);
    mem_write_buf[mem_write_cnt++] = ((i << 8) >> 24);
    mem_write_buf[mem_write_cnt++] = (i >> 24);
}

static void setDataChar_mem(char f)
{
    mem_write_buf[mem_write_cnt++] = (f);
}

void memory_write(void) // 写入内存 to control
{
    static float temp = 0;
    mem_write_cnt = 0;
    //-----------RC Remoter
    setDataChar_mem(ocu.connect);
    setDataChar_mem(ocu.key_st);
    setDataChar_mem(ocu.key_back);
    setDataChar_mem(ocu.key_lr);
    setDataChar_mem(ocu.key_ud);
    setDataChar_mem(ocu.key_x);
    setDataChar_mem(ocu.key_a);
    setDataChar_mem(ocu.key_b);
    setDataChar_mem(ocu.key_y);
    setDataChar_mem(ocu.key_ll);
    setDataChar_mem(ocu.key_rr);
    setDataFloat_mem(ocu.rc_spd_w[0]);
    setDataFloat_mem(ocu.rc_spd_w[1]);
    setDataFloat_mem(ocu.rc_att_w[0]);
    setDataFloat_mem(ocu.rc_att_w[1]);
    setDataFloat_mem(ocu.rate_yaw_w);

    //-----------System Flag
    setDataChar_mem(spi_connect);
    setDataChar_mem(dri_connect);//usb can
    setDataFloat_mem(spi_rx.bat_v);

    //-----------MEMS Inner
    setDataFloat_mem(spi_rx.att[0]);
    setDataFloat_mem(spi_rx.att[1]);
    setDataFloat_mem(spi_rx.att[2]);
    setDataFloat_mem(spi_rx.att_rate[0]);
    setDataFloat_mem(spi_rx.att_rate[1]);
    setDataFloat_mem(spi_rx.att_rate[2]);
    setDataFloat_mem(spi_rx.acc_b[0]);
    setDataFloat_mem(spi_rx.acc_b[1]);
    setDataFloat_mem(spi_rx.acc_b[2]);
    setDataFloat_mem(spi_rx.acc_n[0]);
    setDataFloat_mem(spi_rx.acc_n[1]);
    setDataFloat_mem(spi_rx.acc_n[2]);
    //-----------MEMS USB
    spi_rx.att_usb[1] = -imu_o.att[0];
    spi_rx.att_usb[0] = imu_o.att[1];
    spi_rx.att_usb[2] = -imu_o.att[2];
    spi_rx.att_rate_usb[1] = -imu_o.gyro[0];
    spi_rx.att_rate_usb[0] = imu_o.gyro[1];
    spi_rx.att_rate_usb[2] = imu_o.gyro[2];

    setDataChar_mem(mems_usb_connect);//usb IMU
    setDataFloat_mem(To_180_degrees(spi_rx.att_usb[0] - spi_rx.att_usb_bias[0]) * mems_usb_connect);
    setDataFloat_mem(To_180_degrees(spi_rx.att_usb[1] - spi_rx.att_usb_bias[1]) * mems_usb_connect);
    setDataFloat_mem(To_180_degrees(spi_rx.att_usb[2] - spi_rx.att_usb_bias[2]) * mems_usb_connect);
    setDataFloat_mem((spi_rx.att_rate_usb[0] - spi_rx.att_rate_usb_bias[0]) * mems_usb_connect);
    setDataFloat_mem((spi_rx.att_rate_usb[1] - spi_rx.att_rate_usb_bias[1]) * mems_usb_connect);
    setDataFloat_mem((spi_rx.att_rate_usb[2] - spi_rx.att_rate_usb_bias[2]) * mems_usb_connect);
    setDataFloat_mem(spi_rx.acc_b_usb[0] * mems_usb_connect);
    setDataFloat_mem(spi_rx.acc_b_usb[1] * mems_usb_connect);
    setDataFloat_mem(spi_rx.acc_b_usb[2] * mems_usb_connect);
    //----------------Motor Datas
    for (int i = 0; i < MAX_MEM_CHANNELS; i++)
    {
        for (int j = 0; j < MAX_MEM_CHANNLE; j++)
        {
            setDataFloat_mem(spi_rx.q[i][j]);
            setDataFloat_mem(spi_rx.dq[i][j]);
            setDataFloat_mem(spi_rx.tau[i][j]);
            setDataFloat_mem(spi_rx.temp[i][j]);
            setDataChar_mem(spi_rx.connect_motor[i][j]);
            setDataChar_mem(spi_rx.err[i][j]);
        }
    }
}

void memory_read(void) // 读取内存 from control
{
    static int en_reg = 0;
    int mem_read_cnt =0;
    float test1, test2;
    spi_tx.en_motor = mem_read_buf[mem_read_cnt++] * mem_connect;
    spi_tx.en_servo = mem_read_buf[mem_read_cnt++] * mem_connect;
    spi_tx.reser_q = mem_read_buf[mem_read_cnt++];
    spi_tx.reset_err = mem_read_buf[mem_read_cnt++];

    mems.Acc_CALIBRATE = charFromData_spi(mem_read_buf, &mem_read_cnt) * mem_connect;
    mems.Gyro_CALIBRATE = charFromData_spi(mem_read_buf, &mem_read_cnt) * mem_connect;
    mems.Mag_CALIBRATE = charFromData_spi(mem_read_buf, &mem_read_cnt) * mem_connect;
    spi_tx.beep_state = charFromData_spi(mem_read_buf, &mem_read_cnt) * mem_connect;

    for (int i = 0; i < MAX_MEM_CHANNELS; i++)
    {
        for (int j = 0; j < MAX_MEM_CHANNLE; j++)
        {
            spi_tx.q_set[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.dq_set[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.q_reset[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.tau_ff[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt) * mem_connect;
            spi_tx.kp[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.kd[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.stiff[i][j] = floatFromData_spi(mem_read_buf, &mem_read_cnt);
            spi_tx.reser_q_div[i][j] = mem_read_buf[mem_read_cnt++];
        }
    }
    //-----------Audio Tag
    for (int i = 0; i < AUDIO_TAG_LEN; ++i) {
        if (mem_read_cnt < MEM_SIZE)
            audio_tag_rx[i] = (char)mem_read_buf[mem_read_cnt++];
        else
            audio_tag_rx[i] = 0;
    }
    memset(local_ip_rx, 0, sizeof(local_ip_rx));
    for (int i = 0; i < LOCAL_IP_RX_LEN; ++i) {
        if (mem_read_cnt < MEM_SIZE)
            local_ip_rx[i] = (char)mem_read_buf[mem_read_cnt++];
        else
            break;
    }
    local_ip_rx[LOCAL_IP_RX_LEN] = '\0';
    
    en_reg = spi_tx.en_motor;
}

pthread_mutex_t lock;
void *Thread_Mem(void *) // 内存管理线程
{
    static int cnt = 0;
    static int mem_init_cnt = 0;
    float sys_dt = 0;
    int i = 0, memory_update = 0;
    int flag = 0;
    int link_cnt = 0;
    int64_t last_success_mono = 0;   // 诊断：最近一次成功交换的单调时刻(us)，不参与控制逻辑
    // 共享内存
    int shmid_rx = shmget((key_t)MEM_SPI, sizeof(shareMemory_spi), 0666 | IPC_CREAT); // 失败返回-1，假设成功。
    // 0666表示权限，与文件一样。如0644,它表示允许一个进程创建的共享内存被内存创建者所拥有的进程向共享内存读取和写入数据，同时其他用户创建的进程只能读取共享内存。
    void *shm_rx = shmat(shmid_rx, (void *)0, 0); // 失败返回-1，假设成功
    shareMemory *pshm_rx = (shareMemory *)shm_rx;
    pshm_rx->flag = 0;
    printf("Hardware::Memory Hardware attached at %p\n", shm_rx);

    while (1)
    {
        sys_dt = Get_Cycle_T(6); // memory_share thread
        // 共享内存写
        if (pshm_rx->flag == 0)
        {
            if (!mem_connect)
            {
                mem_init_cnt++;
                if (mem_init_cnt > 3)
                {
                    printf("Hardware::Memery Control Link=%d!!!\n", link_cnt++);
                    mem_connect = 1;
                    diag_emit(SRC_HW_MEM, EV_MEM_RECOVER, -1, -1, (int)spi_tx.en_motor,
                              (double)sys_dt, 0.0, 0.0, (int64_t)pshm_rx->flag, 0, 0);
                }
            }
            mem_loss_cnt = 0;
            diag_now(&last_success_mono, NULL);   // 诊断：标记成功交换时刻
#if 1
            pthread_mutex_lock(&lock);
#endif
            for (int k = 0; k < MEM_SIZE; k++)
                mem_read_buf[k] = pshm_rx->szMsg[k];

            memory_read();
            memory_write();
#if 1
            pthread_mutex_unlock(&lock);
#endif
            for (int k = 0; k < MEM_SIZE; k++)
                pshm_rx->szMsg[k] = mem_write_buf[k];

            pshm_rx->flag = 1;
        }
        else
        {
            mem_loss_cnt += sys_dt;
            mem_init_cnt = 0;
        }

        if (mem_loss_cnt > 1 && mem_connect == 1)
        {
            // 诊断：共享内存交换超时跨越点（仅记录快照，不改任何阈值/行为）
            {
                int64_t now_mono = 0;
                diag_now(&now_mono, NULL);
                int64_t since = last_success_mono ? (now_mono - last_success_mono) : 0;
                diag_emit(SRC_HW_MEM, EV_MEM_TIMEOUT, -1, -1, (int)spi_tx.en_motor,
                          (double)sys_dt, (double)mem_loss_cnt, 0.0,
                          (int64_t)pshm_rx->flag, since, 0);
            }
            mem_connect = 0;
            mem_loss_cnt = 0;
            mem_init_cnt = 0;
            for (int i = 0; i < MAX_MEM_CHANNELS; i++)
            {
                for (int j = 0; j < MAX_MEM_CHANNLE; j++)
                {
                    spi_tx.q_set[i][j] = spi_rx.q[i][j];
                    spi_tx.tau_ff[i][j] = 0;
                    spi_tx.kp[i][j] = spi_tx.ki[i][j] = spi_tx.kd[i][j] = spi_tx.en_motor = spi_tx.en_servo = 0;
                }
            }
            printf("Hardware::Memery Control Loss!!!\n");
        }
        usleep(500);
    }
    shmdt(shm_rx);                 // 失败返回-1，假设成功
    shmctl(shmid_rx, IPC_RMID, 0); //
    return 0;
}

void *Thread_USB_MEMS0(void *) //weixue IMU
{
    mems_usb_connect = 1;
    test_uart();
    return 0;
}

void *Thread_USB_MEMS1(void *) //chaohe IMU
{
    mems_usb_connect = 1;
    test_uart1();
    return 0;
}

void *Thread_USB_MEMS2(void *) // rs232 Forsense IMU
{
    std::string imu_device = "/dev/ttyUSB_IMU";
    int imu_baudrate = 460800;
    std::string imu_type = "Forsense";
    int imu_print_count = 0;
    int imu_bias_wait_count = 0;
    int imu_bias_initialized = 0;

    // 波特率统一从 param_imu.yaml 的 system_param.imu_baudrate 读取
    if (config_hardware["system_param"]["imu_baudrate"])
        imu_baudrate = config_hardware["system_param"]["imu_baudrate"].as<int>();

    DriverSDK::RS232 imu(imu_device.c_str(), imu_baudrate, imu_type.c_str());
    if (imu.run() != 0)
    {
        printf("Hardware::RS232 IMU start failed, device=%s baud=%d type=%s\n",
               imu_device.c_str(), imu_baudrate, imu_type.c_str());
        mems_usb_connect = 0;
        return 0;
    }

    mems_usb_connect = 1;
    printf("Hardware::RS232 IMU running, device=%s baud=%d type=%s\n",
           imu_device.c_str(), imu_baudrate, imu_type.c_str());

    while (1)
    {
        imu_o.att[0] = imu.rpy[0](imu.txSwap) * 180.0 / DriverSDK::Pi;
        imu_o.att[1] = imu.rpy[1](imu.txSwap) * 180.0 / DriverSDK::Pi;
        imu_o.att[2] = imu.rpy[2](imu.txSwap) * 180.0 / DriverSDK::Pi;

        imu_o.gyro[0] = imu.gyr[0](imu.txSwap) * 180.0 / DriverSDK::Pi;
        imu_o.gyro[1] = imu.gyr[1](imu.txSwap) * 180.0 / DriverSDK::Pi;
        imu_o.gyro[2] = imu.gyr[2](imu.txSwap) * 180.0 / DriverSDK::Pi;

        imu_o.acc[0] = imu.acc[0](imu.txSwap);
        imu_o.acc[1] = imu.acc[1](imu.txSwap);
        imu_o.acc[2] = imu.acc[2](imu.txSwap);

        // 首次启动后等待一小段时间，再把当前姿态/角速度记为 bias，
        // 让共享内存发出去的数据默认以当前姿态为零位。
        // if (!imu_bias_initialized && ++imu_bias_wait_count >= 200)
        if (0)
        {
            spi_rx.att_usb_bias[0] = imu_o.att[1];
            spi_rx.att_usb_bias[1] = -imu_o.att[0];
            spi_rx.att_usb_bias[2] = -imu_o.att[2];

            spi_rx.att_rate_usb_bias[0] = imu_o.gyro[1];
            spi_rx.att_rate_usb_bias[1] = -imu_o.gyro[0];
            spi_rx.att_rate_usb_bias[2] = imu_o.gyro[2];

            imu_bias_initialized = 1;
            printf("Thread_USB_MEMS2 bias init att=[%.2f %.2f %.2f] gyro=[%.2f %.2f %.2f]\n",
                   spi_rx.att_usb_bias[0], spi_rx.att_usb_bias[1], spi_rx.att_usb_bias[2],
                   spi_rx.att_rate_usb_bias[0], spi_rx.att_rate_usb_bias[1], spi_rx.att_rate_usb_bias[2]);
        }

        if (++imu_print_count >= 1000)
        {
            imu_print_count = 0;
            printf("Thread_USB_MEMS2 att=%.2f %.2f %.2f | gyro=%.2f %.2f %.2f | acc=%.2f %.2f %.2f\n",
                   imu_o.att[0], imu_o.att[1], imu_o.att[2],
                   imu_o.gyro[0], imu_o.gyro[1], imu_o.gyro[2],
                   imu_o.acc[0], imu_o.acc[1], imu_o.acc[2]);
        }
        usleep(1000);
    }

    return 0;
}

// -------------------------- 诊断埋点（仅读快照 + 边沿判定，不改任何控制行为）--------------------------
// 单电机 connect 1->0(离线) / 0->1(恢复) 边沿检测。
static void diag_motor_connect(int channel, int motor, float sys_dt)
{
    if (channel < 0 || channel >= MAX_CAN_CHANNELS) return;
    if (motor  < 0 || motor  >= MAX_MOTOR_NUM) return;
    static int prev_connect[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
    static int seen[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];      // 0=首次，避免把状态 0 当未知
    static int64_t offline_start[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];

    int cur = motor_chassis[channel][motor].param.connect ? 1 : 0;
    if (!seen[channel][motor]) { seen[channel][motor] = 1; prev_connect[channel][motor] = cur; return; }
    if (cur == prev_connect[channel][motor]) return;

    int64_t now_mono = 0;
    diag_now(&now_mono, NULL);
    if (cur == 0)
    {
        // 1->0 离线：loss_cnt 累加前后、距最后有效帧的单调时长、使能/连接快照
        offline_start[channel][motor] = now_mono;
        float lc = motor_chassis[channel][motor].param.loss_cnt;
        int64_t lv = motor_chassis[channel][motor].param.last_valid_mono_us;
        int64_t since_valid = lv ? (now_mono - lv) : 0;
        diag_emit(SRC_HW_MAIN, EV_MOTOR_OFFLINE, channel, motor,
                  (int)motor_chassis[channel][motor].en_cmd,
                  (double)sys_dt, (double)(lc - sys_dt), (double)lc,
                  since_valid, (int64_t)dri_connect, (int64_t)mem_connect);
    }
    else
    {
        // 0->1 恢复：离线时长(本轮与上次置 0 的单调差) 与当前 loss_cnt
        int64_t os = offline_start[channel][motor];
        double offline_s = os ? (double)(now_mono - os) / 1e6 : 0.0;
        diag_emit(SRC_HW_MAIN, EV_MOTOR_ONLINE, channel, motor,
                  (int)motor_chassis[channel][motor].en_cmd,
                  (double)sys_dt, offline_s, 0.0,
                  (int64_t)motor_chassis[channel][motor].param.loss_cnt, 0, 0);
    }
    prev_connect[channel][motor] = cur;
}

// 最终电机使能命令 en_cmd 1->0 边沿。en_cmd 仅在 motor_data_convert(=spi_tx.en_motor)
// 与 force_protect(→0) 两处被写，且都在本快照之前，故单点覆盖所有改变最终使能的路径。
static void diag_final_en(float sys_dt)
{
    (void)sys_dt;
    static int prev_en[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
    static int seen[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
    for (int c = 0; c < MAX_CAN_CHANNELS; c++)
    {
        for (int j = 0; j < MAX_MOTOR_NUM; j++)
        {
            int cur = motor_chassis[c][j].en_cmd ? 1 : 0;
            if (!seen[c][j]) { seen[c][j] = 1; prev_en[c][j] = cur; continue; }
            if (prev_en[c][j] == 1 && cur == 0)
            {
                int control_en = spi_tx.en_motor ? 1 : 0;
                int aux = DIAG_PACK8(cur, control_en, (force_protect ? 1 : 0), 0, 0, 0, 0, 0);
                int fb_connect = motor_chassis[c][j].param.connect ? 1 : 0;   // 驱动器实际反馈代理
                int err = motor_chassis[c][j].param.err_flag & 0xFF;
                int64_t v2 = (int64_t)fb_connect | (((int64_t)err) << 8);
                diag_emit(SRC_HW_MAIN, EV_FINAL_EN_OFF, c, j, aux,
                          0.0, 0.0, 0.0,
                          (int64_t)mem_connect, (int64_t)dri_connect, v2);
            }
            prev_en[c][j] = cur;
        }
    }
}

void *Thread_CAN(void *) // CAN通信线程
{
    static float timer_spi1 = 0, timer_spi2 = 0;
    static float timer_delay = 0;
    static int cnt = 0,cnt_icon=0,protect_lsm=0;
    static int timer_1s = 0;
    static int timer_1m = 0;
    static int timer_1h = 0;
    float sys_dt=0;
    Cycle_Time_Init();

    while (1)
    {
        sys_dt = Get_Cycle_T(8);
        timer_spi1+=sys_dt*3;
        timer_spi2+=sys_dt;
        timer_delay+=sys_dt;
        
        if (timer_spi2 > 2)
        {
            timer_spi2 = 0;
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

            if(timer_delay>2.0){
                cnt_icon++;
                printf("Hardware::USB-Can Still Online at hour-%d min-%d sec-%d\n", timer_1h, timer_1m, timer_1s);
                printf("Rx_dt=%f | %f| %f| %f\n"
                        ,motor_chassis[0][0].param.rx_dt
                        ,motor_chassis[1][0].param.rx_dt
                        ,motor_chassis[2][0].param.rx_dt
                        ,motor_chassis[3][0].param.rx_dt);
                printf("Rx_Heart=%d | %d| %d| %d\n"
                        ,motor_chassis[0][0].param.heart_cnt
                        ,motor_chassis[1][0].param.heart_cnt
                        ,motor_chassis[2][0].param.heart_cnt
                        ,motor_chassis[3][0].param.heart_cnt);
                printf("CAN0 BLDC::");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d",motor_chassis[0][i].param.connect);
                printf("\n");
                printf("Qnow=");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%.1f %.1f |",i,motor_chassis[0][i].q_now,motor_chassis[0][i].set_q);
                printf("\n");
                printf("EN  =");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%d kp=%.1f kd=%.1f st=%.1f |",i,(int)motor_chassis[0][i].en_cmd,motor_chassis[0][i].kp,motor_chassis[0][i].kd,motor_chassis[0][i].stiff);
                printf("\n");
    #if MAX_CAN_CHANNELS>=2
                printf("CAN1 BLDC::");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d",motor_chassis[1][i].param.connect);
                printf("\n");
                printf("Qnow=");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d::%.1f %.1f |",i,motor_chassis[1][i].q_now,motor_chassis[1][i].set_q);
                printf("\n");
                printf("EN  =");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%d kp=%.1f kd=%.1f st=%.1f |",i,(int)motor_chassis[1][i].en_cmd,motor_chassis[1][i].kp,motor_chassis[1][i].kd,motor_chassis[1][i].stiff);
                printf("\n");
    #endif
    #if MAX_CAN_CHANNELS>=3
                printf("CAN2 BLDC::");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d",motor_chassis[2][i].param.connect);
                printf("\n");
                printf("Qnow=");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%.1f %.1f |",i,motor_chassis[2][i].q_now,motor_chassis[2][i].set_q);
                printf("\n");
                printf("EN  =");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%d kp=%.1f kd=%.1f st=%.1f |",i,(int)motor_chassis[2][i].en_cmd,motor_chassis[2][i].kp,motor_chassis[2][i].kd,motor_chassis[2][i].stiff);
                printf("\n");
    #endif
    #if MAX_CAN_CHANNELS>=4
                printf("CAN3 BLDC::");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d",motor_chassis[3][i].param.connect);
                printf("\n");
                printf("Qnow=");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%.1f %.1f |",i,motor_chassis[3][i].q_now,motor_chassis[3][i].set_q);
                printf("\n");
                printf("EN  =");
                for(int i=0;i<MAX_MOTOR_NUM;i++)
                    printf("%d:%d kp=%.1f kd=%.1f st=%.1f |",i,(int)motor_chassis[3][i].en_cmd,motor_chassis[3][i].kp,motor_chassis[3][i].kd,motor_chassis[3][i].stiff);
                printf("\n");
    #endif
                printf("IMU=%.1f %.1f %.1f|gyro=%.1f %.1f %.1f|acc=%.1f %.1f %.1f\n",
                       imu_o.att[0], imu_o.att[1], imu_o.att[2],
                       imu_o.gyro[0], imu_o.gyro[1], imu_o.gyro[2],
                       imu_o.acc[0], imu_o.acc[1], imu_o.acc[2]);

                for (int i = 0; i < cnt_icon; i++)
                    printf("*");
                printf("\n");
                if (cnt_icon > 4)
                    cnt_icon = 0;
            }
        }

        switch(protect_lsm){
            case 0:
                if(spi_tx.en_motor||spi_tx.en_servo)
                    protect_lsm++;
            break;
            case 1:
                if(spi_tx.en_motor==0||spi_tx.en_servo==0)
                    protect_lsm=0;
                if(mem_connect==0||dri_connect==0){
                    printf("---------------------------Warning!!!mem_connect=%d dri_connect=%d spi_connect=%d-----------------------------\n",mem_connect,dri_connect,spi_connect);
                    protect_lsm++;
                }
            break;
            case 2:
                if(spi_tx.en_motor==0&&spi_tx.en_servo==0&&mem_connect==1&&dri_connect==1)
                {
                    printf("------------------------------------Warning!!! reset disable------------------------------\n");
                    protect_lsm=0;
                    force_protect=1;
                }else{
                    for (int i = 0; i < MAX_CAN_CHANNELS; i++)
                    {
                        for (int j = 0; j < MAX_MEM_CHANNLE; j++)
                        {
                            spi_tx.q_set[i][j] = spi_rx.q[i][j];
                            spi_tx.tau_ff[i][j] = 0;spi_tx.tau_ff_servo[i][j]=0;
                            spi_tx.kp[i][j] = spi_tx.ki[i][j] = spi_tx.kd[i][j] = spi_tx.en_motor = spi_tx.en_servo = 0;
                        }
                        force_protect=0;
                    }
                }
            break;
        }
        if(force_protect){
            for(int i=0;i<MAX_CAN_CHANNELS;i++){
                for(int j=0;j<MAX_MOTOR_NUM;j++){
                    motor_chassis[i][j].en_cmd=0;
                }
            }
        }

        int temp=0;
        motor_data_convert(sys_dt);//---------------------------------------------
 
#if HAND_MAIN_OVERRIDE_SET_Q
        if (spi_tx.en_motor != 0) {
        using hand_steady_clock = std::chrono::steady_clock;
        static hand_steady_clock::time_point hand_warmup_t0{};
        static bool hand_warmup_t0_set = false;
        if (!hand_warmup_t0_set) {
            hand_warmup_t0 = hand_steady_clock::now();
            hand_warmup_t0_set = true;
        }
        const double hand_elapsed_sec = std::chrono::duration<double>(
                                           hand_steady_clock::now() - hand_warmup_t0)
                                           .count();
        const double phase0 = static_cast<double>(HAND_MAIN_FULL_GAIN_HOLD_SEC);
        const double phase1 = static_cast<double>(HAND_MAIN_RESUME_GAIN_FULL_AFTER_SEC);
        const float hand_gain_l = (hand_elapsed_sec < phase0)
                                      ? 1.0f
                                      : (hand_elapsed_sec < phase1) ? HAND_MAIN_GAIN_CAN4_LEFT : 1.0f;
        const float hand_gain_r = (hand_elapsed_sec < phase0)
                                      ? 1.0f
                                      : (hand_elapsed_sec < phase1) ? HAND_MAIN_GAIN_CAN5_RIGHT : 1.0f;
        if (motor_chassis[0][7].motor.type == LINK_HAND) {
            motor_chassis[0][7].set_q = LIMIT(hand_gain_l, 0.f, 1.f);
        }
#if MAX_CAN_CHANNELS >= 2
        if (motor_chassis[1][7].motor.type == LINK_HAND) {
            motor_chassis[1][7].set_q = LIMIT(hand_gain_r, 0.f, 1.f);
        }
#endif
        }
#endif

        for(int i=0;i<MAX_CAN_CHANNELS;i++)//channel err flag check
            if(motor_chassis[i][0].param.err_flag==0)
                temp++;


        // 诊断：dri_connect 翻转边沿（记录 old/new + 各通道 err_flag），不改行为
        {
            static int prev_dri = -1;
            int newdri = (temp > 0) ? 1 : 0;
            if (prev_dri >= 0 && newdri != prev_dri)
            {
                int ef[4] = {0, 0, 0, 0};
                for (int c = 0; c < MAX_CAN_CHANNELS && c < 4; c++)
                    ef[c] = motor_chassis[c][0].param.err_flag;
                diag_emit(SRC_HW_MAIN, EV_DRI_CONNECT_CHANGE, prev_dri, newdri, ef[3],
                          0.0, 0.0, 0.0, ef[0], ef[1], ef[2]);
            }
            prev_dri = newdri;
        }
        if(temp>0)
            dri_connect=1;
        else
            dri_connect=0;

        diag_final_en(sys_dt);   // 诊断：最终电机使能命令 1->0 边沿

        if(motor_chassis[0][0].motor.type==DM_J4310||
           motor_chassis[0][0].motor.type==DM_J4340||
           motor_chassis[0][0].motor.type==DM_6006||
           motor_chassis[0][0].motor.type==DM_6248P||
           motor_chassis[0][0].motor.type==DM_8006||
           motor_chassis[0][0].motor.type==LZ_RS00||
           motor_chassis[0][0].motor.type==LZ_RS01||
           motor_chassis[0][0].motor.type==LZ_RS02||
           motor_chassis[0][0].motor.type==LZ_RS06||
           motor_chassis[0][0].motor.type==LZ_EL05
                )
                mit_bldc_thread(0,motor_chassis[0][0].en_cmd*1,sys_dt);//chanle enable dt

        if(motor_chassis[0][0].motor.type==EC_10020_12||
           motor_chassis[0][0].motor.type==EC_10020_24||
           motor_chassis[0][0].motor.type==EC_6408||
           motor_chassis[0][0].motor.type==EC_8112||
           motor_chassis[0][0].motor.type==EC_8116)
                mit_bldc_thread_rv(0,motor_chassis[0][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[0][0].motor.type==WEITAI)
                wt_bldc_thread(0,motor_chassis[0][0].en_cmd,sys_dt);//chanle enable dt

        // if(motor_chassis[0][7].motor.type==LINK_HAND)
        // hand_update(HAND_MAIN_CAN_IF_LEFT,0,0,7);//左手 ch0[7]

        for(int i=0;i<MAX_MOTOR_NUM;i++){
            if (i == 7 && motor_chassis[0][7].motor.type == GRIPPER_RS485)
                continue;
            motor_chassis[0][i].param.loss_cnt+=sys_dt;
            if(motor_chassis[0][i].param.loss_cnt>1)
                motor_chassis[0][i].param.connect=0;
            diag_motor_connect(0, i, sys_dt);   // 诊断：单电机 connect 边沿
        }
        usleep(0.1 * 100);

#if MAX_CAN_CHANNELS>=2
        if(motor_chassis[1][0].motor.type==DM_J4310||
           motor_chassis[1][0].motor.type==DM_J4340||
           motor_chassis[1][0].motor.type==DM_6006||
           motor_chassis[1][0].motor.type==DM_6248P||
           motor_chassis[1][0].motor.type==DM_8006||
           motor_chassis[1][0].motor.type==LZ_RS00||
           motor_chassis[1][0].motor.type==LZ_RS01||
           motor_chassis[1][0].motor.type==LZ_RS02||
           motor_chassis[1][0].motor.type==LZ_RS06||
           motor_chassis[1][0].motor.type==LZ_EL05 )
                mit_bldc_thread(1,motor_chassis[1][0].en_cmd*1,sys_dt);//chanle enable dt

        if(motor_chassis[1][0].motor.type==EC_10020_12||
           motor_chassis[1][0].motor.type==EC_10020_24||
           motor_chassis[1][0].motor.type==EC_6408||
           motor_chassis[1][0].motor.type==EC_8112||
           motor_chassis[1][0].motor.type==EC_8116)
                mit_bldc_thread_rv(1,motor_chassis[1][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[1][0].motor.type==WEITAI)
                wt_bldc_thread(1,motor_chassis[1][0].en_cmd,sys_dt);//chanle enable dt

        // if(motor_chassis[1][7].motor.type==LINK_HAND)
        // hand_update(HAND_MAIN_CAN_IF_RIGHT,1,1,7);//右手 ch1[7]

        for(int i=0;i<MAX_MOTOR_NUM;i++){
            if (i == 7 && motor_chassis[1][7].motor.type == GRIPPER_RS485)
                continue;
            motor_chassis[1][i].param.loss_cnt+=sys_dt;
            if(motor_chassis[1][i].param.loss_cnt>1)
                motor_chassis[1][i].param.connect=0;
            diag_motor_connect(1, i, sys_dt);   // 诊断：单电机 connect 边沿
        }
        usleep(0.1 * 100);
#endif

#if MAX_CAN_CHANNELS>=3
        if(motor_chassis[2][0].motor.type==DM_J4310||
           motor_chassis[2][0].motor.type==DM_J4340||
           motor_chassis[2][0].motor.type==DM_6006||
           motor_chassis[2][0].motor.type==DM_6248P||
           motor_chassis[2][0].motor.type==DM_8006||
           motor_chassis[2][0].motor.type==LZ_RS00||
           motor_chassis[2][0].motor.type==LZ_RS01||
           motor_chassis[2][0].motor.type==LZ_RS02||
           motor_chassis[2][0].motor.type==LZ_RS06||
           motor_chassis[2][0].motor.type==LZ_EL05 )
                mit_bldc_thread(2,motor_chassis[2][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[2][0].motor.type==EC_10020_12||
           motor_chassis[2][0].motor.type==EC_10020_24||
           motor_chassis[2][0].motor.type==EC_6408||
           motor_chassis[2][0].motor.type==EC_8112||
           motor_chassis[2][0].motor.type==EC_8116)
                mit_bldc_thread_rv(2,motor_chassis[2][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[2][0].motor.type==WEITAI)
                wt_bldc_thread(2,motor_chassis[2][0].en_cmd,sys_dt);//chanle enable dt

        for(int i=0;i<MAX_MOTOR_NUM;i++){
            motor_chassis[2][i].param.loss_cnt+=sys_dt;
            if(motor_chassis[2][i].param.loss_cnt>1)
                motor_chassis[2][i].param.connect=0;
            diag_motor_connect(2, i, sys_dt);   // 诊断：单电机 connect 边沿
        }
        usleep(0.1 * 100);
#endif

#if MAX_CAN_CHANNELS>=4
        if(motor_chassis[3][0].motor.type==DM_J4310||
           motor_chassis[3][0].motor.type==DM_J4340||
           motor_chassis[3][0].motor.type==DM_6006||
           motor_chassis[3][0].motor.type==DM_6248P||
           motor_chassis[3][0].motor.type==DM_8006||
           motor_chassis[3][0].motor.type==LZ_RS00||
           motor_chassis[3][0].motor.type==LZ_RS01||
           motor_chassis[3][0].motor.type==LZ_RS02||
           motor_chassis[3][0].motor.type==LZ_RS06||
           motor_chassis[3][0].motor.type==LZ_EL05 )
                mit_bldc_thread(3,motor_chassis[3][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[3][0].motor.type==EC_10020_12||
           motor_chassis[3][0].motor.type==EC_10020_24||
           motor_chassis[3][0].motor.type==EC_6408||
           motor_chassis[3][0].motor.type==EC_8112||
           motor_chassis[3][0].motor.type==EC_8116)
                mit_bldc_thread_rv(3,motor_chassis[3][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[3][0].motor.type==WEITAI)
                wt_bldc_thread(3,motor_chassis[3][0].en_cmd,sys_dt);//chanle enable dt

        if(motor_chassis[3][0].motor.type!=FT_SERVO){
            for(int i=0;i<MAX_MOTOR_NUM;i++){
                motor_chassis[3][i].param.loss_cnt+=sys_dt;
                if(motor_chassis[3][i].param.loss_cnt>1)
                    motor_chassis[3][i].param.connect=0;
                diag_motor_connect(3, i, sys_dt);   // 诊断：单电机 connect 边沿
            }
        }
        usleep(0.1 * 100);
#endif
    }
    return 0;
}

int main(int argc, char *argv[])
{
    hardware_param_read();
    motors_param_read();

    printf("OmniRobHub-Hardware-USBCan Driving-V1.0.3!\n");
    use_usb_imu = config_hardware["system_param"]["imu_usb_enable"].as<float>(); //
    use_audio =   config_hardware["system_param"]["audio_usb_enable"].as<float>();
    use_usb_rc =  config_hardware["system_param"]["rc_usb_enable"].as<float>();
#ifdef SIM
    // 仿真模式: 强制使用虚拟遥控器 (键盘控制), 不创建真实 USB RC 线程
    use_usb_rc = 2;
    printf("Main:: SIM mode - forcing use_usb_rc=2 (virtual RC via keyboard, press J to toggle)\n");
#endif
    printf("New::use_usb_imu=%d audio_usb_enable=%d rc_usb_enable=%d\n", use_usb_imu,use_audio,use_usb_rc);
    local_ip = getLocalIP();
    cout << "getLocalIP:" << local_ip << endl;

#if 1
    int cpu_id= config_hardware["system_param"]["cpu_bind_num"].as<float>();
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CPU_SET(cpu_id, &mask);//need at last CPU on board
    if (sched_setaffinity(0, sizeof(mask), &mask) < 0)
    {
        perror("sched_setaffinity");
    }
    printf("cpu binding on num=%d!\n",cpu_id);
#endif

#if 1
    for(int i=0;i<MAX_CAN_CHANNELS;i++)
        for(int j=0;j<MAX_MOTOR_NUM;j++)
            motor_chassis[i][j].param.err_flag=1;
#ifndef SIM
    can_init();
#endif
#endif

    diag_init("log", "hardware");   // 诊断日志：异步落盘（独立低优先级线程，不影响实时性）

    pthread_t tida, tidb, tidc, tidd, tide, tidf, tidg, tidh;
    pthread_mutex_init(&lock, NULL);

    pthread_create(&tida, NULL, Thread_Mem, NULL);//share memory
    //pthread_create(&tidb, NULL, Thread_SPI, NULL);//for stm32-spi

#ifdef SIM
    // MuJoCo 仿真模式: 用 Thread_MuJoCo 替换 Thread_CAN
    {
        // 仿真模式: 没有真实电机，强制认为连接正常
        dri_connect=1;
 
        static MuJoCoSimConfig sim_cfg;
        mujoco_config_read(&sim_cfg);
        printf("Main:: Starting MuJoCo simulation mode\n");
        pthread_create(&tidc, NULL, Thread_MuJoCo, &sim_cfg);
    }
#else
    pthread_create(&tidc, NULL, Thread_CAN, NULL);//usb-can
#endif

    // Hand
    if (!g_hand_thread_running && 
        (motor_chassis[0][7].motor.type == LINK_HAND
       ||motor_chassis[1][7].motor.type == LINK_HAND))
    {
        pthread_create(
            &g_hand_thread,
            nullptr,
            Thread_Hand,
            nullptr);

        g_hand_thread_running = true;
    }
    // Gripper
    if (!g_gripper_thread_running && gripper_rs485_any_enabled()
     &&(motor_chassis[0][7].motor.type == GRIPPER_RS485 
     || motor_chassis[1][7].motor.type == GRIPPER_RS485))
    {
        pthread_create(
            &g_gripper_thread,
            nullptr,
            Thread_Gripper,
            nullptr);

        g_gripper_thread_running = true;
    }
    // Audio
    if(use_audio)
        pthread_create(&tidd, NULL, Thread_Audio, NULL);
    // USB IMU
    if (use_usb_imu)
    {
        if (use_usb_imu == 1)
            pthread_create(&tide, NULL, Thread_USB_MEMS0, NULL); // imu 0 300RMB weixue
        if (use_usb_imu == 2)
            pthread_create(&tide, NULL, Thread_USB_MEMS1, NULL); // imu 1 900RMB chaohe
        if (use_usb_imu == 3)
            pthread_create(&tide, NULL, Thread_USB_MEMS2, NULL); // imu 2 rs232 zhiyu
    }
    // 2.4G remote
    if (use_usb_rc==1)
        pthread_create(&tidf, NULL, Thread_RC, NULL);//2.4G  remote
#ifndef SIM
    // 仿真模式不创建真实 USB RC 线程 (由仿真线程内的虚拟键盘遥控器替代)
    if (use_usb_rc==2){
        pthread_create(&tidg, NULL, Thread_USB_RC, NULL);//usb remote
        cleanupRawController();
    }
#endif
#ifndef SIM
    if(motor_chassis[3][0].motor.type == FT_SERVO){
        pthread_create(&tidh, NULL, Thread_FT_Servo, NULL);
        pthread_join(tidh, NULL);
    }
#endif
    pthread_join(tida, NULL);
    // pthread_join(tidb, NULL);
    pthread_join(tidc, NULL);
    if(use_audio)
        pthread_join(tidd, NULL);
    if(use_usb_imu)
        pthread_join(tide, NULL);
    if(use_usb_rc){
#ifndef SIM
        pthread_join(tidg, NULL);
#endif
    }

    return 1;
}
