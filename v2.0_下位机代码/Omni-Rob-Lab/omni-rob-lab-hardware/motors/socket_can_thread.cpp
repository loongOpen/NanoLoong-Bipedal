#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <pthread.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <stdint.h>
#include <base_struct.h>
#include "sys_time.h"
#include "diag_log.h"

#define POLL_INTERVAL 100  //轮询
#define THREAD_STOP 0
#define THREAD_RUNNING  1

motor_measure_t  motor_chassis[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
// -------------------------- 回调函数类型定义 --------------------------
typedef void (*CanRecvCallback)(uint32_t can_id, const uint8_t* data, int len, int channel);

// -------------------------- CAN通道管理结构体 --------------------------
typedef struct {
    int sock;                  // 该通道的CAN套接字
    char dev_name[IFNAMSIZ];   // CAN设备名（如"can0"、"can1"）
    int thread_running;        // 接收线程运行标志
    pthread_t recv_thread;     // 接收线程ID
    CanRecvCallback callback;  // 该通道的回调函数
} CanChannel;

// 全局CAN通道数组（管理所有CAN接口）
static CanChannel g_can_channels[MAX_CAN_CHANNELS] = {0};

// -------------------------- 工具函数：检查通道合法性 --------------------------
static int check_channel_valid(int channel) {
    if (channel < 0 || channel >= MAX_CAN_CHANNELS) {
        fprintf(stderr, "通道ID非法（有效范围：0~%d）\n", MAX_CAN_CHANNELS-1);
        return -1;
    }
    if (g_can_channels[channel].sock < 0) {
        fprintf(stderr, "通道%d未初始化\n", channel);
        return -1;
    }
    return 0;
}

// -------------------------- CAN通道初始化（可配置设备名） --------------------------
/**
 * @brief 初始化指定CAN通道
 * @param channel: 通道ID（0/1）
 * @param dev_name: CAN设备名（如"can0"、"vcan0"）
 * @return 成功返回0，失败返回-1
 */
int can_channel_init(int channel, const char* dev_name) {
    CanChannel* ch = &g_can_channels[channel];
    int flags;
    struct sockaddr_can addr;
    struct ifreq ifr;

    // 1. 创建CAN套接字
    ch->sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (ch->sock < 0) {
        perror("socket create failed");
        return -1;
    }

    // 2. 设置非阻塞模式
    flags = fcntl(ch->sock, F_GETFL, 0);
    if (flags < 0 || fcntl(ch->sock, F_SETFL, flags | O_NONBLOCK) < 0) {
        perror("set nonblock failed");
        close(ch->sock);
        ch->sock = -1;
        return -1;
    }

    // 3. 绑定指定CAN设备
    strncpy(ch->dev_name, dev_name, IFNAMSIZ-1);
    ch->dev_name[IFNAMSIZ-1] = '\0';
    strcpy(ifr.ifr_name, ch->dev_name);
    ioctl(ch->sock, SIOCGIFINDEX, &ifr);
    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(ch->sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("bind failed");
        close(ch->sock);
        ch->sock = -1;
        return -1;
    }

    // 4. 初始化状态
    ch->thread_running = THREAD_STOP;
    ch->callback = NULL;

    printf("通道%d | CAN接口 %s 初始化成功\n", channel, dev_name);
    return 0;
}

// -------------------------- 注册通道回调函数 --------------------------
/**
 * @brief 为指定CAN通道注册回调函数
 * @param channel: 通道ID
 * @param callback: 回调函数（参数含通道ID，区分来源）
 */
void can_channel_register_callback(int channel, CanRecvCallback callback) {
    if (check_channel_valid(channel) < 0) return;
    if (callback == NULL) {
        fprintf(stderr, "回调函数不能为空\n");
        return;
    }
    g_can_channels[channel].callback = callback;
    printf("通道%d | CAN回调函数注册成功\n", channel);
}

// -------------------------- 通道接收线程（内部） --------------------------
static void* can_channel_recv_thread(void* arg) {
    int channel = *(int*)arg;
    free(arg); // 释放传入的动态内存
    CanChannel* ch = &g_can_channels[channel];
    struct can_frame frame;
    int nbytes;

    while (ch->thread_running == THREAD_RUNNING) {
        // 非阻塞读取该通道的CAN数据
        //printf("通道%d | CAN接收线程1\n",ch->sock);
        nbytes = read(ch->sock, &frame, sizeof(struct can_frame));

        // 有数据且已注册回调
        if (nbytes == sizeof(struct can_frame) && ch->callback != NULL) {
            // 回调函数传入通道ID，区分数据来源
            ch->callback(frame.can_id, frame.data, frame.can_dlc, channel);
        }
        // 仅打印真正的错误（无数据忽略）
        else if (nbytes < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
            fprintf(stderr, "通道%d | CAN read error: %s\n", channel, strerror(errno));
        }
        //printf("通道%d | CAN接收线程2\n",ch->sock);
        usleep(POLL_INTERVAL);
    }

    printf("通道%d | CAN接收线程退出\n", channel);
    pthread_exit(NULL);
}

// -------------------------- 启动通道接收线程 --------------------------
int can_channel_start_recv(int channel) {
    if (check_channel_valid(channel) < 0) return -1;
    CanChannel* ch = &g_can_channels[channel];

    if (ch->thread_running == THREAD_RUNNING) {
        fprintf(stderr, "通道%d | 接收线程已运行\n", channel);
        return -1;
    }

    // 动态分配内存存储通道ID（避免线程参数失效）
    int* p_channel = (int*)malloc(sizeof(int));
    *p_channel = channel;
    ch->thread_running = THREAD_RUNNING;

    if (pthread_create(&ch->recv_thread, NULL, can_channel_recv_thread, p_channel) != 0) {
        perror("create thread failed");
        ch->thread_running = THREAD_STOP;
        free(p_channel);
        return -1;
    }

    // 分离线程，避免内存泄漏
    pthread_detach(ch->recv_thread);
    printf("通道%d | CAN接收线程启动成功\n", channel);
    return 0;
}

// -------------------------- 通道发送函数（指定通道发送） --------------------------
int can_channel_send(int channel, uint32_t can_id, uint8_t *data, int len) {
    //printf("1\n ");
    if (check_channel_valid(channel) < 0) {
        printf("check_channel_valid(channel) < 0\n");
        return -1;
    }
    CanChannel* ch = &g_can_channels[channel];
    //printf("2\n ");
    if (len < 1 || len > 8) {
        fprintf(stderr, "通道%d | 数据长度必须1-8字节\n", channel);
        return -1;
    }
    //printf("3\n ");
    struct can_frame frame;
    frame.can_id = can_id;
    frame.can_dlc = len;
    memcpy(frame.data, data, len);

    int nbytes = write(ch->sock, &frame, sizeof(struct can_frame));

    if (nbytes != sizeof(struct can_frame)&&1) {
       // printf("4 nbytes=%d sizeof(struct can_frame)=%d\n ",nbytes,sizeof(struct can_frame));
       // printf("errno = %d: %s\n", errno, strerror(errno));
        if(!motor_chassis[channel][can_id-1].param.err_flag){
            //fprintf(stderr, "通道%d | send failed: %s\n", channel, strerror(errno));
            motor_chassis[channel][can_id-1].param.err_flag=1;
           for(int i=0;i<MAX_MOTOR_NUM;i++)//一路CAN都丢失
               motor_chassis[channel][i].param.connect=0;
        }
        return -1;
    }else
        motor_chassis[channel][can_id-1].param.err_flag=0;//can feedback
    //printf("5\n ");
#if CAN_DEBUG_LEVEL==2
    // 打印发送信息（区分通道）
    if(1){
    printf("通道%d | 发送CAN帧 | ID: 0x%03X | 长度: %d | 数据: ", channel, can_id, len);
    for (int i = 0; i < len; i++) {
        printf("%02X ", data[i]);
    }
    printf("\n");
    }
#endif
    return 0;
}

// -------------------------- 主函数测试（多通道） --------------------------
static int execute_system_cmd(const char* cmd) {
    if (cmd == NULL || strlen(cmd) == 0) {
        fprintf(stderr, "命令为空，执行失败\n");
        return -1;
    }

    printf("执行命令: %s\n", cmd);
    // system()返回0表示命令执行成功，非0表示失败
    int ret = system(cmd);
    if (ret != 0) {
        fprintf(stderr, "命令执行失败: %s, 错误码: %d, 原因: %s\n",
                cmd, ret, strerror(errno));
        return -1;
    }
    printf("命令执行成功\n");
    return 0;
}
// -------------------------- 停止并释放通道 --------------------------
void can_channel_stop(int channel) {
    if (check_channel_valid(channel) < 0) return;
    CanChannel* ch = &g_can_channels[channel];

    ch->thread_running = THREAD_STOP;
    close(ch->sock);
    ch->sock = -1;
    ch->callback = NULL;

    char cmd[256] = {0};
    sprintf(cmd, "ip link set can%d down", channel);
    system(cmd);

    printf("通道%d | CAN资源已释放\n", channel);
}

// -------------------------- 诊断：CAN 收包间隔异常检测 --------------------------
// 在每个协议分支算出 can_id_use 与 sys_dt 之后调用一次。维护相邻回调的单调/墙钟时间差，
// 与现有 rx_dt(sys_dt) 并列，用于区分“系统校时 / 收包线程停顿 / 真实通信中断”。
// 仅读快照 + 越阈判定 + 无锁填槽，不改动任何原有逻辑。
static void diag_can_rx(int channel, int can_id_use, float sys_dt)
{
    if (channel < 0 || channel >= MAX_CAN_CHANNELS) return;
    if (can_id_use < 0 || can_id_use >= MAX_MOTOR_NUM) return;

    static int64_t last_mono[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
    static int64_t last_wall[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];
    static uint32_t rx_cnt[MAX_CAN_CHANNELS][MAX_MOTOR_NUM];

    int64_t now_mono = 0, now_wall = 0;
    diag_now(&now_mono, &now_wall);

    // 收包即“有效帧”：更新诊断专用的最近有效时刻（不参与控制/计时）
    motor_chassis[channel][can_id_use].param.last_valid_mono_us = now_mono;

    int64_t lm = last_mono[channel][can_id_use];
    int64_t lw = last_wall[channel][can_id_use];
    rx_cnt[channel][can_id_use]++;
    last_mono[channel][can_id_use] = now_mono;
    last_wall[channel][can_id_use] = now_wall;
    if (lm == 0)
        return;   // 首个样本无相邻差，跳过

    double mono_dt = (double)(now_mono - lm) / 1e6;
    double wall_dt = (double)(now_wall - lw) / 1e6;
    double rx_dt = (double)sys_dt;

    bool spike = (rx_dt > DIAG_RX_DT_S) || (mono_dt > DIAG_RX_DT_S) ||
                 (wall_dt > DIAG_RX_DT_S) || (-wall_dt > DIAG_RX_DT_S);
    bool jump  = (wall_dt - mono_dt > DIAG_CLK_JUMP_S) ||
                 (mono_dt - wall_dt > DIAG_CLK_JUMP_S);

    if (spike)
        diag_emit(SRC_HW_CAN, EV_RX_DT_SPIKE, channel, can_id_use, jump ? 1 : 0,
                  rx_dt, mono_dt, wall_dt,
                  (int64_t)rx_cnt[channel][can_id_use], 0, 0);
    else if (jump)
        // 墙钟跳但单调正常：rx_dt 突增是假象，专门暴露系统校时
        diag_emit(SRC_HW_CAN, EV_CLK_JUMP, channel, can_id_use, 1,
                  rx_dt, mono_dt, wall_dt,
                  (int64_t)rx_cnt[channel][can_id_use], 0, 0);
}

// -------------------------- 自定义回调函数（区分通道处理） --------------------------
/**
 * 示例：机器人多通道数据处理
 */
void robot_can_callback(uint32_t can_id, const uint8_t* data, int len, int channel) {
    float sys_dt;
    uint8_t buf_rx[8];
    uint8_t can_id_use=0;
    motor_chassis[channel][0].param.heart_cnt++;
    /* LinkerHand O6 标准帧 ID：右手 0x27、左手 0x28（见 linker_hand_o6_can.hpp）。
     * 灵巧手与微泰/电机共用同一 can 口时，这些帧仍会进本回调；若按电机逻辑用 StdId-1 当索引用 LIMIT(...,MAX_MOTOR_NUM)
     * 会得到下标 8，而 motor_chassis[ch] 仅 0..MAX_MOTOR_NUM-1，导致段错误。 */
    if ((can_id & CAN_EFF_FLAG) == 0) {
        const uint32_t sid = can_id & CAN_SFF_MASK;
        if (sid == 0x27U || sid == 0x28U) {
            return;
        }
    }
#if CAN_DEBUG_LEVEL==1||0
    if(channel==2)
           printf("【通道%d RX回调】can_id=%d can_id_use=%d len=%d\n", channel, can_id, can_id_use,len);
#endif
        //------------------MIT: DM LZ
        if(can_id>=0){
            if(can_id!=8&&(
           motor_chassis[channel][0].motor.type==DM_J4310||
           motor_chassis[channel][0].motor.type==DM_J4340||
           motor_chassis[channel][0].motor.type==DM_6006||
           motor_chassis[channel][0].motor.type==DM_6248P||
           motor_chassis[channel][0].motor.type==DM_8006||
           motor_chassis[channel][0].motor.type==LZ_RS00||
           motor_chassis[channel][0].motor.type==LZ_RS01||
           motor_chassis[channel][0].motor.type==LZ_RS02||
           motor_chassis[channel][0].motor.type==LZ_RS06||
           motor_chassis[channel][0].motor.type==LZ_EL05 )
           &&(len==8||len==6))
        {
            for(int i=0;i<len;i++)
               buf_rx[i]=*(data+i);

            if(buf_rx[0]>=0x10)
                can_id_use=buf_rx[0]-0x10-1;
            else
                can_id_use=buf_rx[0]-1;
            if (can_id_use >= MAX_MOTOR_NUM) {
                return;
            }

            sys_dt = Get_Cycle_T(20+channel*MAX_MOTOR_NUM+can_id_use);
            for(int i=0;i<MAX_MOTOR_NUM;i++)
                if(motor_chassis[channel][can_id_use].param.connect)
                     motor_chassis[channel][0].param.rx_dt=sys_dt;
 #if CAN_DEBUG_LEVEL==1
            printf("【通道%d RX回调DMmotor】can_id_use=%d len=%d sys_dt=%f\n", channel, can_id_use, len,sys_dt);
#endif
            diag_can_rx(channel, can_id_use, sys_dt);
            data_can_mit_anal(channel,&motor_chassis[channel][can_id_use],buf_rx);
        }


        //--------------------ECOS
        if(can_id!=8&&(
           motor_chassis[channel][0].motor.type==EC_10020_12||
           motor_chassis[channel][0].motor.type==EC_10020_24||
           motor_chassis[channel][0].motor.type==EC_6408||
           motor_chassis[channel][0].motor.type==EC_8112||
           motor_chassis[channel][0].motor.type==EC_8116)
           &&(len==8||len==6))
        {
            CanRxMsg RxMessage;
            for(int i=0;i<len;i++)
                RxMessage.Data[i]=*(data+i);
            RxMessage.StdId=can_id;
            RV_can_data_repack(channel,&RxMessage,0);
            sys_dt = Get_Cycle_T(20+channel*MAX_MOTOR_NUM+can_id_use);
            for(int i=0;i<MAX_MOTOR_NUM;i++)
                if(motor_chassis[channel][can_id_use].param.connect)
                     motor_chassis[channel][0].param.rx_dt=sys_dt;
            diag_can_rx(channel, can_id_use, sys_dt);
#if CAN_DEBUG_LEVEL==1
           can_id_use=LIMIT(RxMessage.StdId-1,0,MAX_MOTOR_NUM-1);
           printf("【通道%d RX回调ECOSmotor】can_id_use=%d len=%d sys_dt=%f\n", channel, can_id_use, len,sys_dt);
#endif
        }

        //--------------------WEITAI
        if(can_id!=8
           &&(motor_chassis[channel][0].motor.type==WEITAI)
           &&(len==2||len==5))
        {
            CanRxMsg RxMessage;
            for(int i=0;i<len;i++)
                RxMessage.Data[i]=*(data+i);
            RxMessage.StdId=can_id;
            can_id_use=LIMIT(RxMessage.StdId-1,0,MAX_MOTOR_NUM-1);
            data_can_wt_anal(&motor_chassis[channel][can_id_use],RxMessage.Data,can_id);
            sys_dt = Get_Cycle_T(20+channel*MAX_MOTOR_NUM+can_id_use);
            motor_chassis[channel][can_id_use].param.rx_dt=sys_dt;
            diag_can_rx(channel, can_id_use, sys_dt);
#if CAN_DEBUG_LEVEL==1
           printf("【通道%d RX回调Weitaimotor】can_id_use=%d len=%d sys_dt=%f\n", channel, can_id_use, len,sys_dt);
#endif
        }

        //---------------------AGI CAP
        if(can_id==8){
            if(motor_chassis[channel][7].motor.type==AGICAP
            &&(len==8||len==6))
            {
                for(int i=0;i<len;i++)
                   buf_rx[i]=*(data+i);

                sys_dt = Get_Cycle_T(20+channel*MAX_MOTOR_NUM+7);
                motor_chassis[channel][7].param.rx_dt=sys_dt;
                diag_can_rx(channel, 7, sys_dt);
     #if CAN_DEBUG_LEVEL==1
                printf("【通道%d RX回调Cap】can_id_use=%d len=%d sys_dt=%f\n", channel, can_id_use, len,sys_dt);
     #endif
                data_can_agicap_anal(channel,&motor_chassis[channel][7],buf_rx);
            }
        }
    }
}


/**
 * @brief 配置CAN接口（设置波特率、队列长度、启动接口）
 * @param can_dev: CAN设备名（如"can0"、"vcan0"）
 * @param bitrate: CAN波特率（如1000000表示1Mbps）
 * @param txqueuelen: 发送队列长度（如1000）
 * @return 全部成功返回0，任意一步失败返回-1
 */
int config_can_interface(const char* can_dev, unsigned int bitrate, unsigned int txqueuelen) {
    char cmd[256] = {0};

    if (can_dev == NULL || strlen(can_dev) == 0) {
        fprintf(stderr, "CAN设备名不能为空\n");
        return -1;
    }

    // 步骤1：设置CAN接口波特率并启动（核心命令）
    snprintf(cmd, 256, "sudo ip link set %s up type can bitrate %u",
             can_dev, bitrate);
    if (execute_system_cmd(cmd) != 0) {
        return -1;
    }

    // 步骤2：设置发送队列长度（txqueuelen）
    memset(cmd, 0, 256);
    snprintf(cmd, 256, "sudo ip link set %s txqueuelen %u",
             can_dev, txqueuelen);
    if (execute_system_cmd(cmd) != 0) {
        return -1;
    }

    // 步骤3：确保接口处于启动状态（冗余检查，可选）
    memset(cmd, 0, 256);
    snprintf(cmd, 256, "sudo ifconfig %s up", can_dev);
    if (execute_system_cmd(cmd) != 0) {
        return -1;
    }

    printf("\nCAN接口 %s 配置完成：波特率=%u bps，发送队列长度=%u\n",
           can_dev, bitrate, txqueuelen);
    return 0;
}

int can_init() {
    printf("can_init starting....\n");
    can_channel_stop(0);
    if(MAX_CAN_CHANNELS>=2)
        can_channel_stop(1);
    if(MAX_CAN_CHANNELS>=3)
        can_channel_stop(2);
    if(MAX_CAN_CHANNELS>=4)
        can_channel_stop(3);

        config_can_interface("can0",1000000,1);
    if(MAX_CAN_CHANNELS>=2)
        config_can_interface("can1",1000000,1);
    if(MAX_CAN_CHANNELS>=3)
        config_can_interface("can2",1000000,1);
    if(MAX_CAN_CHANNELS>=4)
        config_can_interface("can3",1000000,1);//big will fail control

    // 1. 初始化2个CAN通道（可配置设备名）
    if (can_channel_init(0, "can0") !=0) { // 通道0：vcan0（关节控制）
        fprintf(stderr, "通道0初始化失败，请先创建can0\n");
        can_channel_stop(0);
        exit(EXIT_FAILURE);
    }
    // 2. 为所有通道注册统一回调（也可注册不同回调）
    can_channel_register_callback(0, robot_can_callback);
    // 3. 启动所有通道的接收线程
    can_channel_start_recv(0);

    if(MAX_CAN_CHANNELS>=2){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(1, "can1") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道1初始化失败，请先创建can1\n");
            can_channel_stop(1);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(1, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(1);
    }

    if(MAX_CAN_CHANNELS>=3){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(2, "can2") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道2初始化失败，请先创建can2\n");
            can_channel_stop(2);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(2, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(2);
    }

    if(MAX_CAN_CHANNELS>=4){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(3, "can3") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道3初始化失败，请先创建can3\n");
            can_channel_stop(3);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(3, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(3);
    }

    /* 灵巧手：motor_chassis[0][7] 或 [1][7] 为 LINK_HAND 时拉起独立 SocketCAN（HAND_MAIN_CAN_IF_LEFT/RIGHT） */
    {
        const bool hand0 = (motor_chassis[0][7].motor.type == LINK_HAND);
#if MAX_CAN_CHANNELS >= 2
        const bool hand1 = (motor_chassis[1][7].motor.type == LINK_HAND);
#else
        const bool hand1 = false;
#endif
        if (hand0 || hand1) {
            printf("检测到 LINK_HAND（槽位 ch0[7]/ch1[7]）：配置灵巧手接口 %s / %s\n", HAND_MAIN_CAN_IF_LEFT,
                   HAND_MAIN_CAN_IF_RIGHT);
            if (config_can_interface(HAND_MAIN_CAN_IF_LEFT, 1000000, 1) != 0) {
                fprintf(stderr, "警告: 灵巧手接口 %s 配置失败（未接设备或名称不同时可忽略）\n",
                        HAND_MAIN_CAN_IF_LEFT);
            }
            if (config_can_interface(HAND_MAIN_CAN_IF_RIGHT, 1000000, 1) != 0) {
                fprintf(stderr, "警告: 灵巧手接口 %s 配置失败（未接设备或名称不同时可忽略）\n",
                        HAND_MAIN_CAN_IF_RIGHT);
            }
        }
    }
    return 0;
}

int can_init_sel(int channle) {
    printf("can_init starting divide=%d....\n",channle);
    can_channel_stop(channle);

    if(channle==0)
        config_can_interface("can0",1000000,1);
    if(channle==1)
        config_can_interface("can1",1000000,1);
    if(channle==2)
        config_can_interface("can2",1000000,1);
    if(channle==3)
        config_can_interface("can3",1000000,1);//big will fail control
    if(channle==0){
    // 1. 初始化2个CAN通道（可配置设备名）
    if (can_channel_init(0, "can0") !=0) { // 通道0：vcan0（关节控制）
        fprintf(stderr, "通道0初始化失败，请先创建can0\n");
        can_channel_stop(0);
        exit(EXIT_FAILURE);
    }
    // 2. 为所有通道注册统一回调（也可注册不同回调）
    can_channel_register_callback(0, robot_can_callback);
    // 3. 启动所有通道的接收线程
    can_channel_start_recv(0);
    }

    if(channle==1){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(1, "can1") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道1初始化失败，请先创建can1\n");
            can_channel_stop(1);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(1, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(1);
    }

    if(channle==2){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(2, "can2") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道2初始化失败，请先创建can2\n");
            can_channel_stop(2);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(2, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(2);
    }

    if(channle==3){
        // 1. 初始化2个CAN通道（可配置设备名）
        if (can_channel_init(3, "can3") !=0) { // 通道0：vcan0（关节控制）
            fprintf(stderr, "通道3初始化失败，请先创建can3\n");
            can_channel_stop(3);
            exit(EXIT_FAILURE);
        }
        // 2. 为所有通道注册统一回调（也可注册不同回调）
        can_channel_register_callback(3, robot_can_callback);
        // 3. 启动所有通道的接收线程
        can_channel_start_recv(3);
    }

    return 0;
}
