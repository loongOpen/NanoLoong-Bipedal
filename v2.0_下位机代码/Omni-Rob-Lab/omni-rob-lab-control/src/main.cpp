#include <sys/shm.h>
#include <stdint.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <getopt.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <string.h>
#include <iostream>
#include <sstream>
#include <math.h>
#include <time.h>
#include "comm.h"
#include "spi_node.h"
#include "sys_time.h"
#include "gait_math.h"
#include "can.h"
#include "locomotion_header.h"
#include <pthread.h>
#include "diag_log.h"
#include <qpOASES.hpp>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <pthread.h>

#define SERV_PORT_MAP 6666
pid_t pid_control, pid_servo, pid_mpc, pid_nav;
// ps -ef | grep control_task   ps a全部查看
// ps -ef | grep hardware_task
// kill －9 324  ps aux | grep "XXX"
// sudo nano /etc/rc.local
#define MUL_THREAD 1
#define USE_MAP 0
using namespace qpOASES;
pthread_mutex_t lock;
pthread_mutex_t lock_mpc;

void setCurrentThreadHighPriority(bool value)
{
#if 1
    // Start out with a standard, low-priority setup for the sched params.
    struct sched_param sp;
    bzero((void *)&sp, sizeof(sp));
    int policy = SCHED_OTHER;

    // If desired, set up high-priority sched params structure.
    if (value)
    {
        // FIFO scheduler, ranked above default SCHED_OTHER queue
        policy = SCHED_FIFO;
        // The priority only compares us to other SCHED_FIFO threads, so we
        // just pick a random priority halfway between min & max.
        const int priority = (sched_get_priority_max(policy) + sched_get_priority_min(policy)) / 2;

        sp.sched_priority = priority;
    }

    // Actually set the sched params for the current thread.
    if (0 == pthread_setschedparam(pthread_self(), policy, &sp))
    {
        printf("IO Thread using high-priority scheduler!\n");
    }
#endif
}

void Perror(const char *s)
{
    perror(s);
    exit(EXIT_FAILURE);
}

static void setnonblocking(int sockfd)
{
    int flag = fcntl(sockfd, F_GETFL, 0);
    if (flag < 0)
    {
        Perror("fcntl F_GETFL fail");
        return;
    }
    if (fcntl(sockfd, F_SETFL, flag | O_NONBLOCK) < 0)
    {
        Perror("fcntl F_SETFL fail");
    }
}

void rc_process(float T)
{
    float FLT_RC = 0;
    static char key_st_reg = 0, key_a_reg = 0, key_selet_reg, request_mode_reg = 0,key_y_reg=0;
    static char aux_smart_reg = 0;
    static char rc_interuped = 0;
    static float rc_interuped_cnt = 0;
    float weight_yaw, err_yaw;


    if (key_st_reg == 0 && ocu.key_st == 1)
    {
        if (sdk.sdk_mode == 0)
        {
            sdk.sdk_mode = 1;
            printf("Control:: Enable SDK command!\n");
        }
        else
        {
            sdk.sdk_mode = 0;
            printf("Control:: Disable SDK command!\n");
        }
        sdk.input_sel=0;
    }
    else if (key_a_reg == 0 && sdk.sdk_mode == 1 && (ocu.key_a == 1 || ocu.key_b == 1))
    {
        sdk.sdk_mode = 0;
        printf("Control:: Disable SDK command!\n");
    }
    if(sdk.sdk_mode ==1)
    {
        if (key_y_reg == 0 && ocu.key_y == 1){
            if(sdk.input_sel==0)
                sdk.input_sel=1;//traking mode
            else
                sdk.input_sel=0;
            printf("sdk.input_sel=%d\n",sdk.input_sel);
        }
    }

    request_mode_reg = nav_tx.request_gait;
    // printf("request_gait=%d ouc=%d sbus=%d uwb=%d en_sdk=%d\n",nav_tx.request_gait,ocu.connect,ocu.sbus_conncect,sdk_tar_way_point_uwb.check,sdk.sdk_mode) ;
    if ((ocu.connect || sdk.sdk_mode == 1 || ocu.esp32_connect) && sdk.sdk_mode == 0)
    {
        ocu.rc_spd_w[Yr] = dead(ocu.rc_spd_w[Yr], 0.15);

        switch (vmc_all.gait_mode)
        {
        default:
            DigitalLPF(ocu.rc_spd_w[Xr] * MAX_SPD_X, &vmc_all.tar_spd.x, 1, T);
            DigitalLPF(ocu.rc_spd_w[Yr] * MAX_SPD_Y, &vmc_all.tar_spd.y, 1, T);
            DigitalLPF(ocu.rate_yaw_w * MAX_SPD_RAD, &vmc_all.tar_spd.z, 5, T);
            DigitalLPF(ocu.rc_att_w[PITr] * vmc_all.param.MAX_PIT, &vmc_all.tar_att[PITr], 3, T);
            DigitalLPF(ocu.rc_att_w[ROLr] * vmc_all.param.MAX_ROL, &vmc_all.tar_att[ROLr], 3, T);
         break;
        }

        if (ABS(vmc_all.tar_spd.x) > MIN_SPD_ST || ABS(vmc_all.tar_spd.y) > MIN_SPD_ST)
            vmc_all.param.have_cmd_rc[0] = 1;
        else
            vmc_all.param.have_cmd_rc[0] = 0;
        if (ABS(vmc_all.tar_spd.z) > MIN_SPD_ST_RAD)
            vmc_all.param.have_cmd_rc[1] = 1;
        else
            vmc_all.param.have_cmd_rc[1] = 0;
    }
    else if (sdk.sdk_mode == 1) // nav_tx.request_gait!=99)//SDK commond Use ROS=============================
    {

        if ((fabs(ocu.rc_spd_w[Xr]) > 0.1 || ocu.rc_spd_w[Yr] > 0.1 || ocu.rate_yaw_w > 0.1) && !rc_interuped)
        {
            rc_interuped = 1;
            rc_interuped_cnt = 0;
            printf("Control:: Disable SDK for RC interuped!\n");
        }

        if (rc_interuped || sdk.cmd_vyaw == -1)
        { // rc interupte
            MAX_SPD = MAX_FSPD;
            switch (vmc_all.gait_mode)
            {
            default:
                DigitalLPF(ocu.rc_spd_w[Xr] * MAX_SPD_X, &vmc_all.tar_spd.x, 1, T);
                DigitalLPF(ocu.rc_spd_w[Yr] * MAX_SPD_Y, &vmc_all.tar_spd.y, 1, T);
                DigitalLPF(ocu.rate_yaw_w * MAX_SPD_RAD, &vmc_all.tar_spd.z, 5, T);
                DigitalLPF(ocu.rc_att_w[PITr] * vmc_all.param.MAX_PIT, &vmc_all.tar_att[PITr], 3, T);
                DigitalLPF(ocu.rc_att_w[ROLr] * vmc_all.param.MAX_ROL, &vmc_all.tar_att[ROLr], 3, T);
                break;
            }

            if ((fabs(ocu.rc_spd_w[Xr]) < 0.1 && ocu.rc_spd_w[Yr] < 0.1 && ocu.rate_yaw_w < 0.1) && rc_interuped == 1)
                rc_interuped_cnt += T;
            else
                rc_interuped_cnt = 0;

            if (rc_interuped_cnt > 1.5 && rc_interuped == 1)
            {
                rc_interuped = 0;
                printf("Control:: Re-enable SDK command without RC!\n");
            }
        }
        else
        { // SDK control====================================
            FLT_RC = 1.0;
            DigitalLPF(sdk.cmd_vx, &vmc_all.tar_spd.x, 0.5, T);
            DigitalLPF(-sdk.cmd_vy, &vmc_all.tar_spd.y, 0.5, T);
            DigitalLPF(sdk.cmd_vyaw * 57.3, &vmc_all.tar_spd.z, 5, T);

            vmc_all.tar_spd.x = LIMIT(vmc_all.tar_spd.x, -MAX_SPD_X/2, MAX_SPD_X);
            vmc_all.tar_spd.y = LIMIT(vmc_all.tar_spd.y, -MAX_SPD_Y, MAX_SPD_Y);

            DigitalLPF(sdk.cmd_pit, &vmc_all.tar_att[PITr], FLT_RC, T);
            DigitalLPF(sdk.cmd_rol, &vmc_all.tar_att[ROLr], FLT_RC, T);
           // printf("ssrc_interuped=%d sdk.sdk_mode=%d sdk.cmd_vyaw=%f %f %f sdk.sdk_mode=%d| use=%f %f\n", rc_interuped,
           //        sdk.sdk_mode, sdk.cmd_vx, sdk.cmd_vy, sdk.cmd_vyaw, sdk.sdk_mode,vmc_all.tar_spd.x,vmc_all.tar_spd.y);
        }


        if (ABS(vmc_all.tar_spd.x) > MIN_SPD_ST || ABS(vmc_all.tar_spd.y) > MIN_SPD_ST)
            vmc_all.param.have_cmd_rc[0] = 1;
        else
            vmc_all.param.have_cmd_rc[0] = 0;
        if (ABS(vmc_all.tar_spd.z) > MIN_SPD_ST_RAD)
            vmc_all.param.have_cmd_rc[1] = 1;
        else
            vmc_all.param.have_cmd_rc[1] = 0;
    }
    else
    {
        FLT_RC = 0.86;
        DigitalLPF(0, &vmc_all.tar_spd.x, FLT_RC / 4, T);
        DigitalLPF(0, &vmc_all.tar_spd.y, FLT_RC / 4, T);
        DigitalLPF(0, &vmc_all.tar_spd.z, FLT_RC, T);
        DigitalLPF(0, &vmc_all.tar_att[PITr], FLT_RC / 2, T);
        DigitalLPF(0, &vmc_all.tar_att[ROLr], 0.068, T);
    }

    //----------------------Beep Reset---------------
    static int beep_changing = 0;
    static float beep_timer = 0;
    if (robotwb.beep_state != 0 && !beep_changing)
    {
        beep_changing = 1;
        beep_timer = 0;
    }
    if (beep_changing)
        beep_timer += T;
    if (beep_timer > 2)
        robotwb.beep_state = beep_timer = beep_changing = 0;

    key_a_reg = ocu.key_a;
    key_st_reg = ocu.key_st;
    key_selet_reg = ocu.key_back;
    key_y_reg = ocu.key_y;
    aux_smart_reg = spi_rx.ocu.sbus_aux[3];
}

void *Thread_T1(void *) // 控制线程
{
#if 1
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CPU_SET(2, &mask);
    if (sched_setaffinity(0, sizeof(mask), &mask) < 0)
    {
        perror("sched_setaffinity");
    }
#endif
    float timer[5] = {0};
    float sys_dt = 0, dT = 0, T;
    int i = 0;
    CAN_motor_init();
    setCurrentThreadHighPriority(11);

    while (1)
    {
        float leg_dt[2] = {0};
        T = Get_Cycle_T(1);
        leg_dt[1] = T;

        subscribe_imu_to_webot(&robotwb, T); // 赋值给robot imu结构体

        readAllMotorPos(&robotwb, T); // 读取角度

        force_control_and_dis_rl(T);    // 位力混控 RL Mode

        if (T > 0.003)
            printf("OT-S::sys_dt=%f\n", T);

        usleep(1000);
    }
}

void *Thread_T2(void *) // 控制线程
{

    float timer[5] = {0};
    float sys_dt = 0, dT = 0;
    int i = 0;

    while (1)
    {
        dT = Get_Cycle_T(2);//33
        rc_process(dT);

        locomotion_sfm(dT); // 摆动控制

#if ROBOT_LITE||ROBOT_SMARTLOONG
        updateJoy();

        estimate_end_state_7dof(0,dT);	//运动学正解
        estimate_end_state_7dof(1,dT);	//运动学正解
#endif
        usleep(2 * 1000);
        if (dT > 0.005)
            printf("OT-C::sys_dt=%f\n", dT);
    }
}

//--------------------------------------------------------------------------------------------
struct recv_msg
{
    char flag_map;
    int16_t map2d_local[80 * 80];
    float odom_pos[3];
    float odom_spd[3];
    float odom_att[3];
    float odom_rate[3];
} _recv_msg;

struct send_msg
{
    float euler[3];
    float omega[3];
    float velxyz[3];
} _send_msg;

void *Thread_UDP_MAP(void *) // SDK UDP通讯线程-------------MAP Divide
{
    static int mode_reg = 0;
    static int cnt = 0;
    int map_lsm = 0;
    float odom_z_off = 0;
    float sys_dt = 0;
    int flag = 0;
    float timer[5] = {0};
    int i = 0;

    int sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0)
    {
        perror("socket");
        exit(1);
    }
    setnonblocking(sock_fd); // 非阻塞
    struct sockaddr_in addr_serv;
    int len;

    memset(&addr_serv, 0, sizeof(struct sockaddr_in)); // 每个字节都用0填充
    addr_serv.sin_family = AF_INET;                    // 使用IPV4地址
    addr_serv.sin_port = htons(SERV_PORT_MAP);         // 端口
    addr_serv.sin_addr.s_addr = htonl(INADDR_ANY);     // 自动获取IP地址
    len = sizeof(addr_serv);

    if (bind(sock_fd, (struct sockaddr *)&addr_serv, sizeof(addr_serv)) < 0)
    {
        perror("bind error:");
        exit(1);
    }

    int recv_num = 0, send_num = 0;
    char send_buf[500] = {0}, recv_buf[1024 * 30] = {0};
    struct sockaddr_in addr_client;
    while (1)
    {
        sys_dt = Get_Cycle_T(3);
        timer[0] += sys_dt;

        // 读取客户端
        recv_num = recvfrom(sock_fd, recv_buf, sizeof(recv_buf), MSG_DONTWAIT, (struct sockaddr *)&addr_client, (socklen_t *)&len);
        // printf("recv_num=%d\n",recv_num);
        if (recv_num <= 0)
        {
            // perror("OCU recvfrom error:");
            // exit(1);
        }
        else
        {
            // 解码
            memcpy(&_recv_msg, recv_buf, sizeof(_recv_msg));

            mode_reg = vmc_all.gait_mode;
            // send_num = sendto(sock_fd, send_buf, usb_send_cnt, MSG_DONTWAIT, (struct sockaddr *)&addr_client, len);
            // printf("usb_send_cnt=%d\n",usb_send_cnt);
            if (send_num < 0)
            {
                perror("MAP sendto error:");
                exit(1);
            }
        }
        usleep(50 * 1000);
    }
    close(sock_fd);
    return 0;
}
 
int main(int argc, char *argv[])
{
    robot_param_read();
    printf("OmniRobHub-Controller Onnx!\n");
    diag_init("log", "control");   // 诊断日志：异步落盘（独立低优先级线程，不影响实时性）
    pthread_t tid_servo, tid_control, tid_nav, tid_mpc, tid_map, tid_rl, tid_ocu, tid_t[10];
#if 0
    cpu_set_t mask;
    CPU_ZERO(&mask);
    CPU_SET(3, &mask);
    if (sched_setaffinity(0, sizeof(mask), &mask) < 0) {
    perror("sched_setaffinity");
    }
#endif
    pthread_mutex_init(&lock, NULL);
    pthread_mutex_init(&lock_mpc, NULL);

    pthread_create(&tid_servo, NULL, Thread_Mem_Servo, NULL);
    pthread_create(&tid_nav, NULL, Thread_Mem_Navigation, NULL);
    pthread_create(&tid_t[0], NULL, Thread_T2, NULL);
    pthread_create(&tid_t[1], NULL, Thread_T1, NULL);

    pthread_join(tid_servo, NULL);
    pthread_join(tid_nav, NULL);
    pthread_join(tid_t[0], NULL);
    pthread_join(tid_t[1], NULL);

 
    return 1;
}
