/* ============================================================
 *  FT SCSCL 舵机控制模块
 *  串口 UART / 半双工 TTL / 1M 波特率 / SCSCL 协议
 *
 *  协议参考: FTServo_Python-main/1.cpp (已验证通过)
 *  包格式: FF FF ID LEN INST [ADDR DATA...] CHK
 *  LEN = paramLen + 2 (INST + params + CHK)
 *  CHK = ~(SUM(ID + LEN + INST + params...))
 * ============================================================ */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <type_traits>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <errno.h>
#include <time.h>
#include <math.h>

#include "ft_servo.h"
#include "base_struct.h"    
/* ---------- 工具函数 ---------- */
static inline long long msNow(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)(ts.tv_sec * 1000 + ts.tv_nsec / 1000000);
}

static void sleep_ms(int ms) {
    struct timespec ts;
    ts.tv_sec = ms / 1000;
    ts.tv_nsec = (ms % 1000) * 1000000L;
    nanosleep(&ts, NULL);
}

static void printPacket(const char *label, const uint8_t *pkt, int len) {
    printf("  [FT Servo] %s[%d]:", label, len);
    for (int i = 0; i < len; i++) printf(" %02X", pkt[i]);
    printf("\n");
}

/* ---------- FtServo 实现 ---------- */

FtServo::FtServo(const char* port, int baudrate, uint8_t servo_id)
    : fd_(-1), port_(port), baudrate_(baudrate), id_(servo_id)
{
}

FtServo::~FtServo() {
    close();
}

bool FtServo::open() {
    fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
    if (fd_ < 0) {
        printf("  [FT Servo] 错误: open(%s) 失败: %s\n",
               port_.c_str(), strerror(errno));
        printf("            请尝试: sudo chmod 666 %s\n", port_.c_str());
        return false;
    }

    struct termios opt;
    tcgetattr(fd_, &opt);
    cfmakeraw(&opt);
    opt.c_cflag |= (CLOCAL | CREAD);
    opt.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    opt.c_cflag |= CS8;

    /* 设置波特率 — 必须用 Bxxx 常量, cfsetispeed 不能直接接受整数值 */
    {
        speed_t speed;
        switch (baudrate_) {
            case 9600:    speed = B9600;    break;
            case 19200:   speed = B19200;   break;
            case 38400:   speed = B38400;   break;
            case 57600:   speed = B57600;   break;
            case 115200:  speed = B115200;  break;
            case 1000000: speed = B1000000; break;
            default:
                printf("  [FT Servo] 错误: 不支持的波特率: %d\n", baudrate_);
                ::close(fd_); fd_ = -1;
                return false;
        }
        if (cfsetispeed(&opt, speed) < 0 || cfsetospeed(&opt, speed) < 0) {
            printf("  [FT Servo] 错误: 设置波特率失败: %s\n", strerror(errno));
            ::close(fd_); fd_ = -1;
            return false;
        }
    }

    opt.c_cc[VMIN]  = 0;
    opt.c_cc[VTIME] = 0;
    if (tcsetattr(fd_, TCSANOW, &opt) < 0) {
        printf("  [FT Servo] 错误: tcsetattr 失败: %s\n", strerror(errno));
        ::close(fd_); fd_ = -1;
        return false;
    }

    tcflush(fd_, TCIOFLUSH);

    /* 设置非阻塞 */
    int flags = fcntl(fd_, F_GETFL, 0);
    if (flags != -1)
        fcntl(fd_, F_SETFL, flags | O_NONBLOCK);

    printf("  [FT Servo] 串口 %s 打开成功 (波特率=%d)\n", port_.c_str(), baudrate_);
    return true;
}

void FtServo::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
        printf("  [FT Servo] 串口已关闭\n");
    }
}

/* ---------- SCSCL 协议 ---------- */

/*
 * 包格式: FF FF ID LEN INST [PARAMS...] CHK
 * LEN = paramLen + 2
 * CHK = ~(SUM(ID + LEN + INST + params...))
 */
int FtServo::sendPacket(uint8_t id, uint8_t inst,
                        const uint8_t* params, uint8_t paramLen,
                        uint8_t* rx, int* rxLen) {
    uint8_t tx[260];
    uint8_t pktLen = (uint8_t)(paramLen + 2);
    uint8_t total  = (uint8_t)(pktLen + 4);

    tx[0] = 0xFF; tx[1] = 0xFF;
    tx[2] = id;    tx[3] = pktLen;
    tx[4] = inst;
    for (uint8_t i = 0; i < paramLen; i++) tx[5 + i] = params[i];

    /* 计算校验和 */
    uint8_t cs = 0;
    for (uint8_t i = 2; i < total - 1; i++) cs += tx[i];
    tx[total - 1] = (uint8_t)(~cs);

    // printPacket("TX", tx, total);

    tcflush(fd_, TCIOFLUSH);
    int w = (int)write(fd_, tx, total);
    if (w != total) {
        int n2 = (int)write(fd_, tx + (w > 0 ? w : 0),
                           (size_t)(total - (w > 0 ? w : 0)));
        if (n2 > 0) w += n2;
    }
    tcdrain(fd_);
    if (w != total) {
        printf("  [FT Servo] 错误: 只写入 %d / %d 字节, errno=%d (%s)\n",
               w, total, errno, strerror(errno));
        return -2;
    }

    /* 广播指令无需等待回复 */
    if (id == BROADCAST_ID) {
        if (rxLen) *rxLen = 0;
        return 0;
    }

    /* 读取回复 */
    long long start = msNow();
    long long timeoutMs = 80;
    uint8_t tmp[260];
    int bufLen = 0;
    int waitLen = 6;
    int result = -6;

    while (1) {
        if (bufLen < waitLen) {
            fd_set fds;
            struct timeval tv;
            FD_ZERO(&fds);
            FD_SET(fd_, &fds);
            tv.tv_sec = 0;
            tv.tv_usec = 2000;
            int r = select(fd_ + 1, &fds, NULL, NULL, &tv);
            if (r > 0) {
                int got = (int)read(fd_, tmp + bufLen, (size_t)(waitLen - bufLen));
                if (got > 0) bufLen += got;
            }
        }

        if (bufLen >= waitLen) {
            int hdrIdx = -1;
            for (int i = 0; i < bufLen - 1; i++) {
                if (tmp[i] == 0xFF && tmp[i + 1] == 0xFF) { hdrIdx = i; break; }
            }
            if (hdrIdx == -1) hdrIdx = 0;

            if (hdrIdx == 0) {
                if (tmp[2] > 0xFD || tmp[3] > 100 || tmp[4] > 0x7F) {
                    /* 垃圾数据，丢弃首字节 */
                    for (int i = 1; i < bufLen; i++) tmp[i - 1] = tmp[i];
                    bufLen -= 1;
                    continue;
                }
                int expLen = tmp[3] + 4;
                if (waitLen != expLen) {
                    waitLen = expLen;
                    continue;
                }
                if (bufLen < expLen) {
                    if (msNow() - start > timeoutMs) { result = -6; goto rx_done; }
                    continue;
                }
                /* 校验 */
                uint8_t chk = 0;
                for (int i = 2; i < expLen - 1; i++) chk += tmp[i];
                chk = (uint8_t)(~chk);
                if (tmp[expLen - 1] == chk) {
                    result = 0;
                    // printPacket("RX", tmp, expLen);
                    /* 检查 WRITE/READ 命令应答中的错误码 (第5字节) */
                    if (expLen >= 6 && tmp[4] != 0) {
                        printf("  [FT Servo] *** 舵机错误码: %d (cmd rejected!) ***\n", tmp[4]);
                    }
                    if (rx && rxLen) {
                        for (int i = 0; i < expLen; i++) rx[i] = tmp[i];
                        *rxLen = expLen;
                    }
                    goto rx_done;
                } else {
                    /* 校验失败，丢弃首字节 */
                    for (int i = 1; i < bufLen; i++) tmp[i - 1] = tmp[i];
                    bufLen -= 1;
                    continue;
                }
            } else {
                /* 同步到帧头 */
                for (int i = hdrIdx; i < bufLen; i++) tmp[i - hdrIdx] = tmp[i];
                bufLen -= hdrIdx;
                continue;
            }
        }
        if (msNow() - start > timeoutMs) { result = -6; goto rx_done; }
    }

rx_done:
    // if (result != 0)
    //     printf("  [FT Servo] 警告: 无响应 result=%d (got=%d bytes)\n", result, bufLen);
    return result;
}

bool FtServo::ping() {
    //printf("  [FT Servo] Ping ID=%d\n", id_);
    return sendPacket(id_, INST_PING, NULL, 0, NULL, NULL) == 0;
}

bool FtServo::enableTorque() {
    uint8_t params[2] = {SCSCL_TORQUE_ENABLE, 1};
    //printf("  [FT Servo] 启用扭矩 ID=%d\n", id_);
    return sendPacket(id_, INST_WRITE, params, 2, NULL, NULL) == 0;
}

bool FtServo::disableTorque() {
    uint8_t params[2] = {SCSCL_TORQUE_ENABLE, 0};
    //printf("  [FT Servo] 关闭扭矩 ID=%d\n", id_);
    return sendPacket(id_, INST_WRITE, params, 2, NULL, NULL) == 0;
}

bool FtServo::setPosition(uint16_t pos, uint16_t time_ms, uint16_t speed) {
    uint8_t params[7];
    params[0] = SCSCL_GOAL_POSITION_L;
    params[1] = (uint8_t)(pos & 0xFF);       /* lo8 */
    params[2] = (uint8_t)((pos >> 8) & 0xFF); /* hi8 */
    params[3] = (uint8_t)(time_ms & 0xFF);
    params[4] = (uint8_t)((time_ms >> 8) & 0xFF);
    params[5] = (uint8_t)(speed & 0xFF);
    params[6] = (uint8_t)((speed >> 8) & 0xFF);
    // printf("  [FT Servo] WritePos ID=%d POS=%d TIME=%d SPEED=%d\n",
    //        id_, pos, time_ms, speed);
    return sendPacket(id_, INST_WRITE, params, 7, NULL, NULL) == 0;
}

bool FtServo::getPosition(uint16_t& pos) {
    uint8_t params[2] = {SCSCL_PRESENT_POSITION_L, 2};
    uint8_t rx[260]; int rxLen = 0;
    int r = sendPacket(id_, INST_READ, params, 2, rx, &rxLen);
    if (r == 0 && rxLen >= 8) {
        pos = (uint16_t)rx[5] | ((uint16_t)rx[6] << 8);
        return true;
    }
    return false;
}

bool FtServo::getCurrent(uint16_t& current) {
    uint8_t params[2] = {SCSCL_PRESENT_CURRENT_L, 2};
    uint8_t rx[260]; int rxLen = 0;
    int r = sendPacket(id_, INST_READ, params, 2, rx, &rxLen);
    if (r == 0 && rxLen >= 8) {
        current = (uint16_t)rx[5] | ((uint16_t)rx[6] << 8);
        return true;
    }
    return false;
}

void FtServo::servo_pos_cmd(int id, float pos) {
    setId(id);
    float pos_set = FT_CENTER_POS + pos* 2048.0/180.0;
    setPosition(pos_set, 500, FT_SERVO_SPEED_MAX);
}

/* 反馈电流(原始值) → 扭矩(N·m): tau = current * 6.5mA/LSB * Kt */
float FtServo::currentToTorque(uint16_t current) {
    return (float)current * (FT_CURRENT_LSB_MA / 1000.0f) * FT_KT_NM_PER_A;
}

/* 位置/扭矩反馈: 位置读取成功返回 true 并写入出参(失败时出参保持原值; 电流幅值无方向) */
bool FtServo::servo_fb_cmd(int id, float* pos_q, float* torque){
    uint16_t pos = 0;
    uint16_t current = 0;
    bool pos_ok = false;
    setId(id);
    if (getPosition(pos)) {
        pos_ok = true;
        if (pos_q)
            *pos_q = (float)(pos-FT_CENTER_POS)*180.0/2048.0;
    }
    if (getCurrent(current) && torque)
        *torque = currentToTorque(current);
    //printf("  [FT Servo] ID=%d POS=%d current=%d tau=%.3fNm\n",
    //       id, pos, current, (double)currentToTorque(current));
    return pos_ok;
}

int FtServo::servo_ping_cmd(int id) {
    setId(id);
    if (!ping()) {
        printf("[FT Servo] Ping 失败 ID=%d\n", id);
        return 0;
    }else{
        printf("[FT Servo] Ping 成功 ID=%d\n", id);
        return 1;
    }
}

void FtServo::servo_power_cmd(int id,int en) {
    setId(id);
    if(en==1)
        enableTorque();
    else
        disableTorque();
}

void *Thread_FT_Servo(void *) {
    int en_reg = -1;
    printf("\n[FT Servo] 线程启动 ========================\n");

    /* 初始化舵机（同一串口，通过 setId 切换目标） */
    FtServo servo(FT_SERVO_DEFAULT_PORT, FT_SERVO_DEFAULT_BAUDRATE, FT_SERVO_DEFAULT_ID_1);

    if (!servo.open()) {
        printf("[FT Servo] 串口打开失败，线程退出\n");
        return NULL;
    }

    /* --- 检查舵机 复位--- */
    for(int i = 1; i < 3; i++){
        motor_chassis[3][i].param.connect = servo.servo_ping_cmd(i);
        usleep(5*1000);
        if(motor_chassis[3][i].param.connect==1){
            servo.servo_power_cmd(i, 0);//disable
            usleep(5*1000);
        }
    }

    printf("[FT Servo] Reset Done========\n");
    float sin_t=0;
    float q_reg[10] = {0.0f};      /* 每关节上次反馈角度(°), 用于微分求速度 */
    long long t_reg[10] = {0};     /* 每关节上次反馈时间戳(ms) */
    while (1) {
        if(en_reg != motor_chassis[3][0].en_cmd || motor_chassis[3][0].en_cmd == 0){
            for(int i = 1; i < 3; i++){
                servo.servo_power_cmd(i, motor_chassis[3][0].en_cmd);//enable
                usleep(2*1000);
            }
        }

        sin_t+=0.04;
        for(int i = 1; i < 3; i++){
            if(motor_chassis[3][i].param.connect==1){
                motor_chassis[3][i].param.loss_cnt = 0;
                if ( motor_chassis[3][0].en_cmd==1) {
                    servo.servo_pos_cmd(i, motor_chassis[3][i].set_q + sin(sin_t)*45.0*0);
                    usleep(2*1000);
                }
                float q = 0.0f, tau = 0.0f;   /* 反馈: 角度(°) / 扭矩(N·m) */
                if (servo.servo_fb_cmd(i, &q, &tau)) {
                    long long t_ms = msNow();
                    float dt = (t_ms - t_reg[i]) * 0.001f;          /* 秒 */
                    if (t_reg[i] != 0 && dt > 0.001f) {
                        float dq = q - q_reg[i];
                        if (dq > 180.0f)       dq -= 360.0f;        /* 跨 ±180° 边界时取最短方向 */
                        else if (dq < -180.0f) dq += 360.0f;
                        motor_chassis[3][i].qd_now =
                            motor_chassis[3][i].qd_now_flt = dq / dt;   /* 度/秒 */
                    }
                    q_reg[i] = q;
                    t_reg[i] = t_ms;
                    motor_chassis[3][i].q_now = motor_chassis[3][i].q_now_flt = q;
                    motor_chassis[3][i].t_now = motor_chassis[3][i].t_now_flt = tau;
                }
                usleep(2*1000);
            }
        }
        en_reg=motor_chassis[3][0].en_cmd;
        usleep(2*1000);
    }

    servo.close();
    return NULL;
}