#ifndef _FT_SERVO_H_
#define _FT_SERVO_H_

#include <stdint.h>
#include <string>


/* 寄存器（SCSCL 标准，End=0 小端模式） */
#define SCSCL_TORQUE_ENABLE         40   /* R/W, 1 字节, 0/1 */
#define SCSCL_GOAL_POSITION_L       42   /* R/W, 2 字节 */
#define SCSCL_PRESENT_POSITION_L    56   /* R, 2 字节 */
#define SCSCL_PRESENT_CURRENT_L     69   /* R, 2 字节 */

/* 指令 */
#define INST_PING       1
#define INST_READ       2
#define INST_WRITE      3
#define BROADCAST_ID    0xFE

/* 默认参数 */
#define FT_SERVO_DEFAULT_PORT       "/dev/ttyUSB_FT"
// #define FT_SERVO_DEFAULT_PORT       "/dev/ttyUSB1"
#define FT_SERVO_DEFAULT_BAUDRATE   1000000
/* 两个舵机镜像对称安装（2号反装），代码数值反相、物理运动对称 */
/* 实测确认：先动的手是右手 = 舵机1；左手 = 舵机2 */
#define FT_SERVO_DEFAULT_ID_1       1       /* 右手舵机 ID（先动/挥舞的手） */
#define FT_SERVO_DEFAULT_ID_2       2       /* 左手舵机 ID */

/* 舵机控制可调参数（硬编码默认值，后续可改为 YAML） */
#define FT_CENTER_POS     2048    /* 中位（水平） */
/* 初始/休息位置（手臂贴着身子，即摆动幅度外的静止点）
 * 舵机1=2048-600=1448，舵机2镜像=2048+600=2648 */
#define FT_REST_POS_1     (FT_CENTER_POS - FT_WAVE_AMPLITUDE)   /* 1448 */
#define FT_REST_POS_2     (FT_CENTER_POS + FT_WAVE_AMPLITUDE)   /* 2648 */
#define FT_MOVE_TIME      200     /* 运动时间 (ms) */
/* 速度必须 ≥ 波形最大角速度 幅度*π/周期，否则舵机追不上目标点（振幅变小、速度被限死）。
 * 3142 ≈ π×1000，另加 20% 余量，随周期/幅度自动匹配；
 * 但不得超过舵机硬件安全上限 FT_SERVO_SPEED_MAX，否则会报错误码拒收指令 */
#define FT_SERVO_SPEED_MAX  3000    /* 舵机安全速度上限 (counts/s)，实测 6032 报错 */
#define FT_MOVE_SPEED_RAW   ((FT_WAVE_AMPLITUDE) * 3142 / (FT_WAVE_PERIOD_MS) * 12 / 10)
#define FT_MOVE_SPEED       ((FT_MOVE_SPEED_RAW > FT_SERVO_SPEED_MAX) \
                             ? FT_SERVO_SPEED_MAX : FT_MOVE_SPEED_RAW)
#define FT_THREAD_PERIOD  40000   /* 线程周期 40ms (25Hz) */

/* 企鹅摆手参数（固定幅度、固定周期，有速度即摆；左右交替、不超水平） */
#define FT_WAVE_AMPLITUDE       800     /* 下摆深度（相对水平 2048 偏移 800，约 80°） */
#define FT_WAVE_PERIOD_MS       800     /* 完整摆动周期 (ms)，越小摆得越快 */
#define FT_FADE_MS              1000    /* 摆动淡入/淡出时间 (ms)，丝滑启停 */

/* A键单手挥舞：在水平 0°~60° 之间摆动（头旁边挥舞）。
 * 舵机1 数值越大越靠水平上方；10 counts ≈ 1°（实测初始位偏移 600 ≈ 60°）。
 * A 键循环切换：1次=单手挥舞，2次=双手挥舞，3次=停止 */
#define FT_A_WAVE_LOW_DEG   0       /* 挥舞下沿：水平位置 */
#define FT_A_WAVE_HIGH_DEG  60      /* 挥舞上沿：水平上方 60° */
#define FT_A_WAVE_LOW       (FT_CENTER_POS + FT_A_WAVE_LOW_DEG * 10)    /* 2048 */
#define FT_A_WAVE_HIGH      (FT_CENTER_POS + FT_A_WAVE_HIGH_DEG * 10)   /* 2648 */

/* A键第2次 双手挥舞：两臂同时在水平 0°~60° 之间对称挥舞，同相同步。
 * 逻辑与 A 键单手完全同构：舵机1 向上=数值增大，舵机2 镜像安装向上=数值减小 */
#define FT_BOTH_WAVE_LOW_1   FT_CENTER_POS                              /* 舵机1 下沿: 水平 2048 */
#define FT_BOTH_WAVE_HIGH_1  (FT_CENTER_POS + FT_A_WAVE_HIGH_DEG * 10)  /* 舵机1 上沿: 2648 */
#define FT_BOTH_WAVE_LOW_2   FT_CENTER_POS                              /* 舵机2 下沿: 水平 2048 */
#define FT_BOTH_WAVE_HIGH_2  (FT_CENTER_POS - FT_A_WAVE_HIGH_DEG * 10)  /* 舵机2 上沿: 1448 (向上=减小) */

/* 触发阈值（带迟滞：进入高阈值、退出低阈值，
 * 避免速度在阈值附近抖动时反复进出、只摆半个周期） */
#define FT_SPEED_THRESHOLD      0.05f   /* 进入摆动的最低速度 */
#define FT_SPEED_THRESHOLD_EXIT 0.02f   /* 已摆动时，速度低于此值才退出 */

/* ---------- 反馈电流 → 输出扭矩换算 ----------
 * 电流寄存器(地址69): 单位 6.5mA/LSB, 满量程 500*6.5mA=3250mA, 只反映电流幅值(不区分方向)
 * 串行舵机带载输出扭矩近似 ∝ 电流, 比例常数按规格书堵转参数标定:
 *   Kt = 堵转扭矩 / 堵转电流
 * 以 12V STS3215 为例: 堵转 30kg·cm(=2.94N·m) / 2.7A → Kt ≈ 1.09 N·m/A
 * 换型号/电压档只需改下面三个宏; 如需更准可实测标定(挂砝码读电流) */
#define FT_CURRENT_LSB_MA    6.5f     /* 电流最小刻度 (mA/LSB) */
#define FT_STALL_TORQUE_NM   2.94f    /* 堵转扭矩 (N·m) @ 额定电压 */
#define FT_STALL_CURRENT_A   2.7f     /* 堵转电流 (A) @ 额定电压 */
#define FT_KT_NM_PER_A       (FT_STALL_TORQUE_NM / FT_STALL_CURRENT_A)  /* 扭矩常数 ≈1.09 N·m/A */

class FtServo {
public:
    FtServo(const char* port, int baudrate, uint8_t servo_id);
    ~FtServo();

    bool open();
    void close();
    bool isOpen() const { return fd_ >= 0; }

    void setId(uint8_t id) { id_ = id; }
    uint8_t getId() const { return id_; }

    bool ping();
    bool enableTorque();
    bool disableTorque();
    bool setPosition(uint16_t pos, uint16_t time_ms, uint16_t speed);
    bool getPosition(uint16_t& pos);
    bool getCurrent(uint16_t& current);
    
    //
    void servo_pos_cmd(int id, float pos);
    int servo_ping_cmd(int id);
    void servo_power_cmd(int id,int en);
    /* 位置/扭矩反馈: 成功写入出参并返回 true, 失败返回 false(出参保持原值) */
    bool servo_fb_cmd(int id, float* pos_q = nullptr, float* torque = nullptr);
    /* 电流原始值 → 扭矩(N·m): tau = current * 6.5mA/LSB * Kt */
    static float currentToTorque(uint16_t current);
private:
    int sendPacket(uint8_t id, uint8_t inst,
                   const uint8_t* params, uint8_t paramLen,
                   uint8_t* rx, int* rxLen);

    int fd_;
    std::string port_;
    int baudrate_;
    uint8_t id_;
};

/* 舵机控制线程：有速度即固定摆手（25Hz） */
void *Thread_FT_Servo(void *);

#endif /* _FT_SERVO_H_ */
