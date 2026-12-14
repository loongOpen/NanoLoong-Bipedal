// diag_log.h — 轻量异步诊断日志器（只加诊断，不改任何控制/计时/保护行为）
//
// 设计目标：实时路径只做 clock_gettime + 越阈/翻转判定 + 无锁填槽，
//          绝不做 malloc / 格式化 / IO；后台低优先级线程批量落盘。
// hardware 与 control 两个独立仓库各放一份完全同构的文件。
#ifndef DIAG_LOG_H
#define DIAG_LOG_H

#include <stdint.h>

// ── 诊断阈值（独立宏，#ifndef 可被 -D 覆盖；仅决定是否打印，不影响控制行为）──
#ifndef DIAG_RX_DT_S
#define DIAG_RX_DT_S   0.05   // 接收/循环间隔突增阈值(s)
#endif
#ifndef DIAG_CLK_JUMP_S
#define DIAG_CLK_JUMP_S 0.02  // 墙钟与单调差背离阈值(s)——暴露系统校时
#endif
#ifndef DIAG_SYS_DT_S
#define DIAG_SYS_DT_S  0.02   // 进程循环 sys_dt 突增阈值(s)
#endif

// ── 日志来源 ──
enum DiagSource {
    SRC_HW_CAN  = 0,   // hardware CAN 收包线程
    SRC_HW_MAIN = 1,   // hardware Thread_CAN / 电机状态
    SRC_HW_MEM  = 2,   // hardware 共享内存线程
    SRC_CTL_MEM = 3,   // control  共享内存线程
    SRC_CTL_SFM = 4,   // control  运动控制保护
};

// ── 事件类型 ──
enum DiagEvent {
    EV_RX_DT_SPIKE     = 0,   // CAN 接收间隔突增
    EV_CLK_JUMP        = 1,   // 墙钟跳变（wall 与 mono 背离）
    EV_MOTOR_OFFLINE   = 2,   // 单电机 connect 1->0
    EV_MOTOR_ONLINE    = 3,   // 单电机 connect 0->1
    EV_DRI_CONNECT_CHANGE = 4, // CAN 总状态 dri_connect 翻转
    EV_MEM_TIMEOUT     = 5,   // 共享内存交换超时（跨越 mem_loss_cnt>1）
    EV_MEM_RECOVER     = 6,   // 共享内存恢复
    EV_PROTECT_TRIG    = 7,   // safe_check 触发（0->1 边沿）
    EV_PROTECT_ENTER   = 8,   // 进入 robot_protect 保护
    EV_DISABLE_POWER   = 9,   // 断使能分支
    EV_EN_ON           = 10,  // 上使能
    EV_FINAL_EN_OFF    = 11,  // 最终电机使能命令 1->0
};

// ── 保护触发原因位（可并存，全部记录）──
enum DiagReasonBits {
    RSN_ATT_BIG        = 1 << 0, // 姿态超限
    RSN_MOTOR_LOSS     = 1 << 1, // 掉电机
    RSN_IMU_LOSS       = 1 << 2, // IMU 丢失
    RSN_CONNECT_DVI0   = 1 << 3, // connect_dvi==0
    RSN_KEY_UD         = 1 << 4, // 遥控关机 key_ud 边沿
    RSN_SBUS_OFF       = 1 << 5, // SBUS 断电
    RSN_ROBOT_PROTECT  = 1 << 6, // robot_protect
};

// ── 定长记录（约 104B，环形缓冲 N=8192 → ~830KB/进程）──
typedef struct {
    uint32_t seq;       // 发布序号（seqlock：== 全局写号+1 表示已提交）
    int64_t  mono_us;   // CLOCK_MONOTONIC(us)——同机三进程可比，用作对齐基准
    int64_t  wall_us;   // CLOCK_REALTIME(us)
    int32_t  source;    // DiagSource
    int32_t  event;     // DiagEvent
    int32_t  chan;      // CAN/内存通道；DRI 事件复用为旧值
    int32_t  motor;     // 电机索引；DRI 事件复用为新值
    int32_t  aux;       // 附加标志（clk_jump/role/en/reason_mask 等，按 event 释义）
    double   rx_dt;     // 被测间隔：sys_dt/rx_dt/pitch 等
    double   mono_dt;   // 单调时间差 / 或第二 float 量
    double   wall_dt;   // 墙钟时间差 / 或第三 float 量
    int64_t  v0;        // 整数量：cnt/loss/flag/打包字节 等（按 event 释义）
    int64_t  v1;
    int64_t  v2;
} DiagRecord;

// ── 字节打包/解包辅助（保护快照把多个离散量塞进一个 int64 的 8 字节）──
#define DIAG_PACK8(b0,b1,b2,b3,b4,b5,b6,b7) (                 \
    ((int64_t)(b0) & 0xFF)        | (((int64_t)(b1) & 0xFF) << 8)  |  \
    (((int64_t)(b2) & 0xFF) << 16) | (((int64_t)(b3) & 0xFF) << 24) |  \
    (((int64_t)(b4) & 0xFF) << 32) | (((int64_t)(b5) & 0xFF) << 40) |  \
    (((int64_t)(b6) & 0xFF) << 48) | (((int64_t)(b7) & 0xFF) << 56))
#define DIAG_BYTE0(x) ((int)((x) & 0xFF))
#define DIAG_BYTE1(x) ((int)(((x) >> 8)  & 0xFF))
#define DIAG_BYTE2(x) ((int)(((x) >> 16) & 0xFF))
#define DIAG_BYTE3(x) ((int)(((x) >> 24) & 0xFF))
#define DIAG_BYTE4(x) ((int)(((x) >> 32) & 0xFF))
#define DIAG_BYTE5(x) ((int)(((x) >> 40) & 0xFF))
#define DIAG_BYTE6(x) ((int)(((x) >> 48) & 0xFF))
#define DIAG_BYTE7(x) ((int)(((x) >> 56) & 0xFF))

// 初始化：在 exe 目录下建 <subdir>/diag_<role>.log，起后台写线程。幂等。
void diag_init(const char* subdir, const char* role);

// 取当前单调/墙钟时间(us)。NULL 表示不需要。
void diag_now(int64_t* mono_out, int64_t* wall_out);

// 抢占槽位并填一条记录（无锁、无 malloc、无格式化、无 IO）。
void diag_emit(int source, int event, int chan, int motor, int aux,
               double rx_dt, double mono_dt, double wall_dt,
               int64_t v0, int64_t v1, int64_t v2);

#endif // DIAG_LOG_H
