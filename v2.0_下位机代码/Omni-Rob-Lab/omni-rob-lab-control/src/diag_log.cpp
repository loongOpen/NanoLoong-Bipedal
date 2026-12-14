// diag_log.cpp — 轻量异步诊断日志器实现
//
// 实时路径：diag_emit 只做 2 次 clock_gettime + atomic 抢槽 + 填字段 + release 发布。
//          无锁、无 malloc、无格式化、无 IO。
// 后台线程：SCHED_OTHER 低优先级，每 ~200ms 扫描已提交槽位，批量 fwrite，每轮最多 fflush 一次。
#include "diag_log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <pthread.h>
#include <sched.h>
#include <atomic>
#include <string>

// getExecutablePath 定义在 global_config.cpp(hardware)/robot_param.cpp(control)，链接可见。
// 此处前向声明以避免把 yaml-cpp 依赖引入本文件。
std::string getExecutablePath(void);

#define DIAG_RING_N 8192   // 必须是 2 的幂

static DiagRecord            g_ring[DIAG_RING_N];           // 静态零初始化：seq=0
static std::atomic<uint64_t> g_wpos{0};                     // 全局写计数器
static volatile int          g_inited = 0;
static FILE*                 g_fp = nullptr;

// ── 时间 ──
void diag_now(int64_t* mono_out, int64_t* wall_out)
{
    struct timespec ts;
    if (mono_out)
    {
        clock_gettime(CLOCK_MONOTONIC, &ts);
        *mono_out = (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
    }
    if (wall_out)
    {
        clock_gettime(CLOCK_REALTIME, &ts);
        *wall_out = (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
    }
}

// ── 抢占槽位并填充（seqlock 发布）──
void diag_emit(int source, int event, int chan, int motor, int aux,
               double rx_dt, double mono_dt, double wall_dt,
               int64_t v0, int64_t v1, int64_t v2)
{
    if (!g_inited)
        return;
    uint64_t idx = g_wpos.fetch_add(1, std::memory_order_relaxed);
    DiagRecord* r = &g_ring[idx & (DIAG_RING_N - 1)];

    int64_t mono_us, wall_us;
    diag_now(&mono_us, &wall_us);
    r->mono_us = mono_us;
    r->wall_us = wall_us;
    r->source  = source;
    r->event   = event;
    r->chan    = chan;
    r->motor   = motor;
    r->aux     = aux;
    r->rx_dt   = rx_dt;
    r->mono_dt = mono_dt;
    r->wall_dt = wall_dt;
    r->v0      = v0;
    r->v1      = v1;
    r->v2      = v2;
    // release 发布：消费端 acquire 读 seq==idx+1 时，上面所有字段可见
    __atomic_store_n(&r->seq, (uint32_t)(idx + 1), __ATOMIC_RELEASE);
}

// ── 来源/事件名 ──
static const char* diag_src_name(int s)
{
    switch (s)
    {
        case SRC_HW_CAN:  return "HW-CAN";
        case SRC_HW_MAIN: return "HW-MAIN";
        case SRC_HW_MEM:  return "HW-MEM";
        case SRC_CTL_MEM: return "CTL-MEM";
        case SRC_CTL_SFM: return "CTL-SFM";
        default:          return "?";
    }
}
static const char* diag_ev_name(int e)
{
    switch (e)
    {
        case EV_RX_DT_SPIKE:        return "RX_DT_SPIKE";
        case EV_CLK_JUMP:           return "CLK_JUMP";
        case EV_MOTOR_OFFLINE:      return "MOTOR_OFFLINE";
        case EV_MOTOR_ONLINE:       return "MOTOR_ONLINE";
        case EV_DRI_CONNECT_CHANGE: return "DRI_CONNECT_CHANGE";
        case EV_MEM_TIMEOUT:        return "MEM_TIMEOUT";
        case EV_MEM_RECOVER:        return "MEM_RECOVER";
        case EV_PROTECT_TRIG:       return "PROTECT_TRIG";
        case EV_PROTECT_ENTER:      return "PROTECT_ENTER";
        case EV_DISABLE_POWER:      return "DISABLE_POWER";
        case EV_EN_ON:              return "EN_ON";
        case EV_FINAL_EN_OFF:       return "FINAL_EN_OFF";
        default:                    return "?";
    }
}

// ── 把一条记录格式化成一行 key=value ──
// 每行至少含 mono_us / wall_us / source / event；其余按 event 释义字段。
static int diag_format(const DiagRecord* r, char* buf, int cap)
{
    int n = snprintf(buf, cap,
        "mono_us=%lld wall_us=%lld source=%s event=%s",
        (long long)r->mono_us, (long long)r->wall_us,
        diag_src_name(r->source), diag_ev_name(r->event));
    if (n < 0 || n >= cap)
        return (n < 0) ? 0 : cap - 1;
    char* p = buf + n;
    int rem = cap - n;

    switch (r->event)
    {
        case EV_RX_DT_SPIKE:
        case EV_CLK_JUMP:
            // chan/motor/rx_dt/mono_dt/wall_dt 标准语义；aux=clk_jump 标志；v0=收包计数
            snprintf(p, rem,
                " chan=%d motor=%d rx_dt=%.6f mono_dt=%.6f wall_dt=%.6f clk_jump=%d cnt=%lld",
                r->chan, r->motor, r->rx_dt, r->mono_dt, r->wall_dt,
                r->aux, (long long)r->v0);
            break;
        case EV_MOTOR_OFFLINE:
            // rx_dt=sys_dt, mono_dt=loss_before, wall_dt=loss_after
            // v0=mono_since_valid_us, aux=en_cmd, v1=dri_connect, v2=mem_connect
            snprintf(p, rem,
                " chan=%d motor=%d sys_dt=%.6f loss_before=%.6f loss_after=%.6f "
                "mono_since_valid_us=%lld en_cmd=%d dri_connect=%lld mem_connect=%lld",
                r->chan, r->motor, r->rx_dt, r->mono_dt, r->wall_dt,
                (long long)r->v0, r->aux, (long long)r->v1, (long long)r->v2);
            break;
        case EV_MOTOR_ONLINE:
            // rx_dt=sys_dt, mono_dt=离线时长(s), v0=loss_cnt, aux=en_cmd
            snprintf(p, rem,
                " chan=%d motor=%d sys_dt=%.6f offline_s=%.6f loss_cnt=%.6f en_cmd=%d",
                r->chan, r->motor, r->rx_dt, r->mono_dt,
                (double)r->v0, r->aux);
            break;
        case EV_DRI_CONNECT_CHANGE:
            // chan=old, motor=new, v0..v2=ch0..ch2 err_flag, aux=ch3 err_flag
            snprintf(p, rem,
                " old=%d new=%d err_flag_ch0=%lld err_flag_ch1=%lld "
                "err_flag_ch2=%lld err_flag_ch3=%d",
                r->chan, r->motor, (long long)r->v0, (long long)r->v1,
                (long long)r->v2, r->aux);
            break;
        case EV_MEM_TIMEOUT:
        case EV_MEM_RECOVER:
            // rx_dt=sys_dt, mono_dt=loss_before, wall_dt=loss_after
            // v0=握手 flag, v1=mono_since_exchange_us, aux=en_before；en_after 固定 0(超时)
            snprintf(p, rem,
                " role=%s sys_dt=%.6f loss_before=%.6f loss_after=%.6f flag=%lld "
                "mono_since_exchange_us=%lld en_before=%d",
                (r->source == SRC_CTL_MEM) ? "CTL" : "HW",
                r->rx_dt, r->mono_dt, r->wall_dt,
                (long long)r->v0, (long long)r->v1, r->aux);
            break;
        case EV_PROTECT_TRIG:
        case EV_PROTECT_ENTER:
        case EV_DISABLE_POWER:
        case EV_EN_ON:
            // 保护/使能快照：aux=reason_mask, rx_dt=pitch, mono_dt=roll, wall_dt=key_ud
            // v1=yaw, v0 打包 8 字节：
            //   [0]connect_dvi [1]robot_protect [2]cnt_online [3]state_gait
            //   [4]gait_mode  [5]en_before     [6]en_after   [7]sbus_off
            snprintf(p, rem,
                " reason_mask=0x%x connect_dvi=%d robot_protect=%d cnt_online=%d "
                "state_gait=%d gait_mode=%d en_before=%d en_after=%d sbus_off=%d "
                "att=[%.3f,%.3f,%.3f] key_ud=%.3f",
                (unsigned)r->aux,
                DIAG_BYTE0(r->v0), DIAG_BYTE1(r->v0), DIAG_BYTE2(r->v0),
                DIAG_BYTE3(r->v0), DIAG_BYTE4(r->v0), DIAG_BYTE5(r->v0),
                DIAG_BYTE6(r->v0), DIAG_BYTE7(r->v0),
                r->rx_dt, r->mono_dt, (double)r->v1 / 1000.0, r->wall_dt);
            break;
        case EV_FINAL_EN_OFF:
            // 最终电机使能 1->0：control_en=spi_tx.en_motor(aux bit0), mem_connect/v1,
            // dri_connect/v2, force_protect/aux bit1; en_cmd=chan; 反馈 param.connect/motor
            snprintf(p, rem,
                " chan=%d motor=%d en_cmd=%d control_en=%d mem_connect=%lld "
                "dri_connect=%lld force_protect=%d fb_connect=%d fb_err_flag=%lld",
                r->chan, r->motor,
                DIAG_BYTE0((int64_t)r->aux) , DIAG_BYTE1((int64_t)r->aux),
                (long long)r->v0, (long long)r->v1,
                (r->aux >> 8) & 0xFF, DIAG_BYTE0(r->v2), (long long)(r->v2 >> 8));
            break;
        default:
            snprintf(p, rem,
                " chan=%d motor=%d aux=%d rx_dt=%.6f mono_dt=%.6f wall_dt=%.6f "
                "v0=%lld v1=%lld v2=%lld",
                r->chan, r->motor, r->aux, r->rx_dt, r->mono_dt, r->wall_dt,
                (long long)r->v0, (long long)r->v1, (long long)r->v2);
            break;
    }
    // 追加换行
    int used = (int)strlen(buf);
    if (used < cap - 1)
    {
        buf[used] = '\n';
        buf[used + 1] = '\0';
        used += 1;
    }
    return used;
}

// ── 后台写线程 ──
static void* diag_writer(void*)
{
    // 低优先级、SCHED_OTHER，绝不抢占实时线程
    struct sched_param sp;
    sp.sched_priority = 0;
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);

    uint64_t rpos = 0;
    char line[512];
    while (1)
    {
        int emitted = 0;
        // 顺序扫描：遇到第一个未提交的槽位即停止，保证按 seq 顺序落盘
        while (emitted < DIAG_RING_N)
        {
            DiagRecord* r = &g_ring[rpos & (DIAG_RING_N - 1)];
            uint32_t want = (uint32_t)(rpos + 1);
            uint32_t got = __atomic_load_n(&r->seq, __ATOMIC_ACQUIRE);
            if (got != want)
                break;
            int len = diag_format(r, line, sizeof(line));
            if (len > 0 && g_fp)
                fwrite(line, 1, len, g_fp);
            rpos++;
            emitted++;
        }
        if (g_fp && emitted > 0)
            fflush(g_fp);   // 每轮最多刷盘一次，绝不逐事件刷
        usleep(200000);     // ~200ms
    }
    return NULL;
}

// ── 初始化 ──
void diag_init(const char* subdir, const char* role)
{
    if (g_inited)
        return;

    std::string dir = getExecutablePath() + "/" + subdir;
    mkdir(dir.c_str(), 0755);
    std::string file = dir + "/diag_" + role + ".log";
    g_fp = fopen(file.c_str(), "a");   // 追加，保留历史；无缓冲由后台线程按轮 flush
    if (!g_fp)
        printf("diag_init: fopen fail %s\n", file.c_str());

    g_inited = 1;   // 先置位再起线程，允许 emit 立刻生效

    pthread_t th;
    if (pthread_create(&th, NULL, diag_writer, NULL) == 0)
        pthread_detach(th);

    if (g_fp)
    {
        int64_t mono, wall;
        diag_now(&mono, &wall);
        fprintf(g_fp, "# diag init role=%s mono_us=%lld wall_us=%lld\n",
                role, (long long)mono, (long long)wall);
        fflush(g_fp);
    }
}
