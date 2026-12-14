#pragma once
/**
 * @file mujoco_sim_thread.h
 * @brief MuJoCo 仿真线程 — 替换 CAN 通信，与 motor_chassis 完全对接
 *
 * 编译: cmake -DSIM=ON -DSIM_ROBOT=<robot> ..
 * 运行: 与正常硬件程序相同，Thread_MuJoCo 替换 Thread_CAN
 *
 * 数据流:
 *   控制端 → 共享内存 → spi_tx → motor_data_convert() → motor_chassis[ch][j].set_q
 *                                                                    ↓
 *                                                          Thread_MuJoCo 读取
 *                                                                    ↓
 *                                                          MuJoCo mj_step()
 *                                                                    ↓
 *                                              motor_chassis[ch][j].q_now / qd_now / t_now
 *                                                                    ↓
 *                                              motor_data_convert() → spi_rx → 控制端
 */

#include "base_struct.h"

#ifdef SIM

// MuJoCo 仿真线程入口 (替换 Thread_CAN)
void *Thread_MuJoCo(void *);

// 仿真配置
struct MuJoCoSimConfig {
    char xml_path[512];       // MJCF 模型文件路径
    int  use_viewer;          // 是否打开可视化窗口 (0/1)
    float sim_dt;             // 仿真步长 (s), 默认 0.002
    int   real_time_factor;   // 实时倍率, 1=实时, 0=不限
    float init_height;        // 机器人初始基座高度 (m), 缺省取 robot_config.h 的 INIT_HEIGHT
};

// 从 YAML 读取仿真配置
int mujoco_config_read(MuJoCoSimConfig *cfg);

#endif // SIM
