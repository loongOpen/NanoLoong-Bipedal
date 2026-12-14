/**
 * @file mujoco_sim_thread.cpp
 * @brief MuJoCo 仿真线程实现 (通用) — 与 motor_chassis 完全对接
 *
 * 本线程替换 Thread_CAN，从 motor_chassis 读取控制指令(set_q/kp/kd/set_t)，
 * 驱动 MuJoCo 仿真，并将仿真结果(q_now/qd_now/t_now + IMU)写回 motor_chassis。
 *
 * 机器人特定配置通过 robot_config.h 提供:
 *   MJ_JOINT_NAMES, MJ_ACTUATOR_NAMES, HOME_JOINT_POS, INIT_HEIGHT,
 *   FREE_JOINT_NAME, ACCEL_SENSOR_NAME, ACT_TO_CAN_CH, RC_TURN_IS_QE
 *
 * 其中初始基座高度可由 param_sim.yaml 的 sim_param.init_height 覆盖,
 * 未配置时回退到 robot_config.h 的 INIT_HEIGHT。
 *
 * 编译: cmake -DSIM=ON -DSIM_ROBOT=<robot> ..
 */

#include "base_struct.h"

#ifdef SIM

#include "mujoco_sim_thread.h"

#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <pthread.h>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <chrono>
#include <yaml-cpp/yaml.h>

#include "spi_node.h"
#include "imu_cmd.h"
#include "sim_feedback.h"  // mj_sim_state_t, sim_write_feedback, sim_write_imu
#include "sim_control.h"   // sim_read_commands

// ---------------------------------------------------------------------------
// 全局状态 (用于鼠标交互)
// ---------------------------------------------------------------------------
static mjvCamera *g_camera = NULL;
static mjModel *g_model = NULL;
static mjData *g_data = NULL;
static mjvOption *g_option = NULL;
static struct mj_sim_state_t *g_sim = NULL;  // 用于键盘回调访问仿真状态
static double g_last_mouse_x = 0;
static double g_last_mouse_y = 0;
static int g_mouse_button = -1;

// 拖拽扰动功能
static int g_perturb_body = -1;           // 被选中的物体 ID (-1 = 无)
static int g_perturb_geom = -1;           // 被选中的几何体 ID
static double g_last_click_time = 0;      // 上次点击时间 (用于双击检测)
static bool g_perturb_active = false;     // 扰动激活标志
static double g_perturb_force[3] = {0, 0, 0};  // 当前施加的力 (用于可视化)

// 周期推动功能 (按键 L) - 突发脉冲推力
static bool g_periodic_push_active = false;  // 周期推动激活标志
static float g_periodic_push_timer = 0.0f;   // 推力计时器
static float g_periodic_push_impulse_dur = 0.2f;  // 脉冲持续时间 (秒)
static float g_periodic_push_period = 8.0f;  // 推力周期 (秒)
static float g_periodic_push_force_mag = 50.0f;  // 推力幅值 (N)
static double g_push_force[3] = {0, 0, 0};  // 当前推力 (用于可视化)
static double g_push_dir[3] = {1, 0, 0};    // 当前推力方向 (随机)

// 显示模式标志
static bool show_frames = false;       // 显示坐标系
static bool show_contacts = false;     // 显示接触力
static bool show_com = false;          // 显示质心
static bool show_actuators = true;     // 显示执行器
static bool show_tendon = false;       // 显示肌腱
static bool show_joint_labels = false; // 显示关节标签
static bool show_inertia = false;      // 显示惯量椭球
static bool show_robot = true;         // 显示机器人模型
static int render_mode = 0;            // 0=正常, 1=线框, 2=透明
static bool sim_paused = false;        // 仿真暂停标志
static bool sim_suspended = true;      // 悬挂标志 (初始悬挂, 按P释放)

// ---------------------------------------------------------------------------
// 虚拟遥控器 (替代实物遥控器, 通过键盘控制)
// ---------------------------------------------------------------------------
typedef struct {
    int16_t ch[4];
    uint16_t key_state;
} raw_controller_data_t;

extern raw_controller_data_t raw_controller_data;
static bool virtual_rc_active = true;             // 虚拟遥控器默认激活

// 键盘映射: 摇杆 (按住持续输出, 松开回中)
//   W/S → ch[1] (前后, 左摇杆Y)
//   A/D → ch[0] (左右, 左摇杆X)
//   RC_TURN_IS_QE ? Q/E → ch[2] : ←/→ → ch[2] (偏航/转向)
//   RC_TURN_IS_QE ? ↑/↓ → ch[3] : ↑/↓ → ch[2]+ch[3]
//
// 键盘映射: 按键 (key_state 位)
//   1 → bit 0 (A)    2 → bit 1 (B)    3 → bit 3 (X)    4 → bit 4 (Y)
//   5 → bit 5 (Start)  6 → bit 12 (Back)
//   7 → bit 10 (LR/左摇杆按下)
//   8 → bit 6 (UD/方向上)
//   RC_TURN_IS_QE=0 时: Q → bit 14 (LB)   E → bit 15 (RB)

static void sim_update_virtual_rc(GLFWwindow* window)
{
    if (!virtual_rc_active || !window) return;

    const int16_t STICK_VAL = 128;  // 摇杆最大值

    // 摇杆通道 (按住输出, 松开回中)
    raw_controller_data.ch[0] = 0;
    raw_controller_data.ch[1] = 0;
    raw_controller_data.ch[2] = 0;
    raw_controller_data.ch[3] = 0;

    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) raw_controller_data.ch[0] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) raw_controller_data.ch[0] =  STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS) raw_controller_data.ch[1] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) raw_controller_data.ch[1] =  STICK_VAL;

#if RC_TURN_IS_QE
    if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS) raw_controller_data.ch[2] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) raw_controller_data.ch[2] =  STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS) raw_controller_data.ch[3] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS) raw_controller_data.ch[3] =  STICK_VAL;
#else
    if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS) raw_controller_data.ch[2] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS) raw_controller_data.ch[2] =  STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS) raw_controller_data.ch[3] = -STICK_VAL;
    if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS) raw_controller_data.ch[3] =  STICK_VAL;
#endif

    // 按键状态 (key_state 位映射)
    uint16_t ks = 0;
    if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS) ks |= (1 << 0);   // A
    if (glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS) ks |= (1 << 1);   // B
    if (glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS) ks |= (1 << 3);   // X
    if (glfwGetKey(window, GLFW_KEY_4) == GLFW_PRESS) ks |= (1 << 4);   // Y
    if (glfwGetKey(window, GLFW_KEY_5) == GLFW_PRESS) ks |= (1 << 5);   // Start
    if (glfwGetKey(window, GLFW_KEY_6) == GLFW_PRESS) ks |= (1 << 12);  // Back
    if (glfwGetKey(window, GLFW_KEY_7) == GLFW_PRESS) ks |= (1 << 10);  // LR
    if (glfwGetKey(window, GLFW_KEY_8) == GLFW_PRESS) ks |= (1 << 6);   // UD
#if !RC_TURN_IS_QE
    if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS) ks |= (1 << 14);  // LB
    if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS) ks |= (1 << 15);  // RB
#endif

    raw_controller_data.key_state = ks;
}

// 鼠标按键回调
static void mouse_button_callback(GLFWwindow* window, int button, int action, int mods)
{
    if (action == GLFW_PRESS) {
        g_mouse_button = button;
        glfwGetCursorPos(window, &g_last_mouse_x, &g_last_mouse_y);

        // 双击检测 (左键)
        if (button == GLFW_MOUSE_BUTTON_LEFT && g_model && g_data) {
            double current_time = glfwGetTime();
            if (current_time - g_last_click_time < 0.3) {  // 0.3秒内双击
                double mx, my;
                glfwGetCursorPos(window, &mx, &my);
                int width, height;
                glfwGetWindowSize(window, &width, &height);

                int body_id = mj_name2id(g_model, mjOBJ_BODY, "base_link");
                int sel = 0;

                if (body_id >= 0) {
                    if (g_perturb_body == body_id) {
                        g_perturb_body = -1;
                        g_perturb_geom = -1;
                        g_perturb_active = false;
                        printf("[Viewer] Perturb: deselected\n");
                    } else {
                        g_perturb_body = body_id;
                        g_perturb_geom = sel;
                        g_perturb_active = true;
                        const char* body_name = mj_id2name(g_model, mjOBJ_BODY, body_id);
                        printf("[Viewer] Perturb: selected '%s' (body=%d, geom=%d) - drag to apply force\n",
                               body_name ? body_name : "unknown", body_id, sel);
                    }
                }
            }
            g_last_click_time = current_time;
        }
    } else if (action == GLFW_RELEASE) {
        g_mouse_button = -1;
        if (g_perturb_active && g_data && g_perturb_body >= 0) {
            for (int i = 0; i < 6; i++) {
                g_data->xfrc_applied[6 * g_perturb_body + i] = 0;
            }
            g_perturb_force[0] = g_perturb_force[1] = g_perturb_force[2] = 0;
        }
    }
}

// 鼠标移动回调
static void cursor_pos_callback(GLFWwindow* window, double xpos, double ypos)
{
    if (g_mouse_button < 0 || !g_camera) return;

    double dx = xpos - g_last_mouse_x;
    double dy = ypos - g_last_mouse_y;
    g_last_mouse_x = xpos;
    g_last_mouse_y = ypos;

    int width, height;
    glfwGetWindowSize(window, &width, &height);
    if (width == 0 || height == 0) return;

    double nx = dx / width;
    double ny = dy / height;

    // 如果选中物体且按住左键，施加力/力矩
    if (g_perturb_active && g_mouse_button == GLFW_MOUSE_BUTTON_LEFT && g_data && g_perturb_body >= 0) {
        double force_scale = 100.0;
        double torque_scale = 20.0;

        g_perturb_force[0] = -nx * force_scale;
        g_perturb_force[1] = 0;
        g_perturb_force[2] = ny * force_scale;

        g_data->xfrc_applied[6 * g_perturb_body + 0] = g_perturb_force[0];
        g_data->xfrc_applied[6 * g_perturb_body + 1] = g_perturb_force[1];
        g_data->xfrc_applied[6 * g_perturb_body + 2] = g_perturb_force[2];
        g_data->xfrc_applied[6 * g_perturb_body + 3] = 0;
        g_data->xfrc_applied[6 * g_perturb_body + 4] = nx * torque_scale;
        g_data->xfrc_applied[6 * g_perturb_body + 5] = 0;
        return;
    }

    // 正常相机控制
    if (g_mouse_button == GLFW_MOUSE_BUTTON_LEFT) {
        g_camera->azimuth -= nx * 360.0;
        g_camera->elevation -= ny * 180.0;
        if (g_camera->elevation > 89) g_camera->elevation = 89;
        if (g_camera->elevation < -89) g_camera->elevation = -89;
    }
    else if (g_mouse_button == GLFW_MOUSE_BUTTON_RIGHT) {
        g_camera->distance *= (1.0 + ny * 5.0);
        if (g_camera->distance < 0.1) g_camera->distance = 0.1;
        if (g_camera->distance > 100.0) g_camera->distance = 100.0;
    }
    else if (g_mouse_button == GLFW_MOUSE_BUTTON_MIDDLE) {
        g_camera->lookat[0] -= nx * g_camera->distance * 2.0;
        g_camera->lookat[2] += ny * g_camera->distance * 2.0;
    }
}

// 滚轮回调
static void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
    if (!g_camera) return;
    g_camera->distance *= (1.0 - yoffset * 0.1);
    if (g_camera->distance < 0.1) g_camera->distance = 0.1;
    if (g_camera->distance > 100.0) g_camera->distance = 100.0;
}

// 前向声明
static void sim_set_home_state(struct mj_sim_state_t *sim);

// 键盘回调
static void key_callback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    if (action != GLFW_PRESS || !g_option) return;

    switch (key) {
        case GLFW_KEY_F1:
            show_frames = !show_frames;
            g_option->frame = show_frames ? mjFRAME_BODY : mjFRAME_NONE;
            printf("[Viewer] Frames: %s\n", show_frames ? "ON" : "OFF");
            break;
        case GLFW_KEY_F2:
            show_contacts = !show_contacts;
            g_option->flags[mjVIS_CONTACTPOINT] = show_contacts;
            g_option->flags[mjVIS_CONTACTFORCE] = show_contacts;
            printf("[Viewer] Contacts: %s\n", show_contacts ? "ON" : "OFF");
            break;
        case GLFW_KEY_F3:
            show_com = !show_com;
            g_option->flags[mjVIS_COM] = show_com;
            printf("[Viewer] Center of Mass: %s\n", show_com ? "ON" : "OFF");
            break;
        case GLFW_KEY_F4:
            show_actuators = !show_actuators;
            g_option->flags[mjVIS_ACTIVATION] = show_actuators;
            printf("[Viewer] Actuators: %s\n", show_actuators ? "ON" : "OFF");
            break;
        case GLFW_KEY_F5:
            show_tendon = !show_tendon;
            g_option->flags[mjVIS_TENDON] = show_tendon;
            printf("[Viewer] Tendons: %s\n", show_tendon ? "ON" : "OFF");
            break;
        case GLFW_KEY_F6:
            show_joint_labels = !show_joint_labels;
            g_option->flags[mjVIS_JOINT] = show_joint_labels;
            printf("[Viewer] Joint labels: %s\n", show_joint_labels ? "ON" : "OFF");
            break;
        case GLFW_KEY_F7:
            render_mode = (render_mode + 1) % 2;
            if (render_mode == 0) {
                g_option->flags[mjVIS_TRANSPARENT] = 0;
                printf("[Viewer] Render mode: Solid\n");
            } else {
                g_option->flags[mjVIS_TRANSPARENT] = 1;
                printf("[Viewer] Render mode: Transparent\n");
            }
            break;
        case GLFW_KEY_F8:
            show_inertia = !show_inertia;
            g_option->flags[mjVIS_INERTIA] = show_inertia;
            printf("[Viewer] Inertia: %s\n", show_inertia ? "ON" : "OFF");
            break;
        case GLFW_KEY_F9:
            g_option->flags[mjDSBL_GRAVITY] = !g_option->flags[mjDSBL_GRAVITY];
            printf("[Viewer] Gravity: %s\n", g_option->flags[mjDSBL_GRAVITY] ? "OFF" : "ON");
            break;
        case GLFW_KEY_F10:
            show_robot = !show_robot;
            g_option->geomgroup[1] = show_robot;
            printf("[Viewer] Robot mesh: %s\n", show_robot ? "ON" : "OFF");
            break;
        case GLFW_KEY_F11:
            printf("\n=== Viewer Keyboard Shortcuts ===\n");
            printf("  --- Visualization (F-keys) ---\n");
            printf("  F1  - Toggle body frames\n");
            printf("  F2  - Toggle collision/contacts\n");
            printf("  F3  - Toggle center of mass\n");
            printf("  F4  - Toggle actuator visualization\n");
            printf("  F5  - Toggle tendons\n");
            printf("  F6  - Toggle joint labels\n");
            printf("  F7  - Toggle render mode (Solid/Transparent)\n");
            printf("  F8  - Toggle inertia ellipsoids\n");
            printf("  F9  - Toggle gravity\n");
            printf("  F10 - Toggle robot mesh visibility\n");
            printf("  --- Simulation ---\n");
            printf("  J     - Toggle virtual RC\n");
            printf("  P     - Release suspension (drop robot)\n");
            printf("  Space - Pause/Resume simulation\n");
            printf("  L     - Periodic push (random direction)\n");
            printf("  F11   - Show this help\n");
            printf("  Esc   - Close viewer\n");
            printf("  --- Virtual RC (when J enabled) ---\n");
#if RC_TURN_IS_QE
            printf("  WASD  - Left stick (ch0/ch1)\n");
            printf("  Q/E   - Turn (ch2)\n");
            printf("  Arrows - Throttle (ch3)\n");
#else
            printf("  WASD  - Left stick (ch0/ch1)\n");
            printf("  Arrows - Right stick (ch2/ch3)\n");
            printf("  Q/E   - LB/RB\n");
#endif
            printf("  1-8   - Buttons (A/B/X/Y/Start/Back/LR/UD)\n");
            printf("  Mouse: Left=Rotate, Right=Zoom, Middle=Pan, Scroll=Zoom\n");
            printf("=================================\n\n");
            break;
        case GLFW_KEY_J:
            virtual_rc_active = !virtual_rc_active;
#if RC_TURN_IS_QE
            printf("[Viewer] Virtual RC: %s\n", virtual_rc_active ? "ON (WASD=move, QE=turn, arrows=throttle)" : "OFF");
            if (virtual_rc_active) {
                printf("  Joystick: W/S=ch1, A/D=ch0, Q/E=ch2(turn), arrows=ch3\n");
                printf("  Buttons:  1=A 2=B 3=X 4=Y 5=Start 6=Back 7=LR 8=UD\n");
            }
#else
            printf("[Viewer] Virtual RC: %s\n", virtual_rc_active ? "ON (WASD=left stick, Arrows=right stick, 1-8/QE=buttons)" : "OFF");
            if (virtual_rc_active) {
                printf("  Joystick: W/S=ch1, A/D=ch0, Arrows=ch2/ch3\n");
                printf("  Buttons:  1=A 2=B 3=X 4=Y 5=Start 6=Back 7=LR 8=UD Q=LB E=RB\n");
            }
#endif
            break;
        case GLFW_KEY_P:
            if (sim_suspended) {
                sim_suspended = false;
                printf("[Viewer] Suspension RELEASED - robot dropping!\n");
            } else {
                sim_suspended = true;
                if (g_sim) sim_set_home_state(g_sim);
                printf("[Viewer] Suspension RE-ENGAGED - robot reset to home position\n");
            }
            break;
        case GLFW_KEY_SPACE:
            sim_paused = !sim_paused;
            printf("[Viewer] Simulation %s\n", sim_paused ? "PAUSED" : "RESUMED");
            break;
        case GLFW_KEY_L:
            g_periodic_push_active = !g_periodic_push_active;
            g_periodic_push_timer = 0.0f;
            printf("[Viewer] Periodic Push: %s (force=%.0fN, period=%.1fs, impulse=%.2fs)\n",
                   g_periodic_push_active ? "ON" : "OFF",
                   g_periodic_push_force_mag, g_periodic_push_period, g_periodic_push_impulse_dur);
            break;
        case GLFW_KEY_ESCAPE:
            glfwSetWindowShouldClose(window, GLFW_TRUE);
            break;
    }
}

// ---------------------------------------------------------------------------
// 配置读取
// ---------------------------------------------------------------------------
int mujoco_config_read(MuJoCoSimConfig *cfg)
{
    // 默认值 (由 robot_config.h 提供 DEFAULT_XML_PATH)
    strncpy(cfg->xml_path, DEFAULT_XML_PATH, sizeof(cfg->xml_path) - 1);
    cfg->use_viewer = 0;
    cfg->sim_dt = 0.001f;  // 1000Hz
    cfg->real_time_factor = 1;
    cfg->init_height = INIT_HEIGHT;  // 默认取机器人配置里的初始高度

    // 尝试从 YAML 读取 (支持多个路径)
    const char *yaml_paths[] = {
        "build_sim/param_sim.yaml",
        "param_sim.yaml",
        "sim_test/param_sim.yaml",
        NULL
    };
    for (int i = 0; yaml_paths[i]; i++) {
        try {
            YAML::Node config = YAML::LoadFile(yaml_paths[i]);
            if (config["sim_param"]) {
                YAML::Node sim = config["sim_param"];
                if (sim["xml_path"])
                    strncpy(cfg->xml_path, sim["xml_path"].as<std::string>().c_str(),
                            sizeof(cfg->xml_path) - 1);
                if (sim["viewer"])
                    cfg->use_viewer = sim["viewer"].as<int>();
                if (sim["dt"])
                    cfg->sim_dt = sim["dt"].as<float>();
                if (sim["real_time_factor"])
                    cfg->real_time_factor = sim["real_time_factor"].as<int>();
                if (sim["init_height"])
                    cfg->init_height = sim["init_height"].as<float>();
            }
            printf("Sim::Config loaded from %s\n", yaml_paths[i]);
            break;
        } catch (...) {
            continue;
        }
    }
    if (cfg->use_viewer)
        printf("Sim:: Viewer enabled\n");
    printf("Sim:: Init height=%.3fm (param_sim.yaml init_height, 缺省 %.3fm)\n",
           cfg->init_height, INIT_HEIGHT);
    return 0;
}

// ---------------------------------------------------------------------------
// 模型初始化
// ---------------------------------------------------------------------------

// 模型与编译配置不匹配时输出诊断信息
// 典型场景: 二进制用 A 机器人编译, 却加载了 B 机器人的 MJCF
static void sim_print_config_mismatch(const MuJoCoSimConfig *cfg)
{
    printf("Sim:: ------------------------------------------------------------\n");
    printf("Sim:: 模型与编译配置不匹配!\n");
    printf("Sim::   编译时机器人: %s (由 robot_config.h 决定)\n", ROBOT_NAME);
    printf("Sim::   加载的模型:   %s\n", cfg->xml_path);
    printf("Sim:: 解决: 用目标机器人重新编译\n");
    printf("Sim::   bash run_sim.sh --robot=<机器人名>      (推荐, 自动全量重编译)\n");
    printf("Sim::   bash build.sh --sim=<机器人名> --clean\n");
    printf("Sim:: 可选机器人: RLBOYV3 | RLBOYV2 | Lingloong | TinkerV32 | TinkerV4 | TinkerV4W | Mini | MiniFull\n");
    printf("Sim:: ------------------------------------------------------------\n");
}

static int sim_init(mj_sim_state_t *sim, const MuJoCoSimConfig *cfg)
{
    char error[1024];

    // 加载模型
    printf("Sim::Loading MJCF: %s\n", cfg->xml_path);
    sim->model = mj_loadXML(cfg->xml_path, NULL, error, sizeof(error));
    if (!sim->model) {
        printf("Sim:: ERROR: %s\n", error);
        return -1;
    }
    sim->data = mj_makeData(sim->model);
    if (!sim->data) {
        printf("Sim:: ERROR: Cannot create mjData\n");
        mj_deleteModel(sim->model);
        return -1;
    }

    // 覆盖仿真步长
    sim->model->opt.timestep = cfg->sim_dt;

    // 初始基座高度 (param_sim.yaml 的 init_height → robot_config.h 的 INIT_HEIGHT)
    sim->init_height = cfg->init_height;

    // 查找浮动基座 (名称由 robot_config.h 定义)
    int free_jnt = mj_name2id(sim->model, mjOBJ_JOINT, FREE_JOINT_NAME);
    if (free_jnt < 0) {
        printf("Sim:: ERROR: %s not found\n", FREE_JOINT_NAME);
        sim_print_config_mismatch(cfg);
        return -1;
    }
    sim->free_joint_qposadr = sim->model->jnt_qposadr[free_jnt];
    sim->free_joint_dofadr  = sim->model->jnt_dofadr[free_jnt];

    // 预计算关节/执行器索引
    for (int i = 0; i < MJ_NUM_ACTUATORS; i++) {
        int jnt_id = mj_name2id(sim->model, mjOBJ_JOINT, MJ_JOINT_NAMES[i]);
        int act_id = mj_name2id(sim->model, mjOBJ_ACTUATOR, MJ_ACTUATOR_NAMES[i]);
        if (jnt_id < 0 || act_id < 0) {
            printf("Sim:: ERROR: joint/actuator '%s' not found (jnt=%d, act=%d)\n",
                   MJ_JOINT_NAMES[i], jnt_id, act_id);
            sim_print_config_mismatch(cfg);
            return -1;
        }
        sim->joint_qposadr[i] = sim->model->jnt_qposadr[jnt_id];
        sim->joint_dofadr[i]  = sim->model->jnt_dofadr[jnt_id];
        sim->actuator_id[i]   = act_id;
    }

    // IMU 传感器 (加速度计名称由 robot_config.h 定义)
    sim->sensor_quat_id  = mj_name2id(sim->model, mjOBJ_SENSOR, "orientation");
    sim->sensor_gyro_id  = mj_name2id(sim->model, mjOBJ_SENSOR, "angular-velocity");
    sim->sensor_accel_id = mj_name2id(sim->model, mjOBJ_SENSOR, ACCEL_SENSOR_NAME);

    printf("Sim:: Model loaded: nq=%d nv=%d nu=%d\n",
           sim->model->nq, sim->model->nv, sim->model->nu);
    printf("Sim:: Sensors: quat=%d gyro=%d accel=%d\n",
           sim->sensor_quat_id, sim->sensor_gyro_id, sim->sensor_accel_id);

    return 0;
}

// ---------------------------------------------------------------------------
// 设置初始状态 (Home Keyframe)
// ---------------------------------------------------------------------------
static void sim_set_home_state(mj_sim_state_t *sim)
{
    mjData *d = sim->data;

    // 浮动基座: 位置 + 四元数
    int qa = sim->free_joint_qposadr;
    d->qpos[qa + 0] = 0.0f;          // x
    d->qpos[qa + 1] = 0.0f;          // y
    d->qpos[qa + 2] = sim->init_height;   // z (param_sim.yaml 可调)
    d->qpos[qa + 3] = 1.0f;          // qw
    d->qpos[qa + 4] = 0.0f;          // qx
    d->qpos[qa + 5] = 0.0f;          // qy
    d->qpos[qa + 6] = 0.0f;          // qz

    // 关节位置
    for (int i = 0; i < MJ_NUM_ACTUATORS; i++) {
        d->qpos[sim->joint_qposadr[i]] = HOME_JOINT_POS[i];
    }

    // 清零速度
    for (int i = 0; i < sim->model->nv; i++)
        d->qvel[i] = 0.0f;

    // 正运动学
    mj_forward(sim->model, d);
}

// ---------------------------------------------------------------------------
// 悬挂模式: 锁定基座位置和姿态 (关节由 PD 控制)
// ---------------------------------------------------------------------------
static void sim_apply_suspension(mj_sim_state_t *sim)
{
    if (!sim_suspended) return;

    mjData *d = sim->data;

    if (sim->free_joint_qposadr >= 0) {
        int qa = sim->free_joint_qposadr;
        int da = sim->free_joint_dofadr;

        // 锁定位置 (x, y, z)
        d->qpos[qa + 0] = 0.0f;
        d->qpos[qa + 1] = 0.0f;
        d->qpos[qa + 2] = sim->init_height;

        // 锁定姿态 (单位四元数)
        d->qpos[qa + 3] = 1.0f;
        d->qpos[qa + 4] = 0.0f;
        d->qpos[qa + 5] = 0.0f;
        d->qpos[qa + 6] = 0.0f;

        // 清零基座速度
        for (int i = 0; i < 6; i++) {
            d->qvel[da + i] = 0.0f;
        }
    }
}


// ---------------------------------------------------------------------------
// Thread_MuJoCo — 主循环 (替换 Thread_CAN)
// ---------------------------------------------------------------------------
void *Thread_MuJoCo(void *arg)
{
    MuJoCoSimConfig *cfg = (MuJoCoSimConfig *)arg;
    mj_sim_state_t sim;
    memset(&sim, 0, sizeof(sim));

    g_sim = &sim;  // 设置全局指针，用于键盘回调

    // 初始化模型
    if (sim_init(&sim, cfg) != 0) {
        printf("Sim:: Init failed, thread exit\n");
        return NULL;
    }

    // 设置初始状态
    sim_set_home_state(&sim);
    printf("Sim:: Home state set, base_z=%.4f\n", sim.init_height);

    // 标记所有仿真电机在线 (基于 ACT_TO_CAN_CH 查找表)
    for (int i = 0; i < MJ_NUM_ACTUATORS; i++) {
        motor_chassis[ACT_TO_CAN_CH[i][0]][ACT_TO_CAN_CH[i][1]].param.connect = 1;
    }

    // 初始化可视化
    sim.use_viewer = cfg->use_viewer;
    if (sim.use_viewer) {
        if (!glfwInit()) {
            printf("Sim:: WARNING: GLFW init failed, running headless\n");
            sim.use_viewer = 0;
        } else {
            sim.window = glfwCreateWindow(1600, 450, "MuJoCo Simulation", NULL, NULL);
            if (!sim.window) {
                printf("Sim:: WARNING: GLFW window creation failed, running headless\n");
                glfwTerminate();
                sim.use_viewer = 0;
            } else {
                glfwMakeContextCurrent(sim.window);
                mjr_makeContext(sim.model, &sim.context, mjFONTSCALE_150);

                glfwSetMouseButtonCallback(sim.window, mouse_button_callback);
                glfwSetCursorPosCallback(sim.window, cursor_pos_callback);
                glfwSetScrollCallback(sim.window, scroll_callback);
                glfwSetKeyCallback(sim.window, key_callback);

                printf("Sim:: Viewer window opened\n");
                printf("Sim:: Mouse: Left=Rotate, Right=Zoom, Middle=Pan, Scroll=Zoom\n");
                printf("Sim:: Press F11 for keyboard shortcuts\n");
            }
        }
    }

    sim.running = 1;
    float sim_time = 0.0f;
    float print_timer = 0.0f;
    float dt = cfg->sim_dt;

    float render_timer = 0.0f;
    const float RENDER_INTERVAL = 1.0f / 30.0f;  // 30Hz 渲染

    auto t_start = std::chrono::steady_clock::now();

    printf("Sim:: [" ROBOT_NAME "] Thread_MuJoCo running, dt=%.4fs (%.0fHz physics, 30Hz render)\n", dt, 1.0f / dt);
    printf("Sim:: Robot SUSPENDED at height=%.3fm - Press P to release\n", sim.init_height);

    while (sim.running) {
        // ---- 0. 更新虚拟遥控器 (键盘 → raw_controller_data) ----
        sim_update_virtual_rc(sim.window);

        // ---- 0.5 遥控器数据转换 (raw_controller_data → ocu) ----
        motor_data_convert(dt);

        // ---- 1. 读取控制指令 (motor_chassis → MuJoCo ctrl) ----
        sim_read_commands(&sim);

        // ---- 1.5 悬挂模式 (保持初始位置) ----
        sim_apply_suspension(&sim);

        // ---- 1.6 周期推动 (按键 L 触发, 突发脉冲推力) ----
        {
            int nbody = sim.model->nbody;
            for (int b = 0; b < nbody; b++) {
                sim.data->xfrc_applied[6*b+0] = 0;
                sim.data->xfrc_applied[6*b+1] = 0;
                sim.data->xfrc_applied[6*b+2] = 0;
                sim.data->xfrc_applied[6*b+3] = 0;
                sim.data->xfrc_applied[6*b+4] = 0;
                sim.data->xfrc_applied[6*b+5] = 0;
            }

            if (g_periodic_push_active && !sim_paused) {
                int base_id = mj_name2id(sim.model, mjOBJ_BODY, "base_link");
                if (base_id >= 0) {
                    g_periodic_push_timer += dt;

                    bool pushing = false;
                    if (g_periodic_push_timer < g_periodic_push_impulse_dur) {
                        pushing = true;
                    } else if (g_periodic_push_timer >= g_periodic_push_period) {
                        g_periodic_push_timer = 0.0f;
                        pushing = true;
                        float angle = ((float)rand() / (float)RAND_MAX) * 2.0f * M_PI;
                        g_push_dir[0] = cosf(angle);
                        g_push_dir[1] = 0;
                        g_push_dir[2] = sinf(angle);
                        printf("[Push] direction=[%.2f, %.2f] angle=%.0f deg\n",
                               g_push_dir[0], g_push_dir[2], angle * 180.0f / M_PI);
                    }

                    if (pushing) {
                        float fx = g_periodic_push_force_mag * g_push_dir[0];
                        float fz = g_periodic_push_force_mag * g_push_dir[2];
                        sim.data->xfrc_applied[6*base_id + 0] = fx;
                        sim.data->xfrc_applied[6*base_id + 2] = fz;
                        g_push_force[0] = fx;
                        g_push_force[1] = 0;
                        g_push_force[2] = fz;
                    } else {
                        g_push_force[0] = 0;
                        g_push_force[1] = 0;
                        g_push_force[2] = 0;
                    }
                }
            } else {
                g_push_force[0] = 0;
                g_push_force[1] = 0;
                g_push_force[2] = 0;
            }
        }

        // ---- 2. 仿真步进 (空格暂停时跳过) ----
        if (!sim_paused) {
            mj_step(sim.model, sim.data);
            sim_time += dt;
        }

        // ---- 3. 写回反馈 (MuJoCo → motor_chassis) ----
        sim_write_feedback(&sim);

        // ---- 4. 写回 IMU (MuJoCo sensor → imu_o / spi_rx) ----
        sim_write_imu(&sim);

        // ---- 5. 可视化渲染 (~30Hz, 与物理仿真解耦) ----
        render_timer += dt;
        if (sim.use_viewer && sim.window && render_timer >= RENDER_INTERVAL) {
            render_timer = 0.0f;

            int width, height;
            glfwGetFramebufferSize(sim.window, &width, &height);
            mjrRect viewport = {0, 0, width, height};

            mjvScene scene;
            mjvOption option;
            mjvCamera camera;
            mjv_defaultOption(&option);

            option.frame = show_frames ? mjFRAME_BODY : mjFRAME_NONE;
            option.flags[mjVIS_CONTACTPOINT] = show_contacts;
            option.flags[mjVIS_CONTACTFORCE] = show_contacts;
            option.flags[mjVIS_COM] = show_com;
            option.flags[mjVIS_ACTIVATION] = show_actuators;
            option.flags[mjVIS_TENDON] = show_tendon;
            option.flags[mjVIS_JOINT] = show_joint_labels;
            option.flags[mjVIS_INERTIA] = show_inertia;
            if (render_mode == 1) {
                option.flags[mjVIS_TRANSPARENT] = 1;
            }
            option.geomgroup[1] = show_robot;

            mjv_makeScene(sim.model, &scene, 10000);

            static bool camera_initialized = false;
            if (!camera_initialized) {
                mjv_defaultCamera(&camera);
                camera.type = mjCAMERA_FREE;
                camera.lookat[0] = 0;
                camera.lookat[1] = 0;
                camera.lookat[2] = sim.init_height;
                camera.distance = 1.5;
                camera.elevation = -20;
                camera.azimuth = 90;
                camera_initialized = true;
            }

            int base_body_id = mj_name2id(sim.model, mjOBJ_BODY, "base_link");
            if (base_body_id >= 0) {
                camera.lookat[0] = sim.data->xpos[3 * base_body_id + 0];
                camera.lookat[1] = sim.data->xpos[3 * base_body_id + 1];
                camera.lookat[2] = sim.data->xpos[3 * base_body_id + 2];
            }

            g_camera = &camera;
            g_model = sim.model;
            g_data = sim.data;
            g_option = &option;

            mjv_updateScene(sim.model, sim.data, &option, NULL, &camera, mjCAT_ALL, &scene);

            // 绘制力箭头 (周期推动 + 拖拽扰动)
            {
                double fx = 0, fy = 0, fz = 0;
                int target_body = -1;

                if (g_periodic_push_active) {
                    fx = g_push_force[0]; fy = g_push_force[1]; fz = g_push_force[2];
                    target_body = mj_name2id(sim.model, mjOBJ_BODY, "base_link");
                }
                else if (g_perturb_active && g_perturb_body >= 0) {
                    fx = g_perturb_force[0]; fy = g_perturb_force[1]; fz = g_perturb_force[2];
                    target_body = g_perturb_body;
                }

                double force_mag = sqrt(fx*fx + fy*fy + fz*fz);
                if (force_mag > 1.0 && target_body >= 0 && scene.ngeom < scene.maxgeom - 2) {
                    double* body_pos = sim.data->xpos + 3 * target_body;
                    double dir[3] = {fx/force_mag, fy/force_mag, fz/force_mag};

                    float arrow_len = (float)(force_mag * 0.003);

                    float mat[9];
                    if (fabsf((float)dir[1]) < 0.99f) {
                        float up[3] = {0, 1, 0};
                        float x[3] = {up[1]*dir[2]-up[2]*dir[1], up[2]*dir[0]-up[0]*dir[2], up[0]*dir[1]-up[1]*dir[0]};
                        float xl = sqrtf(x[0]*x[0]+x[1]*x[1]+x[2]*x[2]);
                        if (xl > 0.001f) { x[0]/=xl; x[1]/=xl; x[2]/=xl; }
                        float y[3] = {dir[1]*x[2]-dir[2]*x[1], dir[2]*x[0]-dir[0]*x[2], dir[0]*x[1]-dir[1]*x[0]};
                        mat[0]=x[0]; mat[1]=y[0]; mat[2]=dir[0];
                        mat[3]=x[1]; mat[4]=y[1]; mat[5]=dir[1];
                        mat[6]=x[2]; mat[7]=y[2]; mat[8]=dir[2];
                    } else {
                        mat[0]=1; mat[1]=0; mat[2]=0;
                        mat[3]=0; mat[4]=0; mat[5]=-dir[1];
                        mat[6]=0; mat[7]=dir[1]; mat[8]=0;
                    }

                    mjvGeom* shaft = scene.geoms + scene.ngeom;
                    memset(shaft, 0, sizeof(mjvGeom));
                    shaft->type = mjGEOM_CYLINDER;
                    shaft->objtype = mjOBJ_UNKNOWN;
                    shaft->objid = -1;
                    shaft->category = mjCAT_DECOR;
                    shaft->pos[0] = body_pos[0] + dir[0]*arrow_len*0.4;
                    shaft->pos[1] = body_pos[1] + dir[1]*arrow_len*0.4;
                    shaft->pos[2] = body_pos[2] + dir[2]*arrow_len*0.4;
                    memcpy(shaft->mat, mat, sizeof(float)*9);
                    shaft->size[0] = 0.008f;
                    shaft->size[1] = 0.002f;
                    shaft->size[2] = arrow_len * 0.8f;
                    shaft->rgba[0] = 1.0f; shaft->rgba[1] = 0.0f; shaft->rgba[2] = 0.0f; shaft->rgba[3] = 1.0f;
                    scene.ngeom++;

                    mjvGeom* head = scene.geoms + scene.ngeom;
                    memset(head, 0, sizeof(mjvGeom));
                    head->type = mjGEOM_BOX;
                    head->objtype = mjOBJ_UNKNOWN;
                    head->objid = -1;
                    head->category = mjCAT_DECOR;
                    head->pos[0] = body_pos[0] + dir[0]*arrow_len;
                    head->pos[1] = body_pos[1] + dir[1]*arrow_len;
                    head->pos[2] = body_pos[2] + dir[2]*arrow_len;
                    memcpy(head->mat, mat, sizeof(float)*9);
                    head->size[0] = 0.015f;
                    head->size[1] = 0.015f;
                    head->size[2] = 0.015f;
                    head->rgba[0] = 1.0f; head->rgba[1] = 0.3f; head->rgba[2] = 0.0f; head->rgba[3] = 1.0f;
                    scene.ngeom++;
                }
            }

            mjr_render(viewport, &scene, &sim.context);

            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport,
                        "F1-F10: View | P: Suspend | Space: Pause | J: RC | L: Push",
                        "Double-click body to drag/apply force", &sim.context);

            char status_line1[128], status_line2[128], status_line3[128];
            snprintf(status_line1, sizeof(status_line1), "[%s] [%s]",
                     sim_paused ? "PAUSED" : "RUNNING",
                     sim_suspended ? "SUSPENDED" : "FREE");
            snprintf(status_line2, sizeof(status_line2), "[%s]",
                     g_periodic_push_active ? "PUSH ON" : "PUSH OFF");
            snprintf(status_line3, sizeof(status_line3), "sim_time=%.1fs", sim_time);
            mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status_line1, status_line2, &sim.context);
            mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport, status_line3, "", &sim.context);

            glfwSwapBuffers(sim.window);
            glfwPollEvents();

            if (glfwWindowShouldClose(sim.window)) {
                sim.running = 0;
            }

            g_camera = NULL;
            g_option = NULL;
            mjv_freeScene(&scene);
        }

        // ---- 6. 实时同步: 基于全局时间基准 ----
        if (cfg->real_time_factor > 0) {
            auto t_now = std::chrono::steady_clock::now();
            float wall_elapsed = std::chrono::duration<float>(t_now - t_start).count();
            float sim_elapsed = sim_time / (float)cfg->real_time_factor;
            float sleep_time = sim_elapsed - wall_elapsed;
            if (sleep_time > 0.00005f) {
                usleep((int)(sleep_time * 1e6f));
            }
        }

        // ---- 7. 定时打印 (与硬件 Thread_CAN / main.cpp 525-603 打印格式保持一致) ----
        print_timer += dt;
        if (print_timer >= 2.0f) {
            print_timer = 0.0f;
            static int cnt_icon = 0;
            cnt_icon++;

            int sim_hour = (int)(sim_time / 3600.0f);
            int sim_min  = (int)(sim_time / 60.0f) % 60;
            int sim_sec  = (int)(sim_time) % 60;
            printf("Sim:: Still Online at hour-%d min-%d sec-%d\n", sim_hour, sim_min, sim_sec);

            int qa = sim.free_joint_qposadr;
            float bz = sim.data->qpos[qa + 2];
            printf("Sim:: base_z=%.4fm\n", bz);

            printf("Rx_dt=%f | %f| %f| %f\n"
                    , motor_chassis[0][0].param.rx_dt
                    , motor_chassis[1][0].param.rx_dt
                    , motor_chassis[2][0].param.rx_dt
                    , motor_chassis[3][0].param.rx_dt);
            printf("Rx_Heart=%d | %d| %d| %d\n"
                    , motor_chassis[0][0].param.heart_cnt
                    , motor_chassis[1][0].param.heart_cnt
                    , motor_chassis[2][0].param.heart_cnt
                    , motor_chassis[3][0].param.heart_cnt);

            printf("CAN0 BLDC::");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d", motor_chassis[0][i].param.connect);
            printf("\n");
            printf("Qnow=");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%.1f %.1f |", i, motor_chassis[0][i].q_now, motor_chassis[0][i].set_q);
            printf("\n");
            printf("EN  =");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%d kp=%.1f kd=%.1f st=%.1f |", i, (int)motor_chassis[0][i].en_cmd, motor_chassis[0][i].kp, motor_chassis[0][i].kd, motor_chassis[0][i].stiff);
            printf("\n");

#if MAX_CAN_CHANNELS >= 2
            printf("CAN1 BLDC::");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d", motor_chassis[1][i].param.connect);
            printf("\n");
            printf("Qnow=");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d::%.1f %.1f |", i, motor_chassis[1][i].q_now, motor_chassis[1][i].set_q);
            printf("\n");
            printf("EN  =");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%d kp=%.1f kd=%.1f st=%.1f |", i, (int)motor_chassis[1][i].en_cmd, motor_chassis[1][i].kp, motor_chassis[1][i].kd, motor_chassis[1][i].stiff);
            printf("\n");
#endif

#if MAX_CAN_CHANNELS >= 3
            printf("CAN2 BLDC::");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d", motor_chassis[2][i].param.connect);
            printf("\n");
            printf("Qnow=");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%.1f %.1f |", i, motor_chassis[2][i].q_now, motor_chassis[2][i].set_q);
            printf("\n");
            printf("EN  =");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%d kp=%.1f kd=%.1f st=%.1f |", i, (int)motor_chassis[2][i].en_cmd, motor_chassis[2][i].kp, motor_chassis[2][i].kd, motor_chassis[2][i].stiff);
            printf("\n");
#endif

#if MAX_CAN_CHANNELS >= 4
            printf("CAN3 BLDC::");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d", motor_chassis[3][i].param.connect);
            printf("\n");
            printf("Qnow=");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%.1f %.1f |", i, motor_chassis[3][i].q_now, motor_chassis[3][i].set_q);
            printf("\n");
            printf("EN  =");
            for (int i = 0; i < MAX_MOTOR_NUM; i++)
                printf("%d:%d kp=%.1f kd=%.1f st=%.1f |", i, (int)motor_chassis[3][i].en_cmd, motor_chassis[3][i].kp, motor_chassis[3][i].kd, motor_chassis[3][i].stiff);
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

    // 清理可视化
    if (sim.use_viewer && sim.window) {
        mjr_freeContext(&sim.context);
        glfwDestroyWindow(sim.window);
        glfwTerminate();
    }

    printf("Sim:: Shutting down...\n");
    mj_deleteData(sim.data);
    mj_deleteModel(sim.model);
    return NULL;
}

#endif // SIM
