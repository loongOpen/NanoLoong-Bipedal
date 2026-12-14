# hardware_task_usbcan_o

人形机器人硬件控制程序，运行在 ARM64 Linux 平台（Radxa / Odroid 等）。

## 功能特性

| 模块 | 说明 |
|------|------|
| CAN 通信 | 4 路 SocketCAN（can0 ~ can3），1 Mbps，每通道最多 8 个电机槽位 |
| 电机协议 | MIT（达妙 DM / 灵足 LZ）、ECOS（EC 系列）、维泰 WEITAI |
| 控制模式 | 位置 + 力矩前馈（MIT 阻抗）、速度模式（`motor_mode`）、刚度增益缩放、零位偏移（`motor_q_off`）、上电零位标定 |
| 灵巧手 | LinkerHand O6 左手 / 右手（CAN ID 0x28 / 0x27），独立接口 `can4` / `can5` |
| 夹爪 | RS485 夹爪（默认 `/dev/ttyACM0`），0~1 归一化开合，位置 / 电流反馈 |
| 舵机 | 飞特串行舵机 FT_SERVO（`/dev/ttyUSB_FT`），位置 + 扭矩反馈（反馈电流换算） |
| 超级电容 | AGI 超级电容 AGICAP（CAN ID 8），上电自动初始化、掉线自动重连 |
| IMU | 微雪 / 超核（USB）、Forsense（RS232）；波特率统一由 `param_imu.yaml` 配置（支持 460800） |
| 遥控 | USB 手柄 / 2.4G Simple RC |
| 音频 | USB 音频 |
| 共享内存 | 6 通道 × 8 槽位（0~3 电机，4~5 灵巧手），与上位机控制程序解耦 |
| MuJoCo 仿真 | RLBOYV3（10DOF）、RLBOYV2（10DOF）、Lingloong（28DOF）、TinkerV32（12DOF）、TinkerV4（10DOF）、TinkerV4W（10DOF 轮足）、Mini（10DOF）、MiniFull（20DOF：腿+腰+颈+双臂），含虚拟遥控器与越障地形（TinkerV4W 含丘陵 / 波浪 / 上坡 / 台阶 / 崎岖路面） |

## 电机类型

`param_motors.yaml` 中 `motor_types` 的取值定义于 `inc/base_struct.h`；限幅参数来自各驱动实现（MIT 见 [mit_motor.cpp](motors/BLDC/mit_motor.cpp)，ECOS 见 [ecos_motor.cpp](motors/BLDC/ecos_motor.cpp)，舵机见 [ft_servo.h](motors/Servo/ft_servo.h)）。

| 类型值 | 型号 / 名称 | 类别 | 协议 / 接口 | 力矩限幅 (N·m) | 速度限幅 (rad/s) | 说明 |
|-------|------------|------|------------|---------------|------------------|------|
| 0 ~ 3 | AK80_6 / AK80_9 / AK10_9 / AK80_8 | 关节电机 | — | — | — | 保留定义，暂未接入驱动 |
| 10 | DM_3508 | 关节电机 | MIT（CAN） | ±5 | ±50 | |
| 11 | DM_J4310 | 关节电机 | MIT（CAN） | ±10 | ±30 | 常用关节电机 |
| 12 | DM_J4340 | 关节电机 | MIT（CAN） | ±28 | ±8 | 低速大扭矩 |
| 13 | DM_6006 | 关节电机 | MIT（CAN） | ±12 | ±45 | TinkerV32 髋偏航 / 横滚 |
| 14 | DM_6248P | 关节电机 | MIT（CAN） | ±120 | ±20 | |
| 15 | DM_8006 | 关节电机 | MIT（CAN） | ±120 | ±45 | TinkerV32 髋俯仰 / 膝 |
| 20 | EC_10020_12 | 关节电机 | ECOS（CAN） | ±150 | ±18 | 电流限幅 ±70 A |
| 21 | EC_10020_24 | 关节电机 | ECOS（CAN） | ±300 | ±18 | 电流限幅 ±140 A |
| 22 | EC_6408 | 关节电机 | ECOS（CAN） | ±60 | ±18 | |
| 23 | EC_8112 | 关节电机 | ECOS（CAN） | ±90 | ±18 | |
| 24 | EC_8116 | 关节电机 | ECOS（CAN） | ±150 | ±18 | |
| 30 | LZ_RS00 | 关节电机 | MIT（CAN） | ±14 | ±33 | TinkerV4 / TinkerV4W 髋偏航 |
| 31 | LZ_RS01 | 关节电机 | MIT（CAN） | 默认 ±10 | 默认 ±30 | 未单独标定，使用默认限幅 |
| 32 | LZ_RS02 | 关节电机 | MIT（CAN） | ±17 | ±44 | TinkerV4 髋横滚 / 髋俯仰 / 膝 / 踝；TinkerV4W 髋横滚 / 髋俯仰 / 膝 / 驱动轮 |
| 33 | LZ_RS06 | 关节电机 | MIT（CAN） | ±36 | ±50 | KP / KD 上限 5000 / 100 |
| 34 | LZ_EL05 | 关节电机 | MIT（CAN） | ±6 | ±50 | |
| 40 | WEITAI | 关节电机 | 维泰私有（CAN） | 驱动器侧配置 | — | 支持电流 / 速度 / 位置 / PP / PV / Homing 模式 |
| 50 | AGICAP | 超级电容 | CAN（ID 8） | — | — | `ch[n][7]`，上电自动初始化 |
| 51 | GRIPPER_RS485 | RS485 夹爪 | RS485 | — | — | `ch0[7]` / `ch1[7]` 占位，默认 `/dev/ttyACM0` @ 115200 |
| 60 | LINK_HAND | LinkerHand O6 灵巧手 | SocketCAN `can4` / `can5` | — | — | `ch0[7]` / `ch1[7]`，6 关节控制 + 反馈 |
| 70 | FT_SERVO | 飞特串口舵机 | 串口 `/dev/ttyUSB_FT` | 反馈电流换算 | — | can3 通道，SCSCL 舵机 ID 1 / 2，25 Hz 控制 / 反馈 |

## 交叉编译环境

在 Windows 上用 Clang + lld 交叉编译 ARM64 Linux 程序，无需 WSL / Docker。

### 依赖

| 组件 | 版本 | 路径 |
|------|------|------|
| MSYS2 | — | `C:\msys64` |
| Clang | 22.x | `C:\msys64\mingw64\bin\clang.exe` |
| CMake | 4.x | `C:\msys64\mingw64\bin\cmake.exe` |
| Ninja | — | `C:\msys64\mingw64\bin\ninja.exe` |
| lld | — | `C:\msys64\mingw64\bin\ld.lld.exe` |

MSYS2 镜像源配置为清华 TUNA。

### sysroot

ARM64 系统库位于 `build/sysroot/`，从目标设备（Ubuntu 20.04 arm64）直接拉取，包含：

- glibc 2.31（libc.so / libc.a / libc_nonshared.a）
- libstdc++ (GCC 9)
- libpthread-2.31.so
- libboost-system 1.71
- libudev

特殊处理：
- `libpthread.a` → 空存根（glibc 2.31 中 pthread 仍由 libpthread.so 提供，静态库含 ld-linux 内部符号）
- `libpthread.so` → libpthread-2.31.so 的文件副本（Windows 不支持符号链接）
- `libstackchk.a` → stub，提供 `__stack_chk_guard` / `__pointer_chk_guard_local`（运行时由 ld-linux 覆盖）
- `libc.so` → libc.so.6 的文件副本（lld 不支持 GNU ld 脚本）

## 编译

### 本机 Linux 编译（推荐开发调试）

```bash
bash build.sh              # ARM64 硬件模式（交叉编译，产物 → build_arm/）
bash build.sh --sim=RLBOYV3    # MuJoCo 仿真模式 — RLBOYV3（产物 → build_sim/）
bash build.sh --sim=RLBOYV2   # MuJoCo 仿真模式 — RLBOYV2
bash build.sh --sim=Lingloong  # MuJoCo 仿真模式 — Lingloong
bash build.sh --sim=TinkerV32   # MuJoCo 仿真模式 — TinkerV32
bash build.sh --sim=TinkerV4    # MuJoCo 仿真模式 — TinkerV4（Tinker-SDU 双足）
bash build.sh --sim=TinkerV4W   # MuJoCo 仿真模式 — TinkerV4W（Tinker-SDU 轮足）
bash build.sh --sim=Mini       # MuJoCo 仿真模式 — Mini（RLBoy mini v1 双足）
bash build.sh --sim=MiniFull   # MuJoCo 仿真模式 — MiniFull（Mini 20DOF 全自由度：腿+腰+颈+双臂）
bash build.sh --sim=<ROBOT> --clean  # 清除重建（仿真模式）
bash build.sh --clean      # 清除重建（普通模式）
```

仿真模式会自动检测 MuJoCo 库并创建软链接，无需手动配置。

### Windows 交叉编译（ARM64 部署）

```powershell
# 增量编译
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1

# 清除重建
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1 -Clean
```

脚本自动完成 CMake Configure + Ninja Build，产物输出到 `build-clang/`。

### 仿真模式 (SIM)

通过 CMake option `-DSIM=ON` 控制，默认 OFF。源码中用 `#ifdef SIM` 条件编译：

- **仿真线程** `sim_test/common/mujoco_sim_thread.cpp`：替换 `Thread_CAN`，用 MuJoCo 物理引擎模拟机器人动力学
- **数据对接**：直接操作 `motor_chassis[ch][j]` 结构体，与共享内存接口完全兼容
- **PD 控制**：在仿真线程内计算 `tau = kp*(set_q - q_now) - kd*qd_now + set_t`
- **IMU 仿真**：MuJoCo 传感器输出写入 `imu_o` 和 `spi_rx`，对控制端透明
- **多机器人支持**：RLBOYV3 (10DOF)、RLBOYV2 (10DOF)、Lingloong (28DOF)、TinkerV32 (12DOF)、TinkerV4 (10DOF)、TinkerV4W (10DOF 轮足)、Mini (10DOF 双足)、MiniFull (20DOF 全自由度：腿 10 + 腰 + 颈 + 双臂 8)
- **关节映射**：`motor_chassis[ch][j]` → MuJoCo actuator，每个机器人独立映射
- **视角跟踪**：相机自动跟踪机器人基座位置
- **鼠标交互**：双击选择机器人，拖拽施加外力/力矩

仿真模式依赖：
```
MuJoCo >= 3.2  (pip3 install mujoco)
```

### MuJoCo 独立验证（Python）

`sim_test/RLBOYV3/Robot/` 下提供 Python 脚本，可脱离 C++ 框架独立验证模型：

```bash
cd sim_test/RLBOYV3/Robot
python3 verify_mujoco.py   # 关节检查 + 固定基座站立 + 自由基座测试
```

模型文件：`sim_test/RLBOYV3/Robot/xmls/rl_boyv3.xml`（MJCF 格式，10 DOF 腿部）

### 启动仿真

```bash
bash run_sim.sh                          # 默认 RLBOYV3, 打开可视化
bash run_sim.sh --robot=RLBOYV2         # 指定机器人
bash run_sim.sh --robot=Lingloong        # Lingloong 人形机器人
bash run_sim.sh --robot=TinkerV32        # TinkerV32 双足机器人
bash run_sim.sh --robot=TinkerV4         # TinkerV4 双足机器人 (Tinker-SDU)
bash run_sim.sh --robot=TinkerV4W        # TinkerV4W 轮足机器人
bash run_sim.sh --robot=Mini             # Mini 双足机器人 (RLBoy mini v1)
bash run_sim.sh --robot=MiniFull         # MiniFull 全自由度机器人 (20DOF)
bash run_sim.sh --no-viewer              # 无头模式
bash run_sim.sh --no-build               # 跳过编译，直接运行上次产物
```

切换机器人时自动检测并全量重编，同机器人增量编译。

## 仿真机器人模型与地形

### 机器人模型

| RLBOYV3 — 10 DOF 双足 | RLBOYV2 — 10 DOF 双足 | Lingloong — 28 DOF 人形 | TinkerV32 — 12 DOF 双足 |
|:---:|:---:|:---:|:---:|
| ![RLBOYV3 模型](docs/images/rlboyv3_model.png) | ![RLBOYV2 模型](docs/images/rlboyv2_model.png) | ![Lingloong 模型](docs/images/lingloong_model.png) | ![TinkerV32 模型](docs/images/tinkerv32_model.png) |
| **TinkerV4 — 10 DOF 双足（Tinker-SDU）** | **TinkerV4W — 10 DOF 轮足（Tinker-SDU）** | **Mini — 10 DOF 双足（RLBoy mini v1）** | |
| ![TinkerV4 模型](docs/images/tinkerv4_model.png) | ![TinkerV4W 模型](docs/images/tinkerv4w_model.png) | ![Mini 模型](docs/images/mini_model.png) | |

**Mini（RLBoy mini v1，10 DOF 双足）** — 源模型为 RLBoy mini v1 的 `rlboy.xml`（已入库 `sim_test/Mini/Robot/xmls/mini.xml`，同时保留 `rlboy.xml` / `mini_v1.xml` 与 `urdf/` 作对照），原模型无执行器 / 地面 / 光照。10 DOF 均为腿部（髋偏航 / 髋横滚 / 髋俯仰 / 膝 / 踝 ×2），腰、双臂、头为固定链；电机：髋偏航 / 髋横滚 / 踝俯仰 DM_6006 11N·m，髋俯仰 / 膝俯仰 DM_8006 20N·m；碰撞体为机身 box + 小腿 box + 每脚 4 条 capsule（r=0.007m）。初始站姿 hip_roll ∓0.05 / hip_pitch −0.18 / knee 0.40 / ankle −0.22，脚底最低点距基座 0.41712m，故 `param_sim.yaml` 的 `init_height` 取 0.425m、`robot_config.h` 的 `INIT_HEIGHT` 取 0.418m。

**MiniFull（Mini 全自由度版，20 DOF）** — 在 Mini 基础上放开腰部偏航、脖子偏航与双臂（肩 pitch / roll / yaw + 肘 pitch ×2），共 20 DOF：腿 10 + 腰 1 + 颈 1 + 双臂 8。MJCF 为 `sim_test/Mini/Robot/xmls/mini_full.xml`（与 `mini.xml` 同目录，复用同一套 meshes / urdf，外观与 Mini 一致，故不另出配图），仿真配置独立在 `sim_test/MiniFull/`，与 Mini 可分别单独编译运行（`bash build.sh --sim=MiniFull`）。控制通道映射：`can0[0~4]` 左腿、`can0[5]` 腰 `waist_yaw`、`can0[6]` 脖子 `head_yaw`、`can0[7]` 预留、`can1[0~4]` 右腿、`can2[0~3]` 左臂、`can3[0~3]` 右臂。电机：腰 DM_8006 限幅 14N·m，脖子 / 双臂 DM_J4310 限幅 5N·m（按 URDF effort 取值，可在 `sim_test/MiniFull/Param/param_motors.yaml` 调整）；上肢 HOME 全 0，腿部站姿与 Mini 相同，`init_height` 取 0.425m。

### 越障地形

内置越障赛道（Parkour 系列 + TinkerV4W 专用测试地形），障碍物依次为：楼梯 → 连续斜坡 → 对称斜坡 → 绕柱 → 连续跨栏 → 交叉斜坡；TinkerV4W 另有分离丘陵 → 连续三角波 → 连续上坡 → 阶梯越障 → 崎岖路面。

**RLBOYV2** — 地形全长 17.2m，由 Lingloong 地形按身高比例等比缩放（k = 0.4）

![RLBOYV2 地形全景](docs/images/rlboyv2_pano.png)

近景（机器人 + 楼梯 + 连续斜坡）：

![RLBOYV2 地形近景](docs/images/rlboyv2_close.png)

**Lingloong** — 地形全长 43m，原始尺寸

![Lingloong 地形全景](docs/images/lingloong_pano.png)

近景（机器人 + 楼梯 + 连续斜坡）：

![Lingloong 地形近景](docs/images/lingloong_close.png)

**TinkerV4 / TinkerV4W** — 原始 MJCF 模型改造而来（TinkerV4 取自 `tinker_sdu`，TinkerV4W 取自 `source/tinkerv4w.zip`）：TinkerV4 为 Tinker-SDU 双足（10 DOF，髋偏航 / 髋横滚 / 髋俯仰 / 膝 / 踝 ×2，趾端为 4 条 capsule 足底；髋偏航 LZ_RS00 14N·m，其余 LZ_RS02 17N·m）；TinkerV4W 为 Tinker-SDU 轮足（10 DOF，踝关节替换为连续驱动轮）。原始模型不含执行器、地面与仿真必需的传感器，已按 `sim_test` 既有约定补齐，模型资产自包含在 `sim_test/<ROBOT>/Robot/` 下。

**TinkerV4 初始站姿** — `INIT_STATE` 为 hip_roll ∓0.05 / hip_pitch −0.23 / knee 0.30 / ankle −0.14，脚底最低点距基座 0.29482m，故 `param_sim.yaml` 的 `init_height` 与 XML 中 `base_link` 初始高度均取 0.295m（`robot_config.h` 的 `INIT_HEIGHT` 同步）。

**TinkerV4W 测试地形** — 机器人前方 +x 依次布置 5 组地形（宽 3.0m，x = 0.45~12.58m，按身高 0.311m / 轮径 0.15m 缩放）：分离丘陵（坡度 10°，峰高 3/5/7.5cm）→ 连续三角波（坡度 10°，峰高 4/6/3/8/5cm）→ 连续上坡（8/10/12/14°，每段水平 0.35m，顶端 27.3cm）→ 阶梯越障（上行 2/3/4cm、顶部平台 0.35m、下行 4/3/2cm，每级深 0.15m）→ 崎岖路面（x = 9.92~12.58m，20 段随机升降平台，面高 0~5.2cm、每段升降 0.8/1.4/2.0cm，段间以随机 12°~25° 短斜坡过渡，另散布 30 块 2~5cm 高碎石，覆盖轮辙有利于考察轮足越障）。崎岖段的几何以固定随机种子生成后固化为 MJCF 中的 box 组合，运行时无随机性。

全景（机器人 + 5 组地形，由近到远）：

![TinkerV4W 地形全景](docs/images/tinkerv4w_pano.png)

近景（机器人 + 分离丘陵）：

![TinkerV4W 地形近景](docs/images/tinkerv4w_close.png)

第 5 组崎岖路面（随机升降平台 + 碎石）：

![TinkerV4W 崎岖路面](docs/images/tinkerv4w_rugged.png)

> TinkerV4、Mini、MiniFull 无双足越障地形（仅 TinkerV4W 带 5 组测试地形）；RLBOYV3 模型当前未包含 Parkour 地形。
> 上述配图可用 `python3 sim_test/tools/render_doc_images.py` 重新生成（需 `pip3 install mujoco`，OSMesa 无头渲染）；可追加 tag 参数只渲染指定图，例如 `python3 sim_test/tools/render_doc_images.py tinkerv4w_pano,tinkerv4w_rugged`、`python3 sim_test/tools/render_doc_images.py mini`。

### 可视化快捷键

| 按键 | 功能 |
|------|------|
| F1 | 显示/隐藏坐标系 |
| F2 | 显示/隐藏接触力 |
| F3 | 显示/隐藏质心 |
| F4 | 显示/隐藏执行器 |
| F5 | 显示/隐藏肌腱 |
| F6 | 显示/隐藏关节标签 |
| F7 | 切换渲染模式 (实体/透明) |
| F8 | 显示/隐藏惯量椭球 |
| F9 | 切换重力 |
| F10 | 显示/隐藏机器人网格 |
| F11 | 显示所有快捷键 |
| P | 切换悬挂模式 (释放/锁定) |
| Space | 暂停/继续仿真 |
| J | 切换虚拟遥控器 |
| Esc | 关闭窗口 |

### 鼠标操作

| 操作 | 功能 |
|------|------|
| 左键拖拽 | 旋转视角 |
| 右键拖拽 | 缩放 |
| 中键拖拽 | 平移 |
| 滚轮 | 缩放 |
| **双击** | 选择机器人 (base_link) |
| **双击后拖拽** | 施加外力/力矩 |

### 虚拟遥控器

仿真默认启用虚拟遥控器（`J` 键开启/关闭），键盘按键模拟真实手柄输入。

**ABXY 等按键 → 键盘**

| 键盘 | 手柄按钮 | 写入字段 | `key_state` 位 |
|:---:|----------|----------|:---:|
| **1** | **A** | `ocu.key_a` | bit0 |
| **2** | **B** | `ocu.key_b` | bit1 |
| **3** | **X** | `ocu.key_x` | bit3 |
| **4** | **Y** | `ocu.key_y` | bit4 |
| 5 | Start | `ocu.key_st` | bit5 |
| 6 | Back | `ocu.key_back` | bit12 |
| 7 | LR（左摇杆按下） | `ocu.key_lr` | bit10 |
| 8 | UD（方向上） | `ocu.key_ud` | bit6 |
| Q / E | LB / RB | `ocu.key_ll` / `ocu.key_rr` | bit14 / bit15 |

> Q/E 仅当机器人 `robot_config.h` 中 `RC_TURN_IS_QE = 0` 时作为 LB/RB；`RC_TURN_IS_QE = 1` 时 Q/E 用于转向（ch2）。

**摇杆 → 键盘**

| 键盘 | 通道 | 功能 |
|:---:|:---:|------|
| W / S | ch1 | 前后（左摇杆 Y，+128 / −128） |
| A / D | ch0 | 左右（左摇杆 X，−128 / +128） |
| Q / E | ch2 | 转向（仅 `RC_TURN_IS_QE = 1`） |
| ← / → | ch2 | 转向（仅 `RC_TURN_IS_QE = 0`） |
| ↑ / ↓ | ch3 | 油门 / 速度（+128 / −128） |

**各机器人转向模式**

| 机器人 | `RC_TURN_IS_QE` | 转向键 | Q/E 作用 |
|--------|:---:|:---:|--------|
| RLBOYV2 | 1 | Q / E | 转向（ch2） |
| RLBOYV3、Lingloong、TinkerV32、TinkerV4、TinkerV4W、Mini、MiniFull | 0 | ← / → | LB / RB |

实现位置：键盘 → `raw_controller_data` 在 [mujoco_sim_thread.cpp](sim_test/common/mujoco_sim_thread.cpp) 的 `sim_update_virtual_rc()`；`key_state` → `ocu.key_*` 在 [motor_data_convert.cpp](motors/motor_data_convert.cpp)，因此仿真与真实 USB 手柄的控制流完全一致。

## 编译产物

### 本机 Linux（build_arm/ 或 build_sim/）

| 文件 | 类型 | 说明 |
|------|------|------|
| `hardware_task_tinker_usbcan_o` | ELF64 PIE（AArch64 / x86_64） | 主程序（build_arm 为 ARM64，build_sim 为 x86_64） |
| `motors/Gripper/Gripper_sdk/libgripper_sdk.so` | SO（AArch64 / x86_64） | 灵巧手 SDK |
| `output/libserial.a` | 静态库 | serial 串口库 |
| `lib/libyaml-cpp.a` | 静态库 | YAML 解析库 |

### ARM64 交叉编译（build-clang/）

| 文件 | 类型 | 说明 |
|------|------|------|
| `hardware_task_tinker_usbcan_o` | ELF64 AArch64 PIE | 主程序 |
| `motors/Gripper/Gripper_sdk/libgripper_sdk.so` | SO AArch64 | 灵巧手 SDK |
| `output/libserial.a` | 静态库 | serial 串口库 |
| `lib/libyaml-cpp.a` | 静态库 | YAML 解析库 |

## 部署

将以下文件拷贝到 ARM64 设备的同一目录：

```
hardware_task_tinker_usbcan_o
libgripper_sdk.so  →  重命名为 libgripper_sdk.so.0
```

RPATH 设置为 `$ORIGIN`，程序会从自身所在目录加载 `libgripper_sdk.so`。

程序启动时从可执行文件同目录读取 `Param/param_imu.yaml` 与 `Param/param_motors.yaml`，部署时需确保该目录已放置。

### 部署脚本

```powershell
# PowerShell 一键部署（调用 deploy.sh）
powershell -ExecutionPolicy Bypass -File deploy.ps1

# 或直接使用 bash
bash deploy.sh
```

默认部署到 `odroid@192.168.8.202:/home/odroid/zdd_test_zhengxi`，可在 `deploy.sh` 中修改。

## 配置参数

### param_imu.yaml

| 字段 | 说明 |
|------|------|
| `system_param.imu_usb_enable` | IMU 类型：0=关闭，1=微雪 USB，2=超核 USB，3=Forsense RS232 |
| `system_param.imu_baudrate` | IMU 波特率（115200 / 460800 等） |
| `system_param.audio_usb_enable` | USB 音频开关 |
| `system_param.rc_usb_enable` | 遥控类型：0=关闭，1=2.4G Simple RC，2=USB 手柄 |
| `system_param.cpu_bind_num` | 主线程绑核编号 |
| `system_param.robot_id` | 机器人 ID |
| `mems_param.att_bias` / `gyro_bias` | 姿态 / 角速度零偏 |

### param_motors.yaml

| 字段 | 说明 |
|------|------|
| `system.fast_reset` | 上电快速零位标定开关 |
| `can0~can3.motor_types` | 每通道 8 个槽位的电机类型（取值见上方电机类型表） |
| `can0~can3.motor_qflag` | 编码器方向（1 / -1） |
| `can0~can3.motor_mTau` | 各关节最大输出力矩（N·m） |
| `can0~can3.motor_q_off` | 零位偏移（°） |
| `can0~can3.motor_cal` | 上电零位标定使能 |
| `can0~can3.motor_mode` | 控制模式：0=位置（MIT），1=速度 |
| `gripper_rs485.*` | RS485 夹爪串口、波特率、左右地址、行程速度与限流 |

> 仿真模式下对应文件位于 `sim_test/<ROBOT>/Param/`，由 `run_sim.sh` 自动拷贝到构建目录。

## 文件说明

| 文件 | 说明 |
|------|------|
| `CMakeLists.txt` | CMake 构建配置（含 SIM 仿真模式） |
| `build.sh` | Linux 编译脚本（ARM64 硬件 / MuJoCo 仿真） |
| `run_sim.sh` | 启动 MuJoCo 仿真（支持 `--robot` / `--no-viewer` / `--no-build`） |
| `toolchain-arm64-linux.cmake` | Linux 主机 ARM64 交叉编译 toolchain |
| `toolchain-clang.cmake` | Clang 交叉编译 toolchain（编译器、sysroot、链接器） |
| `run_cmake_clang.ps1` | Windows 交叉编译脚本（ARM64 部署） |
| `deploy.ps1` / `deploy.sh` | 部署到目标设备脚本 |
| `.clangd` | clangd 语言服务器配置 |
| `build/sysroot/` | ARM64 系统库 |
| `sim_test/` | MuJoCo 仿真相关文件 |
| `sim_test/tools/` | 文档配图渲染脚本（模型图 / 地形图） |
| `docs/images/` | README 配图（各机器人模型图、地形全景 / 近景图） |

### 仿真模块 (公共代码 + 机器人目录隔离)

| 目录 | 机器人 | DOF |
|------|--------|-----|
| `sim_test/common/` | 公共仿真代码（所有机器人共用） | — |
| `sim_test/RLBOYV3/` | RL_BOYV3 双足 | 10 |
| `sim_test/RLBOYV2/` | RLBOYV2 双足 | 10 |
| `sim_test/Lingloong/` | Lingloong 人形 | 28 |
| `sim_test/TinkerV32/` | TinkerV32 双足 | 12 |
| `sim_test/TinkerV4/` | TinkerV4 双足（Tinker-SDU） | 10 |
| `sim_test/TinkerV4W/` | TinkerV4W 轮足（Tinker-SDU） | 10 |
| `sim_test/Mini/` | Mini 双足（RLBoy mini v1） | 10 |
| `sim_test/MiniFull/` | MiniFull 全自由度（复用 Mini 模型资产） | 20 |

`sim_test/common/` 包含：

| 文件 | 说明 |
|------|------|
| `mujoco_sim_thread.cpp/h` | 仿真主线程（渲染、键盘、鼠标交互） |
| `sim_feedback.cpp/h` | 反馈写入（关节状态 + IMU 数据） |
| `sim_control.cpp/h` | 控制读取（PD + 前馈力矩） |

每个机器人目录下包含：

| 文件 | 说明 |
|------|------|
| `param_sim.yaml` | 仿真配置（XML 路径、步长、viewer、初始高度） |
| `Param/` | `param_motors.yaml` / `param_imu.yaml` |
| `robot_config.h` | 关节映射与机器人参数 |
| `Robot/` | MJCF 模型、meshes、验证脚本 |

### 仿真参数

| 参数 | 值 | 说明 |
|------|------|------|
| 仿真频率 | 500 Hz | 物理步进频率，由各机器人 `param_sim.yaml` 的 `dt: 0.002` 决定（未配置时缺省 0.001s） |
| 渲染频率 | 30 Hz | 可视化刷新频率 |
| 关节阻尼 | 0.15 | 关节速度阻尼 |
| 关节摩擦 | 0.2 | 关节摩擦损失 |
| 足部阻尼 | 2.0 | 足部关节额外阻尼 |
| 地面摩擦 | 1.0 | 滑动摩擦系数 |
| 悬挂高度 | `param_sim.yaml` 的 `init_height` | 初始基座高度（m），同时用于初始化与悬挂锁定；缺省值：RLBOYV3=0.48、RLBOYV2=0.50、Lingloong=0.99、TinkerV32=0.41、TinkerV4=0.42、TinkerV4W=0.311、Mini=0.418、MiniFull=0.425 |

### 轮足驱动约定（TinkerV4W）

TinkerV4W 的左右驱动轮在 MJCF 中是**连续关节**（`limited="false"`）+ `<motor>` 力矩执行器，公共仿真控制律未做速度模式适配，因此：

| 约定 | 说明 |
|------|------|
| 轮子槽位 `kp` 必须为 0 | 仿真控制律为 `tau = kp*(set_q - q) - kd*qd + set_t`，非零 `kp` 会把轮子拉回 `set_q` 位置，表现为"轮子锁死" |
| 靠 `set_t` 前馈驱动 | 轮子的前进/后退力矩由上位机通过 `set_t` 下发；轮子转速由 XML 关节阻尼（`damping=0.05`）自然限制 |
| 也可整机器人 `stiff=0` | 上位机刚度增益置 0 时比例项被整体缩放掉，轮子同样可自由转动（但腿部也失去位置保持） |
| 反馈 `q_now` 会单调累积 | 连续关节无角度回绕，轮子槽位的角度反馈随滚动持续增大/减小，速度反馈 `qd_now` 正常 |

对应地，`sim_test/TinkerV4W/Param/param_motors.yaml` 中轮子槽位（每通道第 5 槽）标记为 `motor_mode: 1`（速度模式），提示上位机该槽位不应下发位置指令；仿真线程当前不消费 `control_mode`，该字段仅作约定记录。

## 子模块

| 目录 | 链接方式 | 说明 |
|------|----------|------|
| `third_parts/serial/` | 静态 | 串口通信 |
| `third_parts/yaml-cpp/` | 静态 | YAML 配置解析 |
| `motors/Gripper/Gripper_sdk/` | 动态 | 灵巧手 SDK（SO 文件随主程序部署） |

## 源码目录

```
src/        主程序入口（main, global_config, common, sys_timer）
drivers/    驱动层（spi, serial, audio）
inc/        公共头文件（base_struct, spi_node, imu_cmd, global_config 等）
motors/
├── BLDC/       BLDC 电机（MIT: DM/LZ, ECOS: EC, 维泰）
├── Hand/       LinkerHand O6 灵巧手（SocketCAN）
├── Servo/      飞特串口舵机（FT_SERVO）
├── Gripper/    RS485 夹爪 + Gripper_sdk
└── *.cpp       SocketCAN 线程、电机数据转换
sensors/    IMU（微雪 / 超核 / Forsense RS232）、磁定向
remote/     遥控（USB 手柄, Simple RC 2.4G）
sim_test/
├── common/         公共仿真代码（mujoco_sim_thread / sim_feedback / sim_control）
├── RLBOYV3/        RL_BOYV3 仿真 (10DOF 双足)
│   ├── Param/                  参数配置
│   ├── param_sim.yaml          仿真配置
│   ├── robot_config.h          关节映射
│   └── Robot/                  MJCF、meshes
├── RLBOYV2/        RLBOYV2 仿真 (10DOF 双足)
│   └── ...（同上结构）
├── Lingloong/      Lingloong 仿真 (28DOF 人形)
│   └── ...（同上结构）
├── TinkerV32/      TinkerV32 仿真 (12DOF 双足)
│   └── ...（同上结构）
├── TinkerV4/       TinkerV4 仿真 (10DOF 双足, Tinker-SDU)
│   └── ...（同上结构）
├── TinkerV4W/      TinkerV4W 仿真 (10DOF 轮足, Tinker-SDU)
│   └── ...（同上结构，踝关节为连续驱动轮，见"轮足驱动约定"）
├── Mini/           Mini 仿真 (10DOF 双足, RLBoy mini v1)
│   └── ...（同上结构，含 Robot/xmls/{mini.xml, mini_full.xml, rlboy.xml, mini_v1.xml} 与 urdf/）
└── MiniFull/       MiniFull 仿真 (20DOF 全自由度: 腿+腰+颈+双臂, 复用 Mini/Robot 模型资产)
    └── ...（同上结构，无 Robot/ 目录；param_sim.yaml 的 xml_path 指向 sim_test/Mini/Robot/xmls/mini_full.xml）
```
