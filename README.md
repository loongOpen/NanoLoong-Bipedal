# NanoLoong-Bipedal · 青龙 Nano v2.0

> 60cm 级全无刷双足机器人：整机机械结构 + 硬件电气 + 三层软件栈，支持 x86_64 MuJoCo 仿真与 ARM64 实机双模式，零硬件成本即可复现双足 RL 步态控制全流程。

> 最新版本（2026.12）—— [📦 NanoLoong v2.0.0 ](https://github.com/loongOpen/NanoLoong-Bipedal/releases/tag/v2.0.0) · [⬇️ 下载完整资料包]


[![Release](https://img.shields.io/github/v/release/loongOpen/NanoLoong-Bipedal?label=release&color=red)](https://github.com/loongOpen/NanoLoong-Bipedal/releases)
[![License](https://img.shields.io/badge/license-Apache--2.0-blue)](LICENSE)
[![Platform](https://img.shields.io/badge/platform-x86__64%20%7C%20ARM64-lightgrey)]()
[![Sim](https://img.shields.io/badge/sim-MuJoCo%20%7C%20Isaac%20Gym-orange)]()

<img width="270" height="405.25" alt="9a94af3d32b33d288ef84b5a40f02a5a" src="https://github.com/user-attachments/assets/fddedc2b-c017-497f-a6b9-1ea5db6569d9" />

</table><img width="270" height="405.25" alt="未命名的设计 (1)" src="https://github.com/user-attachments/assets/3eed887f-bb00-4480-901d-78323895ada9" />


## 最新版本 v2.0.0

> **2026-12 发布** · [📦 Release 详情](https://github.com/loongOpen/NanoLoong-Bipedal/releases/tag/v2.0.0) · [⬇️ 下载完整资料包](https://github.com/loongOpen/NanoLoong-Bipedal/releases/download/v2.0.0/NanoLoong_v2.0.0.zip)（357 MB） · [全部版本](https://github.com/loongOpen/NanoLoong-Bipedal/releases)

开源内容包含青龙 Nano v2.0 的整机机械结构、硬件电气原理与三层软件栈。

| 发布项    | 内容                           | 位置                                        |
| ------ | ---------------------------- | ----------------------------------------- |
| 整机机械结构 | STEP 总装、URDF、切割件、3D 打印件、机加工件 | `OmniBotSeries/`                          |
| 硬件电气原理 | 主控板与遥控器板卡原理图、PCB             | `OmniBotHub/PCB`、`OmniBotTele/PCB`        |
| 运动控制层  | 训练、sim2sim、策略导出全链路           | `OmniBotCtrl/`                            |
| 硬件抽象层  | 板上 Linux 程序 + STM32 固件       | `OmniBotHub/`                             |
| 上位接口层  | OCU 遥控上位机与参数                 | `OmniBotHmi/`                             |
| 双运行模式  | x86_64 MuJoCo 仿真 / ARM64 实机  | `policy_x64_cpu.so`、`policy_arm64_cpu.so` |

**资产校验**

```
NanoLoong_v2.0.0.zip
sha256: 096957f1f0d7f5559b97e6c06c05981a66470b30cb55779d10462af295188280
size:   357 MB
```


> ⚠️ 机械 / 电气大文件只随 Release 资产分发，`git clone` 拿不到完整资料。需要实物复刻请下载上面的 zip。

**历史版本**

- **v1.0.0**（2025-04-05）：首个公开版本，放出两组训练好的策略与真机演示视频。[查看](https://github.com/loongOpen/NanoLoong-Bipedal/releases)

---

---

## 目录

- [项目简介](#项目简介)
- [仓库结构](#仓库结构)
- [快速开始](#快速开始)
  - [路线 A：纯仿真（零硬件，x86_64）](#路线-a纯仿真零硬件x86_64)
  - [路线 B：实机部署（ARM64）](#路线-b实机部署arm64)
  - [路线 C：训练自己的策略](#路线-c训练自己的策略)
- [硬件资料](#硬件资料)
- [遥控器与上位机](#遥控器与上位机)
- [已知问题与注意事项](#已知问题与注意事项)
- [技术文档](#技术文档)
- [许可证](#许可证)
- [致谢](#致谢)

---

## 项目简介

NanoLoong（青龙 Nano）是一台身高 60cm 的高性能双足机器人，整机采用无刷电机直驱，运行强化学习步态策略，整机成本控制在 1.5 万元人民币以内。项目开源了从机械结构、电气原理到运动控制算法的完整链路，目标是让开发者**不买硬件也能把双足 RL 全流程跑通**，买硬件也能照着图纸复刻一台。

| 项目 | 参数 |
| --- | --- |
| 身高 | 60 cm |
| 关节数 | 10（双足，每腿 5 DOF） |
| 执行器 | 全无刷电机 |
| 控制频率 | 策略 100 Hz / 底层 1 kHz |
| 整机成本 | < ¥15,000 |
| 仿真 | MuJoCo（sim2sim）、Isaac Gym（训练） |
| 部署 | x86_64 CPU / ARM64 CPU（TVM 编译 `.so`） |

<!-- TODO(维护者)：补充额定扭矩、电池、续航、通信总线（CAN/UDP/LCM）等实测参数 -->

### 术语对照

| 名称 | 含义 |
| --- | --- |
| NanoLoong / 青龙 Nano | 本仓库对应的机器人产品名 |
| Tinker / Tinker V2 | 该机型在技术文档与 B 站视频中的项目名 |
| `TinkerV2_URDF` | 仿真与实机共用的 10 自由度模型 |
| `tinymal` / `taitan` / `go2` | `resources/` 内附带的其它机型模型，供算法对照复用，非本机 |



---

## 仓库结构

```
NanoLoong-Bipedal/
├── OmniBotCtrl/          # 运动控制层：训练、sim2sim、策略导出
│   └── OmniBotCtrl/
│       ├── train.py            # Isaac Gym 训练入口
│       ├── play.py             # 仿真回放 + 导出 modelt.pt / model_jitt.pt
│       ├── sim2sim_tinker.py   # MuJoCo sim2sim（Tinker / TinkerV2）
│       ├── sim2sim_tinymal.py  # MuJoCo sim2sim（tinymal）
│       ├── sim2sim_taitan.py   # MuJoCo sim2sim（taitan）
│       ├── pt2onnx.py          # PyTorch → ONNX
│       ├── pt2tvm.py           # PyTorch → TVM → policy_*.so
│       ├── policy_x64_cpu.so   # x86_64 仿真用策略库
│       ├── policy_arm64_cpu.so # ARM64 实机用策略库
│       ├── global_config.py    # ⚠️ 机型 / 步态 / 模型路径配置
│       ├── update1.sh          # ⚠️ 部署脚本（含硬编码 IP 与密码）
│       ├── algorithm/          # PPO / NP3O
│       ├── configs/            # 各机型 stand / trot 配置
│       ├── envs/               # 环境定义
│       ├── modules/            # Actor-Critic / Transformer / 状态估计
│       ├── runner/             # 约束策略训练循环
│       ├── resources/          # URDF + MuJoCo XML（tinker / TinkerV2 / tinymal / taitan / go2）
│       ├── sim2sim_lcm/        # C++ LCM/UDP 桥接（实机通信）
│       └── back_sim2sim/       # LCM / UDP 版 sim2sim 脚本
├── OmniBotHub/           # 硬件抽象层：板上 Linux 程序 + STM32 固件 + 主板 PCB
│   ├── Linux/            # control_task2 / navigation_task2 / release / 参数下载脚本
│   ├── Stm32/            # 关节与传感器固件
│   └── PCB/              # 主控板原理图与 PCB
├── OmniBotHmi/           # 上位接口：OCU 遥控上位机 + 参数
├── OmniBotTele/          # 遥控器：ESP32 / STM32 / PCB / 外壳
├── OmniBotSeries/        # 机械结构：STEP 总装、URDF、切割、打印、机加工
├── Home_Image/           # README 用图片与演示视频
└── LICENSE               # Apache-2.0
```

三层软件的职责边界：

| 层 | 目录 | 跑在哪 | 负责什么 |
| --- | --- | --- | --- |
| 运动控制 | `OmniBotCtrl` | PC / 板载 ARM | 策略推理、观测组装、PD 控制 |
| 硬件抽象 | `OmniBotHub` | 板载 Linux + STM32 | 关节 CAN 收发、IMU 读取、状态上报 |
| 上位接口 | `OmniBotHmi` | 手机 / PC | 遥控指令下发、状态可视化、参数配置 |

---

## 快速开始

三条路线按需选择，**第一次接触建议只走路线 A**，不碰硬件就能看到机器人走起来。

### 路线 A：纯仿真（零硬件，x86_64）

**环境要求**：Ubuntu 20.04+ / x86_64 / Python 3.8 / 无需 GPU。

```bash
# 1. 获取代码（只跑仿真，git clone 即可）
git clone https://github.com/loongOpen/NanoLoong-Bipedal.git
cd NanoLoong-Bipedal/OmniBotCtrl/OmniBotCtrl

# 2. 安装依赖
conda create -n nanoloong python=3.8 -y && conda activate nanoloong
pip install torch numpy scipy tqdm mujoco mujoco_viewer

# 3. 直接跑（仓库内已带 modelt.pt 与 .so）
python sim2sim_tinker.py --load_model ./modelt.pt
```

带起伏地形的仿真：

```bash
python sim2sim_tinker.py --load_model ./modelt.pt --terrain
```

**默认行为**：策略 100 Hz 推理（`dt=0.001`，`decimation=20`），PD 参数 `kp=15 / kd=0.5`，力矩上限 `20 N·m`，前进速度由 `global_config.py` 的 `SPD_X` 控制。

> 想改前进速度 / 转向：编辑 `global_config.py` 里的 `SPD_X`、`SPD_Y`、`SPD_YAW`，无需重新训练。

### 路线 B：实机部署（ARM64）

**环境要求**：板载计算单元（ARM64 Linux，默认用户名 `nvidia`）/ 已完成 `OmniBotHub` 固件烧录 / 与上位机同一网段。

```bash
# 1. 编译 LCM/UDP 桥接
cd OmniBotCtrl/OmniBotCtrl/sim2sim_lcm
mkdir -p build && cd build
cmake .. && make -j

# 2. 修改部署脚本（重要，见下方注意事项）
cd ../..
vim update1.sh   # 改 remote_host / remote_user / remote_path / password

# 3. 一键部署并启动
./update1.sh
```

`update1.sh` 会把 `modelt.pt`、`model_jitt.pt` 传到板上，并在板上 `build/` 目录执行 `./udp_publisher_tinker`。

> ⚠️ 仓库里的 `update1.sh` 是作者本机脚本，写死了 `nvidia@192.168.1.146` 和密码 `1`。**部署前必须改成自己的板子 IP 与凭据**，否则脚本会连到不存在的机器。

### 路线 C：训练自己的策略

```bash
# 1. 训练（需要 Isaac Gym + NVIDIA GPU）
#    先在 global_config.py 中设置 ROBOT_SEL='Tinker'、GAIT_SEL='Trot'
python train.py

# 2. 回放并导出策略
#    ⚠️ 先改 global_config.py 的 PLAY_DIR 指向自己的 checkpoint
python play.py            # 产出 modelt.pt 与 model_jitt.pt

# 3. 导出部署库
python pt2tvm.py          # 产出 policy_x64_cpu.so / policy_arm64_cpu.so
```

训练依赖：Isaac Gym Preview 4、PyTorch 1.10+、`wandb`（可选，日志目录已内置）。

---

## 硬件资料

| 资料 | 位置 |
| --- | --- |
| 机械总装 STEP | `OmniBotSeries/TinkerV2_URDF_Head.STEP` |
| 仿真/实机 URDF | `OmniBotSeries/URDF/TinkerV2_URDF/` |
| 切割件 / 3D 打印件 / 机加工件 | `OmniBotSeries/切割`、`打印`、`机加工` |
| 主控板原理图与 PCB | `OmniBotHub/PCB` |
| 关节固件（STM32） | `OmniBotHub/Stm32` |
| 遥控器全套 | `OmniBotTele`（ESP32 / STM32 / PCB / 外壳） |
| BOM 清单 | 见[技术文档](#技术文档)中的 BOM 页 |


**装配顺序建议**：机械总装 → 关节固件烧录 → 主控板通电自检 → IMU 标定 → 仿真对齐 → 上机试走。

---

## 遥控器与上位机

- **遥控器**：`OmniBotTele/` 提供 ESP32 + STM32 双方案硬件与固件，含外壳模型。
- **上位机**：`OmniBotHmi/OCU_software` 为 OCU 遥控软件，`ocu_param.txt` 为默认参数，`imu1.JPG`、`robot.jpg` 为标定参考图。
- **语音交互**：可加装小智 AI 模块接入大模型对话，参考 [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)。

---

## 已知问题与注意事项

1. **`global_config.py` 是必改项**。`PLAY_DIR` 目前是作者本机绝对路径（`/home/rx/Downloads/...`），不改会直接 `FileNotFoundError`。
2. **`update1.sh` 含明文 IP 与密码**，仅作示例，请勿直接用于生产网络。
3. **训练与仿真是两套环境**：`play.py` / `train.py` 依赖 Isaac Gym；`sim2sim_*.py` 依赖 MuJoCo。两者不要装在同一个环境里互相污染。
4. **策略文件不是纯 JIT 模型**：`modelt.pt` 只含权重，必须 `torch.load`，不能 `torch.jit.load`。
5. **仓库内混有构建产物**（`__pycache__`、`sim2sim_lcm/build/CMakeCache.txt`、`MUJOCO_LOG.TXT` 等），clone 后可按需清理。

---

## 技术文档

完整图文教程、BOM、装配指导、固件升级说明维护在飞书知识库：

- 📘 [项目总览与构建指南](https://hcn64ij2s2xr.feishu.cn/wiki/AZJxwlvEpiWnRrkeBbGc21U9n7f)
- 📐 [CAD / PCB / BOM](https://hcn64ij2s2xr.feishu.cn/wiki/DPWDwNWaZiGNvpkbRrGcBXCHn7d)
- 🔧 [装配指导](https://hcn64ij2s2xr.feishu.cn/wiki/FqmXwnRYliwYFbkXCO7csSHWnfh)
- 💻 [软件部署指南](https://hcn64ij2s2xr.feishu.cn/wiki/MJ25wew9PijvXlkIoH7cZ9e4nCh)
- 🧠 [策略训练指南](https://hcn64ij2s2xr.feishu.cn/wiki/LJxZwgL1diHB8ykKU1acFnXknOf)

<!-- TODO(维护者)：发版说明提到"使用说明和技术文档见 docs"，但仓库当前没有 docs/ 目录。
     建议二选一：① 在仓库根目录补 docs/ 并让上面链接指向仓库内；② 把发版说明改成指向飞书。 -->

**视频演示**：[B 站 · 青龙 Nano 详情介绍](https://www.bilibili.com/video/BV1FRZoY1ExW/)

---

## 许可证

本项目采用 [Apache License 2.0](LICENSE) 开源。商用请保留版权与许可声明。

<!-- TODO(维护者)：如机械图纸或 PCB 另有授权条款（如 CC BY-NC-SA），请在此分项说明 -->

---

## 致谢

感谢 OpenLoong 开源社区、所有提交 Issue 与 PR 的开发者，以及在真机上反复踩坑验证的早期用户。

如果这个项目对你有帮助，欢迎 Star ⭐ 与提交 PR。
