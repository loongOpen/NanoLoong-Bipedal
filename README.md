# NanoLoong-Bipedal · 青龙 Nano

青龙 Nano 是一款采用无刷电机直驱的小型双足机器人，双腿共 10 个自由度。仓库提供机械图纸、物料清单、电气资料及运动控制软件，可用于强化学习步态仿真、实机部署和二次开发。

<img width="270" alt="青龙 Nano 机器人照片 1" src="https://github.com/user-attachments/assets/fddedc2b-c017-497f-a6b9-1ea5db6569d9" />
<img width="270" alt="青龙 Nano 机器人照片 2" src="https://github.com/user-attachments/assets/3eed887f-bb00-4480-901d-78323895ada9" />

[哔哩哔哩演示视频](https://www.bilibili.com/video/BV1FRZoY1ExW/) · [全部发布版本](https://github.com/loongOpen/NanoLoong-Bipedal/releases)

| 版本 | 适用场景 | 入口 |
| --- | --- | --- |
| **v2.0** | 按新图纸装配，使用 Omni-Rob-Lab 做 MuJoCo 仿真或部署 ARM64 程序 | [v2.0 资料与使用指南](#v20-资料与使用指南) |
| **v1.0** | 复现原版 Tinker 工程，使用 OmniBotCtrl 训练或运行已有策略，查阅原版固件和遥控器资料 | [v1.0 原版资料与使用指南](#v10-原版资料与使用指南) |

## v2.0 资料与使用指南

[Release v2.0.0](https://github.com/loongOpen/NanoLoong-Bipedal/releases/tag/v2.0.0) · [下载 v2.0.0 资料包](https://github.com/loongOpen/NanoLoong-Bipedal/releases/download/v2.0.0/NanoLoong_v2.0.0.zip)

### 仓库目录

| 目录 | 内容 |
| --- | --- |
| [v2.0_BOM表](v2.0_BOM表/) | 整机 EBOM，用物料号查找对应工程图 |
| [v2.0_三维模型](v2.0_三维模型/) | 39 个结构件的 STEP 模型和配套 PDF 工程图 |
| [v2.0_硬件接线图](v2.0_硬件接线图/) | 整机电气原理和连接关系 |
| [v2.0_硬件电路板开源资料](v2.0_硬件电路板开源资料/) | 24V 电源板制板文件、XT302 转接资料 |
| [v2.0_下位机代码](v2.0_下位机代码/) | Omni-Rob-Lab 运动控制、硬件抽象和通信接口工程 |
| [v2.0_稳定版本](v2.0_稳定版本/) | `omni_nano_weixue` ARM64 程序、策略、参数及部署文件 |
| [v2.0_使用说明及技术文档](v2.0_使用说明及技术文档/) | 仿真、实机部署、软件架构和硬件资料说明 |

### 软件工程

| 工程 | 职责 |
| --- | --- |
| [omni-rob-lab-control](v2.0_下位机代码/Omni-Rob-Lab/omni-rob-lab-control/) | 推理 ONNX 步态策略、维护步态状态机、生成关节指令 |
| [omni-rob-lab-hardware](v2.0_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware/) | 接入电机和传感器，或以 MuJoCo 提供仿真反馈 |
| [omni-rob-lab-interface](v2.0_下位机代码/Omni-Rob-Lab/omni-rob-lab-interface/) | 在 UDP 与共享内存之间转发遥控和上位机数据 |

### 快速开始（x86_64 仿真）

在 Ubuntu 20.04 或 22.04 的 x86_64 桌面环境准备 GCC、CMake、Python 和 MuJoCo。下面沿用使用指南中的 **Mini 示例配置** 验证 Omni-Rob-Lab 的仿真流程。两个终端均从仓库根目录开始。

终端 1 启动 MuJoCo 硬件仿真。

```bash
cd v2.0_下位机代码/Omni-Rob-Lab/omni-rob-lab-hardware
bash run_sim.sh --robot=Mini
```

终端 2 编译并运行对应的控制程序。

```bash
cd v2.0_下位机代码/Omni-Rob-Lab/omni-rob-lab-control
bash build.sh --sim --robot=Mini
bash run_sim.sh Mini
```

仿真依赖、可选 UDP 接口、机型切换及故障排查见 [使用指南](v2.0_使用说明及技术文档/使用指南.md)。

### 实机部署与技术文档

- **部署** · 从 [ARM64 稳定版](v2.0_稳定版本/omni_nano_weixue/) 查看程序、`Param/`、`Model_LAB/` 和 `deploy/`，按[使用指南](v2.0_使用说明及技术文档/使用指南.md)核对系统环境、机型参数和启动顺序。
- **硬件** · [硬件资料说明](v2.0_使用说明及技术文档/硬件资料说明.md)介绍工程图与 EBOM 的对应关系，并列出 EBOM 与接线图之间的选型差异。
- **软件** · [技术文档](v2.0_使用说明及技术文档/技术文档.md)介绍三进程架构、共享内存、策略接口和参数体系。
- **版本说明** · [资料包概览](v2.0_使用说明及技术文档/资料包概览.md)汇总支持机型、更新记录和常见问题。

## v1.0 原版资料与使用指南

原版保留 OmniBot 工程及其目录命名，根目录以 `v1.0_` 标记。

| 目录 | 内容 |
| --- | --- |
| [v1.0_OmniBotCtrl](v1.0_OmniBotCtrl/OmniBotCtrl/) | Isaac Gym 训练、MuJoCo sim2sim、已有策略和导出脚本 |
| [v1.0_OmniBotHub](v1.0_OmniBotHub/) | 下位机 Linux 程序、STM32 固件和主控板 PCB |
| [v1.0_OmniBotHmi](v1.0_OmniBotHmi/) | OCU 上位机、参数和标定资料 |
| [v1.0_OmniBotTele](v1.0_OmniBotTele/) | 遥控器固件、PCB 和外壳 |
| [v1.0_OmniBotSeries](v1.0_OmniBotSeries/) | 原版结构件、总装模型和 URDF |
| [v1.0_Home_Image](v1.0_Home_Image/) | 原版图片和演示视频 |

### 运行原版 Tinker 仿真

在 x86_64 环境中使用 Python 3.8，并按原工程文档安装依赖。进入仓库根目录后，可用随仓库提供的 `modelt.pt` 启动仿真。

```bash
cd v1.0_OmniBotCtrl/OmniBotCtrl
python sim2sim_tinker.py --load_model ./modelt.pt
```

训练和回放入口分别为 `train.py` 和 `play.py`。按需查阅 [项目总览](https://hcn64ij2s2xr.feishu.cn/wiki/AZJxwlvEpiWnRrkeBbGc21U9n7f)、[CAD、PCB 与 BOM](https://hcn64ij2s2xr.feishu.cn/wiki/DPWDwNWaZiGNvpkbRrGcBXCHn7d)、[装配指导](https://hcn64ij2s2xr.feishu.cn/wiki/FqmXwnRYliwYFbkXCO7csSHWnfh)、[软件部署](https://hcn64ij2s2xr.feishu.cn/wiki/MJ25wew9PijvXlkIoH7cZ9e4nCh)和[策略训练指南](https://hcn64ij2s2xr.feishu.cn/wiki/LJxZwgL1diHB8ykKU1acFnXknOf)。

## 许可证

仓库采用 [Apache License 2.0](LICENSE)。v2.0 资料包附带[许可证副本](v2.0_使用说明及技术文档/LICENSE)，第三方组件遵循各自随附的许可证。
