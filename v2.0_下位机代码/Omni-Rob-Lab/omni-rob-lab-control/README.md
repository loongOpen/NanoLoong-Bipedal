# omni-rob-lab-control

机器人运动控制主程序（X86_64 仿真 + ARM64 实机），支持多机型 RL 策略热切换：
- **ARM64 实机模式**：运行在 ARM64 Linux 平台（Radxa / CoolPi 等），通过 USB-CAN 与电机驱动板通信
- **x86_64 仿真模式**：运行在 x86_64 Linux 平台，配合 MuJoCo 仿真进行算法验证

已适配机型：LingLoong 系列、RL Boy V2/V3、Tinker V3/V4/V4W（轮足）、Mini（全身双足 + LSTM 递归策略 + 上身按键动作）。

---

## x86_64 仿真模式

在 x86_64 Linux 上编译运行，与 `omni-rob-lab-hardware` 的 MuJoCo 仿真配合。

### 编译与运行

```bash
# 默认机器人 (RLBOYV3)
bash run_sim.sh

# 指定机器人(三种写法等价)
bash run_sim.sh Mini
bash run_sim.sh --robot=Mini
bash run_sim.sh --robot Mini

# 跳过编译直接运行
bash run_sim.sh Mini --no-build

# 删除 build_sim_Mini 后交给 build.sh 重新 configure + 全量编译，再运行
bash run_sim.sh Mini --clean

# 查看用法
bash run_sim.sh --help
```

| 参数 | 说明 |
|------|------|
| `<机器人>` / `--robot=X` / `--robot X` | 指定机型（对应 `sim_test/` 目录名），默认 `RLBOYV3` |
| `--no-build` | 跳过增量编译直接运行（要求构建目录已 configure 且二进制存在） |
| `--build` | 强制增量编译（默认行为） |
| `--clean` | 删除构建目录，交给 `build.sh --sim --robot=X --clean` 全量重建后再运行 |
| `-h` / `--help` | 打印脚本头部的用法注释 |

> `run_sim.sh` **不同步机型宏**，只做一致性检查；切机型仍然要先跑 `bash build.sh --sim --robot=X`。

只编译不运行用 `build.sh`（切机型必须走这里，它会同步 `vmc_inc/base_struct.h` 的机型宏）：

```bash
# 编译指定机型（自动把对应 ROBOT_* 宏置 1，其余置 0）
bash build.sh --sim --robot=Mini

# 不带 --robot= 时不动 base_struct.h，沿用当前手设的宏
bash build.sh --sim

# 显式控制宏同步：--auto-macro 强制同步 / --keep-macro 强制不动
bash build.sh --sim --auto-macro
bash build.sh --sim --keep-macro
```

### 支持的机器人

`--robot=` 参数对应 `sim_test/` 下的目录名；同一目录下可能有多个策略变体，由 `vmc_inc/base_struct.h` 的宏选择。

| `--robot=` | 机器人 | DOF | 模型文件 | 策略宏 |
|------------|--------|-----|----------|--------|
| `LingLoong` | 灵龙基础版 | 14 | policy.onnx | `ROBOT_LINGLOONG` |
| `LingLoong_zdd` | 灵龙 ZDD 策略 | 14 | lite_yuhan_11000X.onnx | `ROBOT_LINGLOONG` |
| `RLBOYV2` | RL Boy V2 | 10 | policy.onnx (obs 410) | `ROBOT_RLBOYV2_ONNX_MJLAB` |
| `RLBOYV3` | RL Boy V3 | 10 | policy.onnx (obs 400) | `ROBOT_RLBOYV3_ONNX_MJLAB` |
| `TinkerV3` | Tinker V3 双足 | 12 | policy.onnx (obs 460) | `ROBOT_TINKERV3_ONNX` / `ROBOT_TINKERV3_ONNX_MJLAB` |
| `TinkerV3` | Tinker V3 allobs 变体 | 12 | **policy_all.onnx** (obs 620) | `ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB` |
| `TinkerV4` | Tinker V4 双足 | 10 | policy.onnx (obs 924) | `ROBOT_TINKERV4_ONNX_MJLAB` |
| `TinkerV4W` | Tinker V4W **轮足** | 10（8 腿 + 2 轮） | policy.onnx (obs 819) | `ROBOT_TINKERV4W_ONNX_MJLAB` |
| `Mini` | Mini 全身双足 | 10 | policy.onnx（LSTM：obs 44 + 4×256 状态） | `ROBOT_MINI_ONNX_MJLAB` |

> 同一个 `--robot=TinkerV3` 目录对应 3 个策略变体。切换 `ROBOT_*` 宏后**必须重新编译**（`bash build.sh --sim --robot=TinkerV3`），`run_sim.sh` 的增量编译不会重新生成策略逻辑。

> **Mini（LSTM 递归策略，与其它机型思路不同）**
> `sim_test/Mini/Onnx/policy.onnx` 是递归策略，不做历史帧堆叠：
> - 输入：`obs[1,44]`（**单帧**）+ `est_h_in` / `act_h_in` / `est_c_in` / `act_c_in`（各 `[1,1,256]`）
> - 输出：`actions[1,10]` + `est_h_out` / `act_h_out` / `est_c_out` / `act_c_out`（各 `[1,1,256]`）
>
> 历史信息由 LSTM 隐态携带，部署侧每帧把 4 路状态回灌即可，接口见下方「递归（LSTM/RNN）策略的多路推理」。
> 推理周期用 `vmc_all.net_run_dt1`（读 `param_gait.yaml` 的 `rl_gait.net_run_dt1`，未配置时等同 `net_run_dt`）。
>
> 另：`run_sim.sh` 不做机型宏同步，运行 Mini 前必须先跑 `bash build.sh --sim --robot=Mini`（否则增量编译会用当前宏重编成别的机型）。

当前仓库默认（`vmc_inc/base_struct.h`）：

```c
#define ROBOT_TINKERV4_ONNX_MJLAB        0
#define ROBOT_TINKERV4W_ONNX_MJLAB       0
#define ROBOT_MINI_ONNX_MJLAB            1   // 默认: Mini 全身双足 + policy.onnx (LSTM: obs 44 + 4×256 状态)
```

> 机型宏由 `base_struct.h` 的 `#if (... ) > 1 → #error` 自检保护：同时打开两个宏会在编译期直接报错（也可避免链接期同名全局符号重复定义）。

### 步态网络模型输入定义

各机器人使用独立的 RL 策略网络（`gait_src/rl_*.cpp`），单帧观测向量的维度、字段顺序、历史帧堆叠方式均不一致。切换机器人时需同时保证：

1. `vmc_inc/base_struct.h` 中对应的 `ROBOT_*` 宏置 1（且其余为 0）
2. `sim_test/<机器人>/Onnx/policy.onnx` 的网络输入维度与下表一致
3. 参数字典键顺序（`robot_param.cpp`）与该模型的 DOF 一致

#### 输入维度规格

| 策略文件 | 编译宏 | 机器人 | DOF | 单帧 obs | 历史帧 | 总输入 | 动作维度 |
|----------|--------|--------|-----|----------|--------|--------|----------|
| `rl_lingloong_onnx.cpp` | `ROBOT_LINGLOONG` / `ROBOT_LINGLOONG_RUNNING` | 灵龙 14DOF | 14 | 56 | 21 | 1176 | 14 |
| `rl_linglong_onnx_mjlab.cpp` | `ROBOT_LINGLOONG_ONNX_MJLAB` | 灵龙 mjlab | 14 | 52 | 10 | 520 | 14 |
| `rl_rlboyv2_onnx_mjlab.cpp` | `ROBOT_RLBOYV2_ONNX_MJLAB` | RL Boy V2 | 10 | 41 | 10 | 410 | 10 |
| `rl_rlboyv3_onnx_mjlab.cpp` | `ROBOT_RLBOYV3_ONNX_MJLAB` | RL Boy V3 | 10 | 40 | 10 | 400 | 10 |
| `rl_tinkerv3_onnx.cpp` | `ROBOT_TINKERV3_ONNX` | Tinker V3 | 12 | 46 | 10 | 460 | 12 |
| `rl_tinkerv3_onnx_mjlab.cpp` | `ROBOT_TINKERV3_ONNX_MJLAB` | Tinker V3 mjlab | 12 | 46 | 10 | 460 | 12 |
| `rl_tinkerv3_allobs_onnx_mjlab.cpp` | `ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB` | Tinker V3 allobs | 12 | 62 | 10 | 620 | 12 |
| `rl_tinkerv4_onnx_mjlab.cpp` | `ROBOT_TINKERV4_ONNX_MJLAB` | Tinker V4 双足 | 10 | 44 | 21 | 924 | 10 |
| `rl_tinkerv4w_onnx_mjlab.cpp` | `ROBOT_TINKERV4W_ONNX_MJLAB` | Tinker V4W 轮足 | 10 | 39 | 21 | 819 | 10 |
| `rl_mini_onnx_mjlab.cpp` | `ROBOT_MINI_ONNX_MJLAB` | Mini 全身双足 | 10 | 44（单帧） | 1（LSTM 隐态） | 44 + 4×256 状态 | 10 |

> 总输入 = 单帧 obs × 历史帧。ONNX 网络输入为二维张量 `(batch=1, 总输入)`。
> Mini 是例外：单帧 obs + 4 路 LSTM 状态（`[1,1,256]`），见下方「递归（LSTM/RNN）策略的多路推理」。

#### 递归（LSTM/RNN）策略的多路推理

`Onnx::onnxClass`（`loong_ctrl/src/rl/onnx.h`）同时支持单路与多路：

| 成员 | 用途 |
|------|------|
| `vecXf in, out` | 第 0 路，旧策略（LingLoong / RLBoy / TinkerV3 / TinkerV4 / V4W）继续用它 |
| `std::vector<vecXf> inVec, outVec` | 全部输入/输出路，下标 = 模型 graph 中的顺序 |
| `setInputShape(idx, {1,1,256})` | 覆盖某一路输入形状（幂等，可每帧调用）；形状里 `<=0` 的维度按 1 处理 |
| `reset()` | 释放 session，下次 `init()` 重新从磁盘加载模型 |
| `inputCount()` / `outputCount()` | 模型的输入/输出路数 |

多路策略的写法（`rl_mini_onnx_mjlab.cpp`）：

```cpp
onnx.init("Model_LAB/Trot_2/policy.onnx", "mini");
onnxPtr->setInputShape(0, {1, obs_size});            // obs 单帧
onnxPtr->setInputShape(1, {1, 1, rnn_hidden_size}); // 2/3/4 路同理
onnxPtr->inVec[0] = obs_now;
onnxPtr->inVec[1] = est_h_in;
// ... act_h_in / est_c_in / act_c_in
onnxPtr->run();
action_onnx = onnxPtr->outVec[0];
est_h_in = onnxPtr->outVec[1];                      // 状态回灌
action_onnx = LIMIT(...)                            // 角度限幅后下发
```

> - 第 0 路输出会同时同步到旧的 `out`，**单路策略代码无需改动**；
> - `init()` 按每路**完整维度乘积**算元素数（`[1,1,256]` = 256），并打印每路名字/形状；
> - `run()` 尺寸不匹配会抛 `runtime_error`，消息里带路数、期望 size 与实际 size；该异常无人捕获会 terminate 控制进程，改模型后务必先核对维度。
> - 相关可选参数（`param_gait.yaml` 的 `rl_gait` 下）：`net_run_dt1` 为递归策略单独指定推理周期（不配置则等于 `net_run_dt`）；`gvec_bias_x/y/z` 给投影重力观测加偏置（IMU 零偏补偿，不配置则为 0）。

#### 单帧观测字段定义

索引为**单帧内偏移**，`[a:b]` 表示左闭右开的区间：

| 字段 | LingLoong (56) | LingLong-mjlab (52) | RLBoyV2-mjlab (41) | RLBoyV3-mjlab (40) | TinkerV3 (46) | TinkerV3-mjlab (46) |
|------|----------------|---------------------|--------------------|--------------------|---------------|---------------------|
| 机身角速度 `omega` | `[8:11]` ×0.25 | `[0:3]` ×0.25 | `[0:3]` ×0.25 | `[0:3]` ×0.25 | `[0:3]` ×0.25 | `[0:3]` ×0.25 |
| 投影重力 `gvec` | `[11:14]` | `[3:6]` | `[3:6]` | `[3:6]` | `[3:6]` | `[3:6]` |
| 速度指令 `(vx, vy, dyaw)` | `[3:6]` ×2.0 / ×0.25 | `[6:9]` 未缩放 | `[6:9]` 未缩放 | `[6:9]` 未缩放 | `[6:9]` ×2.0 / ×0.25 | `[6:9]` 未缩放 |
| 关节位置偏差 `(q - q_default)` | `[14:28]` ×1.0 | `[9:23]` ×1.0 | `[9:19]` ×1.0 | `[9:19]` ×1.0 | `[9:21]` ×1.0 | `[9:21]` ×1.0 |
| 关节速度 `dq` | `[28:42]` ×0.05 | `[23:37]` ×0.05 | `[19:29]` ×0.05 | `[19:29]` ×0.05 | `[21:33]` ×0.05 | `[21:33]` ×0.05 |
| 上一帧动作 `last_action` | `[42:56]` | `[37:51]` | `[29:39]` | `[29:39]` | `[33:45]` | `[33:45]` |
| 步态相位 | `[6:8]` sin + cos | `[51]` sin | `[39:41]` sin + cos | `[39]` sin | `[45]` sin | `[45]` sin |
| 保留位（恒 0） | `[0:3]` | — | — | — | — | — |

#### 单帧观测字段定义（TinkerV3-allobs / V4 / V4W）

| 字段 | TinkerV3-allobs (62) | TinkerV4 (44) | TinkerV4W (39) |
|------|----------------------|---------------|----------------|
| 机身角速度 `omega` | `[0:3]` ×0.25 | `[6:9]` ×1.0 | `[3:6]` ×1.0 |
| 投影重力 `gvec` | `[3:6]` | `[9:12]` | `[6:9]` |
| 速度指令 `(vx, vy, dyaw)` | `[6:9]` 未缩放 | `[3:6]` ×1.0 | `[0:3]`：vx / **米制高度** / dyaw |
| 姿态指令 `(pitch, roll, height)` | `[9:12]`，height 恒 0.42m | — | — |
| 关节位置偏差 `(q - q_default)` | `[12:24]` ×1.0（12 DOF） | `[12:22]` ×1.0（10 DOF） | `[9:17]` ×1.0（**仅腿 8 关节**） |
| 关节速度 `dq` | `[24:36]` ×0.05 | `[22:32]` ×1.0 | `[17:27]` ×1.0（**全部 10 关节**） |
| 电机温度（归一化 T/80） | `[36:48]` | — | — |
| 上一帧动作 `last_action` | `[48:60]` | `[32:42]` | `[27:37]` |
| 步态相位 | `[60:62]` sin + cos | `[42:44]` sin + cos | `[37:39]` sin + cos |
| 保留位（恒 0） | — | `[0:3]` | — |

> - TinkerV4W 的关节位置只取腿（`ACT2LEG` 映射后的 8 个），关节速度取全部 10 个（含 2 个轮）；
> - TinkerV3-allobs 额外含**电机温度**观测，这是它与 TinkerV3 mjlab 的主要差异；
> - TinkerV4W 第 2 维是**米制高度指令**（`cmd_z`），绝不能乘线速度缩放。
> - `Mini` 的单帧 44 维布局与 `TinkerV4` **一致**（`[42:44]` 步态相位 sin/cos，缩放系数全 1.0），但**不做历史帧堆叠**（LSTM 自带记忆）；其余差异：`action_scale_gains = {1,1,2,2,2,1,1,2,2,2}`、`smooth_rc = 0.03`、`cycle_time = 0.6`（固定，不随步态档位变）、`action_scale` 取 `param_gait.yaml` 的 0.25。

#### 观测缩放系数

| 系数 | LingLoong | mjlab 系列 | TinkerV3 |
|------|-----------|------------|----------|
| `obs_scale_ang_vel` | 0.25 | 0.25 | 0.25 |
| `obs_scale_dof_pos` | 1.0 | 1.0 | 1.0 |
| `obs_scale_dof_vel` | 0.05 | 0.05 | 0.05 |
| `obs_scale_lin_vel`（指令 vx/vy） | 2.0 | 1.0（未缩放） | 2.0 |
| `clip_obs` | ±100 | ±100 | ±100 |
| `clip_action` | ±20 | ±100 | ±100 |

> LingLoong 的 `cmd_x` / `cmd_y` 乘 `lin_vel=2.0`，`cmd_rate` 乘 `ang_vel=0.25`；mjlab 系列指令不缩放。

#### 观测缩放系数（TinkerV3-allobs / V4 / V4W）

| 系数 | TinkerV3-allobs | TinkerV4 | TinkerV4W |
|------|-----------------|----------|----------|
| `obs_scale_ang_vel` | 0.25 | 1.0 | 1.0 |
| `obs_scale_dof_pos` | 1.0 | 1.0 | 1.0 |
| `obs_scale_dof_vel` | 0.05 | 1.0 | 1.0 |
| `obs_scale_lin_vel`（vx/vy） | 1.0（未缩放） | 1.0 | 1.0 |
| `action_onnx_scale` | 1.0 | 1.0 | 1.0 或 0.25（按模式） |
| `clip_obs` | ±100 | 未裁剪 | 未裁剪 |
| `clip_action` | ±100 | 未裁剪 | 未裁剪 |
| 步态频率 | 1.5 Hz | 由 `cycle_time` 决定 | 由 `cycle_time` 决定 |
| 移动阈值 | 0.1（仅 vx/vy，不含 dyaw） | — | — |

#### 历史帧堆叠顺序

| 排列方式 | 使用模型 | 说明 |
|----------|----------|------|
| 帧主序（新帧在尾部） | `rl_lingloong_onnx.cpp`、`rl_tinkerv4_onnx_mjlab.cpp`、`rl_tinkerv4w_onnx_mjlab.cpp` | `[frame_0, frame_1, …, frame_20]` 顺序拼接，索引 20 为最新帧（单帧 56 / 44 / 39） |
| 帧主序（新帧在头部） | `rl_tinkerv3_onnx.cpp` | `[frame_9(46), …, frame_1(46), frame_0(46)]`，索引 0 为最新帧 |
| 项主序（term-major） | 全部 `*_mjlab.cpp` | 每个字段的 N 帧连续存放：`[term_0(N×dim), term_1(N×dim), …]`，帧时间顺序由旧到新 |

> mjlab 系列先在帧主序缓冲中滑窗（新帧写入尾部），再通过 `term_starts` / `term_sizes` 重排为项主序后送入网络。

#### 步态相位与停止逻辑

| 参数 | LingLoong | mjlab 系列 |
|------|-----------|------------|
| 相位递增 | 无条件递增 `phase += dt / rl_gait_duty` | 仅 `cmd_mag > 0.1` 时 `phase += gait_freq * dt` |
| 相位信号 | `sin(2π·phase)` + `cos(2π·phase)` | sin（V2 额外输出 cos） |
| 停止判定 | `cmd_x` / `cmd_y` / `cmd_rate` 均小于 0.1 | `cmd_mag < 0.1`（含 dyaw） |
| 停止行为 | 1s 延迟后等相位回 0 附近再归零（软着陆） | 立即归零 |

> ⚠️ `rl_tinkerv3_allobs_onnx_mjlab.cpp` 的相位信号直接使用 `sinf(gait_phase)` / `cosf(gait_phase)`（**未乘 2π**），与其他模型的 `sin(2π·phase)` 不同，排查步态异常时注意这一点。

#### 速度指令限幅

每帧入口处会对 `vmc_all.tar_spd`（遥控器 / 上位机指令）再做一次硬限幅，取训练时的命令范围：

| 策略 | vx 范围 (m/s) | vy 范围 (m/s) | 偏航 |
|------|---------------|---------------|------|
| `rl_lingloong_onnx.cpp` | -0.5 ~ 0.7 | ±0.2 | `±MAX_SPD_RAD` |
| `rl_linglong_onnx_mjlab.cpp` | -0.4 ~ 1.5 | ±0.4 | `±MAX_SPD_RAD` |
| `rl_rlboyv2_onnx_mjlab.cpp` | -0.5 ~ 1.0 | ±0.4 | `±MAX_SPD_RAD` |
| `rl_rlboyv3_onnx_mjlab.cpp` | -0.4 ~ 0.8 | ±0.4 | `±MAX_SPD_RAD` |
| `rl_tinkerv3_onnx.cpp` | -0.4 ~ 0.6 | ±0.15 | `±MAX_SPD_RAD` |
| `rl_tinkerv3_onnx_mjlab.cpp` | -0.2 ~ 0.6 | ±0.2 | `±MAX_SPD_RAD` |
| `rl_tinkerv3_allobs_onnx_mjlab.cpp` | -0.2 ~ 0.4 | ±0.15 | `±MAX_SPD_RAD` |
| `rl_tinkerv4_onnx_mjlab.cpp` | `-MAX_SPD_X` ~ `MAX_SPD_X` | `±MAX_SPD_Y` | `±MAX_SPD_RAD` |
| `rl_tinkerv4w_onnx_mjlab.cpp` | `-MAX_SPD_X*0.8` ~ `MAX_SPD_X`，再夹到 -1.0 ~ 2.0 | `±MAX_SPD_Y` | ±1.0 rad/s（`YAW_RATE_CMD_MAX`） |
| `rl_mini_onnx_mjlab.cpp` | `-MAX_SPD_X*0.5` ~ `MAX_SPD_X` | `±MAX_SPD_Y` | `±MAX_SPD_RAD` |

> `MAX_SPD_X` / `MAX_SPD_Y` / `MAX_SPD_RAD` 由 `sim_test/<机器人>/Param/param_gait.yaml` 的 `vmc_param` 段加载（`src/robot_param.cpp`），改 yaml 后**无需重新编译**；写在 `rl_*.cpp` 里的常量（如 V4W 的 -1.0 ~ 2.0）则需要重新编译。

各机型当前 yaml 取值：

| 机型目录 | `max_spd_x` | `max_spd_y` | `max_spd_rotate` (°/s) |
|----------|-------------|-------------|------------------------|
| `LingLoong` / `LingLoong_zdd` / `RLBOYV2` / `RLBOYV3` / `TinkerV3` | 1.0 | 0.2 | 34.4 |
| `TinkerV4`（双足） | 0.6 | 0.2 | 54.3 |
| `TinkerV4W`（轮足） | 2.0 | 0.2 | 55.4 |
| `Mini`（全身双足） | 0.6 | 0.35 | 55.0 |

> 偏航指令方向：TinkerV4W / Mini 代码里为 `cmd_rate_temp = -vmc_all.tar_spd.z / 57.3 * 1.5`（取负），TinkerV4 为 `cmd_rate_temp = vmc_all.tar_spd.z / 57.3 * 1.5`（不取负）。发现 yaw 反向时先查这一处。

### 轮足轮速控制（TinkerV4W 速度通道）

TinkerV4W 的 2 个轮子不走位置环，而是走共享内存的**速度通道**：

| 下发量 | 取值 | 说明 |
|--------|------|------|
| `leg_motor_all.q_set[mid]` | `q_now[mid]` | 跟随实测，位置环不产生额外力矩 |
| `leg_motor_all.qd_set[mid]` | `wheel_v_cmd * WHEEL_DIR_SIGN[k] * 57.3` | rad/s → deg/s，与反馈 `dq` 同单位 |
| `leg_motor_all.set_t[mid]` | `0` | 无扭矩前馈 |

底层退化为 `tau = kd * (dq_set - dq)`，与训练侧的 `BuiltinVelocityActuator(damping=3.0)` 等价。相关常量：`WHEEL_ACTION_SCALE = 16.0`、`WHEEL_V_MAX = 32.0 rad/s`、`WHEEL_DIR_SIGN = {1, 1}`。

配套改动：`inc/spi_node.h` 的 `_SPI_TX` 新增 `dq_set` / `dq_set_servo`，`src/motor_data_convert.cpp` 把 `qd_set` 映射进通道 0/1，`src/memory_share.cpp` 写入共享内存。

> ⚠️ 这是**共享内存结构体布局变更**：control 与 hardware（`omni-rob-lab-hardware`）必须使用同一版本的 `inc/spi_node.h`，否则字段错位。

### Mini 按键动作手势（A / B / X / Y）

Mini 在 RL 态下用遥控按键触发上身动作（双臂 / 腰 / 颈），实现在 `gait_src/rl_mini_onnx_mjlab.cpp` 的 `Gait_RL_Update_2` 末尾。

#### 按键语义

| 按键 | 枚举 | 触发方式 | 内容 |
|------|------|----------|------|
| A | `GEST_SHAKE_HEAD` | 按住 | 颈部左右摇 |
| B | `GEST_ARM_DANCE` | 按住 | 双手舞蹈（**连续复合波形**：双谐波 + 错相 + 幅度包络） |
| X | `GEST_HANDSHAKE_L` | 按住 | 左手握手（前伸 + 上下握，1.0 Hz） |
| Y | `GEST_ARMS_UP` | **单击** | 30 s 分段编舞（20 拍），腰 + 头 + 双臂联动 |
| A + Y | 模型热重载 | 静止站立时同时按住 ≥0.3 s | `onnx.reset()` + `init()` 重新读盘；行走中不可用（会清 LSTM 隐态导致失稳） |

> 优先级 `B > A > X > Y`：按 B/A/X 会立即打断 Y 的长编舞。

#### 关节与通道映射

| 部位 | 位置 | 说明 |
|------|------|------|
| 腰部 | `can0` ch5（`MINI_CH_WAIST`） | `waist_yaw`，行程 ±0.8 rad（±45.8°），代码 clamp ±38° |
| 颈部 | `can0` ch6（`MINI_CH_NECK`） | `head_yaw`，行程 ±1.0 rad（±57.3°），代码 clamp ±50° |
| 左臂 | `can2` ch0-3 | `q_set_servo` 下标 0-3 |
| 右臂 | `can3` ch0-3 | `q_set_servo` 下标 10-13 |

手臂通道语义（以左臂为准）：

| 通道 | 关节 | 行程 | 语义 |
|------|------|------|------|
| 0 | `shoulder_pitch` | ±0.7 rad（±40°） | 前后抬落，负角 = 向前抬 |
| 1 | `shoulder_roll` | [-1.5, 0.7] rad → [-86°, +40°] | 外展 / 内收（基准 10°，正向外展只到 40°） |
| 2 | `shoulder_yaw` | ±0.5 rad（±28.6°） | 手臂内外旋 |
| 3 | `elbow_pitch` | [-1.0, 1.57] rad → [-57°, +90°] | 肘，70° 为自然弯曲，减小 = 伸直 |

输出前统一 clamp 到 `kArmLimitDeg`（右臂镜像安装 → 输出段 min/max 互换并变号）：

| 通道 | 左臂 | 右臂（镜像后） |
|------|------|----------------|
| ch0 | [-40, 40] | [-40, 40] |
| ch1 | [-85, 40] | [-40, 85] |
| ch2 | [-28, 28] | [-28, 28] |
| ch3 | [-56, 88] | [-56, 88] |

> 设计约束：每个通道的最终值 = `kArmPoseDeg` + `lift`(+`lift_r`) ± (`osc` + `harm2`) **必须落在限位内**，否则实机会被电机硬顶、仿真会被 joint range 卡住，表现为动作“顶死”。改参数前先手算峰值。

#### 三张符号表（不要混用）

| 表 | 用途 | 右臂取值 |
|----|------|----------|
| `kArmSign[2][4]` | 姿态镜像 | `{-1, -1, -1, +1}`（肘与左臂同向） |
| `kArmSwingSign[2][4]` | 步态摆臂相位 | `{-1, -1, -1, -1}`（走路必须左右反相） |
| `kGestOscSign[2][4]` | 手势振荡方向 | ch0 与左臂**同号**（手势是左右同向摆） |

某通道动作方向不对时，只改对应的那一格符号，不要动姿态基准表 `kArmPoseDeg`。

#### 按键检测与状态机

- 遥控按键原始值是 ~4 Hz 脉冲，对称去抖会让动作反复启停 → `key_filter()` 用**非对称泄漏积分**：按下 `+2`、非按下 `-1`，累计满 6 置 1，降到 ≤1 置 0。
- 不能用 `ocu.key_*_reg`：主循环 `gait_switch` 已在 `Gait_RL_Update_2` 之前同步了 `*_reg`，那里再做边沿检测恒不成立。
- `gesture_armed`：手势键**全部松开**（或正按着 X）才解锁，防止进 RL 瞬间误触。
- `kGestureGraceT = 0.4 s`：同一手势短暂丢失后恢复则**保留相位**（动作连贯，不重新起势）；空档期内输出保持原手势，避免脉冲按键把动作打成“走一下停一下”。
- 手臂基准姿态 `kArmPoseDeg = {2, 10, 0, 70}`（自然垂臂），行走时叠加随腿实测角的摆臂（`kArmSwingDeg = 22°`，ch0 + ch3 联动，左右反相）。

#### Y：30 秒分段编舞（`kArmsUpSeq`）

Y 走 `GestSeg` **分段序列**（B 仍是连续复合波形，两者机制刻意区分）：

```cpp
struct GestSeg {
    float dur;                  // 本段时长(s)
    float lift[4];              // 段内手臂静态偏移(deg, 左臂基准)
    float lift_r[4];            // 右臂在 lift 之上再叠加的偏移 → 左右不对称
    float osc[4], harm2[4];     // 振荡基波 / 2 次谐波幅度(deg, 峰值)
    float phase[4];             // 各通道相位(deg): pitch/roll 差 90° 就是画圈
    float hz, arm_ph;           // 段内频率 / 左右臂相位差(180° = 一臂抬一臂落)
    float osc_r_scale;          // 右臂振荡缩放: 1 同相 / 0 静止 / -1 反相
    float waist_lift, waist_osc, waist_hz;  // 腰 yaw
    float head_lift,  head_osc,  head_hz;   // 头 yaw
};
```

20 拍（长短拍组合，`kArmsUpSeqTotal = 30.0`；**改 `dur` 必须同步这个宏**）：

| # | 时长 | 动作 | # | 时长 | 动作 |
|---|------|------|---|------|------|
| 01 | 1.5 s | 起势抬臂 | 11 | 0.75 s | 快速抖手（3 Hz） |
| 02 | 2.4 s | 左手高举 + 右手垂放 | 12 | 0.75 s | 反相抖（`osc_r_scale=-1`） |
| 03 | 2.4 s | 右手高举 + 左手垂放 | 13 | 0.9 s | 高举静止拍（气口） |
| 04 | 1.2 s | 双手前伸推掌 | 14 | 1.5 s | 大幅跷跷板 |
| 05 | 2.4 s | 侧平举 T 字 | 15 | 1.5 s | 反向画圈 |
| 06 | 1.5 s | 双臂画圈 | 16 | 1.5 s | 单手举落（`osc_r_scale=0`） |
| 07 | 1.5 s | 跷跷板（180° 反相） | 17 | 1.5 s | 外展开合 |
| 08 | 1.5 s | 左手划圈 + 右手定住 | 18 | 1.5 s | 举手甩腕 |
| 09 | 1.5 s | 扭腰大摆（腰 ±28°） | 19 | 1.5 s | 放低摆 |
| 10 | 1.2 s | 合掌前伸 | 20 | 1.5 s | 收势归中 |

关键实现：

1. **段内包络** `env = 0.30 + 0.70 × sin²(π·t/dur)`：留 30% 下限，段与段之间动作不断流（若首尾归零，观感就是“动一下停一下”）。手臂 / 腰 / 头共用同一个 `env`，天然同步。
2. **段间过渡** `kArmsUpFltHz = 2.0 Hz`（τ≈80 ms）：换姿势时 `lift` 可能跳 60°，放慢低通让手柔和过渡、不猛甩（B/X 仍用 3 Hz 的 `kGestFltHz`）。
3. **单击自动播放**：`y_auto` + `ky_prev` 上升沿 latch，`y_auto_t` 累计到 `kArmsUpSeqTotal` 自动收手；再按 Y 或按 A/B/X 均可打断。想改回“按住生效”，把 `gest_req` 分支里的 `|| y_auto` 去掉即可。

调参入口：

| 想改的效果 | 改哪里 |
|------------|--------|
| 某一拍的动作幅度 | 该段的 `lift` / `lift_r` / `osc` |
| 左右不对称程度 | `lift_r`（右臂额外偏移）、`osc_r_scale`（1 同相 / 0 静止 / -1 反相） |
| 节奏快慢 | 该段 `dur`（并同步 `kArmsUpSeqTotal`） |
| 画圈 / 交替效果 | `phase[]`（pitch/roll 差 90°）、`arm_ph`（左右 180°） |
| 腰 / 头幅度 | `waist_osc` / `head_osc`（注意与步态耦合，过大影响平衡） |
| 段间过渡柔和度 | `kArmsUpFltHz`、`kArmsUpEnvMin` |

#### 调试打印

| 打印 | 含义 |
|------|------|
| `ARM:: pose(deg) L=[...] R=[...]` | 手臂基准姿态 / 符号 / 摆臂参数汇总 |
| `[GESTURE] start id=N (1=shake-head 2=arm-dance 3=handshake-L 4=arms-up)` | 手势开始 |
| `[GESTURE] stop  id=N total=X.XXs` | 手势结束与持续时长 |
| `[GESTURE] Y auto-play start (30.0s routine)` / `done` | Y 长编舞开始 / 播完自动收手 |
| `GEST:: id=N seg=M t=X.XX L=[...] R=[...]` | 每 0.25 s 一次，`seg` 就是当前第几拍（0-19），可对照上表调 |

#### 依赖的 yaml 键

| 文件 | 键 | 说明 |
|------|----|------|
| `param_gait.yaml` | `rl_gait.def_act6` | 脖子中位（rad） |
| | `imp_param.kp_q05 / kd_q05` | 腰部阻抗增益（Mini 当前 10.0 / 0.8），为 0 则腰不动 |
| | `imp_param.kp_q06 / kd_q06` | 颈部阻抗增益（Mini 当前 5.0 / 0.5） |
| | `servo_imp_param.servo_kp_*` / `servo_kd_*` | 双臂伺服增益（ch0-3，左右各一组），为 0 则该通道不动 |
| `param_robot.yaml` | `servo_param.init_q00..03 / init_q10..13` | 手臂机械零位，必须配 0（与 `kArmPoseDeg` 基准一致） |
| `param_motors.yaml` | can0 ch5 / ch6、can2 / can3 | `motor_types` / `motor_qflag` 要按实机填写，不能留 0 |

> `robot_param.type` 必须是 `5`（`TINKER_V4`），否则 `force_control_and_dis_rl` 里没有上身输出分支，全程静默无动作。

### 仿真资源

仿真所需参数、模型、URDF 按机器人分目录存放在 `sim_test/`，`run_sim.sh` 会自动同步到 `build_sim_<机器人名>/`：

| 源路径 | 目标路径 | 说明 |
|--------|----------|------|
| `sim_test/<机器人>/Param/*` | `build_sim_<机器人>/Param/` | 参数配置（gait/imu/motors/robot） |
| `sim_test/<机器人>/Onnx/*.onnx` | `build_sim_<机器人>/Model_LAB/Trot_2/` | RL 策略模型（整目录**符号链接**，兼容 policy.onnx / policy_all.onnx；`ln -s` 失败时自动回退 `cp`） |
| `sim_test/<机器人>/urdf/*` | `build_sim_<机器人>/urdf/` | 机器人 URDF |

> `sim_test/<机器人>/Onnx/` 下只跟踪 `policy.onnx` / `policy_all.onnx` 这类正式策略；`policy1.onnx`、`policy2.onnx`、`good.onnx` 等本地调试模型已加入 `.gitignore`，不随仓库推送。
>
> Onnx 用**符号链接**而不是拷贝：直接在 `sim_test/<机器人>/Onnx/` 里替换同名 `.onnx` 后**无需重启**，进 RL 态按键热重载（Mini：静止站立时同时按住 `A+Y` ≥0.3s）即可让控制进程重新读盘。注意替换要**保持文件名不变**（换名等于换路径，链接目标失效）。

### 依赖

- **ONNX Runtime 1.21.x**：x86_64 版本放在 `loong_ctrl/third_party/lib_lin_x64/onnxruntime/`
- **libstdc++ 新版**：需要 GLIBCXX_3.4.29+，通过 `LD_PRELOAD` 加载 conda 包中的版本
- **quill 日志库必须非空**：`loong_ctrl/third_party/lib_lin_x64/libquill.a` 应是约 1.3 MB 的真实静态库。`loong_utility/quill` 只有头文件（v4 声明与实现分离），所有 `quill::detail::*` 实现都在该库里；若是 1538 字节的空壳（仅导出 `__quill_stub`），链接必失败

### 共享内存通信

仿真模式下，control 与 hardware 通过共享内存通信：

| 共享内存 | Key | 方向 | 内容 |
|----------|-----|------|------|
| `MEM_SPI` | 0001 | hardware → control | 传感器数据（IMU、电机状态） |
| `MEM_CONTROL` | 4999 | control → hardware | 控制指令（暂未使用） |

`MEM_SPI` 按 `inc/spi_node.h` 的 `_SPI_TX` / `_SPI_RX` 逐字段 `setDataFloat` 写入，电机相关字段统一为 `[MAX_MEM_CHANNELS][10]`（通道 × 电机）。发送侧（control → hardware）主要字段：

| 字段 | 单位 | 说明 |
|------|------|------|
| `q_set` | deg | 位置目标（MIT 模式输入） |
| `dq_set` | deg/s | **速度目标**（与反馈 `dq` 同单位），轮足靠它下发轮速 |
| `q_reset` | deg | 上电/回零目标 |
| `tau_ff` | N·m | 力矩前馈（已乘 `mem_connect`、`soft_weight`） |
| `kp` / `ki` / `kd` | — | 阻抗参数 |
| `max_i` | A | 电流限幅 |
| `stiff` | — | 刚度系数 |
| `en_motor` / `reset_err` | — | 使能、回零标志 |

> 带 `_servo` 后缀的字段是伺服从属通道（如机械臂），映射关系同主通道。新增字段务必同步 `src/motor_data_convert.cpp`（数据转换）、`src/memory_share.cpp`（共享内存收发）与 hardware 侧的同一份头文件。

### 仿真模式特殊处理

- IMU 数据：内置 IMU 直接使用 USB IMU 数据（`#ifdef SIM`）
- 保护逻辑：跳过部分硬件特有保护（如 IMU 丢失保护）
- `case 99`（soft power off）：仿真模式不执行

### 常见构建/运行问题

| 现象 | 原因 | 解决 |
|------|------|------|
| `undefined reference to quill::detail::UnboundedTransitEventBuffer::front()` | `libquill.a` 是空壳（1538 字节，仅 `__quill_stub`） | 换成真实的 x86_64 库（约 1.3 MB）。`setup_x64_libs.sh` 已内置符号检测与自动查找，不会再生成空壳 |
| `undefined reference to Gait_RL_Update_1(float)` | 旧 `build_sim_*` 的 CMake 缓存停留在新增策略文件之前，`gait_src/*.cpp` 未重新 glob | 已改用 `file(GLOB ... CONFIGURE_DEPENDS)`；已存在的旧 build 目录需重新 configure 一次（或 `--clean` 重建） |
| `Ort::Exception ... File doesn't exist` | 策略里的 `onnx.init()` 路径与 `run_sim.sh` 同步目标不一致（如 `Model/` 与 `Model_LAB/Trot_2/` 之差，或 policy_all.onnx 未被同步） | 统一使用 `Model_LAB/Trot_2/`；`run_sim.sh` 已改为同步整个 `Onnx/*.onnx` |
| 改了 `base_struct.h` 的 `ROBOT_*` 宏但行为不变 | `run_sim.sh` 只做增量编译，不会重新 configure | 切机型后执行 `bash build.sh --sim --robot=<名称>` 重新编译 |
| 手设的机型宏被 `build.sh` 覆盖 | 以前 `build.sh --sim` 会无条件同步宏 | 已改为**只在显式传 `--robot=` 或 `--auto-macro` 时同步**；只想编译不碰宏就 `bash build.sh --sim --keep-macro` |
| 按 X 启动 RL 后控制进程直接退出 | 模型是 LSTM 多输入，但策略仍按单路喂数（`obs 924` vs 模型 `obs 44`），`run()` 抛 `runtime_error` 且无人捕获 | `onnxClass` 已支持多路（`setInputShape` + `inVec/outVec`）；换模型后先核对路数与每路尺寸，见「递归（LSTM/RNN）策略的多路推理」 |
| `错误: 程序未找到` | 该机型从未编译过 | `bash build.sh --sim --robot=<名称>`。`build.sh` 只认 `--robot=` 单等号格式；`run_sim.sh` 额外接受 `--robot X` 与位置参数 `bash run_sim.sh Mini` |
| Mini 按 B/X 后退出 RL 或摔倒 | `gait_switch` 的按键沿切换会重挂 RL 激活、按 B 会切出站立，而 Mini 没有 stand 模型（`Gait_RL_Active(2)` 走 `loaded=0` 分支直接退出 RL） | 已在 `vmc_src/locomotion_sfm.cpp` 的 `case 18` 里给 `ROBOT_MINI_ONNX_MJLAB` 一起屏蔽 `rl_stand_btn_trig` / `rl_trot_btn_trig`（与 V4/V4W 同处理） |
| Mini 按 A/B/X/Y 完全没反应 | 手势未解锁：进 RL 的瞬间若正按着手势键，会被锁到全部松开才解锁 | 松一次所有手势键；或直接按住 X（按着 X 也算解锁） |
| Mini 按 Y 手只动一下就停 | Y 是 30s 长编舞，**单击即自动播放整轮**，不需要一直按住 | 串口会打印 `[GESTURE] Y auto-play start` / `done`；想改回“按住生效”见「Mini 按键动作手势」一节的说明 |
| Mini 腰/头在执行动作时不动 | `param_motors.yaml` 中 can0 通道 5/6 的 `motor_types` 未按实机填写，或 `imp_param.kp_q05/kp_q06` 为 0 | 补齐 can0 通道 5/6 的 `motor_types` / `motor_qflag`，并在 `imp_param` 配 `kp_q05/kd_q05`（腰）、`kp_q06/kd_q06`（颈） |
| Mini 腰部扭动把腿带得不稳 | 舞蹈段 `waist_osc` 峰值达 ±28°，与步态耦合 | 把 `kArmsUpSeq` 第 9/17 段的 `waist_osc` 从 20~28 降到 12~16，或适当降 `kp_q05` |

---

## 交叉编译环境（ARM64 实机模式）

支持两种交叉编译方式，均生成 ARM64 Linux (aarch64) 可执行文件。

### 方式一：Windows + Clang（推荐）

在 Windows 上用 MSYS2 Clang + lld 交叉编译，无需 WSL / Docker。

#### 依赖

| 组件 | 版本 | 路径 |
|------|------|------|
| MSYS2 | — | `C:\msys64` |
| Clang | 22.x | `C:\msys64\mingw64\bin\clang.exe` |
| CMake | 4.x | `C:\msys64\mingw64\bin\cmake.exe` |
| Ninja | — | `C:\msys64\mingw64\bin\ninja.exe` |
| lld | — | `C:\msys64\mingw64\bin\ld.lld.exe` |

MSYS2 镜像源建议配置为清华 TUNA。

#### sysroot

ARM64 系统库位于 `build/sysroot/`，从 Ubuntu 20.04 arm64 的 .deb 包解压构建，包含：

- glibc 2.31（libc.so / libc.a / libc_nonshared.a）
- libstdc++ (GCC 9)
- libpthread-2.31.so
- libboost-system 1.71

特殊处理：
- `libpthread.a` → 空存根（glibc 2.31 中 pthread 仍由 libpthread.so 提供）
- `libpthread.so` → libpthread-2.31.so 的文件副本（Windows 不支持符号链接）
- `libstackchk.a` → stub，提供 `__stack_chk_guard` / `__pointer_chk_guard_local`
- `libc.so` → libc.so.6 的文件副本（lld 不支持 GNU ld 脚本）

#### 编译

```powershell
# 增量编译
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1

# 清除重建
powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1 -Clean
```

脚本自动完成 CMake Configure + Ninja Build，产物输出到 `build-clang/`。

### 方式二：Linux + GCC

在 Ubuntu 上用 `aarch64-linux-gnu-gcc-9` 交叉编译。

#### 依赖

```bash
sudo apt install gcc-9-aarch64-linux-gnu g++-9-aarch64-linux-gnu cmake make
```

#### 编译

```bash
# 全量编译（清除 build 目录后重建）
bash run_cmake.sh

# 仅增量编译（不重新 configure）
bash run_cmake_make_only.sh
```

产物输出到 `build/`。

## 编译产物

| 文件 | 类型 | 说明 |
|------|------|------|
| `control_task_arm_usbcan` | ELF64 AArch64 | 主程序 |
| `liblite_arm64.so` | ELF64 AArch64 SO | 核心控制逻辑共享库 |
| `libutil.a` | 静态库 | 通用工具库 |
| `lib/libqpOASES.a` | 静态库 | 二次规划求解器 |
| `lib/libyaml-cpp.a` | 静态库 | YAML 解析库 |

## 部署

将以下文件拷贝到 ARM64 设备的同一目录：

```
control_task_arm_usbcan          # 主程序
liblite_arm64.so                 # 共享库（放同目录或 lib_files/ 子目录）
libonnxruntime.so.1.21.0         # ONNX Runtime（放 lib_files/ 子目录）
```

RPATH 设置为 `$ORIGIN;$ORIGIN/lib_files`，程序会从自身目录和 `lib_files/` 子目录加载共享库。

可通过 `update_program.sh` 一键部署（需修改脚本中的目标 IP 和目录）：

```bash
# 编辑脚本中的 dir 变量为目标设备路径
vim update_program.sh
bash update_program.sh
```

## 关键配置宏

在 `vmc_inc/base_struct.h` 中定义：

| 宏 | 值 | 说明 |
|----|----|------|
| `MAX_MEM_CHANNELS` | 6 | 共享内存通道数（0\~3 普通电机，4\~5 特殊执行器） |
| `MAX_MOTOR_NUM` | 8 | 最大电机数 |
| `MAX_MEM_CHANNLE` | 8 | 共享内存每通道电机数（需与 MAX_MOTOR_NUM 一致） |

## 文件说明

| 文件 | 说明 |
|------|------|
| `CMakeLists.txt` | CMake 构建配置（兼容 GCC / Clang 交叉编译 + x86_64 仿真） |
| `toolchain-clang.cmake` | Clang 交叉编译 toolchain（编译器、sysroot、lld 链接器） |
| `toolchain.cmake` | GCC 交叉编译 toolchain（aarch64-linux-gnu-gcc-9） |
| `run_cmake_clang.ps1` | Windows Clang 一键编译脚本 |
| `run_cmake.sh` | Linux GCC 全量编译脚本 |
| `run_cmake_make_only.sh` | Linux GCC 增量编译脚本 |
| `run_sim.sh` | x86_64 仿真编译 + 运行脚本（支持位置参数 / `--robot=X` / `--no-build` / `--clean` / `--help`，Onnx 用符号链接便于热重载） |
| `setup_x64_libs.sh` | x86_64 仿真依赖准备（ONNX Runtime、libstdc++、quill 静态库，带符号校验） |
| `build.sh` | 统一编译入口（自动判断 ARM/SIM 模式） |
| `update_program.sh` | SCP 部署脚本 |
| `build/sysroot/` | ARM64 系统库（.deb 解压，Clang 编译用） |
| `sim_test/` | 仿真资源（Param/Onnx/urdf） |
| `build_sim/` | x86_64 仿真编译产物 + 运行时资源 |

## 子模块

| 目录 | 链接方式 | 说明 |
|------|----------|------|
| `loong_ctrl/` | 动态（liblite_arm64.so） | 核心控制逻辑 |
| `loong_utility/` | 静态（libutil.a） | 通用工具函数 |
| `qpOASES/` | 静态 | 二次规划求解器 |
| `yaml-cpp/` | 静态 | YAML 配置解析 |
| `lcm/` | — | LCM 通信库 |

## 源码目录

```
src/            主程序入口、共享内存通信
gait_src/       步态控制
math_src/       数学工具
vmc_src/        VMC 虚拟模型控制、硬件接口
rbdl_src/       RBDL 刚体动力学（urdf / model / common_utils）
inc/            SPI 通信结构体定义
vmc_inc/        VMC 基础结构体、宏定义
math_inc/       数学库头文件
loong_ctrl/     核心控制逻辑（第三方库在 third_party/）
loong_utility/  工具函数（日志、Eigen3、Quill）
eigen/          Eigen 线性代数库
model/          神经网络模型（.onnx）
```
