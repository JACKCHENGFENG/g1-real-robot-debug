# 腿部原地踏步暴走事件诊断（2026-12-26）

> 这份文档是给**接手的下一位 AI / 工程师**看的，自包含：所有关键数字、时间线、
> 对照实验和证据摘录都写在下面，不依赖被 `.gitignore` 忽略的原始逐帧日志。
> 原始 `loco_watch_*.jsonl` 在本机 `log/g1_agent/`（共约 3.7 GB，未入库），
> 需要复核逐帧数据时按第 7 节的索引读取。
>
> 动真机前先读 `AGENTS.md`、`docs/incidents.md` 和本文件。

> **⚠ 2026-12-26 晚复核更正（另一 AI 会话，见 §8）**：后续实验 + 历史日志显示，
> 同样的“5 个节点并发启动”在 12-19～12-24 的 16 次成功抓取和 2026-12-26 晚的
> 成功参数启栈中都出现过，却没有触发 I-67 型踏步（本次仅在测试后观察到右腿
> 约 2° 的小姿态调整，见 §8.4）。因此 §0 把“整栈并发接入”写成触发条件并不
> 充分：它只是 12-26 两次事故的现场相关性，根因仍未钉死。不要把“错峰启动”
> 当成已验证的修复。

## 0. 一句话结论

**两次"暴走"都是腿部原地踏步（由 `ai_sport` 步态层产生），触发条件是
`run_g1_moveit.sh start` 一次性把整栈 5 个节点并发接入 DDS domain 0；任何单个
节点单独接入都不触发，且我方全程一帧 `/arm_sdk` 运动命令都没发。**
这不是手臂栈下发错命令，而是"外部多节点并发接入 domain 0"触动了机器人端
`ai_sport`/DDS 层的联动。具体是哪条 DDS 发现/联动消息，PC 侧没有 sport 日志，
**未能 100% 钉死**。

## 1. 现象与严重度

- 用户描述："机器人腿突然暴走，原地踏步那种"；两次均在看到腿动后**主动断电**
  （断电是**处置结果**，不是暴走原因）。
- 严重度：高（真机失控、需人工急停断电）。
- 受影响范围：仅腿部步态层；手臂侧未发任何命令、双臂全程 healthy / at_rest。
- 前情：为接管手臂，按硬规则先 `robot_services.py switch g1_arm_example off`
  （只关内置手臂服务，**不动 `ai_sport`**），确认 `/arm_sdk` 发布者归 0，再启真机栈。

## 2. 精确时间线

两次暴走的模式高度一致：

| 时间 | 事件 |
|---|---|
| 15:47:13 | 第一次 `run_g1_moveit.sh start ... emulate_tty:=false rviz:=false` 启栈 |
| 15:47:15–22 | 5 个节点依次就绪，`move_group` 报 "You can start planning now!" |
| 15:47:29 | 内核 `r8169 ... enp7s0f1: Link is Down`（用户断电造成的结果） |
| 15:47:35 | NetworkManager `activated → unavailable`，撤销 192.168.123.170，栈进程退出 |

| 时间 | 事件 | 监视器（相对 t） |
|---|---|---|
| 16:15:02 | 监视器建基线（腿静止，mode_machine=5） | t=0 |
| 16:15:11 | 第二次 `run_g1_moveit.sh start` 启栈（复现） | t≈9 |
| 16:15:15–17 | `g1_trajectory` ready（两行启动信息，0 帧 `/arm_sdk`）；`move_group` 就绪 | t≈13–15 |
| **16:15:19.051** | **腿部首次告警** | **t=16.798** |
| 16:15:20–25 | 剧烈原地踏步 | t=18–24 |
| 16:15:26.007 | 最后有效 `/lowstate`；随后用户断电断链 | t=23.754 |

16:15 复现的量化峰值（来自 `loco_watch_2026-12-26_repro.jsonl`）：

- 告警样本 **662 / 13121**，全部集中在 16:15:19.051–16:15:26.007 这 **7 秒**；
- 腿角偏差峰值 **1.348 rad**（`right_knee_joint`，t=20.662）；
- 腿角速度峰值 **28.97 rad/s**（t=21.823）；
- IMU gyro 峰值 **7.81 rad/s**；机身 roll/pitch 摆约 0.1 rad（在努力维持平衡）；
- `mode_machine` 全程 **5**，腿部 `mode=1`；`g1_trajectory` 日志**一帧 `/arm_sdk` 未发**；
- 断电前最后几帧 IMU 加速度骤变（z 从约 9.8 冲到 26.7 m/s²），与"踏步中突然断电"吻合。

形态确认是**原地踏步**而非失稳乱甩：左右髋/膝反相摆动（膝 0.6→1.93 rad、
髋 pitch −0.03→−0.95 rad），按各关节分解：

| 关节 | max\|q−baseline\| | max\|dq\| |
|---|---|---|
| left_hip_pitch / right_hip_pitch | 反相摆动 | 大幅 |
| left_knee / right_knee | 最大约 1.348 rad | 最高 28.97 rad/s |

（完整 12 关节逐帧值见 `log/g1_agent/loco_watch_2026-12-26_repro.jsonl`。）

## 3. 对照与逐节点隔离实验（核心证据）

监视器 `tools/loco_watch.py` 只读订阅 `/lowstate`，监视腿部 12 关节角度偏差 /
角速度 + IMU rpy/gyro + mode_machine + 腿部 mode/motorstate，JSONL 落盘。
阈值：`max_angle=0.10 rad` / `max_speed=0.40 rad/s` / `max_tilt=0.10 rad` / `max_gyro=0.30 rad/s`。
配套离线单测 `tools/test/test_loco_watch.py`（9 passed）。

### 3.1 三组受控对照

| 实验 | 窗口 | 动作 | 腿部结果 |
|---|---|---|---|
| 对照 1 | 16:03–16:12（519 s） | 只关 `g1_arm_example`、**不启栈** | 502,796 采样，leg_dev ≤5.6 mrad、gyro ≤0.038，仅 3 帧右踝 roll 0.419 rad/s 毛刺，**无踏步** |
| 对照 2 | 16:15 | `run_g1_moveit.sh start` 启栈（复现） | 启栈后 6–8 s 爆发原地踏步，峰值见第 2 节 |
| 对照 3 | 16:23–16:45（各 600 s ×3） | 零节点静止（只关服务、不启栈） | 约 180 万采样，**无踏步**；仅 2 帧单帧 `mode=0` / q 归零坏样本（见 3.3） |

### 3.2 逐节点单独接入（每次 12–14 s，覆盖 6–8 s 触发延迟）

| 节点 | 启动方式 | 告警样本 | max leg_dev / leg_spd / gyro |
|---|---|---|---|
| `state_bridge` | `-m g1_moveit.state_bridge --dof 29 ...` | 0 | 0.006 / 0.17 / 0.040 |
| `trajectory` | `-m g1_moveit.trajectory ...`（日志 `0 frames sent so far`） | 0 | 0.006 / 0.11 / 0.038 |
| `hand_bridge` | `-m g1_moveit.hand_bridge ...` | 0 | 0.006 / 0.14 / 0.036 |
| 纯 ROS DDS 参与者 | rclpy 空节点接入 domain 0 | 0 | 0.007 / 0.10 / 0.036 |
| `move_group` | `ros2 launch ... bridge:=false rviz:=false` | 0 | 0.006 / 0.11 / 0.036 |
| **整栈** | **`run_g1_moveit.sh start`（5 节点并发）** | **662** | **1.348 / 28.97 / 7.81** |

**结论**：任何单个节点单独接入都不触发；只有整栈一次性并发拉起才触发。

### 3.3 关于单帧 `mode=0` 坏样本（不是物理动作）

零节点静止期出现过 2 帧告警，例如 16:40:26.151 `left_knee_joint dev=0.638rad` +
`mode=0`：左膝 `q` 从 0.640 瞬间报 0.000、`mode` 报 0，**仅 1 帧（约 1 ms）**，
前后帧完全正常，`dq=0.04`、`gyro=0.007` 全程无变化，机身未动。
判定为 `/lowstate` 偶发残缺/未刷新帧，非物理踏步。
建议给 `loco_watch.py` 增加"连续 N 帧确认"防抖（尚未实施）。

## 4. 已排除的原因

1. **我方下发运动命令**：全仓无任何 locomotion / sport 命令发布者；
   `g1_trajectory` 只写 `/arm_sdk` 且复现时 `0 frames sent so far`；
   `g1_teleop` 才写 `/lowcmd`（含腿部）但需 `--allow-real-robot` 且未运行。
2. **I-1 式双发布者互锁**：关 `g1_arm_example` 后已确认 `/arm_sdk` 发布者归 0，
   启栈后栈内唯一发布者是 `g1_trajectory`，不存在两组目标互拉。
3. **关 `g1_arm_example` 服务本身**：对照 1 与对照 3 共 20+ 分钟只关服务不启栈，
   腿全程静止。
4. **手臂交接空窗**：只影响手臂，解释不了腿动；且 16:03–16:12 的 9 分钟零发布者
   空窗手臂稳在 rest、无漂移。
5. **某个单一节点**：3.2 逐节点隔离全部 0 告警。

## 5. 定性、未解问题与风险空窗

**能确定的**：触发与"整栈一次性并发接入 domain 0"强相关，两次都在启栈后 6–8 s；
我方未发任何运动帧；腿动属 `ai_sport` 步态层动作，`mode_machine=5` 全程未变。

**未能 100% 钉死的**：具体是哪一个 DDS 参与者 / 哪条发现或联动消息触动了
`ai_sport`。可能是多节点并发 discovery 冲击机器人端 supervisor/状态机，也可能是
`ai_sport` 自身在外部 DDS 栈接入时的联动。PC 侧无 `ai_sport` 日志，无法断言；
要彻底定位需看机器人端 sport 日志，或做"逐节点累加、保持运行"的组合实验
（会再次触发踏步、需再次断电，**不建议无准备地重复**）。

**重启后状态**：重启后 `ai_sport=on`、`g1_arm_example=on`、`video_hub_pc4=on`
（服务全开）；全身 29 关节 `mode=1`、`motorstate=0`、24–36°C，腿部标准微屈膝站姿，
2 s 采样漂移 ≤1.77 mrad，IMU 直立，双臂 healthy / at_rest。

**语义提醒**：`tools/robot_services.py --json status` 中 **`0=on、1=off`**
（曾误读全 0 为全关）。硬规则禁止碰 `ai_sport`。

## 6. 当前状态与下一步建议

当前（2026-12-26 17:00）：`carrier=1`、ping 通、`ai_sport=on`、
`g1_arm_example=off`、`/arm_sdk` 发布者 0、真机栈 `not running`、腿稳定站立。
未发任何运动命令、未改安全门禁，两个晋升 blocker 仍为 `false`。

建议（都**不用再撞暴走**）：

1. **错峰启动规避**：把 `run_g1_moveit.sh start` 改为按依赖顺序逐个启动节点、
   每个间隔 10–15 s（避开并发 discovery 冲击），先在监视器盯着腿的前提下验证；
2. **监视常态化**：接管手臂期间始终运行 `tools/loco_watch.py`（腿部 + IMU），
   一旦告警立即停栈；并加"连续 N 帧确认"防抖；
3. **根因确认**：若需彻底钉死触发消息，取机器人端 `ai_sport` 日志，或做受控的
   逐节点累加实验（须有断电预案）。

## 7. 原始证据索引（本机 `log/g1_agent/`，未入库）

| 文件 | 内容 | 大小 | 关键数字 |
|---|---|---|---|
| `loco_watch_2026-12-26.jsonl` | 16:03–16:12 只关服务不启栈 | 606 MB | 502,796 采样，0 告警 |
| `loco_watch_2026-12-26_repro.jsonl` | **16:15 启栈复现（踏步全过程）** | 15.9 MB | 13,121 采样，**662 告警**，峰值 leg_dev 1.348 / leg_spd 28.97 / gyro 7.81 |
| `loco_watch_2026-12-26_isolate.jsonl` | 16:23–16:33 state_bridge 单节点 | 706 MB | 583,126 采样，0 告警 |
| `loco_watch_2026-12-26_isolate2.jsonl` | 16:35–16:45 零节点静止 | 740 MB | 611,421 采样，1 帧坏样本 |
| `loco_watch_2026-12-26_isolate3.jsonl` | 16:47–16:57 零节点静止 | 729 MB | 602,772 采样，1 帧坏样本 |
| `loco_watch_2026-12-26_nodes.jsonl` | 逐节点接入（trajectory/hand_bridge/rsp-like/move_group） | 124 MB | 102,689 采样，0 告警 |

节点启动日志：`/tmp/iso_state_bridge.log`、`/tmp/iso_trajectory.log`、
`/tmp/iso_hand_bridge.log`、`/tmp/iso_rsp.log`、`/tmp/iso_movegroup.log`、
`/tmp/g1_moveit_stack.log`；ROS 节点日志在 `~/.ros/log/2026-12-26-*`。
内核断链时间：`journalctl --since "2026-12-26 15:30" | grep enp7s0f1`。

复核脚本示例（从复现日志提取告警窗口包络）：

```bash
/usr/bin/python3 - <<'PY'
import json, datetime
p = 'log/g1_agent/loco_watch_2026-12-26_repro.jsonl'
s = [json.loads(l) for l in open(p) if l.strip()]
sm = [d for d in s if d.get('type') == 'sample']
al = [d for d in sm if d.get('alerts')]
print('alert samples:', len(al), 'first t:', al[0]['t'], 'last t:', al[-1]['t'])
print('peak leg_dev:', max(d['max_leg_angle_dev'] for d in sm),
      'peak leg_spd:', max(d['max_leg_speed'] for d in sm),
      'peak gyro:', max(d['imu_gyro_norm'] or 0 for d in sm))
PY
```

## 8. 2026-12-26 晚复核实验（17:19–17:37，另一 AI 会话）

**目的**：在用户在场、有断电预案、只读 `loco_watch` 监视下，尝试用 12-24
成功路径启动真机栈并做右肘 0.1 rad 自检，看是否复现 I-67。
**没有改代码/安全门禁；只发了经用户确认的这一组右肘动作。**

### 8.1 先发现的历史反证

- `log/g1_agent/*.log` 顶层 46 个日志包含 `run_g1_moveit.sh start`，其中 16 个
  同时包含 `EXECUTE_OK`（12-19 至 12-24）。
- 12-24 14:20 / 14:28 两次成功抓取的启动命令都是
  `run_g1_moveit.sh start rviz:=false gravity_ff:=true auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00`
  （见 `log/g1_agent/evidence_2026-12-24_upright_low_grasp/` 下两份 execute log）。
- 对应 12-24 的 ROS launch 日志（`/home/kailab0003/.ros/log/2026-12-24-14-20-06-309877-kailab0003-MB-K700-190021/launch.log`
  与 `.../2026-12-24-14-27-28-031452-kailab0003-MB-K700-193645/launch.log`）
  显示 `robot_state_publisher-1`、`python3-2/3/4`、`move_group-5` 五个进程在
  约 1 ms 内启动；12-26 事故的 15:47 / 16:15 两份 `launch.log` 也是同样的
  5 节点、约 1 ms 模式。
- 因此“5 个节点并发接入 domain 0”是**长期正常路径**，不是 12-26 才出现的新变量。
  I-67 的“只有整栈并发才触发”不成立（至少不是充分条件）；旧报告没有对照这些
  历史成功记录。§0 的结论应带上本节的限定。

### 8.2 实验 A：只启栈（成功参数）

- 前提：17:19 刚启动机器人（uptime ~3 min）；`ai_sport on`、`video_hub_pc4 on`、
  `g1_arm_example` 初始 on。只把 `g1_arm_example` 切到 off；
  `/arm_sdk` 发布者从 `_CREATED_BY_BARE_DDS_APP_` → 0。
  双臂健康/rest：左 44°C/3.4 mrad、右 48°C/43.2 mrad；preflight 唯一 blocker 是
  `/arm_sdk` 被内置服务占用。
- 启栈命令（12-24 成功路径；显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`）：

```bash
./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true \
  auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00
```

- DSH 沙箱的 `~/.ros/log` 只读；第一次不带 `ROS_LOG_DIR` 时 `ros2 launch`
  在写日志阶段退出，**没有节点起来**，不是机器人动作。之后设
  `ROS_LOG_DIR=$PWD/.roslog`。
- 第一次成功起栈只持续 ~12 s（启动命令所在的沙箱后台会话结束后节点被回收）；
  12 s 内无腿告警。随后用保持会话的方式重试，栈稳定运行 >60 s：
  - 5 节点：`/g1_state_bridge`、`/g1_trajectory`、`/g1_hand`、`/move_group`、
    `/robot_state_publisher`；
  - `/arm_sdk` 唯一发布者 Node name = `g1_trajectory`；`/joint_states` ~600 Hz；
  - 150 s `loco_watch`（17:22:18–17:24:48）：135,637 样本，280 个告警样本
    **全部 leg_speed**（右踝 roll 0.40–0.56 rad/s 噪声）；最大腿角偏差
    12.6 mrad、IMU gyro 0.123 rad/s；无 leg angle / imu / mode_machine 告警。
- 停栈后 `/arm_sdk` 0、节点消失；preflight 无 blocker。

### 8.3 实验 B：右肘 0.1 rad 自检

- 17:27:12–17:29:42 监视（同样成功参数/环境；`g1_arm_example` 仍 off）。
- 干跑 `ros2 run g1_moveit execute_plan --group right_arm --delta right_elbow_joint=-0.10`
  → live `+0.9831`，target `+0.8831`，规划校验通过（DRY RUN）。
- 实际：同一命令加 `--yes`：
  - outbound `+0.9833 → +0.8833`，`error_code=0 (SUCCESS)`；
  - return target `+0.9917`（工具的 return 逻辑 = 执行后实测位置 +0.10 rad），
    `error_code=0 (SUCCESS)`；
  - 停栈后右肘 `+0.9999`，比初始高约 17 mrad；rest 偏差 45.8 mrad，
    右 49°C / 左 45°C，无故障。
- 150 s `loco_watch`：135,304 样本，3,433 个告警样本**全部 leg_speed**
  （右踝 roll，峰值 0.717 rad/s）；最大腿角偏差 11.2 mrad、IMU gyro 0.103 rad/s；
  无 leg angle / imu / mode_machine 告警。
- 停栈后 `/arm_sdk` 0、节点消失；preflight 无 blocker；服务：
  `ai_sport on`、`g1_arm_example off`、`video_hub_pc4 on`。

### 8.4 测试后的一个小姿态变化（用户报告，已只读核查）

- 17:28:29 夹具 → 17:34:27 实测：右腿小幅重排
  `right_hip_pitch -0.041 rad (~2.3°)`、`right_ankle_pitch +0.030 rad`、
  `right_knee -0.013 rad`；其余腿 <0.01 rad，双臂基本不变，手指 6.5/14.5 mrad。
- 17:34 只读检查：无栈、`/arm_sdk` 0、`g1_arm_example off`、`ai_sport on`；
  8 s `loco_watch` 最大腿角偏差 1.8 mrad、0 告警；用户确认机器人随后不动。
- 17:37 重新保存夹具；preflight 无 blocker；右臂 rest 45.3 mrad、左 7.8 mrad，
  温度 49/46°C。
- 原因未定；更像 `ai_sport` 的小姿势/重心调整或外部扰动。17:29:42–17:34:27
  无连续监视日志，不能排除短暂动作；但没有 I-67 那种大角度/高速度踏步证据。
  **这也是“这次没有踏步”的限定：I-67 型动作没有复现，但测试后观察到右腿约 2°
  的姿态变化。**

### 8.5 与 12-26 事故的差异（未定因）

| 项 | 12-26 事故 | 本次复核 |
|---|---|---|
| 启动参数 | `run_g1_moveit.sh start emulate_tty:=false rviz:=false`（默认 `gravity_ff=false` 等） | 成功参数 `gravity_ff:=true auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00` |
| RMW | 事故记录未写清 | 显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| 5 节点并发 | 是（约 1 ms 内起 5 进程） | 是（同一 `run_g1_moveit.sh start`，节点列表同为 5 个） |
| 机器环境 | 手动启栈 | DSH 沙箱、`ROS_LOG_DIR` 工作区、保持后台会话；**差异可能影响 discovery/时序，未验证** |
| 监视 | 16:15 那次有 `loco_watch` | 全程有 |
| 机器人状态 | 当天两次事故；重启 | 新启动；此前已有一次成功启栈 |

- `emulate_tty` 在当前 `g1_moveit.launch.py` 里不是声明的 launch 参数
  （`g1.launch.py` 中 `emulate_tty=True` 是硬编码），本次未传；其影响无法判断。
- **结论**：本次用成功参数启栈 + 右肘 0.1 rad 自检都没有复现 I-67 型踏步；
  结合历史 16 次成功，5 节点并发不是充分条件。根因仍未钉死；成功参数 vs
  默认参数、RMW 环境、DSH 进程环境、机器人状态都是未验证嫌疑。不要把
  “错峰启动”当成已验证修复。下一步若做判别实验，应在用户在场、断电预案和
  `loco_watch` 下，用 12-26 的默认参数起栈做对照；风险仍在。

### 8.6 证据

- `log/g1_agent/loco_watch_2026-12-26_pretest_baseline.jsonl`（8 s，17:19:51–59）
- `log/g1_agent/loco_watch_2026-12-26_stacktest.jsonl`（17:21:21–17:22:15）
- `log/g1_agent/loco_watch_2026-12-26_stacktest2.jsonl`（150 s，17:22:18–17:24:48）
- `log/g1_agent/loco_watch_2026-12-26_selfcheck.jsonl`（150 s，17:27:12–17:29:42）
- `log/g1_agent/loco_watch_2026-12-26_after_move_check.jsonl`（8 s，17:34:27–35）
- 证据说明和小结：`log/g1_agent/evidence_2026-12-26_stack_start_selfcheck/NOTES.md`；
  解析摘要 `summary.json`。
- 本次 launch 日志写到工作区临时 `.roslog` 后已清理，**未保留 ms 级 launch.log**；
  节点列表和 `/arm_sdk` 信息来自上述会话记录。历史 12-24 成功 launch.log 路径见
  §8.1；事故 launch.log 在 `/home/kailab0003/.ros/log/2026-12-26-{15-47-13,16-15-11}-*/`。

### 8.7 后续：I-69 标准抓取复验（2026-12-26 17:47–17:50）

同一成功参数下又执行了一次标准抓取（I-69）：瓶心 `(0.355726, 0.025105)`，
`EXECUTE_OK`、手部接触保持 5 s 健康、随后释放回 rest，用户目视确认
“OK, 还不错”。`loco_watch` 17:47:23–17:52:17 共 225,075 样本，**0 告警**；
最大腿角偏差 8.55 mrad、gyro 0.038 rad/s。详见
`docs/incidents.md` I-69 与
`log/g1_agent/evidence_2026-12-26_grasp_after_I68/`。
**仍未定位 I-67 根因，防护/监视要求不变。**
