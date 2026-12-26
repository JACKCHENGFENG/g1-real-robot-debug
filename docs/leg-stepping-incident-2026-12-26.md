# 腿部原地踏步暴走事件诊断（2026-12-26）

> 这份文档是给**接手的下一位 AI / 工程师**看的，自包含：所有关键数字、时间线、
> 对照实验和证据摘录都写在下面，不依赖被 `.gitignore` 忽略的原始逐帧日志。
> 原始 `loco_watch_*.jsonl` 在本机 `log/g1_agent/`（共约 3.7 GB，未入库），
> 需要复核逐帧数据时按第 7 节的索引读取。
>
> 动真机前先读 `AGENTS.md`、`docs/incidents.md` 和本文件。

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
