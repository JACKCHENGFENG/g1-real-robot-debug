# I-67 补充分析：两次事故启栈落回 Fast DDS（RMW 错配），而所有成功路径锁定 CycloneDDS

日期 2026-12-26（离线核对 18:14–18:18；真机判别实验 18:20–18:30；护栏随后落地）
性质 代码/日志核对 + §9 真机单变量判别实验；未改安全门禁。

本文是 [docs/leg-stepping-incident-2026-12-26.md](leg-stepping-incident-2026-12-26.md) §8.5
「与 12-26 事故的差异（未定因）」的补充：把此前列为「未验证嫌疑」的 **RMW** 一项
钉成了有代码证据的**实际差异**，并排除了「默认参数」一项。**根因仍未 100% 钉死，
防护要求（硬规则 14）不变。**

## 0. 一句话结论

机器人本体（`ai_sport` / `/lowstate` / `/arm_sdk`）跑在 **CycloneDDS**（domain 0、
`enp7s0f1`，bare DDS app）；所有成功启栈路径都显式锁定了 `rmw_cyclonedds_cpp`；
**唯独 12-26 两次事故的启栈是裸调 `run_g1_moveit.sh`，没设 `RMW_IMPLEMENTATION`，
落回了 ROS 2 Humble 默认的 `rmw_fastrtps_cpp`（Fast DDS）**，且脚本设的
`CYCLONEDDS_URI` 对 Fast DDS 完全无效。这是目前**与全部成功路径系统性对应、
且有代码证据的最强差异**（事故另有一个独有差异 `emulate_tty:=false`，见 §4；
§9 在保留它的同时锁定 CycloneDDS，未复现踏步）。

## 1. 事故 vs 成功路径对照

| 维度 | 12-26 事故（15:47、16:15，2/2 踏步） | 成功路径（I-68/I-69 + 历史 16 次） |
|---|---|---|
| 启栈命令 | `./scripts/run_g1_moveit.sh start emulate_tty:=false rviz:=false` | `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ./scripts/run_g1_moveit.sh start ...`，或经 `scripts/g1_grasp_session.sh` |
| `RMW_IMPLEMENTATION` | **未设置** | **显式 `rmw_cyclonedds_cpp`** |
| 实际 RMW | `rmw_fastrtps_cpp`（Fast DDS） | `rmw_cyclonedds_cpp`（CycloneDDS） |
| `CYCLONEDDS_URI` | 脚本设了，但**对 Fast DDS 无效** | 生效，绑定 `enp7s0f1` |
| `emulate_tty:=false` | **有**（为绕过沙箱缺 `/dev/ptmx`） | 无 |
| launch 参数 | 全默认（`gravity_ff=false` / `auto_release_after=5.0` / `gravity_waist=false` / `hand_close_thumb_delay=0.0`） | 成功参数（`gravity_ff:=true auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00`） |

## 2. RMW 错配的完整证据链

1. **`scripts/run_g1_moveit.sh` 不设 RMW**：`cmd_start()` 只 export
   `ROS_DOMAIN_ID="$DOMAIN_ID"`（第 110 行）和 `CYCLONEDDS_URI=...`（第 111 行），
   然后 `setsid nohup ros2 launch ...`（第 116 行）。**没有 `RMW_IMPLEMENTATION`。**
2. **相关 setup.bash 也都不设 RMW**：脚本实际 source
   `/opt/ros/humble/setup.bash` 和 `$WORKSPACE/install/setup.bash`；另测
   `~/unitree_ros2/cyclonedds_ws/install/setup.bash`。三者都不设
   `RMW_IMPLEMENTATION`。
3. **未设时默认就是 Fast DDS**：`source /opt/ros/humble/setup.bash` 后
   `rclpy.get_rmw_implementation_identifier()` 返回 `rmw_fastrtps_cpp`；
   `ros2 doctor --report` 同时装有 `rmw_fastrtps_cpp` 与 `rmw_cyclonedds_cpp`。
4. **`CYCLONEDDS_URI` 对 Fast DDS 无效**：该变量只被 CycloneDDS 读取，事故那两次
   相当于「在 domain 0 上以 Fast DDS 接入、且不绑定 `enp7s0f1`」，与机器人端
   bare-DDS（CycloneDDS）跨 RMW 通过标准 DDSI-RTPS 互通。
5. **成功路径全部锁定 CycloneDDS**：
   - `scripts/g1_grasp_session.sh` 第 31 行 `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
     （第 32 行设 `CYCLONEDDS_URI` 绑定 `enp7s0f1`）；`tools/grasp_session.py` 用
     `_run()` 默认 `env=None` 继承该环境启栈（第 1905–1924 行），因此历史抓取链
     全程 CycloneDDS。顶层 46 个含 `run_g1_moveit.sh start` 的日志中 16 个同时含
     `EXECUTE_OK`（12-19～12-24），其启栈命令均来自这条链（当时路径为
     `/home/kailab0003/Desktop/unitree_ws/scripts/run_g1_moveit.sh`，该目录现已不存在）。
   - 另一 AI 的 I-68/I-69 启栈命令显式带
     `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（见 §8.2 与 I-69 `execute.log`）。
   - 本次事故当天，读 `/lowstate`、跑 `loco_watch.py` 时也显式设了 CycloneDDS；
     **只有启栈那一步漏了 `RMW_IMPLEMENTATION`**。

## 3. 排除项：不是「默认参数」触发了踏步

§8.5 曾把「默认参数 vs 成功参数」列为未验证嫌疑。核对 `src/g1_moveit/trajectory.py`
可排除：

- 启栈后无轨迹目标时，状态机停在 `CommandState.IDLE`；`tick()` 第 576–577 行
  `if self.state == CommandState.IDLE: return None`，`_on_timer()` 第 1097–1099 行
  `if frame is None: return` —— **一帧 `/arm_sdk` 都不发**。
- `_on_timer()` 的 auto-release（第 1086–1095 行）要求 `state == HOLDING` 且
  `_last_trajectory_time is not None`，即必须先收到过一条轨迹；`gravity_ff`（第 1100 行）
  只在有 frame 后才算前馈，`hand_close_thumb_delay` 只在合手时生效。
- 因此 `auto_release_after=5.0`、`gravity_ff=false`、`hand_close_thumb_delay=0.0`
  这些默认值在「启栈、未发轨迹」窗口内**都不产生任何帧**，不是踏步的直接触发。
  这与两次事故 `g1_trajectory` 日志只有两行启动信息、`0 frames sent so far` 完全吻合。

## 4. 第二差异：`emulate_tty:=false` 覆盖硬编码的 `emulate_tty=True`

事故时为绕过沙箱 `/dev/ptmx` 缺失导致的 `ros2 launch` 默认 `out of pty devices`，
传了全局 `emulate_tty:=false`。核对 ROS 2 launch 源码
`/opt/ros/humble/lib/python3.10/site-packages/launch/actions/execute_local.py`
第 541–546 行：`if 'emulate_tty' in context.launch_configurations:` 会用全局配置
**覆盖** `ExecuteProcess` 的 `emulate_tty` 属性。因此 `g1.launch.py` 里三个
`ExecuteProcess`（state_bridge / trajectory / hand_bridge）硬编码的 `emulate_tty=True`
被改成了 pipe（pty→pipe）。成功路径均未传该参数。其影响（stdout 缓冲/进程初始化时序）
未做对照验证，无法单独证明致因，但它是「我」这一侧独有的第二个启动差异。

## 5. 机理推测（未验证）

Fast DDS 与 CycloneDDS 的参与者发现（SPDP/SEDP）报文、内置端点与 QoS 协商不同。
五个节点以 Fast DDS 身份、在不绑定网卡的情况下涌入 domain 0，与机器人端 CycloneDDS
的 `ai_sport` bare-DDS 参与者跨 RMW 互通时，可能触动了 `ai_sport` 的状态机 / 步态通道。
这与「我方零 `/arm_sdk` 帧却照样踏步、单节点逐个接入不触发、历史 CycloneDDS 启栈
16 次全部成功」的现象一致。

## 6. 诚实边界

- 这是**与全部成功路径系统性对应、且有代码证据的最强差异**。§9 已做正向单变量
  对照（显式 CycloneDDS + 事故其余条件，600 s 无踏步），但**没有做反向 Fast DDS
  复现**，因此**不能宣称根因 100% 钉死**，也不能断言 `emulate_tty` 是否必要或参与。
- `run_g1_moveit.sh` 自身缺少 `RMW_IMPLEMENTATION` 是明确的工程缺口：任何人对着脚本
  裸调、而 shell 又没显式 export 时，都会静默落回 Fast DDS。

## 7. 建议与落地状态（2026-12-26）

1. **文档记录**：本文 + `docs/incidents.md` I-71 + `AGENTS.md` 硬规则 14 交叉引用。
2. **护栏已落地（纯软件、不动真机/门禁，用户确认后）**：`run_g1_moveit.sh` 现在
   导出 `RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"`，与
   `g1_grasp_session.sh` 对齐，并由 `tools/test/test_run_g1_moveit_rmw.py` 的 2 项
   离线测试锁住；调用者显式设置的 RMW 仍优先。按硬规则 14，这属于**降低风险的
   护栏，不等于已修复根因**；启栈前常驻 `loco_watch`、用户在场、周围清空、
   断电预案的要求不变。
3. 若将来做判别实验，须在用户在场、断电预案、`loco_watch` 常驻下，只对比
   `RMW_IMPLEMENTATION` 一个变量（其余参数固定），不再盲目复现踏步。

## 8. 复核命令（本机）

```bash
# 默认 RMW
bash -c 'set +u; source /opt/ros/humble/setup.bash; /usr/bin/python3 -c "
import rclpy; rclpy.init(); print(rclpy.get_rmw_implementation_identifier()); rclpy.shutdown()"'
# 启栈脚本是否设 RMW
grep -n "RMW_IMPLEMENTATION\|ROS_DOMAIN_ID\|CYCLONEDDS_URI" scripts/run_g1_moveit.sh
# 成功链是否设 RMW
grep -n "RMW_IMPLEMENTATION" scripts/g1_grasp_session.sh
# 历史启动命令统计
grep -rh "run_g1_moveit.sh start" log/g1_agent/*.log | sed 's/^.*\(run_g1_moveit.sh start\)/\1/' | sort | uniq -c | sort -rn
```

## 9. 真机判别实验（2026-12-26 18:20–18:30，用户在场 + 断电预案）

**设计**：与两次事故启栈**只差一个变量** `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，
其余完全相同（`emulate_tty:=false rviz:=false`、默认参数、`g1_arm_example off`）。
起栈前先常驻只读 `loco_watch.py` 建立基线。**不故意用 Fast DDS 复现踏步**（避免主动
制造暴走）。

**命令**：
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ./scripts/run_g1_moveit.sh start emulate_tty:=false rviz:=false`

**结果**：
- 18:20:19 启栈，5 节点约 1 ms 内启动（与事故同模式），18:20:29 `move_group` 就绪；
  `/arm_sdk` 唯一发布者 `g1_trajectory`；覆盖启栈后 6–8 s 的事故触发窗。
- `loco_watch` 600 s / 593,636 样本：**零踏步**；最大腿角偏差 19.6 mrad、
  最大腿速 0.215 rad/s、最大 gyro 0.037 rad/s、`mode_machine` 全程 5。
  唯一 1 条告警是 18:25:02 的 `left_hip_roll_joint mode=0` 单帧 `/lowstate` 坏样本
  （前后帧与 dq/gyro 正常，非物理动作，与之前 isolate 实验同类）。
- 栈在触发窗之后退出（沙箱后台会话回收，`g1_moveit_stack.log` 无崩溃/异常，仅常见
  octomap 警告；与 I-68 17:21 那次同类）；此后 `loco_watch` 仍持续监视机器人至 18:30。
- 收尾：链路全程 `carrier=1`、ping 0% 丢包、无断链/断电；机器人 healthy、双臂 at rest、
  最高 53°C、faults=[]；服务 `ai_sport on`、`g1_arm_example off`、`video_hub_pc4 on`。

**判读**：这是「显式锁 CycloneDDS + 事故其余全部条件」与事故的干净单变量对照，
**未复现 I-67 踏步**，强力支持 §2 的 RMW 错配假设。但**未做反向验证**（故意用
Fast DDS 复现踏步，风险高、不做），因此仍是「强支持、未 100% 钉死」；不能据此放松
硬规则 14 的监视/防护。证据：`log/g1_agent/loco_watch_2026-12-26_rmw_test.jsonl`、
`/home/kailab0003/.ros/log/2026-12-26-18-20-19-377223-kailab0003-MB-K700-46/launch.log`。
