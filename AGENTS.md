# AGENTS.md — 给 AI 助手的第一页

这个仓库控制着一台**真的人形机器人**（Unitree G1 29-DoF + 两只 Dex3-1 手）。
下面的内容是硬规则，不是建议。全部来自真机事故，来源见
[docs/incidents.md](docs/incidents.md)。

## AI 快速开始（30 秒）

1. 运行 `./scripts/ai_preflight.sh`（只读，退出码 1 或出现 `BLOCKERS` 时不要
   启动真机）。
2. 读 [docs/ai-quickstart.md](docs/ai-quickstart.md)；新会话可直接使用里面的
   “最短启动提示词”。

> **需要在机器人上执行命令时**（启动 live scene、看进程/日志）：任何 AI 都用
> `./scripts/robot_ssh.sh '<command>'`；本机 `ssh g1` 也可用。不要假设 AI 一定有
> `g1_exec`。共享专用 key 在 `~/.ssh/g1_robot_ed25519`，配置、安全边界和排障见
> [docs/robot-ssh.md](docs/robot-ssh.md)。

> **最新（2026-12-26 19:33，I-73 抓取复验 / 跨 AI SSH / RMW 护栏 / I-70 / I-69 / I-67/I-68；全仓 912 passed）**：
> - **I-73 抓取复验成功（2026-12-26 19:11–19:33）**：SSH 打通后，19:19 裸
>   `execute --yes`（未带 `--live-target-correction`）在约 5.3 mm 瓶心漂移下
>   合手 `closed without contact`；19:29 重新 `prepare` 后按 I-69 完整配方复抓，
>   `EXECUTE_OK`、`grasped` 保持 5 s、同栈开手释放并回 rest（0.0092 rad）。
>   两次 `loco_watch` 各约 15.7 万样本、0 告警、零踏步。**当前标准 execute 配方
>   必须带 `--live-target-correction`（I-69 完整配方已包含）；只抓不抬升。**
>   详见 [docs/incidents.md](docs/incidents.md) I-73 与
>   `log/g1_agent/evidence_2026-12-26_I73/`。
> - **跨 AI 机器人 SSH（2026-12-26）**：控制 PC 新增项目专用 key
>   `~/.ssh/g1_robot_ed25519`，机器人 `unitree` 的 `authorized_keys` 已授权；
>   本机 `ssh g1` 与 `./scripts/robot_ssh.sh '<cmd>'` 均可用，不依赖 `g1_exec`。
>   已用 `env -u SSH_AUTH_SOCK` 验证 key 单独登录成功。**这只是访问通道；动作
>   安全规则不变。** 详见 [docs/robot-ssh.md](docs/robot-ssh.md)。
> - **RMW 默认护栏（I-71，已落地）**：`run_g1_moveit.sh` 现在默认导出
>   `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（调用者显式值仍优先），由
>   `tools/test/test_run_g1_moveit_rmw.py` 2 项离线测试锁定。I-67 的 RMW 线索已做
>   §9 正向单变量对照（显式 CycloneDDS、其余同事故，600 s 无踏步），但未做反向
>   Fast DDS 复现，根因仍未 100% 钉死；硬规则 14 的监视/防护不变。详见
>   [docs/rmw-mismatch-analysis-2026-12-26.md](docs/rmw-mismatch-analysis-2026-12-26.md)。
> - **video_hub 静默 off（2026-12-26 18:04 发现，I-70）**：I-69 收尾打印
>   `video_hub_pc4 on` 时，ServiceList 的 0 是 30 次保护重试窗口内的假 on。
>   D435i 随 live scene 启停发生 UVC 重枚举，`/dev/videoN` 从 0–5 变成 1–6；
>   厂商 `videohub_pc4` 硬编码 `/dev/video4`，于是起不来并最终停在 off。
>   **18:08–18:11 用户确认后已恢复**：停开机起的 action4 gst（占用旧
>   `video0`）→ `sudo modprobe -r uvcvideo` + `sudo modprobe uvcvideo debug=0`
>   → 节点回到 0–5 → `switch video_hub_pc4 on`；新 PID 稳定存活、状态 on。
>   全程未动手臂、`/arm_sdk`、`ai_sport`。**以后 live scene 收尾要查实际
>   `videohub_pc4` 子进程，不要只信 ServiceList；恢复步骤见 I-70。**
> - **I-69 标准抓取复验成功（2026-12-26 17:47–17:50）**：再次按 0° / 8.5 cm / 拇指延后 1.0 s 的标准配方抓取，新瓶心 `(0.355726, 0.025105)`、目标 `[0.3489, −0.0213, 0.0521]`；`EXECUTE_OK`，手部 `grasped` 并保持 5 s 健康，随后开手释放、同栈回 rest（17.6 mrad）。全程 `loco_watch` **225,075 样本、0 告警**（最大腿角偏差 8.55 mrad、gyro 0.038 rad/s）。**用户目视确认“OK, 还不错”**；只抓不抬升。详见 [docs/incidents.md](docs/incidents.md) I-69 与 `log/g1_agent/evidence_2026-12-26_grasp_after_I68/`。
> - **腿部原地踏步（I-67）**：12-26 两次 `run_g1_moveit.sh start`（5 节点并发接入 domain 0）后约 6–8 s 出现原地踏步，用户断电处理；`g1_trajectory` 一帧 `/arm_sdk` 未发；逐节点/静止对照不触发。**但 12-19～12-24 的 16 次成功抓取也同为 5 节点并发启动且未触发，I-68 复核也未复现，故“整栈并发”不是充分条件，根因仍未钉死。**
> - **I-68 复核（2026-12-26 17:19–17:37）**：用 12-24 成功参数（`gravity_ff:=true auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00`，显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`）启栈并做右肘 0.1 rad 自检，全程开 `loco_watch`；栈稳定、无 I-67 型踏步（最大腿角偏差 ~12.6 mrad、gyro ~0.123 rad/s；仅右踝速度噪声）。测试后 17:34 曾见右腿约 2° 小姿态调整，无命令源，原因未定。**根因未定，错峰启动未验证；防护仍按硬规则 14。** 详见 [docs/incidents.md](docs/incidents.md) I-68 与 [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md) §8。
> - **在根因和代码级缓解验证前：启栈前必须另开终端常驻 `python3 tools/loco_watch.py`（只读，确认能看到 `/lowstate`），用户在场、机器人周围清空、有断电预案；禁止无准备复现或逐节点累加实验；不得绕过 `run_g1_moveit.sh` 手工逐节点启动。**
> - 详见 [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)（§8 为 I-68 复核、§8.7 为 I-69 后续）与 [docs/incidents.md](docs/incidents.md) I-67/I-68/I-69；`run_g1_moveit.sh start` 当前仍是并发启动；2026-12-26 已加 RMW 默认护栏（I-71），但根因未确认、不等同修复，监视/防护要求不变。
> - **雷达（2026-12-25）**：新增只读 `g1_lidar`（Livox MID-360）包，`g1_bringup lidar:=false` 默认关；不接入抓取安全门（评估见 [docs/lidar-integration.md](docs/lidar-integration.md)）。
> - 测试：`912 passed`（新增 `tools/loco_watch.py` 9 项 + 离线反投影基线 9 项 + `robot_services.py` 服务状态 0/1 语义回归 5 项 + `run_g1_moveit.sh` RMW 默认 2 项 + `robot_ssh.sh` 4 项）。
>
> **上一条（2026-12-24 14:30，I-64/I-65/I-66；当时 811 passed）**：
> - **I-64 分阶段合手**：`hand_bridge` 新增 `close_thumb_delay`（0–2 s，默认 0；拇指 0–1–2 延后，食指/中指先合），execute `--close-thumb-delay 1.0`；修复 `hand_close_thumb_delay:=1` 被 ROS 2 当 INTEGER 导致的启动崩溃（dynamic typing + 传 `1.00`）。12-23 21:32 真机 15°/h=0.10 夹住（`EXECUTE_OK`），但用户反馈手仍斜、瓶没夹正。
> - **I-65 手掌倾角**：`--approach-down-deg`（默认 30，0–30）；15° 真机夹住但仍不够平行。
> - **I-66 竖直手掌 + 低抓高**：`--grasp-height-above-table 0.085 --approach-down-deg 0`（范围放宽到 [0.08, 0.13]，`<0.10` 必须 `<=5°`）；食指/中指展开轴竖直、与瓶轴平行；接触高度 113/56/86 mm，落在直筒瓶身。0°/8.5 cm 要求瓶位 **x≲0.39 m**。12-24 14:20 / 14:28 两次真机 `EXECUTE_OK`（瓶心 `(0.37893,0.00362)` / `(0.38121,0.01623)`，接近 10 段 59.0/55.8 s，拇指延后 1.0 s，5 s 保持健康，回 rest 9.5/9.1 mrad），**用户确认“可以的，还不错”并录像**；仍只抓不抬升。
> - **框架**：`mujoco_play_staged.py --close-thumb-delay`、`prepare --close-thumb-delay`（`--sim-verify` 预演同一合手方式，preview 记录，execute 省略时继承）；历史状态日志拆到 [docs/status-log.md](docs/status-log.md)。
> - 证据：`log/g1_agent/evidence_2026-12-24_upright_low_grasp/`（NOTES + 两次 run + 对比图）、`evidence_2026-12-23_tilt15_staged_close/`；详见 `docs/incidents.md` I-64/I-65/I-66。

## 先读这几份

1. [docs/incidents.md](docs/incidents.md) — 已经真的出过的事故，**读完再动手**
2. [README.md](README.md) 第 7 节「安全（真机必读）」
3. [docs/mujoco.md](docs/mujoco.md) — 哪些结论能信、哪些不能信
4. [docs/moveit-plan.md](docs/moveit-plan.md) — 离线 MoveIt 场景规划 + MuJoCo 回放（domain 77）
5. [docs/live-safety.md](docs/live-safety.md) — 执行期场景门禁、live RGB-D、watcher 和运动监测
6. [docs/fast-grasp.md](docs/fast-grasp.md) — 重启后的快速测量/规划/确认/在线逐段执行
7. [docs/arm-sdk-handover-safety.md](docs/arm-sdk-handover-safety.md) — Arm SDK
   交接/回位事故经验、硬门禁、真机验证矩阵和操作规则
8. [docs/architecture.md](docs/architecture.md) — `g1_core` 共享模型/安全策略、
   制品 `schema_version`/`artifact_id`、运行记录的边界说明
9. [docs/rsi-architecture.md](docs/rsi-architecture.md) — 从当前栈到有界 RSI
   （自进化）框架的架构评估、经验/评测/演化/治理闭环与分阶段路线
10. [docs/status-log.md](docs/status-log.md) — 2026-12-14 至 2026-12-23 的历史状态日志
    （从本文件拆出；另含 2026-12-26 I-73 补录；只查历史时看）
11. [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md) —
    I-67 腿部原地踏步的诊断、对照实验与启栈监视要求（**启栈前必读**）
12. [docs/robot-ssh.md](docs/robot-ssh.md) — 任何 AI 都能用的机器人 SSH 入口：
    共享专用 key、`scripts/robot_ssh.sh`、安全边界和连接排障
13. [workbuddy-memory/README.md](workbuddy-memory/README.md) — WorkBuddy + 混元
    4.1 Flash 侧的运行记忆（环境特性、工具坑、标准配方、跨 AI 约定）；硬规则仍
    以本文件和 incidents 为准

## 省时间（2026-12-14 用户要求"不要每次想这么久"）

**重启后优先走快速流程**：`./scripts/g1_grasp_session.sh prepare` 会刷新姿态/
手态、用已知瓶径重新测桌面/瓶子、离线重规划并打印数字；只有用户确认后才
`execute --yes`。机器人上的只读 live scene 服务仍需另外启动（见
[docs/fast-grasp.md](docs/fast-grasp.md)）。旧的 `run_staged_plan` 单段静态
回放不是抓取流程，不要拿它绕过硬规则 10。

1. **可达性/IK 用 `tools/ik.py`，不要用 `scipy.optimize.least_squares` 多起点。**
   一条命令约 1 秒（含建模型），200 个起点约 2 秒：
   ```bash
   python3 tools/ik.py --pos 0.459 -0.031 0.09 --zdir 1 0 0 --xdir 0 0 1 --seeds 48
   ```
   之前用 scipy 跑 360 个姿态花了**几分钟**，结果和这个一样（11 mm）。
   输出 `reachable` / `NOT reachable`，`--print-q` 给关节角。
2. **场景数字直接读 `tools/fixtures/bottle_scene.json`**（瓶子、桌面、相机量出来的
   坐标），不要重新推。当前姿态读 `tools/fixtures/current_pose.json`
   （用 `python3 tools/save_pose.py` 刷新，只读 /lowstate）。
   手不在 /lowstate 里：用 `python3 tools/save_hand_state.py` 把 /dex3/{left,right}/state
   存到 `tools/fixtures/current_hands.json`（只读；当前真机两手都是闭手 rest pose）。
3. **`docs/mujoco.md` 和 `tools/mujoco_grasp.py` 里的场景还是 12-14 早上的蓝盒子。**
   现在桌上的瓶子不是那个：尺寸/位置都在 `bottle_scene.json`。别把盒子的结论
   直接套到瓶子上；也先别把那几个常量当现值。
4. **相机/服务**：占 D435i 的是 `video_hub_pc4`（历史名 teleimager-server）。
   抓取流程用 `python3 tools/robot_services.py switch video_hub_pc4 off` 让出相机，
   再启动机器人侧 live scene 服务；结束后 `switch video_hub_pc4 on` 恢复视频。
   只有 waist 三个关节影响 pelvis→camera 变换；live scene 启动/重试见“其他约定”。
   **I-70（2026-12-26）**：live scene 启停会导致 D435i UVC 重枚举，V4L2 节点
   编号可能从 0–5 变成 1–6，厂商 video_hub 硬编码 `/dev/video4` 会静默起不来；
   ServiceList 在 30 次保护重试期间仍报 0（假 on）。收尾后要查实际
   `videohub_pc4` 子进程；恢复和注意事项见
   [docs/incidents.md](docs/incidents.md) I-70。
5. 测量脚本/数据都放 `tools/fixtures/` 或 `tools/`，**不放 `/tmp`**。
6. **MoveIt 场景规划/回放走 [docs/moveit-plan.md](docs/moveit-plan.md)。** 离线栈用
   隔离 domain（`g1_plan.launch.py` 会拒绝 domain 0），没有 `/arm_sdk`；流程是
   `g1_plan.launch.py right_hand:=real` → `tools/moveit_plan_staged.py` →
   `tools/mujoco_play_staged.py --long-table`。旧的
   `tools/moveit_plan.py` / `tools/mujoco_play_moveit.py` 是开手全轨迹路径，
   当前只作为历史；分段规划器只从旧 `moveit_plan.json` 取 IK seeds。
   跑真机栈前先停掉离线栈，否则 `run_g1_moveit.sh` 的 guard 会把 move_group 当成
   正在运行的 arm stack 而拒绝启动。
7. **瓶子换位置先重测，不改轨迹常量。** 机器人上（先停 teleimager）跑
   `tools/measure_scene.py` 量瓶心/桌面；更新 `bottle_scene.json`，刷新
   `save_pose.py` / `save_hand_state.py`；本地 `g1_plan.launch.py rviz:=false
   right_hand:=real` + `tools/moveit_plan_staged.py`。该规划工具现在直接从
   当前 `bottle_scene.json` 计算 target（旧 `moveit_plan.json` 只提供 IK seeds），
   并默认加长/抬高桌 guard。2026-12-15 实测测量约 8.3 s。
   **透明 PET 瓶的深度半径不可信，用已知 66.4 mm 瓶径 + 橙色瓶盖中心**（I-13）。
   真机执行 `run_staged_plan --yes` 现在还必须带 `--scene-url`，且计划必须基于
   不超过 180 s 的相机测量；执行中会用 [docs/live-safety.md](docs/live-safety.md)
   里的场景/关节监测，超限就取消动作。
8. **右臂回位已经是程序（2026-12-17 新增）。** 栈保持运行、机器人侧
   live scene 服务可用时，直接跑
   `./scripts/return_right_arm.sh`（内部是 `tools/plan_return.py` +
   `run_staged_plan`）。它会刷新姿态/手态、取当前实时场景、在运行中的
   MoveIt 上规划到 handover rest、按 ≤0.45 rad 分段并执行，最后**闭合右手**
   （桌面 guard 停止后 `right_hand_index_0_joint` 曾留在半开位置）；
   **不停止栈、不切换 `g1_arm_example`**。2026-12-17 真机已从桌面 guard 停止后的
   抬起姿态成功回到 rest，墙钟约 **23.6 s**。仍不要把旧的线性插值
   `make_return_plan.py` 当作正常回位程序；当前状态在 MoveIt 的 20 mm
   桌 guard 下无效时（例如刚被桌面 guard 停住），先在同一个 engaged 栈里
   做竖直 lift recovery，再运行本程序。
   手指回位另成程序：`./scripts/home_right_hand.sh`（`tools/home_hands.py`，
   只动右手、不动臂；会检查是否到达 closed rest，并区分正常闭合与
   `grasped`/卡住）。`return_right_arm.sh` 最后也调用它做实测校验；如果手
   指被物体或机械卡住，它会返回非零，不把 `grasped` 当成成功。2026-12-17
   右手抓取后曾在 rest 位闭合报 `grasped: fingers stalled`，说明仅靠
   open/close 不能当作“回位完成”。
   **2026-12-19（I-29）**：live scene 不可用或返回 HTTP 400（如 q_pre 的
   手臂挡住 D435i）时，`plan_return.py` 回退到缓存
   `tools/fixtures/bottle_scene.json`（`--fallback-scene`；默认 max age
   1800 s；缺失/过期/几何异常 fail closed；`--require-live-scene` 禁止回退）。
   仍使用同一 20 mm 抬高、over-approximate 的桌 guard 和 OMPL/分段/起始
   检查；计划/scene 记录 `scene_source`、`live_scene_error`、`fallback_scene`。
   `return_right_arm.sh` 会把 fallback 的 max age 传给
   `run_staged_plan --scene-max-age-s`（live 计划仍 180 s）。缓存不是新测量；
   未真机验证。

## 硬规则

**1. `/arm_sdk` 只能有一个主人。**
启动前先 `./scripts/run_g1_moveit.sh status`；只用 `start` / `stop`。
不要用 `nohup … & echo $!` 记 pid 再 `kill` 它——那不是 `ros2 launch` 的 pid。
2026-12-14 两个 `g1_trajectory` 节点同时以 500 Hz 发不同目标，**手臂暴走**。
（现在有两层防线：脚本的单实例检查 + 节点启动时的发布者互锁。）
真机重启后，`/arm_sdk` 的发布者可能是内置手臂动作服务 `g1_arm_example`。要自己
用 `/arm_sdk` 时，按官方接口用 RobotState `ServiceSwitch("g1_arm_example", False)`
关掉它——只关它，**不要关 `ai_sport`**，也不要为这个进调试模式；确认
`/arm_sdk` 发布者数为 0 后再启动真机栈。要恢复内置手臂动作时再
`ServiceSwitch("g1_arm_example", True)`。

**2. 不要提高手臂增益。**
`kp=60, kd=1.5` 是基准。曾提到 150/3 想压下 0.17 rad 的重力下垂，结果**剧烈震荡**。
要治下垂用前馈 `motor_cmd[i].tau`（见 `docs/mujoco.md` F5），不要用增益。

**3. 不要重放 `tools/fixtures/failed_grasp_plan.json`。**
那是失败尝试的记录，不是配方。仿真证明它会把小臂压到桌面上：手在桌面高度横扫、
贴桌 14.0 s、末端差 8.9 cm、**全程没碰到物体**。详见 `docs/incidents.md` I-5。

**4. 规划场景里没有桌子时，"无碰"只对机器人成立；低位移动必须有桌 guard。**
要抓桌上的东西，先把桌子加成 MoveIt 碰撞体（接近用 200/180/150 mm 抬高 guard，
下探用 20/10/5 mm guard）。早期默认是“先到目标上方 10 cm、再垂直下落（笛卡尔
直线 + 逐点 IK）”；2026-12-21 起真机验证的**混合方案**是前向 staging
（wind-up → forward lift → rise above table → `q_pre`）→ 右侧高位 pre-grasp →
开手 → 侧向低位下降 → 横向移入 → 合手。核心约束不变：**不要用关节空间直接
低空扫过桌面**，低位移动必须是被 guard 约束的笛卡尔/分段路径。

**5. 真机规划不等于真机执行。**
kp=60 时全伸有 **0.17 rad / 约 8 cm** 的下垂，规划器不知道这件事。
曾因此把肘部压进躯干。任何"无碰"结论都要按这个误差打折。

**6. 动真机之前，先把数字给用户看，等确认。**
用户要的是"先看数据再动"。第一次上电后不要直接跑任务，先做**单关节 0.1 rad**
的验证动作。机器人没开机就先检查网卡（`enp7s0f1` 有没有 carrier），别猜。

**7. 不要相信"看起来像"的故障原因。**
`/plan_kinematic_path` 返回 `99999` 曾查了很久可达性，真正原因是当前状态本身
被判为碰撞（三处永久自交叠），已在 `g1.srdf` 里 disable，**不要删那些条目**。

**8. 不要为了让大行程通过而提高 `max_excursion`。**
2026-12-15 19:05 版 MoveIt 抓取轨迹的最大行程是 **1.758 rad**；19:56 的闭手
15 cm 分段计划是 **1.944 rad**（右腕 roll，按每个 waypoint 统计），都切成每段
≤0.45 rad。真实栈轨迹执行器默认的 `max_excursion=0.6` 会拒绝未分段的轨迹。
这次没有执行，也没有改护栏；真机前必须先把数字给用户看并确认，不要偷偷调大。
旧计划 2.016 rad（右肩 yaw）是 `xdir` 选反导致翻手 180° 的产物，已在 I-12 修正，
不要拿它当"必须放行"的理由。低行程 IK 分支（1.064 rad）的 OMPL 路径会碰桌，
不能只看目标行程就选它（I-13）。离线 MoveIt 栈也不要和真机 MoveIt 栈同时跑。

**9. arm_sdk 交接/释放会动到另一只手臂，并且旧计划会随姿态变化失效。**
右臂轨迹不命令左臂，但停止真机栈后左臂可能被内置控制器带到别的姿态；I-14
中左闭合手压进左髋 8.2 mm。每次 `stop` 后都要刷新 `save_pose.py` /
`save_hand_state.py`，再跑 `./scripts/ai_preflight.sh`，并在 MoveIt 中确认
当前状态有效。`run_staged_plan` 会核对计划的完整 `start_state` 和当前
MoveIt 有效性，但不要拿它绕过“先重规划”的要求。多步序列把
`auto_release_after` 设为 ≥20 s。安全停止/取消现在会保持当前姿态而不是
`request_release()`；失败时不要立刻 `run_g1_moveit.sh stop`，否则仍会释放
手臂。`g1_grasp_session execute` 失败时默认先自动回 handover rest，确认
rest 后才停栈；`--no-auto-return` 才保留旧的“失败保留栈”行为（此时
`--stop-stack-on-failure` 才生效）。默认 `--auto-release-after=0`。
**2026-12-17 真机复测（I-23）确认慢速 weight ramp 不能用于非休息位的
fresh `/arm_sdk` 交接**：即使固定保持目标，内置控制器仍会在 ramp 初段把
手臂向 rest 拉（0.250 rad 触发 MotionGuard）。必须保持同一个 engaged 栈；
不要为了回位/重试而停掉非休息位上的栈。现在节点加了硬门禁：fresh
weight<1 交接时，若任一 arm_sdk 关节偏离 rest 超过
`handover_rest_tolerance`（默认 0.10 rad），目标在发任何帧前直接拒绝。
只能从 rest 启栈，或在同一个 engaged 栈里继续动作。2026-12-17 已用
0.02 rad 测试容差真机验证门禁拒绝路径；默认 0.10 接受路径也已真机验证；
默认 0.10 的拒绝路径也已真机验证；随后用 0.20 测试容差把手臂受控收回 rest。
**同一 engaged 栈内的完整慢速回位**也已在真机验证（0.9758 → 0.69365 →
保持 2 s → 0.98375，7.5 s 回程，MotionGuard 全程无停止）。

**10. 静态场景不是实时环境；桌面/瓶子移动后必须实时更新和闭环。**
2026-12-15 20:32 的右臂抓取测试用预计算的关节轨迹执行，用户确认瓶子确实
抓住了，但**桌子被用户移动过**；程序仍使用 20:25 的静态场景和离线轨迹，
无法在运行中根据桌面变化重新计算。手爪 close 的 `grasped` 是接触/stall
信号，只能说明“卡住”，抓取对象还需视觉或用户确认；这次瓶子由用户确认。
以后不能用固定场景的离线轨迹直接跑：执行前和执行中要用相机/实时几何更新
桌面和瓶子位置，执行器要有实时的位置/力矩/接触监测、停止/抬升；靠近桌面
先保留至少 5 mm 目标余量（规划回放里 0.6 mm 的桌面余量不能作为真机依据），
每段开始前用实时姿态重新计算。2026-12-16 的 `run_live_grasp` 已实现“保持
arm_sdk + 每个臂段开始前重新规划 + 实时桌面/瓶几何更新”，但运行中不重新
求解 target、不做抬升；场景/腰部大变化会中止。`run_live_grasp` 把计划 guard
和实时安全 floor 分开：当前状态按实测桌面 **至少 5 mm** 检查（`--live-table-margin`，
不得低于 5 mm）；规划优先用计划的 20 mm guard，若当前状态落在 20 mm 内，
则依次尝试 10 mm fallback 和 5 mm floor（`--plan-table-fallback-margin`）。
`run_staged_plan` 仍是旧的静态分段回放，真机抓取不得拿它或旧计划绕过。

**2026-12-19（I-28/I-29）**：接近段默认可复用同一 MoveIt 计划切出的剩余
≤0.45 rad pieces：每片前刷新 live scene、重施当前 approach guard、
`/check_state_validity`，并要求实测起点偏差 ≤`--start-tolerance`
（默认 50 mrad），否则从实测重规划；`--replan-every-approach-piece` 恢复
逐片重规划。下探默认对 live-vs-plan 漂移 fail closed：瓶心 >12 mm 或
桌面倾角 >1.25° 时中止；只有显式 `--live-target-correction` 才把下探目标
按 live−plan 瓶心 xy 和桌面高度做有界修正（≤20 mm xy / ≤30 mm z / ≤2°，
超限 fail closed），使 target 与 live 碰撞场景一致。**漂移是真实身体/桌面
位移还是 RGB-D 遮挡尚未判定；默认严格门禁更保守。**

**11. Agent 层默认只读，不能绕过工具安全门。**
`src/g1_agent` 是目前唯一的 Agent 层；只注册只读工具，`SafetyGate` 拒绝所有
`MOTION`/`EMERGENCY` 工具。默认世界状态来自 `tools/fixtures` 的带时间戳快照
（`live=false`）；显式设置 `world.source: live` 时只做一次性只读采样，仍不是
可用于运动的闭环，也不授权任何动作。不得把 `/arm_sdk`、`/g1_arm_trajectory` 或
任意 ROS topic publish/service 包装成通用 Agent 工具。动作技能只有在实时
场景/闭环、人工确认、`preflight`、计划 `start_state` 校验都接入后才能加；
在那之前不要让 Agent 执行任何动作。新增工具/技能必须走
`src/g1_agent/tools` 或 `skills` 并登记 risk；不要通过修改 `SafetyGate` 绕过。

**12. 不要在非休息位长时间保持手臂做诊断。**
2026-12-18 右臂在 checkpoint 2 保持约 13 分钟等待规划修复，右肩 roll 电机
升到 73–75°C、`motorstate=512`，随后右臂 7 个电机变成 **mode=0**（被禁用），
手臂掉落到髋部并与髋部模型自碰撞 1–7 mm；用户先观察到“手臂停下来了”。
非 rest 姿态只能在必要时短时间保持；规划/诊断超过约 1 分钟，应先受控回
handover rest，或至少持续监控 `/lowstate` 的电机温度和 mode。若某侧手臂
电机已经 mode=0，机器人不再跟随 `/arm_sdk`，继续保留栈只会发失效目标；
应立刻用 `run_g1_moveit.sh stop` 停止栈，冷却/断电重启并重新检查后再动作。
`run_live_grasp` 现已内置 watchdog：任何臂电机 mode≠1、motorstate≠0 或温度
（两传感器取大）≥85°C 立刻 fault；70°C 警告；右臂非 rest 无进展 60 s 或
绝对 180 s fault。
详见 I-26、I-27。
**2026-12-19（I-34）**：非 rest 执行本身会迅速升温——20 cm 接近到 cp2
（4 片）加 q_pre 规划保持约 6.8 s，右肩 roll j23 从 55→65°C；停栈后仍
升到 85°C；启动时 j23 已 50–51°C、电量 52%。下一次真机前必须先冷却到
≤35–40°C、用满电电池，并先离线评估低负载姿态/零空间、减少 q_pre 规划
保持、设置更早的软回位（不要等 65°C 才停）。若两路温度读数差很大
（如 50/85），按最高值处理并在冷却后核对传感器；开机后先只读检查。
**2026-12-19（I-36）**：`grasp_session execute` 现在默认
`--arm-temperature-warn 50 --arm-temperature-stop 58`（可覆盖，stop≤65），
并在 `_call` 阻塞规划等待中每 0.05 s 轮询 arm health，达到软停阈值立即
中止以便 failure_recovery 在 <65°C 时先回 rest；`run_live_grasp` 独立
默认仍 55/65。但当前待机 j23 约 47–49°C，未降到 ≤42°C；真机前需重新
`prepare`（场景/姿态会过期）。
**2026-12-19（I-38，官方阈值复核）**：宇树 G1 SDK terminations 的官方
保护阈值是 **casing >85°C、winding >120°C**（`motor_casing_overheat` /
`motor_winding_overheat`；IM6014 电机页另写驱动板 >90°C、绕组 >130°C
停机）。旧默认 65°C 硬停 / 55°C 警告明显偏保守：本系统按两路温度取大
判定，旧 65°C 实际在 winding 65°C、casing 约 48–50°C 就停，距官方
casing 85°C / winding 120°C 很远。现改为：**`arm_health` / failure_recovery
硬停 85°C、警告 70°C；`execute` 软停 80°C、警告 65°C**（软停仍低于硬停
5°C，便于 failure_recovery 在 <85°C 时先回 rest；硬停等于官方 casing 上限，
对 winding 仍保守 35°C；`validate_thresholds` 上限 85°C，`execute` 上限
80°C）。85/120 是保护停机阈值，不是建议工作点；仍应凉机起步、持续看温度。

**13. 任务失败/中止后先回 handover rest，再诊断或停栈。**
失败后不要把手臂留在 checkpoint/非休息位做规划或诊断。只要手臂仍在跟随
`/arm_sdk`、电机 mode/温度正常，先用同一 engaged 栈的
`./scripts/return_right_arm.sh` 受控回 handover rest，再停栈、停相机/恢复视频；
若任一臂电机已 mode=0、温度过高（≥85°C 硬停；execute 软停 80°C）、发生自碰撞或不再跟随
`/arm_sdk`，不要发回位/重启命令，直接停栈并关机冷却，之后再只读检查。
规划/诊断在非 rest 位超过约 1 分钟就应先回位。2026-12-18 在 checkpoint 2
停留 13 分钟导致右肩 roll 过温保护、右臂 mode=0 掉到髋侧；停栈后保护解除，
右臂又自动重新使能并升向最后目标，用户发现后才关机（I-26）。后续抓取流程
要把“失败后先回 rest/冷却”作为固定收尾步骤，不能直接开始下一轮诊断。
**已实现（2026-12-18 晚，离线，未真机复验）**：`g1_grasp_session.sh execute`
启动前先查 `./scripts/arm_health.sh`（必须双臂健康 **且右臂已在 handover rest**，
否则拒绝 fresh 交接，I-23）；失败时自动运行
`./scripts/recover_after_failure.sh`（`tools/failure_recovery.py`）——健康且
非 rest → 同一栈 `return_right_arm.sh`，确认回 rest 后才停栈；已在 rest →
直接停栈；任一臂 mode=0/温度≥85°C/motorstate≠0/无 `/lowstate` → 不发回位
命令，停栈并提示 **POWER OFF NOW**；回位失败 → 保持 engaged 栈并报
`left_engaged`。`--no-auto-return` 才回到旧的“失败保留栈”行为。
接近 guard 允许 200→180→150 mm 动态回退（`approach_guard_candidates` 把
150 mm 写死为下限）；实时 5 mm table floor、10 mm 连续 clearance、20/10/5 mm
下探 guard 和瓶子碰撞体都不变。详见 I-27。

**2026-12-19 真机复测（I-28）**：guard 回退、健康/rest 门禁和右肘自检
通过，但开手下探 Cartesian 在 10 mm 下只到 **91.4%** 失败；自动回位因
`q_pre` 处手臂挡住相机、live scene 返回 **HTTP 400** 失败；右肩 pitch
`j22` 在回位失败后 68°C（≥65°C），**停栈后电机仍使能保持非 rest，温度
继续升到 86°C**，断电重启后才降回 41°C。**听到 `POWER OFF NOW` 必须立刻
断电；“停栈”不会让仍使能的手臂停止发热。** 自动回位目前依赖 live
scene，手臂遮挡相机时不可用；I-29 已加缓存场景回退（未真机验证）。
**2026-12-19 修复（I-29）**：缓存回退、默认下探漂移门禁、可选有界目标
修正、接近 piece 复用、prepare guard 回退均已完成离线实现/单测/离线
MoveIt 复现；**未真机验证**。详见 I-29。

**14. 启动真机栈可能触发腿部原地踏步（2026-12-26，I-67）。**
两次 `run_g1_moveit.sh start` 把 5 个节点并发接入 domain 0，启栈后约 6–8 s
机器人腿突然原地踏步，均由用户主动断电处置；`g1_trajectory` 一帧 `/arm_sdk`
未发，逐节点单独接入和零节点静止对照均不触发。但 12-19～12-24 的 16 次成功
抓取也同为 5 节点并发启动且未触发，I-68 复核也未复现：**5 节点并发不是充分
条件，具体 DDS 触发消息/真正根因尚未钉死。** **在根因与代码级缓解验证前：**
- 每次启真机栈前另开终端常驻 `python3 tools/loco_watch.py`（只读订阅
  `/lowstate`，监视腿部 12 关节 + IMU）；确认启动 5 s 内能看到基线和采样，
  一有告警立即中止启动/停栈并按预案准备断电。
- 必须有用户在场、机器人周围清空、断电预案；不得无准备复现，也不要在
  没有监视和防护时做“逐节点累加”实验。
- 仍然只能走 `./scripts/run_g1_moveit.sh start|stop`；**不得**绕过脚本手工
  逐节点启动。错峰/延迟启动必须在脚本或 launch 内实现并单独验证后才算缓解。
- `tools/robot_services.py --json status` 的语义是 `0=on、1=off`；硬规则 1
  仍然禁止碰 `ai_sport`。诊断与证据索引见
  [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)。

**2026-12-26 晚复核（I-68）**：成功参数启栈 + 右肘 0.1 rad 自检未复现踏步
（最大腿角偏差 ~12.6 mrad、gyro ~0.123 rad/s），测试后仅见右腿约 2° 小姿态调整
（无命令源，原因未定）；历史 16 次成功也同为 5 节点并发。**根因未定，错峰启动
不是已验证修复；不要因此放松监视/防护。**
I-69（17:47–17:50）同样在成功参数下完成标准抓取并 `EXECUTE_OK`，腿部 0 告警
（225,075 样本）；这仍不能定位根因，防护/监视要求不变。

**2026-12-26 I-71 补充线索**：两次事故是裸调 `run_g1_moveit.sh start`（未设
`RMW_IMPLEMENTATION`），落回 ROS 2 默认 `rmw_fastrtps_cpp`；而机器人本体与所有成功
启栈路径都显式锁 `rmw_cyclonedds_cpp`（脚本只设 `CYCLONEDDS_URI`，对 Fast DDS 无效）。
这是目前与全部成功路径系统性对应的最强差异（另一个事故独有差异是
`emulate_tty:=false`）。§9 已做正向单变量对照，未做反向 Fast DDS 复现，根因仍未
100% 钉死。脚本缺 RMW 锁定已由默认护栏补上（`RMW_IMPLEMENTATION` 默认锁定
CycloneDDS、调用者显式值优先，2 项离线测试）；详见
[docs/rmw-mismatch-analysis-2026-12-26.md](docs/rmw-mismatch-analysis-2026-12-26.md)
与 `docs/incidents.md` I-71。**脚本已内置默认 CycloneDDS；显式设置仍优先。
监视/防护要求不变。**

## 已知事实，别重新测

| 事实 | 值 |
|---|---|
| 机器人 | G1 29-DoF + Dex3-1（两只手，各 7 自由度） |
| 有线网卡 / 机器人地址 | `enp7s0f1` / `192.168.123.164` |
| 官方温度保护（I-38） | G1 SDK：casing >**85°C**、winding >**120°C**；IM6014 页：驱动板 >90°C、绕组 >130°C 停机。**是保护停机值，不是工作点**。本系统：`arm_health`/`failure_recovery` 硬停 casing **85** / winding **115**、警告 70/85；`execute` 默认 per-channel 软停 casing **78** / winding **95**、警告 70/85（legacy 单阈值模式 65/80，上限 80） |
| 手臂增益 | `kp=60, kd=1.5`（腰 240/6，腿 300/10） |
| 手指增益 | `kp=1.5, kd=0.1` |
| 全伸下垂 | 0.17 rad，约合手上 8 cm（kp=60） |
| 手臂可达半径 | 肩到指尖 54.1 cm，手腕约 45 cm |
| 手指间距 | 食指+中指固定 5.7 cm（俯抓时物体在这个方向的宽度必须 < 5.7 cm 才能跨过去） |
| 手张开时的夹持开口 | 平面插入时拇指指腹到食指/中指指腹约 **3.8 cm**（I-9）；**先接近再合手能包住 6.6 cm 瓶身**——2026-12-23/24 真机已多次夹住（只抓不抬升；I-64/I-66） |
| 真机手位 | 左右手实测都是闭合手形（不在 /lowstate，见 `current_hands.json`；时间以文件 `saved_at` 为准） |
| 抓取目标（默认 vs 验证配方） | 默认 `GRASP_HEIGHT=0.10`、`approach_down=30°`、`TARGET_DY=-0.045`、`xdir=(0,0,-1)`；**I-66 验证配方 = `h=0.085` + `0°` 竖直手掌**（范围 [0.08,0.13]，`h<0.10` 必须 `approach_down<=5°`）。旧 30°/15° 倾斜下 `h<0.10` 曾碰桌/回放不稳；0° 时手指水平，开手间隙更大（h=0.085 开/合手 40.8/43.1 mm）。`xdir=(0,0,1)` 是翻手 180° 的 I-12 错误 |
| 当前物体与场景 | 以 `tools/fixtures/bottle_scene.json` 为准（每次 `prepare` 覆盖）。2026-12-26 19:27:33 最后测量（I-73 prepare）：橙盖 PET 瓶，直径 66.4 mm、瓶身到 h=115 mm、瓶盖顶 **171.6 mm**；中心 **(0.355816, 0.021599)**，桌面 z@瓶心 **−0.03204**（已知瓶径 0.0332 m，I-13）。瓶位会移动，别复用旧值 |
| 竖直手掌的可达边界 | 肩到指尖 54.1 cm。`0° + h=0.085`：瓶位 `x≤0.39 m` 可用（x=0.39 IK 0.08 mm；x=0.395 0.99 mm；x=0.40 3.9 mm；x=0.427 20.6 mm 不可达）；`h=0.08` 时侧向 waypoint IK 失败（2.8 mm），所以 8.5 cm 是当前最低。瓶位在 `x≈0.43` 时只能斜抓（8–10°）或把瓶子挪近 |
| 当前分段计划 | 以 `tools/fixtures/moveit_plan_staged.json` 为准；2026-12-26 19:28:50 计划 `8c17fac1…`：h=0.085/0°、approach 11 段/29.24 s、descent 4 段/12.47 s。19:29 I-73 真机复验跑通；瓶位变了必须重测重规划 |
| 深度相机 | D435i，fx 604.121 / fy 603.755 / cx 323.267 / cy 244.263，深度单位 mm；serial 243122075771 |
| URDF | 用 `g1_29dof_with_hand_rev_1_0.urdf`（**不是** `g1_29dof_rev_1_0.urdf`，那个是橡胶手） |
| 测试 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q` |

## 上真机的固定顺序

> **2026-12-26 I-67 起（启栈前必须）**：`run_g1_moveit.sh start` 目前仍是 5 个
> 节点并发接入 domain 0，曾两次在 6–8 s 后触发腿部原地踏步。启动前必须另开
> 终端常驻只读 `python3 tools/loco_watch.py --duration 1800`（确认能看到
> `/lowstate` 基线），并确认用户在场、机器人周围清空、有断电预案。已加的 RMW
> 默认护栏（I-71）只覆盖一条强线索，不等于根因修复。详见
> [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)。

```bash
cd ~/Desktop/g1-real-robot-debug
./scripts/ai_preflight.sh                 # 先只读体检；有 BLOCKERS 先处理
./scripts/arm_health.sh                   # 只读：双臂 mode/温度/motorstate/rest 偏差
# I-67：另开终端先运行 python3 tools/loco_watch.py --duration 1800（只读，确认有 /lowstate）
./scripts/run_g1_moveit.sh status        # 先确认没有残留
./scripts/run_g1_moveit.sh start         # 只用这个启动，它会拒绝双实例
# 然后：单关节 0.1 rad 验证 → 小幅度动作 → 才谈任务
./scripts/run_g1_moveit.sh stop          # 按进程组收，并复查
python3 tools/save_pose.py               # 停栈并等释放后刷新夹具
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh                # 再检查左臂/当前状态
```

失败后的固定收尾不再手工“停栈等冷却”：`g1_grasp_session.sh execute` 会自动
调用 `./scripts/recover_after_failure.sh`；手工执行 `run_live_grasp` 或需要
单独收尾时运行 `./scripts/recover_after_failure.sh`（`--dry-run` 只检查）。

启动前用 `ros2 topic info /arm_sdk` 确认发布者数为 0（内置 `g1_arm_example` 若占着，
按上面第 1 条关掉）；启动后必须恰好 1 个发布者，且是 `g1_trajectory`。
机器人重启后 `g1_arm_example` 会恢复 on，先 `python3 tools/robot_services.py
switch g1_arm_example off`；抓取前把相机让给 live scene（`switch video_hub_pc4
off`，等 3–5 s 再起服务）。完整抓取流程见 [docs/fast-grasp.md](docs/fast-grasp.md)。

离线的 MoveIt 栈（`g1_plan.launch.py`，domain 77）也算在 `run_g1_moveit.sh` 的
running guard 里；跑真机栈前先把它停掉。

仿真里能先验的（几何、路径形状、抓取姿态），**先在仿真里验**：

```bash
# 当前瓶子 + 当前分段计划（先离线 MoveIt 生成，再回放；加 --long-table 用长桌 guard）：
python3 tools/mujoco_play_staged.py --long-table
# I-64：预演真机的分阶段合手（与 execute --close-thumb-delay 一致）：
python3 tools/mujoco_play_staged.py --long-table --close-thumb-delay 1.0
# 交互查看（只在本机，不动真机）：
DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_staged.py \
    --plan tools/fixtures/moveit_plan_staged.json --close-thumb-delay 1.0 --long-table
```

## 当前状态（2026-12-26 19:48 最后更新）

- **2026-12-26 19:11–19:33（I-73 抓取复验）**：SSH 打通后，WorkBuddy 侧先用
  裸 `execute --yes` 首抓（19:19），因未带 `--live-target-correction`，瓶心约
  5.3 mm 漂移未修正，`closed without contact` 未抓到；自动回 rest 0.0094 rad。
  19:29 重新 `prepare`（瓶心 `(0.35582, 0.02160)`、0°/8.5 cm/拇指延后 1.0 s）
  后按 I-69 完整配方复抓（run `20261226T102936Z-grasp_execute-51-c11323`）：
  实时修正最大 `xy=(-6.6,+0.9) mm / dz=+6.5 mm`，`grasped`、保持 5 s、
  `EXECUTE_OK`、同栈开手释放并回 rest（0.0092 rad）。两次 `loco_watch`
  156,892 / 157,214 样本、0 告警、零踏步；run `...50-81432e` 为失败首抓。
  证据：`log/g1_agent/evidence_2026-12-26_I73/`。
- **2026-12-26 19:43–19:48 只读复查**：控制 PC `enp7s0f1` 为 NO-CARRIER，
  `192.168.123.164` ping/SSH 超时，机器人是否已关机/断线待确认；本地
  `run_g1_moveit.sh status` 仍为 not running。I-73 执行日志记录 19:33 收尾时
  栈停、scene 服务停、`video_hub_pc4 on`、`g1_arm_example off`、`ai_sport on`、
  双臂健康（右 rest 9.2 mrad）、preflight 无 blocker。恢复链路后先只读检查，
  不要直接动作。

- **2026-12-26 19:06（跨 AI SSH）**：控制 PC 新增专用 key
  `~/.ssh/g1_robot_ed25519`（600，不入库），机器人 `unitree` 的
  `authorized_keys` 已授权该公钥（加之前该文件不存在；已核对目录 700/文件 600）。
  新增 `scripts/robot_ssh.sh`、`docs/robot-ssh.md` 和 4 项离线测试；本机
  `~/.ssh/config` 增加 `ssh g1`/机器人 IP 的 key 映射（已备份原 config）。
  已从无 ssh-agent 环境验证登录成功；`g1_exec` 不再是必要条件。未启栈、未动臂，
  也未启动 live scene。
- **2026-12-26 18:04–18:11（I-70）**：I-69 收尾的 `video_hub_pc4 on` 是
  protect 重试窗口内的假 on；实际视频服务于 17:53 已停。原因为 live scene
  收尾后 D435i UVC 重枚举、`/dev/videoN` 编号变化，`videohub_pc4` 硬编码的
  `/dev/video4` 指向无格式节点。用户确认后停 action4 gst、重载 `uvcvideo`、
  重启 video_hub；18:11 节点回到 0–5、PID 10439 稳定、状态 on。`action4`
  留在停止状态（它原本就已 `not-negotiated`；5002 端口不监听）。详见
  [docs/incidents.md](docs/incidents.md) I-70 与
  `log/g1_agent/evidence_2026-12-26_video_hub_index_shift/`。
  当前服务：`ai_sport on`、`g1_arm_example off`、`video_hub_pc4 on`；
  真机栈 not running、`/arm_sdk` 0。
- **腿部事件（2026-12-26，I-67）**：两次 `run_g1_moveit.sh start` 后腿部原地
  踏步，用户断电处置；我方未发任何 `/arm_sdk` 帧，触发与整栈 5 节点并发接入
  domain 0 强相关，具体 DDS 消息未钉死。据事故记录 17:00：`carrier=1`、
  `ai_sport on`、`g1_arm_example off`、真机栈 `not running`、腿稳定站立。
  **根因尚未钉死；已落地的 RMW 默认护栏只覆盖一条强线索，不等同修复。下次启栈
  必须按硬规则 14 先开 `tools/loco_watch.py`、用户在场、断电预案。**
- **2026-12-26 17:19–17:37 复核（I-68）**：用成功参数 + 显式 CycloneDDS 启栈、
  右肘 0.1 rad 自检；5 节点并发、`/arm_sdk` 唯一 `g1_trajectory`；腿/IMU 全程
  无 I-67 型踏步（最大腿角偏差 ~12.6 mrad、gyro ~0.123 rad/s；只有右踝速度
  噪声告警）。测试后 17:34 观察到右腿约 2° 小姿态调整，无命令源，8 s 检查稳定、
  原因未定。当时（17:37）：栈停、`/arm_sdk` 0、`g1_arm_example off`、`ai_sport on`、
  双臂 rest 健康（rest 45.3/7.8 mrad，49/46°C）、preflight 无 blocker；夹具已刷新。
  **5 节点并发不是充分条件，根因未钉死；不要把错峰启动当已验证修复。**
- **I-69 抓取复验成功（2026-12-26 17:47–17:50）**：标准配方 0°/8.5 cm/拇指
  延后 1.0 s；新瓶心 `(0.355726, 0.025105)`，目标 `[0.3489,−0.0213,0.0521]`；
  `EXECUTE_OK`，手部 `grasped` 并保持 5 s 健康，随后开手释放、同栈回 rest
  （17.6 mrad）；run `20261226T084731Z-grasp_execute-5-73c4e9`，wall 191.84 s。
  `loco_watch` 17:47:23–17:52:17：225,075 样本、0 告警（最大腿角 8.55 mrad、
  gyro 0.038 rad/s）；**用户确认“OK, 还不错”**；只抓不抬升。收尾时：栈停、
  `/arm_sdk` 0、`g1_arm_example off`、`ai_sport on`、`video_hub_pc4 on`；
  双臂 rest 健康（左 47°C/16.0 mrad，右 52°C/17.6 mrad）、preflight 无 blocker；
  `current_pose.json`/`current_hands.json` 已刷新。
- **上一次成功抓取（2026-12-24，I-66）**：2026-12-24 14:28 I-66 抓取（`0° / 8.5 cm / 拇指延后 1.0 s`）
  `EXECUTE_OK`；14:20 同参数另一次成功；用户确认“可以的，还不错”并录像。
  两次都只抓不抬升，5 s 保持后开手释放、同栈回 rest。
- **测试**：全仓 `912 passed`（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q`）；`build/`、`install/` 已按新仓库路径重建 8 个包。
- **上一次成功抓取收尾（2026-12-24 14:30）**：真机栈已停、`/arm_sdk`
  发布者 0、`g1_arm_example off`、`video_hub_pc4 on`、`ai_sport on`；
  双臂 rest 7.4 / 9.5 mrad、右 42 °C / 左 39 °C、手无故障；
  `ai_preflight.sh` 无 blocker。下次动作前仍要重新只读检查。
- **夹具（`tools/fixtures/`，下次 `prepare` 会覆盖）**：`bottle_scene.json`
  为 2026-12-26 19:27:33 实测（I-73 prepare），瓶心 **(0.355816, 0.021599)**，
  桌面 z@瓶心 −0.03204；`moveit_plan_staged.json` 为 19:28:50 计划
  `8c17fac1…`（h=0.085、0°、11 段/29.24 s + 4 段/12.47 s）；
  `grasp_preview.json` 为 19:29:12 生成（`close_thumb_delay_s=1.0`）。
  `current_pose.json` / `current_hands.json` 在 19:33 抓取收尾后刷新。
  瓶位可能被本次释放推动，**下次必须重新测量/准备**。
- **当前标准配方**：
  - prepare：`--sim-verify --forward-approach --side-approach --side-right 0.14
    --side-up 0.20 --side-low-up 0.0 --grasp-height-above-table 0.085
    --approach-down-deg 0 --close-thumb-delay 1.0`
  - execute：`--yes --forward-stage-checkpoints --scene-timeout 10
    --close-thumb-delay 1.0 --gravity-waist --live-target-correction
    --live-table-angle-tol-deg 4.0 --live-scene-anchor-grace-s 20
    --checkpoint-tolerance 0.08 --return-attempts 2 --return-after-close
    --post-run-hold-s 5`（温度用默认 per-channel 70/78、85/95；
    `--handover-rest-tolerance` 仅 boot rest 偏大时用）。
  - `0°` 竖直 + 8.5 cm 要求瓶位 **x≲0.39 m**；更远（如 x≈0.43）时 0° IK 差
    ~20 mm，需要把瓶子挪近或改用 8–10° 倾角。
- 历史状态（2026-12-14 至 2026-12-23）：[docs/status-log.md](docs/status-log.md)；
  事故/修复：[docs/incidents.md](docs/incidents.md)（最新 I-73；I-72 SSH 阻塞已解除；
  I-69/I-73 抓取成功、I-70 相机、I-67 专项
  [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)，
  其中 §8 为 I-68 复核、§8.7 为 I-69 后续）。

## 其他约定

- 新增事故按 `docs/incidents.md` 的结构往下追加，**不要改写已有条目**；
  新状态写进本文件顶部“最新”和 `docs/status-log.md`（历史），不要在多个文档
  重复维护长状态块。
- 可复现的失败样本/夹具放 `tools/fixtures/`，**不要放 `/tmp`**；真机证据
  （run、日志、对比图、NOTES）放 `log/g1_agent/evidence_<日期>_<主题>/`
  （`log/` 被 gitignore，重要结论必须写进 incidents）。
- 当前 MuJoCo 工具：`tools/mujoco_play_staged.py --long-table [--close-thumb-delay 1.0]`
  （回放/验证）、`tools/mujoco_view_staged.py --plan <plan> --close-thumb-delay 1.0
  --long-table`（交互查看）；`mujoco_bottle.py --grasp` 是静态检查，**不是**
  有效抓取验证（I-9/I-10/I-12）；旧 `mujoco_grasp.py`/蓝盒子结论只作历史参考。
- live scene 服务：`python3 tools/robot_services.py switch video_hub_pc4 off`
  后等 **3–5 s**，再在机器人上起
  `/usr/bin/python3 /home/unitree/live_scene_server.py --host 192.168.123.164
  --port 8765 --known-radius 0.0332`；刚切换就起偶尔报
  `Frame didn't arrive within 5000`，重启即可。重启后 `g1_arm_example` 会恢复
  on，需 `switch g1_arm_example off`。跨 AI SSH 入口见
  [docs/robot-ssh.md](docs/robot-ssh.md)（`./scripts/robot_ssh.sh`）。
