# AGENTS.md — 给 AI 助手的第一页

这个仓库控制着一台**真的人形机器人**（Unitree G1 29-DoF + 两只 Dex3-1 手）。
下面的内容是硬规则，不是建议。全部来自真机事故，来源见
[docs/incidents.md](docs/incidents.md)。

## AI 快速开始（30 秒）

1. 运行 `./scripts/ai_preflight.sh`（只读，退出码 1 或出现 `BLOCKERS` 时不要
   启动真机）。
2. 读 [docs/ai-quickstart.md](docs/ai-quickstart.md)；新会话可直接使用里面的
   “最短启动提示词”。
3. 当前（2026-12-17 14:24）：机器人今天已重启；I-23 的非休息位 fresh 交接
   失败已记录。硬门禁三条路径均真机通过（0.02 拒绝、默认 0.10 接受、默认
   0.10 拒绝），并在同一 engaged 栈内验证了完整慢速回位：右肘 0.9758 →
   0.69365（3 s）→ 保持 2 s → 7.5 s 回 0.98375，三段均 `error_code=0`，
   跟踪峰值 0.025 rad。当前真机栈已停、`g1_arm_example` 已恢复、视频开、
   `/arm_sdk` 为内置发布者；右臂约 0.9811 rad（距 rest 约 0.003 rad）。
   单测 **352 passed**，包已重建；当前没有有效抓取计划；详见 I-20～I-23。
4. Agent 层（2026-12-16 新增）：`src/g1_agent` 当前是只读的，没有动作工具；
   不要把 `/arm_sdk`、轨迹 topic 或手爪服务接成 Agent 工具。结构见
   [docs/agent-architecture.md](docs/agent-architecture.md)。

## 先读这几份

1. [docs/incidents.md](docs/incidents.md) — 已经真的出过的事故，**读完再动手**
2. [README.md](README.md) 第 7 节「安全（真机必读）」
3. [docs/mujoco.md](docs/mujoco.md) — 哪些结论能信、哪些不能信
4. [docs/moveit-plan.md](docs/moveit-plan.md) — 离线 MoveIt 场景规划 + MuJoCo 回放（domain 77）
5. [docs/live-safety.md](docs/live-safety.md) — 执行期场景门禁、live RGB-D、watcher 和运动监测
6. [docs/fast-grasp.md](docs/fast-grasp.md) — 重启后的快速测量/规划/确认/在线逐段执行
7. [docs/arm-sdk-handover-safety.md](docs/arm-sdk-handover-safety.md) — Arm SDK
   交接/回位事故经验、硬门禁、真机验证矩阵和操作规则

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
4. **深度测量要先把机器人上的 `teleimager-server` 停掉**（它占着 D435i），
   用 pyrealsense2 直接抓；测完再开回去。只有 waist 三个关节影响
   pelvis→camera 的变换。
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

**4. 规划场景里没有桌子时，"无碰"只对机器人成立。**
要抓桌上的东西，先把桌子加成 MoveIt 碰撞体。接近段必须**先到目标上方 10 cm、
再垂直下落**（笛卡尔直线 + 逐点 IK），不要关节空间直接扫过去。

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
手臂。`g1_grasp_session execute` 失败时默认保留真机栈、默认
`--auto-release-after=0`；`--stop-stack-on-failure` 是旧的自动停栈行为。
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

**11. Agent 层默认只读，不能绕过工具安全门。**
`src/g1_agent` 是目前唯一的 Agent 层；只注册只读工具，`SafetyGate` 拒绝所有
`MOTION`/`EMERGENCY` 工具，世界状态来自 `tools/fixtures` 的带时间戳快照
（`live=false`），不是实时感知。不得把 `/arm_sdk`、`/g1_arm_trajectory` 或
任意 ROS topic publish/service 包装成通用 Agent 工具。动作技能只有在实时
场景/闭环、人工确认、`preflight`、计划 `start_state` 校验都接入后才能加；
在那之前不要让 Agent 执行任何动作。新增工具/技能必须走
`src/g1_agent/tools` 或 `skills` 并登记 risk；不要通过修改 `SafetyGate` 绕过。

## 已知事实，别重新测

| 事实 | 值 |
|---|---|
| 机器人 | G1 29-DoF + Dex3-1（两只手，各 7 自由度） |
| 有线网卡 / 机器人地址 | `enp7s0f1` / `192.168.123.164` |
| 手臂增益 | `kp=60, kd=1.5`（腰 240/6，腿 300/10） |
| 手指增益 | `kp=1.5, kd=0.1` |
| 全伸下垂 | 0.17 rad，约合手上 8 cm（kp=60） |
| 手臂可达半径 | 肩到指尖 54.1 cm，手腕约 45 cm |
| 手指间距 | 食指+中指固定 5.7 cm（俯抓时物体在这个方向的宽度必须 < 5.7 cm 才能跨过去） |
| 手张开时的夹持开口 | 平面插入时拇指指腹到食指/中指指腹约 **3.8 cm**（I-9）；**但先接近再合手能包住 6.6 cm 瓶身**，仿真抬升 ~76–87 mm（h=0.10/0.08；I-10/I-11/I-12/I-13，真机未验证） |
| 真机手位（2026-12-16 20:06） | 左右手实测都是闭合手形。不在 /lowstate，见 `current_hands.json` |
| 当前抓取目标 | `GRASP_HEIGHT=0.10`（h=0.08 静态下指碰桌；h=0.09/0.095 会把瓶子碰下桌），`TARGET_DY=-0.045`，接近方向向下 30°，`xdir=(0,0,-1)`；`xdir=(0,0,1)` 是翻手 180° 的 I-12 错误 |
| 当前物体（2026-12-16 20:06） | 橙盖 PET 瓶：直径 66.4 mm、高约 181.2 mm，瓶身到 h=115 mm；中心 **(0.359311, 0.016621)**，桌面在瓶心处 z≈-0.029302（已知瓶径拟合；自由拟合直径偏小，中心不确定度约 ±2 mm，I-13） |
| 瓶子到右肩的距离 | 0.4558 m（瓶身中部 h=0.075 处）/ 0.4528 m（抓取高度 h=0.08），可达上限 0.541 m — **够得着** |
| 当前分段计划（2026-12-16 20:06，已部分执行后失效） | pre-grasp 18 cm；接近 **162 点/6 段/16.02 s**，下探 **49 点/2 段/4.79 s**；20 mm 长桌 guard；离线 MuJoCo 抬升约 76 mm。真机已执行接近 checkpoint 1→2/6 后停在 guard；`start_state`/场景已过期，**不能继续使用**（I-16） |
| 深度相机 | D435i，fx 604.121 / fy 603.755 / cx 323.267 / cy 244.263，深度单位 mm；serial 243122075771 |
| URDF | 用 `g1_29dof_with_hand_rev_1_0.urdf`（**不是** `g1_29dof_rev_1_0.urdf`，那个是橡胶手） |
| 测试 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q` |

## 上真机的固定顺序

```bash
cd ~/Desktop/unitree_ws
./scripts/ai_preflight.sh                 # 先只读体检；有 BLOCKERS 先处理
./scripts/run_g1_moveit.sh status        # 先确认没有残留
./scripts/run_g1_moveit.sh start         # 只用这个启动，它会拒绝双实例
# 然后：单关节 0.1 rad 验证 → 小幅度动作 → 才谈任务
./scripts/run_g1_moveit.sh stop          # 按进程组收，并复查
python3 tools/save_pose.py               # 停栈并等释放后刷新夹具
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh                # 再检查左臂/当前状态
```

启动前用 `ros2 topic info /arm_sdk` 确认发布者数为 0（内置 `g1_arm_example` 若占着，
按上面第 1 条关掉）；启动后必须恰好 1 个发布者，且是 `g1_trajectory`。

离线的 MoveIt 栈（`g1_plan.launch.py`，domain 77）也算在 `run_g1_moveit.sh` 的
running guard 里；跑真机栈前先把它停掉。

仿真里能先验的（几何、路径形状、抓取姿态），**先在仿真里验**：

```bash
python3 tools/mujoco_grasp.py probe      # 静态干涉
python3 tools/mujoco_grasp.py run --staged 0.10 --grasp-yaw -90 --servo 6
# 当前瓶子 + 当前分段计划（先离线 MoveIt 生成，再回放；加 --long-table 用长桌 guard）：
python3 tools/mujoco_play_staged.py --long-table
```

## 当前状态（2026-12-17 14:24 更新）

- **2026-12-17 14:24：同一 engaged 栈内完整慢速回位真机验证通过（I-23）**：
  默认 0.10 容差启栈（起始右肘 0.9759，距 rest 0.008），同一个栈内完成：
  `down_to_test_pose` 右肘 → **0.69365 rad**（3.0 s，峰值 0.141 rad/s）→
  `hold_2s` 原地保持 2 s → `slow_home` 7.5 s 回 **0.98375 rad**（峰值
  0.058 rad/s）。三段 action 均 `error_code=0`；MotionGuard 跟踪峰值最大
  **0.025 rad**（0.18 rad 阈值），没有停止；0.69365 的 2 s 保持（上次 fresh
  失败的点）这次跟踪峰值 0.013 rad。测试后停栈、恢复 `g1_arm_example`；
  右臂约 0.9811 rad，`/arm_sdk` 回内置发布者。证据：
  `tools/fixtures/same_stack_return_plan.json` 与
  `tools/fixtures/same_stack_return_2026-12-17_{dry,exec,stack}.log`。

- **2026-12-17 14:20：默认 0.10 拒绝路径真机验证通过；0.20 容差受控恢复（I-23）**：
  先在 engaged 栈内把右肘移到 **0.8280 rad**（距 rest 0.15575 rad），停栈后
  仍保持；以默认容差 0.10 重启，发送 +0.05 rad 小目标，节点在发帧前拒绝，
  action `error_code=-1`，右肘保持 0.82794 rad；日志显示
  `right_elbow_joint=+0.828 rad is 0.156 rad from ... (tolerance 0.100 rad)`。
  随后为了避免手臂卡在 non-rest，停栈并以测试容差 0.20 重启，慢速把右肘
  从 0.8279 收回约 0.9839；action `error_code=0`，最终右臂约 0.9758 rad，
  默认容差偏差为 None。测试栈已停、`g1_arm_example` 已恢复、视频开，
  `/arm_sdk` 回内置发布者。证据：`tools/fixtures/default_reject_test_2026-12-17_*`。

- **2026-12-17 14:16：默认 0.10 容差的接受路径真机验证通过（I-23）**：
  当前右臂在 0.93354 rad（距 rest 约 0.050 rad）。关闭 `g1_arm_example` 后
  以默认 `handover_rest_tolerance=0.10` 启动新栈，发送右肘 +0.05 rad 慢速
  回位目标（0.9335 → 0.9835）；节点允许交接，action `error_code=0`，右肘
  最终约 **0.97374 rad**（距 rest 约 0.010 rad）。随后已停栈、恢复
  `g1_arm_example`（开）、视频开，`/arm_sdk` 回到内置发布者。默认 0.10 的
  **拒绝**路径仍需把手臂放到 >0.10 rad 的位置才能真机验证（需要受控恢复）。
  证据：`tools/fixtures/default_accept_test_2026-12-17_*`。

- **2026-12-17 14:11：硬门禁拒绝路径真机验证通过（测试容差 0.02 rad，I-23）**：
  停旧栈后右臂仍在 0.93356 rad；新栈以 `handover_rest_tolerance:=0.02` 启动，
  发送右肘 +0.05 rad 小目标。节点在发任何 `/arm_sdk` 帧前拒绝，action
  `error_code=-1`；日志为
  `REJECTED goal: refusing fresh /arm_sdk handover: measured right_elbow_joint=+0.934 rad is 0.050 rad from ... (tolerance 0.020 rad)`。
  右臂前后均 **0.93354 rad**，没有 weight ramp；随后测试栈已停，
  `g1_arm_example` 已恢复，`/arm_sdk` 由内置发布者占用、视频开。默认 0.10
  的动态拒绝/接受路径尚未真机复测（0.29 rad 起点已被离线和单测确认会被拒）。
  证据在 `tools/fixtures/guard_test_2026-12-17_*`。

- **2026-12-17 14:05：已加非休息位 fresh 交接硬门禁（I-23，尚未真机验证）**：
  `trajectory.py` 的 `G1TrajectoryNode._guard` 现在在 weight<1 的 fresh
  交接目标提交前，用内置 rest 姿态检查全部 arm_sdk 关节；任一关节偏差超过
  `handover_rest_tolerance`（默认 **0.10 rad**）就拒绝目标（action 返回
  `INVALID_GOAL`，不产生 weight ramp / 轨迹帧）。同一已 engaged 栈在
  weight=1 后不受影响；`g1_moveit.launch.py` / `g1.launch.py` /
  `g1_real.launch.py` 暴露了容差参数。新增单测覆盖 rest 接受、手臂/腰偏离
  拒绝、容差边界；全仓 **352 passed**，包已重建。旧真机进程仍保持
  0.93354 rad（仍是旧代码），门禁尚未做真机复测。

- **2026-12-17 13:55：非休息位 fresh `/arm_sdk` 交接真机测试失败（I-23）**：
  用户确认后在重启后的机器人上先做右肘 0.1 rad 自检（往返成功），再慢速
  把右肘移到 **0.69365 rad**（手–髋间隙离线约 +23.5 mm），停栈后确认手臂
  保持该非休息位；重新启动真机栈，计划首个动作是 **2 s 原地保持**（weight
  ramp 测试）。实际首次保持被 MotionGuard 以右肘 **0.250 rad** 跟踪误差
  停止：手臂在 ramp 初段仍被内置控制器向 rest 拉，从 0.69365 升到约
  **0.93354 rad**；第二条 7.5 s 慢速回位没有执行。新的 cancel hold 生效：
  真机栈仍运行、`/arm_sdk` 恰好 1 个发布者 `g1_trajectory`、`auto_release_after=0`、
  手臂稳定保持在 0.93354 rad，没有释放回休息位；`g1_arm_example` 保持关闭。
  结论：固定目标 + 慢速 ramp 仍不足以在非休息位 fresh 交接时阻止内置控制器
  拉向 rest。下一步待定：硬门禁（禁止非休息位 fresh 交接）或试验 weight=1
  立即接管。测试计划/日志在 `tools/fixtures/handover_test*`。

- **2026-12-17 13:45：2.049 rad 回位异常定位并完成代码修复（I-22，尚未真机复测）**：
  昨晚回位第一段只要求右腕 roll 变化 0.294 rad，MotionGuard 报 2.049 rad；
  手臂最终回到开机休息位，与起点差约 2.03 rad。检查发现 weight ramp 在
  第一个目标才开始，且交接期间 `target` 每个 tick 跟随 measured；取消/安全
  停止又会 `request_release()`，手臂被内置控制器带回休息位。
  已改为：交接固定保持起点；取消/安全停止调用 `request_hold()`，保持当前
  实测姿态并禁止自动释放；`g1_grasp_session` 失败时默认保留真机栈、默认
  `--auto-release-after=0`，可用 `--stop-stack-on-failure` 恢复旧行为。
  单测 **348 passed**，包已重建；没有进行真机复测。机器人今天已重启，
  `g1_arm_example` 开启、`/arm_sdk` 为内置发布者，双臂在开机休息位附近。

- **2026-12-16 21:39：右臂已回到起始点附近；慢速回位计划被安全停止（I-21）**：
  右手先慢速合到 CLOSED；桌子由用户移开，但相机仍被回位手臂遮挡，live scene
  测不到瓶体。新增并用 `--skip-live-scene-recovery`（仅限
  `scene_occluded_return=true` 回位计划）执行约 46 s 的 7 段慢速反向路径。
  第一段被 MotionGuard 以右腕 roll 跟踪误差 2.049 rad 安全停止；停栈后右臂
  实际位于 `[0.29394,-0.20914,0.05912,0.98896,-0.13697,0.04008,0.01944]`，
  与 21:19 起始点最大差 **0.0274 rad**，右手闭合，手–髋 +20.6/+15.0 mm。
  慢路径没有完整执行；当前栈停、`/arm_sdk` 0、相机服务停、视频恢复。

- **2026-12-16 21:07：live guard 判定修正（未真机复测）**：
  `run_live_grasp` 不再把计划的 20 mm 抬高 guard 当成实时当前状态的硬门槛。
  实时状态按实测桌面 + 5 mm floor 检查（`--live-table-margin`，不得低于 5 mm）；
  规划优先用计划的 20 mm guard，当前状态在 20 mm 内时依次回退到 10 mm 和
  5 mm floor（`--plan-table-fallback-margin`）；每个候选都用实际
  `/check_state_validity` 确认当前状态。规划路径继续由 MotionGuard /
  LiveSceneWatcher 监视，kp/kd、行程、速度和 0.1 rad 自检规则未放宽。
  单测 **343 passed**，包已重建；尚未用新的计划做真机复测。当前相机瓶心仍偏
  27.5 mm、瓶高读数异常，不能直接拿旧场景复跑。

- **2026-12-16 21:00：左臂重力前馈真机测试通过**：
  以 `gravity_ff:=true` 启动真机栈，日志确认前馈覆盖左右两臂 15–28；
  `/arm_sdk` 唯一发布者为 `g1_trajectory`。左肩 roll 慢速（0.15 rad/s）
  0.1697 → 0.2697 rad，保持 2 s 后实测 0.2664 rad（静态误差 0.0033 rad）；
  回程后最终 0.1723 rad，action 均 `error_code=0`。停栈后左手–髋 +7.0 mm、
  右手–髋 +11.1 mm；未发现持续失稳。测试后栈停、`/arm_sdk` 0、视频恢复、
  `g1_arm_example` 关闭；`gravity_ff` 只在下次真机栈启动时生效。当前无有效
  抓取计划，旧的 20:06 场景已过期。


- **2026-12-16 20:58：身体复查、双臂回到开机休息位附近、左臂重力前馈已加入代码**：
  用户反馈回位后身体可能偏移。只读复查结果：当前 `mode_machine=5`，IMU
  roll/pitch/yaw 约 -0.39/+2.49/-1.30°，陀螺仪接近 0，29 个电机速度最大约
  0.026 rad/s；腿部相对 20:06 开机姿态最大约 0.015 rad（右髋 pitch），腰部
  pitch 差约 0.013 rad；头部相机桌面外参相对 20:06 仅偏 0.69 mm、法向差
  0.24°。没有发现持续失稳或身体相对桌面的偏移；机器人没有全局定位，无法
  量化整机在地面上的绝对平移。双臂最终与开机初值最大差：左 0.036 rad、
  右 0.0197 rad；左手–髋 +5.9 mm、右手–髋 +15.2 mm。真机栈停，`/arm_sdk`
  0，相机服务停，视频恢复，`g1_arm_example` 关闭。相机仍对瓶子报异常
  （瓶心偏 27.5 mm、高度读数 0.271 m），尚未确认是遮挡还是瓶子被碰动；
  旧的 20:06 场景不能用于下一次抓取。**左臂重力前馈已实现**：`gravity.py`
  和 `trajectory.py` 的默认范围改为左右两臂 15–28（左 15–21、右 22–28），
  仍不改 kp/kd，力矩仍限幅在关节范围的 50%；测试 **341 passed**，包已重建，
  **尚未做真机验证**。下次用 `gravity_ff:=true` 启动真机栈时生效。
- **2026-12-16 20:28：live 抓取首次真机部分执行——左臂复位成功，右臂停在接近
  checkpoint 2/6（I-16）**：
  用户确认后，在同一真机栈会话里执行左臂恢复（目标左肩 roll 0.22，最大
  0.119 rad，31 点/3.0 s，只动左臂，`error_code=0`），随后 `run_live_grasp`
  从闭手执行接近 checkpoint 1 和 2（各 3.2 s，action 均 `error_code=0`，
  MotionGuard 正常）。到 checkpoint 3 规划前，live runner 发现
  `right_hand_index_0_link` 与 20 mm 抬高长桌 guard 侵入 1.5 mm，立即停止；
  未张手、下探、合手，未抓瓶。该 guard 在实测桌面上方 20 mm，所以真实桌面
  余量约 18.5 mm（LiveScene 桌面差 0.3 mm/0.47°），不是实际碰桌。当前待决策
  点是：**规划用的 20 mm guard 被当作实际状态的硬碰撞检查**，kp=60 的跟踪
  残差（约 45 mrad）足以让状态落入 guard 1.5 mm。需要确认如何拆分“规划余量”
  与“实际安全余量”，或在检测到这种状态时做右臂小幅撤回再继续。停栈后左臂
  仍安全（+14.3 mm），真机栈/相机服务停、视频恢复、`/arm_sdk` 0；旧计划
  `start_state` 已变，场景确认窗即将过期，不能继续使用。旧的 20:07 条目为历史。

- **2026-12-16 20:07：重启后快速抓取链路已接入；真机待确认**：
  - 需要每次重启后重新测量，不能复用旧计划；用户重启后瓶心从
    `(0.40223,-0.00947)` 变到 `(0.359311,0.016621)`（约 49 mm）。
  - 新增 `./scripts/g1_grasp_session.sh prepare|execute|cleanup`：`prepare`
    只读刷新姿态/手态、从机器人 live scene 服务重测桌面/瓶子、启动并停掉
    隔离离线 MoveIt、生成分段计划、记录计划和场景哈希；`execute --yes`
    校验哈希/场景，只关闭 `g1_arm_example`，启动真机栈并确认
    `g1_trajectory` 是唯一 `/arm_sdk` 发布者，先做右肘 0.1 rad 自检，然后
    运行 `run_live_grasp`。
  - `src/g1_moveit/live_grasp.py` 实现保持 arm_sdk 的在线执行：每个接近
    checkpoint 和每个 Cartesian 段前从当前实测状态重新规划；下探根据完整
    实时 Cartesian 路径是否到达目标手位判断，允许 7-DoF 零空间不同；用
    `MotionGuard` 和 `LiveSceneWatcher` 监视。动作结束才停栈。
  - 新增已知瓶径测量/HTTP 服务 `/shutdown`（`measure_scene.py`、
    `live_scene_server.py`）、`tools/robot_services.py`（只允许切换
    `g1_arm_example` 和 `video_hub_pc4`）和 `scene_objects.py`。
  - **规划发现**：15 cm pre-grasp 在当前场景 20 mm guard 下被 MoveIt 判为
    中间插值状态碰桌（`error_code=-2`）；18 cm + 200 attempts 得到当前完整
    计划。`grasp_session.prepare` 已加入候选高度/多次尝试的回退；当前计划
    与 `tools/fixtures/grasp_preview.json` 已就绪。
  - 端到端 `prepare --sim-verify` 已走通：候选高度回退、离线移动栈启动/
    停止、场景测量、规划和 MuJoCo 回放全部通过。当前计划为 **162 点/6 段
    （16.02 s）+ 49 点/2 段（4.79 s）**，MuJoCo 瓶子上抬约 76 mm；场景测量
    时间为 `2026-12-16 20:06:13`，计划哈希见 `grasp_preview.json`。
  - 当前机器人状态：真机栈未启动；`g1_arm_example` 仍开；`/arm_sdk` 为内置
    发布者；`video_hub_pc4` 已恢复；机器人侧 live scene 服务已停；**本轮
    没有发送任何新的手臂/手爪命令**。当前计划、场景/手态夹具和 MuJoCo
    回放均有效；真机执行仍需用户确认。`run_live_grasp` 和其在线重规划尚未
    经过真机验证。全仓测试 **340 passed**。
- **2026-12-16 14:55：首个带安全层的接近段在无监控下执行；监视器 bug 已修但未复测
  （I-15）**：
  - 用户确认只跑 `approach_closed_1`；计划 scene 14:41，用户确认桌面/瓶子未动；
    14:51 重新测量差 0.7–1.5 mm，执行前 live RGB-D 检查通过（桌面 1.4 mm /
    0.20°，瓶心 0.5 mm）。为保留用户确认的轨迹，这次用
    `--scene-max-age-s 3600` 覆盖了默认 180 s 门禁。
  - 动作发出后，`_feedback_errors()` 把 ROS 2 feedback 的 `error`
    （`JointTrajectoryPoint`）当成 float 数组，抛 `TypeError`；只捕获
    `ValueError`，客户端退出且没有 cancel。trajectory 服务端继续执行并
    20 s 后自动释放。
  - 释放前右臂位置接近该段终点（最大关节差约 0.03 rad）；停栈后右臂回到
    rest `[0.2942, -0.2093, 0.0296, 0.9822, -0.1060, 0.0335, -0.0193]`。
    停栈后 live 场景仍在计划内（桌面 0.91 mm / 0.17°，瓶心 0.72 mm）；
    离线 MoveIt 当前状态 valid、0 contact；preflight 退出 0。没有发现碰撞。
  - 修复：`_point_positions()` 支持 `JointTrajectoryPoint.positions`/list；
    feedback 解析任何异常都转 guard fault 并 cancel；外层 finally 对残留
    active goal 再取消。单测已覆盖真实消息形状，全仓 327 passed，包已重建。
    **尚未真机复测**。
  - **新发现的运行约束**：释放 arm_sdk/停栈后手臂会回内部控制器/rest 位置，
    不会停在段终点。因此“execute one segment → stop → release → replan”无法
    累积到 pre-grasp；要真正抓取，必须保持 arm_sdk engaged 跨多段，或在保持
    状态下逐段重规划（硬规则 10 的严格满足还需要后者）。下一次真机动作前必须
    先定好这个流程，不能直接继续跑第二段。
- **2026-12-16 14:45：执行期实时安全层接入，并按最新场景重规划（抓取未执行）**：
  - 14:22 单关节验证后的姿态/手态于 14:40 重新保存；14:41 重新测量相机场景
    （瓶心 **(0.40223, -0.00947)**、桌面 z_at_origin -0.05465、总高 180.7 mm；
    详见 `tools/fixtures/bottle_scene.json`）。
  - 新离线计划：闭手接近 **143 点 / 14.18 s / 5 段**（最大行程 1.951 rad，
    已按 ≤0.45 rad 分段），开手 Cartesian 下探 **39 点 / 3.77 s**，
    target `[0.39573, -0.05516, 0.07128]`。MuJoCo 长桌回放无桌面接触，瓶子
    最终上抬 73.5 mm、倾斜 21.7°。新计划含 `scene.measured_at`。
  - 安全层实现于 `src/g1_moveit/runtime_guard.py`：场景新鲜度/一致性门禁、
    关节 tracking/torque/speed/timeout 监测、live scene watcher。机器人上部署了
    只读 `tools/live_scene_server.py`，14:44 实测每次约 2.2 s：桌面 0–2 mm、
    法向 <0.3°、瓶心 1–2 mm；高度在手臂进入视野时不可信，所以实时检查不比较
    高度。服务测试后已停止；`video_hub_pc4` 仍启用。
  - `run_staged_plan` 的 `--yes` 非 recovery 模式现在**必须** `--scene-url`，
    且计划 scene 必须是最新测量（≤180 s）；每个 arm step 前/后做 live scene
    检查，动作期间 watcher 持续查，超限/跟踪误差/扭矩/速度/数据超时会取消动作。
  - **没有执行新的真机动作**；`g1_arm_example` 仍关闭。下一次真机只跑
    `approach_closed_1`（33 点 / 3.20 s），结束后停栈、重测、重规划。当前仍
    不是执行器内部自动重规划；本文件与 [docs/live-safety.md](docs/live-safety.md)
    写明了剩余限制。
- **2026-12-16 14:24：右肘单关节真机验证通过（抓取未执行）**：
  - 为清空 `/arm_sdk`，用官方 RobotState `ServiceSwitch("g1_arm_example", False)`；
    服务列表随后显示 `g1_arm_example=1`（关）、`ai_sport=0`（仍开）、
    `video_hub_pc4=0`；`/arm_sdk` 发布者 1→0。没有关 `ai_sport`，也没有进调试模式。
  - 真机栈用 `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true
    auto_release_after:=20.0` 启动；`/arm_sdk` 恰好 1 个发布者（`g1_trajectory`），
    参数确认 `gravity_ff=true`、`auto_release_after=20.0`。
  - `execute_plan` 先 dry-run 再 `--yes`：`right_elbow_joint` 0.9839→0.8839 rad，
    13 点/1.11 s；回程 target 0.9860、13 点/1.13 s；两次 action 都
    `error_code=0`，峰值 0.15 rad/s。20 s 后自动释放，然后
    `./scripts/run_g1_moveit.sh stop` 清栈。
  - 停栈后刷新 14:22 的 `current_pose.json` / `current_hands.json`。右肘当前
    0.9868 rad（相对测试前 +2.9 mrad）；相对 14:13 计划 `start_state`，左腕 roll
    从 0.0623 变到 0.1321 rad（约 69.8 mrad）。离线 MoveIt 对当前 43 关节状态
    `/check_state_validity`：**valid=true、0 contact**；preflight 只有
    “计划 start_state 已过期”这一条 BLOCKER（`/arm_sdk` 0、栈停、手–髋间隙
    都 > +21 mm）。
  - **没有执行抓取/接近段**；`g1_arm_example` 保持关闭，`ai_sport` 仍开。
    14:13 的静态计划因 `start_state` 与当前姿态不符，不能用于执行；按硬规则 10，
    真机抓取前仍必须先接实时场景更新和运行中接触保护。
- **2026-12-16 14:13：D435i 恢复，按当前场景重新测量并重规划（未动真机）**：
  用户重新插好头部相机 USB 线后，`lsusb` 出现 Intel `8086:0b3a`，
  `rs-enumerate-devices` 识别到 serial `243122075771`。当前姿态/手态已用
  `save_pose.py` / `save_hand_state.py` 于 14:10 刷新；相机 5 帧测量在 14:11
  完成。瓶心约 **(0.4022, -0.0078)**（已知 66.4 mm 瓶径拟合；自由拟合直径
  64.15 mm；橙色瓶盖中心 y 一致、x 差约 11 mm），总高 **181.7 mm**，桌面
  z≈**-0.0300**；可见桌面边缘 x 0.272..0.735、y -0.351..0.354。右肩到瓶心
  0.4977 m（z=0.047）/0.4785 m（h=0.08），仍够得着。`moveit_plan_staged.py`
  现在跳过已过期的 `moveit_plan.json` target，直接从当前场景计算 target；在
  长/抬高桌 guard（x 0.272..1.200、y ±1.000、桌面 +20 mm）下 OMPL 闭手接近
  152 点/15.05 s 切 5 段，开手 Cartesian 下探 39 点/3.80 s、fraction 1.000；
  最大关节行程 1.942 rad（右腕 roll），已按每段 ≤0.45 rad 切开。MuJoCo
  `--long-table` 回放无桌面接触，只有合手/抬升的瓶子接触（最大穿透 0.7 mm），
  瓶子最终上抬 **73.6 mm**、倾斜 21.6°。新计划
  `tools/fixtures/moveit_plan_staged.json`，回放图在
  `tools/fixtures/staged_replay_current/`。**本次没有启动真机栈，也没有向
  /arm_sdk 或手爪发任何命令；计划的 `start_state` 只对应当前姿态，真机执行前
  仍要先展示数字、等确认，并检查实时状态。**
- **2026-12-16 机器人智能体层（只读）已加入**：新增 `src/g1_agent`（工具注册/
  schema 校验/安全门/夹具世界快照/JSONL 审计/模型循环/CLI）。当前只注册
  `get_world_state`、`run_preflight`、`read_staged_plan`、
  `check_plan_start_state` 和 `robot_health`，全部 read-only；没有启动任何
  机器人栈，也没有动真机。可用 `PYTHONPATH=src python3 -m g1_agent tools`、
  `health`、`inspect-plan`、`ask`。当时全仓库测试 **312 passed**（2026-12-16；当前为 341）。
  设计见 [docs/agent-architecture.md](docs/agent-architecture.md)。
- **20:15 项目防呆优化（机器人未动）**：新增只读 `./scripts/ai_preflight.sh`
  （检查栈/发布者/世界/夹具/计划指纹/左手-髋间隙）和
  [docs/ai-quickstart.md](docs/ai-quickstart.md)（含新 AI 可直接复制的启动
  提示词）。`moveit_plan_staged.py` 现在先检查完整起始姿态有效，并把完整
  43 关节 `start_state` 写进计划；`run_staged_plan` 会核对 `start_state` 和
  MoveIt 当前状态有效性。I-14 已在 20:23 解除。
- **机器人 2026-12-15 约 17:58 重启；19:05 重新测量**（`tools/fixtures/bottle_scene.json`，
  头部 D435i，`teleimager` 未运行；测量用 19:01 的腰部角，姿态文件现在是 20:25
  测试后的版本）：
  瓶心约 **(0.3553, 0.0697)**（13:55 版是 (0.3895, 0.0140)；机器人站姿和腰部也变了），
  总高约 0.180 m，桌面 z≈-0.0310。右肩到瓶心 0.4723 m（z=0.047 处）/
  0.4712 m（h=0.08），可达上限 0.541 m——**够得着**。透明瓶身视觉中心不确定度
  约 ±5 mm（I-13）；旧快照见 `bottle_scene_2026-12-14.json` / `moveit_plan_2026-12-14.json`。
- **内置手臂动作服务已关**（19:15 左右）：用官方 RobotState
  `ServiceSwitch("g1_arm_example", False)`；服务状态 `g1_arm_example=1`（关）、
  `ai_sport=0`（仍开），没有进调试模式；`/arm_sdk` 发布者由 1 变 0。这个服务依赖
  内置运控，官方要求用 `/arm_sdk` 自主开发前关闭；需要恢复时
  `ServiceSwitch("g1_arm_example", True)`。
- **19:25 单关节真机测试通过**：真机栈 19:15 用
  `./scripts/run_g1_moveit.sh start rviz:=false`（headless）启动；当时 `/arm_sdk`
  恰好 1 个发布者，是 `g1_trajectory`，IDLE、0 条消息。测试 `left_elbow_joint`
  0.9833 → 1.0833 rad（+0.10 rad / +5.7°），去程 12 点/1.03 s、回程 12 点/1.01 s，
  两次 action 都 `error_code=0`；峰值 0.15 rad/s。结束后约 5 s 自动释放，`/arm_sdk`
  5 s 内 0 条消息、手臂稳定。释放后与测试前相比最大残余约 0.039 rad（腕部），
  左肘回到 0.9896 rad；`current_pose.json` 已于 19:26 刷新。
- **截至 20:33，真机栈和离线栈均已停止**；无 move_group，`/arm_sdk` 发布者为
  0。机器人仍站立，`ai_sport` 仍开、`g1_arm_example` 仍关。20:32 右臂抓取测试
  已执行到合手（未抬升），**用户确认瓶子确实抓住了**；桌子被用户移动过，静态
  场景没有实时更新。自动释放后右臂回到休息姿态，右手停在部分闭合的抓取手形。
  MoveIt 当前状态 valid；`./scripts/ai_preflight.sh` 因右手局部几何近似和 20:26
  计划 `start_state` 过期报 BLOCKED。**当时没有可重放的抓取计划；2026-12-16
  14:13 已按新场景重新生成，见上面的当前状态。**
- **19:54 重力前馈单关节真机测试通过**：真机栈以 `gravity_ff:=true` 启动，
  `/arm_sdk` 恰好一个 `g1_trajectory`；dry-run 右肘 0.9907 → 0.8907 rad，
  13 点/1.12 s。执行去程 13 点/1.13 s、回程 12 点/1.05 s，两次 action 都
  `error_code=0`，峰值 0.15 rad/s；约 5 s 后自动释放并停栈。测试后右肘
  **0.9828 rad**（比测试前低 0.0080 rad），手臂 2 s 内变化 <0.0001 rad；
  `current_pose.json` / `current_hands.json` 已于 19:55 刷新。**注意：去程和
  回程之间（19:54:41）触发了默认 5 s 的 auto-release，回程 0.19 s 后重新接手
  仍成功；多段抓取序列必须把 `auto_release_after` 调到 ≥20 s。** 本测试只
  验证了低位、小前馈；pre-grasp 处约 6.7 N·m 的高负载尚未真机验证。
- **20:04 分段前馈测试通过，但释放后左臂自碰撞**：用新写的
  `run_staged_plan` 只跑 `approach_closed_1` 及原路回程（32 点/3.10 s × 2），
  两次 action 都 `error_code=0`；回程的起点偏差 **33.1 mrad**（节点日志；
  runner 打印 34.1 mrad），更低负载测试好，但仍在 50 mrad 内。该段末端模型最大
  重力矩约 **3.36 N·m**（右肩 roll）。测试后停止栈，左臂却在交接/释放后漂移：
  左肩 roll 0.1986→0.0911、左肘 0.9897→1.033 rad，当前姿态经 MoveIt
  `/check_state_validity` 判定 `valid=false`（左闭合手与左髋最深 8.2 mm，I-14）。
  `current_pose`/`current_hands` 已刷新为 20:05；19:56 计划因此**作废**。机器人
  当前稳定但没有再次动作。
- **20:23 左臂复位成功**：用 `run_staged_plan --recovery` 执行
  `tools/fixtures/left_recovery_plan.json`（31 点/3.0 s，峰值 0.066 rad/s，
  最大变化 0.132 rad，只动左臂）。动作 `error_code=0`；当前左臂
  `[0.2899, 0.1979, -0.0163, 0.9896, 0.1319, 0.0466, -0.0068]`，MoveIt
  `/check_state_validity` 为 `valid=true`、0 contact；本地手–髋间隙
  **+18.1 mm**（右臂 +17.9 mm）。停栈释放后稳定。`current_pose`/
  `current_hands` 已刷新为 20:25；20:26 重新生成 15 cm 分段计划。
- **19:30 测试后重规划失败（安全发现）**：在 19:26 姿态下，MoveIt 的 `right_arm`
  起点在**右手张开**时产生 `right_hand_thumb_1_link` × `right_hip_pitch_link`
  碰撞；FixStartStateCollision 把起点移了 0.619 rad 才有效，但随后路径仍撞桌，
  `plan_kinematic_path` 返回 -2。实际**闭手**状态经 `/check_state_validity` 检查
  有效（0 contact）。所以“保持当前姿态先张手再抓”不可行。
- **替代路径的离线可行性已验证**：保持右手闭合，OMPL 规划到旧 `q_pre` 成功
  （166 点、16.41 s，最大行程 1.7774 rad，右腕 roll，仍需分段）；`q_pre` 处右手
  张开状态也有效（0 contact）。下一步应改成“闭手到 pre-grasp → 张手 → 下探”；
  后来复核发现 10 cm 对闭手太低，19:40 改为 15 cm 分段计划；19:54 测试后又用
  19:55 姿态重规划；分段 runner 已实现。20:04 测试后的左臂自碰撞已在 20:23
  解除，20:26 的计划已带完整 `start_state`；真机执行前仍要重新给数字并等确认。
- **20:26 新分段计划（左臂复位后重规划；20:32 已执行到合手，之后过期）**：把闭手接近终点从 10 cm
  改为 **15 cm**（旧 10 cm 的闭手在 MuJoCo 中离瓶 -1.1 mm；15 cm 闭手
  +35.0 mm、张手 +44.6 mm，MoveIt 闭手/张手 `/check_state_validity` 都 valid，
  起点当前状态也 valid）。新 `q_pre` 对应最大行程 **1.939 rad（右腕 roll）**；
  OMPL 153 点/15.13 s，按 0.45 rad 切成 **5 段**（3.20/3.50/3.00/3.00/2.43 s，
  峰值 0.15 rad/s）；张手后 Cartesian 下探 41 点/3.94 s，fraction 1.000
  （1 段，最大 0.426 rad）。文件：
  `tools/fixtures/moveit_plan_staged.json`；工具：
  `tools/moveit_plan_staged.py` + `g1_plan.launch.py right_hand:=real`；
  回放：`tools/mujoco_play_staged.py`（图片在 `tools/fixtures/staged_replay/`）。
  计划现在带完整 43 关节 `start_state`；`run_staged_plan` 会核对并拒绝旧计划。
  MuJoCo 回放（理想重力前馈）闭手接近时对桌最多 0.6 mm 擦碰、无瓶接触；开手和
  下探无接触，合手后抬升 77.2 mm、倾斜 23.1°。**真机 runner（分段 action +
  `/g1_hand/right/grip` 编排）已实现；20:32 执行到合手，手爪报告
  `grasped: fingers stalled 1.17 rad short of the closed pose`；用户确认
  **瓶子确实抓住了**。桌子被用户移动过，静态场景没有实时更新。执行后手形已变，
  计划 `start_state` 不再匹配。

  **20:32 右臂测试结果/实时反馈要求**：计划 8 步全部执行，arm action 均
  `error_code=0`；手爪合手成功、用户确认抓住了瓶子。关键问题是程序完全依赖
  静态场景和预计算关节轨迹：用户移动桌子后，程序既不知道桌面位置变了，也没有
  运行中的实时重算/接触保护；此外规划回放对桌的余量只有 0.6 mm，也太薄。
  以后改用实时闭环（见硬规则 10），不再直接跑这类静态轨迹。
- **重力前馈低位单关节已通过，高负载未验证；默认关闭**：无 `tau` 前馈时 MuJoCo
  静置
  kp=60 的误差为 0.107 rad（15 cm pre）/0.094 rad（grasp），手端低约 59/49 mm；
  所以不能直接执行上述 15 cm 计划。`src/g1_moveit/gravity.py` 用
  `g1_29dof_with_hand_rev_1_0.xml` 算重力矩；`trajectory.py` 新增
  `--gravity-ff`（默认覆盖左右两臂 15–28；2026-12-16 20:58 从仅右臂 22–28
  扩展；tau 随 arm_sdk weight 缩放，限幅为关节力矩范围的 50%，不改 kp/kd/q）。q_pre 的模型力矩约
  `[-6.70, -1.17, -2.96, -1.02, -0.50, -0.52, 0.02]` N·m。
  `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true` 才启用；
  19:54 右肘低位测试、20:04 分段测试都已用它执行。**I-14 左臂已复位；下一步是
  用户确认后做真机抓取测试。** 真机 tau 响应方向已通过低位和约 3.36 N·m 分段
  测试，pre-grasp 的约 6.7 N·m 系数尚未验证。
- 单测：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q` 当时已通过
  **276 项**（2026-12-15 20:21，含 `test_staged_executor.py`）。20:26 离线栈
  启动后又已停止，`/arm_sdk` 发布者为 0。
- **不用腰，右臂单独**：侧抓瓶身（当前 `GRASP_HEIGHT=0.10`，接近方向向下 30°、
  两指上下分开）IK 残差 **0.02 mm / 0.0°**（`tools/ik.py`，只用 7 个右臂关节）。
  没有给腰部下发角度变化（arm_sdk 权重交接时腰部目标保持当前实测值，19:25 的
  0.1 rad 测试也如此）；MuJoCo 里腰的 roll/pitch 会有约 0.012–0.029 rad 的被动下垂（I-13）。
- **`mujoco_bottle.py` 的 TARGET_DY 符号曾经写反了**：`+0.030` 让整个掌/指插进瓶身
  **42 mm**（就是用户说的"穿模"）；改回 `-0.045` 后张开手离瓶身约 **12.8 mm**
  （h=0.10，I-12）。
- **抓取结果**：静态把张开手放目标点再合手（h=0.08）只有 ~9 mm（I-9）；先接近再合手
  的完整序列能托起 ~76–87 mm（h=0.10/0.08，I-10/I-12/I-13）。当前默认 `GRASP_HEIGHT=0.10`
  （桌面余量；h=0.09/0.095 会把瓶子碰下桌）。接触在 thumb_2/index_1/middle_1；
  仿真 mu=0.7、自碰撞关闭、瓶身会滑移并倾斜 ~18–20°。20:32 真机已执行到
  合手，**用户确认瓶子确实抓住了**；未做抬升/搬运。
- **MoveIt 离线规划 + MuJoCo 回放（I-11/I-12/I-13）**：[docs/moveit-plan.md](docs/moveit-plan.md)。
  `g1_plan.launch.py rviz:=false`（domain 77，无 /arm_sdk，headless）+ `tools/moveit_plan.py`
  生成 `tools/fixtures/moveit_plan.json`（**186 点/18.4 s，瓶心 (0.3553,0.0697)，
  手从 rest 旋转 46.8°**；19:05 版，基于测试前姿态），再
  `tools/mujoco_play_moveit.py --headless` 回放。
  OMPL 157 点 + Cartesian 30 点，终点误差 0.0051 rad；规划命令墙钟约 6.8 s。
  规划阶段 `thumb_2`–桌最大 0.2 mm；手位比规划低 8.9 mm（腰被动下垂
  −0.018/+0.024）；合手+抬升瓶子 +77.0 mm、倾斜 20.2°，最大穿透 1.4 mm。
  **最大关节行程 1.758 rad（右腕 roll，第 156 点），真实栈执行器默认
  max_excursion=0.6 会拒绝**。13:55 版试过的低行程 IK 分支（1.064 rad）的 OMPL
  路径撞桌，不能用；本版未重试。计划假定右手已张开（真机手仍闭着），用的是
  19:01 的姿态；19:25 真机测试后姿态已变（19:26 的 `current_pose.json` 已被
  20:25 版本覆盖），抓取前必须重规划。单关节验证和 `approach_closed_1` 分段
  测试已通过。`teleimager` 未运行；20:32 已执行到合手，用户确认瓶子抓住了
  （桌子被用户移动过），未做抬升/搬运。
- 历史（2026-12-14）：上次真机测试失败后机器人被用户**关机**；当晚又开机并换了瓶子，
  当时没有残留进程在写 `/arm_sdk`（`./scripts/run_g1_moveit.sh status` 复查），
  用户说"不要动腰部"。
- **MuJoCo 场景**：`python3 tools/mujoco_bottle.py --still ...`（`--grasp` 是静态放在
  目标点的合手/抬升，以前 h=0.08 时只有 ~9 mm；修正成 `xdir=-Z` 后这个静态测法
  会把瓶子打飞，**它不是有效抓取检查**。完整序列看 viewer/I-10/I-11/I-12；
  `--open-only` 只看张开姿态）。渲染在 `docs/img/bottle-scene.png`、
  `docs/img/bottle-grasp-open.png`、`docs/img/moveit-plan-rviz.png`。
  宽景改成侧面机位（azimuth 100），避免桌子在正面视角下挡住腿、看起来像穿模；
  机器人到桌面最近处实际还有 **16.7 cm** 间隙（`left/right_hip_roll_link` 到桌面）。
- **交互式查看**（只在本机，不动真机）：`MUJOCO_GL=glfw python3 tools/mujoco_view_bottle.py`。
  从安全高度（目标上方 **20 cm**；10 cm 处真实闭手会碰瓶）开始：保持真机的手位
  （闭手）→ 张开右手 → 垂直下落 → 合手 → 抬 8 cm → 张开 → 退回，循环。只有右臂
  7 个关节动，腰不动。底部显示 `hand ±mm | bottle ±mm`；抬升成功会看到 bottle 上升
  （当前姿态下 MoveIt 回放约 77 mm，h=0.10；旧姿态的 ~81 mm 不再作准）。窗口里 P
  暂停/继续，关窗口退出；`--no-approach` 从目标点（右手已张开）直接合手/抬起，
  用来复现 I-9。
- 桌子/瓶子的边长也进了 `bottle_scene.json`（19:05 版 `table.x_min` 0.2576，
  `x_max` 0.8498，`y` -0.3826..0.4441）：`tools/mujoco_bottle.py` 用它建桌面。
- 新增事故请按 `docs/incidents.md` 的结构往下追加，**不要改写已有条目**。
- 可复现的失败样本放 `tools/fixtures/`，**不要放 `/tmp`**（`/tmp` 会被清掉，
  一份复现不出来的事故记录等于没有）。
