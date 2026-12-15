# AGENTS.md — 给 AI 助手的第一页

这个仓库控制着一台**真的人形机器人**（Unitree G1 29-DoF + 两只 Dex3-1 手）。
下面的内容是硬规则，不是建议。全部来自真机事故，来源见
[docs/incidents.md](docs/incidents.md)。

## AI 快速开始（30 秒）

1. 运行 `./scripts/ai_preflight.sh`（只读，退出码 1 或出现 `BLOCKERS` 时不要
   启动真机）。
2. 读 [docs/ai-quickstart.md](docs/ai-quickstart.md)；新会话可直接使用里面的
   “最短启动提示词”。
3. 当前（2026-12-15 20:33）：右臂抓取测试执行到合手；用户确认瓶子确实抓住了，
   但桌子被用户移动过。静态场景/离线轨迹无法实时适应环境变化；20:26 计划与
   当前手形/姿态也不再一致，不能重放。真机动作前先给数字、等确认；以后执行
   必须做实时场景更新/闭环反馈，不能再只依赖静态夹具。

## 先读这四份

1. [docs/incidents.md](docs/incidents.md) — 已经真的出过的事故，**读完再动手**
2. [README.md](README.md) 第 7 节「安全（真机必读）」
3. [docs/mujoco.md](docs/mujoco.md) — 哪些结论能信、哪些不能信
4. [docs/moveit-plan.md](docs/moveit-plan.md) — 离线 MoveIt 场景规划 + MuJoCo 回放（domain 77）

## 省时间（2026-12-14 用户要求"不要每次想这么久"）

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
   `g1_plan.launch.py` → `tools/moveit_plan.py` → `tools/mujoco_play_moveit.py`。
   跑真机栈前先停掉离线栈，否则 `run_g1_moveit.sh` 的 guard 会把 move_group 当成
   正在运行的 arm stack 而拒绝启动。
7. **瓶子换位置先重测，不改轨迹常量。** 机器人上（先停 teleimager）跑
   `tools/measure_scene.py` 量瓶心/桌面；更新 `bottle_scene.json`，刷新
   `save_pose.py` / `save_hand_state.py`；本地 `g1_plan.launch.py rviz:=false` +
   `tools/moveit_plan.py`。2026-12-15 实测测量约 8.3 s、规划墙钟约 6.8 s。
   **透明 PET 瓶的深度半径不可信，用已知 66.4 mm 瓶径 + 橙色瓶盖中心**（I-13）。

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
`auto_release_after` 设为 ≥20 s。

**10. 静态场景不是实时环境；桌面/瓶子移动后必须实时更新和闭环。**
2026-12-15 20:32 的右臂抓取测试用预计算的关节轨迹执行，用户确认瓶子确实
抓住了，但**桌子被用户移动过**；程序仍使用 20:25 的静态场景和离线轨迹，
无法在运行中根据桌面变化重新计算。手爪 close 的 `grasped` 是接触/stall
信号，只能说明“卡住”，抓取对象还需视觉或用户确认；这次瓶子由用户确认。
以后不能用固定场景的离线轨迹直接跑：执行前和执行中要用相机/实时几何更新
桌面和瓶子位置，执行器要有实时的位置/力矩/接触监测、停止/抬升；靠近桌面
先保留至少 5 mm 目标余量（规划回放里 0.6 mm 的桌面余量不能作为真机依据），
每段开始前用实时姿态重新计算。当前实现还没有完成，真机不得拿旧计划绕过。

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
| 真机手位（2026-12-15 20:33） | 左手闭手 rest；右手停在抓取后的部分闭合手形（用户确认抓住了瓶子，距 closed 还差 1.17 rad）。不在 /lowstate，见 `current_hands.json` |
| 当前抓取目标 | `GRASP_HEIGHT=0.10`（h=0.08 静态下指碰桌；h=0.09/0.095 会把瓶子碰下桌），`TARGET_DY=-0.045`，接近方向向下 30°，`xdir=(0,0,-1)`（2026-12-15 19:05 手从 rest 旋转 46.8°）；`xdir=(0,0,1)` 是翻手 180° 的 I-12 错误 |
| 当前物体（2026-12-15 19:05） | 橙盖 PET 瓶：直径 66.4 mm、高 179.6 mm，瓶身到 h=115 mm；中心 **(0.3553, 0.0697)**，桌面 z≈-0.0310（机器人重启后重新测量；视觉中心 ±5 mm，见 I-13） |
| 瓶子到右肩的距离 | 0.4723 m（z=0.047 处）/ 0.4712 m（抓取高度 h=0.08），可达上限 0.541 m — **够得着** |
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
# 当前瓶子 + 2026-12-15 分段计划（先离线 MoveIt 生成，再回放）：
python3 tools/mujoco_play_staged.py
```

## 当前状态（2026-12-15 20:35 左右）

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
  计划 `start_state` 过期报 BLOCKED。**当前没有可重放的抓取计划。**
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
  `g1_29dof_with_hand_rev_1_0.xml` 算右臂重力矩；`trajectory.py` 新增
  `--gravity-ff`（仅右臂 22–28，tau 随 arm_sdk weight 缩放，限幅为关节力矩范围的
  50%，不改 kp/kd/q）。q_pre 的模型力矩约
  `[-6.70, -1.17, -2.96, -1.02, -0.50, -0.52, 0.02]` N·m。
  `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true` 才启用；
  19:54 右肘低位测试、20:04 分段测试都已用它执行。**I-14 左臂已复位；下一步是
  用户确认后做真机抓取测试。** 真机 tau 响应方向已通过低位和约 3.36 N·m 分段
  测试，pre-grasp 的约 6.7 N·m 系数尚未验证。
- 单测：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q` 已通过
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
