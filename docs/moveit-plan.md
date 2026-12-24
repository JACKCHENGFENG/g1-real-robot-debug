# 离线 MoveIt 规划 + MuJoCo 回放（2026-12-16 20:07 更新）

> **当前（2026-12-24 14:30）**：抓取流程见 [fast-grasp.md](fast-grasp.md)；
> 场景/计划以 `tools/fixtures/bottle_scene.json` / `moveit_plan_staged.json`
> 为准（每次 `prepare` 覆盖；最后一次 2026-12-24 14:25/14:26）。规划器当前
> 用 `--side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0
> --forward-approach`，25 cm pre-grasp、200 attempts、200 mm approach guard；
> 关键抓取参数：
> - `--grasp-height-above-table`：抓取帧距桌面高度，范围 **[0.08, 0.13] m**，
>   默认 **0.10**；`<0.10` **必须**同时 `--approach-down-deg <= 5`（I-66）。
> - `--approach-down-deg`：手掌接近轴下倾角，范围 **[0, 30]°**，默认 **30**；
>   0° = 手掌竖直、食指/中指连线与瓶轴平行（I-65/I-66）。
> - 两个参数由共享 `tools/grasp_limits.py` 校验（`validate_options()`，先查
>   倾角范围再查抓高，可单测）；planner/session/MuJoCo 几何共用同一范围。
> - 2026-12-24 的验证配方：`--grasp-height-above-table 0.085
>   --approach-down-deg 0`（需瓶位 `x≲0.39 m`）；12-23 的 15°/0.10 也真机跑通。
> 计划内嵌 `scene` 与 43 关节 `start_state`；`mujoco_play_staged.py` /
> `mujoco_view_staged.py` 直接用计划内嵌的 scene/start_state 回放。
> 本文下面 12-16 的旧章节只作历史；旧 plan 不能重放。

> **此前状态（2026-12-16 14:55，I-15）：** 右肘单关节真机验证已于 14:22 通过。
> 14:40 刷新姿态/手态，14:41 重新测量当前场景（瓶心约
> `(0.40223, -0.00947)`，桌面在瓶心处 z≈`-0.02851`）并生成新的分段计划：
> 闭手接近 **143 点 / 5 段**，开手 Cartesian **39 点**；MuJoCo 长桌回放无桌面
> 接触，瓶子最终上抬 **73.5 mm**。执行期安全层（场景门禁、机器人侧 live RGB-D
> 服务、场景 watcher、关节 tracking/torque/speed 监测）已接入，详见
> [docs/live-safety.md](live-safety.md)。真机栈/live 场景服务已停，`/arm_sdk` 0，
> `g1_arm_example` 关闭。
>
> **但 14:52 第一次带安全层的 `approach_closed_1` 尝试失败**：MotionGuard 在
> 第一条 feedback 上把 `JointTrajectoryPoint` 当数组，客户端崩溃且没有 cancel；
> 轨迹服务端完成 3.2 s / 0.447 rad 的段，20 s 后自动释放。没有发现碰撞，场景
> 与当前 MoveIt 状态都有效；右臂已回 rest。解析/兜底 cancel 已修（327 passed，
> 包已重建），**尚未真机复测**。另发现：释放/停栈后手臂回 rest，所以
> “一段→停栈→重规划”无法累积到 pre-grasp。详见 [docs/incidents.md](incidents.md)
> I-15。

目标：在 **带桌子/瓶子的 MoveIt 场景**里规划右臂，把轨迹先送进 MuJoCo 跑一遍。
全程离线：隔离 ROS domain，不启动 `/arm_sdk`，真机不动。

## 组成

| 文件 | 作用 |
|---|---|
| `tools/measure_scene.py` | 在机器人上用头部 D435i 量桌面平面和桌面上的物体（必须在机器人上跑，且先停 teleimager；见下文） |
| `src/g1_moveit/launch/g1_plan.launch.py` | 离线规划栈：robot_state_publisher + move_group + 静态状态/场景节点；`rviz:=false` 可完全无界面。**没有** state bridge / hand bridge / 轨迹执行器 |
| `src/g1_moveit/rviz/g1_plan.rviz` | 规划视图：`right_arm` 组、显示场景几何（桌子/瓶子） |
| `tools/moveit_plan_state.py` | 发布 `current_pose.json` + `current_hands.json` 的 `/joint_states`（`--right-hand open` 是规划假设，默认；`real` 为实测闭手），并把桌子 + 4 段瓶子加到 `/apply_planning_scene` |
| `tools/moveit_plan.py` | `/plan_kinematic_path`（OMPL）到 q_pre + `/compute_cartesian_path` 垂直下落到目标；保存 `tools/fixtures/moveit_plan.json`；发布 `/display_planned_path` |
| `tools/moveit_plan_staged.py` | 先用**闭手** OMPL 到 pre-grasp（默认 15 cm，可调），检查张手状态有效后再规划**开手** Cartesian 下探；保存分段计划 `tools/fixtures/moveit_plan_staged.json`（需要 `right_hand:=real` 的离线栈）。当前更近的瓶位用 20 mm guard 时需要 18 cm + 200 attempts |
| `src/g1_moveit/staged_executor.py` | 实机回放存好的分段计划：`ros2 run g1_moveit run_staged_plan --through STEP [--return] [--yes]`；先核对完整 `start_state` 和 MoveIt 当前状态；按顺序调用 `/g1_hand/{left,right}/grip`；不做重新规划。`--recovery` 是仅用于单段移出已存在碰撞的受限模式 |
| `tools/mujoco_play_moveit.py` | 在 MuJoCo 里回放 MoveIt 轨迹（先张右手 → 轨迹 → 合手 → 抬 8 cm），输出接触/抬升报告；`--headless` 或交互窗口 |
| `tools/mujoco_play_staged.py` | 按新顺序回放分段计划：闭手接近 → 张手 → 开手下探 → 合手 → 抬升；可 `--render-dir` 输出检查图 |
| `src/g1_moveit/gravity.py` | 用 G1 MJCF 计算机械臂重力前馈力矩（`motor_cmd[i].tau`），供 `trajectory.py` 的可选 `--gravity-ff` 使用 |
| `src/g1_moveit/runtime_guard.py` | 执行期场景新鲜度/一致性门禁、关节 tracking/torque/speed 监测、live scene watcher（纯 Python，可单测） |
| `tools/live_scene_server.py` | 机器人上的只读实时 RGB-D HTTP 服务；给场景门禁/watcher 和新的快速流程提供实时桌面/瓶心测量；支持 `--known-radius` 和 `POST /shutdown` |
| `src/g1_moveit/live_grasp.py` | 新的保持会话执行器 `run_live_grasp`：每个臂段前用当前关节角和实时桌面/瓶子重规划；接近 checkpoint 来自计划，下探用完整实时 Cartesian 路径到目标手位；带 MotionGuard/LiveSceneWatcher，不负责启动/停止臂栈 |
| `src/g1_moveit/live_plan.py` | 在线执行的纯数据逻辑：解析计划配方、checkpoint、分段、轨迹消息转换、场景合并 |
| `src/g1_moveit/scene_objects.py` | 离线规划、live 执行和 plan_state 共用的桌子/瓶子碰撞体构建器 |
| `tools/grasp_session.py` / `scripts/g1_grasp_session.sh` | 重启后的快速会话：`prepare` 测量/重测/离线规划/预览，`execute --yes` 自检+真机执行+清理，`cleanup` 停相机服务并恢复视频 |
| `tools/robot_services.py` | 只允许读状态和切换 `g1_arm_example` / `video_hub_pc4`；`ai_sport` 在代码层面被禁止切换 |
| `tools/fixtures/moveit_plan.json` | 19:05 版旧轨迹（测试前姿态，186 点、18.4 s）；**不能直接执行**。当前 staged 规划器只把它当 IK seeds，不再使用旧 target |
| `tools/fixtures/moveit_plan_staged.json` | **2026-12-16 20:06 当前计划（真机待确认）**：长/抬高桌 guard 下闭手接近 18 cm pre-grasp（162 点，6 段，16.02 s）→ 开手 Cartesian 下探（49 点，2 段，4.79 s）；含 `scene.measured_at` 和完整 43 关节 `start_state` |
| `tools/fixtures/grasp_preview.json` | 快速流程准备的计划和场景 SHA-256、场景时间、准备时间；`execute --yes` 只接受与预览一致的文件 |
| `tools/fixtures/left_recovery_plan.json` | 20:23 左臂复位轨迹（31 点/3.0 s，最大 0.132 rad）；已执行，姿态已变，不能重放 |
| `tools/fixtures/moveit_plan_2026-12-14.json` | 昨天瓶位生成的旧轨迹（保留作对照；不要和当前 scene 混用） |

## 瓶子移动后：重新测一次（2026-12-16 20:07 更新）

用户移动瓶子或桌子后，**不要改轨迹常量**。抓取高度和手姿态不变，只更新物体
中心和桌面，然后重算目标。重启后的首选是 `./scripts/g1_grasp_session.sh
prepare`（见 [docs/fast-grasp.md](fast-grasp.md)）；以下是手工等价步骤。

1. 在机器人上、`teleimager-server` 停止时量一次（约 8.5 s）：
   ```bash
   python3 tools/measure_scene.py --waist YAW ROLL PITCH --frames 5 \
       --known-radius 0.0332
   ```
   `--waist` 用 `current_pose.json` 里第 13–15 个值（索引 12–14）。工具返回桌面
   平面和物体中心/高度。
2. 用**已知瓶径 66.4 mm** 修正中心。透明 PET 瓶身的深度会让自由圆拟合半径偏小，
   但瓶盖/已知半径的圆柱拟合给出的中心一致到几毫米。把
   `tools/fixtures/bottle_scene.json` 的 `axis_base_xy`、桌面平面和 `cap_top_h_m`
   更新；同时用 `tools/save_pose.py` / `tools/save_hand_state.py` 刷新只读实测：
   ```bash
   python3 tools/save_pose.py          # /lowstate，只读
   python3 tools/save_hand_state.py    # /dex3/*/state，只读
   ```
   当前瓶心以 `bottle_scene.json` 为准（最后一次 2026-12-24 14:25:
   `(0.381205, 0.016231)`、桌面 z@瓶心 −0.03339、高 172.1 mm、橙盖
   `orange_cap`；已知瓶径 0.0332 m，I-13）。
3. 本地启动无界面的离线 MoveIt（第一次启动约 8 s）：
   ```bash
   set +u; source /opt/ros/humble/setup.bash; source install/setup.bash; set -u
   export ROS_DOMAIN_ID=77
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>\
     <NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
   ros2 launch g1_moveit g1_plan.launch.py rviz:=false right_hand:=real
   ```
4. 另一个终端（同样 env）规划。`moveit_plan_staged.py` 现在从当前场景计算
   target；`--source-plan` 只提供 IK seeds：
   ```bash
   python3 tools/moveit_plan_staged.py --pre-grasp-height 0.18 \
       --attempts 200 --plan-time 120
   ```
5. MuJoCo 先跑一遍：
   ```bash
   MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py --long-table
   ```

当前场景下 15 cm / 20 mm guard 的规划会被 MoveIt 的插值碰撞校验拒绝；
18 cm + 200 attempts 能成功。规划是随机采样，失败时可重试或改用
`grasp_session.py` 的候选高度/尝试次数回退。`--low-motion` 目前只是实验：
它能选出更靠近当前姿态的 IK 分支（本次 1.064 rad），但 MoveIt 的中间轨迹会碰桌，
默认不要用。

## 运行（带 RViz 时）

```bash
# 离线 MoveIt/RViz（必须用隔离 domain；launch 会拒绝 domain 0）
set +u; source /opt/ros/humble/setup.bash; source install/setup.bash; set -u
export ROS_DOMAIN_ID=77
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>\
  <NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
ros2 launch g1_moveit g1_plan.launch.py            # 默认带 RViz
python3 tools/moveit_plan.py                       # 另一个终端
MUJOCO_GL=glfw python3 tools/mujoco_play_moveit.py # 可选交互窗口
```

- RViz 里桌子/瓶子来自 `bottle_scene.json`，机器人姿态来自今天的
  `current_pose.json`；**右手在 MoveIt 里是张开的**（真实右手仍是闭手，必须先
  张开，这一步还没做）。
- 轨迹显示需要 `DisplayTrajectory.model_id` 非空；空字符串时 RViz 不显示路径。
- `moveit_plan.py` 现在用 `/get_planning_scene` 服务确认场景，所以不再依赖
  `/monitored_planning_scene`（后者来自 RViz，无界面模式会等不到）。
- 离线栈和真实栈不要同时当 MoveIt 用：`run_g1_moveit.sh status` 会把这里的
  move_group 算成“arm stack running”，所以跑真机栈前先停掉离线栈。

## 2026-12-16 14:41 当前计划与执行期安全层（新抓取未执行）

14:22 单关节测试后，14:40 用 `save_pose.py` / `save_hand_state.py` 刷新夹具，
14:41 重新用 D435i 测量（5 帧；已知瓶径修正）：

- 瓶心 `(0.40223, -0.00947)`；7–11.5 cm 拟合 `(0.40326, -0.00902)`；自由拟合
  直径 64.04 mm；总高 180.7 mm；桌面 `n=(-0.0650, -0.0069, 0.9979)`、
  `offset=-0.054533`，瓶心处 z≈`-0.02851`。
- 右肩到瓶心 0.4968 m（z=0.047）/0.4776 m（h=0.08），仍可达。
- 新计划 `tools/fixtures/moveit_plan_staged.json`：闭手接近 **143 点 /
  14.18 s / 5 段**（最大关节行程 1.951 rad），开手 Cartesian **39 点 /
  3.77 s**；target `[0.39573, -0.05516, 0.07128]`；计划包含
  `scene.measured_at=2026-12-16T14:41+09:00`。第一次 OMPL 仍可能因路径插值点
撞桌返回 -2，重试一次后通过；这是已知的 MoveIt 行为，不能只看返回码。
- 第一段 `approach_closed_1`：33 点 / 3.20 s，最大行程 0.447 rad（右肩 roll）。
  右臂 7 关节从当前位 `[0.2896, -0.2004, 0.0311, 0.9853, -0.1276, 0.0387,
  -0.0167]` 到 `[-0.0855, -0.6477, -0.1663, 0.6131, 0.2253, 0.0029,
  -0.1670]` rad。
- MuJoCo 长桌回放：无桌面接触；合手/抬升只有瓶子接触，最大穿透 0.8 mm；
  最终上抬 **73.5 mm**、倾斜 21.7°。
- **执行期安全层**（代码见 `src/g1_moveit/runtime_guard.py`，说明见
  [docs/live-safety.md](live-safety.md)）：
  - 场景门禁要求计划 scene 与当前 fixture 一致、测量不超过 180 s、桌面 guard
    余量 ≥5 mm；
  - 机器人上可运行只读 `tools/live_scene_server.py`，返回实时桌面与瓶心；14:44
    实测约 2.2 s/次，桌面差 0–2 mm、法向 <0.3°、瓶心 1–2 mm；服务测试后已停；
  - `run_staged_plan --yes` 现在要求 `--scene-url`；每个 arm step 前后 + 运动中
    由 watcher 检查 live scene，超过门限就取消 action；
  - `MotionGuard` 用 `/joint_states` 的 position/velocity/effort 和 action
    feedback 监测，超限/数据超时就取消 action（取消会释放 arm_sdk 权重）；
  - 全仓测试 **327 passed**；安装包已 colcon 重建。
- **I-15 之前**（14:41）没有执行新的真机动作。14:52 该计划被用于一次
  **无监控**的 `approach_closed_1` 尝试（详见 I-15）；当前计划已不能直接复用，
  需要先修复/复测监控，再决定保持 arm_sdk 的跨段流程。

## 2026-12-16 14:13 当前场景的离线计划（历史；已被 14:41 计划取代）

用户在机器人不重启的情况下重新插好 D435i USB 线，相机恢复枚举（serial
`243122075771`）。14:10 用只读 `/lowstate`、`/dex3/*/state` 刷新姿态和手态，
两只手都是闭合手形；14:11 在相机空闲时重新测量当前桌面/瓶子：

- 自由圆拟合直径 64.15 mm（3–10 cm 高度）；按已知 66.4 mm 瓶径的拟合中心取
  `(0.4022, -0.0078)`，7–11.5 cm 高度拟合为 `(0.4035, -0.0073)`。橙色瓶盖中心
  y 一致、x 差约 11 mm，中心估计仍约 ±5 mm。
- 总高 181.7 mm；桌面 z≈`-0.0300`；可见桌面边缘 x 0.272..0.735、y
  -0.351..0.354。右肩到瓶心 0.4977 m（z=0.047）/ 0.4785 m（h=0.08），仍在
  0.541 m 可达范围内。
- `tools/moveit_plan_staged.py` 改为从当前场景直接算 target；旧
  `moveit_plan.json` 的目标比当前场景偏 90.6 mm，只保留作 IK seeds。
  长/抬高桌 guard：x 0.272..1.200、y ±1.000、桌面抬高 20 mm。
- 闭手 OMPL 到 15 cm pre-grasp：152 点 / 15.05 s / 5 段；开手 Cartesian 下探：
  39 点 / 3.80 s / fraction 1.000。最大关节行程 1.942 rad（右腕 roll），每段
  ≤0.45 rad。起点、闭手/张手 pre-grasp 的 `/check_state_validity` 都 valid。
- 第一次 `/plan_kinematic_path` 返回 `-2`：OMPL 找到的路径在 index 64–65 插值点
  上 `table` × `right_hand_middle_0_link` 碰撞；重试一次后得到有效路径。新计划
  已在 MuJoCo 长桌回放中验证，但该次失败说明 OMPL 结果必须由 MoveIt 的路径
  有效性检查拦截，不能只看 error_code。
- MuJoCo `--long-table` 回放：没有桌面接触；合手/抬升只有瓶子接触
  （`index_1` / `middle_1` / `thumb_2`），最大穿透 0.7 mm；最终瓶子上抬
  **73.6 mm**、倾斜 21.6°。回放图在
  `tools/fixtures/staged_replay_current/`。
- **14:13 生成该计划时没有启动真机栈，也没有发任何运动或手爪命令。** 计划
  `start_state` 是这一帧静态姿态；之后的单关节真机验证见下一节。真机抓取前
  仍需重新给数字并等确认，且不得跳过实时场景更新/闭环的剩余工作。

## 2026-12-16 14:22 右肘单关节真机验证（已执行；抓取未执行）

用户明确确认“现在执行右肘 0.1 rad 验证”后执行，过程如下：

1. 为清空 `/arm_sdk`，用官方 RobotState
   `ServiceSwitch("g1_arm_example", False)`；服务列表随后显示
   `g1_arm_example=1`（关）、`ai_sport=0`（仍开）、`video_hub_pc4=0`，
   `/arm_sdk` 发布者 1→0。
2. 用 `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true
   auto_release_after:=20.0` 启动真机栈；`/arm_sdk` 恰好 1 个发布者
   （`g1_trajectory`），并确认 `gravity_ff=true`、`auto_release_after=20.0`。
3. 先 `execute_plan` dry-run（不发送），再执行
   `ros2 run g1_moveit execute_plan --group right_arm
   --delta right_elbow_joint=-0.10 --yes`：
   - 去程：`right_elbow_joint` 0.9839→0.8839 rad，13 点/1.11 s，峰值
     0.15 rad/s，`error_code=0`；
   - 回程：目标 0.9860 rad，13 点/1.13 s，峰值 0.15 rad/s，`error_code=0`；
   - 约 20 s 后自动释放，然后用 `./scripts/run_g1_moveit.sh stop` 清栈。
4. 停栈后刷新 14:22 的 `current_pose.json` / `current_hands.json`；离线 MoveIt
   对当前 43 关节状态 `/check_state_validity` 为 **valid=true、0 contact**。
   右肘当前 0.9868 rad；相对 14:13 计划 `start_state`，左腕 roll 从 0.0623
   变为 0.1321 rad（约 69.8 mrad）。preflight 因此报“计划 start_state 过期”，
   其余检查通过（`/arm_sdk` 0、栈停、手–髋间隙 > +21 mm）。
5. **没有执行抓取/接近段。** `g1_arm_example` 保持关闭。14:13 计划此时已因
   `start_state` 与姿态不符而过期；14:41 已重新规划并接入执行期安全层，见上面
   14:41 一节。

## 19:05 版结果（测试前姿态；瓶子中心 (0.3553, 0.0697)）

**MoveIt**

- 目标：`GRASP_HEIGHT=0.10`，`TARGET_DY=-0.045`，`xdir=(0,0,-1)`。抓取点在瓶右侧：
  `[0.34786, 0.02315, 0.06872]`。手从当前位到抓取姿态的旋转 **46.8°**（不是翻 180°；
  昨天的 xdir 错误见 I-12）。
- 场景：table + body/shoulder/neck/cap 四个圆柱；右手张开、左手按真机闭手。
- 路径：OMPL 到 q_pre（157 点、15.6 s）+ Cartesian 到 q_g（30 点、2.9 s）；
  合并 186 点、18.4 s；起点误差 0，终点误差 0.0051 rad。规划命令墙钟约 6.8 s。
- **实际最大关节行程 1.758 rad**（`right_wrist_roll_joint`，第 156 点）；峰值隐含
  速度 0.15 rad/s。这个值按每个 waypoint 与当前姿态取最大值，和
  `trajectory.py` 的护栏口径一致。
- 真实栈轨迹执行器的**默认 `max_excursion=0.6 rad` 仍会拒绝这条轨迹**。这次没有
  执行，也没有改护栏；真机前必须明确决定分段还是确认放行。
- 13:55 版试过 `--low-motion`：IK 目标的最大关节差只有 1.064 rad，但 OMPL 找到的
  中间轨迹在插值点撞桌（`table`–`right_hand_index_1_link`），
  `plan_kinematic_path` 返回 `-2`；本版没有重试。默认仍用能通过规划的分支。

**MuJoCo 回放**（kp=60、双手真实起始状态、MuJoCo 无自碰撞）

- 规划阶段有一次 `thumb_2`–桌面接触，最大 **0.2 mm**；到抓取点时张开手没有接触瓶子，
  合手/抬升阶段没有桌面接触。
- 到抓取点时：手比规划目标低 **8.9 mm**；右臂关节与轨迹一致，腰部
  roll/pitch 被动下垂约 −0.018 / +0.024 rad（没有发腰指令）。
- 合手 + 抬 8 cm：瓶子升高 **77.0 mm**、倾斜 20.2°；接触在
  `thumb_2`、`index_1`、`middle_1`，最大穿透 1.4 mm。
- 全程没有 `/arm_sdk`，真机没有动作。瓶心测量本身有约 ±5 mm 误差，所以这里的
  “能抬”不证明真机对准；真机前还要验证视觉中心/手爪间隙。

## 19:30 测试后的重规划（失败 + 安全替代）

2026-12-15 19:25 单关节测试后，`current_pose.json` 变成 19:26 姿态。用这个姿态
直接重跑 `tools/moveit_plan.py` 失败：

- MoveIt 报 `right_arm` 起点碰撞：`right_hand_thumb_1_link` × `right_hip_pitch_link`
  （规划器按右手张开假设）。FixStartStateCollision 把起点移了 0.619 rad 才有效，
  修完起点后的路径又出现 `table` × `right_hand_thumb_2_link`，`plan_kinematic_path`
  返回 `-2`。
- `/check_state_validity` 对照：**实际闭手**姿态有效（0 contact），**右手张开**姿态
  无效（1 contact，thumb_1 × 右髋）。所以当前不能先在 rest 姿态张手。
- 保持右手闭合、用当前实测状态做 OMPL 到旧 `q_pre`：成功，166 点 / 16.41 s，
  最大行程 **1.7774 rad**（右腕 roll，仍需分段）；`q_pre` 处右手张开状态有效
  （0 contact）。
- 因此安全顺序必须改成“**闭手到 pre-grasp → 张手 → 下探**”，不能像旧计划那样
  先在 rest 张手。抓取执行器与分段执行尚未实现；19:05 的 `moveit_plan.json`
  不能直接执行。

## 19:56 分段计划：闭手 15 cm → 张手 → 下探（历史；已被 20:26 取代）

19:05 版 `moveit_plan.json` 和 10 cm pre-grasp 都不再使用。19:54 做完右肘
重力前馈测试后，`current_pose.json` 已于 19:55 刷新；下面的新计划用 **19:55
姿态**、实测闭手和 19:05 的瓶子场景，由 `tools/moveit_plan_staged.py` 生成。
离线栈必须发布闭手状态：

```bash
ROS_DOMAIN_ID=77 ... ros2 launch g1_moveit g1_plan.launch.py \
    rviz:=false right_hand:=real
```

- **为什么从 10 cm 改到 15 cm**：旧 10 cm `q_pre` 在 MuJoCo 几何里，右手中指
  根部离瓶身只有 **-1.1 mm**（会碰）。15 cm 时同一位置闭手离瓶 **+35.0 mm**、
  张手 **+44.6 mm**；MoveIt 的 `/check_state_validity` 对闭手和张手都返回
  `valid=true`、0 个 contact。
- 抓取点与 `q_g` 不变（当前腰部姿态下 FK 误差 0.32 mm / 0.06°）。新
  `q_pre` 为 `[-1.1931, -0.3768, 0.9599, 0.0295, 1.8050, 0.3851, -1.4317]`；
  `right_wrist_roll_joint` 离上限还有 0.167 rad。
- 闭手 OMPL 到 pre-grasp：**163 点 / 16.14 s**，起点偏差 0，终点与 `q_pre`
  差 0.0090 rad；按 0.45 rad 分成 **5 段**，时长分别为
  3.10 / 4.50 / 3.00 / 3.00 / 2.54 s，每段峰值 0.15 rad/s。段内最大行程依次为
  0.435（肘）、0.448（肩 pitch）、0.450（腕 roll）、0.450（腕 roll）、0.352（腕 roll）rad。
- 张手后在 `/check_state_validity` 中有效；从 15 cm 到 `q_g` 的 Cartesian
  垂直下探：**41 点 / 3.94 s**，fraction 1.000，1 段，最大 0.422 rad。
- 文件：`tools/fixtures/moveit_plan_staged.json`。里面有 `stages`、
  `segments` 和 `hand_actions`。**真机执行器还没实现**：按段发送
  FollowJointTrajectory、在段间调用 `/g1_hand/right/grip`；下一次真机前要先写并
  检查这个 runner。计划按 19:55 姿态；真机再动过就要重测/重规划。
- `tools/mujoco_play_staged.py` 回放（手臂重力前馈打开）：
  - 闭手接近阶段在 MuJoCo 里对桌最多 0.3 mm 擦碰、没有碰瓶；开手和下探
    阶段没有接触，合手后抬升 **77.5 mm**、倾斜 22.9°。MoveIt 规划本身 0 碰撞，
    但 MuJoCo 的跟踪误差说明余量很小，真机不能只看 MoveIt。
  - 回放图在 `tools/fixtures/staged_replay/`（`approach_end.png`、
    `open_end.png`、`grasp.png`、`closed.png`、`lifted.png`）。

## 19:54 重力前馈右肘单关节真机测试（通过）

19:54 以 `gravity_ff:=true` 启动真机栈，`/arm_sdk` 恰好一个 `g1_trajectory`。
dry-run 右肘 `0.9907 → 0.8907 rad`，13 点/1.12 s。实际执行去程 13 点/1.13 s、
回程 12 点/1.05 s，两次 action 都 `error_code=0`。测试后右肘 **0.9828 rad**
（比测试前低 0.0080 rad），手臂 2 s 内变化 <0.0001 rad；
`current_pose.json` / `current_hands.json` 刷新为 19:55:55。

两个重要观察：

- 去程和回程之间（19:54:41）触发了默认 5 s 的 auto-release，回程 0.19 s 后重新
  接手仍成功。多段抓取序列必须把 `auto_release_after` 调到 **≥20 s**：新计划
  最长一段 4.5 s，张手本身还要约 3 s，默认 5 s 不够。
- 19:55 夹具里还包含左腕 roll 等约 0.029 rad 的残余（19:26 之后的姿态变化），
  已用于 19:56 重规划；下一次真机前如果姿态再变，要再次刷新、重规划。

这次测试只验证了低位、小前馈和动作回程的正常；**没有验证 pre-grasp 处约
6.7 N·m 的高负载，也不能证明模型系数已经校准。**

## 20:04 分段前馈测试与左臂自碰撞（I-14，已解除；历史）

20:04 用新实现的 `run_staged_plan` 跑了 19:56 计划的 `approach_closed_1`
及其原路回程（右手闭合，`gravity_ff:=true`，`auto_release_after:=20.0`）：

- 去程 / 回程各 32 点、3.10 s，两次 action 都是 `error_code=0`。
- 回程验证读到的起点偏差 **33.1 mrad**（节点日志；runner 打印 34.1 mrad），
  在这种约 **3.36 N·m** 的较高负载下仍低于 50 mrad。
- 但停止真机栈后，没有被轨迹命令过的左臂发生漂移：左肩 roll
  `0.1986 → 0.0911 rad`，左肘 `0.9897 → 1.033 rad`。`/check_state_validity`
  判定当前姿态 `valid=false`：左闭合手与左髋最深 **8.2 mm**（I-14）。

当时因此不能继续规划/执行右侧抓取；19:56 计划基于 19:55 姿态，而
`current_pose.json` 随后已变成无效姿态。**20:23 已按用户确认完成左臂复位**，
见下一节。

## 20:23 左臂复位与 20:26 重规划（历史；已被 2026-12-16 计划取代）

20:04 之后的当前姿态是左闭合手压左髋。用户在确认目标后，用受限的恢复模式
执行 `tools/fixtures/left_recovery_plan.json`：

- 只动左臂，闭手到 `[0.2899, 0.22, -0.0154, 0.9897, 0.1310, 0.0468, -0.0067]`
  rad（19:55 安全姿态再外展 0.021 rad，留余量）；31 点/3.0 s，最大关节变化
  0.132 rad，峰值 0.066 rad/s；右臂/腰/双手保持。
- 运动前 MoveIt 确认当前状态无效、终点有效、路径没有引入新碰撞，约 1.5 s
  后脱离左髋；动作返回 `error_code=0`。释放后左臂稳定，当前 MoveIt
  `valid=true`、0 contact，本地手–髋间隙 **+18.1 mm**（右臂 +17.9 mm）。
- 20:25 刷新 `current_pose.json` / `current_hands.json`；20:26 重跑
  `tools/moveit_plan_staged.py`，生成当前 15 cm 分段计划：
  **153 点/15.13 s，5 段（3.20/3.50/3.00/3.00/2.43 s）**，最大接近行程
  **1.939 rad（右腕 roll）**；开手 Cartesian 下探 41 点/3.94 s，最大 0.426 rad。
  计划带完整 43 关节 `start_state`，起点/闭手/张手状态都 valid。
- MuJoCo 回放：接近阶段对桌最多 0.6 mm 擦碰、无瓶接触；合手后抬升 77.2 mm、
  倾斜 23.1°。**该计划尚未在真机执行。**

## 重力前馈：低位已测，高负载仍待验证

上面的回放给手臂加了理想的 `tau = qfrc_bias`。在 19:54 之前，
`trajectory.py` 一直把 `motor_cmd[i].tau` 发成 0；这次已开启可选前馈做了
低位右肘测试。把姿态放进 MuJoCo 静置 6 s（kp=60，不施加 `qfrc_bias`）：

| 目标 | 最大关节误差 | 手端相对目标 |
|---|---|---|
| 15 cm pre-grasp | 0.107 rad（右肩 pitch） | 低 **59.4 mm**（手在目标上方 90.6 mm，不是 150 mm） |
| grasp `q_g` | 0.094 rad（右肩 pitch） | 低 **49.4 mm** |

所以如果关闭前馈、用纯位置控制直接执行 15 cm 计划，张手前就会被重力拉到
瓶口附近；不能执行，也不要用提高 kp 的办法压（2026-12-14 kp=150 已经剧烈震荡）。

已经实现的**可选**前馈（默认关）：

- `src/g1_moveit/gravity.py`：用 `third_party/.../g1_29dof_with_hand_rev_1_0.xml`
  的质量/惯量，在实测姿态用 `mj_kinematics + mj_comPos + mj_rne` 算右臂重力矩；
  模型只加载一次，500 Hz 下约 9 µs（`mj_forward` 约 1.1 ms，太慢）。
- `trajectory.py`：`--gravity-ff --gravity-scale`；默认覆盖左右两臂 15–28（左 15–21、右 22–28；2026-12-16 20:58 加入左臂），`tau` 按
  `/arm_sdk` weight 同步缩放；不改 kp/kd/q；每个关节限制在 `actuatorfrcrange`
  的 50%（肩/肘最大 ±12.5 N·m，腕最大 ±2.5 N·m）。
- 模型在 q_pre 的右臂力矩：`[-6.70, -1.17, -2.96, -1.02, -0.50, -0.52, 0.02]`
  N·m；当前 rest 最大约 1.75 N·m。
- 真机栈启动：`./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true`
  （默认 false）。19:54 的低位右肘测试已用这个开关执行成功；**q_pre 处约
  6.7 N·m 的高负载、以及 G1 电机对 `tau` 的实际响应系数仍未验证。**

`run_staged_plan` 已写好，20:04 也跑了 3.36 N·m 的 `approach_closed_1`
去程/回程（见 I-14）。它现在会核对完整 `start_state` 和 MoveIt 当前状态；
20:23 的左臂复位使用了显式 `--recovery`。14:13 曾按 12-16 场景重规划，但
14:22 单关节验证后计划的 `start_state` 已过期；下一步必须先重规划并接入实时
闭环，再让用户确认。1.9 rad 接近段不能直接跑。启动前仍要确认 `/arm_sdk` 0 个发布者、
`g1_arm_example` 关闭，并在多步序列用 `auto_release_after>=20 s`；每次真机
动作前仍要先把数字给用户看并确认。

## 真机执行前的待办（历史，2026-12-15/16；当前流程看 fast-grasp.md）

> **历史存档**：下面这份待办属于 2026-12-15/16 的旧静态回放阶段，已被
> `run_live_grasp`（逐段实时重规划）与 2026-12-21/24 的方案取代；不要按它
> 执行。保留用于追溯 I-11..I-14。

> **2026-12-15 19:15 已解除：** `/arm_sdk` 那个发布者是 G1 内置手臂动作服务
> `g1_arm_example`（`/arm/action/state` 当时显示 `holding:false`）。按官方接口用
> RobotState `ServiceSwitch("g1_arm_example", False)` 关闭它（`ai_sport` 保持启用）；
> `/arm_sdk` 发布者数变 0，随后用 `run_g1_moveit.sh start rviz:=false` 启动了真机栈，
> 现在唯一发布者是 `g1_trajectory`（IDLE，0 条消息）。机器人重启后若服务恢复，按同样
> 方法再关；恢复内置动作时用 `ServiceSwitch("g1_arm_example", True)`。19:25/19:54
> 单关节、20:04 分段测试和 20:23 左臂复位都通过；每次测试后真机栈都已停止。
> 当前没有 move_group，`/arm_sdk` 发布者为 0。

1. I-14 左臂自碰撞已于 20:23 解除；当前姿态 valid。2026-12-16 14:41 已按当前
   场景/姿态重新规划（143 点，5 段）；下一次真机只能先跑一段，完后停栈、重测、
   重规划。机器人仍站立，没有栈在运行。
2. 不提高 `max_excursion`（仍是 0.6）：当前计划把 1.951 rad 的接近段切成
   5 段（每段 ≤0.45 rad）+ 1 段下探；真实 runner 已实现。
3. 右手不能在低位直接张开：MoveIt 判定 `right_hand_thumb_1_link` × 右髋碰撞；
   实际闭手姿态有效。新计划改成先闭手到 **15 cm** pre-grasp，再张开右手。
4. `current_pose.json` / `current_hands.json` 已刷新为 2026-12-16 14:40 的姿态；
   该姿态在 MoveIt 中有效。真机操作前仍要再次检查状态。
5. 单关节 0.1 rad 真机测试已执行并通过两次：19:25 左肘（+0.10 rad，12 点/1.03 s
   去程、12 点/1.01 s 回程，均 `error_code=0`）和 19:54 右肘（0.9907 → 0.8907 rad，
   13 点/1.13 s 去程、12 点/1.05 s 回程，均 `error_code=0`）。19:54 用了
   `gravity_ff:=true`，但只验证低位；完成后 5 s 自动释放。20:04 的 32 点分段
   去程/回程也通过，回程起点偏差 33.1 mrad，末端负载约 3.36 N·m。
6. 下垂比旧回放显示的大：不加 `tau` 前馈时，MuJoCo 静置误差约 0.107 rad（pre）/
   0.094 rad（grasp），手低约 6 cm / 5 cm。已实现并开启过默认关闭的右臂重力
   前馈（`--gravity-ff`）：19:54 低位右肘测试通过。**高负载/模型系数仍未验证**，
   6.7 N·m 的 pre-grasp 还要后续验证；不要直接跑 15 cm 接近段。
7. 真机执行顺序：确认 `/arm_sdk` 0 个发布者、`g1_arm_example` 关闭 → 用
   `run_g1_moveit.sh start rviz:=false gravity_ff:=true auto_release_after:=20.0`
   → 确认 `/arm_sdk` 恰好一个 `g1_trajectory` → 启动机器人上 live scene service
   → 只跑 `approach_closed_1` 并带 `--scene-url` → stop → 刷新夹具、重测、重规划。
   每一步前都给用户看数字；live 服务的启动/停止见 [live-safety.md](live-safety.md)。

## 踩坑记录

- **透明瓶身的深度不能直接信半径。** 2026-12-15 自由圆拟合得到直径 55 mm，而瓶子实际
  是 66.4 mm；瓶身中心也随拟合方式差约 5–10 mm。用已知半径的圆柱拟合和橙色瓶盖
  交叉确认（2026-12-16 14:41 的自由拟合直径为 64.04 mm；`axis_base_xy` 取
  `(0.40223, -0.00947)`）。
  真机前要验证这个中心。
- **`shape_msgs/SolidPrimitive` 的 CYLINDER 尺寸是 `[height, radius]`**，不是
  `[radius, height]`。按 `[radius, height]` 填会把瓶子变成半径 0.115 m 的薄饼，
  导致 `/compute_cartesian_path` 在 45% 处“撞”瓶而停住；改成 `[height, radius]`
  后 100%。这个顺序和 MuJoCo 的 cylinder `size` 正好相反。
- **侧抓的 `xdir` 符号不是小事。** `xdir=(0,0,1)` 会令 `+y`（捏合轴）朝 −Y，
  手从 rest 到抓取姿态是 165.9°，就是用户看到的“转 180°”；改 `xdir=(0,0,-1)`
  后是 46.7°（12-14）/50.1°（13:55）/46.8°（19:05）。`ik.rotation_from_axes` 的 doc 已写明，
  详见 I-12。
- **`max_excursion` 必须对每个 waypoint 取最大值。** `tools/moveit_plan.py` 曾经
  只看最后一点，把 12-14 的修正轨迹报成 1.315 rad（实际 1.712 rad）；现在输出
  字段与 `trajectory.py` 的护栏口径一致。
- **`/monitored_planning_scene` 依赖 RViz，不是 move_group 的无条件话题。**
  `rviz:=false` 时 `moveit_plan.py` 会等不到它；已改为查 `/get_planning_scene`
  服务。这样 headless 规划才能工作（也让规划更快）。
- **打开手的位置和手臂姿态有关。** 19:25 单关节测试后，低位 rest 姿态下高举
  `right_hand_thumb_1_link` 会碰右髋（MoveIt 的 `FixStartStateCollision` 试移
  0.619 rad 才过；随后路径又撞桌）。闭手状态本身有效。先闭手移到 pre-grasp
  再开手，离线检查中张开手在 `q_pre` 处有效。不要通过关掉碰撞检查来绕过。
- **10 cm pre-grasp 对闭手太低。** 旧 10 cm `q_pre` 在 MuJoCo 里闭手指尖
  离瓶身 **-1.1 mm**；张手时才有约 36 mm。新计划把闭手接近终点改到 15 cm
  （闭手 +35 mm、张手 +45 mm），不是随手改的常量。
- **无 `tau` 前馈时，纯 PD 在 15 cm pre-grasp 会低 6 cm。** MuJoCo 静置
  kp=60 的肩 pitch 误差为 0.107 rad；这比旧回放（带理想前馈后手低 8.9 mm）
  大一个数量级的情况。真机抓取前必须先验证 `--gravity-ff`，不能把“规划过了”
  当成“会到位”。
- **低关节行程的 IK 分支不等于可执行。** 今天 `--low-motion` 的 1.064 rad 分支
  虽通过状态检查，但 OMPL 的插值路径擦桌，规划服务返回 `-2`。选 IK 分支时要
  同时检查路径，不要只看目标姿态的行程。
- OMPL 到 q_pre 在 10 attempts / 15 s 时曾返回 `-2`（插值路径上 table 与右食指
  碰撞）；30 attempts / 30 s 才能找到有效路径。`tools/moveit_plan.py` 的默认是
  30 / 30；今天这次约 13.2 s 的轨迹时间，墙钟约 6.6 s。
- MoveIt 的 `TRAC-IK`/KDL 求解器不是这里的问题；这里用的是关节空间目标和 MoveIt 自带
  Cartesian 服务。
- 计划里右手的“张开”是按 `current_hands.json` 的右手值覆盖为 0 后发布的；左手保留
  实测闭手。不要把这个静态 `/joint_states` 当成实时真机状态。
- **默认 `auto_release_after=5 s` 对多步序列太短。** 19:54 的右肘测试里，去程和
  回程之间就触发了 auto-release；回程 0.19 s 后重新接手仍成功。新抓取计划的
  最长一段 4.5 s，张手本身还要约 3 s，因此下一步真机栈必须用
  `auto_release_after>=20.0`，否则可能在段间/张手期间释放手臂。
