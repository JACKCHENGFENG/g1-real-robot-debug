# 离线 MoveIt 规划 + MuJoCo 回放（2026-12-15 更新）

目标：在 **带桌子/瓶子的 MoveIt 场景**里规划右臂，把轨迹先送进 MuJoCo 跑一遍。
全程离线：隔离 ROS domain，不启动 `/arm_sdk`，真机不动。

## 组成

| 文件 | 作用 |
|---|---|
| `tools/measure_scene.py` | 在机器人上用头部 D435i 量桌面平面和桌面上的物体（必须在机器人上跑，且先停 teleimager；见下文） |
| `src/g1_moveit/launch/g1_plan.launch.py` | 离线规划栈：robot_state_publisher + move_group + 静态状态/场景节点；`rviz:=false` 可完全无界面。**没有** state bridge / hand bridge / 轨迹执行器 |
| `src/g1_moveit/rviz/g1_plan.rviz` | 规划视图：`right_arm` 组、显示场景几何（桌子/瓶子） |
| `tools/moveit_plan_state.py` | 发布 `current_pose.json` + `current_hands.json` 的 `/joint_states`（**右手设为张开**），并把桌子 + 4 段瓶子加到 `/apply_planning_scene` |
| `tools/moveit_plan.py` | `/plan_kinematic_path`（OMPL）到 q_pre + `/compute_cartesian_path` 垂直下落到目标；保存 `tools/fixtures/moveit_plan.json`；发布 `/display_planned_path` |
| `tools/mujoco_play_moveit.py` | 在 MuJoCo 里回放 MoveIt 轨迹（先张右手 → 轨迹 → 合手 → 抬 8 cm），输出接触/抬升报告；`--headless` 或交互窗口 |
| `tools/fixtures/moveit_plan.json` | 当前轨迹（2026-12-15 14:00：162 点、16.0 s） |
| `tools/fixtures/moveit_plan_2026-12-14.json` | 昨天瓶位生成的旧轨迹（保留作对照；不要和当前 scene 混用） |

## 瓶子移动后：重新测一次

用户移动瓶子后，**不要改轨迹常量**。抓取高度和手姿态不变，只更新物体中心，
然后重算目标。2026-12-15 的流程：

1. 在机器人上、`teleimager-server` 停止时量一次（约 8.5 s）：
   ```bash
   python3 tools/measure_scene.py --waist YAW ROLL PITCH --frames 5
   ```
   `--waist` 用 `current_pose.json` 里第 13–15 个值（索引 12–14）。工具返回桌面
   平面和物体中心/高度。
2. 用**已知瓶径 66.4 mm** 修正中心。透明 PET 瓶身的深度会让自由圆拟合半径偏小
   （今天实测 55 mm），但瓶盖/已知半径的圆柱拟合给出的中心一致到几毫米。把
   `tools/fixtures/bottle_scene.json` 的 `axis_base_xy`、桌面平面和 `cap_top_h_m`
   更新；同时用 `tools/save_pose.py` / `tools/save_hand_state.py` 刷新只读实测：
   ```bash
   python3 tools/save_pose.py          # /lowstate，只读
   python3 tools/save_hand_state.py    # /dex3/*/state，只读
   ```
   当前瓶心：`(0.3895, 0.0140)`，桌面 z≈`-0.0313`，总高约 `0.1796 m`；中心估计
   不确定度约 ±5 mm。
3. 本地启动无界面的离线 MoveIt（第一次启动约 8 s）：
   ```bash
   set +u; source /opt/ros/humble/setup.bash; source install/setup.bash; set -u
   export ROS_DOMAIN_ID=77
   export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
   export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>\
     <NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
   ros2 launch g1_moveit g1_plan.launch.py rviz:=false
   ```
4. 另一个终端（同样 env）规划；2026-12-15 的墙钟约 6.6 s（不含栈启动）：
   ```bash
   python3 tools/moveit_plan.py
   ```
5. MuJoCo 先跑一遍：
   ```bash
   MUJOCO_GL=glfw python3 tools/mujoco_play_moveit.py --headless
   ```

测量 + 规划现场约 15 s 出仿真轨迹。想再快，下一步可以固定一个桌面上的安全
**staging 位姿**，缓存从当前 rest 到 staging 的 OMPL 段；瓶子位置变化时只做
最后 10–20 cm 的笛卡尔移动。那部分还没有实现。`--low-motion` 目前只是实验：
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

## 当前结果（2026-12-15 14:00；瓶子中心 (0.3895, 0.0140)）

**MoveIt**

- 目标：`GRASP_HEIGHT=0.10`，`TARGET_DY=-0.045`，`xdir=(0,0,-1)`。抓取点在瓶右侧：
  `[0.38271, -0.03175, 0.06851]`。手从当前位到抓取姿态的旋转 **50.1°**（不是翻 180°；
  昨天的 xdir 错误见 I-12）。
- 场景：table + body/shoulder/neck/cap 四个圆柱；右手张开、左手按真机闭手。
- 路径：OMPL 到 q_pre（133 点、13.2 s）+ Cartesian 到 q_g（30 点、2.8 s）；
  合并 162 点、16.0 s；起点误差 0，终点误差 0.0049 rad。规划命令墙钟约 6.6 s。
- **实际最大关节行程 1.906 rad**（`right_wrist_roll_joint`，第 133 点）；峰值隐含
  速度 0.15 rad/s。这个值按每个 waypoint 与当前姿态取最大值，和
  `trajectory.py` 的护栏口径一致。
- 真实栈轨迹执行器的**默认 `max_excursion=0.6 rad` 仍会拒绝这条轨迹**。这次没有
  执行，也没有改护栏；真机前必须明确决定分段还是确认放行。
- 试过 `--low-motion`：IK 目标的最大关节差只有 1.064 rad，但 OMPL 找到的中间
  轨迹在插值点撞桌（`table`–`right_hand_index_1_link`），`plan_kinematic_path`
  返回 `-2`。所以默认仍用能通过规划的分支；这条低行程分支不能直接拿来执行。

**MuJoCo 回放**（kp=60、双手真实起始状态、MuJoCo 无自碰撞）

- 规划阶段有一次 `thumb_2`–桌面接触，最大 **0.1 mm**；合手/抬升阶段没有桌面接触。
- 到抓取点时：瓶子仍直立，手比规划目标低 **11.2 mm**；右臂关节与轨迹一致，腰部
  roll/pitch 被动下垂约 −0.012 / +0.029 rad（没有发腰指令）。
- 合手 + 抬 8 cm：瓶子升高 **76.1 mm**、倾斜 19.8°；接触在
  `thumb_2`、`index_1`、`middle_1`，最大穿透 1.4 mm。
- 全程没有 `/arm_sdk`，真机没有动作。瓶心测量本身有约 ±5 mm 误差，所以这里的
  “能抬”不证明真机对准；真机前还要验证视觉中心/手爪间隙。

## 真机执行前的待办

1. 决定是否提高 `max_excursion`（当前 0.6 会拒绝 1.906 rad 的腕 roll 行程），或者
   分段/重新规划；不要直接改护栏。
2. 在真机上先张开右手（真实动作，需要确认）；MoveIt 轨迹本身假定右手已张开。
   当前真机两手仍是闭手。
3. 这次已经刷新了 `current_pose.json` / `current_hands.json`（2026-12-15 13:50 左右，
   只读）；真机操作前如果姿态变了，要再刷新并重规划。
4. 按 AGENTS 的顺序：先单关节 0.1 rad 验证，再小幅度，最后才是任务。
5. 重新评估下垂/碰撞余量：回放里手位下垂 11.2 mm、规划阶段 0.1 mm 擦桌，但仿真
   摩擦和自碰撞都是简化模型；真机规划按已知的 0.17 rad / ~8 cm 下垂再打折。

## 踩坑记录

- **透明瓶身的深度不能直接信半径。** 今天自由圆拟合得到直径 55 mm，而瓶子实际
  是 66.4 mm；瓶身中心也随拟合方式差约 5–10 mm。用已知半径的圆柱拟合和橙色瓶盖
  交叉确认，最终 `axis_base_xy` 取 `(0.3895, 0.0140)`。真机前要验证这个中心。
- **`shape_msgs/SolidPrimitive` 的 CYLINDER 尺寸是 `[height, radius]`**，不是
  `[radius, height]`。按 `[radius, height]` 填会把瓶子变成半径 0.115 m 的薄饼，
  导致 `/compute_cartesian_path` 在 45% 处“撞”瓶而停住；改成 `[height, radius]`
  后 100%。这个顺序和 MuJoCo 的 cylinder `size` 正好相反。
- **侧抓的 `xdir` 符号不是小事。** `xdir=(0,0,1)` 会令 `+y`（捏合轴）朝 −Y，
  手从 rest 到抓取姿态是 165.9°，就是用户看到的“转 180°”；改 `xdir=(0,0,-1)`
  后是 46.7°（12-14）/50.1°（12-15）。`ik.rotation_from_axes` 的 doc 已写明，
  详见 I-12。
- **`max_excursion` 必须对每个 waypoint 取最大值。** `tools/moveit_plan.py` 曾经
  只看最后一点，把 12-14 的修正轨迹报成 1.315 rad（实际 1.712 rad）；现在输出
  字段与 `trajectory.py` 的护栏口径一致。
- **`/monitored_planning_scene` 依赖 RViz，不是 move_group 的无条件话题。**
  `rviz:=false` 时 `moveit_plan.py` 会等不到它；已改为查 `/get_planning_scene`
  服务。这样 headless 规划才能工作（也让规划更快）。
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
