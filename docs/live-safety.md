# 执行期实时安全层（2026-12-16）

硬规则 10 要求：真机执行不能直接回放固定的离线场景轨迹。本文记录这次补充的
执行期安全层、实际验证过的部分，以及还**没有**做到的部分。它不能替代
[AGENTS.md](../AGENTS.md) 和 [docs/incidents.md](incidents.md)。

## 组成部分

### 1. 场景新鲜度/一致性门禁 — `src/g1_moveit/runtime_guard.py`

`run_staged_plan` 在任何真机执行前调用 `validate_scene_for_plan()`：

- 计划里必须带 `scene.measured_at`，而且它就是当前 `tools/fixtures/bottle_scene.json`
  的测量（时间相差 < 0.05 s）；
- 当前相机场景不能超过 `--scene-max-age-s`（默认 **180 s**）；
- 计划必须在这次相机测量之后创建；
- 计划嵌入的桌面法向/高度、桌面边缘、瓶心、瓶径和高度必须与当前 fixture 一致
  （位置 0.5 mm、法向 0.5 mrad 的严格门限；重新测量后必须重新规划）；
- `table_guard` 必须启用，桌面抬高余量不能小于 **5 mm**（当前计划是 20 mm）。
  这个 guard 是离线/规划余量；`run_live_grasp` 另用实时安全 floor（默认 5 mm）
  检查当前状态，不能把 20 mm 计划 guard 当实际碰撞下限。

示例输出：

```
scene gate: scene_age=41.9s, plan_age=11.9s, table_margin=20mm
```

### 2. 机器人侧实时 RGB-D 服务 — `tools/live_scene_server.py`

脚本运行在机器人上，D435i 必须空闲。它保持一个 RealSense pipeline，接受：

```
GET /scene?waist=YAW,ROLL,PITCH&frames=2&hint=X,Y,R
```

返回与 `tools/measure_scene.py` 同源的桌面平面/瓶心/高度测量；`hint` 是计划瓶心
附近的 xy 搜索半径，避免接近的手臂被选成“桌上最大物体”。**只读相机**，不碰
`/arm_sdk`。

2026-12-16 14:44 在机器人上实测（当时 `video_hub_pc4` 进程在运行但未推流）：

- 单次约 **2.2 s**（`frames=2`）；
- 桌面高度差约 0–2 mm、法向差 <0.3°、瓶心差约 1–2 mm；
- 带 `hint` 时正常找到瓶子；
- 不带 hint 时 `object.height` 会从约 0.181 m 变成 0.270 m（手臂/环境点进入
  物体 cluster）；因此**实时检查不比较高度**，高度只在离线重新测量时确认。

服务仍需要外部手动启动（`g1_grasp_session.sh execute` 不启动机器人上的进程），
但它会按 `--known-radius` 使用已知瓶径修正瓶心，并支持 `POST /shutdown`；
`execute` / `cleanup` 会调用它并在之后恢复视频。运行真实动作前要先关闭
`video_hub_pc4` 或确认它没有推流。服务本身**不**负责开关视频或机器人控制权。

### 3. 运动中的实时几何检查

`run_staged_plan` 在**每个 arm step**前后各做一次同步 live 检查，并在动作执行
期间用一个后台 watcher 持续轮询（每次请求本身约 2.2 s）。比较门限：

| 对象 | 门限 |
|---|---|
| 桌面法向 | 2° |
| 桌面高度 | 10 mm |
| 瓶心 xy | 20 mm |

超限时设置 `live_scene` fault，执行器会取消当前 action。注意：

- 对旧的 `run_staged_plan` 这是一条**停止型**保护，不在段内重新生成轨迹；
  新的 `run_live_grasp` 把它作为每个臂段开始前的重规划输入，但一个动作段内
  仍不重算；
- 手/瓶接触阶段如果手臂进入瓶心的 hint 区域，深度点可能混入手部；新流程
  会用 hint 走完接近、下探和合手，门限仍是停止型保护。旧流程保持只跑
  `approach_closed_1` 的演示路径；
- 视频服务正在推流时，D435i 可能不能同时被这个服务打开；必须先确认。

### 4. 关节运动监测 — `MotionGuard`

`run_staged_plan --yes` 对每个 arm step：

- 用 `/joint_states` 的 position/velocity/effort（由 state bridge 从
  `LowState` 转写）和 FollowJointTrajectory 的 feedback 做实时监测；
- 默认门限：tracking error **0.20 rad / 0.30 s**、测量速度 **0.8 rad/s /
  0.30 s**、扭矩估计超过电机 effort 的 **60% / 0.30 s**；
- 1 s 收不到 live state 或 action feedback 也算 fault；
- 触发 fault 后取消 action，沿用 trajectory 节点已有的取消/释放行为（会释放
  arm_sdk 权重），然后由操作者停栈并检查。

这是**关节空间/力矩估计的兜底**，不是真正的六维力/接触传感器；轻触可能低于
门限。扭矩/跟踪阈值还没有在真机 pre-grasp 高负载下标定。`/joint_states` 的
effort 来自 `LowState.motor_state[].tau_est`。

### 5. 真机执行的门禁

- `run_staged_plan` 的 `--yes` 模式在非 `--recovery` 情况下**必须**带
  `--scene-url`，否则启动前就拒绝；
- 计划必须通过上面第 1 条的场景门禁；
- 每个 arm step 必须在 live scene 检查通过后才发送；
- 动作完成后必须重新测量和重新规划，才能继续下一段；
- `run_staged_plan` 的旧约定是：**每次只执行一个臂段**（例如
  `--through approach_closed_1`），执行完停栈、刷新姿态、重新测量、重新规划；
  下一次运行不拿这次计划中后续的段直接接着跑。这只是在操作流程上分步，
  不是执行器内部重规划，而且停栈释放会让手臂回 rest。新的
  `run_live_grasp` 用同一个 arm_sdk 会话逐段重算，见下一节。

### 6. 保持会话的在线执行器 — `run_live_grasp`

2026-12-16 新增 `src/g1_moveit/live_grasp.py`（入口
`ros2 run g1_moveit run_live_grasp`）。它只在**真机栈自己的 MoveIt 和
`g1_trajectory` 动作服务都在运行**时工作，要求 `/arm_sdk` 恰好一个发布者且
是 `g1_trajectory`。它不启动或停止臂栈；由 `tools/grasp_session.py execute`
负责用单实例脚本启动栈、做单关节自检并最终停栈。

每个动作段之前它都做：

1. 读最新的完整 `/joint_states`（身体 29 + 双手 14）；
2. 从机器人侧 live scene 服务取当前桌面平面和瓶心，更新 MoveIt 的桌子和
   瓶子碰撞体；实时状态检查按实测桌面 **+5 mm floor**；规划优先用计划自带
   的 20 mm guard，若当前状态已在该 guard 内，则依次用 10 mm fallback、5 mm
   floor 规划该段（`--live-table-margin` 不得低于 5 mm，
   `--plan-table-fallback-margin`）；
3. 在实际安全 floor（默认 5 mm）下检查当前 MoveIt 状态有效、腰部仍在计划
   测量时的姿态附近、右手仍闭合；
4. 用当前实测状态作为 `start_state` 调 `/plan_kinematic_path` 规划到下一个
   approach checkpoint（或者调 `/compute_cartesian_path` 规划开手下探段）；
5. 对规划轨迹做分段（每段 ≤0.45 rad、≤8 s），再走现有的动作限位和 guard。

接近阶段的 checkpoint 来自当前计划的段端点；下探阶段的判定不是硬比较某个
`q_g`，而是看从当前实测状态算出的**完整实时 Cartesian 路径**是否到达目标手位；
7-DoF 手臂允许在目标手位下换一个零空间解。每个动作段仍由 `MotionGuard`
和 `LiveSceneWatcher` 监视。整个接近→张手→下探→合手期间保持 arm_sdk，
不会为了换段而停栈释放；合手后由外部脚本停栈。

它**没有**做到的：

- 目标（`q_pre` / `q_g` / 抓取位置）不在运行中重新用 IK 求解；如果桌面/瓶子/
  腰明显变化，live scene 或 waist 门禁会让它中止并要求重新 prepare；
- 不做力/接触闭环，也没有抬升/搬运；合手后结束；
- 服务启动仍然需要外部 SSH/机器人工具；`execute` 只负责使用它并在结束时
  关闭；
- 目前只在离线 MoveIt 和 MuJoCo 上验证，尚未真机跑过。

## 现在还没做到的

1. **动作段内部不连续重规划**：新的 `run_live_grasp` 已能在段与段之间用实时
   状态重算下一段，但一个正在执行的动作段内部仍不重算。live 相机是安全门和
   段前规划输入，不是高帧率视觉伺服；若发现桌面或瓶子移动，当前动作取消。
2. **真正的接触力闭环**：没有六维力传感器；力矩是关节估计值，阈值偏保守但
   未标定。触发后是取消并释放，不是自动抬升/退让。
3. **手爪动作自身的监控**：张手/合手在臂段之间由 `hand_bridge` 执行，手臂段
   前会重新检查场景；手爪动作过程中没有独立的高频场景/力反馈闭环。
4. **连续相机更新**：watcher 每次请求约 2.2 s，不是高帧率视觉伺服；它是对
   几何变化的停止保护，不是视觉跟踪。
5. **真实机器人验证**：本文件的 gate/guard/watch 逻辑已通过单元测试和机器人
   相机服务的只读实测；新的 `run_live_grasp` 也只在离线 MoveIt/MuJoCo 上验证。
   还没有在这些门禁下完成真实接近/抓取。2026-12-16 14:52 第一次尝试
   `approach_closed_1` 时，MotionGuard 因 ROS 2 feedback 里的
   `JointTrajectoryPoint` 形状解析错误在第一条反馈上崩溃，轨迹在无监控下完成
   并自动释放（I-15）。解析 bug、异常即 cancel 和 finally 兜底已修，但新旧
   执行器都还需要真机复测；执行前必须先展示数字并得到确认。
6. **释放会把手臂带回 rest**：arm_sdk 释放 / 停栈后，手臂不会停在段终点，而是
   回到内部控制器/rest 位置。新的 `run_live_grasp` 因此在整个抓取过程中保持
   arm_sdk engaged，并在每个臂段前重算；它不再用“一段→停栈释放→重规划”
   来推进。最终停栈/释放仍会让手臂回 rest。

## 运行命令（快速流程；真机动作需先得到用户确认）

机器人侧先临时让出相机，再启动带已知瓶径的只读服务：

```bash
python3 tools/robot_services.py switch video_hub_pc4 off
/usr/bin/python3 /home/unitree/live_scene_server.py \
    --host 192.168.123.164 --port 8765 --known-radius 0.0332
```

控制 PC 侧：

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify
# 向用户展示新计划的数字；得到明确确认后：
./scripts/g1_grasp_session.sh execute --yes
# 若中止，或 prepare 后不再执行：
./scripts/g1_grasp_session.sh cleanup
```

`execute` 会用单实例脚本启动一次真机栈、做右肘 0.1 rad 自检、运行
`run_live_grasp`，然后停栈；`execute` / `cleanup` 都会关闭相机服务并恢复默认
视频服务。相机服务的启动不属于 `execute`（本地没有自动 SSH），需要人工或 AI
通过机器人通道启动；服务也支持 `POST /shutdown` 来释放 D435i。

**不要在机器人没有新鲜测量、没有 live 场景服务或 `/arm_sdk` 不是恰好一个
`g1_trajectory` 时执行。** 旧的 `run_staged_plan` 分段静态回放仍保留用于
历史/诊断；它不是新的抓取流程，不能拿旧计划绕过逐段重规划和用户确认。
