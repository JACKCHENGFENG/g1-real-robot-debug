# 执行期实时安全层（2026-12-16）

硬规则 10 要求：真机执行不能直接回放固定的离线场景轨迹。本文记录这次补充的
执行期安全层、实际验证过的部分，以及还**没有**做到的部分。它不能替代
[AGENTS.md](../AGENTS.md) 和 [docs/incidents.md](incidents.md)。

> **2026-12-24 14:30 状态**：当前抓取标准与命令见 [fast-grasp.md](fast-grasp.md)
> 与 [AGENTS.md](../AGENTS.md)（I-66：0° 竖直手掌 + 8.5 cm + 拇指延后 1.0 s）。
> 本文描述的执行期安全层（live scene 门禁、有界目标修正、LiveSceneWatcher、
> MotionGuard、失败自动回位、温度/手电机 watchdog）在 2026-12-23/24 的真机
> 运行中全部生效；12-24 两次完整抓取 `EXECUTE_OK`。更早的 I-28/I-29 等历史
> 修复见 [status-log.md](status-log.md) 与 [incidents.md](incidents.md)。
> 热阈值：官方保护 casing **85°C** / winding **120°C**（保护停机值，不是工作点）；
> `arm_health`/`failure_recovery` 硬停 casing 85 / winding **115**、警告 70/85；
> `execute` 默认 per-channel 软停 casing **78** / winding **95**、警告 70/85
> （legacy 单阈值模式 80/65）。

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
- 服务启动仍然需要外部 SSH/机器人通道（任何 AI 可用 `./scripts/robot_ssh.sh`，
  见 [docs/robot-ssh.md](robot-ssh.md)）；`execute` 只负责使用它并在结束时关闭；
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

### 7. 接近 guard 回退、臂健康 watchdog 与失败自动回 rest（2026-12-18 晚离线验证；2026-12-19 首次真机复测 I-28）

这三项是 I-26 的直接修复，见 [docs/incidents.md](incidents.md) I-27。

- **接近 guard 阶梯**（`runtime_guard.approach_guard_candidates` +
  `live_grasp._plan_approach_segment`）：计划自带的 200 mm 抬高桌 guard
  是首选；若当前状态或某个固定 checkpoint/路径在 200 mm 下无效，依次回退
  到 180 mm、150 mm（**150 mm 是写死的下限**，CLI/函数都会拒绝更低值）。
  每个 guard 下先尝试当前 checkpoint、再尝试 `q_pre`；目标状态必须先过
  `/check_state_validity`；无效/规划失败就跳过，全部失败才中止。目的不是
  放宽物理安全余量：实时桌面 5 mm floor、连续 clearance 10 mm、下探
  20/10/5 mm guard 和瓶子碰撞体都不变；只解决固定 checkpoint 贴在 200 mm
  可行域边缘时，7.7 mrad 腰部漂移就让整条任务失败的问题。
- **臂健康 watchdog**（`src/g1_moveit/arm_health.py`）：
  `run_live_grasp` 订阅 `/lowstate`（KEEP_LAST/depth 10/RELIABLE，与
  `save_pose.py` 相同），检查双臂 15–28 电机：
  - 任一电机 `mode!=1`、`motorstate!=0`、温度（两传感器取大）≥**85°C**
    立即 fault；≥**70°C** 警告；`execute` 默认更早的软停 **80°C** /
    警告 **65°C**（官方 G1 casing 上限 85°C、winding 120°C；本系统取
    两路最大值，85°C 对 winding 仍保守）；
  - 右臂离开 handover rest（>0.10 rad）后，无进展（没有完成任何动作段/手
    动作）≥**60 s** 或绝对非 rest ≥**180 s** 立即 fault；
  - `/lowstate` 超过 1 s 没有新样本 fault；
  - 规划/服务调用带 hold deadline，非 rest 位不会无限等待。
  fault 触发后取消当前 action，退出 `run_live_grasp`，再由外层做失败收尾。
  阈值在 `validate_thresholds` 里硬限制（stop 不能 >85°C、hold/absolute
  不能 >180 s、rest 容差不能 >0.10 rad；`execute` 软停不能 >80°C）；
  `--arm-*` 参数不能放宽这些上限。
- **失败自动回 rest / 停栈**（`tools/failure_recovery.py` +
  `tools/grasp_session.py`）：
  - `execute` 启动栈前先跑只读 `tools/arm_health.py`；不健康/无 `/lowstate`
    或右臂不在 handover rest（>0.10 rad）直接拒绝，不切换
    `g1_arm_example`、不启栈（I-23 非 rest fresh 交接风险）；
  - 失败后自动：健康且已 rest → 停栈；健康但非 rest → 同栈
    `return_right_arm.sh`，按实测偏差 ≤0.10 rad 确认回 rest 后才停栈；
    任一臂 mode=0 / motorstate≠0 / ≥85°C / 无低状态 → **不发回位命令**，
    停栈并输出 **POWER OFF NOW**；回位失败且仍非 rest → 保持 engaged 栈、
    报 `left_engaged`，不盲目停栈；
  - 只有 `--no-auto-return` 才回到旧的“失败保留栈”行为；手工用
    `./scripts/recover_after_failure.sh [--dry-run]`；
  - `ai_preflight` 现在也报告臂健康，并在无栈 + 右臂非 rest / 任一臂
    mode=0 / 过温 / motorstate≠0 时报 BLOCKER。
- **2026-12-19 首次真机复测（I-28）**：guard 回退、健康/rest 门禁、单实例
  栈和右肘 0.1 rad 自检通过；200 mm 下 cp2 无效被跳过、q_pre 当前状态
  无效时切到 180 mm。但：
  - 开手下探 `compute_cartesian_path` 只到 **91.43%**（10 mm preferred
    guard，live scene 桌面法向漂移 1.76°、瓶心 dxy 16.3 mm），没有执行
    下探/合手。离线 MoveIt 已精确复现：开手要撞的是 **live 瓶碰撞体**；
    tilt 1.76° 与瓶心偏 16.2 mm 同时出现才触发（单独一项均 100%），
    guard 5/10/20 mm 结果相同。**test target（plan）与 live 碰撞场景不一致**
    是直接原因。
  - `failure_recovery` 的自动 `return_right_arm.sh` 在 `q_pre` 被手臂挡住
    相机时收到 live scene **HTTP 400**（服务日志 `Mean of empty slice`）而
    失败。
  - 肩 pitch `j22` 从 37°C 升到接近末段 55–60°C，失败回收时 68°C；
    停栈后手臂仍使能保持 `q_pre`，继续升到 **86°C**，直到用户断电重启。
    （当时阈值）`55°C` warn 未中止任务，`65°C` stop 在失败后才触发；
    **停栈不等于断电**。I-38 后已改为硬停 85 / 警告 70、execute 软停 80 / 警告 65。
- **2026-12-19 离线修复（I-29，未真机复验）**：
  - **遮挡回位回退**：`plan_return.py` 在 live scene 健康检查/`/scene` 失败
    （含 HTTP 400/遮挡）时回退到缓存 `bottle_scene.json`（默认 max age
    1800 s；缺失/过期/几何异常 fail closed；`--require-live-scene` 禁用）；
    仍用同一 20 mm 抬高/over-approximate 桌 guard 和 OMPL/分段/起始检查。
    缓存不是新测量，窗口内真移动仍可能让回位障碍偏旧。
  - **下探漂移门禁 / 可选目标修正**：默认（不修正）要求 live vs plan
    瓶心 ≤12 mm、桌面倾角 ≤1.25°，否则在 Cartesian 前中止（I-28 的
    16.2 mm/1.76° 会被拦下）；可选 `--live-target-correction` 按 live−plan
    瓶心 xy 和 live 桌面高度修正目标（≤20 mm xy / 30 mm z / 2°，超限
    fail closed）。离线复现中 V1/V2/V3/V4 均从 91.43% 变 100%，但**目标
    修正依赖 live 场景准确**；I-28 的漂移是真实身体/桌面位移还是 RGB-D
    遮挡尚未判定，默认严格门禁更保守。
  - **接近 piece 复用**：同一接近计划切出的剩余 ≤0.45 rad pieces 默认在
    每片刷新 live scene/重施 guard/复检状态与起点偏差（≤50 mrad）后顺序
    执行，偏差或状态不符则从实测重规划；`--replan-every-approach-piece`
    恢复旧的逐片重规划。原因是 I-28 接近用了 7 次 OMPL 重规划（约 51 s
    墙钟），肩 pitch 张手前就到 55–60°C；复用减少高负载保持。每片仍受
    ≤0.45 rad / ≤8 s、MotionGuard、LiveSceneWatcher、连续 10 mm 桌面
    clearance guard 约束。
  - **诊断**：`run_live_grasp` 写 `*.predescent.json` / `*.descent_failure.json`
    （arm q、waist、raw live scene、metrics、目标/修正、health），并打印
    live `axis_source`、approach 耗时/health。
- **限制**：截至 2026-12-24 14:30，`0°/8.5 cm/拇指延后 1.0 s` 的完整链路已
  连续两次真机成功（14:20 / 14:28，`EXECUTE_OK`，只抓不抬升；I-66）；
  2026-12-19 的 I-28/I-29 失败与离线修复保留为历史。`failure_recovery` 的
  自动回位仍依赖 `return_right_arm.sh` 能在 20 mm guard 下规划、且缓存场景
  在窗口内可用；若当前状态已碰撞/回位不可行/缓存不可用，会失败并交给操作者。
  默认下探门禁在漂移超限时安全中止但抓不到；目标修正需要接受 live 场景可信
  假设。`arm_health` 无数据按不健康处理；它不能阻止低层在断电重启前自行重新
  使能，所以“不健康 → 停栈 + 断电”仍是必须由人立刻执行的最后一步。
  `execute --return-after-close` 已改为先开手释放、再同栈回 rest（不携带物体）。
- **2026-12-19 11:12 真机验证（I-30）**：用 11:06 的 18 cm 计划按默认严格
  门禁执行一次。启动/自检/cp1/cp2 第 1 片成功；复用 cp2 第 2 片前刷新
  live scene 时瓶心偏 **37.7 mm > 20 mm**，`run_live_grasp` 立即安全中止
  （未张手/未下探/未接触瓶）；**自动 `return_right_arm.sh` 在同一 engaged
  栈内真机成功**（18.85 s，回 rest 17.7 mrad，手闭合；live scene 可用，
  未触发缓存 fallback），栈停、最高 49°C、无过温。接近期间 live
  `axis_source=body_known_radius`（orange_cap 未检出），瓶心测量
  startup 12.6 mm → cp1/cp2 11.5 mm → cp2 第 1 片后 **37.7 mm**，回位时
  39.8 mm；**手臂入镜后 body fit 明显被污染**，说明 I-28 的漂移很可能是
  测量误差而非真实位移。**下一步应修 live 瓶测量稳健性（orange_cap/遮挡），
  在此之前不要启用 `--live-target-correction`；缓存 fallback 与下探门禁
  本次未触发/未验证。** 成功后停栈的非 rest/过热收尾仍未解决。
- **2026-12-19 11:24 live 测量修复（I-31，仅只读相机/离线，未真机复验）**：
  `--scene-frames` 默认 2 是 I-30 中 orange_cap 未检出、退化为
  `body_known_radius` 的根因（same rest pose：frames=5 → orange_cap、
  瓶心约 (0.3328,-0.0036)、cap 高 0.181 m；frames=2 → body fit、cap 高
  0.272 m 假值）。现默认 **5**；`validate_live_scene` 在 plan 用 orange_cap
  时拒绝 body-fit 锚点，并校验 cap 高度差 ≤30 mm（旧响应的 `axis_source`
  缺失仍兼容）。另外 11:19 场景 table x_min 几乎等于瓶心 x，导致
  MuJoCo 回放中瓶从 guard 桌沿掉落 ~30 s（-4.29e6 mm）而 prepare 仍
  exit 0；现 `moveit_plan_staged.py` 将 guard `x_min` 取
  `min(table.x_min, 瓶心x - 瓶半径 - 20 mm)`（保守覆盖瓶足印），
  `mujoco_play_staged.py` 对 final rise 不在 [-20,200] mm 或 tilt >45°
  返回 exit 2。11:23 新 prepare 回放正常（lift 76.6 mm、tilt 23.1°、
  仅手指×瓶接触 ≤0.8 mm）。**当前瓶子紧靠桌前沿**，建议先向桌内挪
  ≥10 cm 再 prepare；未真机验证 frames=5 在手臂入镜时的效果。详见 I-31。
- **2026-12-19 11:30 启动阶段中止（I-33）**：重定位后按默认严格门禁执行；
  自检通过，live 启动显示 `orange_cap`、table 0.1 mm/0.16°、bottle dxy
  1.3 mm；但 `run_live_grasp` 在接近前报
  `arm health guard (startup): stale: no /lowstate for 1.22 s (limit 1 s)`，
  `actions=[]`，未张手/未下探/未碰瓶。根因是 frames=5 的阻塞 HTTP 抓取
  （~1.2 s）饿死了单线程节点的 `/lowstate` 回调，随后粘性 stale 触发。
  已修：`refresh_scene` 阻塞后调用 `_refresh_arm_health_after_blocking`
  spin 等新鲜 `/lowstate`（超时 `max(2 s, 2×lowstate_timeout)`）；
  全仓 **616 passed**，已重建；11:33 重新 prepare 完成，等待确认重试。
  失败回收确认右臂已在 rest，未发回位；目标修正仍不可信；成功后收尾
  仍未解决。详见 I-33。

## 运行命令（快速流程；真机动作需先得到用户确认）

机器人侧先临时让出相机，再启动带已知瓶径的只读服务：

```bash
python3 tools/robot_services.py switch video_hub_pc4 off
/usr/bin/python3 /home/unitree/live_scene_server.py \
    --host 192.168.123.164 --port 8765 --known-radius 0.0332
```

控制 PC 侧：

```bash
# 当前标准（0°/8.5 cm/拇指延后 1.0 s；瓶位需 x≲0.39 m，I-66）：
./scripts/g1_grasp_session.sh prepare --sim-verify --forward-approach \
  --side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0.0 \
  --grasp-height-above-table 0.085 --approach-down-deg 0 --close-thumb-delay 1.0
# 向用户展示新计划的数字；得到明确确认后：
./scripts/g1_grasp_session.sh execute --yes \
  --forward-stage-checkpoints --scene-timeout 10 --close-thumb-delay 1.0 \
  --gravity-waist --live-target-correction --live-table-angle-tol-deg 4.0 \
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 --return-attempts 2 \
  --return-after-close --post-run-hold-s 5
# 若中止，或 prepare 后不再执行：
./scripts/g1_grasp_session.sh cleanup
```

`prepare --close-thumb-delay` 会传给 `--sim-verify` 并记录在 preview；execute
省略 `--close-thumb-delay` 时继承 preview 值（显式不同值会告警）。相机让出后
等 3–5 s 再启动 live scene 服务；重启后 `g1_arm_example` 会回到 on，需先
`python3 tools/robot_services.py switch g1_arm_example off`。

`execute` 会用单实例脚本启动一次真机栈、做右肘 0.1 rad 自检、运行
`run_live_grasp`，然后停栈；启动前会做臂健康门禁，失败时自动回 handover rest
并在确认 rest 后停栈（不健康则停栈 + POWER OFF 提示）。`execute` /
`cleanup` 都会关闭相机服务并恢复默认视频服务。相机服务的启动不属于
`execute`（本地没有自动 SSH），需要人工或 AI 通过机器人通道启动；任何 AI 可用
`./scripts/robot_ssh.sh`（见 [docs/robot-ssh.md](robot-ssh.md)）。服务也支持
`POST /shutdown` 来释放 D435i。

**不要在机器人没有新鲜测量、没有 live 场景服务或 `/arm_sdk` 不是恰好一个
`g1_trajectory` 时执行。** 旧的 `run_staged_plan` 分段静态回放仍保留用于
历史/诊断；它不是新的抓取流程，不能拿旧计划绕过逐段重规划和用户确认。
