# 架构收口（2026-12-18）

这一阶段没有改变任何真机动作、增益、限位或安全下限。目标是把
「多个入口各自维护同一份安全事实」收敛成可测试、可追踪的共享内核，
为后续统一执行路径、世界状态和会话生命周期打基础。

## 新增：`src/g1_core`（纯 Python，无 ROS）

| 模块 | 作用 |
|---|---|
| `robot_model.py` | G1 29-DoF 电机/URDF 关节顺序、/arm_sdk 关节集合、限位、增益表、手爪关节、handover rest 姿态的唯一来源 |
| `safety_profile.py` | 版本化的安全策略对象 `SafetyProfile`：轨迹准入、分段、桌面余量、MotionGuard 阈值、场景新鲜度等。不可变，可计算内容 hash；硬下限（例如实时桌面余量 ≥ 5 mm）写在代码里，profile 只能更严格 |
| `artifacts.py` | 制品 schema、canonical JSON hash、`artifact_id`、原子写入，以及计划和场景的结构校验 |
| `runlog.py` | 每次运行一个目录：`run.json` 清单 + 追加式 `events.jsonl` 事件流 + 制品副本 |

现有的 `g1_moveit`、`g1_teleop`、`g1_agent` 都从 `g1_core` 读取同一份
模型和策略；它们的 `package.xml` 已声明 `g1_core` 依赖。原来的常量名在
原模块中继续存在（作为引用别名），因此已有调用方和测试不需要改名。

## 制品格式

新生成的计划会带：

```json
{
  "schema_version": 1,
  "kind": "staged_plan",
  "producer": "tools/moveit_plan_staged.py",
  "safety_profile": {"name": "real_default", "schema_version": 1, "sha256": "..."},
  "provenance": {"code": {"commit": "...", "dirty": true}},
  "artifact_id": "<canonical JSON 的 sha256，不含 artifact_id 本身>"
}
```

`artifact_id` 覆盖计划内嵌的场景、`start_state`、目标、分段和策略描述。
计划生成后任何改动都会让 id 不匹配。

`g1_moveit.staged_executor.load_plan()`、`run_live_grasp` 和
`g1_agent` 的计划读取都会做：

* 结构校验（joint 数量、分段点、时间戳、hand action 引用、start_state 长度）；
* `artifact_id` 校验（有则必须匹配）；
* 安全策略 hash 校验（计划带 `safety_profile` 时必须与当前
  `DEFAULT_SAFETY_PROFILE` 一致，否则必须重新生成计划）。

没有 `schema_version`/`artifact_id` 的旧计划仍然可读，但
`tools/ai_preflight.py` 会给出需要重新生成的警告。

## 运行记录

`tools/grasp_session.py execute` 现在会在 `log/runs/<run_id>/` 下建立一次
执行的记录：清单包含计划/场景 artifact id 与安全策略 hash，保存计划、场景
和 preview 的副本，并记录 `execute_authorized`、`stack_started`、
`selfcheck_passed`、`grasp_complete` / `execute_failed` 等事件。
记录失败只打印警告，不阻止安全收尾；它不是控制通道。

## 第二阶段（2026-12-18）

* `plan_validation.py` 现在是纯逻辑的轨迹校验入口：关节集合、限位、时间、
  起始位姿偏差、峰值速度、分段 excursion 都在这里。`execute_plan` 保留
  `PlanRejected`/`validate_plan` 的兼容导出，静态和在线 runner 直接引用
  纯模块。
* `arm_messages.py` 收拢 JointTrajectory 构造、反馈解析和点位读取；
  `plan_io.py` 收拢计划默认路径与加载。`live_grasp` 不再为了读一个计划
  而导入 `staged_executor`。
* `motion_monitor.py` 收拢动作开始后的监护循环：状态/反馈送入
  `MotionGuard`、反馈形状异常直接转成 `feedback` 故障（I-15）、
  LiveSceneWatcher 故障、可选的连续桌面间隙检查以及超时判定。静态和
  在线执行器现在使用同一段监护代码；取消和服务端收尾仍由各自 runner
  负责。
* `g1_core.session` 提供 `/arm_sdk` 命令所有权的显式状态和合法转换表；
  `ArmSdkCommander` 的所有状态变化都经过 `ensure_transition`，例如
  `idle -> running` 或 `running -> engaging` 会直接拒绝。

## 第三阶段（2026-12-18）：机器人侧服务版本握手

* `tools/live_scene_server.py` 的 `/health` 和 `/scene` 现在返回
  `protocol_version`、`service_version`、启动时间和 `code`（自身与
  `measure_scene.py` 的 SHA-256）。
* `g1_core.deployment` 集中定义服务名、协议版本（当前为 2）和本地源码
  hash；控制端可对 `/health` 或测量响应执行统一校验。
* `runtime_guard.fetch_live_scene` 对带协议信息的响应强制检查协议版本；
  `grasp_session` 的 `prepare/execute` 和 `plan_return` 额外比较机器人侧
  与工作区的两个源文件 hash，不一致时拒绝继续。
* 旧版没有 `protocol_version` 的服务仍然可用，但会打印重新部署告警，
  便于分两步更新而不打断现有流程。

## 第四阶段（2026-12-18）：Agent 世界模型与审批绑定

* `g1_core.world` 现在定义 `Observation`、`WorldSnapshot` 和只读的
  `WorldProvider` 协议；`g1_agent.world.state.WorldStore` 只是夹具适配器，
  继续以 `live=false` 返回同一份快照结构。
* `g1_core.approval` 新增 `ApprovalToken`：绑定工具名、参数 canonical
  hash、计划 `artifact_id`、签发/过期时间和一次性 nonce。参数、artifact
  或工具改动，或 token 过期/重放都会失败。
* `AgentRuntime` 通过 `SafetyGate.check_call` 执行工具；motion/emergency
  工具除了原有 allowlist 和 `approved_tools`，还必须从
  `ToolContext.metadata["approval"]` 提供匹配 token，并给出
  `metadata["plan_artifact_id"]`。当前仍没有注册任何动作工具，Agent
  维持只读。
* `g1_agent approve` 是操作者侧的签发入口：它读取带 `artifact_id` 的
  计划、工具名、精确参数 JSON 和 TTL，输出一次性 token；`g1_agent ask`
  从 `G1_AGENT_APPROVAL` 与 `G1_AGENT_PLAN_ARTIFACT_ID` 读取它们。动作
  技能仍由 allowlist 单独控制。

## 第五阶段（2026-12-18）：runner 会话生命周期

* `g1_core.session.MotionSession` 显式记录一次 runner 会话：启动请求、
  栈/发布者验证、执行、成功、失败保持和停止。`RunPhase` 的合法迁移
  由代码检查。
* `tools/grasp_session.py execute` 不再用几个互相独立的布尔变量决定收尾；
  它使用该会话的 `stop_decision`：
  - 成功：停止栈；
  - 失败且已经验证接管：默认保留 engaged 栈（I-22/I-23 的规则）；
  - 失败在启动/接管验证前：清理未成功的栈；
  - 显式 `--stop-stack-on-failure`：才允许失败后停栈。
* 手爪动作仍未纳入同一个 session 对象，这一步继续留在后续工作里。

## 第六阶段（2026-12-18）：可验证的机器人服务部署包

* 新增 `tools/robot_service_bundle.py`，把 `live_scene_server.py`、
  `measure_scene.py` 和 `manifest.json` 打成一个 tar.gz；manifest 记录
  协议版本和每个文件的 SHA-256。
* 打包是确定性的（固定 tar/gzip 元数据），`verify` 会检查包完整性、
  协议版本，并可通过 `--workspace-root` 对比当前工作区源码。

```bash
python3 tools/robot_service_bundle.py build --out log/robot_service_bundle.tar.gz
python3 tools/robot_service_bundle.py verify \
    --bundle log/robot_service_bundle.tar.gz --workspace-root .
```

本阶段只生成/校验包，没有执行 scp、修改机器人文件或重启机器人服务。

## 第七阶段（2026-12-18）：在线 runner 的每个手/臂动作进入会话状态机

* `g1_core.session.MotionSession` 新增 attached 会话和动作账本：
  - `attach_requested()` / `attach_verified()` 用于接入外层 runner 已经启动并
    验证过的栈；attached 会话永远不会给出“停止栈”的决定；
  - `action()` 要求会话已进入 `EXECUTING` 且栈已验证运行，同一时间只能有一个
    动作；
  - 每个 `ActionRecord` 记录 kind（`arm`/`hand`）、label、状态、失败原因和
    起止时间；任一动作失败会把会话置为 `HOLDING`，后续动作在发起前即被拒绝。
* `src/g1_moveit/live_grasp.py` 的在线 runner 现在为每条臂段和右手 open/close
  使用同一个 attached `MotionSession`：
  - arm segment 经过 `execute_segment()` 包装；
  - hand action 经过 `grip()` 包装；
  - 运行结束时打印动作账本，并可用 `--session-report` 写出 JSON。
* `tools/grasp_session.py execute` 仍拥有外层栈生命周期，它把
  `live_session.json` 写进本次 `log/runs/<run_id>/` 并记录
  `live_session_recorded` 事件。内外层不跨进程共享 Python 对象，但共用同一套
  状态机和动作契约；手爪动作不再绕过会话检查。

## 第八阶段（2026-12-18）：Agent 的只读 live 世界 provider

* 新增 `g1_agent.world.live.LiveWorldProvider`：
  - 一次短时只读订阅 `/lowstate`、`/dex3/left/state`、`/dex3/right/state`；
  - 可选通过现有 `live_scene_server` 的 `/scene` 取实时桌面/瓶子，复用
    `g1_core.deployment` 的协议和源码 hash 校验；
  - 每个 observation 都带来源、时间、年龄、`live`/`stale` 和错误；缺失或超时
    不会被伪装成实时数据，`WorldSnapshot.live` 只有在全部 observation 都为 live
    时才为真。
* `AgentConfig` / `agent.yaml` 新增 `world.source`（默认 `fixture`，可选
  `live`）和 `world.live.*` 配置；`build_world_store()` 只在显式选择 live 时
  使用新 provider。
* `get_world_state` 的说明不再写死 `live=false`，而是要求调用方读取每个
  observation 的 `live`/`stale` 和 snapshot `mode`。
* 这次只完成离线实现和注入式测试；没有在真机上启用 live 模式，没有启动机器人侧
  服务，也没有注册任何运动工具。Agent 仍保持只读。

剩余：

1. 为部署包增加实际的远端交付和服务单元（需要用户确认后再修改机器人）；
   目前只完成仓库侧打包与校验，未修改机器人上的文件或重启服务。
2. 让 Agent CLI/人工确认流程完整生成和交付 `ApprovalToken`，并在确有动作技能
   时接入实时世界和审批。
3. 增加 fake ROS 适配器的端到端时序测试（覆盖取消、目标被拒、反馈异常、
   超时和服务启动失败），而不只是纯函数测试。

## 验证命令

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q
source /opt/ros/humble/setup.bash
colcon build --packages-select g1_core g1_moveit g1_agent g1_teleop
```

本阶段没有启动真机栈、没有发送任何 `/arm_sdk` 或手爪命令，也没有修改
`kp/kd`、关节限位、行程上限或交接策略。
