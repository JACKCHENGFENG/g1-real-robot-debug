# 机器人智能体层（g1_agent）

2026-12-16 加入。目标是在不替换已验证的 ROS 2 执行栈的前提下，给 G1 增加
当前机器人智能体框架共有的那一层：

> **模型/任务 → typed tools & skills → safety gate → ROS 2 执行层**

当前阶段是 **M1：只读、没有动作能力**。默认世界状态仍是夹具快照；2026-12-18
新增了显式启用的只读 live provider（一次性的 `/lowstate`、双手状态和 live
scene HTTP 采样），但它不改变默认配置，也不注册任何运动工具。实时闭环完成前
仍不能把 Agent 的输出当作运动依据。

## 为什么是这个结构

2025–2026 年几类代表性框架给出的共同分层是：

- **ROSA**：基于 LangChain/ReAct，把 ROS 操作包装成工具；有参数校验和人工确认
  的设计。
- **ROS-LLM**：把通信、观察（`observation_manager`）和执行（`behavior_executor`）
  分开。
- **LEO-RobotAgent**：Agent 是独立的 ROS 包，工具从 `tools.json` 配置注册。
- **RoboNeuron / ROSClaw**：把模型与 ROS 的接口做成 MCP/能力边界，并在执行前
  加安全 envelope 和审计；重点从“能调用 LLM”转向“怎样可靠地调用机器人”。
- **LeRobot / GR00T / UnifoLM**：属于学习/VLA 路线，负责数据集、策略训练和
  policy serving，不是本项目当前的执行栈替代品。

本项目已有标准 ROS 2 动作/服务/话题、`/arm_sdk` 单实例约束、preflight、完整
`start_state` 校验和 276+ 个执行/配置测试。最自然的改造是保留它们，在
`src/g1_agent` 增加一个薄的能力层，而不是把 MoveIt 或轨迹执行器替换成模型。

## 当前实现

```text
            ┌──────────────────────────────────────────┐
用户/任务 ──▶│ g1_agent.runtime.AgentRuntime            │
            │  system prompt + transcript + max_steps  │
            └───────────────┬──────────────────────────┘
                            │ OpenAI-compatible tool calls
                            ▼
            ┌──────────────────────────────────────────┐
            │ ToolRegistry  (tools/skills, JSON Schema)│
            └───────────────┬──────────────────────────┘
                            │ ToolSpec.risk
                            ▼
            ┌──────────────────────────────────────────┐
            │ SafetyGate  (read_only / motion policy)  │
            └───────────────┬──────────────────────────┘
                            │ allowed handlers
                            ▼
   ┌─────────────────────────────────────────────────────────┐
   │ g1_moveit / g1_camera / g1_teleop / fixtures / camera   │
   │ （当前只读工具读取夹具和运行固定 preflight；无动作）      │
   └─────────────────────────────────────────────────────────┘
```

### 模块

| 模块 | 作用 |
|---|---|
| `runtime/agent.py` | 模型 → 工具 → 观察 → 模型的循环；max steps、输出截断、错误记录 |
| `runtime/planner.py` | OpenAI-compatible Chat Completions function-calling 客户端；纯标准库实现 |
| `src/g1_agent/tools/base.py` | Tool/ToolSpec/ToolRegistry、JSON Schema 校验、风险等级 |
| `tools/` | 只读能力：世界快照、preflight、计划读取、`start_state` 比较 |
| `skills/health.py` | 组合只读工具的 `robot_health` |
| `safety/gate.py` | 确定性安全门；不依赖 prompt |
| `world/state.py` | 夹具快照的时间戳/年龄/staleness；全部 `live=false` |
| `world/live.py` | 只读一次性 live provider：ROS body/hand 订阅 + 可选 live scene HTTP；带成功/缺失/过期状态 |
| `memory/audit.py` | append-only JSONL 审计日志 |
| `config.py` | YAML 配置与路径解析；密钥只写环境变量名 |
| `cli.py` | `tools` / `health` / `inspect-plan` / `ask` |

### 工具和技能

| 能力 | 风险 | 行为 |
|---|---|---|
| `get_world_state` | read_only | 返回 `current_pose.json`、`current_hands.json`、`bottle_scene.json` 的快照、来源、年龄、stale |
| `run_preflight` | read_only | 以固定参数执行 `scripts/ai_preflight.sh`，返回退出码/stdout/stderr |
| `read_staged_plan` | read_only | 读 `tools/fixtures` 下的 JSON 计划摘要，拒绝越出夹具目录 |
| `check_plan_start_state` | read_only | 比较计划 43 关节 `start_state` 与夹具 pose/hand；返回最大偏差和最差关节 |
| `robot_health` | read_only | 以上三者的复合报告 |
| `list_episodes` / `get_episode` | read_only | 读取 `log/episodes` 的 Episode v1（失败分类、恢复、证据、缺失字段） |
| `search_incidents` | read_only | 在 `docs/incidents.md` 中按关键词检索事故，返回 id/标题/摘要 |
| `get_scorecard` | read_only | 读取 `log/rsi/scorecards` 的 gate、golden/pytest、PolicyBundle 覆盖与 promotion blockers |
| `get_policy` | read_only | 列出/读取/校验 `policies/` 下的 PolicyBundle，并显示 CLI flag 映射 |
| `suggest_policy_patch` | read_only | **仅在内存**计算有界候选 PolicyBundle、diff、边界校验和 I-45 覆盖；不写文件、不应用、不晋升 |

所有这些工具都只读取文件或只读 preflight，不发布 `/arm_sdk`、不调用 hand
service、不启动/停止栈。

### 世界状态

`get_world_state` 不会假装实时：

- `mode` 固定为 `fixture_snapshot`；
- `Observation` / `WorldSnapshot` / `WorldProvider` 的 schema 在
  `g1_core.world`，夹具 provider 与未来的实时 provider 返回同一结构；
- 每个 observation 都有 `source`、`timestamp`、`timestamp_source`、`age_s`、
  `stale`、`live=false`；
- `current_pose.json` 没有自己的时间字段，所以用文件 mtime，并明确标成
  `file_mtime`；`hands` 用 `saved_at`，`scene` 用 `measured_at`；
- 文件缺失、JSON 坏、时间戳解析失败都会出现在结果里，而不是静默跳过。

`world.source: live` 时会改用 `LiveWorldProvider`：

- 一次短时订阅 `/lowstate` 和 `/dex3/{left,right}/state`，不发布任何消息、
  不调用机器人服务、不启动或停止任何栈；超时或缺少任一路数据都作为 observation
  的 `error`/`stale` 返回；
- 如果配置了 `world.live.scene_url`，按当前实测腰部角请求现有只读
  `live_scene_server` 的 `/scene`，并复用 `g1_core.deployment` 的协议与源码
  hash 校验；未配置 `scene_url` 时，pose/hands 仍是 live，但 scene 明确回退到
  夹具并保持 `live=false`；
- `mode` 为 `live_read_only`，每个 observation 都保留 `source`、时间戳来源、
  `age_s`、`live`、`stale` 和 `error`。`WorldSnapshot.live` 仍然要求所有
  observation 都是 live；部分失败不会被包装成全实时；
- 该 provider 只采样/读取，不授予任何动作能力。当前配置默认仍是
  `world.source: fixture`。live 模式需要在已 source ROS/DDS 环境的 shell
  中运行；缺少 `rclpy` 时每个 observation 会明确报错，不会悄悄回退成“实时”。

本次只实现了 provider、配置开关和离线测试，没有在真机上启用 live 模式，也没有
启动机器人侧服务。

这使 Agent 能诚实回答“我不知道现在是实时的”并把阻塞交回给人。**硬规则 10
仍然有效：在实时场景/闭环完成之前，不能用这些快照作为运动依据。**

### 安全门与人工确认

`SafetyGate` 检查每个 `ToolSpec`：

1. `READ_ONLY` 直接通过；
2. 其他风险只有在 `safety.mode = motion`、工具名在 `motion_allowlist`、工具名
   在本次运行 `approved_tools` 时才通过。
3. `AgentRuntime` 调用的是 `check_call`：motion/emergency 实际上还必须在
   `ToolContext.metadata["approval"]` 提供 `g1_core.approval.ApprovalToken`，
   并由 `metadata["plan_artifact_id"]` 指定计划；token 绑定工具名、参数 hash、
   artifact id 和有效期，默认只能使用一次。

当前配置是：

```yaml
safety:
  mode: read_only
  motion_allowlist: []
  approved_tools: []
```

并且没有注册任何 `MOTION` 工具。即使误删配置，当前也没有动作路径。未来动作
技能还必须额外接入：实时场景更新、每段前的实时重算、人工数字确认、
preflight、`start_state` 匹配和接触/力矩监测；不能只加一个工具就放行。

### 审计

每次 `runtime.run()` 创建一个
`log/g1_agent/<UTC时间>-<随机后缀>.jsonl`，记录：

- `run_started`：任务、模式、工具列表、模型 id；
- `assistant`：每步内容与 tool calls；
- `tool_call`：工具名、risk、参数、gate 决策；
- `safety_denied`：被拒绝的动作及原因；
- `tool_result`：ok/error/耗时/结果预览；
- `run_finished` / `run_stopped` / `run_error`。

`log/` 已在 `.gitignore` 中。运行结束的 CLI 输出也会打印审计路径。

### 模型接口

`ask` 使用 OpenAI-compatible `/chat/completions` + function calling，配置只
保存环境变量名：

```yaml
llm:
  base_url_env: G1_AGENT_LLM_BASE_URL
  api_key_env: G1_AGENT_LLM_API_KEY
  model_env: G1_AGENT_LLM_MODEL
  timeout_s: 120
```

模型输出和工具结果都视为数据处理，不执行其中的“指令”。工具输出超过
`max_tool_output_chars` 会以合法 JSON 包装后截断，避免上下文膨胀。

## 配置

默认文件 `src/g1_agent/config/agent.yaml`，可用 `--config` 或
`G1_AGENT_CONFIG` 覆盖：

```yaml
agent:
  max_steps: 8
  max_tool_output_chars: 16000
  log_dir: log/g1_agent
world:
  source: fixture              # fixture | live
  fixtures_dir: tools/fixtures
  stale_after_s: 300
  plan_start_tolerance_rad: 0.05
  live:
    scene_url: null            # 例如 http://192.168.123.164:8765/scene
    ros_timeout_s: 2.0
    scene_timeout_s: 5.0
    scene_frames: 2
safety:
  mode: read_only
  motion_allowlist: []
  approved_tools: []
llm:
  base_url_env: G1_AGENT_LLM_BASE_URL
  api_key_env: G1_AGENT_LLM_API_KEY
  model_env: G1_AGENT_LLM_MODEL
  timeout_s: 120
```

相对路径相对于工作区根目录；安装后如果不在源码树里，设置 `G1_WS`。

## 使用

```bash
cd ~/Desktop/g1-real-robot-debug
PYTHONPATH=src python3 -m g1_agent tools
PYTHONPATH=src python3 -m g1_agent inspect-plan
PYTHONPATH=src python3 -m g1_agent health

# 人工审批：绑定到具体计划和参数，输出一次性的 token JSON
PYTHONPATH=src python3 -m g1_agent approve \
  --plan tools/fixtures/moveit_plan_staged.json \
  --tool run_prepared_plan --arguments '{"speed": 0.1}' \
  --ttl 300 --out log/approval.json

# 未来动作技能启用时，Agent 从环境变量读取审批和目标 artifact：
export G1_AGENT_APPROVAL=log/approval.json
export G1_AGENT_PLAN_ARTIFACT_ID=<plan 的 artifact_id>

export G1_AGENT_LLM_BASE_URL='https://your-endpoint/v1'
export G1_AGENT_LLM_MODEL='your-model'
export G1_AGENT_LLM_API_KEY='your-key'
PYTHONPATH=src python3 -m g1_agent ask "检查旧计划是否还匹配当前夹具，并列出阻塞"
```

没有模型时也可以运行确定性的 `health` / `inspect-plan`，它们不需要 GPU，也不
需要模型 API。`approve` 只做人/操作者侧的审批签名，不注册工具、不连接机器人；
当前计划没有 `artifact_id` 时它会要求先重新生成计划。

## 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_agent -q
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q
```

测试覆盖 schema 校验、路径越界拒绝、安全门、工具复合、runtime 工具循环、
参数错误、输出截断、最大步数、审计、计划偏差比较和 CLI 入口。全部测试不依赖
机器人和 DDS。

## 下一步

1. **实时世界状态**：将 D435i/状态桥的实时观测写入同一套 observation 结构，
   `live=true`，并带帧号/时间戳；执行前重新测量桌面和瓶心。
2. **闭环与动作技能**：分段执行前用实时姿态/场景重算；加入停止/抬升、接触和
   力矩监测；动作 skill 需要人工确认和独立 allowlist。
3. **更强工具边界**：按 [RoboNeuron](https://github.com/guanweifan/RoboNeuron)
   的 MCP 方式暴露同一 registry，模型后端与机器人栈解耦。
4. **策略/学习后端**：在数据、仿真评测和闭环都稳定后，再把
   [LeRobot](https://github.com/huggingface/lerobot) 格式的数据或
   GR00T/UnifoLM 作为独立 policy adapter；不直接写 `/arm_sdk`。

## 与有界 RSI 的关系（2026-12-19）

Agent 层是未来 RSI 的**诊断/提议器**，不是执行器。推荐的职责边界：

- `g1_agent` 保持只读工具 + 离线提案工具：读取 episode、事故、scorecard，
  生成结构化 RCA 和候选 PolicyBundle/补丁；不注册任何动作工具，不发布
  ROS topic，不启停栈，不签发自己的审批；
- 执行网关仍由 `g1_core` / `g1_moveit` / `scripts` 的确定性代码控制，只
  加载已批准的 PolicyBundle 和 artifact；
- 评测器（`g1_rsi`）与提议器（Agent）分权，提议者不能修改 golden 场景、
  安全内核或自己的评分器；晋升必须经过人工审批和真机 canary；
- 递归的部分先在“场景/课程/诊断提示词/检索策略/评测权重”上做，并保留
  旧 evaluator 对 archived episode 的一致性检查。

**P1 首批只读工具已落地**（`src/g1_agent/tools/rsi.py`）：
`list_episodes`、`get_episode`、`search_incidents`、`get_scorecard`、
`get_policy`、`suggest_policy_patch`。全部 `ToolRisk.READ_ONLY`；Agent 共
11 个工具均只读，`motion_tools_registered=[]`。`suggest_policy_patch` 只在
内存里构造候选并返回 `written=false/applied=false/promotion_ready=false`；
持久化提案由离线 CLI `tools/rsi_policy.py propose` 写入
`log/rsi/proposals/`，仍需人工 review，不能自动应用或签发审批。

完整架构、P0–P4 路线和不可变边界见
[docs/rsi-architecture.md](rsi-architecture.md)。

## 参考

- [Towards Embodied Agentic AI: Review and Classification](https://arxiv.org/abs/2508.05294)
- [Towards Agentic Robots: Model, Data, Environment, and Harness](https://arxiv.org/abs/2610.20442)
- [ROSA](https://github.com/nasa-jpl/rosa)
- [ROS-LLM](https://github.com/huawei-noah/HEBO/tree/master/ROSLLM)
- [LEO-RobotAgent](https://github.com/LegendLeoChen/LEO-RobotAgent)
- [RoboNeuron](https://github.com/guanweifan/RoboNeuron)
- [ROSClaw](https://arxiv.org/abs/2603.26997)
