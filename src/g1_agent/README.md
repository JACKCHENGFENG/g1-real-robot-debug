# g1_agent — 只读机器人智能体层

`g1_agent` 是 2026-12-16 加在 G1 工作区之上的 Agent 层。它不替换
`g1_moveit` / `g1_camera` / `g1_teleop`，而是把已有能力包装成有 schema、
有风险等级、经过安全检查、可审计的工具。

**当前版本是只读的。** 包内没有注册任何会启动栈、写 `/arm_sdk`、发手爪
命令或执行轨迹的工具；`SafetyGate` 会拒绝任何 `MOTION` / `EMERGENCY`
能力。世界状态来自 `tools/fixtures` 的带时间戳快照，`live=true` 目前永远
不会出现。完整设计和后续阶段见 [docs/agent-architecture.md](../../docs/agent-architecture.md)。

## 结构

```text
src/g1_agent/
├── runtime/     模型/工具循环；OpenAI-compatible function calling + ScriptedModel 测试
├── tools/       typed tool、schema 校验和工具注册表
├── skills/      组合只读工具的高层技能（当前是 robot_health）
├── safety/      安全门：白名单、只读模式、motion 审批
├── world/       带时间戳/新鲜度的夹具世界快照
├── memory/      每次运行的 JSONL 审计日志
├── config/      agent.yaml（模型密钥只写环境变量名）
├── cli.py       g1_agent 命令入口
└── test/        不依赖机器人和 DDS 的单元测试
```

```text
用户 / LLM
   ↓
g1_agent runtime
   ↓
typed tools / skills  →  SafetyGate  →  handler
   ↓
g1_moveit / g1_camera / g1_teleop  （未来；当前没有 motion 能力）
```

## 快速开始

源码树模式（不需要 `colcon build`）：

```bash
cd ~/Desktop/g1-real-robot-debug
PYTHONPATH=src python3 -m g1_agent tools
PYTHONPATH=src python3 -m g1_agent inspect-plan
PYTHONPATH=src python3 -m g1_agent health      # 会跑只读 ./scripts/ai_preflight.sh
```

编译后通过 ROS 2 入口运行：

```bash
colcon build --packages-select g1_agent
source install/setup.bash
ros2 run g1_agent g1_agent tools
```

（如果 `install/g1_agent/lib/g1_agent` 在 `PATH` 中，也可以直接运行
`g1_agent tools`；`ros2 run` 两种安装布局都适用。）

`health` 会读取机器人当前状态，因此机器人不在线或 preflight 有 BLOCKERS 时
会返回非 0；这是预期行为，不代表 Agent 出错。

## 当前能力（全部只读）

| 名字 | 类型 | 说明 |
|---|---|---|
| `get_world_state` | tool | 读取当前 pose / 手 / 场景快照；每项都带 `live=false`、时间和年龄 |
| `run_preflight` | tool | 执行固定的 `./scripts/ai_preflight.sh`，返回退出码和输出 |
| `read_staged_plan` | tool | 读取 `tools/fixtures/` 里的分段计划摘要，不执行 |
| `check_plan_start_state` | tool | 把计划的 `start_state` 与夹具快照比较，返回最大偏差 |
| `robot_health` | skill | 组合 preflight、世界新鲜度、计划偏差的只读健康报告 |

工具参数由 JSON Schema 校验，未知字段、缺字段都会被拒绝；工具名来自固定
注册表，模型不能调用未注册的 ROS action/topic。

## 让模型来选工具

`ask` 使用 OpenAI-compatible `/chat/completions` + function calling。密钥不在
配置文件里，只从环境变量读取：

```bash
export G1_AGENT_LLM_BASE_URL='https://your-llm-endpoint/v1'
export G1_AGENT_LLM_MODEL='your-model'
export G1_AGENT_LLM_API_KEY='your-key'

PYTHONPATH=src python3 -m g1_agent ask "检查当前状态，还有没有阻塞，旧计划是否过期"
```

模型只能看到上面注册的只读工具。运行时最多走 `max_steps` 步，超过会在
审计日志里记录 `max_steps`；工具输出会被截断，避免冲掉上下文。每次运行都会在
`log/g1_agent/<run-id>.jsonl` 留下 `run_started`、每次 `tool_call`、
`safety_denied`、`tool_result` 和 `run_finished`。

## 安全模型

- 只读工具直接放行。
- `MOTION` / `EMERGENCY` 工具需要同时满足：`safety.mode` 为 `motion`、工具名在
  `motion_allowlist` 中、并且在本次运行的 `approved_tools` 里。默认三个条件都
  不满足；当前也没有注册任何动作工具。
- 禁止把 `/arm_sdk`、`/g1_arm_trajectory` 或通用的 `ros2 topic pub` 暴露成
  Agent 工具。
- 世界快照只说明“文件里写的是什么、有多旧”，不等于实时感知；在实时场景和
  闭环完成前，不能给 Agent 动作权限。

## 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_agent -q
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q   # 全仓库
```

当前全仓库测试数为 **312 passed**（2026-12-16）。

## 加能力

新的只读工具放在 `tools/`，用 `ToolSpec` 注册名字、描述、closed JSON Schema
和 `risk`；新的组合技能放在 `skills/` 并通过 `register_skills` 注册。动作工具
不属于当前版本；加入前至少需要实时场景/闭环、人工确认、`preflight` 检查、
计划 `start_state` 校验，以及明确的 motion allowlist 配置。

先读 [AGENTS.md](../../AGENTS.md) 的硬规则 10/11。
