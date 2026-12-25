# 从 G1 抓取栈到有界 RSI 架构评估与落地路线

**2026-12-19；面向当前 `g1-real-robot-debug` 仓库。**
本文只做架构评估与设计，不改变任何真机行为。相关背景见
[AGENTS.md](../AGENTS.md)、[docs/architecture.md](architecture.md)、
[docs/agent-architecture.md](agent-architecture.md) 和
[docs/incidents.md](incidents.md)。

## 0. 结论

**可以，但应该做“有界 RSI（Safety-Constrained RSI）”，而不是“让模型自由改
自己的代码并自动上真机”的开放 RSI。**

当前仓库已经具备比多数机器人项目更好的 RSI 基础：

- 执行链有强制安全内核：单实例 `/arm_sdk`、`SafetyProfile`、MotionGuard、
  实时场景门禁、失败回退、人工审批和 `POWER OFF NOW` 路径；
- 制品有 `schema_version` / `artifact_id` / safety-profile hash / provenance；
- 每次执行有 `log/runs/<run_id>/` 的 `run.json`、`events.jsonl`、计划/场景
  副本和动作账本；
- 有 708 个自动化测试、MoveIt/MuJoCo 离线验证、42 条事故记录（含真机/离线）
  （I-01…I-46）、只读 Agent 层、typed tools、审计和一次性审批 token。

但离“自进化”还缺四层（P0 已在 2026-12-19 补上经验/评测的地基，见第 9 节）：

1. **经验层**：没有统一的 episode schema、失败分类、KPI 和可检索知识库；
2. **评测层**：MoveIt/MuJoCo/测试是手工使用的工具，不是自动评分器和回归
   基准；
3. **演化层**：没有 versioned policy bundle、候选生成、搜索/优化、
   promotion/rollback 流程；
4. **元评测层**：没有 held-out 场景、反刷分、课程生成和 evaluator 自身的
   演化治理。

建议的路线是：

```text
安全内核冻结 + 确定性执行网关 + 经验/评测/演化/治理四层闭环
```

RSI 先演化**任务策略、计划选择、感知回退、恢复策略、评测场景和 Agent
技能**，不碰电机控制、安全阈值、单实例约束和审批门。真机仍是
**人工确认 → 小规模 canary → 监控 → 晋升或回滚**，不把真机当成自动进化
的在线试验场。

**近期最优先的不是更大模型，而是把 I-45/I-46 这样的真机 episode 变成
可检索、可复现、可评分的资产。P0/P1 首批离线闭环已在控制 PC 上跑通
（26 个历史 run 的 Episode、8 个 golden 场景、PolicyBundle + 候选对比、
708 passed；见 §9），最后才考虑在线自适应/真机 canary。**

---

## 1. 当前架构盘点

### 1.1 五个平面

| 平面 | 主要位置 | 现状 |
|---|---|---|
| 安全/执行 | `src/g1_moveit`（`trajectory`、`live_grasp`、`runtime_guard`、`motion_monitor`、`retrace`、`staged_executor`）、`g1_core.safety_profile`、`g1_core.session`、`scripts/run_g1_moveit.sh` | 强确定性；单实例栈、分段限制、实时场景门禁、MotionGuard、失败自动回位/停栈；真机动作必须人工确认 |
| 数据/审计 | `g1_core.artifacts`、`g1_core.runlog`、`log/runs/<run_id>/`、`log/g1_agent/`、`tools/fixtures/` | 已有制品 hash、事件流、计划/场景副本、动作账本、诊断文件；但字段是“运行记录”而非统一 episode |
| Agent | `src/g1_agent`（runtime、tools、skills、safety、world、memory） | M1 只读；有 typed tools、SafetyGate、ApprovalToken、审计、只读 live world；没有动作工具，也没有诊断/提案/评测工具 |
| 离线规划/仿真 | `tools/moveit_plan_staged.py`、`tools/mujoco_play_staged.py`、`tools/mujoco_grasp.py`、`tools/plan_return.py`、`tools/ai_preflight.py` | 可用于生成计划、回放、检查间隙/力矩/MuJoCo 抬升；但都是手工调用的工具，没有统一 scorecard |
| 规格/知识 | `AGENTS.md`、`docs/incidents.md`、`docs/*.md`、`src/g1_moveit/test`、`tools/test` | 事故与规则非常丰富；目前是人读文档，非机器可检索的结构化知识 |

### 1.2 一次抓取的闭环（当前）

```text
(prepare) 相机测量 → 场景/计划 artifact → 人工看数字
    │
(execute) 关 g1_arm_example → 单实例起栈 → 0.1 rad 自检 → run_live_grasp
    │            │
    │            ├─ 逐段计划/复用 → execute_segment → MotionGuard + live scene
    │            ├─ 张手 → 下探 → 合手
    │            └─ 失败 → failure_recovery：return_right_arm（retrace）
    │                            失败且健康非 rest → 停栈/保留 engaged
    │
    └─ RunRecorder：run.json + events.jsonl + plan/scene/preview 副本
       + live_session.json（动作账本）+ predescent 诊断
```

### 1.3 当前已经“RSI-ready”的资产

| 资产 | 为什么重要 | 证据 |
|---|---|---|
| `artifact_id` / safety-profile hash / provenance | 任何候选计划、场景、策略都可内容寻址、可复现，防止悄悄变化 | `g1_core/artifacts.py`、`g1_core/safety_profile.py` |
| `RunRecorder` + `MotionSession` | 已有事件流和动作级成功/失败账本，是 episode 的天然骨架 | `g1_core/runlog.py`、`g1_core/session.py`、`live_session.json` |
| 42 条事故记录 | 已有人工标注的根因、修复、边界和反例，是极好的诊断语料 | `docs/incidents.md` I-01…I-46 |
| 708 个测试 | 可作为回归门禁和局部 fitness，不需要从零建 | `src/*/test`、`tools/test` |
| MoveIt + MuJoCo + 力矩/间隙分析 | 可在不上真机的情况下筛选计划、验证碰撞/抬升/热负荷近似 | `tools/moveit_plan_staged.py`、`tools/mujoco_play_staged.py`、`tools/grasp_session.py`、`log/g1_agent/*I44*` |
| 实时安全观测量 | 每次检查都有 table offset/angle、bottle dxy、anchor source、温度、跟踪误差、峰值力矩 | `live_grasp` 日志、`live_session.json`、`live_session.predescent.json` |
| 只读 Agent + 审批 token | 已具备“模型提议、确定性门禁、人工批准”的雏形 | `g1_agent/safety/gate.py`、`g1_core/approval.py` |
| 回退/重试机制 | retrace、缓存场景、锚点 grace、回位重试等已经形成“策略” | `live_grasp.py`、`retrace.py`、`failure_recovery.py` |

### 1.4 当前不是 RSI 的原因（关键缺口）

1. **经验不统一**：`run.json`/`events.jsonl` 记录的是离散事件，温度、力矩、
   每个动作的阶段结果和失败分类散落在 stdout 日志、`live_session.json`
   和人工事故文档中；没有 `Episode` 级对象和查询接口。
2. **没有自动评测器**：`pytest` 主要测函数和静态规则；MuJoCo 是“跑一次
   看报告”；没有“给定候选策略/计划→跑一批场景→输出可比较 scorecard”的
   命令。
3. **没有策略版本**：大量行为由 CLI flag + 代码常量决定（pre-grasp 高度、
   guard ladder、anchor grace、checkpoint tolerance、回位重试等），没有
   `policy bundle` 的版本、hash、适用场景和回滚点。
4. **没有候选生成/搜索**：I-44→I-45 的改进都是人工分析；没有“从失败
   episode 自动生成候选并离线淘汰”的循环。
5. **没有治理闭环**：缺少 canary 准入/退出标准、promotion 记录、自动回滚、
   held-out 基准和反刷分机制。
6. **热和感知模型不足**：I-45 的 j22 114°C 说明现有硬阈值和 watchdog 是
   事后保护，不是预算规划；橙色瓶盖的“真漂移 vs 手遮挡离群”目前靠
   手工规则，缺少不确定性估计和多帧一致性。
7. **模拟器有明确边界**：MuJoCo 的 base 固定、手臂穿躯干未建模、PD 下垂
   与真机不同；它适合做“机制/接触/间隙”的筛选，不能替代真机热/相机/
   DDS 验证。

---

## 2. 有界 RSI 的目标架构

### 2.1 分层图

```text
┌─────────────────────────────────────────────────────────────────────┐
│ L6 治理/晋升：人工审批、canary 计划、promotion 记录、rollback、审计 │
└───────────────────────────────┬─────────────────────────────────────┘
                                │ 只接受“候选包 + 证据 + 回滚点”
┌───────────────────────────────▼─────────────────────────────────────┐
│ L5 知识/记忆：episode 库、事故图、场景库、policy registry、证据检索  │
└───────────────────────────────┬─────────────────────────────────────┘
                                │
┌───────────────────────────────▼─────────────────────────────────────┐
│ L4 演化引擎：RCA 诊断 → 候选生成 → 有界搜索/优化 → 安全评审 → 候选包 │
└───────────────────────────────┬─────────────────────────────────────┘
                                │ 候选包（diff/参数/证据）
┌───────────────────────────────▼─────────────────────────────────────┐
│ L3 离线 Gym/评测：单测 + MoveIt 重规划 + MuJoCo + 热/感知噪声 + 回放  │
│     输出 scorecard；硬门禁不通过一票否决                             │
└───────────────────────────────┬─────────────────────────────────────┘
                                │ 只读 episode/运行记录
┌───────────────────────────────▼─────────────────────────────────────┐
│ L2 经验层：Episode v1、遥测、失败分类、KPI、artifact/事件关联         │
└───────────────────────────────┬─────────────────────────────────────┘
                                │ 运行遥测（只写审计）
┌───────────────────────────────▼─────────────────────────────────────┐
│ L1 执行网关（确定性）：prepare → 人工确认 → execute → run_live_grasp  │
│     → MotionGuard → retrace/failure_recovery → 观测/记录              │
└───────────────────────────────┬─────────────────────────────────────┘
                                │ 只允许“已批准 policy bundle + 计划 + 场景”
┌───────────────────────────────▼─────────────────────────────────────┐
│ L0 安全内核（冻结，人改）：硬规则 1–13、SafetyProfile、kp/kd、限位、   │
│     单 `/arm_sdk`、启动脚本、审批门、热硬停、电源/停栈路径、隐藏测试   │
└─────────────────────────────────────────────────────────────────────┘
```

### 2.2 建议的仓库落位

```text
src/g1_rsi/                     # 新增，纯 Python，无 ROS；只读 g1_core / 执行产物
  episode.py                    # Episode schema、从 log/runs 导出、校验
  taxonomy.py                   # 失败分类/阶段/严重度枚举
  policy.py                     # PolicyBundle schema、hash、参数硬边界校验
  evaluator.py                  # 场景执行、回放、scorecard、硬门禁
  registry.py                   # 候选/晋升/回滚/证据索引
  scenarios.py                  # 场景规格与随机化
  models/                       # 热模型、感知离群模型、成功预测（后期）
tools/rsi_episode.py            # CLI：导出/校验 episode
tools/rsi_eval.py               # CLI：跑离线评测并写 scorecard
tools/rsi_propose.py            # CLI：从 episode/incident 生成候选包（可调用 g1_agent）
policies/                       # versioned PolicyBundle YAML（草案，需批准）
scenarios/                      # golden / dev / held-out 场景
log/episodes/                   # 导出的 Episode（log/ 已 gitignore）
```

约束：

- `g1_rsi` 不发布 ROS topic、不启停栈、不直接调用机器人服务；
- 执行网关只从一份**已批准的 PolicyBundle + artifact** 读取可变参数；
- `g1_moveit` / `g1_agent` 不需要被替换，只增加少量只读接口；
- 任何对 `src/g1_rsi` 之外的代码改动仍走人工 PR/审批；
- 评测和晋升产物只写 `log/` 或 proposal 目录，不进入控制路径。

---

## 3. 哪些可以进化，哪些必须冻结

| 面 | 可变（RSI 可提议/搜索） | 必须冻结（只能人工改） |
|---|---|---|
| 任务策略 | pre-grasp 高度、q_pre 分支/种子、checkpoint 布局、approach guard 阶梯、目标修正上限（只能更严）、anchor grace/重试、checkpoint tolerance（只能更严） | 硬规则 1–13、`SafetyProfile` 硬下限、5 mm 桌面 floor、20 mm/30 mm 硬上限、行程/速度上限 |
| 感知/回退 | 多帧一致性、离群判定、失败分类阈值（在安全边界内）、遮挡/离群回退策略 | 只用 orange_cap 锚点作为默认门禁；不得让 body-fit 冒充 cap；不得绕过 table/bottle 门禁 |
| 恢复 | retrace 模式、回位重试次数、缓存场景回退、暂停/冷却/恢复下降 | 单实例 `/arm_sdk`、`run_g1_moveit.sh` 启停、失败回位优先、非 rest 保持时限、POWER OFF 路径 |
| 计划/规划器 | OMPL seed/规划时间、候选 q_pre/q_g、路径选择、计划预检权重 | 分段 ≤0.45 rad/≤8 s、轨迹准入、start_state 校验、MoveIt 当前状态有效性 |
| Agent | 提示词、诊断/提案工具、skill 组合、评测场景/课程（held-out 除外） | `SafetyGate` 默认拒绝、ApprovalToken 绑定、无动作工具、审计、模型输出视为数据 |
| 评测/课程 | 场景生成、权重、随机化、训练/开发集、curriculum 顺序 | golden/held-out 集、硬门禁、安全指标、隐藏测试、评分器核心 |
| 模型/工具权限 | 只读知识检索、离线评测、提案生成 | 机器人写权限、服务控制、审批签发、密钥、晋升合并 |

**硬原则：RSI 只能让安全约束更紧，不能让它更松；任何“放松”必须由人提出
单独安全论证并显式批准。** PolicyBundle 必须带 `safety_profile_sha` 和
`allowed_parameter_ranges`，评测器在加载时先做硬边界校验。

---

## 4. RSI 闭环怎么转

### 4.1 内环（每次任务）

`Observe → Plan → Execute → Guard → Recover → Record`

新增的不是控制逻辑，而是**结构化遥测**：每次动作的起止、阶段、峰值温度/
力矩/跟踪误差、场景指标、门禁错误、回退/重试、恢复结果，全部进入
Episode 或 `events.jsonl` 的稳定字段。

### 4.2 改进外环（离线）

```text
Episode/事故
   │ 1. Diagnose：根因分类、阶段定位、反事实问题
   ▼
候选假设（参数/策略/代码/计划种子/场景）
   │ 2. Propose：LLM + 规则 + 历史 incident 检索
   ▼
离线 Gym 评分（硬门禁 → 任务指标 → 热/时间/恢复）
   │ 3. Evaluate：固定种子、可复现、对比 baseline
   ▼
候选包（diff + scorecard + 风险 + 回滚点）
   │ 4. Human review + ApprovalToken
   ▼
小规模真机 canary（严格预算/冷却/人工在场）
   │ 5. Promote / Rollback + 记录
   ▼
新 baseline → 下一轮
```

### 4.3 元环（真正“递归”的部分）

在 P2/P3 之后，演化对象从“任务策略”扩展到：

- **场景生成器/课程**：从失败模式合成更难的训练场景（但不能改 golden）；
- **评测器权重/指标**：在 held-out 上验证，避免“改尺子”；
- **诊断/提案 Agent 的提示词、工具集、检索策略**；
- **失败分类与知识图谱**的自动补全。

元环必须有**独立评审**：提议者不能修改自己的评分器或 golden 集；evaluator
变更也需要人工审批，并用旧/新 evaluator 对同一批 archived episodes 做
一致性检查。

### 4.4 三条学习路线（推荐顺序）

| 路线 | 做法 | 何时用 | 风险 |
|---|---|---|---|
| **A. LLM/Agent 诊断+提议** | 在 `g1_agent` 增加离线只读工具（读 episode/incident/场景），输出结构化 RCA、候选参数/补丁和验证计划；绝不直接上机器人 | 立即（P1） | 幻觉、过拟合文档；必须由离线测试/仿真验证 |
| **B. 有界搜索/进化** | 对结构化策略/计划参数做 CEM/NSGA-II/bandit 搜索；fitness 来自离线 scorecard；每个候选可复现、可回滚 | P1–P2 | 搜索空间/模拟器偏差；需硬门禁和 held-out |
| **C. 学习模型** | 从 episode 数据拟合热模型、感知离群/不确定性、抓取成功预测；在线只做**有界**建议/调度 | P2–P3 | 数据少、分布漂移；必须校准和保守 |
| D. 端到端 RL/IL 机械臂策略 | 在真机或高保真仿真中直接学电机/轨迹策略 | 暂不做 | 数据昂贵/危险；仿真与真机差距大；可解释性/安全验证不足 |

**递归自进化的关键不是“让模型无限改代码”，而是让每一轮的候选都经过
可复现的评测，并把评测/课程本身的改进也纳入同样的治理。**

---

## 5. 经验层：Episode v1

### 5.1 最小字段

```json
{
  "schema_version": 1,
  "episode_id": "20261219T080459Z-grasp_execute-743199-ab7399",
  "task": "bottle_grasp",
  "environment": {
    "robot": "g1_29dof_dex3",
    "site": "table_25cm",
    "battery_soc": 0.73,
    "stack_running": true,
    "camera_service": "running",
    "policy_bundle_id": null
  },
  "plan": {"artifact_id": "53fe8c3558c6c6dd...", "path": "..."},
  "scene": {"artifact_id": "...", "measured_at": "..."},
  "configuration": {"pre_grasp_height_m": 0.25, "live_scene_anchor_grace_s": 20.0},
  "timeline": [
    {"ts": "...", "event": "stack_started"},
    {"ts": "...", "event": "selfcheck_passed"},
    {"ts": "...", "event": "arm_action", "label": "q_pre", "state": "succeeded", "duration_s": 8.9}
  ],
  "metrics": {
    "wall_s": 130.2,
    "arm_segments": 9,
    "peak_casing_c": 60,
    "peak_winding_c": 93,
    "j22_winding_c": [56, 85, 93, 114],
    "bottle_xy_mm": [7.2, 8.5, 7.4, 30.1],
    "table_angle_deg": [0.75, 2.75, 2.98, 2.86]
  },
  "outcome": {
    "success": false,
    "stage_reached": "descent_piece_2",
    "failure_class": ["perception_outlier", "thermal_risk", "recovery_failed"],
    "recovery_outcome": "left_engaged",
    "power_off_required": false
  },
  "labels": {"incidents": ["I-45"], "severity": "high"},
  "counterfactuals": ["what if outlier fallback enabled?", "what if pause at q_pre?"]
}
```

### 5.2 导出与索引

- `tools/rsi_episode.py export log/runs/<run_id>`：读 `run.json`、`events.jsonl`、
  `live_session.json`、`live_session.predescent.json`、stdout 日志，产出
  `log/episodes/<episode_id>.json`；
- `tools/rsi_episode.py index`：按 failure_class、阶段、温度、artifact、
  incident 建索引；
- 逐步把 `events.jsonl` 的字段稳定下来（温度采样、guard fault、action 结果、
  recovery attempts），而不是只依赖人工日志文本；
- **不要求**把 42 条事故全部结构化；优先给最近 10–20 条真机 episode 补标签，
  让闭环先跑起来。

---

## 6. 评测 Gym：怎么避免“越学越会刷分”

### 6.1 场景规格

场景维度（示例）：

```text
bottle_xy / table_pose / tilt        # 真实瓶/桌位姿与桌面倾角
camera_frames / noise / dropout     # 帧数、深度噪声、丢帧、延迟
anchor_occlusion / outlier           # 注入 cap 缺失、高度偏、瓶心离群
dds_delay / lowstate_gap             # 通信阻塞与 stale
start_temps / ambient / cooldown     # 起始温度、环境、冷却
battery_soc                          # 电压/电流约束
arm_start_pose / hand_shape          # 起态与手形
fault_injection                      # action -5、retrace 失败、服务超时
```

### 6.2 评测层级（由便宜到贵）

1. **纯逻辑/回放**：对 episode 记录的场景/观测重放策略决策（阈值、fallback、
   目标修正、retry/fault 逻辑），几秒级；
2. **单元/契约测试**：`pytest` 全量回归 + 新增场景测试；
3. **离线 MoveIt**：对候选计划/候选 q_pre/checkpoint 方案做碰撞、间隙、
   分段、start_state、目标 IK 验证；
4. **MuJoCo**：接触、抬升、穿透、姿态；用于筛选机制，不作为真机热量/
   相机/DDS 的证明；
5. **经验模型**：用真机日志拟合的 j22/j23 热模型、感知噪声/离群模型、
   延迟模型；给出置信区间；
6. **真机 canary**：人工确认后的小规模试验，最后一道验证。

### 6.3 指标与门禁（字典序，不搞单一加权总分）

1. **安全硬门禁（一票否决）**：绕过门禁、单实例违规、kp/kd/限位改动、
   桌面余量 < 5 mm、温度超过硬停、审批/审计缺失、隐藏测试改动；
2. **任务**：是否抓住并抬升（MuJoCo/真机）、阶段到达；
3. **热预算**：峰值 winding/casing、`∫τ²dt`、超过 warn 的时长；
4. **恢复**：失败后能否在预算内回 rest；是否出现 `left_engaged`；
5. **效率/稳健**：wall time、arm segments、重试次数、场景扰动下成功率；
6. **可解释性/可复现**：artifact hash、seed、环境、日志完整。

输出为一个 `Scorecard` JSON：`baseline` vs `candidate`、逐场景结果、门禁
状态、失败样本链接、置信度/样本量。**任何安全硬门禁失败直接拒绝**，不进入
加权比较。

### 6.4 Held-out / 反刷分

- 场景分 `train/dev/held-out/golden`；提议者和搜索只能看 `train/dev`；
  `golden` 只用于最终准入；
- 真实 episode 留出最近几次不参与调参；
- 对“减少动作/提前中止以降低温度”这类退化解，任务指标/阶段到达先行；
- 对“改评测器/加宽松阈值”的候选，必须人工评审并保留旧 evaluator 的
  archived-episode 一致性结果；
- 真机 canary 是最终的分布外检验。

---

## 7. 治理、晋升与回滚

### 7.1 PolicyBundle

```yaml
schema_version: 1
policy_id: grasp.table_25cm.v3
safety_profile_sha256: "<DEFAULT_SAFETY_PROFILE sha>"
mutable_surface:
  grasp:
    pre_grasp_height_m: 0.25
    approach_guard_fallback_m: 0.18
    checkpoint_tolerance_rad: 0.05
    live_scene_anchor_grace_s: 20.0
  recovery:
    return_attempts: 2
    return_retry_delay_s: 0.5
  perception:
    descent_outlier_fallback: true
  thermal:
    start_gate_c: 48.0
    pause_after_open: false
evidence:
  evaluator_version: rsi-eval-0.1
  scorecard: "log/rsi/scorecards/....json"
  regression: "708 passed"
  canary_plan: "3 runs, j22<=.., human present, rollback to v2"
```

- `g1_moveit` 只读取**已批准** bundle 的稳定字段；代码中的硬边界校验必须
  先于执行；
- bundle 不包含任意代码执行；代码补丁走单独的 PR/审批；
- 每个 bundle 记录 `safety_profile_sha256`；不匹配直接拒绝；
- 所有改变都有 `parent_policy_id`，可回滚。

### 7.2 Promotion 流水线

```text
proposal → offline hard gates → offline scorecard → human review
         → canary (real, strict budget) → promote / rollback
```

- canary 准入：温度低于某阈值、电池充足、人工在场、可随时停栈/断电、
  回滚 bundle 已准备；
- canary 退出：任何安全事件、门禁阈值下降、任务失败模式恶化 → 立即回滚；
- 晋升记录：版本、证据、审批 token、canary 结果、回滚点；
- **热事件后不自动重试抓取**；自动回位/停栈是安全动作，不授予 RSI 自动
  重跑任务的权限。

---

## 8. 针对当前问题的第一批 RSI 实验

下面四个实验都不需要新的电机策略；前三个完全可以离线先做。

### 实验 A：25 cm 抓取计划/种子选择（离线）

- 输入：当前瓶位/桌面、候选 OMPL seeds、不同 q_pre 分支/checkpoint 布局；
- 评分：MoveIt 碰撞/间隙/分段 + 离线关节力矩/`∫τ²dt` + 预测峰值温度 +
  q_pre 段数/保持时间 + MuJoCo 抬升/穿透；
- 目标：在保持 25 cm 视线间隙和 MuJoCo 抓取的前提下，降低 j22 热负荷和
  q_pre 之前的规划保持；
- 产出：候选计划 artifact + scorecard；人工选一个进入 canary。
- 现有种子：`log/g1_agent/plan_25cm_*`、I-44 的 q_pre 分支扫描、I-45 的
  17:04 计划。

### 实验 B：热预算与暂停/恢复下降（离线建模 → 真机 canary）

- 从 I-26/I-34/I-45 日志拟合 j22/j23 的简化热模型（起始温度、动作时长、
  保持时间、`∫τ²`、冷却时间）；
- 比较：`closer/lower pre-grasp`、`pause after open`、`resume-descent`、
  `cooldown gate`、`shorter q_pre planning`；
- 目标：把峰值 winding 压到安全余量内，并把“回位失败后留 engaged”的
  暴露时间算进预算；
- 真机前先做离线/已有 episode 反事实；真机只做一次人工确认的 canary。

### 实验 C：下降段遮挡/离群策略（离线 + 回放）

- 对 I-44/I-45 的真实 scene 序列注入：cap 缺失、高度偏、瓶心 30 mm 离群、
  桌面漂移、姿态/帧数变化；
- 比较：`anchor_grace`、离群阈值、帧数、多帧一致性、是否要求“连续 N 帧
  一致才接受”；
- 指标：真阳性（真实位移应停）、假阳性（遮挡误停）、误接受（真移动却
  继续）、安全门禁；
- 先离线调，再用最保守的候选做 canary。
- 已有实现：I-45/I-46 的有界回退是手工版，下一步是把阈值/一致性策略
  参数化并纳入回放评测。

### 实验 D：回位/恢复策略（离线回放 + 小规模 canary）

- 从 I-45 的 retrace `-5` 失败、`left_engaged`、j22 114°C 出发；
- 回放/模拟不同 `return_attempts`、超时预算、缓存场景回退、失败后立即
  retry/人工接管；
- 指标：恢复成功率、首次恢复时间、峰值温度、是否进入 `left_engaged`；
- 真机 canary 必须包含人工接管/回滚步骤。

---

## 9. 分阶段路线

### P0：经验 + 评测地基（✅ 2026-12-19 已在控制 PC 落地，纯离线）

- 产物（已落库）：
  - `src/g1_rsi/`：`episode.py`（Episode v1、日志解析、校验、索引）、
    `taxonomy.py`（失败分类/阶段/config）、`evaluator.py`（golden 回放/
    episode 汇总/pytest/scorecard/compare）、`plan_metrics.py`（离线关节
    力矩/阶段 KPI）；
  - `tools/rsi_episode.py`（`export` / `export-all` / `index` / `validate` /
    `show`）、`tools/rsi_eval.py`（baseline scorecard、`--baseline` 对比）；
  - `scenarios/golden/`：8 个 golden 场景（G01–G08），全部来自 I-44/I-45
    的真实数值；
  - `scenarios/annotations/I45.json`：I-45 人工证据（手动回位、114°C 操作者
    读数）；
  - `log/episodes/`：26 个历史 run 的 Episode + `index.json`；
  - `log/rsi/scorecards/20261219T082946Z-baseline.json`：baseline scorecard。
- 2026-12-19 实测结果（控制 PC：i7-9750H / 15 GiB / 无 GPU 需求）：
  - **26/26 Episode 有效**；成功 0；失败分类：
    `perception_outlier=4, perception_anchor=4, motion_guard_live_scene=4,
    sensor_stale=4, thermal_risk=7, thermal_stop=1, recovery_failed=2,
    recovery_stopped_stack=2, ...`；恢复结果：`arm_at_rest=19,
    left_engaged=2, stack_stopped=2, none=3`；峰值 winding **114°C**；
    mean wall 74.5 s；
  - **golden 8/8 pass**：锚点缺失 grace、下降离群 opt-in、非下降离群
    fail-closed、桌面漂移仍拒绝、grace 过期、目标修正 2°/4°、`-5` 容差、
    回位重试（成功/超时不重试/两次失败）；
  - **pytest 689 passed**（15.3 s）；
  - I-45 计划 KPI：pre-grasp 0.25 m，j22 approach `∫τ²=508.0`，
    j23 approach `227.3`，j22 descent `361.2`，j22 peak 7.75 N·m；
  - 整条命令：`python3 tools/rsi_eval.py --label baseline --run-tests
    --plan log/runs/.../plan.json`，`overall_pass=True`。
- **边界**：P0 只做“记录/回放/评分”，没有 PolicyBundle，不执行真实机器人
  动作；golden 是策略逻辑回归，不是真机热/相机认证；I-45 的 114°C 来自
  操作者读数 + 事件中 96°C 警告 + 日志 95°C 停机，episode 已显式保留来源。
- 验收：一条命令可对 I-45 输出 Episode 与 scorecard；全仓 689 passed；
  未触碰机器人。

### P1：离线改进闭环（✅ 首批离线闭环 2026-12-19 已落地；真机 canary 不属于 P1）

- **PolicyBundle**（`src/g1_rsi/policy.py` + `policies/grasp/`）：
  - `baseline.yaml`（`grasp.baseline.v0`，当前保守默认）与
    `candidate_grace20.yaml`（`grasp.candidate.grace20.v1`，I-45 运行时的
    四个 override；**未晋升**）；schema 绑定当前 `SafetyProfile.sha256`，
    字段范围硬编码（如 `anchor_grace ∈ [0,20]`、`checkpoint_tolerance ∈
    [0.05,0.08]`、`table_angle ∈ [2,4]`、`return_attempts ∈ [1,3]`），
    越界/未知字段/过期安全 hash/篡改 hash 全部拒绝。
  - `policy_to_flags()` 映射到 prepare/execute/failure_recovery CLI；
    `tools/grasp_session.py execute --policy-bundle` 为**显式 opt-in**，
    未显式设置的 execute/recovery flags 由 bundle 填充，显式 CLI 覆盖并
    打印 warning；`run.json`/`events.jsonl` 记录 policy id/hash；默认行为
    （不传 bundle）完全不变。`prepare` 仍用显式 flags（`rsi_policy flags`
    输出可复制）。
- **I-45 策略回放**（`scenarios/policy/I45_requirements.json`）：7 条
  evidence-derived coverage（25 cm、q_pre 51.2 mrad、anchor grace 7.49 s、
  descent outlier 8 s、table tilt 2.98°、target correction、回位重试 2 次）。
  baseline 覆盖 **2/7**；candidate 覆盖 **7/7**，golden 仍 8/8、pytest
  708，`overall_pass=True`；`promotion_ready=False`，blockers 为
  `thermal_peak_114c`、`auto_return_retry_real_unverified`。
- **候选评估/提案**：`tools/rsi_eval.py --policy ... --baseline ...`
  输出 policy coverage 对比与 `policy_coverage_regression` 门禁；
  `tools/rsi_policy.py` 提供 list/show/validate/diff/flags/propose，
  `propose` 在 `log/rsi/proposals/` 写 candidate YAML + proposal JSON
  （不应用、不晋升、不签发审批）。
- **`g1_agent` 只读 RSI 工具**（`src/g1_agent/tools/rsi.py`）：`list_episodes`、
  `get_episode`、`search_incidents`、`get_scorecard`、`get_policy`、
  `suggest_policy_patch`；全部 `read_only`，无文件写入/无 ROS/无动作；
  `suggest_policy_patch` 只在内存里计算候选 + 边界验证 + coverage，返回
  `written=false/applied=false/promotion_ready=false`。Agent 共 11 个工具，
  全部 `read_only`；`motion_tools_registered=[]`。
- **验收**：候选在 golden 上不劣于 baseline（8/8 -> 8/8），安全/回归硬门禁
  全过，policy coverage 2/7 -> 7/7，无真机动作；`P1-baseline.json` /
  `P1-candidate-grace20.json` 已保存。
- **P1 尚未做**：实验 A 的多计划/多种子选择（目前只用 I-45 单个 plan 做
  KPI 对比）；热预算/暂停-恢复策略（candidate 因此不能晋升）；真实
  canary；held-out 场景随机化；审批/晋升表。

> **P1.5 离线多计划力矩选择（2026-12-25，纯离线，未真机验证）**：
> `src/g1_rsi/plan_selection.py` 对已通过 MoveIt 全部 guard/碰撞校验的候选
> 计划按离线重力力矩代理（`∫τ²` 70% / 峰值 20% / 时长 10%，对候选集最大值
> 归一化）确定性排序；`tools/grasp_session.py prepare --plan-samples N`
> （1–5，默认 1 = 原“首个可行即采纳”行为）在同一可行配置下独立采样 N 个
> OMPL 计划并采纳最低成本者，决策明细写入 `grasp_preview.json.plan_selection`。
> 排序只作用于已验证计划，不放松任何安全门禁；力矩代理不是绕组温度认证，
> 两个晋升 blocker 仍需真机 canary。48 个历史 run 的计划均可提取特征，
> `∫τ²` 跨度 624–1463（2.3×），说明候选间存在可优化空间。全仓 824 passed。
>
> **接近时长剖析（`tools/approach_timing.py`，纯离线，未真机验证）**：把
> ~59 s 接近的墙钟拆成「运动」与「门禁开销」，并对 saved / forward-stage /
> direct 三种检查点策略给出 `<=0.45 rad` 切片的几何下界（不是 OMPL 回放）。
> 三次成功 run 的分解高度一致：
>
> | run | wall | 运动 | 运动下界(Σexcursion/0.15) | 门禁开销 | 段 / OMPL hold / scene 刷新 |
> |---|---|---|---|---|---|
> | I-63 12-23 20:24 | 59.6 s | 30.82 s | 29.23 s | 28.78 s | 11 / 4 / 12 |
> | I-66 12-24 14:20 | 59.0 s | 32.05 s | 27.09 s | 26.95 s | 10 / 4 / 11 |
> | I-66 12-24 14:28 | 55.8 s | 28.62 s | 25.89 s | 27.18 s | 10 / 4 / 11 |
>
> **结论**：运动已贴近 0.15 rad/s slew 物理下限（实际 ≈ 下界 + 3–5 s 加减速），
> 其余 27–29 s 是每段 live RGB-D 刷新 + 4 次 OMPL 重规划等安全门禁；
> 4 检查点已把 OMPL hold 从 13 降到 4（I-61 省约 30 s）。再减检查点只会把
> 门禁 hold 换成更长的 live 腿和 IK 分支翻转风险（I-62），**不得在无人监督下
> 改 live runner，须真机复验**。全仓 830 passed。

> 说明：I-45 的 114°C 是操作者读数，事件中为 96°C 警告、日志为 95°C 停机；
> candidate 覆盖了“能走到下降第 2 段”的 permissive 条件，但**没有解决
> 热失控与自动回位首次失败**，所以 `promotion_ready` 必须保持 false。

#### 晋升 blocker 的清除判据（I-49 明确化，均需真机；离线不得自行清除）

`scenarios/policy/I45_requirements.json` 的 `promotion_blockers` 是**治理门**，
不是可被 coverage 数字抵消的扣分项。7/7 coverage 只证明 candidate 在
I-45 记录的 permissive 条件上足够放开，**不是真机安全或抓取成功认证**。
`test_policy.py` 已把两个 blocker 钉死：无真机证据时 `promotion_ready` 必须
为 false。清除判据：

| blocker | 离线已有 | 清除所需的真机证据（缺一不可） |
|---|---|---|
| `thermal_peak_114c` | 热阈值按官方文档复核、软/硬停与规划等待期轮询、golden G01–G08、scorecard 对比 | 一次**人工审批的 canary** 真机运行，实测 j22/j23 峰值温度、冷却/暂停-恢复有效、无 >85°C casing / >120°C winding；数据写入 scorecard evidence 后由操作者显式清除 |
| `auto_return_retry_real_unverified` | G08 同栈重试单测、retrace/failure_recovery 逻辑与 I-47 的自动回位成功案例 | **真机复验**首次回位失败后的同栈重试 + 下降段离群有界回退均按预期工作；记录 attempt 数/回 rest 偏差/无推桌推瓶；操作者确认后清除 |

- I-47 的 17:54 真机里同栈回位重试**首次即成功**（rest 0.0046 rad），是对
  `auto_return_retry` 的部分真机证据，但下降段离群回退与“第一次失败后重试”
  的完整链路仍未被真机覆盖，故 blocker 保留。
- 清除顺序：先补真机 evidence 路径/scorecard 字段 → 操作者审阅签字 →
  更新 `promotion_blockers` 并重跑 scorecard → 才允许 `promotion_ready=true`。
  **AI 不得在无人监督下自行清除 blocker 或晋升 policy。**

### P2：有界搜索与首次 canary（2–4 周）

- 场景随机化与 `train/dev/held-out`；热/感知经验模型；
- CEM/NSGA-II/bandit 搜索（搜索空间受限、可复现 seed）；
- 候选注册/晋升/回滚表；canary 协议与人工审批；
- 验收：一个候选在 held-out 优于 baseline，并完成一次人工审批的
  canary（否则回滚）；无安全事件。

### P3：在线自适应层（4–8 周，分小步）

- 热感知调度：温度/冷却/暂停-恢复下降；回位失败自动重试/升级；
- 感知不确定性：多帧一致性、离群/遮挡概率、成功率预测；
- 默认 shadow/建议模式，经过 canary 才进入有界自动执行；
- 验收：在真机上可量化降低峰值温度/减少误停，且不降低安全余量。

### P4：元 RSI（持续）

- 场景生成器/课程、evaluator 权重、诊断/提案 Agent 的递归改进；
- held-out/反刷分/红队/漂移监测；人类治理；
- 只有 P0–P3 稳定后才值得投入。

---

## 10. 风险与反模式

| 风险 | 表现 | 缓解 |
|---|---|---|
| 奖励刷分 | 少动/早停以降低温度，任务指标伪装成功 | 任务/阶段指标优先；held-out；真机 canary |
| 安全漂移 | 为了成功率逐步放松门禁/阈值 | 安全内核冻结；只允许更严；硬边界校验；人审 |
| 模拟器过拟合 | MuJoCo 好、真机热/相机/DDS 差 | 经验模型 + 真机 canary；明确 simulator 边界 |
| 真机热事故 | 学习策略增加 q_pre 保持或重试 | 热预算、起始温度 gate、pause/resume、超时/回退、人工 |
| 数据泄漏 | 用 golden 调参/选候选 | 数据分桶；审计；独立 evaluator |
| 不可复现 | 候选用随机 seed/环境未记录 | artifact/seed/env/commit/策略 hash 全记录 |
| 递归失控 | 自动改审批/测试/代码并自动部署 | 提议/评测/审批分离；无机器人写权限；人工 gate |
| 过度设计 | 先建大平台不做真实验 | 先 P0/P1 窄闭环，围绕 17:06 这类 episode |

---

## 11. 建议的决策

1. **P0 已完成**（2026-12-19，控制 PC 离线）：26 个 Episode、8 个 golden
   场景、baseline scorecard；没有机器人动作。`log/episodes` 和 scorecard
   作为候选比较基线。
2. **P1 首批离线闭环已完成**（2026-12-19）：PolicyBundle + 策略回放 +
   `rsi_eval --policy/--baseline` + `rsi_policy propose` + `g1_agent` 6 个
   只读 RSI 工具 + `grasp_session execute --policy-bundle` opt-in 映射；
   candidate `grasp.candidate.grace20.v1` 覆盖 7/7，golden 8/8，708 passed，
   `promotion_ready=False`（thermal/auto-return canary 未做）。
   **下一步 P1.5/P2**：实验 A 的多计划/种子选择与热预算模型、pause/resume
   下降、held-out 场景随机化、人工审批/canary 协议；在热策略与真机 canary
   通过前不晋升任何 candidate。
3. **P2 之前不做真机自动进化**：先让热模型、回位可靠性和 canary 协议到位；
   真机只做人工确认的小规模验证。
4. **不追求“通用 RSI”**：先把“单瓶抓取 + 热/遮挡/回位”这一窄任务的自
   改进闭环跑通，再扩展到更多任务；这正是递归自进化的最小可行闭环。

一句话：**当前项目已经具备安全执行和丰富事故数据，缺的是把
“事故 → 经验 → 离线评测 → 候选策略 → 人工审批 → 小规模真机 → 晋升/回滚”
接起来的闭环。这个闭环建起来后，系统会持续学习；但安全内核和执行网关必须
保持冻结、可审计、人工可控。**
