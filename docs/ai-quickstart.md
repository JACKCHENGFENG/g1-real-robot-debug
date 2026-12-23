# AI 智能体快速上手（G1 真机项目）

这页是**操作路径**，不是安全规则的替代品。硬规则看
[AGENTS.md](../AGENTS.md)，真实事故看 [docs/incidents.md](incidents.md)。

## 0. 先做一件事

```bash
cd ~/Desktop/unitree_ws
./scripts/ai_preflight.sh
```

它只读，不启动栈、不发 `/arm_sdk`、不发手爪。退出码 **1** 或输出里有
`BLOCKERS` 时，先处理阻塞，**不要**启动真机或继续抓取。

> **最新（2026-12-23 20:30，I-62/I-63；785 passed）**：前向 pre-grasp 分支
> 评分加入与初始 `q_g` 的腕 roll/肩 yaw 连续性惩罚，并新增
> `--max-descent-nullspace-dev 1.2` 守卫，防止选到腕 roll 反号的分支。
> 20:20 重测瓶心 `(0.42929, 0.00082)`、计划 `280149fd2f03280e`；选回成功系
> `random_34`（`q_pre` 肩 roll −0.888/腕 roll +1.419；`q_g` 肩 roll −0.210/
> 腕 roll +1.031），下探终点偏差 **0.431 rad**（失败版 2.35）、descent 3 段。
> 20:24 真机（用户确认）：接近 **11 臂段 / 59.6 s**、`q_pre` 残差 43.0 mrad、
> 右 65 °C；`descent_side` 2 段 + `descent` **39 点 / 1 段 / 3.72 s**
> （tracking 峰值 0.047 rad）；合手 `grasped ... 0.35 rad short; backing off
> to contact + 0.25 rad preload`，5 s 保持 7 指健康，**`EXECUTE_OK`**；
> 开手释放 + retrace 回 rest 8.6 mrad、栈停、视频恢复、preflight 无
> blocker；**用户目视确认“夹住稳定”**；仍不抬升/不搬运。详见
> `docs/incidents.md` I-62/I-63。**19:57 失败（I-62）** 是同一 4 检查点方案
> 选到了腕 roll 反号的 `random_55`（`q_pre` 腕 roll −1.322）导致横移 6 段、
> 肩 roll 跟踪 0.238 rad 停止；自动回位成功、未合手。证据：
> `log/g1_agent/evidence_2026-12-23_branch_flip/` 与
> `evidence_2026-12-23_branch_fix_confirmed/`。
>
> **此前（2026-12-22 13:45，I-61；783 passed）**：新增
> `execute --forward-stage-checkpoints`（接近只用前向 4 阶段点：wind-up →
> forward lift → rise above table → `q_pre`，不再逐段端点重规划；所有
> live scene/guard/start/片段限制/MotionGuard/温度/手电机门禁不变）。13:27
> 新场景瓶心 `(0.43073, 0.04988)`（较 21:46 移动约 113 mm），计划
> `29384bf006a6`；13:30 真机（用户确认 4 检查点 + `--handover-rest-tolerance
> 0.14`）：**接近 11 段 / 62.6 s**（21:51 为 19 段 / 92.8 s），右臂峰值
> 59 °C，到达 `q_pre` 残差 40.5 mrad，张手 + `descent_side` 两片成功；
> **随后 `descent pre-plan` live scene 5 s 超时中止**，未合手/未夹持；
> 自动回位成功（rest 9.8 mrad、右 44 °C、栈停、视频恢复）。已加
> `execute --scene-timeout`（2–30 s）和 live scene 超时一次重试；下次建议
> `--forward-stage-checkpoints --scene-timeout 10`。**4 检查点接近已真机验证，
> 完整抓取待重试**；机器人约 13:40 起有线不可达（控制 PC `enp7s0f1`
> DOWN/NO-CARRIER），先检查电源/网线；上线后按需重新 `prepare` 并重新展示
> 数字、等明确确认。详见 `docs/incidents.md` I-61。
>
> **此前（2026-12-21 21:55，I-58/I-59/I-60；770 passed）**：**当前抓取标准 = 混合
> 方案**（前向 wind-up 上桌 + 右侧高位 pre-grasp + 右侧低位横移）。21:17
> 真机完整跑到合手+5 s 保持：`grasped ... 0.35 rad short; backing off to
> contact + 0.25 rad preload`，保持期 7 指全 `mode=1/motorstate=0`、无 thumb
> fault、回位 exit 0、rest 9.5 mrad；右臂峰值 70 °C。瓶子被推近约 19 mm；
> **21:51 标准复验**（瓶位更近，`side_up` 0.20→0.18，仍 200 mm guard）：
> 接近 19 臂段 / 92.8 s、右臂峰值 68 °C，5 s 保持手态稳定、无 fault，
> **用户目视确认“夹住了，保持稳定”**；回位 exit 0、rest 9.1 mrad；仍无抬升。
> 合手保持窗口触觉无变化；21:49:07 `module 7` 一次异常跳变（随后恢复），待查。
> 纯前向两次尝试均安全中止（`/lowstate`
> stale 1 s；手掌遮挡橙盖），不再真机测试。标准 prepare 命令见
> `docs/incidents.md` I-58/I-59/I-60。机器人当前栈停、右手健康闭合、右臂 52 °C、
> 视频 on；无需断电。
>
> **此前（2026-12-21 20:20，I-51..I-57；761 passed）**：前向 `h=0.115` 真机
> 已走到合手，但右手 `thumb_2` 触发保护（`mode=0, motorstate=512`）、中/食指
> 合空，未夹住瓶子；保护锁存需断电重启。现已加入手电机 `mode/motorstate`
> 故障检测（不再把故障报成 `grasped`）、合手 0.5 rad/s、`home_hands` fault
> exit 3、`return_right_arm.sh` 先刷新夹具再退出。**`--return-after-close`
> 已改为先开手释放再同栈 retrace，不携带物体**。开机后先只读确认右手 7 指
> `mode=1/motorstate=0`，再无接触开合自检、重新 `prepare`、展示数字并等明确
> 确认。详见 I-57 与 [hand-integration.md](hand-integration.md)。

> **最新（2026-12-19 20:15，I-49/I-50 复核）**：17:54 无回撤失败、同栈自动
> 回位成功；19:18 加 20 mm 目标回撤后两段下探成功但只推未抓（主因最终合手
> 点被回撤 20 mm）。已实现 `prepare --descent-retract-x`（回撤竖直下降 →
> 前移到原抓取目标 → 合手）和 `execute --return-after-close`（opt-in，同栈
> 回 rest）。另一 AI 增补 `--freeze-descent-correction`（opt-in，默认不启用）
> 与 C40 证据/清单；复核后已重建 `g1_moveit`、补全 execute 参数并修正交接
> rest/freeze 说明。全仓 **731 passed**；离线 C40 MuJoCo 抬升 72.3 mm，
> **尚未真机复测**。机器人当前在线但 preflight BLOCKED（`g1_arm_example`
> owner + boot rest 腕 roll ~126 mrad；不是 I-26）。按
> [c40-retest-checklist.md](c40-retest-checklist.md) 重新
> `prepare --sim-verify --pre-grasp-height 0.25 --descent-retract-x 0.04`，
> 展示数字并等明确确认后用完整 flags 执行。详见 I-47–I-50。

> **最新（2026-12-19 12:25，I-38）**：按宇树官方 G1 SDK
> （casing >85°C / winding >120°C；IM6014 页驱动板 >90°C / 绕组 >130°C）
> 复核热阈值：`arm_health` / `failure_recovery` 硬停改为 **85°C**、警告
> **70°C**；`execute` 默认软停 **80°C**、警告 **65°C**（旧 65/55、58/50）。
> 官方值是保护停机阈值，不是工作点；本系统取两路温度最大值，85°C 硬停
> 对 winding 仍保守 35°C。**618 passed**，`g1_moveit` 已重建。机器人
> 12:21 已关机；用户此前同意继续冷却并把桌+瓶整体再靠近 20–30 mm。
> **开机后先只读检查、重新测量、`prepare --sim-verify`、力矩/热预检，
> 展示数字并等明确确认后才 execute；不要复用 12:07 计划。** 详见 I-38。

截至 **2026-12-19 11:34**：I-27 修复首次真机复测（I-28）只完成到接近段
（guard 回退、健康/rest 门禁、自检通过），下探 Cartesian 91.43% 失败
（离线复现为开手 × live 瓶碰撞体；plan target 与 live 场景不一致），
自动回位因手臂遮挡相机、live scene HTTP 400 失败，肩 pitch 到 68°C；
停栈后继续升到 86°C，用户断电重启后右臂回到 rest。之后已做离线修复
（I-29，未真机复验）：遮挡自动回位回退缓存场景、下探默认严格漂移门禁 +
可选 `--live-target-correction`、接近 piece 复用降热、prepare guard 回退、
诊断 sidecar。**11:06 重测发现瓶/桌相对 10:17 移动 45.5 mm**，已生成新的
**18 cm pre-grasp** 计划；**11:12 按默认严格门禁执行一次（I-30）**：cp2
前因 live 瓶心偏 37.7 mm > 20 mm（`axis_source=body_known_radius`，
orange cap 未检出）安全中止，**自动回位真机成功**（18.85 s，回 rest
17.7 mrad），栈停、无过温、未抓取。之后 **I-31** 修复 live 瓶测量：
`--scene-frames` 默认 2→**5**（frames=2 丢失 orange_cap、退化 body fit，
cap 高 0.272 假值），并拒绝非 orange_cap 锚点/高度差 >30 mm；另修桌
guard 前沿（补到瓶足印 +20 mm）与 MuJoCo 回放合理性检查。**11:23 重测/
重规划**：瓶心 (0.33148,-0.00318)、18 cm 计划、接近 7 段/20.11 s、
下探 2 段/5.83 s、MuJoCo lift 76.6 mm、回放正常（615 passed）。**但瓶子
现在紧靠桌前沿**，用户已向桌内挪 **72 mm**；**11:27 重新 prepare**：
瓶心 (0.40380,-0.00709)、**20 cm** pre-grasp、接近 6 段/16.63 s、下探
2 段/4.82 s、MuJoCo lift 75.8 mm、回放正常、plan `3d2d2d5298b10880…`；
preflight start_state 偏差 10.2 mrad、唯一 BLOCKER 为内置
`g1_arm_example`。**11:30 首次执行（I-33）**因 frames=5 阻塞 HTTP 令
`/lowstate` stale 1.22 s，在任何接近动作前中止（自检通过、live 启动
orange_cap/dxy 1.3 mm、`actions=[]`）；失败回收确认右臂已在 rest。已修
`refresh_scene` 阻塞后等待新鲜 `/lowstate`（**616 passed**，已重建）。
**11:33 重新 prepare**：瓶心 (0.40290,-0.00702)、20 cm、接近 6 段/
16.64 s、下探 2 段/4.83 s、MuJoCo lift 73.8 mm、回放正常、plan
`eced759e3e00866a…`、start_state 11.4 mrad；**电量 52%**（47.7 V）。
**等待用户明确确认后才可重试**。当前机器人 services 全 on、栈停、右臂
rest（36.4 mrad）、双臂健康（46/51°C）、`current_pose`/`current_hands`
已刷新。目标修正暂不可信。细节见
[docs/fast-grasp.md](fast-grasp.md)、[docs/live-safety.md](live-safety.md)
和 I-28–I-31。

## 1. 新 AI 会话的最短启动提示词

把下面整段作为第一条指令：

```text
你是这个 G1 真机项目的操作者。先读取 AGENTS.md、docs/ai-quickstart.md、
docs/incidents.md、docs/moveit-plan.md、docs/live-safety.md，然后运行
./scripts/ai_preflight.sh。
只读优先；任何真机动作（启动/停止真机栈、向 /arm_sdk 或手爪发命令）都必须先
展示目标和数字，得到用户明确确认。当前若有 BLOCKERS，先汇报阻塞并给出处理
建议，不要绕过。需要规划时优先离线（ROS_DOMAIN_ID=77），不要在真机栈运行时
同时开 MoveIt 栈。先复述你看到的 preflight 结果，再开始任务。
```

## 2. 最常用的四条命令

```bash
# 1) 只读体检：栈、/arm_sdk 单一主人、机器人世界、夹具新鲜度、计划指纹、手碰髋
./scripts/ai_preflight.sh

# 2) 单元测试（必须带这个环境变量）
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q

# 2b) 只读臂健康（mode/温度/motorstate/rest 偏差；不发送任何命令）
./scripts/arm_health.sh

# 3) 离线规划与仿真回放（不接真机；终端 A / B 分别运行）
#    A:
set +u; source /opt/ros/humble/setup.bash; source install/setup.bash; set -u
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
ros2 launch g1_moveit g1_plan.launch.py rviz:=false right_hand:=real
#    B（同样 source 和 export 后）:
python3 tools/moveit_plan_staged.py
MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py --long-table \
    --render-dir tools/fixtures/staged_replay_current

# 4) 收尾：清姿态夹具，再做一次 preflight
python3 tools/save_pose.py
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh
```

离线栈启动大约需要 10 秒，看到 `You can start planning now!` 再跑规划。规划结束后
在终端 A 按 Ctrl-C；不需要用 `run_g1_moveit.sh stop` 收离线栈，但**跑真机栈前
必须确认离线栈已停**（`./scripts/run_g1_moveit.sh status` 会同时识别离线栈）。

## 2.5 重启后的快速抓取流程（2026-12-16 新增）

机器人重启后**不要复用旧计划**。先临时让出相机、在机器人上启动只读 live scene
服务（命令见 [docs/fast-grasp.md](fast-grasp.md)；AI 可以通过 `g1_exec` 启动），
然后在控制 PC 上：

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify
# 把打印的计划数字给用户看；得到明确确认后才运行：
./scripts/g1_grasp_session.sh execute --yes
# 若中止：execute 会自动回 handover rest 或停栈；相机/视频清理见 cleanup
./scripts/g1_grasp_session.sh cleanup
```

`prepare` 不发送手臂/手爪命令。`execute` 会校验计划/场景哈希，只关闭
`g1_arm_example`，启动一次真机栈，验证只有一个 `g1_trajectory` 发布 `/arm_sdk`，
做右肘 0.1 rad 去程/回程自检，再运行 `run_live_grasp`（保持 arm_sdk、每个臂段
前实时重规划）。启动前会先检查臂健康；失败时自动回 handover rest 后再停栈，
不健康则停栈并提示断电；成功结束会停栈并释放，默认不做抬升。手工失败收尾可用
`./scripts/recover_after_failure.sh [--dry-run]`。规划器在当前场景对 15 cm
pre-grasp 会因中间插值碰桌而拒绝，18 cm + 200 attempts 才成功；`prepare` 已带
候选高度/重试。

## 3. 真机测试的固定顺序

只有用户明确确认了**具体目标和数字**后才执行下面这段：

> 这里保留的是旧的 `run_staged_plan` 单段/回放验证路径。真正的抓取使用
> 2.5 的 `g1_grasp_session.sh` / `run_live_grasp`，不要用旧的静态逐步回放
> 代替新的逐段重规划。

```bash
./scripts/run_g1_moveit.sh status
# 期望 /arm_sdk 发布者为 0；非 g1_trajectory 的主人先按 AGENTS.md 处理
./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true auto_release_after:=20.0
./scripts/run_g1_moveit.sh status
ros2 topic info /arm_sdk --verbose   # 必须恰好 1 个发布者，且是 g1_trajectory

# 单关节：先 dry-run，再在确认数字后加 --yes
ros2 run g1_moveit execute_plan --group right_arm --delta right_elbow_joint=-0.10
# 分段回放：--through STEP 可以只跑到某一段；--return 原路返回（仅 dry-run 示例）
ros2 run g1_moveit run_staged_plan --through approach_closed_1 --return

# 真机执行第一步：先在机器人上启动只读 live scene service
#   /usr/bin/python3 /home/unitree/live_scene_server.py --host 192.168.123.164 --port 8765
# D435i 必须空闲；如果 video_hub_pc4 在推流，临时停它，结束后恢复（见 live-safety.md）。
# 执行命令必须带 --scene-url，且只用新鲜测量重建过的计划：
ros2 run g1_moveit run_staged_plan --through approach_closed_1 \
    --scene-url http://192.168.123.164:8765/scene --yes

./scripts/run_g1_moveit.sh stop
# 机器人上停 live scene service；若暂停过视频，恢复 video_hub_pc4
# 停栈后等释放完成，再刷新夹具并复检
python3 tools/save_pose.py
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh
```

多步序列**不要用默认的 `auto_release_after=5 s`**：计划里最长一段约 4.5 s，
张手服务还要约 3 s；新 live scene 检查每次约 2–4 s。单段可用 20 s，多步用
`auto_release_after>=60 s`。停止栈后要重新检查
MoveIt 状态：右臂的轨迹不会命令左臂，但 arm_sdk 交接/释放时左臂可能漂移，
曾把闭合左手带进左髋（I-14）。

## 4. 现在项目里新增的防线（据此操作）

- `moveit_plan_staged.py` 会：
  - 从当前 `bottle_scene.json` / `current_pose.json` 计算 target；旧
    `moveit_plan.json` 只提供 IK seeds，不再使用它的旧 target；
  - 检查**当前完整姿态**在 MoveIt 中有效，再开始规划；
  - 检查闭手/张开手的 pre-grasp 状态；
  - 默认用长/抬高桌 guard 规划，避开桌子右下角方向；
  - 把**完整 43 关节 start_state**写入计划（2026-12-16 14:41 计划已有）。
- `run_staged_plan` 会：
  - 要求计划嵌入的相机 scene 与当前 fixture 一致、测量不超过 180 s、桌面 guard
    余量不小于 5 mm（否则拒绝执行）；
  - 在动作前比较完整实时姿态和计划 `start_state`，并调用 MoveIt
    `/check_state_validity`；不一致或无效就拒绝发送；
  - 真机 `--yes`（非 `--recovery`）必须带 `--scene-url`；每个 arm step 前后
    做 live RGB-D 检查，动作期间 watcher 持续轮询，超限就取消 action；
  - 用 `MotionGuard` 监测 tracking error、关节速度、`tau_est` 和数据超时；
  - 仍然回放存好的分段轨迹，不在执行器内重新规划；只回放一段后必须停栈、重测、
    重规划，不能顺手接着跑计划里后面的段。
- `./scripts/ai_preflight.sh` 会额外做本地手–髋/腿/躯干间隙检查，能直接看到
  I-14 这类左臂漂移；它不能替代 MoveIt 的完整碰撞检查。
- `gravity_ff` 是默认关闭的双臂重力前馈（左右臂 15–28），不是增益。开启后仍只用 kp=60；
  实际验证见 AGENTS.md / docs/moveit-plan.md。

## 4.5 Agent 层（2026-12-16，只读）

`src/g1_agent` 是执行层之上的 Agent 层，当前只注册只读工具：

```bash
cd ~/Desktop/unitree_ws
PYTHONPATH=src python3 -m g1_agent tools          # 名字 / 类型 / 风险
PYTHONPATH=src python3 -m g1_agent inspect-plan   # 只读计划摘要
PYTHONPATH=src python3 -m g1_agent health         # preflight + 世界 + 计划偏差
```

`health` 会执行只读 preflight，可能因机器人不在线或 BLOCKERS 返回非 0。
当前 `SafetyGate` 拒绝所有 `MOTION`/`EMERGENCY` 工具，也没有注册动作工具；
世界快照标记 `live=false`，**不能**把这层当实时感知或执行器使用。完整设计、
扩展和后续实时闭环计划见 [docs/agent-architecture.md](agent-architecture.md)。

## 5. 文件地图（只记这些）

| 想看什么 | 文件 |
|---|---|
| 硬规则 / 当前状态 / 已踩过的坑 | [AGENTS.md](../AGENTS.md) |
| 真机事故全集（新事故追加，不改旧条目） | [docs/incidents.md](incidents.md) |
| MoveIt 离线规划、手势、分段计划 | [docs/moveit-plan.md](moveit-plan.md) |
| MuJoCo 哪些结论可信、哪些不可信 | [docs/mujoco.md](mujoco.md) |
| 当前姿态 / 手位 / 场景 | `tools/fixtures/current_pose.json`、`current_hands.json`、`bottle_scene.json` |
| 20:26 分段抓取计划（20:32 已执行到合手；手形变了，现已过期，不能重放） | `tools/fixtures/moveit_plan_staged.json` |
| 这次左臂恢复轨迹（仅供记录；姿态变了不能用） | `tools/fixtures/left_recovery_plan.json` |
| 离线规划工具 / MuJoCo 回放 / 实机分段回放 | `tools/moveit_plan_staged.py`、`tools/mujoco_play_staged.py`、`src/g1_moveit/staged_executor.py` |
| 单实例真机栈启停 | `scripts/run_g1_moveit.sh` |
| Agent 层结构 / 只读能力 / 安全门 / 后续动作前置条件 | [docs/agent-architecture.md](agent-architecture.md)、`src/g1_agent/README.md` |

## 6. 不要做

- 不要直接向 `/arm_sdk` 发命令，也不要绕过单实例检查；只走
  `run_g1_moveit.sh start|stop` 和仓库里的 action 工具。
- 不要把 `moveit_plan_staged.json` 的旧版本、`failed_grasp_plan.json` 或
  “姿态已经变了”的旧计划拿来重放。
- 不要提高 kp/kd；下垂用 `tau` 前馈。不要为了提高
  `max_excursion` 而改护栏；分段。
- 不要在规划场景里去掉桌子/瓶子，不要关碰撞检查。
- 不要在没给用户看过目标和数字之前动真机。
- 不要给 `g1_agent` 注册动作工具、把 `/arm_sdk` 暴露成通用工具，或修改
  `SafetyGate` 绕过只读模式；实时闭环完成前它只能是只读的。
- 测试前记得 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`。
