# AI 智能体快速上手（G1 真机项目）

这页是**操作路径**，不是安全规则的替代品。硬规则看
[AGENTS.md](../AGENTS.md)，真实事故看 [docs/incidents.md](incidents.md)。

## 0. 先做一件事

```bash
cd ~/Desktop/g1-real-robot-debug
./scripts/ai_preflight.sh
```

它只读，不启动栈、不发 `/arm_sdk`、不发手爪。退出码 **1** 或输出里有
`BLOCKERS` 时，先处理阻塞，**不要**启动真机或继续抓取。

> **2026-12-26 I-73 抓取复验成功**：SSH 打通后，19:19 裸 `execute --yes`
> 因未带 `--live-target-correction` 在约 5.3 mm 瓶心漂移下扑空；19:29 重新
> `prepare` 后按 I-69 完整配方复抓 `EXECUTE_OK`，两次 `loco_watch` 0 告警、
> 零踏步。当前标准 execute 配方必须带该 flag。详见
> [incidents.md](incidents.md) I-73。
>
> **2026-12-26 I-67 踏步风险（必读）**：两次 `run_g1_moveit.sh start` 整栈并发接入
> domain 0 后约 6–8 s，机器人腿突然原地踏步（我方未发 `/arm_sdk` 帧），用户
> 断电处置。单节点/静止对照不触发，整栈并发可复现；具体 DDS 消息未钉死，
> 2026-12-26 已加 RMW 默认护栏（I-71），但根因未确认、不等同修复。启栈前必读
> [leg-stepping-incident-2026-12-26.md](leg-stepping-incident-2026-12-26.md)，并按
> AGENTS 硬规则 14：另开终端常驻只读 `python3 tools/loco_watch.py`、用户在场、
> 周围清空、有断电预案。**2026-12-26 晚 I-68 复核**：成功参数启栈 + 右肘 0.1 rad
> 自检未复现踏步；历史 16 次成功也同为 5 节点并发，根因仍未定、错峰启动未验证。
> 下面保留 I-67 之前的抓取记录。
>
> **上一条（2026-12-24 14:30，I-64/I-65/I-66）**：当前抓取标准 = **0° 竖直手掌 +
> 8.5 cm 抓高 + 拇指延后 1.0 s**（前向+侧向接近）。12-24 14:20 / 14:28 两次
> 真机 `EXECUTE_OK`（瓶心 `(0.37893,0.00362)` / `(0.38121,0.01623)`，接近
> 10 段 59.0/55.8 s，5 s 保持健康，回 rest 9.5/9.1 mrad），用户确认“可以的，
> 还不错”并录像；只抓不抬升。0°/8.5 cm 要求瓶位 **x≲0.39 m**。I-64 分阶段
> 合手还修了 `hand_close_thumb_delay:=1` 的启动类型崩溃；`prepare --sim-verify`
> 现在会按同一 `--close-thumb-delay` 预演。历史状态见
> [status-log.md](status-log.md)，细节见 [incidents.md](incidents.md) I-64/I-65/I-66。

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
服务（命令见 [docs/fast-grasp.md](fast-grasp.md)；任何 AI 可以用
`./scripts/robot_ssh.sh`，见 [docs/robot-ssh.md](robot-ssh.md)），然后在控制 PC 上：

当前标准（0°/8.5 cm/拇指延后 1.0 s；省略 flags 会退回旧 30°/10 cm 默认）：

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify --forward-approach \
  --side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0.0 \
  --grasp-height-above-table 0.085 --approach-down-deg 0 --close-thumb-delay 1.0
# 把打印的计划数字给用户看；得到明确确认后才运行：
./scripts/g1_grasp_session.sh execute --yes \
  --forward-stage-checkpoints --scene-timeout 10 --close-thumb-delay 1.0 \
  --gravity-waist --live-target-correction --live-table-angle-tol-deg 4.0 \
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 --return-attempts 2 \
  --return-after-close --post-run-hold-s 5
# 若中止：execute 会自动回 handover rest 或停栈；相机/视频清理见 cleanup
./scripts/g1_grasp_session.sh cleanup
```

`--close-thumb-delay` 在 execute 里省略时继承 prepare 的 preview 值；显式不同
值会告警。温度门禁用默认 per-channel 70/78、85/95；boot rest 偏大时才加
`--handover-rest-tolerance 0.14`。瓶位 x≳0.40 m 时 0°/8.5 cm 不可达（I-66），
需挪瓶或改 8–10° 倾角。

`prepare` 不发送手臂/手爪命令。`execute` 会校验计划/场景哈希，只关闭
`g1_arm_example`，启动一次真机栈，验证只有一个 `g1_trajectory` 发布 `/arm_sdk`，
做右肘 0.1 rad 去程/回程自检，再运行 `run_live_grasp`（保持 arm_sdk、每个臂段
前实时重规划）。启动前会先检查臂健康；失败时自动回 handover rest 后再停栈，
不健康则停栈并提示断电；成功结束会停栈并释放，默认不做抬升。手工失败收尾可用
`./scripts/recover_after_failure.sh [--dry-run]`。`prepare` 目前固定尝试
25 cm pre-grasp + 200 attempts + 200 mm approach guard；规划器对新瓶位的
`q_g` IK 失败会直接报错（例如瓶位太远时 0°/8.5 cm 差 20 mm），需挪瓶或调
倾角/抓高。

## 3. 真机测试的固定顺序

只有用户明确确认了**具体目标和数字**后才执行下面这段：

> 这里保留的是旧的 `run_staged_plan` 单段/回放验证路径。真正的抓取使用
> 2.5 的 `g1_grasp_session.sh` / `run_live_grasp`，不要用旧的静态逐步回放
> 代替新的逐段重规划。

> **2026-12-26 I-67**：启动 `run_g1_moveit.sh start` 前必须按 AGENTS 硬规则 14
> 另开终端运行只读 `python3 tools/loco_watch.py`，确认用户在场、周围清空、
> 有断电预案；不得无准备复现整栈启动。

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
  - 通过共享 `tools/grasp_limits.py` 校验抓高/倾角：抓高 [0.08, 0.13] m，
    倾角 [0, 30]°，`h<0.10` 必须 `<=5°`（I-65/I-66；先报倾角错再报抓高错）；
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
cd ~/Desktop/g1-real-robot-debug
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
| 当前分段计划（每次 prepare 覆盖；2026-12-24 14:26 h=0.085/0°；过期不能重放） | `tools/fixtures/moveit_plan_staged.json` |
| 历史状态（2026-12-14 — 12-23，从 AGENTS 拆出） | [docs/status-log.md](status-log.md) |
| 左臂恢复轨迹（历史，仅供记录） | `tools/fixtures/left_recovery_plan.json` |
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
- 不要在未运行 `tools/loco_watch.py`、用户不在场或没有断电预案时启动真机整栈
  （I-67）；不要无准备复现腿部踏步。
- 不要给 `g1_agent` 注册动作工具、把 `/arm_sdk` 暴露成通用工具，或修改
  `SafetyGate` 绕过只读模式；实时闭环完成前它只能是只读的。
- 测试前记得 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`。
