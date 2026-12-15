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

截至 **2026-12-15 20:33**：20:32 右臂抓取测试已执行到合手，用户确认**瓶子确实
抓住了**；但桌子被用户移动过，程序仍用 20:25 的静态场景和离线轨迹，无法实时
适应环境变化。执行后手形/姿态变化，20:26 的 `start_state` 已过期，当前没有可
重放的计划。真机栈/离线栈都停着，`/arm_sdk` 发布者为 0。下一步必须改成实时
场景更新 + 闭环反馈；**真机动作前仍要先展示目标和数字并等确认。**

## 1. 新 AI 会话的最短启动提示词

把下面整段作为第一条指令：

```text
你是这个 G1 真机项目的操作者。先读取 AGENTS.md、docs/ai-quickstart.md、
docs/incidents.md、docs/moveit-plan.md，然后运行 ./scripts/ai_preflight.sh。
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
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q

# 3) 离线规划与仿真回放（不接真机；终端 A / B 分别运行）
#    A:
set +u; source /opt/ros/humble/setup.bash; source install/setup.bash; set -u
export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
ros2 launch g1_moveit g1_plan.launch.py rviz:=false right_hand:=real
#    B（同样 source 和 export 后）:
python3 tools/moveit_plan_staged.py
MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py --render-dir tools/fixtures/staged_replay

# 4) 收尾：清姿态夹具，再做一次 preflight
python3 tools/save_pose.py
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh
```

离线栈启动大约需要 10 秒，看到 `You can start planning now!` 再跑规划。规划结束后
在终端 A 按 Ctrl-C；不需要用 `run_g1_moveit.sh stop` 收离线栈，但**跑真机栈前
必须确认离线栈已停**（`./scripts/run_g1_moveit.sh status` 会同时识别离线栈）。

## 3. 真机测试的固定顺序

只有用户明确确认了**具体目标和数字**后才执行下面这段：

```bash
./scripts/run_g1_moveit.sh status
# 期望 /arm_sdk 发布者为 0；非 g1_trajectory 的主人先按 AGENTS.md 处理
./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true auto_release_after:=20.0
./scripts/run_g1_moveit.sh status
ros2 topic info /arm_sdk --verbose   # 必须恰好 1 个发布者，且是 g1_trajectory

# 单关节：先 dry-run，再在确认数字后加 --yes
ros2 run g1_moveit execute_plan --group right_arm --delta right_elbow_joint=-0.10
# 分段回放：--through STEP 可以只跑到某一段；--return 原路返回
ros2 run g1_moveit run_staged_plan --through approach_closed_1 --return

./scripts/run_g1_moveit.sh stop
# 停栈后等释放完成，再刷新夹具并复检
python3 tools/save_pose.py
python3 tools/save_hand_state.py
./scripts/ai_preflight.sh
```

多步序列**不要用默认的 `auto_release_after=5 s`**：计划里最长一段约 4.5 s，
张手服务还要约 3 s。用 `auto_release_after>=20 s`。停止栈后要重新检查
MoveIt 状态：右臂的轨迹不会命令左臂，但 arm_sdk 交接/释放时左臂可能漂移，
曾把闭合左手带进左髋（I-14）。

## 4. 现在项目里新增的防线（据此操作）

- `moveit_plan_staged.py` 会：
  - 检查**当前完整姿态**在 MoveIt 中有效，再开始规划；
  - 检查闭手/张开手的 pre-grasp 状态；
  - 把**完整 43 关节 start_state**写入计划（当前 20:26 计划已有；旧 19:56
    文件已作废）。
- `run_staged_plan` 会：
  - 在动作前比较完整实时姿态和计划 `start_state`，并调用 MoveIt
    `/check_state_validity`；不一致或无效就拒绝发送；
  - 只回放存好的分段轨迹，不做重新规划；不做 MoveIt 碰撞规划。
- `./scripts/ai_preflight.sh` 会额外做本地手–髋/腿/躯干间隙检查，能直接看到
  I-14 这类左臂漂移；它不能替代 MoveIt 的完整碰撞检查。
- `gravity_ff` 是默认关闭的右臂重力前馈，不是增益。开启后仍只用 kp=60；
  实际验证见 AGENTS.md / docs/moveit-plan.md。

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

## 6. 不要做

- 不要直接向 `/arm_sdk` 发命令，也不要绕过单实例检查；只走
  `run_g1_moveit.sh start|stop` 和仓库里的 action 工具。
- 不要把 `moveit_plan_staged.json` 的旧版本、`failed_grasp_plan.json` 或
  “姿态已经变了”的旧计划拿来重放。
- 不要提高 kp/kd；下垂用 `tau` 前馈。不要为了提高
  `max_excursion` 而改护栏；分段。
- 不要在规划场景里去掉桌子/瓶子，不要关碰撞检查。
- 不要在没给用户看过目标和数字之前动真机。
- 测试前记得 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`。
