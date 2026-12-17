# Arm SDK 交接与回位安全：这次事故的经验

这是一个操作手册，不是新的策略。事故细节见
[docs/incidents.md](incidents.md) I-22/I-23；硬规则见 [AGENTS.md](../AGENTS.md)。

## 一句话结论

**昨天 2.049 rad 的停止不是“轨迹太慢”触发的，而是非休息位 fresh `/arm_sdk`
交接时，内置控制器在 weight ramp 期间把手臂拉回 rest。** 轨迹速度本身不是
原因；安全停止检测的是跟踪误差。现在的做法是：**只从 rest 启栈；非休息位
的手臂回位必须留在同一个已经 engaged 的栈里。**

## 现象与根因

- 2026-12-16 慢速回位计划第一段只要求右腕 roll 从 1.9216 → 1.6272 rad
  （0.294 rad），但 MotionGuard 报 2.049 rad，手臂已回到 rest 附近。
- `/arm_sdk` 用 `motor_cmd[29].q` 作为 weight。ramp 0→1 时内置控制器仍占
  一部分权重；当手臂不在内置 rest 姿态，它的 rest 目标会在 ramp 早期把手臂
  拉走。慢速 weight ramp 给了它更多时间。
- 原实现还有一个放大器：ENGAGING 期间每个 tick 把 `target` 设成当前
  measured，于是 arm_sdk 反而“跟随”内置控制器把手臂带离起点。
- 安全停止后 `request_release()` 会把手臂交回内置控制器；停栈又放大回落。
  这部分已改为 cancel 时 `request_hold()`，并禁用该次保持的自动释放。

## 现在代码做了什么

- `src/g1_moveit/trajectory.py`
  - 交接期间固定一个 `_engage_hold` 目标（轨迹 t=0），不再跟随 measured。
  - `request_hold()`：取消/安全停止时保持当前实测姿态，不再 release。
  - **硬门禁**：weight<1 的新交接目标在进入 commander/发任何帧前检查全部
    arm_sdk 关节（腰 + 左右臂）。任一关节离内置 rest 超过
    `handover_rest_tolerance`（默认 **0.10 rad**）就拒绝：
    action 返回 `INVALID_GOAL`，没有 weight ramp、没有轨迹帧。
  - 同一已 engaged（weight=1）的栈后续动作不受门禁影响。
- 默认 rest 参考在 `DEFAULT_HANDOVER_REST_Q`，取自 2026-12-17 重启后的实测
  姿态；容差已暴露到节点参数和 `g1_moveit` / `g1` / `g1_real` launch。
  **如果机器人内置 rest 姿态变了，需要更新这张表，不要只调大容差。**
- `tools/grasp_session.py`：执行失败默认保留真机栈并保持当前姿态，默认
  `--auto-release-after=0`；`--stop-stack-on-failure` 才是旧的自动停栈行为。
- 安全阈值没有放宽：tracking 0.20 rad 持续 0.30 s、速度 0.8 rad/s 等
  MotionGuard 默认值不变。

## 真机验证结果（2026-12-17）

| 场景 | 起点/条件 | 结果 |
|---|---|---|
| 0.02 测试容差拒绝 | 右肘距 rest 0.050 rad | `error_code=-1`，右臂保持 0.93354 rad |
| 默认 0.10 接受 | 右肘距 rest 0.050 rad，+0.05 rad 慢速回位 | `error_code=0`，0.93354 → 0.97374 |
| 默认 0.10 拒绝 | 右肘距 rest 0.156 rad，fresh 栈 | `error_code=-1`，保持 0.82794 rad |
| 受控恢复 | 用 0.20 测试容差重启，从 0.8279 回 rest | `error_code=0`，最终约 0.9758 rad |
| **同一 engaged 栈完整慢速回位** | 起点 0.9759，rest 0.98375 | 0.9758 → **0.69365**（3.0 s）→ 保持 **2 s** → **0.98375**（7.5 s），三段均 `error_code=0` |

同一栈那次 MotionGuard 跟踪峰值最大 **0.025 rad**（限值 0.18 rad）；之前
fresh 失败的 0.69365 保持段，这次跟踪峰值 **0.013 rad**。全仓测试
**352 passed**（门禁单测覆盖 rest 接受、手臂/腰偏离拒绝、容差边界）。

测试日志和夹具全部在 `tools/fixtures/`：
`handover_test_2026-12-17_*`、`guard_test_2026-12-17_*`、
`default_accept_test_2026-12-17_*`、`default_reject_test_2026-12-17_*`、
`same_stack_return_2026-12-17_*` 和 `same_stack_return_plan.json`。

## 操作规则

1. **fresh 栈必须从 rest 起。** 启动前确认手臂在 rest 附近，否则第一个
   目标会被硬门禁拒绝；不要用调大容差绕过正常流程。
2. **不要在非休息位停栈。** 回位/重试留在同一个 engaged 栈内；如果中途
   安全停止，**不要执行 `run_g1_moveit.sh stop`**，先检查并保持当前姿态，
   后续动作仍在同一栈内完成。
3. **失败时保持，不要释放。** `run_staged_plan` 停止后会 cancel，新代码
   会 `request_hold()`；外层会话也不会自动停栈。直接 stop 仍会显式释放，
   所以失败后不能立刻 stop。
4. **回到 rest 再停栈。** 正常结束前用受控慢速动作把手臂收回 rest，再停栈、
   刷新 `save_pose.py` / `save_hand_state.py`，恢复 `g1_arm_example`。
5. **恢复测试容差只用于受控恢复。** 本次 0.20 只是为了让门禁测试后的手臂
   不至于卡住；不是正常启动参数，也不能当作长期绕过。
6. **重复动作先看数字。** 真机目标/速度一定要先给用户确认，尤其是从
   non-rest 开始的动作。

## 尚未验证 / 剩余限制

- 原始 pre-grasp 场景约 **2.049 rad、46 s** 的完整 7 段回位还没有重跑。
  这次验证的是同一失败起点（0.69365 rad）和同一“保持 + 慢速回位”结构的
  较短版本；两者共用同一个根因和修复。
- “weight=0 时立即置 1”或极快 ramp 的接管方案没有真机验证；当前门禁的
  策略是**直接禁止非休息位 fresh 交接**，不是让它变得可用。
- 硬门禁的 rest 参考是固定表（2026-12-17 重启姿态）；如果机器人站立姿态
  或内置 rest 目标变化，可能会误拒正常启动。先更新 rest 参考，再考虑
  容差。
- 门禁只检查 weight<1 的交接；一旦 weight=1，同一栈内的动作由
  MotionGuard 和计划/场景检查负责。不要因为过了门禁就无视运行期保护。
- 当前机器人（2026-12-17 14:24 之后）：真机栈已停、`g1_arm_example` 开启、
  `/arm_sdk` 由内置发布者占用；右臂约 **0.9811 rad**（rest 0.98375），
  视频保持开启，没有有效抓取计划。
