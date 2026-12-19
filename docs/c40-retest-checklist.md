# C40 真机复测清单（打印/逐项确认用）

> **交接提示（给接手的 AI / 人）**：本清单对应的**所有代码改动均已提交**
> （`24cf3c8`/`7a3a7dc`/`eae0287`/`7958703`），全仓 **729 passed**。本次会话
> 全程**纯离线 + 只读体检，未连接真机、未发任何 `/arm_sdk`/手爪命令**。
> **当前真机状态是 BLOCKED（见阶段 0 的 ⚠ 接手必读）**：右臂停在非 rest 位，
> 需人在场先受控回 rest，preflight 转 READY 后才可执行。不要跳过阶段 0。

> **性质**：这是一次**有风险的真机抓取动作**，不是自动闭环。机器人当前
> （2026-12-19 19:35）断电重启后离线。所有步骤必须**人工在场**、逐项确认；
> 任何一项不满足就停，不绕过门禁、不复用旧计划/场景。
> 依据：[AGENTS.md 硬规则](../AGENTS.md)、[I-47/I-48/I-49](incidents.md)、
> [fast-grasp.md「C40 复测步骤」](fast-grasp.md)。

日期 / 操作者 / 电池 %：______________________________________________

---

## 阶段 0 — 开机前（只读）

- [ ] 机器人已开机、有线 `enp7s0f1` 有 carrier（无线场景另按 fast-grasp）
- [ ] `./scripts/ai_preflight.sh` 退出码 0、输出无 `BLOCKERS`
- [ ] `./scripts/arm_health.sh`：右臂在 handover rest、双臂温度无告警
- [ ] 右肩/右腕温度记录：j22 _____ °C / j23 _____ °C（偏高则先冷却，不带病执行）
- [ ] 电池 ≥ 50%；低于则先充电/换电
- [ ] 确认 `g1_arm_example` 是唯一 owner blocker 且将由 execute 自动关闭
- [ ] 现场无人在臂工作半径内、急停可达、视频录制已开

**Go/No-Go（阶段 0）**：____________  若 No-Go，停在此处，不进入阶段 1。

> **⚠ 接手必读 — 2026-12-19 19:59 现场实测（AI 只读检查，未发任何命令）**
>
> 当时机器人已上电、`enp7s0f1 carrier=1`、`/ros_bridge` 在线、29 关节 +
> 双手可见、温度正常（左 42°C / 右 47°C），**但 `ai_preflight.py` 判
> `VERDICT: BLOCKED`**，两个 blocker：
>
> 1. **`/arm_sdk` 有 owner**（`_CREATED_BY_BARE_DDS_APP_`）而 `run_g1_moveit.sh`
>    报告无栈。该标记 = 机器人开机内置的 **`g1_arm_example`**，不是手柄
>    （用户关手柄后复查仍在）。此项属**已知、execute 会自动关闭**的低风险
>    blocker；**但仅当右臂已回 rest 时才允许走到那一步**。
> 2. **右臂偏离 handover rest 126.5 mrad**（`right_wrist_roll_joint`），
>    `at_rest=False`，且无栈在跑 —— **I-26 事故模式**。这是当前真正的
>    拦路虎：从非 rest 位直接起新栈有保护掉落/过温风险。
>
> **处置路径（需人在场，AI 不得自行执行任一步）**：
> - 目视确认右臂是否悬在半空/非自然下垂位；
> - 先正常停机让其冷却、mode 恢复，再**受控回到 handover rest**；
> - 重新 `./scripts/ai_preflight.sh`，确认右臂 `at_rest=True`、`rest_dev`
>   回到 ~10–20 mrad，VERDICT 变为可接受（仅剩 owner blocker）后再进阶段 1。
>
> **接手 AI 的硬约束**：在 preflight 从 BLOCKED 变为 READY 之前，不得起栈、
> 不得发 `/arm_sdk`/手爪命令、不得 prepare/execute。不得通过关掉 blocker
> 输出或复用旧计划来"绕过"这一关。

---

## 阶段 1 — 相机让出 + 只读 live scene（机器人侧）

- [ ] `python3 tools/robot_services.py switch video_hub_pc4 off`
- [ ] `/usr/bin/python3 /home/unitree/live_scene_server.py --host <机器人IP> --port 8765 --known-radius 0.0332`
- [ ] `curl <机器人IP>:8765/health` 返回 `protocol_version=2` 且源码 hash 与控制端一致
- [ ] 控制端 `prepare` 中橙盖锚点 `axis_source=orange_cap`（非 body-fit）

**Go/No-Go（阶段 1）**：____________

---

## 阶段 2 — 重新 prepare（只读，不发手臂命令）

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify \
    --pre-grasp-height 0.25 --descent-retract-x 0.04
```

把打印数字填入下表并与用户核对（**瓶心/场景变了就重新 prepare**）：

| 项 | 本次读数 | 核对点 |
|---|---|---|
| 瓶心 xy | ( ______ , ______ ) | 与上次相比移动量 _____ mm |
| 橙盖锚点 | orange_cap / 高度差 _____ mm | 必须 orange_cap、差 ≤30 mm |
| pre-grasp 高 | 25 cm | 视线间隙足够 |
| descent 回撤 | 40 mm（C40） | `target_retract_x_m=0` |
| plan artifact | ________________ | 新生成，非旧计划 |
| MuJoCo 抬升 / tilt | _____ mm / _____ ° | 参考 72.3 / 22.4，合理窗口内 |
| preflight BLOCKERS | 无 / 有：________ | 必须为可接受的唯一 owner blocker |
| start_state 偏差 | _____ mrad | 小 |

- [ ] 已把上表展示给用户，得到**明确确认**

**Go/No-Go（阶段 2）**：____________

---

## 阶段 3 — 执行（一次，用户确认后）

```bash
./scripts/g1_grasp_session.sh execute --yes \
    --live-target-correction --freeze-descent-correction \
    --return-after-close
```

- [ ] 确认三个 flag 都在：`--live-target-correction`（修正生效）、
      `--freeze-descent-correction`（锁定首测，不追被推走的瓶子）、
      `--return-after-close`（同栈回 rest）
- [ ] 理解：两个 flag 缺一即退回旧的"追瓶子"行为；`--return-after-close`
      会**带着可能抓住的物体一起回位**，合手后先目视确认再决定是否要它
- [ ] 执行期间监视：自检 → 接近 checkpoint → q_pre → 张手 → 竖直下探 →
      前移 → 合手 → 回位，任一步温度/漂移/超时触发即由栈安全中止
- [ ] 记录右臂峰值温度 _____ °C（接近 85 硬停则本次后必须停机冷却）

**执行结果**：抓住 / 只碰未抓 / 中止（画出结果）：______________________

---

## 阶段 4 — 收尾（无论成败）

- [ ] `./scripts/g1_grasp_session.sh cleanup`（停相机服务、恢复视频）
- [ ] `./scripts/ai_preflight.sh` 复查：右臂 rest、温度、owner
- [ ] 若失败且手臂非 rest：`./scripts/return_right_arm.sh` 原路 retrace，
      刷新 `current_pose.json` / `current_hands.json` 后再 preflight
- [ ] 若过热或非 rest 残留未清，**不得开始下一次尝试**
- [ ] 把本次日志/数字记入 `docs/incidents.md`（延续 I-49 之后）并更新状态块

**收尾完成确认**：____________
