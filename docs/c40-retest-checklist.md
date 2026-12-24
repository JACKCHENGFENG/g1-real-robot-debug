# C40 真机复测清单（打印/逐项确认用）

> **HISTORICAL（2026-12-21 起不再是当前标准；2026-12-24 再次确认）**：本页是
> 2026-12-19 的 C40（`--descent-retract-x` / retract-then-forward）复测清单，
> 仅保留作历史参考。后续方案：2026-12-21 混合方案（I-58/I-59），2026-12-23
> 15°/10 cm + 分阶段合手（I-64/I-65），**当前标准 = 2026-12-24 的 0° 竖直手掌 +
> 8.5 cm + 拇指延后 1.0 s（I-66）**，见 [fast-grasp.md](fast-grasp.md) 与
> [incidents.md](incidents.md) I-64/I-65/I-66。本页的 execute flags 缺少
> `--forward-stage-checkpoints`、`--close-thumb-delay 1.0`、`--post-run-hold-s 5`，
> **不要照抄执行**。

> **交接提示（给接手的 AI / 人）**：原离线工作见 `24cf3c8`/`7a3a7dc`/
> `eae0287`/`7958703`；复核后已补 `g1_moveit` 重建、完整 execute 参数、
> 清单修正与 freeze 使用说明。全仓 **731 passed**；`g1_moveit` 已重建，
> 安装版 `ros2 run g1_moveit run_live_grasp --help` 已确认含
> `--freeze-descent-correction`。原会话只做了**只读体检**（读 `/lowstate`/
> preflight，未起栈、未发 `/arm_sdk`/手爪/相机切换命令）。
> **当前（2026-12-19 20:10 左右）机器人已在线但 preflight 仍 BLOCKED**；
> 按阶段 0 的“⚠ 接手必读”处理清楚前，不得 prepare/execute。

> **性质**：这是一次**有风险的真机抓取动作**，不是自动闭环。所有步骤必须
> **人工在场**、逐项确认；任何一项不满足就停，不绕过门禁、不复用旧计划/场景。
> 依据：[AGENTS.md 硬规则](../AGENTS.md)、[I-47/I-48/I-49](incidents.md)、
> [fast-grasp.md「C40 复测步骤」](fast-grasp.md)。

日期 / 操作者 / 电池 %：______________________________________________

---

## 阶段 0 — 开机前（只读）

- [ ] 机器人已开机、有线 `enp7s0f1` 有 carrier（无线场景另按 fast-grasp）
- [ ] `./scripts/ai_preflight.sh`：除已知 `/arm_sdk` owner 外的 blocker 已处理
- [ ] `./scripts/arm_health.sh`：双臂 healthy、mode=1、motorstate=0、温度无告警
- [ ] 右臂目视在**自然 boot rest**（无悬空/非自然下垂/自碰撞）；记录腕 roll 偏差 _____ mrad
- [ ] 若右臂仅 boot rest 腕 roll 偏置（约 0.10–0.14 rad）：已向用户说明，并显式使用 `--handover-rest-tolerance 0.14`（≤0.20）；否则先受控回 rest，不得起栈
- [ ] 右肩/右腕温度记录：j22 _____ °C / j23 _____ °C（偏高则先冷却，不带病执行）
- [ ] 电池 ≥ 50%；低于则先充电/换电
- [ ] 确认 `g1_arm_example` owner 是已知项、将由 execute 自动关闭（不是手柄）
- [ ] 现场无人在臂工作半径内、急停可达、视频录制已开

**Go/No-Go（阶段 0）**：____________  若 No-Go，停在此处，不进入阶段 1。

> **⚠ 接手必读 — 2026-12-19 20:10 左右现场（只读，AI 未发任何命令）**
>
> 机器人已上电、`enp7s0f1 carrier=1`、`/ros_bridge` 在线、29 关节 + 双手
> 可见，温度正常（左 42–44°C / 右 47–48°C）；双臂 healthy、mode=1、
> motorstate=0。`ai_preflight.py` 仍报 `VERDICT: BLOCKED`，两个 blocker：
>
> 1. **`/arm_sdk` 有 owner**（`_CREATED_BY_BARE_DDS_APP_`）而栈未运行：
>    开机内置的 **`g1_arm_example`**，不是手柄；`execute` 会自动关闭它，
>    属于已知低风险项（但只有右臂状态可接受时才允许走到启动栈这一步）。
> 2. **右臂偏离 handover rest 约 126 mrad**（`right_wrist_roll_joint`）。
>    这是开机自然 rest 的腕 roll 偏置，**不是 I-26 事故模式**（I-26 是
>    mode=0 / 悬空 / 过温 / 高扭矩保持）；当前无悬空、无故障。
>
> **处置路径（需人在场）**：
> - 目视确认右臂处于自然 rest、无悬空/自碰撞、温度正常；若异常，停止，
>   先受控回 rest 或断电冷却；
> - 若确认只是 boot rest 腕 roll 偏置，**不要反复断电重启**祈望降回 0.10；
>   本次显式使用 `--handover-rest-tolerance 0.14`（execute 与前置 rest 门禁
>   共用同一容差，上限 0.20；19:18 已用 0.12 真机验证过这条路径）；
> - 若右臂无法满足上述检查，preflight 不会 READY，**不得 prepare/execute**，
>   不得关掉 blocker 输出或复用旧计划绕过。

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
| 右臂 rest 偏差 / 容差 | _____ mrad / 0.14 rad | 仅 boot rest 腕 roll 偏置；异常则停 |
| preflight BLOCKERS | 无 / 有：________ | 允许已知 owner；右臂异常不得放行 |
| start_state 偏差 | _____ mrad | 小 |

- [ ] 已把上表展示给用户，得到**明确确认**

**Go/No-Go（阶段 2）**：____________

---

## 阶段 3 — 执行（一次，用户确认后）

```bash
./scripts/g1_grasp_session.sh execute --yes \
    --gravity-waist --live-target-correction \
    --live-table-angle-tol-deg 4.0 --live-scene-anchor-grace-s 20 \
    --checkpoint-tolerance 0.08 --return-attempts 2 \
    --handover-rest-tolerance 0.14 \
    --arm-casing-temperature-warn 70 --arm-casing-temperature-stop 78 \
    --arm-winding-temperature-warn 85 --arm-winding-temperature-stop 95 \
    --return-after-close
```

- [ ] 确认上述完整参数都在（I-45/I-47 真机验证过的基础 flags，加上本次
      `--live-target-correction`、`--handover-rest-tolerance 0.14`、
      `--return-after-close`）
- [ ] **`--freeze-descent-correction` 默认不启用**：只有首次下探测量被确认
      是遮挡/离群造成的假位移时才考虑；瓶子真被推动时，跟随 live 修正才保持
      “目标相对瓶子”的正确偏移；冻结首测可能让手在错误位置合手。若确需启用，
      必须在命令中显式列出并记录原因
- [ ] 理解 `--return-after-close`：合手成功后**在 `--post-run-hold-s`（默认
      2 s）后自动在同一 engaged 栈回 rest**；要保留抓取姿态目视检查就**不要**
      加它（但成功后停栈会留下非 rest 手臂）。I-56 起回位**先开手释放**，
      再沿反向 retrace 路径回 rest，**不携带物体**；若手电机保护/未 home，
      `home_hands` 会报错但臂仍尽量回 rest（I-57）
- [ ] 执行期间监视：自检 → 接近 checkpoint → q_pre → 张手 → 竖直下探 →
      前移 → 合手 → 回位，任一步温度/漂移/超时触发即由栈安全中止
- [ ] 记录右臂峰值温度 _____ °C（接近 85 硬停则本次后必须停机冷却）

**执行结果**：抓住 / 只碰未抓 / 中止（画出结果）：______________________

---

## 阶段 4 — 收尾（无论成败）

- [ ] `./scripts/g1_grasp_session.sh cleanup`（停相机服务、恢复视频）
- [ ] `./scripts/ai_preflight.sh` 复查：右臂 rest、温度、owner
- [ ] 若失败且**栈仍 engaged、手臂非 rest**：`./scripts/return_right_arm.sh`
      原路 retrace，刷新 `current_pose.json` / `current_hands.json` 后再 preflight
- [ ] 若栈已停且手臂非 rest：不能再从非 rest 位强起新栈（I-23）；确认无悬空/
      异常后按 I-47 经验断电重启让手臂回 boot rest，或按 `g1_arm_example`/
      内置动作的实际状态处理；不得长时间无控制器保持
- [ ] 若过热或非 rest 残留未清，**不得开始下一次尝试**
- [ ] 把本次日志/数字记入 `docs/incidents.md`（延续 I-49 之后）并更新状态块

**收尾完成确认**：____________
