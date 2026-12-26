# 历史状态日志（2026-12-14 — 2026-12-23；2026-12-26 I-73 补录）

> 本文件由 `AGENTS.md` 拆分而来，保留原始状态块内容（未改写）。
> 当前状态看 `AGENTS.md` 顶部“最新”与 `docs/incidents.md`；
> 2026-12-24 起的记录在 `docs/incidents.md` I-64/I-65/I-66（12-24）及
> I-69–I-73（12-26）与 `AGENTS.md` 的“最新/当前状态”；本文件不重复维护这些
> 长状态块。I-73 是 SSH 打通后的抓取复验（首抓裸 `execute` 扑空，完整配方
> 带 `--live-target-correction` 复抓成功）。
> 新增历史条目请追加到本文件末尾，不要把长状态块再塞回 `AGENTS.md`。

---

## 一、原 `AGENTS.md` 顶部“最新/此前”状态块（2026-12-14 — 2026-12-23）

> **最新（2026-12-23 20:30，I-62/I-63：pre-grasp 分支翻转导致横移失败；分支连续性修复后 4 检查点完整抓取成功，用户目视确认夹稳；785 passed）**：
> - **19:57 失败（I-62）**：新测量瓶心 `(0.43235, 0.01836)`；4 检查点接近
>   **11 臂段 / 62.2 s**、`q_pre` 残差 48.9 mrad、右臂峰值 65 °C；但前向
>   pre-grasp 分支评分只看“肩 roll 离 rest 最近”，选了 `random_55`
>   （肩 roll +0.025、腕 roll **−1.322**），放弃了几乎等同 12-22 成功分支的
>   `random_34`（−0.833 / +1.446）；张手 Cartesian 终点与初始 `q_g` 差
>   **2.35 rad**（成功三次为 0.50–0.87）并覆盖 `q_g`；live `descent_side`
>   后落入新 nullspace，横移重规划 **187 点 / 6 段**，第 1 段约 1.9 s 时右肩
>   roll 跟踪 **0.238 rad > 0.200** 触发 MotionGuard 停止；**未合手**；自动
>   回位 rest 8.0 mrad、栈停、视频恢复。事后重测瓶位移动 17.8 mm（可能被
>   张手横移/回位碰到）。
> - **修复**：`grasp_offsets.forward_branch_comfort()` 在肩 roll 项外加入与
>   初始 `q_g` 的腕 roll/肩 yaw 连续性惩罚（0.20 / 0.10）；
>   `moveit_plan_staged.py --max-descent-nullspace-dev` 默认 **1.2 rad** 拒绝
>   分支不连续；新增单测，全仓 **785 passed**、`g1_moveit` 已重建。
> - **20:24 成功（I-63）**：20:20 现场重测（瓶心 `(0.42929, 0.00082)`，
>   又比 19:55 移 17.8 mm）→ 计划 `280149fd2f03280e`；选回 `random_34`：
>   `q_pre=[-1.247,-0.888,0.506,0.482,1.419,1.031,-0.471]`、
>   `q_g=[-0.870,-0.210,0.736,0.751,1.031,0.318,-0.577]`（成功系）；下探
>   终点偏差 0.431 rad；descent 3 段 / 9.12 s。真机（用户确认；电量 57%、
>   右臂 rest 7.8 mrad，用默认 0.10 容差即可）：接近 **11 臂段 / 59.6 s**、
>   `q_pre` 残差 43.0 mrad、右 65 °C；`descent_side` 2 段 + `descent`
>   **39 点 / 1 段 / 3.72 s**（tracking 峰值 0.047 rad；失败版 0.238 停止）；
>   合手 `grasped ... 0.35 rad short; backing off to contact + 0.25 rad
>   preload`，5 s 保持 7 指健康，**`EXECUTE_OK`**；开手释放 + retrace 回
>   rest 8.6 mrad、栈停、视频恢复、preflight 无 blocker；右 48 °C / 左
>   44 °C、手无故障、电量 54%。**用户目视确认“看到了，夹住稳定”**；仍
>   **不抬升/不搬运**。
> - 证据：`log/g1_agent/evidence_2026-12-23_branch_flip/`（失败）、
>   `evidence_2026-12-23_branch_fix_confirmed/`（成功）；run
>   `20261223T112328Z-grasp_execute-19042-823b5f`；详见 I-62/I-63。
> **此前（2026-12-22 13:45，I-61：接近检查点 13→4；真机接近 62.6 s 成功，但下探前 live scene 超时中止并已自动回位；783 passed）**：
> - **新增 `--forward-stage-checkpoints`**：接近只使用准备计划的前向阶段点
>   （wind-up → forward lift → rise above table → `q_pre`）作为检查点，不再对
>   每个 ≤0.45 rad 分段端点逐个 OMPL 重规划。每个阶段仍从实测规划、仍按
>   ≤0.45 rad / ≤8 s 切片，每片前的 live scene、200/180/150 mm guard 阶梯、
>   start 检查、`MotionGuard`、温度与手电机监控全部保留；与 `--direct-approach`
>   互斥；默认行为不变。`execute` 会打印 `12 saved -> 4 forward-stage`。
> - **新场景/计划（13:27:09 测量）**：瓶心 `(0.43073, 0.04988)`（比 21:46 的
>   `(0.3581,-0.0362)` 移动约 **113 mm**）；桌面 z `-0.02876`；`side_up=0.20`；
>   计划 `29384bf006a6`；接近 12 段 / 32.09 s，下探 3 段 / 9.49 s；MuJoCo 抬升
>   73.0 mm、tilt 19.8°、三指接触、穿透 0.8 mm。
> - **13:30 真机尝试**（`run 20261222T043027Z-grasp_execute-13053-53d5e3`，用户
>   已确认 4 检查点 + `--handover-rest-tolerance 0.14`）：栈启动、右肘 0.1 rad
>   自检通过；**接近 11 臂段 / 62.6 s**（21:51 为 19 段 / 92.8 s；4 个检查点
>   替代 13 个）；右臂峰值 59 °C（predescent 63 °C）；到达 `q_pre` 残差
>   40.5 mrad；张手 err 0.06 rad；`descent_side` 两片成功（侧向 140 mm 低位，
>   桌面 tilt 2.54–2.57°、瓶心 dxy 10.8–11.5 mm，修正 xy −8.1/+7.2 mm、
>   dz +15.7 mm）。**随后在 `descent pre-plan` 的 live scene 请求 5 s 超时
>   （`live scene service unreachable: timed out`）中止**；未合手、未确认接触。
> - **自动回位成功**：`failure_recovery --release-hand --return-attempts 2`
>   → `return_right_arm.sh` exit 0；右臂 rest **9.8 mrad**、右 44 °C / 左 41 °C、
>   手无故障；栈停、live scene 停、视频恢复。**未完成抓取**。
> - **超时缓解（离线，已测）**：服务在 rest 下 5 帧请求 1.03–1.36 s，两个并发
>   请求 2.1 s（相机锁串行）；运动时 watcher 持续轮询，pre-plan 请求可能排在
>   在途测量后，侧低位遮挡时可能超过 5 s。新增 `execute --scene-timeout`
>   （2–30 s，默认 5，转发给 runner；不放宽任何门禁）与 live scene **超时一次
>   重试**（第二次超时仍失败；connection refused/anchor/桌面漂移不重试）。
>   全仓 **783 passed**、`g1_moveit` 已重建。
> - **机器人当前不可达（约 13:40 起）**：控制 PC 有线网卡 `enp7s0f1` 为
>   DOWN/NO-CARRIER，`192.168.123.164` ping/SSH 均失败。离线前最后状态：栈停、
>   右臂 rest 9.8 mrad、健康、`g1_arm_example off`、`video_hub_pc4 off`（相机
>   已交给 live scene 服务且服务在跑）。恢复上线后先只读查健康/服务；若重启过
>   或场景过期，重新让出相机 → `prepare` → 展示数字 → 重新确认；重试用
>   `--forward-stage-checkpoints --scene-timeout 10`（必要时
>   `--handover-rest-tolerance 0.14`）。**4 检查点接近本身已真机验证；完整
>   抓取仍待重试。** 详见 I-61 与
>   `log/g1_agent/evidence_2026-12-22_reduced_checkpoints/`。
> **此前（2026-12-21 21:55，I-58/I-59/I-60：标准混合方案复验，用户确认“夹住了，保持稳定”；770 passed）**：
> - **标准抓取方案 = 混合**：前向 staging（第一步 wind-up
>   `q=[0.66,-1.37,0.09,0.45,0.02,-0.54,0.18]`）→ 右侧高位 pre-grasp
>   （右 140 mm、上 200 mm，200 mm guard）→ 张手 → 右侧低位（同目标高度，
>   `side_low_up=0`）→ 横移 140 mm → 合手。21:17 真机完整跑通：接近 17 臂段 /
>   91.7 s、右臂峰值 70 °C、合手 `grasped: fingers stalled 0.35 rad short;
>   backing off to contact + 0.25 rad preload`、5 s 保持期 7 指全
>   `mode=1/motorstate=0`、**无 thumb fault**、`return_right_arm.sh` exit 0、
>   rest 9.5 mrad。**没有抬升**；瓶子被推近约 19 mm（21:12 `(0.3746,-0.0260)`
>   → 21:30 `(0.3592,-0.0399)`）。
> - **21:51 标准复验（I-60，成功）**：瓶位更近 `(0.3581,-0.0362)`，`side_up=0.20`
>   时前向 pre-grasp IK 无解 → 用 **`side_up=0.18`**（其余同标准，仍 200 mm
>   guard、wind-up 第一步）；计划 `9bd7551db555`；接近 19 臂段 / 92.8 s、右臂峰值
>   68 °C；合手 `0.35 rad short; backing off to 0.25 rad preload`；5 s 保持手态
>   `thumb_1 −0.155 / thumb_2 −0.503 / middle_0 0.537 / middle_1 0.687 /
>   index_0 0.798 / index_1 0.918`，7 指全 `mode=1/motorstate=0`、无 fault；
>   **用户目视确认“夹住了，保持稳定”**（首次确认的稳定夹持；仍无抬升）；
>   回位 exit 0、rest 9.1 mrad、手 home、preflight 无 blocker。触觉在合手/保持
>   窗口无变化；21:49:07 `module 7` 出现一次异常跳变（30k→340–426k、lost +1410，
>   随后恢复、q 不变），疑为该模块瞬时异常，待查。
> - **手控制（I-58）**：`hand_bridge` 现有 `close_velocity=0.5`、
>   `close_max_lead=0.35`、`grasp_hold_preload=0.25`；`grasped` 后回退到
>   “接触位 + 0.25 rad 预压”；`run_live_grasp --post-grasp-hold-s` 在保持期持续
>   监控手电机，故障即失败（`EXECUTE_OK` 只在保持完成后打印）。launch 参数
>   `hand_close_velocity` / `hand_close_max_lead` / `hand_grasp_hold_preload`。
> - **纯前向不再真机测试（I-59）**：两次尝试均安全中止、未到合手——① 第 8/12
>   段后 `/lowstate` stale 1.00 s；② 接近完成 + 张手后 `descent pre-plan` 橙盖
>   被手遮挡（body fit 不可信）。接近末段 200 mm 虚拟 guard 自动降到 180 mm
>   （实际桌面间隙 104.8 mm）；右臂峰值 78 °C。
> - **标准 prepare/execute**：见 [docs/incidents.md](incidents.md) I-58/I-59；
>   prepare 必须用 `--forward-approach --side-approach --side-right 0.14
>   --side-up 0.20 --side-low-up 0.0 --grasp-height-above-table 0.115`；瓶位较近
>   导致 0.20 的 pre-grasp IK 无解时改用 `--side-up 0.18`（I-60）；每次瓶位变化
>   重新 prepare/展示/确认。当前 `tools/fixtures/moveit_plan_staged.json` 是
>   21:51 的 `9bd7551db555` 计划（瓶位可能已被推近，下次必须重测重规划）。
> - **机器人状态（21:54）**：已停止真机尝试；栈停、`g1_arm_example off`、
>   `video_hub_pc4 on`、`ai_sport on`；右手健康闭合（误差 0.018 rad、无故障）、
>   右臂 rest 9.1 mrad、最高 52 °C；无需断电。全仓 **770 passed**，`g1_moveit`
>   已重建；证据在 `log/g1_agent/evidence_2026-12-21_hybrid_grasp2_confirmed/`
>   （21:51 确认成功）、`evidence_2026-12-21_hybrid_grasp/`（21:17 首次）与
>   `evidence_2026-12-21_forward_attempts/`。
> **此前（2026-12-21 20:20，I-51..I-57：前向 `h=0.115` 真机到合手、`--release-hand` 回位、触觉探针、右手拇指保护与手故障防线；761 passed）**：
> - **真机进展**：`--grasp-height-above-table 0.115` 使前向接近/回撤下降/最后
>   30 mm 全部成功（前两次 14:01 `h=0.10` 被桌面 guard 拦、14:29 `h=0.115` 合手
>   后瓶子滑落且闭手回位撞静态瓶子）；19:54 第三次合手报
>   `grasped: fingers stalled 1.07 rad short`、`EXECUTE_OK`，但**右手 `thumb_2`
>   电机保护停机**（`mode=0, motorstate=512, q=-0.153`），中/食指合空、瓶子未
>   夹住；用户确认无异物，触觉 watch 只有瞬间小变化、无持续接触。保护锁存需
>   **断电重启**清除；重启后先只读查 `mode/motorstate`，`mode=0` 时不要发手命令
>   或硬掰。
> - **手故障防线（I-57）**：`hand_bridge` 读 `HandState.motor_state[].mode/
>   motorstate`，动作中新 fault 立即 `hand fault: …`（`success=False`），不再误报
>   `grasped`；`run_live_grasp` startup/合手前后检查右手电机，合手前已有 fault 拒绝
>   发送；`close_velocity` 默认 **0.5 rad/s**（张开仍 1.0，launch 参数
>   `hand_close_velocity`）。`home_hands` 有 fault 时拒绝发命令并 **exit 3**；
>   `return_right_arm.sh` 先刷新 `current_pose/current_hands` 再带退出码结束；
>   `save_hand_state` 写 `motor_faults`，`prepare`/`ai_preflight` 将其列为 blocker；
>   retrace 的 `close` 步遇 hand fault 只告警并继续回 rest（避免臂停在非 rest）。
> - **回位语义（I-56）**：`--return-after-close` **不再带物体**：先 `--release-hand`
>   开手释放，再同栈 retrace 回 rest；`execute` 失败回位在 live 输出出现
>   `right hand open:/close:` 阶段标记时也先开手释放，早期接近失败仍闭手 retrace。
>   旧 banner 里“带物体回位需执行前确认”已过时。
> - **触觉**：`tools/read_hand_tactile.py` 只读探针可用；9 模块/每手 33 路有效原始
>   计数（未标定），模块↔手指映射与实时抓取判据仍未接入。
> - **机器人状态（20:20）**：SSH 不可达（正在断电/重启）；此前 20:02 栈停、
>   `g1_arm_example off`、`video_hub_pc4 on`、电池 81%、臂 rest 健康。下一步：
>   开机后只读确认右手 7 指 `mode=1/motorstate=0` 且闭手 rest → 无接触手开合自检
>   → 重新 `prepare`（瓶位可能变化；`h=0.115`，展示新数字并等明确确认）→ execute；
>   合手前/中用触觉确认接触。详见 I-57、[docs/hand-integration.md](hand-integration.md)。
> **最新（2026-12-19 20:15，I-49/I-50 复核：另一 AI 离线收口 + 复核修正；731 passed）**：
> 另一 AI 做了 freeze 首测修正（`--freeze-descent-correction`，opt-in）、
> C40 证据自检、promotion blocker 判据与 C40 清单，未起栈/未发机器人命令，
> 729 tests 通过。复核发现 4 个关键问题并已修正：
> ① 未重建 `g1_moveit`（安装版 `run_live_grasp` 无新 flag）→ 已重建并验证 help；
> ② 清单 execute 漏了实跑必需的 `--gravity-waist`、`--live-table-angle-tol-deg 4.0`、
> `--live-scene-anchor-grace-s 20`、`--checkpoint-tolerance 0.08`、
> `--handover-rest-tolerance` → 已补全；
> ③ 右腕 roll ~126 mrad 是 boot rest 腕偏置（healthy/mode=1/无悬空），**不是
> I-26**；目视确认自然 rest 后可用显式 `--handover-rest-tolerance 0.14`
> （≤0.20；19:18 已用 0.12 验证），不必也无法靠反复重启降回 0.10；
> ④ 19:18 手在瓶后 26 mm 主因是 A20 **最终合手点回撤 20 mm**，不是 live
> correction 追瓶子；C40 目标未回撤，**首次 C40 不建议启用 freeze**（仅当
> 确认是遮挡/离群假位移时考虑；冻结后 `_enforce_descent_scene_gate` 不再
> 重验后续漂移）。`--return-after-close` 是 `post-run-hold-s` 后自动回位，
> 不能“合手后再决定”；带物体回位需执行前确认。
> **机器人当前在线**，preflight 仍 BLOCKED（`g1_arm_example` owner + 右腕
> roll ~126 mrad）；栈停、视频 on。**C40 尚未真机复测**。下一步：按
> [docs/c40-retest-checklist.md](c40-retest-checklist.md) 重新
> `prepare --sim-verify --pre-grasp-height 0.25 --descent-retract-x 0.04`，
> 展示数字并等明确确认后，用完整 flags 执行（第一次不带 freeze；是否带
> `--return-after-close` 在执行前确认）。详见 I-47/I-48/I-49/I-50。
> **此前（2026-12-19 19:35，I-47/I-48：20 mm 回撤真机只推未抓；改 retract-then-forward）**：
> 17:54 无回撤 25 cm 真机在下探第 2 段 `settle timeout 0.062 rad`（`-5`）
> 中止，I-45/I-46 的同栈回位重试首次即成功（rest 0.0046 rad）；用户观察到
> 开手下去时手指会碰瓶盖，建议“手往机器人方向回一点再抓”。19:15 重测
> （瓶心 `(0.43239,-0.00594)`，相对 17:51 再移动 16.3 mm）后，19:18 用
> `--target-retract-x 0.02` 执行（`20261219T101824Z-...`）：接近/q_pre/张手/
> **两段下探全部成功**，`end joint error 7.2 mrad`，不再出现 `-5`；合手
> `fingers stalled 0.95 rad short`，`EXECUTE_OK`，但**用户确认没抓住，只是
> 碰到/推开了瓶子**。日志显示下探第 1 段后瓶心偏移由 8.5 mm 跳到 19.9 mm
> （瓶子被推后约 20 mm），live target correction 跟随 `xy=(-19.8,+2.4) mm`，
> 第 2 段目标后移到 x=0.3863；相对被推后的瓶子手仍在 ~26 mm 后方合手，没
> 包住。**结论：20 mm 回撤解决顶瓶盖，但最终合手点也留在后方；瓶子被推走
> 后实时修正继续跟随，手离瓶身过远。** 另修复两处交接门禁不一致：
> `--handover-rest-tolerance 0.12` 现在同时用于前置 rest 门禁（保留
> arm_health 的 0.10 上限，只比较实测偏差与本次显式容差，execute 上限 0.20）。
> 成功路径默认在抓取位停栈；随后 `g1_arm_example` on + 内置 `release_arm`
> (99) 返回 code 0 但 `holding=false`，手臂不动；1.49 rad 非 rest 位不能
> 强起新栈（I-23），用户已断电重启。**机器人目前离线/NO-CARRIER。**
> 已实现 **I-48 retract-then-forward**（`--descent-retract-x`：回撤竖直下降
> → 前移到未回撤抓取目标 → 合手）与 **`execute --return-after-close`**
> （opt-in，同 engaged 栈先回 rest 再停栈；抓有物体时会带物体回位）。离线
> C40 计划通过：approach 5 段/15.41 s、descent 99 点/9.78 s/3 段、Cartesian
> fraction 1.000；MuJoCo 抬升 72.3 mm/tilt 22.4°；**尚未真机复测**。
> 全仓 **722 passed**，`g1_moveit` 已重建。下一次必须重新开机、只读检查、
> 重新 `prepare --sim-verify --pre-grasp-height 0.25 --descent-retract-x 0.04`，
> 展示新数字并等明确确认后才执行；`tools/fixtures/moveit_plan_staged.json`
> 是 19:15 的 20 mm 回撤计划，**已过期，不得复用**。详见 I-47/I-48。
> **此前（2026-12-19 17:45，P1 首批离线闭环）**：控制 PC 上纯离线完成
> `PolicyBundle`（`policies/grasp/baseline.yaml` +
> `candidate_grace20.yaml`，硬边界 + 安全 hash 绑定）、I-45 策略回放
> （`scenarios/policy/I45_requirements.json`：baseline 覆盖 2/7，
> candidate 7/7）、`rsi_eval --policy --baseline` 候选对比、`rsi_policy`
> validate/diff/flags/propose、`g1_agent` 6 个只读 RSI 工具、
> `grasp_session execute --policy-bundle` opt-in 映射。candidate scorecard
> `overall_pass=True`、golden 8/8、**708 passed**，但
> `promotion_ready=False`（blockers：`thermal_peak_114c`、
> `auto_return_retry_real_unverified`）。**未晋升、未做真机 canary、
> 未运行真机 execute、未发任何机器人命令**。详见
> [docs/rsi-architecture.md](rsi-architecture.md) §9 与
> `log/rsi/scorecards/P1-*.json`。
> **最新（2026-12-19 17:35，P0/有界 RSI 经验+评测地基）**：在控制 PC 上
> 纯离线跑通 P0（**未连接/未动机器人**）：`src/g1_rsi` + `tools/rsi_episode.py`
> + `tools/rsi_eval.py`；26 个历史 run 导出为 Episode v1（26/26 valid，
> 成功 0，峰值 winding 114°C，失败分类/恢复结果已聚合）；8 个 golden 场景
> （G01–G08，来自 I-44/I-45 真实数值）全过；baseline scorecard
> `log/rsi/scorecards/20261219T082946Z-baseline.json`，`overall_pass=True`；
> 全仓 **689 passed**。P0 只做记录/回放/评分，不做 PolicyBundle、不发动作；
> 架构与 P1–P4 路线见 [docs/rsi-architecture.md](rsi-architecture.md)。
> **最新（2026-12-19 17:20，I-45/I-46）**：25 cm 计划首次真机做到
> **q_pre + 张手 + 下降第 1 段**。17:04 运行中，下降第 2 段前橙盖高度
> 偏 40.6 mm 被有界 grace 回退；执行第 2 段时 watcher 把瓶心判成偏
> **30.1 mm**（手部遮挡导致）而中止。自动 retrace 首轮在反放下降段报
> `-5` 失败，failure_recovery 未重试，留下 `left_engaged`；等待期间
> **j22 winding 冲到 114°C**（官方 120°C；casing 60°C）。手动重跑
> `return_right_arm.sh` 成功（rest 0.0125 rad），已停栈；j22 已降到 61°C。
> 已修：① failure_recovery 在“健康/非 rest/未超时”时**同栈自动重试一次**
> 回位（默认 `--return-attempts 2`）；② 下降段瓶心离群的有界回退
> （仅 `descent*` 标签 + grace 内最近有效 orange_cap + 当前实时桌面）；
> ③ 发 goal 前快照 waist、retrace guard 缓存回退、`-5` q_pre 容差、
> 左臂 I-14 `--recovery` 单段恢复。**673 passed**（P0 新增后全仓 **689
> passed**）、已重建；**修复后尚未
> 真机复测**。机器人当前 rest、栈停、`/arm_sdk` 0、相机服务停、视频 on、
> 电池 73%；16:58 计划已不可复用，下次必须重新 prepare、展示数字并等
> 明确确认。**在热策略/冷却方案确认前不要直接重跑**。详见 I-45/I-46。
> **最新（2026-12-19 16:15，I-44）**：15:56 真机在 0.405 瓶位、20 cm 预抓取
> 下到达 q_pre 并张手，但 descent pre-plan 因 orange cap 被手遮住、body-fit
> 偏 20.7 mm 中止；retrace（张手→原地闭手→反向 approach）再次成功，26.9 s，
> rest 0.0092 rad。离线对比：18 cm 视线间隙 56 mm（更差）、20 cm 70 mm、
> **25 cm 107 mm**（可行，j22 ∫τ² +14%、MuJoCo 抬升 72.9 mm/tilt 23.2°）、
> 22 cm 在 200 mm guard 下 OMPL 失败；换高瓶会让瓶盖更靠近手（视线间隙
> 降到 1–4 cm），不建议。已实现**开手后 0.5 s settle + 仅锚点遮挡重试**
> （2×0.4 s，table/bottle 漂移仍立即中止，不放松门禁）与
> `prepare --pre-grasp-height 0.25`；**660 passed**、已重建；尚未真机复测。
> 机器人充电中（电池 34%）；充好后用 25 cm 重新 prepare、展示数字并等确认。
> 详见 I-44。
> **最新（2026-12-19 15:45，I-43）**：回位改为**原路反向 retrace**。
> `src/g1_moveit/retrace.py` + `tools/plan_return.py --retrace-plan` 按已准备的
> approach（必要时先 descent）反退，保持原 checkpoints/0.15 rad/s，最后
> `return_to_rest` 并闭手；`scripts/return_right_arm.sh` 默认启用，不再从
> q_pre 直接 OMPL 下落。**15:35 真机验证**：cp1/q_pre 成功后因 q_pre 遮挡
> orange cap 触发 live scene 中止（未张手/下探），自动 retrace 用 25.3 s
> 回 rest 0.0069 rad、7 段全部 `error_code=0`，未推桌/瓶（瓶心回位后
> 0.452–0.453 与执行前 0.4508 差约 1.7 mm）；**651 passed**、已重建。
> 同时修了 I-42 的 `ArmHealthGuard` 按通道参数接线崩溃（15:33 首次尝试在
> approach 前就报错，未动臂）。当前仍**未抓取**：q_pre 遮挡中止 + j22
> winding 到 87°C 警告；场景已过 1800 s。下次必须重新 prepare、展示数字并
> 等确认；不要复用本次计划。详见 I-43。
> **最新（2026-12-19 12:25，I-38）**：按宇树官方 G1 SDK
> （`g1/common/terminations.hpp`：casing >85°C、winding >120°C；IM6014
> 电机页：驱动板 >90°C、绕组 >130°C 停机）复核热阈值。系统按
> `max(casing, winding)` 判定，故把硬停从 65/55 调为 **85/70°C**，
> `execute` 软停调为 **80/65°C**（仍先于 failure_recovery 的 85°C 硬停，
> 以便先回 rest）。85°C 硬停等值于官方 casing 上限，对 winding（120°C）
> 仍保守 35°C；官方 85/120 是保护停机值，不是推荐工作点。**618 passed，
> 已重建**。12:21 机器人已关机（SSH 不可达）；用户此前同意继续冷却并把
> 桌+瓶整体再靠近 20–30 mm。**开机后先只读检查，再重测/prepare/力矩预检，
> 展示数字并等确认；不要复用旧场景/计划。**
3. 当前（2026-12-19 12:10）：I-28 后在**离线**完成 4 项修复（I-29）：
   ① `return_right_arm.sh`/`plan_return.py` 在 live scene 遮挡/HTTP 400 时
   回退到缓存 `bottle_scene.json`（1800 s 窗口、fail closed；
   `--require-live-scene` 可禁用）；② 下探默认严格 live 漂移门禁
   （瓶心 12 mm / 桌面 1.25°），可选 `--live-target-correction` 按有界
   live−plan 偏移修正目标（≤20 mm xy / 30 mm z / 2°；离线复现 100%，
   但依赖 live 场景可信）；③ 接近段复用同一计划剩余 ≤0.45 rad pieces，
   减少每次 4–5 s 高负载 OMPL 保持（`--replan-every-approach-piece`
   恢复旧行为）；④ `prepare` 增加 180/150 mm approach guard 回退；
   另加 predescent/descent_failure 诊断。全仓 **612 passed**，`g1_moveit`
   已重建。11:06 重新 `prepare` 发现瓶/桌相对旧测量移动 **45.5 mm**
   （新瓶心 (0.33708,0.02408)，3 次测量稳定、直立；可能与关机时手臂
   下落或桌/底座移动有关，待用户确认）；新计划 18 cm pre-grasp、
   7 段接近/2 段下探、MuJoCo 抬升 77.3 mm，已准备但**未执行**。
   机器人当前右臂 rest、双臂健康（最高 46/49°C）、栈停、`g1_arm_example`
   on。**11:12 用户确认后做了一次默认严格门禁的真机尝试（I-30）**：
   启动/自检/cp1/cp2 第 1 片成功；复用 cp2 第 2 片前 live scene 刷新发现
   瓶心偏 **37.7 mm > 20 mm**（且 `axis_source=body_known_radius`，orange_cap
   未检出），立即安全中止；**自动 `return_right_arm.sh` 真机成功**（18.85 s，
   回到 rest 17.7 mrad，手闭合），栈停、无过温、无抓取。当前
   `g1_arm_example` on、栈停、视频 on。**I-31 已修 live 瓶测量**：根因是
   `--scene-frames` 默认 2 导致 orange_cap 未检出、退化为 body fit
   （cap 高 0.272 假值）；现默认 **5**，并在 `validate_live_scene` 中
   拒绝非 orange_cap 锚点/高度差 >30 mm。另修桌 guard 前沿（补到瓶足印
   +20 mm；11:19 曾因 x_min≈瓶心导致 MuJoCo 瓶子掉落却 exit 0）与
   MuJoCo 回放合理性检查。11:23 重测：瓶心 (0.33148,-0.00318)、
   18 cm 计划、接近 7 段/20.11 s、下探 2 段/5.83 s、MuJoCo 抬升 76.6 mm、
   回放正常，preflight start_state 0.3 mrad；**615 passed**，已重建。
   用户已把瓶子向桌内挪 **72 mm**；**11:27 重测/重规划**：瓶心
   **(0.40380,-0.00709)**、table guard x_min 0.324、**20 cm** pre-grasp、
   接近 6 段/16.63 s、下探 2 段/4.82 s、MuJoCo lift 75.8 mm/final 74.1 mm/
   tilt 24.3°、回放正常、plan `3d2d2d5298b10880…`；preflight start_state
   偏差 10.2 mrad、手–髋 +20.5/+23.5 mm、右臂 rest 15.4 mrad、双臂
   healthy（46/50°C），唯一 BLOCKER 是内置 `g1_arm_example`；**电量 55%**
   （11:29，48.0 V），建议先换电/充电或尽快短尝试。**当前等待用户确认
   执行；不要自行执行**。**11:30 重定位后真机尝试在启动阶段中止（I-33）**：
   自检成功、live scene 启动显示 orange_cap/dxy 1.3 mm，但 frames=5 阻塞
   HTTP ~1.2 s 令 `/lowstate` stale 1.22 s，在接近前退出（`actions=[]`，
   未碰瓶）；失败回收确认右臂已在 rest，无需回位。已修复
   `refresh_scene` 在阻塞 HTTP 后等待新鲜 `/lowstate`（`_refresh_arm_health_after_blocking`），
   **616 passed**、已重建。**11:33 重新 prepare**：瓶心 (0.40290,-0.00702)、
   20 cm、接近 6 段/16.64 s、下探 2 段/4.83 s、MuJoCo 抬升 73.8 mm 回放
   正常、plan `eced759e3e00866a…`、start_state 11.4 mrad、preflight 仅
   内置 owner blocker；**电量 52%**（11:34）。**等待用户确认重试**；
   若等待较久建议换电/重新 prepare；目标修正仍不可信；成功后的非 rest
   收尾/过热仍未解决。**11:35 重试（I-34）**：I-33 修复有效、live 全程
   `orange_cap`（漂移 0.7–3.0 mm）；cp1/cp2 共 4 片成功，cp3 因碰桌被跳过，
   随后在 cp2 保持下规划 q_pre（310 点/10 片、约 6.8 s）时右肩 roll `j23`
   从 55→65°C 触发停；failure_recovery 读到 74°C/非 rest → 停栈并报
   POWER OFF NOW；只读复查 j23 **85°C**（sensors 50/85），停栈后仍升温；
   **用户已关机**。**12:01 重启冷却后**：j23 47°C（两路 46/47）、电量 97%；
   用户把瓶再向机器人挪 33 mm，新瓶心 **(0.36974,-0.00645)**；12:01 新
   20 cm 计划：approach 160 点/15.85 s/6 片、descent 56 点/5.46 s、
   MuJoCo 回放正常（lift 76.1 mm/tilt 21.3°）、plan `aa305fb4edc044ae…`；
   preflight start_state 1.9 mrad、手–髋 +20.0/+21.9 mm、右臂 rest
   18.8 mrad、双臂 healthy（左 46 / 右 48°C）、唯一 BLOCKER 为内置
   owner。离线力矩：j23 峰值 5.19 N·m/`∫τ²dt=221`（较 I-34 的 6.69/350
   降 37%），j22 6.75/324（降 33%），**但仍偏高；j23 仍 48°C，且 cp2
   长保持/65°C 硬停未改**。**当前不立即执行；先继续冷却到 ≤40–42°C
   并加更早软回位/温度门禁，或再整体靠近 20–30 mm。**I-36 已实现**：
   `execute` 新增 `--arm-temperature-warn`（默认 **50°C**）/
   `--arm-temperature-stop`（默认 **58°C**，必须 < stop ≤65），透传给
   `run_live_grasp`；`_call` 阻塞等待规划/服务时每 0.05s 轮询 arm health，
   达到软停阈值立即中止（不再等 OMPL 返回）；**618 passed**，已重建。
   12:06 只读：j23 **49°C**（48/49）、左/右最高 47/49°C、电量 97%；
   **待机没有继续降到 ≤42°C**。**12:08 按约 49°C 起步执行（I-37）**：
   新 20 cm 计划（瓶心 0.36938,-0.00733、145 点/14.32 s/5 片、
   plan `9cf5246a6efdeaa4…`）；cp1 2 片成功，cp2 规划期 j23 53→56°C，
   cp2 动作中到 **58°C 被 MotionGuard 安全停止**（未到 q_pre/未张手）；
   failure_recovery 见右臂 healthy/非 rest → 自动 `return_right_arm`
   成功回 rest 7.1 mrad，停栈、视频恢复；**未触发 POWER OFF NOW**；
   j23 峰值 58°C（I-34 85°C），12:10 降到 53°C、healthy、右臂 rest；
   `g1_arm_example` off、`/arm_sdk` 0、相机服务停、视频 on。
   **当前不执行：先继续冷却到 ≤40–42°C（关机/风扇）并/或把桌+瓶整体再
   靠近 20–30 mm 降低负载；真机前重新 prepare。** 详见 I-29–I-37。
4. Agent 层（2026-12-16 新增）：`src/g1_agent` 当前是只读的，没有动作工具；
   默认世界状态仍来自夹具；`world.source: live` 只启用只读一次性
   body/hand/scene 采样，不是闭环，也不授权动作。不要把 `/arm_sdk`、轨迹
   topic 或手爪服务接成 Agent 工具。P1 新增 6 个只读 RSI 工具
   （episode/incident/scorecard/policy/内存候选提案），仍无写文件/动作；
   共 11 个工具全部只读。结构见
   [docs/agent-architecture.md](agent-architecture.md)。

---

## 二、原 `AGENTS.md`「当前状态（2026-12-19）」长日志（2026-12-14 — 2026-12-19）

## 当前状态（2026-12-19 20:15 更新）

- **2026-12-19 20:15：I-49/I-50 复核完成；731 passed；机器人在线但 preflight
  BLOCKED；C40 未真机**：
  - 另一 AI 的 6 个本地提交（`a89991c`…`41b0ffb`）已复核并随本轮修正一起
    推送；`--freeze-descent-correction` 仅作 opt-in 诊断手段，**首次 C40
    不启用**。
  - 已重建 `g1_moveit`；安装版 `run_live_grasp --help` 已确认含 freeze flag。
  - 完整 execute 参数见 [docs/c40-retest-checklist.md](c40-retest-checklist.md)；
    关键项：`--gravity-waist`、`--live-target-correction`、
    `--live-table-angle-tol-deg 4.0`、`--live-scene-anchor-grace-s 20`、
    `--checkpoint-tolerance 0.08`、`--return-attempts 2`、
    `--handover-rest-tolerance 0.14`（boot rest 腕偏置 126 mrad；先目视
    确认自然 rest）、`--return-after-close`（执行前决定，带物体回位）。
  - 当前机器人：在线、栈停、`g1_arm_example` on、视频 on、双臂 healthy
    （左 44 / 右 48°C）、右腕 roll 偏差约 126 mrad（非 I-26），preflight
    BLOCKED；C40 未真机。
  - 下一次：重新 prepare C40 → 展示数字并等确认 → 用完整 flags 执行；
    **不要复用 19:15 旧计划/场景**。

- **2026-12-19 19:35：I-47 真机 20 mm 回撤只推未抓；I-48 retract-then-forward
  与同栈回位已离线实现；722 passed；机器人离线/NO-CARRIER**：
  - 17:54 无回撤 25 cm：下探第 2 段 `settle timeout 0.062 rad`（`-5`）；
    同栈自动回位首次成功（rest 0.0046 rad）。
  - 19:18 `--target-retract-x 0.02`：两段下探均成功（end err 7.2 mrad），
    合手 stall 0.95 rad，但用户确认**只碰到/推开了瓶子，没抓住**；瓶子
    被推后约 20 mm，target correction 跟随 `-19.8 mm`，手在瓶后约 26 mm
    合手。**不要把 20 mm 回撤当作可用抓取方案。**
  - 交接容差：`--handover-rest-tolerance 0.12` 已同时用于前置 rest 门禁
    （只比较实测偏差；arm_health 自身 0.10 上限不变；execute 上限 0.20）。
  - 成功路径停栈后手臂非 rest；`g1_arm_example` on + `release_arm` 无效；
    已加 `execute --return-after-close`（opt-in；带物体回位需注意）。
  - 新方案：`--descent-retract-x`（回撤竖直下降 → 前移到未回撤目标 →
    合手）；离线 C40（当前场景）MuJoCo 抬升 72.3 mm、tilt 22.4°；
    **未真机复测**。
  - 机器人已断电重启；控制 PC 目前 `enp7s0f1` NO-CARRIER，SSH 不可达。
    下次：开机后只读检查 → 重新 `prepare --sim-verify --pre-grasp-height 0.25
    --descent-retract-x 0.04` → 展示数字并等确认 → execute（需要时加
    `--return-after-close`）。**不要复用 19:15 的旧计划/场景。**
  - 证据：`docs/incidents.md` I-47/I-48；`log/runs/20261219T085435Z-...`、
    `log/runs/20261219T101824Z-...`；
    `log/g1_agent/pytest_2026-12-19_I48_retract_forward.log`；
    `tools/fixtures/grasp_2026-12-19_retract20/`。

- **2026-12-19 17:45：P1 首批离线闭环完成；708 passed；未连接机器人**：
  - `policies/grasp/baseline.yaml`（`grasp.baseline.v0`）与
    `candidate_grace20.yaml`（`grasp.candidate.grace20.v1`，I-45 override）；
    `PolicyBundle` 绑定当前 `SafetyProfile.sha256`，硬边界拒绝放松安全；
  - I-45 回放：baseline 覆盖 2/7，candidate 7/7；golden 8/8；pytest 708；
    `overall_pass=True`；**`promotion_ready=False`**，blockers
    `thermal_peak_114c` / `auto_return_retry_real_unverified`；
  - `g1_agent` 新增 6 个只读 RSI 工具（`list_episodes/get_episode/
    search_incidents/get_scorecard/get_policy/suggest_policy_patch`），
    共 11 个工具全部只读，无动作工具；`suggest_policy_patch` 仅内存提案；
  - `tools/grasp_session.py execute --policy-bundle` 为 opt-in；显式 CLI
    覆盖 policy 并告警；默认行为不变；未运行真机 execute；
  - 证据：`log/rsi/scorecards/P1-baseline.json`、
    `P1-candidate-grace20.json`、`P1_*_run.log`；
    `log/g1_agent/pytest_2026-12-19_P1_final.log`；
  - 机器人侧未动；17:18 起 SSH 不可达/NO-CARRIER；重新开机后先只读检查；
  - 下一步：热预算/暂停-恢复下降、多计划/种子选择、held-out 场景、
    人工审批/canary 协议；candidate 在热与回位 canary 通过前不晋升。

- **2026-12-19 17:35：P0（有界 RSI 经验/评测地基）已在控制 PC 离线跑通；
  全仓 689 passed；未连接机器人**：`src/g1_rsi`（Episode v1、taxonomy、
  golden 回放、plan KPI、scorecard）、`tools/rsi_episode.py`、
  `tools/rsi_eval.py`、`scenarios/golden/`（8 个）、
  `scenarios/annotations/I45.json` 已落库。实测：26/26 Episode 有效；
  golden 8/8；pytest 689；I-45 plan KPI（25 cm、j22 approach ∫τ²=508.0、
  j23=227.3、j22 descent=361.2、j22 peak 7.75 N·m）；
  `overall_pass=True`。baseline scorecard：
  `log/rsi/scorecards/20261219T082946Z-baseline.json`。P0 不发送任何机器人
  命令；PolicyBundle/候选搜索（P1）尚未实现。详见
  [docs/rsi-architecture.md](rsi-architecture.md) §9。机器人侧上次
  只读确认（17:08）为 rest/j22 61°C，17:18 起 SSH 不可达（未再发命令）；
  重新开机后先只读检查，真机动作仍需用户明确确认。

- **2026-12-19 17:08–17:20：I-45/I-46 最新真机结果与修复**：
  25 cm 计划首次做到 q_pre/张手/下降第 1 段；下降第 2 段因手遮挡造成
  live 瓶心误判 30.1 mm 而停止；自动 retrace 首轮 `-5` 失败后留
  `left_engaged`，等待期间 j22 winding 升到 **114°C**；手动重试成功回
  rest，随后停栈。已实现：回位失败同栈自动重试（仅健康/非 rest/未超时，
  默认最多 2 次）、下降段瓶心离群有界回退（仅 descent + grace 内最近
  有效 orange_cap + 当前实时桌面）、waist 预快照、retrace guard 缓存
  回退、q_pre 小 `-5`（≤0.08 rad）容差、左臂 `--recovery` 单段恢复。
  **673 passed**（P0 后全仓 **689 passed**），`g1_moveit` 已重建；
  **I-45/I-46 修复未真机复测**。
  当前：右臂 rest 0.0124 rad、左臂 rest 0.0656 rad、双手闭合、j22 61°C
  / j23 57°C、healthy、电池 73%（50.57 V）；栈停、`/arm_sdk` 0、
  `g1_arm_example` off、相机服务停、视频 on；`current_pose.json` /
  `current_hands.json` 已按 rest 刷新。**17:18 复查时 `enp7s0f1`
  NO-CARRIER、G1 SSH 超时（本会话此后未再发任何机器人命令，可能已关机
  或断网）；重新开机后必须先只读检查。** 下一次真机前必须先冷却、重新
  prepare、展示数字并等用户明确确认；不要直接重跑上面的热负荷路径。
  **教训**：回位失败不能留 engaged 干等，q_pre 高扭矩保持会迅速把 j22
  推到热停；自动回位必须尽快重试或人工接管。详见 I-45/I-46。

- **2026-12-19 12:25：I-38 按宇树官方阈值复核热参数；硬停 65→85°C、execute
  软停 58→80°C；618 passed，已重建；机器人 12:21 已关机**：
  - 官方依据：unitree_sdk2 `g1/common/terminations.hpp`（commit `6b72f4e`，
    2025-08-08）`motor_casing_overheat` 默认 **85°C**、`motor_winding_overheat`
    默认 **120°C**；`temperature[0]`=casing、`temperature[1]`=winding。
    Unitree IM6014 电机页写驱动板 >90°C、绕组 >130°C 停机。官方 G1 手册
    只给环境 0–40°C + 局部风冷，没有公开“工作停止温度”；85/120 是保护
    停机阈值，不是推荐工作点。真机社区报告 G1 热降额约在 80–95°C。
  - 代码：`arm_health` 默认 **stop 85 / warn 70**，`MAX_STOP` 70→85；
    `execute` 默认 **stop 80 / warn 65**（cap 80）；`failure_recovery` 用
    85/70 并更新提示；`run_live_grasp` standalone 默认 85/70。本系统按
    `max(casing, winding)` 判定，因此 85°C 硬停 = 官方 casing 上限，对
    winding 仍保守 35°C；execute 80°C 软停先于 85°C 硬停，失败回收仍可先
    回 rest。旧 65°C 停实际上常在 casing 48–50°C 就触发，确实过保守。
  - 测试/构建：全仓 **618 passed**；`g1_moveit` 已重建并 `cmp` 一致；
    `execute --help` / `arm_health --help` 已确认新默认值。
  - 顺带修复：I-37 的 `return_right_arm.sh` 在回位前把非 rest 姿态写入
    `current_pose.json`（12:09），导致 gravity 测试读到非 rest 姿态；已恢复
    12:07 实测 rest 姿态，并在 `return_right_arm.sh` 成功后只读刷新
    `current_pose.json` / `current_hands.json`（刷新失败仅警告，不算回位失败）。
  - 当前状态：12:21 SSH 不可达（机器人已关机）；用户此前选择继续冷却并把
    桌+瓶整体再靠近 20–30 mm。**开机后先只读检查；再起 live scene 服务、
    重测、重新 `prepare --sim-verify`、做力矩/热预检，展示数字并等明确确认
    后才 execute（默认 65/80°C 软停；failure_recovery 85°C 硬停）。不要
    复用 12:07 场景/计划。** 详见 I-38。

- **2026-12-19 12:10：50/58°C 软停真机验证通过：cp2 动作中 58°C 自动停、
  自动回 rest、无过温；但 49°C 起步不足以完成接近（I-37）**：
  12:07 重新 prepare（瓶心 (0.36938,-0.00733)、table guard x_min 0.3162、
  20 cm、approach 145 点/14.32 s/5 片、descent 56 点/5.45 s、MuJoCo
  lift 77.6/final 76.2 mm/tilt 20.7°、plan `9cf5246a6efdeaa4…`）；
  preflight start_state 2.8 mrad、手–髋 +20.0/+21.9 mm；启动 j23 49°C、
  电量 97%。12:08 `execute --yes`（默认 50/58°C 软停，未启用目标修正）：
  live 全程 orange_cap（startup 2.6 mm、cp1 1.6/9.1 mm、cp2 5.9 mm，
  table 0.58–1.98°）；cp1 2 片成功；cp2 规划期 j23 53→56°C，动作中
  57→58°C 被 MotionGuard arm_health 安全停止（`action result after
  safety stop: 0`）；共 3 actions，第 3 个 failed；**未到 q_pre/未张手/
  未下探/未碰瓶**。failure_recovery 见右臂 healthy、非 rest 0.7417 rad →
  `return_right_arm.sh` 成功回 rest 7.1 mrad；停栈、视频恢复，未触发
  POWER OFF。12:10 只读：j23 53°C（48/53）、j22 47°C、左/右最高 46/53°C、
  双臂 healthy、右臂 rest；栈停、`g1_arm_example` off、`/arm_sdk` 0、
  相机服务停、视频 on。**验证了软停/早停/自动回位链路；但 49°C 起步到
  cp2 就用完余量；下一步需继续冷却到 ≤40–42°C（关机/风扇）并/或把
  桌+瓶整体再靠近 20–30 mm 降负载，再重新 prepare。** 证据：
  `log/g1_agent/grasp_execute_2026-12-19_final.log`、
  `log/runs/20261219T030845Z-grasp_execute-410732-49e610/`；详见 I-37。

- **2026-12-19 12:06：I-36 低温软停/规划等待期健康轮询完成（618 passed，
  已重建）；j23 仍约 49°C，待决定继续冷却或起步（I-36）**：
  `execute` 默认 `--arm-temperature-warn 50 --arm-temperature-stop 58`
  （校验 0<warn<stop≤65），透传给 `run_live_grasp`（standalone 默认仍
  55/65）；`_call` 在阻塞规划/服务等待中每 0.05s 轮询 arm health，达到
  软停阈值立即中止，避免 I-34 那种在 cp2 保持等到 OMPL 返回；
  failure_recovery 在 <65°C 时先回 rest，≥65°C 才停栈/断电。新增单测；
  全仓 **618 passed**；`g1_moveit` 已重建并匹配；`execute --help` 已确认
  新参数。12:06 只读：j23 49°C（48/49）、j22 46°C、左/右最高 47/49°C、
  双臂 healthy、右臂 rest；电量 97%；栈停、`g1_arm_example` on、相机服务
  停、视频 on；未发手臂命令。**待机未降到 ≤42°C（12:01 47→12:06 49）**。
  **下一步由用户决定：关机/风扇继续冷却，或接受约 45–49°C 起步用新
  58°C 软停；任何真机前需重新 prepare（12:01 计划会过期/姿态漂移）。**
  证据：`log/g1_agent/build_2026-12-19.log`；详见 I-36。

- **2026-12-19 12:04：重启冷却/满电后瓶再近 33 mm；12:01 新 20 cm 计划
  力矩降约 1/3，但 j23 仍 48°C，待继续冷却/热策略确认（I-35）**：
  12:01 只读：右臂 rest 18.8 mrad、双臂 healthy；**j23 47°C（46/47，
  I-34 的两路 50/85 分歧已消失）**、左臂 44°C；**电量 97%**（52.75 V）；
  栈停、`g1_arm_example` on。用户把瓶向机器人挪约 33 mm；prepare 测得
  瓶心 **(0.36974,-0.00645)**（I-34 为 0.40290），table guard x_min
  0.334→**0.3165**（覆盖瓶足印 +20 mm）；12:01 计划：20 cm pre-grasp、
  approach **160 点/15.85 s/6 片**（后几片 shoulder pitch）、descent
  **56 点/5.46 s/2 片**、target [0.3639,-0.0525,0.0581]、MuJoCo 正常
  （lift 77.4/final 76.1 mm/tilt 21.3°）、plan `aa305fb4edc044ae…`；
  preflight：start_state 1.9 mrad、手–髋 +20.0/+21.9 mm、右臂 rest
  18.8 mrad、最高左 46/右 48°C，唯一 BLOCKER 为内置 owner。
  离线力矩：j23 峰值 5.19/`∫τ²dt=221`（较 I-34 6.69/350 降 37%），
  j22 6.75/324（降 33%）；仍偏高；cp2 保持规划 q_pre 的机制与 65°C 硬停
  未改。当前 services 全 on、栈停、相机服务停、视频 on；本轮未发手臂
  命令。**当前不立即执行；建议继续冷却到 j23 ≤40–42°C 并先加更早软回位/
  温度门禁（或再整体靠近 20–30 mm）；等待用户确认。** 证据：
  `log/g1_agent/grasp_reposition2_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_reposition2.log`、
  `plan_12-01_repositioned_2026-12-19.json`；详见 I-35。

- **2026-12-19 11:40：重定位后重试接近到 cp2，但 q_pre 规划/保持期间
  右肩 roll 过热 65→85°C；栈停后仍升温，用户已断电（I-34）**：
  11:35 用 11:33 的 20 cm 计划执行：I-33 修复生效，live 全程 `orange_cap`
  （startup 0.7 mm / cp1 1.5–2.7 mm / cp2 2.1 mm / cp3 3.0 mm，table
  ≤1.48°）；cp1/cp2 共 4 片成功（`error_code=0`，复用起点偏差 29.7/
  32.6 mrad）；cp3 目标碰桌被跳过；随后在 cp2 保持下规划 q_pre（310 点/
  10 片、约 6.8 s）时，右肩 roll **j23** 从 55→60→61→65°C，arm health
  stop 触发；`actions[4]` 未发出。failure_recovery 读到 j23 **74°C
  （49/74）**、右臂非 rest 0.8368 rad、不健康 → 停栈 + **POWER OFF NOW**；
  随后只读检查 j23 已 **85°C（50/85）**、mode=1、非 rest；左臂 46°C；
  栈停、`/arm_sdk` 0、`g1_arm_example` off。**用户已关机**；开机前不要
  重启栈/使能 `g1_arm_example`。本次未张手/未下探/未碰瓶。**下一步先离线
  做热/力矩分析（18/20 cm 与不同零空间/腰位的 j23 重力矩、热模型）、
  减少 q_pre 规划保持、设计更早的软回位；再冷却 ≤35–40°C + 满电重启
  并只读核对 j23 两路传感器。** 离线分析已完成：
  20 cm 当前计划 j23 重力矩峰值 6.69 N·m @cp2、`∫τ²dt=350`；当前瓶位
  18 cm 重规划仍为 6.29/305（只降约 13%），而 11:06 瓶心 x=0.337 的
  18 cm 计划仅 3.16/115——**伸展距离/瓶位是主因（约 3×）**；cp2 保持
  规划 q_pre 的 6.8 s 把 j23 从 60 推到 65°C；启动 50–51°C、非 rest
  加热约 0.7°C/s，停栈后 74→85°C，说明 65°C 硬停太晚。下步优先：
  冷却 ≤35–40°C + 满电；把瓶/桌/底座调到瓶离桌沿 40–50 mm 且 x≈0.36–
  0.37（或整体靠近机器人）；避免 cp2 长时间保持规划（预规划/低 guard
  cp3 回退/先回 rest）；55–58°C 软回位；再核 j23 两路温度。
  证据：
  `log/g1_agent/grasp_execute_2026-12-19_retry2.log`、
  `log/runs/20261219T023526Z-grasp_execute-400495-7379a2/`；详见 I-34。

- **2026-12-19 11:34：重定位后尝试在启动处因 `/lowstate` stale 中止；已修
  frames=5 阻塞问题，11:33 重新 prepare，待确认重试；电量 52%（I-33）**：
  11:30 用户确认后执行 11:27 的 20 cm 计划：臂门禁、自检、单实例栈通过；
  `run_live_grasp` 启动 live scene 成功（**orange_cap、dxy 1.3 mm、table
  0.1 mm/0.16°**，说明 frames=5 在启动有效），但在任何接近动作前报
  `arm health guard (startup): stale: no /lowstate for 1.22 s (limit 1 s)`；
  `actions=[]`，未张手/未下探/未碰瓶。根因：frames=5 的阻塞 HTTP ~1.2 s
  使单线程节点 `/lowstate` 回调被饿死，随后 `require_arm_health` 触发
  粘性 stale（I-30 用 frames=2 未超 1 s）。修复：`refresh_scene` 末尾
  调用 `_refresh_arm_health_after_blocking`，spin 等待新鲜 `/lowstate`
  （`max(2 s, 2×lowstate_timeout)`）；新增单测；**616 passed**，已重建。
  失败回收确认右臂已在 rest（36.4 mrad），未发回位；栈停、视频恢复、
  `g1_arm_example` 恢复 on；最高右 51/左 46°C。**11:33 重新 prepare**：
  瓶心 (0.40290,-0.00702)（与 11:27 差 0.9 mm）、20 cm、接近 6 段/
  16.64 s、下探 2 段/4.83 s、MuJoCo lift 75.7 mm/final 73.8 mm/tilt 24.0°；
  plan `eced759e3e00866a…`、preview 11:34:05；preflight start_state
  11.4 mrad、手–髋 +18.9/+14.4 mm、右臂 rest 36.4 mrad、双臂 healthy
  （46/51°C），唯一 BLOCKER 为内置 `g1_arm_example`。当前 services 全 on、
  栈停、相机服务停、视频 on；**电量 52%**（47.7 V、-2.43 A）。**等待用户
  确认后重试；若等待较久/被碰动需重新 prepare；目标修正仍不可信；成功后
  非 rest 收尾/过热未解决。** 证据：
  `log/g1_agent/grasp_execute_2026-12-19_after_reposition.log`、
  `log/runs/20261219T023001Z-grasp_execute-397344-5cbf78/`、
  `grasp_prepare_2026-12-19_after_lowstate_fix.log`；详见 I-33。

- **2026-12-19 11:29：用户把瓶向桌内挪 72 mm；11:27 新 20 cm 计划
  回放正常、preflight 通过（待确认执行）；电量 55%（I-32）**：
  11:27 frames=5 两次测量 `orange_cap`、瓶心约 (0.4032,-0.0077)、cap 高
  0.182 m；11:27:57 prepare：瓶心 **(0.40380,-0.00709)**、table guard
  x_min 0.3237（前沿在瓶前约 80 mm）、20 cm pre-grasp、target
  [0.3949,-0.0545,0.0705]、接近 6 段/16.63 s、下探 2 段/4.82 s、MuJoCo
  无桌接触/手指×瓶 ≤0.7 mm、lift 75.8 mm/final 74.1 mm/tilt 24.3°；
  plan `3d2d2d5298b10880…`、preview 11:28:39。preflight：plan start_state
  偏差 **10.2 mrad**（right_hip_pitch，站姿轻漂）、手–髋 +20.5/+23.5 mm、
  右臂 rest 15.4 mrad、双臂 healthy（左 46/右 50°C）；唯一 BLOCKER 是内置
  `g1_arm_example`。当前 services 全 on、栈停、相机服务停、视频 on；
  本轮未发手臂命令。**电量 11:29 读数 55%（48.0 V、-2.43 A、24–29°C）**，
  建议先换电/充电或尽快执行短尝试。**等待用户明确确认后才可 execute；
  等待较久/机器人被碰动需重新 prepare。** 证据：
  `log/g1_agent/grasp_reposition_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_reposition.log`；详见 I-32。

- **2026-12-19 11:24：live 瓶测量根因已修（frames=2→5 + orange_cap 锚点
  门禁）；桌 guard/MuJoCo 回放防呆；11:23 新 18 cm 计划回放正常，但瓶子
  紧靠桌沿，建议先挪瓶再试（I-31）**：
  只读相机对比（rest）确认：`frames=5` → `orange_cap`、瓶心约
  (0.3328,-0.0036)、cap 高 0.181 m；`frames=2` → `body_known_radius`、
  瓶心偏 12–28 mm、cap 高 0.272 m（假），随手臂入镜更差。修复：
  `--scene-frames` 默认 **5**；`validate_live_scene` 在 plan 用 orange_cap
  时拒绝 live 退化为 body fit，并校验 cap 高度差 ≤30 mm（真实数据回放：
  frames=2 被拒绝，frames=5 正常；对旧 plan 因场景移动 27.5 mm 被瓶心
  门禁拒绝）。I-30 后场景再变：11:16–11:23 瓶心稳定在
  (0.3315–0.3331, -0.0032)，table x_min 0.329–0.333（几乎等于瓶心 x），
  倾角约 5°；照片 `log/g1_agent/scene_diag_2026-12-19.jpg` 显示瓶直立但
  **紧靠桌前沿**。11:19 prepare 因此出现 MuJoCo 假成功（瓶从 guard 桌沿
  掉落 -4.29e6 mm 仍 exit 0）。修复：`moveit_plan_staged.py` 把 table
  guard `x_min` 取 `min(table.x_min, 瓶心x - 瓶半径 - 20 mm)`（本次
  0.329→**0.278**，保守覆盖瓶足印）；`mujoco_play_staged.py` 对 final rise
  不在 [-20,200] mm 或 tilt >45° 返回 exit 2。11:23 prepare：场景
  11:23:20、瓶心 (0.33148,-0.00318)、orange_cap、18 cm、接近 7 段/
  20.11 s、下探 2 段/5.83 s、table guard x_min 0.278、MuJoCo 无桌接触、
  抬升 77.0 mm/final 76.6 mm/tilt 23.1°、plan `1198eafb37276606…`；
  preflight start_state 0.3 mrad、手–髋 +18.4/+25.7 mm、右臂 rest
  17.3 mrad、双臂 healthy（46/49°C）；唯一 BLOCKER 是内置
  `g1_arm_example`。当前 services 全 on、栈停、相机服务停；本轮未发手臂
  命令。**建议先把瓶子向桌内挪 ≥10 cm 并确认桌/机器人是否移动，再重新
  prepare；不要直接执行 11:23 计划。** 证据：
  `log/g1_agent/live_bottle_diag_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_live_fix.log`、`scene_diag_2026-12-19.jpg`；
  详见 I-31。

- **2026-12-19 11:14：默认严格门禁真机尝试在接近 cp2 安全中止；自动回位
  真机成功（I-30）**：
  用户确认后用 11:06 的 18 cm 计划 `execute --yes`（默认严格门禁，未启用
  `--live-target-correction`）。臂健康/rest 门禁、单实例栈、右肘 ±0.1 rad
  自检通过；cp1 与 cp2 第 1 片接近成功（各 3.3/3.1 s，`error_code=0`）。
  在复用 cp2 第 2 片前刷新 live scene 时，瓶心测量相对 plan 偏 **37.7 mm
  > 20 mm**（`axis_source=body_known_radius`；startup 12.6、cp1/cp2
  11.5→37.7 mm），`run_live_grasp` 立即中止，**未张手/未下探/未接触瓶**。
  failure_recovery 调用 `return_right_arm.sh`（live scene 可用，未触发缓存
  fallback），同栈 2 段回位成功：18.85 s、动作均 `error_code=0`、
  MotionGuard 无停止、手闭合；回读右臂 rest **17.7 mrad**、healthy；
  全程温度最高 **49°C**，无过温。随后停栈、相机服务停、视频恢复，并手动
  恢复 `g1_arm_example` on；当前 services 全 on、栈停、`/arm_sdk` 1 个内置
  发布者、右臂 rest 17.7 mrad、双臂健康（46/49°C）；`current_pose`/
  `current_hands` 已刷新。本次验证了 I-29 严格门禁、接近 piece 复检、
  自动回位真机路径；未验证缓存 fallback、目标修正或下探门禁（提前中止）。
  **发现 live 瓶测量在手臂入镜后退化为 `body_known_radius` 并漂移 37.7–39.8 mm，
  是下一步要修的核心问题；在此之前不要启用目标修正。** 旧 11:06 计划因
  自检/回位后 start_state 已变，需重新 prepare。证据：
  `log/g1_agent/grasp_execute_2026-12-19_strict.log`、
  `log/runs/20261219T021203Z-grasp_execute-388801-e3fa2b/`；详见 I-30。

- **2026-12-19 11:10：I-28 后续离线修复完成（I-29）；11:06 重测瓶/桌移动
  45.5 mm，新 18 cm 计划已准备、未执行**：
  ① 遮挡自动回位：`plan_return.py` live 失败/HTTP 400 → 缓存
  `bottle_scene.json`（≤1800 s，fail closed，`--require-live-scene`），
  `return_right_arm.sh` 同步 fallback max age 到 `run_staged_plan`；测试
  32 项，`test_failure_recovery.py` 76 passed。② 下探：默认严格门禁
  （12 mm/1.25°）；可选 `--live-target-correction` 有界修正（≤20 mm xy/
  30 mm z/2°；离线复现 91.43%→100%，见
  `descent_target_correction_2026-12-19.log`）。③ 接近：默认复用同一计划
  剩余 pieces，每片前刷新 live scene/guard/状态/起点偏差检查；失败则重规划；
  `--replan-every-approach-piece` 恢复旧行为；另加 `predescent` /
  `descent_failure` 诊断（arm q、waist、raw live scene、目标/修正）。
  ④ `prepare` 增加 180/150 mm approach guard 回退。全仓 **612 passed**，
  `g1_moveit` 已重建并与源一致。
  **11:06 重测**：瓶心 (0.37721,0.00310)→**(0.33708,0.02408)**（45.5 mm），
  桌面边缘也移 20–40 mm；3 次 `/scene` 稳定、`orange_cap`、瓶高 180.6 mm；
  可能与关机时右臂下落碰桌或桌/底座移动有关，**待用户确认现场**。新计划：
  18 cm pre-grasp、闭手接近 7 段/19.99 s、开手下探 2 段/5.25 s、MuJoCo
  抬升 77.3 mm；plan `f535ebe2942ddda3…`；preflight start_state 偏差
  0.1 mrad、手–髋 +23.9/+20.5 mm；旧 10:17 计划作废。机器人当前右臂 rest、
  双臂健康（46/49°C）、`g1_arm_example` on、栈停；相机服务已停、视频恢复；
  本轮未发任何手臂命令。**下一步需人工确认瓶/桌位置后决定**：默认严格
  门禁（安全中止）或显式 `--live-target-correction`（依赖 live 场景可信）；
  成功后停栈仍可能把右臂留在非 rest 位并继续发热，尚未解决。详见 I-29。

- **2026-12-19 10:38：I-27 真机复测失败（I-28）；重启后右臂已回 rest，
  未再发命令；后续修复见 I-29**：
  用户 10:04 开机后，右腕 roll 偏 rest 104.4 mrad；经确认用临时
  `handover_rest_tolerance:=0.12` 只动 j26 +0.1044 rad 慢速回位（1.15 s、
  `error_code=0`），rest 偏差回到 11.2 mrad。10:17 重新 prepare（瓶心
  (0.37721, 0.00310)，20 cm pre-grasp，6 段接近/2 段下探，MuJoCo 抬升
  75.1 mm），用户确认后 10:19 execute --yes：健康/rest 门禁、单实例栈、
  右肘 0.1 rad 去/回自检均通过；接近段 200 mm 下 cp2 无效→跳过，
  `q_pre` 处 200 mm 当前状态无效→180 mm 回退，7 个 arm 动作 + 张开手
  全部 `error_code=0`。10:21:09 下探 `compute_cartesian_path` 只到
  **91.43%**，报 `LiveGraspError`（未下探/未合手/未抓瓶）；随后自动
  `failure_recovery` 尝试 `return_right_arm.sh`，因手臂挡住相机、
  live scene 返回 HTTP 400（服务器日志 `Mean of empty slice`）失败；
  `j22` 已 68°C ≥65°C，恢复逻辑停栈并报 **POWER OFF NOW**。**停栈后**
  手臂仍使能保持 `q_pre`，`j22` 从 74°C 继续升到 **86°C**（用户随后
  关机重启才冷却）。10:37 只读检查：双臂健康、mode=1/motorstate=0、
  左/右最高 40/44°C（j22 41°C）、右臂 rest 偏差 27.3 mrad（j26=-0.1062）、
  双手闭手 rest；`g1_arm_example` on、栈停、`/arm_sdk` 内置发布者；
  重启后未再发任何手臂命令。**后续修复（I-29，11:10 离线完成；未真机复验）**：①
  `return_right_arm.sh`/`failure_recovery` 在 live scene 被遮挡/400 时
  改用计划或缓存场景回 rest；② 下探 91.4% 的离线复现（记录实际 q、比较
  10/20 mm guard 与 live 瓶心/桌面漂移）；③ 接近 51 s（7 次 q_pre 重规划）
  的肩 pitch 过热与 warn/stop 策略。**修复并离线验证前不要重试抓取，
  不要复用 10:17 场景/计划。** 证据：`log/g1_agent/grasp_execute_2026-12-19.log`、
  `grasp_prepare_2026-12-19.log`、`wrist_recovery_2026-12-19.log`、
  `post_failure_restart_2026-12-19.log`、
  `log/runs/20261219T011936Z-grasp_execute-368923-0131c3/`；
  详见 I-28。

- **2026-12-18 21:55：I-26 的离线修复完成（未真机验证）；机器人仍关机冷却**：
  修复了 I-26 的三个问题：① 固定 checkpoint + 200 mm 接近 guard 边缘敏感
  → 接近重规划改为 guard 阶梯（200→180→150 mm）+ 目标必须通过
  `/check_state_validity`；当前 checkpoint 无效/规划失败时跳过并尝试
  `q_pre`，全部失败才中止；② 非 rest 位长时间无监控 → `run_live_grasp`
  订阅 `/lowstate`，mode≠1 / motorstate≠0 / 温度≥65°C 立即 fault，55°C
  警告，右臂非 rest 无进展 60 s / 绝对 180 s fault；规划/服务调用带 hold
  deadline；③ 失败后留在非 rest 位 → `grasp_session execute` 启动前 arm
  health gate，失败自动 `failure_recovery`（健康→同栈回 rest 后停栈；
  不健康→停栈 + POWER OFF；回位失败→保持 engaged 并报告）。
  新增 `src/g1_moveit/arm_health.py`、`tools/arm_health.py`、
  `tools/failure_recovery.py`、`scripts/arm_health.sh`、
  `scripts/recover_after_failure.sh`；`ai_preflight` 现在报告臂健康并在
  “无栈 + 右臂非 rest / mode=0 / 过温”时报 BLOCKER。MoveIt 离线复现显示：
  200 mm guard 下 cp3 只能容忍约 197–200 mm，cp4 约 214–221 mm，cp5 约
  245–251 mm，`q_pre` 约 260–265 mm；200 mm 下 cp2→cp3/q_pre 常返回 `-2`，
  180/150 mm 下可稳定规划；`_plan_approach_segment` 在无漂移/roll+7.7/
  pitch+7.7/yaw+7.7 mrad 下均能在 180 或 200 mm 选中有效目标。全仓测试
  **573 passed**，`g1_moveit` 已重建。**未真机复测**；开机后先
  `./scripts/ai_preflight.sh` + `./scripts/arm_health.sh` 只读检查，再重新
  `prepare`，不要复用 20:51 场景/计划。证据：
  `log/g1_agent/repro_cp3_2026-12-18.log`、
  `repro_margins_2026-12-18.log`、
  `repro_guard_plan_2026-12-18.log`、
  `validate_adaptive_approach_2026-12-18.log`；详见 I-27。

- **2026-12-18 21:18：右臂保护解除后自行重新使能并升起；用户已关机，机器人离线**：
  21:12:47 停栈后 `/arm_sdk` 0 发布者、`g1_arm_example` off、栈停；21:16
  实测右臂 j22–j28 已从 mode=0 变回 **mode=1**，位置升到
  `[-0.219,-0.984,0.190,0.637,0.352,0.471,-0.283]`（接近最后命令的
  checkpoint 2）；j23 温度读数 **(77,111)°C**、`motorstate=0`。期间没有新
  命令/发布者，判断是保护解除后低层重新使能并朝最后 `/arm_sdk` 目标移动。
  已请用户立即关机；21:18 机器人已 SSH/DDS 不可达，应为已关机。**重新开机
  后先只读检查右臂 mode/温度/`motorstate`/姿态，正常前不要使能
  `g1_arm_example` 或重启栈；不要复用本轮计划。任务失败后必须先回
  handover rest（硬规则 13）。** 证据：`log/g1_agent/lowstate_now2.txt`、
  `pose_up_t1.json`；详见 I-26。

- **2026-12-18 21:13：右臂在 checkpoint 2 长时间保持后过温/保护并掉落；栈已停，
  右臂 mode=0，等待关机冷却**：
  换电后相机服务/自检/checkpoint 1→2 均成功；checkpoint 3 因固定目标与实时
  200 mm guard 碰撞而无法规划（腰部漂移 7.7 mrad）。诊断约 13 分钟后右臂
  j22–j28 全部 mode=0、j23 温度 73–75°C、`motorstate=512`，手臂被动落到
  `[0.147,-0.097,0.285,1.044,0.331,0.487,-0.307]`，MoveIt 模型与髋部有
  1–7 mm 自碰撞；期间没有新的臂/手命令。21:12:47 已通过
  `./scripts/run_g1_moveit.sh stop` 停止栈，`/arm_sdk` 0 发布者，未再发命令；
  相机服务已停、`video_hub_pc4` on。当前 `ai_sport` on、`g1_arm_example` off；
  右臂仍被动，左臂/腰接近 rest。**请正常关机冷却；右臂 mode 恢复和温度正常前
  不要使能 `g1_arm_example`、不要重启真机栈或复用本轮计划/场景。** 证据：
  `log/g1_agent/grasp_resume_2026-12-18.log`、
  `grasp_resume_direct_2026-12-18.log`、
  `grasp_resume_direct_retry_2026-12-18.log`、`lowstate_now.txt`、
  `lowstate_after_stack_stop.txt`、`arm_sdk_now.txt`、
  `pose_after_drop_cleanup.json`；详见 I-26。

- **2026-12-18 20:41：抓取重试在启动真机栈前因 `g1_arm_example` 切换等待过短
  中止；电池 30%，建议换电后再试**：
  用户确认后执行 `./scripts/g1_grasp_session.sh execute --yes`，在
  `robot_services.py switch g1_arm_example off` 处报
  `g1_arm_example did not reach the requested state`（8 s 轮询窗口），但切换
  实际约 15 s 内完成。失败发生在启动真机栈之前：没有启动
  `run_g1_moveit.sh`、没有 `/arm_sdk` 目标、没有手臂/手爪动作；cleanup
  停止相机服务并恢复 `video_hub_pc4`。当前 `g1_arm_example` off、
  `/arm_sdk` 0 发布者、`ai_sport` on、真机栈停；臂姿态相对 prepare 变化
  ≤0.00009 rad。`tools/robot_services.py` 轮询已从 8 s 改为 30 s。电池实测
  SoC 30–31%、46.0–46.1 V、约 -2.3 A（约 105–110 W）、电芯 3.540–3.556 V
  （Δ≤8 mV）、25–30°C、SoH 94%、alarm_status=0；健康正常但电量低，建议
  换满电电池；换电重启后需重新 `prepare`。证据：
  `log/g1_agent/grasp_execute_2026-12-18_after_deploy.log`、
  `log/runs/20261218T113902Z-grasp_execute-199272-c1a93d/`、
  `log/g1_agent/bmsstate_2026-12-18.txt`、
  `log/g1_agent/current_pose_2026-12-18_after_failed_switch.json`。

- **2026-12-18 20:36：I-24 相机服务修复已部署；新抓取计划已准备，待确认执行**：
  用户确认后，将 `robot_service_bundle_2026-12-18.tar.gz`（sha256
  `963f9bb0…`，protocol 2）部署到机器人；旧文件备份为
  `*.bak.20261218`。新 `live_scene_server.py` / `measure_scene.py` 的 sha256
  与工作区一致，`/health` 校验通过。5 s 超时下连续 6 次 `/scene?frames=2`
  成功（0.784–1.050 s），`LiveSceneWatcher` 同条件 5 次 0.801–0.824 s。
  `prepare --sim-verify` 成功：场景 `2026-12-18T20:35:27+09:00`，瓶心
  `(0.389088, 0.017997)`，20 cm pre-grasp，approach 220 点/7 段/21.87 s、
  descent 51 点/2 段/4.96 s，MuJoCo 上抬 74.8 mm；plan artifact
  `500588621ec1228b…`，preview `c70f0322…`。真实栈未启动，
  `g1_arm_example` 开、`ai_sport` 开、`video_hub_pc4` off，机器人侧 live scene
  服务运行中；`/arm_sdk` 仍是内置发布者，preflight 因此报 BLOCKED（`execute`
  时会关闭 `g1_arm_example`）；没有发送抓取动作。`frames=2` 的瓶高读数受
  depth 边缘飞点影响（约 0.27 m），同帧旧备份代码同样复现，不是本次修改
  引入；`prepare` 用 5 帧中位数正常（0.181 m），live guard 不比较高度。
  证据：`log/g1_agent/deploy_2026-12-18/`、
  `log/g1_agent/grasp_prepare_2026-12-18_after_deploy.log`、
  `tools/fixtures/grasp_preview.json`；详见 I-24。

- **2026-12-17 14:24：同一 engaged 栈内完整慢速回位真机验证通过（I-23）**：
  默认 0.10 容差启栈（起始右肘 0.9759，距 rest 0.008），同一个栈内完成：
  `down_to_test_pose` 右肘 → **0.69365 rad**（3.0 s，峰值 0.141 rad/s）→
  `hold_2s` 原地保持 2 s → `slow_home` 7.5 s 回 **0.98375 rad**（峰值
  0.058 rad/s）。三段 action 均 `error_code=0`；MotionGuard 跟踪峰值最大
  **0.025 rad**（0.18 rad 阈值），没有停止；0.69365 的 2 s 保持（上次 fresh
  失败的点）这次跟踪峰值 0.013 rad。测试后停栈、恢复 `g1_arm_example`；
  右臂约 0.9811 rad，`/arm_sdk` 回内置发布者。证据：
  `tools/fixtures/same_stack_return_plan.json` 与
  `tools/fixtures/same_stack_return_2026-12-17_{dry,exec,stack}.log`。

- **2026-12-17 14:20：默认 0.10 拒绝路径真机验证通过；0.20 容差受控恢复（I-23）**：
  先在 engaged 栈内把右肘移到 **0.8280 rad**（距 rest 0.15575 rad），停栈后
  仍保持；以默认容差 0.10 重启，发送 +0.05 rad 小目标，节点在发帧前拒绝，
  action `error_code=-1`，右肘保持 0.82794 rad；日志显示
  `right_elbow_joint=+0.828 rad is 0.156 rad from ... (tolerance 0.100 rad)`。
  随后为了避免手臂卡在 non-rest，停栈并以测试容差 0.20 重启，慢速把右肘
  从 0.8279 收回约 0.9839；action `error_code=0`，最终右臂约 0.9758 rad，
  默认容差偏差为 None。测试栈已停、`g1_arm_example` 已恢复、视频开，
  `/arm_sdk` 回内置发布者。证据：`tools/fixtures/default_reject_test_2026-12-17_*`。

- **2026-12-17 14:16：默认 0.10 容差的接受路径真机验证通过（I-23）**：
  当前右臂在 0.93354 rad（距 rest 约 0.050 rad）。关闭 `g1_arm_example` 后
  以默认 `handover_rest_tolerance=0.10` 启动新栈，发送右肘 +0.05 rad 慢速
  回位目标（0.9335 → 0.9835）；节点允许交接，action `error_code=0`，右肘
  最终约 **0.97374 rad**（距 rest 约 0.010 rad）。随后已停栈、恢复
  `g1_arm_example`（开）、视频开，`/arm_sdk` 回到内置发布者。默认 0.10 的
  **拒绝**路径仍需把手臂放到 >0.10 rad 的位置才能真机验证（需要受控恢复）。
  证据：`tools/fixtures/default_accept_test_2026-12-17_*`。

- **2026-12-17 14:11：硬门禁拒绝路径真机验证通过（测试容差 0.02 rad，I-23）**：
  停旧栈后右臂仍在 0.93356 rad；新栈以 `handover_rest_tolerance:=0.02` 启动，
  发送右肘 +0.05 rad 小目标。节点在发任何 `/arm_sdk` 帧前拒绝，action
  `error_code=-1`；日志为
  `REJECTED goal: refusing fresh /arm_sdk handover: measured right_elbow_joint=+0.934 rad is 0.050 rad from ... (tolerance 0.020 rad)`。
  右臂前后均 **0.93354 rad**，没有 weight ramp；随后测试栈已停，
  `g1_arm_example` 已恢复，`/arm_sdk` 由内置发布者占用、视频开。默认 0.10
  的动态拒绝/接受路径尚未真机复测（0.29 rad 起点已被离线和单测确认会被拒）。
  证据在 `tools/fixtures/guard_test_2026-12-17_*`。

- **2026-12-17 14:05：已加非休息位 fresh 交接硬门禁（I-23，尚未真机验证）**：
  `trajectory.py` 的 `G1TrajectoryNode._guard` 现在在 weight<1 的 fresh
  交接目标提交前，用内置 rest 姿态检查全部 arm_sdk 关节；任一关节偏差超过
  `handover_rest_tolerance`（默认 **0.10 rad**）就拒绝目标（action 返回
  `INVALID_GOAL`，不产生 weight ramp / 轨迹帧）。同一已 engaged 栈在
  weight=1 后不受影响；`g1_moveit.launch.py` / `g1.launch.py` /
  `g1_real.launch.py` 暴露了容差参数。新增单测覆盖 rest 接受、手臂/腰偏离
  拒绝、容差边界；全仓 **352 passed**，包已重建。旧真机进程仍保持
  0.93354 rad（仍是旧代码），门禁尚未做真机复测。

- **2026-12-17 13:55：非休息位 fresh `/arm_sdk` 交接真机测试失败（I-23）**：
  用户确认后在重启后的机器人上先做右肘 0.1 rad 自检（往返成功），再慢速
  把右肘移到 **0.69365 rad**（手–髋间隙离线约 +23.5 mm），停栈后确认手臂
  保持该非休息位；重新启动真机栈，计划首个动作是 **2 s 原地保持**（weight
  ramp 测试）。实际首次保持被 MotionGuard 以右肘 **0.250 rad** 跟踪误差
  停止：手臂在 ramp 初段仍被内置控制器向 rest 拉，从 0.69365 升到约
  **0.93354 rad**；第二条 7.5 s 慢速回位没有执行。新的 cancel hold 生效：
  真机栈仍运行、`/arm_sdk` 恰好 1 个发布者 `g1_trajectory`、`auto_release_after=0`、
  手臂稳定保持在 0.93354 rad，没有释放回休息位；`g1_arm_example` 保持关闭。
  结论：固定目标 + 慢速 ramp 仍不足以在非休息位 fresh 交接时阻止内置控制器
  拉向 rest。下一步待定：硬门禁（禁止非休息位 fresh 交接）或试验 weight=1
  立即接管。测试计划/日志在 `tools/fixtures/handover_test*`。

- **2026-12-17 13:45：2.049 rad 回位异常定位并完成代码修复（I-22，尚未真机复测）**：
  昨晚回位第一段只要求右腕 roll 变化 0.294 rad，MotionGuard 报 2.049 rad；
  手臂最终回到开机休息位，与起点差约 2.03 rad。检查发现 weight ramp 在
  第一个目标才开始，且交接期间 `target` 每个 tick 跟随 measured；取消/安全
  停止又会 `request_release()`，手臂被内置控制器带回休息位。
  已改为：交接固定保持起点；取消/安全停止调用 `request_hold()`，保持当前
  实测姿态并禁止自动释放；`g1_grasp_session` 当时失败默认保留真机栈（历史
  行为，2026-12-18 已改为先自动回 rest）、默认 `--auto-release-after=0`，
  可用 `--stop-stack-on-failure` 恢复旧行为。
  单测 **348 passed**，包已重建；没有进行真机复测。机器人今天已重启，
  `g1_arm_example` 开启、`/arm_sdk` 为内置发布者，双臂在开机休息位附近。

- **2026-12-16 21:39：右臂已回到起始点附近；慢速回位计划被安全停止（I-21）**：
  右手先慢速合到 CLOSED；桌子由用户移开，但相机仍被回位手臂遮挡，live scene
  测不到瓶体。新增并用 `--skip-live-scene-recovery`（仅限
  `scene_occluded_return=true` 回位计划）执行约 46 s 的 7 段慢速反向路径。
  第一段被 MotionGuard 以右腕 roll 跟踪误差 2.049 rad 安全停止；停栈后右臂
  实际位于 `[0.29394,-0.20914,0.05912,0.98896,-0.13697,0.04008,0.01944]`，
  与 21:19 起始点最大差 **0.0274 rad**，右手闭合，手–髋 +20.6/+15.0 mm。
  慢路径没有完整执行；当前栈停、`/arm_sdk` 0、相机服务停、视频恢复。

- **2026-12-16 21:07：live guard 判定修正（未真机复测）**：
  `run_live_grasp` 不再把计划的 20 mm 抬高 guard 当成实时当前状态的硬门槛。
  实时状态按实测桌面 + 5 mm floor 检查（`--live-table-margin`，不得低于 5 mm）；
  规划优先用计划的 20 mm guard，当前状态在 20 mm 内时依次回退到 10 mm 和
  5 mm floor（`--plan-table-fallback-margin`）；每个候选都用实际
  `/check_state_validity` 确认当前状态。规划路径继续由 MotionGuard /
  LiveSceneWatcher 监视，kp/kd、行程、速度和 0.1 rad 自检规则未放宽。
  单测 **343 passed**，包已重建；尚未用新的计划做真机复测。当前相机瓶心仍偏
  27.5 mm、瓶高读数异常，不能直接拿旧场景复跑。

- **2026-12-16 21:00：左臂重力前馈真机测试通过**：
  以 `gravity_ff:=true` 启动真机栈，日志确认前馈覆盖左右两臂 15–28；
  `/arm_sdk` 唯一发布者为 `g1_trajectory`。左肩 roll 慢速（0.15 rad/s）
  0.1697 → 0.2697 rad，保持 2 s 后实测 0.2664 rad（静态误差 0.0033 rad）；
  回程后最终 0.1723 rad，action 均 `error_code=0`。停栈后左手–髋 +7.0 mm、
  右手–髋 +11.1 mm；未发现持续失稳。测试后栈停、`/arm_sdk` 0、视频恢复、
  `g1_arm_example` 关闭；`gravity_ff` 只在下次真机栈启动时生效。当前无有效
  抓取计划，旧的 20:06 场景已过期。


- **2026-12-16 20:58：身体复查、双臂回到开机休息位附近、左臂重力前馈已加入代码**：
  用户反馈回位后身体可能偏移。只读复查结果：当前 `mode_machine=5`，IMU
  roll/pitch/yaw 约 -0.39/+2.49/-1.30°，陀螺仪接近 0，29 个电机速度最大约
  0.026 rad/s；腿部相对 20:06 开机姿态最大约 0.015 rad（右髋 pitch），腰部
  pitch 差约 0.013 rad；头部相机桌面外参相对 20:06 仅偏 0.69 mm、法向差
  0.24°。没有发现持续失稳或身体相对桌面的偏移；机器人没有全局定位，无法
  量化整机在地面上的绝对平移。双臂最终与开机初值最大差：左 0.036 rad、
  右 0.0197 rad；左手–髋 +5.9 mm、右手–髋 +15.2 mm。真机栈停，`/arm_sdk`
  0，相机服务停，视频恢复，`g1_arm_example` 关闭。相机仍对瓶子报异常
  （瓶心偏 27.5 mm、高度读数 0.271 m），尚未确认是遮挡还是瓶子被碰动；
  旧的 20:06 场景不能用于下一次抓取。**左臂重力前馈已实现**：`gravity.py`
  和 `trajectory.py` 的默认范围改为左右两臂 15–28（左 15–21、右 22–28），
  仍不改 kp/kd，力矩仍限幅在关节范围的 50%；测试 **341 passed**，包已重建，
  **尚未做真机验证**。下次用 `gravity_ff:=true` 启动真机栈时生效。
- **2026-12-16 20:28：live 抓取首次真机部分执行——左臂复位成功，右臂停在接近
  checkpoint 2/6（I-16）**：
  用户确认后，在同一真机栈会话里执行左臂恢复（目标左肩 roll 0.22，最大
  0.119 rad，31 点/3.0 s，只动左臂，`error_code=0`），随后 `run_live_grasp`
  从闭手执行接近 checkpoint 1 和 2（各 3.2 s，action 均 `error_code=0`，
  MotionGuard 正常）。到 checkpoint 3 规划前，live runner 发现
  `right_hand_index_0_link` 与 20 mm 抬高长桌 guard 侵入 1.5 mm，立即停止；
  未张手、下探、合手，未抓瓶。该 guard 在实测桌面上方 20 mm，所以真实桌面
  余量约 18.5 mm（LiveScene 桌面差 0.3 mm/0.47°），不是实际碰桌。当前待决策
  点是：**规划用的 20 mm guard 被当作实际状态的硬碰撞检查**，kp=60 的跟踪
  残差（约 45 mrad）足以让状态落入 guard 1.5 mm。需要确认如何拆分“规划余量”
  与“实际安全余量”，或在检测到这种状态时做右臂小幅撤回再继续。停栈后左臂
  仍安全（+14.3 mm），真机栈/相机服务停、视频恢复、`/arm_sdk` 0；旧计划
  `start_state` 已变，场景确认窗即将过期，不能继续使用。旧的 20:07 条目为历史。

- **2026-12-16 20:07：重启后快速抓取链路已接入；真机待确认**：
  - 需要每次重启后重新测量，不能复用旧计划；用户重启后瓶心从
    `(0.40223,-0.00947)` 变到 `(0.359311,0.016621)`（约 49 mm）。
  - 新增 `./scripts/g1_grasp_session.sh prepare|execute|cleanup`：`prepare`
    只读刷新姿态/手态、从机器人 live scene 服务重测桌面/瓶子、启动并停掉
    隔离离线 MoveIt、生成分段计划、记录计划和场景哈希；`execute --yes`
    校验哈希/场景，只关闭 `g1_arm_example`，启动真机栈并确认
    `g1_trajectory` 是唯一 `/arm_sdk` 发布者，先做右肘 0.1 rad 自检，然后
    运行 `run_live_grasp`。
  - `src/g1_moveit/live_grasp.py` 实现保持 arm_sdk 的在线执行：每个接近
    checkpoint 和每个 Cartesian 段前从当前实测状态重新规划；下探根据完整
    实时 Cartesian 路径是否到达目标手位判断，允许 7-DoF 零空间不同；用
    `MotionGuard` 和 `LiveSceneWatcher` 监视。动作结束才停栈。
  - 新增已知瓶径测量/HTTP 服务 `/shutdown`（`measure_scene.py`、
    `live_scene_server.py`）、`tools/robot_services.py`（只允许切换
    `g1_arm_example` 和 `video_hub_pc4`）和 `scene_objects.py`。
  - **规划发现**：15 cm pre-grasp 在当前场景 20 mm guard 下被 MoveIt 判为
    中间插值状态碰桌（`error_code=-2`）；18 cm + 200 attempts 得到当前完整
    计划。`grasp_session.prepare` 已加入候选高度/多次尝试的回退；当前计划
    与 `tools/fixtures/grasp_preview.json` 已就绪。
  - 端到端 `prepare --sim-verify` 已走通：候选高度回退、离线移动栈启动/
    停止、场景测量、规划和 MuJoCo 回放全部通过。当前计划为 **162 点/6 段
    （16.02 s）+ 49 点/2 段（4.79 s）**，MuJoCo 瓶子上抬约 76 mm；场景测量
    时间为 `2026-12-16 20:06:13`，计划哈希见 `grasp_preview.json`。
  - 当前机器人状态：真机栈未启动；`g1_arm_example` 仍开；`/arm_sdk` 为内置
    发布者；`video_hub_pc4` 已恢复；机器人侧 live scene 服务已停；**本轮
    没有发送任何新的手臂/手爪命令**。当前计划、场景/手态夹具和 MuJoCo
    回放均有效；真机执行仍需用户确认。`run_live_grasp` 和其在线重规划尚未
    经过真机验证。全仓测试 **340 passed**。
- **2026-12-16 14:55：首个带安全层的接近段在无监控下执行；监视器 bug 已修但未复测
  （I-15）**：
  - 用户确认只跑 `approach_closed_1`；计划 scene 14:41，用户确认桌面/瓶子未动；
    14:51 重新测量差 0.7–1.5 mm，执行前 live RGB-D 检查通过（桌面 1.4 mm /
    0.20°，瓶心 0.5 mm）。为保留用户确认的轨迹，这次用
    `--scene-max-age-s 3600` 覆盖了默认 180 s 门禁。
  - 动作发出后，`_feedback_errors()` 把 ROS 2 feedback 的 `error`
    （`JointTrajectoryPoint`）当成 float 数组，抛 `TypeError`；只捕获
    `ValueError`，客户端退出且没有 cancel。trajectory 服务端继续执行并
    20 s 后自动释放。
  - 释放前右臂位置接近该段终点（最大关节差约 0.03 rad）；停栈后右臂回到
    rest `[0.2942, -0.2093, 0.0296, 0.9822, -0.1060, 0.0335, -0.0193]`。
    停栈后 live 场景仍在计划内（桌面 0.91 mm / 0.17°，瓶心 0.72 mm）；
    离线 MoveIt 当前状态 valid、0 contact；preflight 退出 0。没有发现碰撞。
  - 修复：`_point_positions()` 支持 `JointTrajectoryPoint.positions`/list；
    feedback 解析任何异常都转 guard fault 并 cancel；外层 finally 对残留
    active goal 再取消。单测已覆盖真实消息形状，全仓 327 passed，包已重建。
    **尚未真机复测**。
  - **新发现的运行约束**：释放 arm_sdk/停栈后手臂会回内部控制器/rest 位置，
    不会停在段终点。因此“execute one segment → stop → release → replan”无法
    累积到 pre-grasp；要真正抓取，必须保持 arm_sdk engaged 跨多段，或在保持
    状态下逐段重规划（硬规则 10 的严格满足还需要后者）。下一次真机动作前必须
    先定好这个流程，不能直接继续跑第二段。
- **2026-12-16 14:45：执行期实时安全层接入，并按最新场景重规划（抓取未执行）**：
  - 14:22 单关节验证后的姿态/手态于 14:40 重新保存；14:41 重新测量相机场景
    （瓶心 **(0.40223, -0.00947)**、桌面 z_at_origin -0.05465、总高 180.7 mm；
    详见 `tools/fixtures/bottle_scene.json`）。
  - 新离线计划：闭手接近 **143 点 / 14.18 s / 5 段**（最大行程 1.951 rad，
    已按 ≤0.45 rad 分段），开手 Cartesian 下探 **39 点 / 3.77 s**，
    target `[0.39573, -0.05516, 0.07128]`。MuJoCo 长桌回放无桌面接触，瓶子
    最终上抬 73.5 mm、倾斜 21.7°。新计划含 `scene.measured_at`。
  - 安全层实现于 `src/g1_moveit/runtime_guard.py`：场景新鲜度/一致性门禁、
    关节 tracking/torque/speed/timeout 监测、live scene watcher。机器人上部署了
    只读 `tools/live_scene_server.py`，14:44 实测每次约 2.2 s：桌面 0–2 mm、
    法向 <0.3°、瓶心 1–2 mm；高度在手臂进入视野时不可信，所以实时检查不比较
    高度。服务测试后已停止；`video_hub_pc4` 仍启用。
  - `run_staged_plan` 的 `--yes` 非 recovery 模式现在**必须** `--scene-url`，
    且计划 scene 必须是最新测量（≤180 s）；每个 arm step 前/后做 live scene
    检查，动作期间 watcher 持续查，超限/跟踪误差/扭矩/速度/数据超时会取消动作。
  - **没有执行新的真机动作**；`g1_arm_example` 仍关闭。下一次真机只跑
    `approach_closed_1`（33 点 / 3.20 s），结束后停栈、重测、重规划。当前仍
    不是执行器内部自动重规划；本文件与 [docs/live-safety.md](live-safety.md)
    写明了剩余限制。
- **2026-12-16 14:24：右肘单关节真机验证通过（抓取未执行）**：
  - 为清空 `/arm_sdk`，用官方 RobotState `ServiceSwitch("g1_arm_example", False)`；
    服务列表随后显示 `g1_arm_example=1`（关）、`ai_sport=0`（仍开）、
    `video_hub_pc4=0`；`/arm_sdk` 发布者 1→0。没有关 `ai_sport`，也没有进调试模式。
  - 真机栈用 `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true
    auto_release_after:=20.0` 启动；`/arm_sdk` 恰好 1 个发布者（`g1_trajectory`），
    参数确认 `gravity_ff=true`、`auto_release_after=20.0`。
  - `execute_plan` 先 dry-run 再 `--yes`：`right_elbow_joint` 0.9839→0.8839 rad，
    13 点/1.11 s；回程 target 0.9860、13 点/1.13 s；两次 action 都
    `error_code=0`，峰值 0.15 rad/s。20 s 后自动释放，然后
    `./scripts/run_g1_moveit.sh stop` 清栈。
  - 停栈后刷新 14:22 的 `current_pose.json` / `current_hands.json`。右肘当前
    0.9868 rad（相对测试前 +2.9 mrad）；相对 14:13 计划 `start_state`，左腕 roll
    从 0.0623 变到 0.1321 rad（约 69.8 mrad）。离线 MoveIt 对当前 43 关节状态
    `/check_state_validity`：**valid=true、0 contact**；preflight 只有
    “计划 start_state 已过期”这一条 BLOCKER（`/arm_sdk` 0、栈停、手–髋间隙
    都 > +21 mm）。
  - **没有执行抓取/接近段**；`g1_arm_example` 保持关闭，`ai_sport` 仍开。
    14:13 的静态计划因 `start_state` 与当前姿态不符，不能用于执行；按硬规则 10，
    真机抓取前仍必须先接实时场景更新和运行中接触保护。
- **2026-12-16 14:13：D435i 恢复，按当前场景重新测量并重规划（未动真机）**：
  用户重新插好头部相机 USB 线后，`lsusb` 出现 Intel `8086:0b3a`，
  `rs-enumerate-devices` 识别到 serial `243122075771`。当前姿态/手态已用
  `save_pose.py` / `save_hand_state.py` 于 14:10 刷新；相机 5 帧测量在 14:11
  完成。瓶心约 **(0.4022, -0.0078)**（已知 66.4 mm 瓶径拟合；自由拟合直径
  64.15 mm；橙色瓶盖中心 y 一致、x 差约 11 mm），总高 **181.7 mm**，桌面
  z≈**-0.0300**；可见桌面边缘 x 0.272..0.735、y -0.351..0.354。右肩到瓶心
  0.4977 m（z=0.047）/0.4785 m（h=0.08），仍够得着。`moveit_plan_staged.py`
  现在跳过已过期的 `moveit_plan.json` target，直接从当前场景计算 target；在
  长/抬高桌 guard（x 0.272..1.200、y ±1.000、桌面 +20 mm）下 OMPL 闭手接近
  152 点/15.05 s 切 5 段，开手 Cartesian 下探 39 点/3.80 s、fraction 1.000；
  最大关节行程 1.942 rad（右腕 roll），已按每段 ≤0.45 rad 切开。MuJoCo
  `--long-table` 回放无桌面接触，只有合手/抬升的瓶子接触（最大穿透 0.7 mm），
  瓶子最终上抬 **73.6 mm**、倾斜 21.6°。新计划
  `tools/fixtures/moveit_plan_staged.json`，回放图在
  `tools/fixtures/staged_replay_current/`。**本次没有启动真机栈，也没有向
  /arm_sdk 或手爪发任何命令；计划的 `start_state` 只对应当前姿态，真机执行前
  仍要先展示数字、等确认，并检查实时状态。**
- **2026-12-16 机器人智能体层（只读）已加入**：新增 `src/g1_agent`（工具注册/
  schema 校验/安全门/夹具世界快照/JSONL 审计/模型循环/CLI）。当前只注册
  `get_world_state`、`run_preflight`、`read_staged_plan`、
  `check_plan_start_state` 和 `robot_health`，全部 read-only；没有启动任何
  机器人栈，也没有动真机。可用 `PYTHONPATH=src python3 -m g1_agent tools`、
  `health`、`inspect-plan`、`ask`。当时全仓库测试 **312 passed**（2026-12-16；当前为 341）。
  设计见 [docs/agent-architecture.md](agent-architecture.md)。
- **20:15 项目防呆优化（机器人未动）**：新增只读 `./scripts/ai_preflight.sh`
  （检查栈/发布者/世界/夹具/计划指纹/左手-髋间隙）和
  [docs/ai-quickstart.md](ai-quickstart.md)（含新 AI 可直接复制的启动
  提示词）。`moveit_plan_staged.py` 现在先检查完整起始姿态有效，并把完整
  43 关节 `start_state` 写进计划；`run_staged_plan` 会核对 `start_state` 和
  MoveIt 当前状态有效性。I-14 已在 20:23 解除。
- **机器人 2026-12-15 约 17:58 重启；19:05 重新测量**（`tools/fixtures/bottle_scene.json`，
  头部 D435i，`teleimager` 未运行；测量用 19:01 的腰部角，姿态文件现在是 20:25
  测试后的版本）：
  瓶心约 **(0.3553, 0.0697)**（13:55 版是 (0.3895, 0.0140)；机器人站姿和腰部也变了），
  总高约 0.180 m，桌面 z≈-0.0310。右肩到瓶心 0.4723 m（z=0.047 处）/
  0.4712 m（h=0.08），可达上限 0.541 m——**够得着**。透明瓶身视觉中心不确定度
  约 ±5 mm（I-13）；旧快照见 `bottle_scene_2026-12-14.json` / `moveit_plan_2026-12-14.json`。
- **内置手臂动作服务已关**（19:15 左右）：用官方 RobotState
  `ServiceSwitch("g1_arm_example", False)`；服务状态 `g1_arm_example=1`（关）、
  `ai_sport=0`（仍开），没有进调试模式；`/arm_sdk` 发布者由 1 变 0。这个服务依赖
  内置运控，官方要求用 `/arm_sdk` 自主开发前关闭；需要恢复时
  `ServiceSwitch("g1_arm_example", True)`。
- **19:25 单关节真机测试通过**：真机栈 19:15 用
  `./scripts/run_g1_moveit.sh start rviz:=false`（headless）启动；当时 `/arm_sdk`
  恰好 1 个发布者，是 `g1_trajectory`，IDLE、0 条消息。测试 `left_elbow_joint`
  0.9833 → 1.0833 rad（+0.10 rad / +5.7°），去程 12 点/1.03 s、回程 12 点/1.01 s，
  两次 action 都 `error_code=0`；峰值 0.15 rad/s。结束后约 5 s 自动释放，`/arm_sdk`
  5 s 内 0 条消息、手臂稳定。释放后与测试前相比最大残余约 0.039 rad（腕部），
  左肘回到 0.9896 rad；`current_pose.json` 已于 19:26 刷新。
- **截至 20:33，真机栈和离线栈均已停止**；无 move_group，`/arm_sdk` 发布者为
  0。机器人仍站立，`ai_sport` 仍开、`g1_arm_example` 仍关。20:32 右臂抓取测试
  已执行到合手（未抬升），**用户确认瓶子确实抓住了**；桌子被用户移动过，静态
  场景没有实时更新。自动释放后右臂回到休息姿态，右手停在部分闭合的抓取手形。
  MoveIt 当前状态 valid；`./scripts/ai_preflight.sh` 因右手局部几何近似和 20:26
  计划 `start_state` 过期报 BLOCKED。**当时没有可重放的抓取计划；2026-12-16
  14:13 已按新场景重新生成，见上面的当前状态。**
- **19:54 重力前馈单关节真机测试通过**：真机栈以 `gravity_ff:=true` 启动，
  `/arm_sdk` 恰好一个 `g1_trajectory`；dry-run 右肘 0.9907 → 0.8907 rad，
  13 点/1.12 s。执行去程 13 点/1.13 s、回程 12 点/1.05 s，两次 action 都
  `error_code=0`，峰值 0.15 rad/s；约 5 s 后自动释放并停栈。测试后右肘
  **0.9828 rad**（比测试前低 0.0080 rad），手臂 2 s 内变化 <0.0001 rad；
  `current_pose.json` / `current_hands.json` 已于 19:55 刷新。**注意：去程和
  回程之间（19:54:41）触发了默认 5 s 的 auto-release，回程 0.19 s 后重新接手
  仍成功；多段抓取序列必须把 `auto_release_after` 调到 ≥20 s。** 本测试只
  验证了低位、小前馈；pre-grasp 处约 6.7 N·m 的高负载尚未真机验证。
- **20:04 分段前馈测试通过，但释放后左臂自碰撞**：用新写的
  `run_staged_plan` 只跑 `approach_closed_1` 及原路回程（32 点/3.10 s × 2），
  两次 action 都 `error_code=0`；回程的起点偏差 **33.1 mrad**（节点日志；
  runner 打印 34.1 mrad），更低负载测试好，但仍在 50 mrad 内。该段末端模型最大
  重力矩约 **3.36 N·m**（右肩 roll）。测试后停止栈，左臂却在交接/释放后漂移：
  左肩 roll 0.1986→0.0911、左肘 0.9897→1.033 rad，当前姿态经 MoveIt
  `/check_state_validity` 判定 `valid=false`（左闭合手与左髋最深 8.2 mm，I-14）。
  `current_pose`/`current_hands` 已刷新为 20:05；19:56 计划因此**作废**。机器人
  当前稳定但没有再次动作。
- **20:23 左臂复位成功**：用 `run_staged_plan --recovery` 执行
  `tools/fixtures/left_recovery_plan.json`（31 点/3.0 s，峰值 0.066 rad/s，
  最大变化 0.132 rad，只动左臂）。动作 `error_code=0`；当前左臂
  `[0.2899, 0.1979, -0.0163, 0.9896, 0.1319, 0.0466, -0.0068]`，MoveIt
  `/check_state_validity` 为 `valid=true`、0 contact；本地手–髋间隙
  **+18.1 mm**（右臂 +17.9 mm）。停栈释放后稳定。`current_pose`/
  `current_hands` 已刷新为 20:25；20:26 重新生成 15 cm 分段计划。
- **19:30 测试后重规划失败（安全发现）**：在 19:26 姿态下，MoveIt 的 `right_arm`
  起点在**右手张开**时产生 `right_hand_thumb_1_link` × `right_hip_pitch_link`
  碰撞；FixStartStateCollision 把起点移了 0.619 rad 才有效，但随后路径仍撞桌，
  `plan_kinematic_path` 返回 -2。实际**闭手**状态经 `/check_state_validity` 检查
  有效（0 contact）。所以“保持当前姿态先张手再抓”不可行。
- **替代路径的离线可行性已验证**：保持右手闭合，OMPL 规划到旧 `q_pre` 成功
  （166 点、16.41 s，最大行程 1.7774 rad，右腕 roll，仍需分段）；`q_pre` 处右手
  张开状态也有效（0 contact）。下一步应改成“闭手到 pre-grasp → 张手 → 下探”；
  后来复核发现 10 cm 对闭手太低，19:40 改为 15 cm 分段计划；19:54 测试后又用
  19:55 姿态重规划；分段 runner 已实现。20:04 测试后的左臂自碰撞已在 20:23
  解除，20:26 的计划已带完整 `start_state`；真机执行前仍要重新给数字并等确认。
- **20:26 新分段计划（左臂复位后重规划；20:32 已执行到合手，之后过期）**：把闭手接近终点从 10 cm
  改为 **15 cm**（旧 10 cm 的闭手在 MuJoCo 中离瓶 -1.1 mm；15 cm 闭手
  +35.0 mm、张手 +44.6 mm，MoveIt 闭手/张手 `/check_state_validity` 都 valid，
  起点当前状态也 valid）。新 `q_pre` 对应最大行程 **1.939 rad（右腕 roll）**；
  OMPL 153 点/15.13 s，按 0.45 rad 切成 **5 段**（3.20/3.50/3.00/3.00/2.43 s，
  峰值 0.15 rad/s）；张手后 Cartesian 下探 41 点/3.94 s，fraction 1.000
  （1 段，最大 0.426 rad）。文件：
  `tools/fixtures/moveit_plan_staged.json`；工具：
  `tools/moveit_plan_staged.py` + `g1_plan.launch.py right_hand:=real`；
  回放：`tools/mujoco_play_staged.py`（图片在 `tools/fixtures/staged_replay/`）。
  计划现在带完整 43 关节 `start_state`；`run_staged_plan` 会核对并拒绝旧计划。
  MuJoCo 回放（理想重力前馈）闭手接近时对桌最多 0.6 mm 擦碰、无瓶接触；开手和
  下探无接触，合手后抬升 77.2 mm、倾斜 23.1°。**真机 runner（分段 action +
  `/g1_hand/right/grip` 编排）已实现；20:32 执行到合手，手爪报告
  `grasped: fingers stalled 1.17 rad short of the closed pose`；用户确认
  **瓶子确实抓住了**。桌子被用户移动过，静态场景没有实时更新。执行后手形已变，
  计划 `start_state` 不再匹配。

  **20:32 右臂测试结果/实时反馈要求**：计划 8 步全部执行，arm action 均
  `error_code=0`；手爪合手成功、用户确认抓住了瓶子。关键问题是程序完全依赖
  静态场景和预计算关节轨迹：用户移动桌子后，程序既不知道桌面位置变了，也没有
  运行中的实时重算/接触保护；此外规划回放对桌的余量只有 0.6 mm，也太薄。
  以后改用实时闭环（见硬规则 10），不再直接跑这类静态轨迹。
- **重力前馈低位单关节已通过，高负载未验证；默认关闭**：无 `tau` 前馈时 MuJoCo
  静置
  kp=60 的误差为 0.107 rad（15 cm pre）/0.094 rad（grasp），手端低约 59/49 mm；
  所以不能直接执行上述 15 cm 计划。`src/g1_moveit/gravity.py` 用
  `g1_29dof_with_hand_rev_1_0.xml` 算重力矩；`trajectory.py` 新增
  `--gravity-ff`（默认覆盖左右两臂 15–28；2026-12-16 20:58 从仅右臂 22–28
  扩展；tau 随 arm_sdk weight 缩放，限幅为关节力矩范围的 50%，不改 kp/kd/q）。q_pre 的模型力矩约
  `[-6.70, -1.17, -2.96, -1.02, -0.50, -0.52, 0.02]` N·m。
  `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true` 才启用；
  19:54 右肘低位测试、20:04 分段测试都已用它执行。**I-14 左臂已复位；下一步是
  用户确认后做真机抓取测试。** 真机 tau 响应方向已通过低位和约 3.36 N·m 分段
  测试，pre-grasp 的约 6.7 N·m 系数尚未验证。
- 单测：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q` 当时已通过
  **276 项**（2026-12-15 20:21，含 `test_staged_executor.py`）。20:26 离线栈
  启动后又已停止，`/arm_sdk` 发布者为 0。
- **不用腰，右臂单独**：侧抓瓶身（当前 `GRASP_HEIGHT=0.10`，接近方向向下 30°、
  两指上下分开）IK 残差 **0.02 mm / 0.0°**（`tools/ik.py`，只用 7 个右臂关节）。
  没有给腰部下发角度变化（arm_sdk 权重交接时腰部目标保持当前实测值，19:25 的
  0.1 rad 测试也如此）；MuJoCo 里腰的 roll/pitch 会有约 0.012–0.029 rad 的被动下垂（I-13）。
- **`mujoco_bottle.py` 的 TARGET_DY 符号曾经写反了**：`+0.030` 让整个掌/指插进瓶身
  **42 mm**（就是用户说的"穿模"）；改回 `-0.045` 后张开手离瓶身约 **12.8 mm**
  （h=0.10，I-12）。
- **抓取结果**：静态把张开手放目标点再合手（h=0.08）只有 ~9 mm（I-9）；先接近再合手
  的完整序列能托起 ~76–87 mm（h=0.10/0.08，I-10/I-12/I-13）。当前默认 `GRASP_HEIGHT=0.10`
  （桌面余量；h=0.09/0.095 会把瓶子碰下桌）。接触在 thumb_2/index_1/middle_1；
  仿真 mu=0.7、自碰撞关闭、瓶身会滑移并倾斜 ~18–20°。20:32 真机已执行到
  合手，**用户确认瓶子确实抓住了**；未做抬升/搬运。
- **MoveIt 离线规划 + MuJoCo 回放（I-11/I-12/I-13）**：[docs/moveit-plan.md](moveit-plan.md)。
  `g1_plan.launch.py rviz:=false`（domain 77，无 /arm_sdk，headless）+ `tools/moveit_plan.py`
  生成 `tools/fixtures/moveit_plan.json`（**186 点/18.4 s，瓶心 (0.3553,0.0697)，
  手从 rest 旋转 46.8°**；19:05 版，基于测试前姿态），再
  `tools/mujoco_play_moveit.py --headless` 回放。
  OMPL 157 点 + Cartesian 30 点，终点误差 0.0051 rad；规划命令墙钟约 6.8 s。
  规划阶段 `thumb_2`–桌最大 0.2 mm；手位比规划低 8.9 mm（腰被动下垂
  −0.018/+0.024）；合手+抬升瓶子 +77.0 mm、倾斜 20.2°，最大穿透 1.4 mm。
  **最大关节行程 1.758 rad（右腕 roll，第 156 点），真实栈执行器默认
  max_excursion=0.6 会拒绝**。13:55 版试过的低行程 IK 分支（1.064 rad）的 OMPL
  路径撞桌，不能用；本版未重试。计划假定右手已张开（真机手仍闭着），用的是
  19:01 的姿态；19:25 真机测试后姿态已变（19:26 的 `current_pose.json` 已被
  20:25 版本覆盖），抓取前必须重规划。单关节验证和 `approach_closed_1` 分段
  测试已通过。`teleimager` 未运行；20:32 已执行到合手，用户确认瓶子抓住了
  （桌子被用户移动过），未做抬升/搬运。
- 历史（2026-12-14）：上次真机测试失败后机器人被用户**关机**；当晚又开机并换了瓶子，
  当时没有残留进程在写 `/arm_sdk`（`./scripts/run_g1_moveit.sh status` 复查），
  用户说"不要动腰部"。
- **MuJoCo 场景**：`python3 tools/mujoco_bottle.py --still ...`（`--grasp` 是静态放在
  目标点的合手/抬升，以前 h=0.08 时只有 ~9 mm；修正成 `xdir=-Z` 后这个静态测法
  会把瓶子打飞，**它不是有效抓取检查**。完整序列看 viewer/I-10/I-11/I-12；
  `--open-only` 只看张开姿态）。渲染在 `docs/img/bottle-scene.png`、
  `docs/img/bottle-grasp-open.png`、`docs/img/moveit-plan-rviz.png`。
  宽景改成侧面机位（azimuth 100），避免桌子在正面视角下挡住腿、看起来像穿模；
  机器人到桌面最近处实际还有 **16.7 cm** 间隙（`left/right_hip_roll_link` 到桌面）。
- **交互式查看**（只在本机，不动真机）：`MUJOCO_GL=glfw python3 tools/mujoco_view_bottle.py`。
  从安全高度（目标上方 **20 cm**；10 cm 处真实闭手会碰瓶）开始：保持真机的手位
  （闭手）→ 张开右手 → 垂直下落 → 合手 → 抬 8 cm → 张开 → 退回，循环。只有右臂
  7 个关节动，腰不动。底部显示 `hand ±mm | bottle ±mm`；抬升成功会看到 bottle 上升
  （当前姿态下 MoveIt 回放约 77 mm，h=0.10；旧姿态的 ~81 mm 不再作准）。窗口里 P
  暂停/继续，关窗口退出；`--no-approach` 从目标点（右手已张开）直接合手/抬起，
  用来复现 I-9。
- 桌子/瓶子的边长也进了 `bottle_scene.json`（19:05 版 `table.x_min` 0.2576，
  `x_max` 0.8498，`y` -0.3826..0.4441）：`tools/mujoco_bottle.py` 用它建桌面。
- 新增事故请按 `docs/incidents.md` 的结构往下追加，**不要改写已有条目**。
- 可复现的失败样本放 `tools/fixtures/`，**不要放 `/tmp`**（`/tmp` 会被清掉，
  一份复现不出来的事故记录等于没有）。

---

## 三、原 `docs/fast-grasp.md` 顶部状态块（2026-12-19 — 2026-12-23）

> **2026-12-23 20:30 状态（I-62/I-63；785 passed）**：**4 检查点方案已完整
> 抓取成功**。19:57 首次尝试（瓶心 `(0.43235,0.01836)`）接近 11 臂段 /
> 62.2 s 成功后，前向 pre-grasp 分支评分选了腕 roll 反号的 `random_55`
> （`q_pre` 腕 roll −1.322、肩 roll +0.025），张手 Cartesian 终点与初始
> `q_g` 差 2.35 rad，横移重规划 187 点 / 6 段，第 1 段 1.9 s 时右肩 roll
> 跟踪 0.238 rad 触发 MotionGuard；未合手，自动回位 rest 8.0 mrad。
> **修复**：`grasp_offsets.forward_branch_comfort()` 加入与初始 `q_g` 的
> 腕 roll/肩 yaw 连续性惩罚；`moveit_plan_staged.py --max-descent-nullspace-dev`
> 默认 1.2 rad 拒绝分支不连续（成功系终点偏差 0.50–0.87 rad）。20:20
> 重测（瓶心 `(0.42929,0.00082)`，失败后移动 17.8 mm）→ 计划
> `280149fd2f03280e`，选回 `random_34`：`q_pre=[-1.247,-0.888,0.506,0.482,
> 1.419,1.031,-0.471]`、`q_g=[-0.870,-0.210,0.736,0.751,1.031,0.318,
> -0.577]`；终点偏差 0.431 rad、descent 3 段 / 9.12 s。**20:24 真机**
> （用户确认；电量 57%、右臂 rest 7.8 mrad，默认 0.10 容差即可）：
> 接近 **11 臂段 / 59.6 s**（21:51 为 19 段 / 92.8 s）、`q_pre` 残差
> 43.0 mrad、右 65 °C / 左 44 °C；`descent_side` 2 段 + `descent`
> **39 点 / 1 段 / 3.72 s**（tracking 峰值 0.047 rad），合手
> `grasped ... 0.35 rad short; backing off to contact + 0.25 rad preload`，
> 5 s 保持 7 指全 `mode=1/motorstate=0`、无 fault，**`EXECUTE_OK`**；
> 开手释放 + retrace 回 rest 8.6 mrad、栈停、视频恢复、preflight 无
> blocker、右 48 °C / 左 44 °C、电量 54%。**用户目视确认“夹住稳定”**；
> 仍不抬升/不搬运。证据：
> `log/g1_agent/evidence_2026-12-23_branch_fix_confirmed/`；详见 I-62/I-63。
>
> **此前（2026-12-22 13:45 状态，I-61；783 passed）**：新增
> `execute --forward-stage-checkpoints`：接近只用前向 4 阶段点（wind-up →
> forward lift → rise above table → `q_pre`），不再对每个 ≤0.45 rad 分段
> 端点逐个 OMPL 重规划；每段仍从实测规划、按 ≤0.45 rad / ≤8 s 切片，全部
> live scene/200-180-150 guard/start/MotionGuard/温度/手电机门禁保留。13:27
> 新场景瓶心 `(0.43073, 0.04988)`（比 21:46 移动约 113 mm）；计划
> `29384bf006a6`，接近 12 段 / 32.09 s。13:30 真机（用户确认 4 检查点 +
> `--handover-rest-tolerance 0.14`）：**接近 11 臂段 / 62.6 s**（21:51 为
> 19 段 / 92.8 s），右臂峰值 59 °C（predescent 63 °C），`q_pre` 残差
> 40.5 mrad，张手 + `descent_side` 两片成功；**随后 `descent pre-plan` 的
> live scene 请求 5 s 超时中止**（未合手、未夹持）；失败自动回位成功
> （`return_right_arm.sh` exit 0、rest 9.8 mrad、右 44 °C / 左 41 °C、栈停、
> 视频恢复）。已加 `execute --scene-timeout`（2–30 s，默认 5；不放松门禁）
> 与 live scene 超时一次重试。**4 检查点接近已真机验证；完整抓取待重试**；
> 机器人约 13:40 起有线不可达（控制 PC `enp7s0f1` DOWN/NO-CARRIER），需先
> 恢复电源/网线；上线后按需重新 `prepare`、展示数字并重新确认。重试命令加
> `--forward-stage-checkpoints --scene-timeout 10`（必要时
> `--handover-rest-tolerance 0.14`）。详见 `docs/incidents.md` I-61。
>
> **此前（2026-12-21 21:55 状态，I-58/I-59/I-60；770 passed）**：**当前抓取标准 = 混合
> 方案**：前向 staging（第一步 wind-up）→ 右侧高位 pre-grasp（右 140 mm / 上
> 200 mm，200 mm guard）→ 张手 → 右侧低位（同目标高度）→ 横移 140 mm → 合手。
> 手部新增接触限力 `close_max_lead=0.35`、回退预压 `grasp_hold_preload=0.25`，
> 以及 `--post-run-hold-s` 的保持期手电机监控（合手+5 s 保持期 7 指全健康、
> 无 thumb fault、回位 exit 0、rest 9.5 mrad；右臂峰值 70 °C）。未抬升，
> 瓶子被推近约 19 mm。**21:51 复验**（瓶位更近时 `side_up` 0.20→0.18，仍
> 200 mm guard）：接近 19 臂段 / 92.8 s、右臂峰值 68 °C，5 s 保持稳定无
> fault，用户目视确认“夹住了，保持稳定”，回位 exit 0、rest 9.1 mrad；仍
> 无抬升。纯前向两次尝试均安全中止（`/lowstate` stale 1 s；手掌
> 遮挡橙盖），不再真机测试。标准 prepare 命令：
> `prepare --sim-verify --forward-approach --side-approach --side-right 0.14
> --side-up 0.20 --side-low-up 0.0 --grasp-height-above-table 0.115`。
>
> **此前（2026-12-21 20:20 状态，I-51..I-57；761 passed）**：`--grasp-height-above-table
> 0.115` 使前向 `h=0.115` 的接近/张手/回撤下降/最后 30 mm 前移全部成功；
> 19:54 第三次合手报 `grasped: fingers stalled 1.07 rad short`、`EXECUTE_OK`，
> 但右手 `thumb_2` 电机保护停机（`mode=0, motorstate=512`），中/食指合空，
> 瓶子未夹住。`hand_bridge`/`run_live_grasp` 现已检测 `mode/motorstate`，
> 故障不再报成 `grasped`；合手速度默认 0.5 rad/s；`home_hands` 有故障时
> exit 3；`return_right_arm.sh` 失败也会先刷新夹具。**`--return-after-close`
> 语义已改为先 `--release-hand` 开手释放，再同栈 retrace 回 rest，不再携带
> 物体**。详见 I-57、[hand-integration.md](hand-integration.md)。

> **2026-12-19 20:10 状态（I-47/I-48/I-49 复核后）**：17:54 无回撤 25 cm 在
> 下探第 2 段 `settle timeout 0.062 rad`（`-5`）中止；同栈自动回位首次成功
> （rest 0.0046 rad）。19:18 加 **20 mm 目标回撤**后两段下探全部成功（end
> err 7.2 mrad），但合手 stall 0.95 rad，用户确认**只碰到/推开了瓶子、没
> 抓住**；手在瓶后约 26 mm 合手，主因是**计划本身把最终合手点回撤了
> 20 mm**（A20），live correction 只是保持了计划-瓶子的相对偏移。
> 已实现 **`--descent-retract-x`（retract-then-forward）**：
> 回撤竖直下降 → **前移到未回撤抓取目标** → 合手；以及
> **`execute --return-after-close`**（opt-in，同栈回 rest；带物体回位需注意）。
> 另一 AI 的 I-49 初版把 `--freeze-descent-correction` 当成必需项；复核后
> **默认不启用它**：瓶子真被推动时，跟随 live 修正才保持目标相对瓶子的正确
> 偏移；只有确认是遮挡/离群假位移时才考虑冻结。并补齐了 19:18 实跑用的
> 完整 flags、`g1_moveit` 重建与交接 rest 处理。离线 C40 计划/MuJoCo 抬升
> 72.3 mm；**尚未真机复测**；全仓 **731 passed**。机器人当前在线但 preflight
> BLOCKED（boot rest 腕 roll ~126 mrad、`g1_arm_example` owner）；详见
> [c40-retest-checklist.md](c40-retest-checklist.md) 与 I-47/I-48/I-49/I-50。

> **2026-12-19 16:15 状态（I-44）**：15:56 真机到 q_pre 并张手，但 descent
> pre-plan 因 orange cap 遮挡/body-fit 20.7 mm 中止；retrace 再次成功。
> 离线对比 18/20/22/25 cm：25 cm 的张手视线间隙 107 mm（20 cm 70 mm），
> 22 cm 在 200 mm guard 下 OMPL 失败；换高瓶反而更靠近手，不建议。已加
> **开手后 0.5 s settle + 仅锚点遮挡重试**（不放松 table/bottle 门禁）和
> `prepare --pre-grasp-height 0.25`；**660 passed**、已重建，未真机复测。
> 机器人充电中（电池 34%）；充好后先重新测场景，再
> `prepare --pre-grasp-height 0.25 --sim-verify`，展示数字并等确认。详见 I-44。

> **2026-12-19 15:45 状态（I-43）**：自动/手动回位改为**原路反向 retrace**
> （`scripts/return_right_arm.sh` 默认传 `--retrace-plan
> tools/fixtures/moveit_plan_staged.json`）。15:35 真机：cp1/q_pre 成功后，
> 因 q_pre 处手臂遮挡 orange cap，live scene 安全中止（未张手/下探）；自动
> retrace 25.3 s 回 rest 0.0069 rad，7 段全部 `error_code=0`，未推桌/瓶
> （瓶心 0.452–0.453 vs 执行前 0.4508，约 1.7 mm 抖动）。同次修复了 I-42
> 按通道温度参数导致 `ArmHealthGuard` 启动崩溃的接线错误（15:33 未动臂）。
> **651 passed**、已重建。**当前未抓取**：q_pre 遮挡 + j22 winding 85–87°C
> 警告；计划场景已过期。下次必须重新 prepare、展示数字并等确认，不要复用
> 本次计划。详见 I-43。

> **2026-12-19 12:25 状态（I-38）**：按宇树官方 G1 SDK
> （casing >85°C / winding >120°C；IM6014 页驱动板 >90°C / 绕组 >130°C）
> 复核热阈值：`arm_health` / `failure_recovery` 硬停改为 **85°C**、警告
> **70°C**；`execute` 默认软停改为 **80°C**、警告 **65°C**（旧 58/50）。
> 官方值是保护停机阈值，不是工作点；本系统取两路温度最大值，85°C 硬停
> 对 winding 仍保守 35°C。**618 passed**、`g1_moveit` 已重建。当前机器人
> 已关机（12:21 SSH 不可达）；用户此前同意继续冷却并把桌+瓶整体再靠近
> 20–30 mm。**开机后必须重新只读检查、测量、`prepare --sim-verify` 和
> 力矩/热预检，展示数字并等明确确认后才 execute；不要复用 12:07 计划。**
> 详见 I-38。

> **2026-12-19 11:34 状态**：I-28 的 4 项离线修复已完成（I-29）：
> ① 自动回位在 live scene 遮挡/HTTP 400 时回退到缓存 `bottle_scene.json`
> （≤1800 s、fail closed、`--require-live-scene` 可禁用）；② 下探默认严格
> 漂移门禁（瓶心 12 mm / 桌面 1.25°），可选 `--live-target-correction`
> 有界修正目标（≤20 mm xy / 30 mm z / 2°；离线复现 91.43%→100%，依赖
> live 场景可信）；③ 接近段复用同一计划剩余 pieces（`--replan-every-approach-piece`
> 恢复旧逐片重规划），以减少 4–5 s/次的高负载 OMPL 保持；④ `prepare`
> 增加 180/150 mm approach guard 回退；并新增 predescent/descent_failure
> 诊断。全仓 **612 passed**，`g1_moveit` 已重建。**11:06 重测发现瓶/桌
> 相对旧测量移动 45.5 mm**（新瓶心 (0.33708,0.02408)，3 次测量稳定、直立；
> 可能与关机时手臂下落或桌/底座移动有关，待确认）；新计划为 **18 cm
> pre-grasp**、接近 7 段/19.99 s、下探 2 段/5.25 s、MuJoCo 抬升 77.3 mm。
> **11:12 按默认严格门禁执行一次（I-30）**：启动/自检/cp1/cp2 第 1 片成功，
> 复用 cp2 第 2 片前 live 刷新测得瓶心偏 **37.7 mm > 20 mm**（且
> `axis_source=body_known_radius`，orange cap 未检出），立即安全中止；
> **自动 `return_right_arm.sh` 真机成功**（18.85 s，回 rest 17.7 mrad，手闭合），
> 栈停、最高 49°C、无过温、未抓取。当前 services 全 on、栈停、右臂 rest；
> 旧 11:06 计划因自检/回位后 start_state 已变，需重新 `prepare`。
> **I-31 已修 live 瓶测量**：根因是 `--scene-frames` 默认 2，orange_cap
> 未检出并退化 body fit（cap 高 0.272 假值）；现默认 **5**，且
> `validate_live_scene` 拒绝非 orange_cap 锚点与 >30 mm 高度差。另修桌
> guard 前沿（补到瓶足印 +20 mm；11:19 曾因 x_min≈瓶心使 MuJoCo 瓶子
> 掉落仍 exit 0）与回放合理性检查。**11:23 重测/重规划**：瓶心
> (0.33148,-0.00318)，18 cm、接近 7 段/20.11 s、下探 2 段/5.83 s、
> MuJoCo lift 76.6 mm、回放正常，plan `1198eafb…`，**615 passed**。
> 用户已把瓶子向桌内挪 **72 mm**；**11:27 重新 prepare**：瓶心
> **(0.40380,-0.00709)**、table guard x_min 0.324、**20 cm** pre-grasp、
> 接近 6 段/16.63 s、下探 2 段/4.82 s、MuJoCo lift 75.8 mm/final 74.1 mm/
> tilt 24.3°、回放正常、plan `3d2d2d5298b10880…`；preflight start_state
> 偏差 10.2 mrad、手–髋 +20.5/+23.5 mm、右臂 rest 15.4 mrad、双臂
> healthy（46/50°C），唯一 BLOCKER 是内置 `g1_arm_example`。
> **11:30 首次执行（I-33）**：自检通过、live 启动显示 orange_cap/dxy 1.3 mm，
> 但 frames=5 阻塞 HTTP ~1.2 s 令 `/lowstate` stale 1.22 s，在接近前退出
> （`actions=[]`，未碰瓶）；失败回收确认右臂已在 rest。已修
> `refresh_scene` 阻塞后等待新鲜 `/lowstate`（**616 passed**，已重建）。
> **11:33 重新 prepare**：瓶心 (0.40290,-0.00702)、20 cm、接近 6 段/
> 16.64 s、下探 2 段/4.83 s、MuJoCo lift 73.8 mm、plan
> `eced759e3e00866a…`、start_state 11.4 mrad；**电量 52%**（11:34，
> 47.7 V）。**等待用户明确确认后才可重试；成功后的非 rest/过热收尾仍未
> 解决。** 详见 I-28–I-33。

---

## 四、原 `docs/fast-grasp.md` 场景/计划快照（2026-12-16 / 2026-12-19）

## 当前准备好的场景/计划（2026-12-19 19:35 更新）

- **最新（2026-12-19 19:15，I-47 真机后已过期）**：
  `tools/fixtures/moveit_plan_staged.json` 是 25 cm + **目标回撤 20 mm** 的
  计划，瓶心 `(0.43239,-0.00594)`，目标 `[0.4061,-0.0519,0.0635]`；
  19:18 真机执行到合手但只推未抓（见 I-47）。**不得复用该计划/场景。**
- **离线候选（I-48，未真机）**：`--descent-retract-x 0.04`（C40）。证据副本
  `tools/fixtures/grasp_2026-12-19_retract20/c40_offline/`（plan/replay log，
  静态校验见 `tools/test/test_c40_offline_evidence.py`），原始文件在
  `log/g1_agent/retract_candidates/plan_C40.json`。均为 19:15 场景，
  **已过期，不可复用**；下次必须重新 `prepare` 生成当前场景的新计划。

- **注意**：12:25 机器人已关机，随后计划把桌+瓶整体再靠近 20–30 mm；
  11:06 / 12:01 / 12:07 的场景与计划均已过期，开机后必须重新 `prepare`。
- **最新（2026-12-19 16:58，I-45 后已过期）**：25 cm 计划 artifact
  `53fe8c3558c6c6dd…`，场景 `16:58:20`，瓶心 `(0.42851,-0.02509)`；
  17:04 执行做到 q_pre/张手/下降第 1 段后因瓶心离群中止，随后热事件与
  手动回位；**该计划/场景不得复用**。I-45/I-46 修复后需重新冷却、重测、
  `prepare`。
- **最新（历史）**：瓶心 **(0.33708, 0.02408)**（相对 10:17 移动 45.5 mm；
  3 次测量稳定，`orange_cap`，瓶高 180.6 mm，桌面 z@瓶心 -0.03138 m）；
  18 cm pre-grasp、闭手接近 7 段/19.99 s、开手下探 2 段/5.25 s、
  20 mm 桌面 guard / 200 mm approach guard、MuJoCo 抬升 77.3 mm；
  plan artifact `f535ebe2942ddda3…`，scene measured_at
  `2026-12-19T11:06:10+09:00`。已 `prepare --sim-verify`，**未执行**；
  相机服务已停、视频已恢复。旧 10:17 场景/计划作废。下面是历史记录。

## 历史：2026-12-16 20:06 的计划

- 机器人重启后已重新测量：
  - 瓶心 **(0.359311, 0.016621)**（旧计划是 `(0.40223, -0.00947)`，移动约
    49 mm）；
  - 桌面平面 offset `-0.053205`、法向 `(-0.06590, -0.01758, 0.99767)`，
    桌面在瓶心处 z≈`-0.029302`；
  - 瓶高约 181.2 mm，已知瓶径 66.4 mm，右手闭合。
- 计划（`tools/fixtures/moveit_plan_staged.json`，场景 guard 20 mm，瓶径已知）：
  - 闭手接近 **162 点 / 6 段 / 16.02 s**，pre-grasp 高度 **18 cm**；
  - 开手 Cartesian 下探 **49 点 / 2 段 / 4.79 s**；
  - 抓取位置 `[0.3527, -0.0301, 0.0705]`；
  - `q_pre = [-1.225, -0.648, 0.880, -0.090, 1.972, 0.486, -1.375]`；
  - `q_g = [-0.794, -0.442, 1.220, 0.237, 1.414, 0.046, -0.964]`。
- MuJoCo 长桌回放：无桌面接触；合手阶段手指与瓶身接触，最大穿透约 0.8 mm；
  最终瓶子上抬约 **76.2 mm**、倾斜约 **21.8°**。
- 当前尚未执行真机动作；`tools/fixtures/grasp_preview.json` 已记录本次计划和
  场景的哈希。机器人视频服务已恢复，live scene 服务当前已停止，真机栈未启动。
- 当时全仓单测为 340 passed；2026-12-18 晚修复后为 **573 passed**
  （`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q`）。

---

## 五、原 `docs/ai-quickstart.md` 顶部状态块（2026-12-19 — 2026-12-23）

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

---

## 六、原 `README.md` 第 6.7 节进度记录（2026-12-19 — 2026-12-23）

**2026-12-19 真机进展（I-47/I-48/I-49/I-50）**：17:54 无回撤 25 cm 在下探
第 2 段 `settle timeout 0.062 rad` 中止，同栈自动回位首次成功；19:18 加
20 mm 目标回撤后两段下探全部成功（end err 7.2 mrad），但合手只碰到/推开了
瓶子，未抓住（手在瓶后 ~26 mm；主因是最终合手点被回撤 20 mm）。已实现
**retract-then-forward**（`prepare --descent-retract-x`：回撤竖直下降 →
前移到原抓取目标 → 合手）和 **`execute --return-after-close`**（opt-in，
同栈先回 rest 再停栈；带物体回位需执行前确认）。另一 AI 离线补充了
`--freeze-descent-correction`（opt-in，默认不启用）、C40 证据自检和
blocker 判据；复核后已重建 `g1_moveit`、补全 execute 参数、修正交接 rest
与 freeze 说明。离线 C40 的 MuJoCo 抬升 72.3 mm，**尚未真机复测**。
全仓当前 **731 passed**；机器人当前在线但 preflight BLOCKED（boot rest
腕 roll ~126 mrad、`g1_arm_example` owner），栈停、视频 on。下一次按
[docs/c40-retest-checklist.md](c40-retest-checklist.md) 重新 `prepare`、
展示数字并等明确确认后执行。详见 [docs/incidents.md](incidents.md)
I-47–I-50。

**2026-12-21 真机进展（I-51..I-57）**：`--grasp-height-above-table 0.115`
让前向接近、张手、回撤下降和最后 30 mm 前移全部成功（`h=0.10` 时指尖离桌
9.8 mm 触发 10 mm 桌面 guard）。19:54 第三次合手报 `grasped: fingers stalled
1.07 rad short`、`EXECUTE_OK`，但右手 `thumb_2` 电机保护停机
（`mode=0, motorstate=512`），中/食指合空、瓶子未夹住；保护锁存需断电重启。
已修复：`hand_bridge`/`run_live_grasp` 检测 `mode/motorstate`，故障不再被报成
`grasped`；合手速度降到 **0.5 rad/s**；`--return-after-close` 与失败回位改为
**先 `--release-hand` 开手释放，再同栈 retrace 回 rest**（不携带物体）；
`home_hands` 有电机故障时 exit 3，`return_right_arm.sh` 先刷新夹具再退出。
触觉探针 `tools/read_hand_tactile.py` 已真机确认可用（未标定）。全仓当前
**761 passed**；机器人已断电/重启中（20:20 SSH 不可达）。下一次：开机后先
只读确认右手 7 指 `mode=1/motorstate=0` 且闭手 rest，再无接触开合自检、
重新 `prepare`、展示数字并等明确确认后执行。详见
[docs/incidents.md](incidents.md) I-57 与
[docs/hand-integration.md](hand-integration.md)。

**2026-12-22 下午进展（I-61；783 passed）**：为缩短动作时间，新增
`execute --forward-stage-checkpoints`：接近只使用前向 4 阶段点（wind-up →
forward lift → rise above table → `q_pre`）作为检查点，不再对每个
≤0.45 rad 分段端点逐个 OMPL 重规划；每个阶段仍由 live runner 从实测规划、
按 ≤0.45 rad / ≤8 s 切片，全部场景/guard/start/MotionGuard/温度/手电机
门禁保留。新场景（瓶心 `(0.43073, 0.04988)`，比 21:46 移动约 113 mm）计划
`29384bf006a6`，12 段 / 32.09 s。13:30 真机尝试（用户确认 4 检查点 +
`--handover-rest-tolerance 0.14`）：**接近 11 臂段 / 62.6 s**（21:51 为
19 段 / 92.8 s，节省约 30 s），右臂峰值 59 °C，到达 `q_pre` 残差 40.5 mrad，
张手 + `descent_side` 两片成功；**随后 `descent pre-plan` 的 live scene 请求
5 s 超时中止**（未合手、未夹持），失败自动回位成功（`return_right_arm.sh`
exit 0，rest 9.8 mrad，右 44 °C / 左 41 °C，栈停、视频恢复）。已加
`execute --scene-timeout`（2–30 s）与 live scene 超时一次重试；全仓
**783 passed**、`g1_moveit` 已重建。**4 检查点接近已真机验证；完整抓取待重试**；
当前机器人约 13:40 起不可达（控制 PC `enp7s0f1` DOWN/NO-CARRIER），需检查
电源/网线后重新上线、按需 `prepare` 并重新确认。详见
[docs/incidents.md](incidents.md) I-61 与
`log/g1_agent/evidence_2026-12-22_reduced_checkpoints/`。

**2026-12-23 晚间进展（I-62/I-63；785 passed）**：19:57 用 4 检查点方案
接近成功（**11 臂段 / 62.2 s**、`q_pre` 48.9 mrad、右 65 °C），但前向
pre-grasp 分支评分只看肩 roll 离 rest 最近，选中 `random_55`（腕 roll
**−1.322**，成功系是 +1.33～+1.45），张手 Cartesian 终点与初始 `q_g` 差
**2.35 rad**（成功三次 0.50–0.87）并覆盖 `q_g`；横移重规划 187 点 / 6 段，
第 1 段 1.9 s 时右肩 roll 跟踪 0.238 rad 触发 MotionGuard，未合手；
自动回位 rest 8.0 mrad、瓶位事后移动 17.8 mm。已修：
`grasp_offsets.forward_branch_comfort()` 加入与初始 `q_g` 的腕 roll/肩 yaw
连续性惩罚；`moveit_plan_staged.py --max-descent-nullspace-dev` 默认
1.2 rad 拒绝分支不连续；新增单测，全仓 **785 passed**、`g1_moveit` 已重建。
20:20 重测瓶心 `(0.42929, 0.00082)` → 计划 `280149fd2f03280e`，选回成功系
`random_34`（`q_pre` 肩 roll −0.888/腕 roll +1.419；`q_g` 肩 roll −0.210/
腕 roll +1.031），终点偏差 0.431 rad、descent 3 段。20:24 真机（用户确认）：
接近 11 臂段 / **59.6 s**、`q_pre` 43.0 mrad、右 65 °C；`descent_side`
2 段 + `descent` 39 点 / 1 段 / 3.72 s（tracking 0.047 rad）；合手
`grasped ... 0.35 rad short; backing off to contact + 0.25 rad preload`，
5 s 保持 7 指健康，**`EXECUTE_OK`**；开手释放 + retrace 回 rest 8.6 mrad、
栈停、视频恢复、preflight 无 blocker；**用户目视确认“夹住稳定”**；仍不
抬升/不搬运。详见 [docs/incidents.md](incidents.md) I-62/I-63 与
`log/g1_agent/evidence_2026-12-23_branch_fix_confirmed/`。

**2026-12-21 晚间进展（I-58/I-59/I-60；当前抓取标准 = 混合方案）**：手部控制新增
接触限力 `close_max_lead=0.35 rad`、`grasped` 后回退 `grasp_hold_preload=0.25 rad`，
并把 `--post-run-hold-s` 移入 `run_live_grasp` 做保持期手电机监控。21:17
混合方案（前向 wind-up 上桌 + 右侧高位 pre-grasp + 右侧低位横移）真机完整
跑通：合手报 `grasped ... 0.35 rad short; backing off to contact + 0.25 rad
preload`，5 s 保持期 7 指全 `mode=1/motorstate=0`、无 thumb fault；
`return_right_arm.sh` exit 0、rest 9.5 mrad；右臂峰值 70 °C。21:51 标准复验
（瓶位更近，`side_up` 0.20→0.18；仍 200 mm guard、wind-up 第一步）：接近
19 臂段 / 92.8 s、右臂峰值 68 °C；合手保持 5 s 手态稳定、7 指全健康无
thumb fault；**用户目视确认“夹住了，保持稳定”**；回位 exit 0、rest 9.1 mrad、
preflight 无 blocker。**没有抬升**；合手保持窗口触觉无变化，21:49:07
`module 7` 出现一次异常跳变（30k→340–426k、lost +1410，随后恢复），疑为
该模块瞬时异常，待查。纯前向两次尝试均安全
中止、未到合手（① `/lowstate` stale 1 s；② 手掌遮挡橙盖使 descent pre-plan
失败），**不再真机测试**；右臂第二次峰值 78 °C。标准 prepare 命令见
[docs/incidents.md](incidents.md) I-58/I-59/I-60。全仓 **770 passed**；
机器人当前栈停、右手健康闭合、右臂 rest 9.1 mrad、最高 52 °C、视频 on。
证据：`log/g1_agent/evidence_2026-12-21_hybrid_grasp2_confirmed/`（21:51 确认
成功）、`evidence_2026-12-21_hybrid_grasp/`（21:17 首次）、
`evidence_2026-12-21_forward_attempts/`。

---

## 七、原 `docs/moveit-plan.md` 顶部状态块（2026-12-16）

> **当前状态（2026-12-16 20:07，重启后的快速流程）：** 机器人重启后先用新的
> `./scripts/g1_grasp_session.sh prepare` 链路重新测量：瓶心
> `(0.359311, 0.016621)`，桌面在瓶心处 z≈`-0.029302`，右手闭合，瓶径按已知
> 66.4 mm 约束。
>
> 当前场景下，旧 15 cm pre-grasp 在 20 mm 抬高长桌 guard 下被 MoveIt 判为
> 时间参数化后的中间插值状态碰桌（`error_code=-2`）；18 cm pre-grasp 在
> 200 planning attempts 下得到完整可行计划。当前计划
> `tools/fixtures/moveit_plan_staged.json`：闭手接近 **162 点 / 6 段 /
> 16.02 s**，开手 Cartesian 下探 **49 点 / 2 段 / 4.79 s**，target
> `[0.3527,-0.0301,0.0705]`。MuJoCo 长桌回放无桌面接触，合手时瓶身接触
> （最大穿透约 0.8 mm），最终抬升约 **76.2 mm**、倾斜约 **21.8°**。
>
> 新执行路径见 [docs/fast-grasp.md](fast-grasp.md)：`run_live_grasp` 保持
> arm_sdk，在每个臂段前用实时姿态和实时场景重新规划。已有的计划/预览哈希
> 记录在 `tools/fixtures/grasp_preview.json`；**真机尚未执行**，等待用户确认。
> 规划高度/尝试次数的自动回退在 `tools/grasp_session.py`；本文件下面的旧章节
> 仍保留 15 cm/14:41 场景的历史记录，不能当作当前计划。

---

## 八、补录：2026-12-26 I-73（SSH 打通后的抓取复验）

> 完整事实源见 [docs/incidents.md](incidents.md) I-73 与
> [AGENTS.md](../AGENTS.md) 顶部“最新/当前状态”；本节只保留历史索引。

- 19:19 首次裸 `execute --yes`：未带 `--live-target-correction`，约 5.3 mm
  瓶心漂移未修正，合手 `closed without contact`；自动回 rest 0.0094 rad，未抓到。
- 19:29 重新 `prepare`（瓶心 `(0.35582, 0.02160)`）后按 I-69 完整配方复抓：
  实时修正最大 `xy=(-6.6,+0.9) mm / dz=+6.5 mm`，`grasped`、保持 5 s、
  `EXECUTE_OK`、自动释放回 rest 0.0092 rad。
- 两次 `loco_watch` 156,892 / 157,214 样本、0 告警、零踏步；只抓不抬升。
- 证据：`log/g1_agent/evidence_2026-12-26_I73/`；run `...50-81432e`（失败）/
  `...51-c11323`（成功）。
