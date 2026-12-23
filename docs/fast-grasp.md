# 重启后的快速抓取流程（2026-12-16 新增）

每次重启后，机器人和瓶子的相对位置都可能变，所以**旧计划不能直接重放**。
这个流程把“重新定位 → 重新规划 → 保持控制权的执行”串起来，并且仍然保留
人工确认和硬规则。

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

## 换电池 / 机器人移位后的最快流程（2026-12-18 补充）

换电池或挪动机器人后，**底座相对桌子/瓶子的位置变了**，旧的 `start_state`、
`q_pre`、`q_g`、桌面/瓶心坐标全部作废；但测量和规划流程本身不变，不需要改
代码，也不需要重新做相机标定。相机本来就在 pelvis 坐标系测量，`prepare`
会用当前腰部角和实时 5 帧中位数重算桌面、瓶心与目标，`execute` 每个臂段前
仍从实测状态重新规划。已知瓶径 66.4 mm、抓取配方和安全门禁都不变。

用户换好电池、机器人开机后，按固定顺序走：

1. **只做定向检查，不重复相机诊断**：先跑 `./scripts/arm_health.sh`（只读）
   确认双臂 mode=1、motorstate=0、温度正常、右臂接近 rest；任一臂 mode=0、
   过温或 motorstate≠0 时不要重启栈，先冷却/检查。再确认 `ai_sport` on、
   `g1_arm_example` on、真机栈未运行；把 `video_hub_pc4` 切到 off，启动机器人侧 live scene 服务，
   确认 `/health` 的 `protocol_version=2` 与源码哈希（约 10–15 s；启动时
   `server_bind` 的 DNS 解析会让端口晚几秒出现）。
2. **`./scripts/g1_grasp_session.sh prepare --sim-verify`**：刷新姿态/手态 →
   5 帧测量 → 离线 MoveIt → MuJoCo 回放，约 1 分钟；只读 + 离线，不动臂。
3. **把新数字压缩成一段给用户**：瓶心、桌面 z、pre-grasp 高度、接近/下探段数
   与时长、guard、MuJoCo 抬升、单关节自检；用户明确确认后才继续。
4. **`./scripts/g1_grasp_session.sh execute --yes`**：第一次动作仍是右肘
   0.1 rad 去/回自检；保持同一个 `arm_sdk` 会话完成接近、张手、下探、合手；
   成功后停栈、停相机、恢复视频；**默认不抬升/搬运**。失败时自动回 handover
   rest 后再停栈；若臂不健康则停栈并提示断电，不会把手臂留在 checkpoint
   上做诊断（见第 5 节）。**I-29**：自动回位现在在 live scene 被遮挡/HTTP 400
   时回退到缓存准备场景（≤1800 s，fail closed）；下探默认有 12 mm/1.25°
   漂移门禁，`--live-target-correction` 可做有界目标修正；接近默认复用同
   计划的剩余 pieces 以降低保持发热。详见 I-29。

正常时从开机完成到给出新数字约 **2 分钟**，确认后执行约 **2–3 分钟**。
如果机器人移出相机视野、瓶子超出可达范围或桌面异常，`prepare` 会直接报错；
这时只需调整站位，不要改常量、不要重放旧计划。I-24 的相机修复已在
2026-12-18 部署并验证，不需要每次换电后重新跑 6 次超时测试；`robot_services.py`
的服务切换等待已改为 30 s（I-25）。

## 一次完整流程

### 1. 机器人侧：临时把 D435i 让给只读测量服务

控制 PC 上先临时停视频服务：

```bash
python3 tools/robot_services.py switch video_hub_pc4 off
```

在机器人上启动只读 live scene 服务（需要能 SSH 到机器人；也可以通过 AI 的
`g1_exec` 工具执行）：

```bash
/usr/bin/python3 /home/unitree/live_scene_server.py \
    --host 192.168.123.164 --port 8765 --known-radius 0.0332
```

这个服务只读相机，不碰 `/arm_sdk`，也不驱动手。服务支持 `POST /shutdown`
来释放相机，方便自动化收尾。它用 66.4 mm 的已知瓶径约束瓶心拟合；透明瓶的
自由圆拟合半径会偏小，不能直接拿来当目标中心。

### 2. 控制 PC：一键准备（不发送任何手臂/手爪命令）

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify
```

`prepare` 依次完成：

1. 确认离线/真机 MoveIt 栈都没有运行；
2. 用 `save_pose.py` / `save_hand_state.py` 刷新只读姿态和手态；
3. 确认右手是实测闭合 rest pose；
4. 用当前腰部角调用 live scene 服务，重新测量桌面和瓶子，更新
   `tools/fixtures/bottle_scene.json`；
5. 启动隔离的离线 MoveIt（domain 77、`lo`、无 `/arm_sdk`），运行
   `tools/moveit_plan_staged.py`；桌子/瓶子场景仍使用 20 mm 抬高的长桌 guard；
6. 停掉离线栈，校验计划，按需跑 MuJoCo 回放，打印完整计划和
   `PREPARE_READY`。

**这一步不动手臂、不动手爪。** 只要重新运行过 `prepare`，旧的人工确认就作废：
脚本会先删掉旧的 `grasp_preview.json`，并在结尾记录新计划和新场景的 SHA-256。

当前场景的规划有一个实测限制：旧的 15 cm pre-grasp 在这个更近的瓶位上，
OMPL 能找到路径，但 MoveIt 的时间参数化检查发现中间插值状态的手指碰到
隆起 20 mm 的长桌 guard，返回 `error_code=-2`。18 cm pre-grasp 在更多规划
尝试下能得到完整可行计划；20 cm 的方案曾通过接近规划，但 Cartesian 终点
会落到不同的 7-DoF 零空间，当前工具拒绝这种不一致。`prepare` 因此会按候选
高度和尝试次数重试，选择第一个完整通过的方案（见
`tools/grasp_session.py` 的 `PLAN_CANDIDATES`）。

### 3. 人工确认

先把 `prepare` 打印的数字给用户看，尤其是：

- 桌面/瓶心相对当前场景和瓶径拟合；
- 计划是否使用 20 mm 桌面 guard；
- 预抓取高度、接近段数、每段的最大关节行程和时间；
- 抓取目标位置与 `q_pre` / `q_g`；
- `g1_arm_example` 的当前状态、手是否闭合、是否将执行单关节 0.1 rad 自检。

只有用户明确说可以执行，才进入下一步。这个流程不能跳过“先展示数字”的
硬规则。

### 4. 控制 PC：执行（只执行一次确认过的计划和场景）

```bash
./scripts/g1_grasp_session.sh execute --yes
```

`execute` 的安全门顺序：

1. 检查预览存在，计划/场景文件哈希与预览一致，场景年龄在确认窗口内（默认
   1800 s），并重新跑场景门禁；
2. **臂健康门禁**：运行只读 `tools/arm_health.py --json`；任一臂
   `mode!=1`、`motorstate!=0`、温度≥85°C 或收不到 `/lowstate` 就拒绝执行，
   **不切换 `g1_arm_example`、不启动栈**（I-26 的保护状态不能被重新使能）；
   即使健康，右臂也必须已在 handover rest（偏差 ≤0.10 rad），否则拒绝启动
   fresh 栈（I-23：非 rest 的 fresh weight ramp 会把手臂拉向 rest）；
3. 确认 `ai_sport` 仍在运行；只关闭 `g1_arm_example`（或它已经关闭），确认
   `/arm_sdk` 发布者为 0；
4. 通过 `./scripts/run_g1_moveit.sh start ...` 启动一次真机栈，参数包含
   `gravity_ff:=true`；确认 `/arm_sdk` 恰好一个发布者且是 `g1_trajectory`；
5. 先做右肘 **0.1 rad** 去程/回程自检（`execute_plan --yes`），要求去程和
   回程都报告成功；
6. 运行 `run_live_grasp`：
   - 整个接近、张手、下探、合手都在**同一个 arm_sdk 会话**里，不因为换段
     而停栈；
   - 每个接近 checkpoint 前和每个 Cartesian 下探段前，都用当前实测关节角、
     实时桌面/瓶子和 MoveIt 重新规划；
   - **接近 guard 阶梯**：接近段规划用计划自带的 200 mm 抬高桌 guard；若当前
     状态或某个固定 checkpoint/路径在该 guard 下无效，依次回退到 **180 mm、
     150 mm**（`--approach-guard-fallback` / `--approach-guard-floor`，
     150 mm 是写死的下限）。每个 guard 下先尝试当前 checkpoint、再尝试
     `q_pre`；目标必须先通过 `/check_state_validity`；无效/规划失败就跳过，
     全部失败才中止。**实时桌面 5 mm floor、连续 clearance 10 mm、下探
     20/10/5 mm guard 和瓶子碰撞体都不变**；200 mm 仍是首选，回退只解决
     路径贴边，不改变物理安全下限；
   - **下探 guard 判定**：当前状态按真实桌面 + 5 mm 的实时 floor 检查；规划
     优先用计划自带的 20 mm guard，若当前状态已经落在 20 mm 内，则对该段
     依次用 10 mm fallback、5 mm floor 重新规划（`--live-table-margin`
     不可低于 5 mm）。规划 guard 是余量，不是实际碰撞下限；
   - 每个动作段仍经过现有的关节限位、起始偏差、分段行程和动作 feedback
     检查，并带 `MotionGuard` 和 `LiveSceneWatcher`；
   - **臂健康 watchdog**：节点订阅 `/lowstate`；任一臂 `mode!=1`、
     `motorstate!=0`、温度≥85°C 立即触发安全停止（70°C 警告；`execute`
     默认更早的软停 80°C / 警告 65°C）；右臂非 rest
     时无进展 60 s 或绝对 180 s 也触发；规划/服务调用受 hold deadline 限制；
   - 大范围的桌面/瓶子变化、腰部变化、手形变化或机器人状态碰撞都会中止，
     不会硬跟旧目标；
7. 成功：停止本次启动的真机栈，关掉相机服务，默认恢复 `video_hub_pc4`；
8. 打印 `EXECUTE_OK`，再做一次只读 preflight。

默认的 `execute` 不在成功后做抬升/搬运：流程在右手合手后结束，随后停栈并
释放手臂（之前真机测试的“抓取”也停在合手）。需要保持/抬升时需要另做经过
确认的动作，不要偷偷在现有流程里加。

### 5. 中止时的收尾

**失败后不再把手臂留在 checkpoint 上做诊断。** `execute` 默认在失败后自动
运行 `tools/failure_recovery.py`（`./scripts/recover_after_failure.sh`）：

1. 右臂健康且已回到 handover rest → 直接停栈；
2. 右臂健康但仍在非 rest 位 → 在**同一个 engaged 栈**运行
   `return_right_arm.sh`，按实测姿态偏差 ≤0.10 rad 确认回到 rest 后才停栈；
3. 任一臂 `mode!=1`、`motorstate!=0`、温度≥85°C 或收不到 `/lowstate` →
   **不发回位命令**，立即 `run_g1_moveit.sh stop`，输出 **POWER OFF NOW**
   （停栈不等于机器人忘记最后的非 rest 目标；必须断电冷却）；
4. 回位失败且右臂仍非 rest → 保持 engaged 栈并报 `left_engaged`，不盲目停栈，
   按输出提示重试/检查；`--no-auto-return` 才回到旧的“失败保留栈”行为。

> **2026-12-19 真机复测（I-28）与修复（I-29）**：I-28 中 `q_pre` 张开手后
> 下探只到 91.43%（离线复现：开手 × live 瓶碰撞体；tilt 1.76° + 瓶心偏
> 16.2 mm 同时出现），随后自动回位因手臂挡住 D435i、live scene 返回
> **HTTP 400** 而失败，`j22` 到 68°C 后停栈、停栈后继续升到 86°C。I-29 已加：
> 缓存场景回退（`plan_return.py` / `return_right_arm.sh`）、默认下探漂移
> 门禁、可选 `--live-target-correction` 有界目标修正、接近 piece 复用和
> 诊断 sidecar。**这些都是离线/离线 MoveIt 验证，未真机复测**；缓存回退
> 要求 `bottle_scene.json` 在 max age 内，过期会 fail closed。回位程序仍会
> 在状态碰撞/规划不可行时失败，并保持/报告给操作者。

手工执行 `run_live_grasp` 或需要单独收尾时：

```bash
./scripts/recover_after_failure.sh --dry-run   # 只读检查会做什么
./scripts/recover_after_failure.sh             # 执行回位/停栈
./scripts/arm_health.sh                        # 只读查看双臂模式/温度/rest 偏差
```

如果准备后决定不执行，或者执行开始前任何校验失败（未启动栈）：

```bash
./scripts/g1_grasp_session.sh cleanup
```

它会调用机器人上相机服务的 `/shutdown` 并恢复视频服务。真机栈只在 `execute`
内由单实例脚本启动和停止；不要手工去杀 launch pid。

## 当前实现边界

- **在线逐段重规划**：`run_live_grasp` 已实现“保持 arm_sdk，每个臂段开始前
  用实时姿态重新规划”；它不再采用“跑一段 → 停栈 → 重规划”的旧方式，旧方式
  在释放后会回 rest，根本到不了 pre-grasp。
- **目标不因运行中场景改变而重算**：实时桌面/瓶子几何会更新到 MoveIt 场景，
  但 target/q_pre/q_g 仍来自执行前的测量；超出门禁就停止并要求重新 prepare。
- **不做接触力伺服**：扭矩来自关节估计值，`grasped` 仍是手指 stall 信息；
  最终是否夹稳需要现场确认。
- **手腕/肘部的零空间**：下探阶段允许 MoveIt 在同一个目标手位下选择另一个
  7-DoF 解；判断到达看完整实时 Cartesian 路径是否到达目标手位，不再硬比较
  执行前的 `q_g`。离线计划的 `end_dev` 校验仍保留在规划工具中。
- **接近 guard 回退与臂健康 watchdog**：2026-12-18 晚新增；离线 MoveIt/单测
  已验证；**2026-12-19 首次真机验证（I-28）**：guard 回退、健康/rest 门禁
  和右肘自检生效，但自动回位在 `q_pre` 遮挡相机时因 live scene HTTP 400
  失败，下探 Cartesian 只到 91.4%，肩 pitch 过热。I-29 已实现遮挡缓存
  回退、下探漂移门禁/可选目标修正、接近 piece 复用和 prepare guard 回退
  （618 passed；**I-38 后温度阈值已按官方复核放宽**）。`arm_health` 依赖 `/lowstate`；收不到
  数据按不健康处理。`failure_recovery` 依赖 `return_right_arm.sh` 在
  20 mm guard 下能规划回 rest；若当前状态已碰撞/回位不可行，或缓存场景
  过期/不可用，会按设计失败并交给操作者。目标修正依赖 live 场景准确，
  默认严格门禁更保守。
- **相机服务不是自动启动的**：机器人上的 live scene 服务仍需要 SSH 或机器人
  工具来启动；本地 `execute` 只使用已经可达的 `--scene-url`。服务停止和视频
  恢复由 `execute` / `cleanup` 完成。
- **真机复测状态**：截至 2026-12-19 11:10，I-27 的接近 guard 回退、健康/
  rest 门禁、单实例栈和右肘自检已真机通过；完整抓取仍未成功。I-28 的下探
  碰撞、遮挡回位失败、肩 pitch 过热已做离线修复（I-29），**未真机复测**。
  11:06 重测瓶/桌相对 10:17 移动 45.5 mm，新 18 cm 计划已准备未执行。
  默认严格下探门禁可能在漂移过大时安全中止；`--live-target-correction`
  需要接受 live 场景可信假设；成功后的非 rest 停栈/过热收尾仍未解决。

## 2026-12-19 I-45/I-46 新增运行参数（未真机复测）

这些参数只影响 live 运行的“遮挡/离群/容差/回位重试”策略，不改变
`SafetyProfile` 默认值、桌面 5 mm floor、kp/kd 或单实例约束：

- `--live-scene-anchor-grace-s 20.0`（默认 **0 = 关闭**；本轮测试显式启用）：
  当 q_pre/下降段橙盖缺失、高度跳变，或**仅 descent 段**瓶心离群时，允许用
  grace 内最近一次有效 `orange_cap` 瓶心 + **当前实时桌面**重新通过全部
  table/offset/angle/anchor-height 门禁；非 descent 的真实瓶心漂移仍立即
  中止。I-46 的离群回退只在 `descent*` 标签生效。
- `--checkpoint-tolerance 0.08`（默认 None，沿用 live runner 0.05）：
  当 approach/q_pre 段 controller 返回 `-5`（settle 后仍差一点）且实测在
  容差内时允许继续，由 approach 循环重新判断；下降段永不接受 `-5`。
  0.08 是逐次运行的 override，不是新的安全默认。
- `--live-target-correction --live-table-angle-tol-deg 4.0`：下探目标按
  live−plan 瓶心/桌面偏差做有界修正；显式给 4° 角度 override 时，目标修正
  的角度上限跟到 4°（仍受 CLI 4° 总上限），xy 20 mm / z 30 mm 上限不变。
- `failure_recovery` 默认 `--return-attempts 2`：回位失败但右臂仍健康、
  非 rest 且**未超时**时，同栈自动重试一次；超时不自动重试以保留恢复时间
  预算。每次尝试、回读健康和最终动作都记入 `return_attempts`。
- 下探回撤（I-47/I-48）：
  - `prepare --target-retract-x 0.02`：目标与预抓取都向机器人回撤 20 mm，
    合手点也在后方。19:18 真机证明它能避开瓶盖，但瓶子被推后手离瓶身太远，
    **不要作为最终抓取方案**。
  - `prepare --descent-retract-x 0.04`：**retract-then-forward**。闭手接近到
    回撤 40 mm 的 q_pre → 张手竖直下降到回撤 40 mm 的抓取高度 → 前移 40 mm
    到未回撤的原抓取目标 → 合手。live runner 分 `descent_retract` /
    `descent` 两阶段，各自保留全部场景/guard/target correction/离群回退门禁。
  - 旧 plan 没有 `target.descent_retract_x_m` 时行为完全不变。
- 交接/收尾：
  - `execute --handover-rest-tolerance 0.12` 同时作用于前置 rest 门禁和
    `/arm_sdk` 节点；前置门禁直接比较 `right_rest_deviation_rad` 与本次容差
    （`arm_health` 自己的 0.10 rad 上限不放松；execute 上限 0.20）。
  - `execute --return-after-close`（opt-in）：合手成功后**在同一 engaged 栈**
    **先开手释放物体**，再沿反向路径 retrace 回 handover rest，确认 rest 才
    停栈；回位失败则保留 engaged 栈 holding。默认仍是合手后在抓取位停栈。
    I-56 起**不携带物体回位**（闭手在抓取位会与静态瓶子碰撞，MoveIt 无法
    规划；先开手释放才可 retrace）。
- `--direct-approach`：尝试直接规划 q_pre；17:04 首次真机测试在第 1 片因
  right_wrist_pitch 估计力矩 3.66 N·m > 3.00 N·m 被 MotionGuard 停止，
  **未验证可行**，仍优先用 checkpoint 接近。
- `--policy-bundle policies/grasp/<bundle>.yaml`（P1，opt-in）：`execute`
  用经过硬边界/安全 hash 校验的 PolicyBundle 填充**未显式设置**的
  checkpoint/target correction/table-angle/anchor grace/anchor retry/open
  settle/return attempts 等 flags；显式 CLI 覆盖 policy 并打印 warning；
  默认（不传 bundle）行为不变。`prepare` 的 `--pre-grasp-height`/
  `--approach-table-top-margin` 仍用显式 flags，可用
  `python3 tools/rsi_policy.py flags --policy ...` 查看映射。PolicyBundle
  只能更紧或在已批准范围内调整，不能改 `SafetyProfile`、kp/kd、限位、
  单实例或审批门；candidate 在热/回位 canary 通过前不得晋升。

**教训**：I-45 的自动 retrace 首轮在反放下降段报 `-5` 失败后，旧逻辑留下
`left_engaged`；手臂在 q_pre 高扭矩保持期间 j22 winding 升到 **114°C**。
新逻辑会先自动重试一次回位；若仍失败必须立即人工接管，不能留 engaged 干等。
修复后尚未真机复测；16:58 场景/计划已过期，下一次必须重新 prepare、展示
数字并等确认。

## C40 复测步骤（I-47/I-48/I-49 后续，未真机；2026-12-19 20:10 复核修订）

这一节把离线已验证的 retract-then-forward 整理成**可执行但需人工在场确认**
的复测流程。它解决 I-47 的“碰得到、抓不住”：最终合手点不再回撤，开手在
回撤位置竖直越过瓶盖后再前移到位。**仍是一次有风险的真机动作。**

### 关键 flags（不要漏项）

- `prepare --descent-retract-x 0.04`（C40）：开手在 x−40 mm 处**竖直**下降
  越过瓶盖，再**前移 40 mm 到未回撤**的抓取目标合手。与 `--target-retract-x`
  互斥（C40 的 `target_retract_x_m=0`）。
- `execute --live-target-correction`：允许用有界 live-vs-plan 瓶/桌偏移修正
  目标；19:18 的下探 live 桌面相对计划倾斜到 2.5–2.9°，**必须同时带
  `--live-table-angle-tol-deg 4.0`**，否则目标修正会被默认 2° 拒绝。
- 实跑已验证的基础 flags：`--gravity-waist`、`--live-table-angle-tol-deg 4.0`、
  `--live-scene-anchor-grace-s 20`（q_pre/下探橙盖遮挡）、
  `--checkpoint-tolerance 0.08`（q_pre 残差 ~40–50 mrad）、`--return-attempts 2`。
- `--forward-stage-checkpoints`（2026-12-22，I-61）：接近只使用前向 4 阶段点
  （wind-up / forward lift / rise / `q_pre`）作为检查点；与
  `--direct-approach` 互斥；要求计划由 `--forward-approach` 生成；所有
  guard/片段限制/live scene 门禁不变。
- `--scene-timeout 10`（按需，I-61）：live runner 每次 `/scene` 请求的超时
  （默认 5 s，允许 2–30 s）；不放松场景门禁；用于 q_pre/侧低位遮挡或请求
  排在运动 watcher 之后时。`refresh_scene` 对超时另有一次重试。
- `--handover-rest-tolerance 0.14`（按需）：当前右腕 roll boot rest 偏置约
  126 mrad。目视确认是自然 rest、双臂健康后使用；上限 0.20。若右臂异常
  （悬空/自碰撞/mode 或温度异常），不得执行，先处理回 rest。
- `--return-after-close`（opt-in）：合手成功后，在 `--post-run-hold-s`（默认
  2 s）后于**同一 engaged 栈**回 rest；回位失败会保留 engaged 栈 holding。
  I-56 起回位**先 `--release-hand` 开手释放**（`/g1_hand/right/grip {data:
  false}`），再沿反向 retrace 路径回 rest，**不携带物体**（I-57 起若释放时
  仍有电机保护，会报 hand fault 并继续回 rest，随后 `home_hands` 报错）。
  想保留抓取姿态目视检查就不要加它；但成功后停栈会留下非 rest 手臂（I-47
  教训：内置 `g1_arm_example`/`release_arm` 不能可靠把它带回）。
- **`--freeze-descent-correction` 默认不要用**：19:18 手在瓶后 26 mm 的主因
  是 A20 把最终合手点回撤了 20 mm，而不是 live correction“追瓶子”；C40 的
  最终目标未回撤，瓶子真被推走时跟随修正才保持正确相对偏移。冻结首测只在
  确认“瓶心跳变是遮挡/离群假位移”时考虑；冻结后不再由
  `_enforce_descent_scene_gate` 重验后续漂移（该门禁在开启 target correction
  时直接 return），只剩运行时 watcher，且未真机验证。若确需启用，必须把
  原因写进记录。

### 离线已验证（每次 prepare 后仍要重做）

```bash
# 1) 用当前场景重新生成 C40 计划（25 cm、pre-grasp 高 0.25、下探回撤 40 mm）
./scripts/g1_grasp_session.sh prepare --sim-verify \
    --pre-grasp-height 0.25 --descent-retract-x 0.04
#    prepare 只读：重测桌/瓶、重规划、MuJoCo 回放，打印数字，不发手臂命令。
#    必看：瓶心、plan artifact、下探抬升/tilt、handover rest 偏差。

# 2) 证据自检（静态，不需要真机）
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest \
    tools/test/test_c40_offline_evidence.py -q
```

保存的 C40 参考证据在 `tools/fixtures/grasp_2026-12-19_retract20/c40_offline/`
（`plan_C40.json` / `plan_C40.log` / `replay_C40.log`），回放：**抬升 72.3 mm、
tilt 22.4°、index_1/middle_1/thumb_2 三指接触、最大穿透 0.7 mm**。这些是
19:15 场景的产物，**已过期，仅供对照，不可复用**。

### 真机复测（必须人工在场、逐项确认）

1. **开机 + 只读体检**：`./scripts/ai_preflight.sh`、`./scripts/arm_health.sh`；
   记录电池、右臂 rest 偏差、双臂温度。当前 `/arm_sdk` owner 是内置
   `g1_arm_example`（execute 会自动关）；右腕 roll 约 126 mrad 是 boot rest
   的腕偏置（非 I-26）。目视确认自然 rest、无悬空/故障后，按阶段 2 的
   `--handover-rest-tolerance 0.14` 处理；异常则停。
2. **临时让出相机**并启动只读 live scene 服务（命令见第 1 节），确认
   `orange_cap` 锚点、`/health` 的版本与源码 hash 握手通过。
3. **重新 prepare**（上面命令），把打印的目标、瓶心、计划 artifact、
   MuJoCo 数字展示给用户；**等明确确认**。
4. **执行**（只在用户确认后，一次）：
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
   - 不建议第一次 C40 就加 `--freeze-descent-correction`；先看正常 live 修正的
     数值与结果。
   - 若不用 `--return-after-close`，成功后右臂会停在抓取位（非 rest、栈停）；
     只能目视确认后断电重启/人工处理，无法再起新栈安全回位。
5. **中止/收尾**：`./scripts/g1_grasp_session.sh cleanup`；若失败且栈仍
   engaged、手臂非 rest，走 `./scripts/return_right_arm.sh` 原路 retrace，
   刷新姿态夹具后再 preflight。任何过热或非 rest 残留都必须处理干净才能
   再次尝试。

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

## 相关文件

- `scripts/g1_grasp_session.sh` — 本地入口（`prepare|execute|cleanup`）
- `tools/grasp_session.py` — 会话编排、测量、离线规划、预览/哈希、真机流程
- `src/g1_moveit/live_grasp.py` — `run_live_grasp`，保持 arm_sdk 的逐段重规划
- `src/g1_moveit/live_plan.py` — 计划配方/分段/场景合并纯逻辑
- `src/g1_moveit/scene_objects.py` — 共享的 MoveIt 桌子/瓶子碰撞体
- `tools/robot_services.py` — 只能切换 `g1_arm_example` / `video_hub_pc4`
- `tools/live_scene_server.py`、`tools/measure_scene.py` — 已知瓶径测量、HTTP 服务
- `docs/live-safety.md` — 执行期安全层和限制
