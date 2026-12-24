# G1 灵巧手（Dex3-1）集成

> 实测环境：2026-12-12，G1 29-DoF + 两只 Dex3-1，站立状态，有线 `192.168.123.164`。
> 本文所有数字都来自真机实测，不是文档抄的。

---

## 1. 硬件事实

| 项 | 值 |
|---|---|
| 型号 | Dex3-1，每只手 **7 个电机**（三指：拇指 3 + 中指 3? 实际是 2+2+3） |
| 关节 | `thumb_0/1/2`、`middle_0/1`、`index_0/1` |
| 控制方式 | 位置控制（`q` + `kp`/`kd`），无力矩接口 |
| 触觉 | `press_sensor_state`：9 个模块 ×（12 通道压力 + 12 通道温度 + `lost`）；每手 33 路有效压力通道（其余 75 路恒 30000） |
| 在手不在 `/lowstate` 里 | `/lowstate` 有 **35** 个电机槽，只有 **0–28** 是真的；29–34 全是 0 且 `mode=0` |

> **这一点最容易搞错**：手是独立的 DDS 设备，不是 `/lowstate` 的第 29–35 号电机。
> 所以 `arm_sdk`、`/lowcmd`、`max_excursion` 那些守卫都跟手无关。

---

## 2. 话题

rmw_cyclonedds 会把 ROS 话题名前缀成 `rt`，所以机器人裸 DDS 的 `rt/dex3/left/cmd` 在 ROS 里就是 `/dex3/left/cmd`。

| ROS 话题 | 类型 | 方向 | 速率（实测） |
|---|---|---|---|
| `/dex3/left/cmd` | `unitree_hg/HandCmd` | 发 | 由调用方决定，本桥 100 Hz |
| `/dex3/right/cmd` | 同上 | 发 | 同上 |
| `/dex3/left/state` | `unitree_hg/HandState` | 收 | **约 755 Hz** |
| `/dex3/right/state` | 同上 | 收 | 约 755 Hz |
| `/lf/dex3/left/state` | 同上 | 收 | **约 9 Hz**（低频版，同数据） |
| `/lf/dex3/right/state` | 同上 | 收 | 约 9 Hz |

低频那两路很适合走无线转发（9 Hz × 约 550 B ≈ 0.04 Mbit/s）。

---

## 3. 消息格式（来自 Unitree `g1_dex3_example.cpp`）

`HandCmd.motor_cmd[7]`，顺序 = URDF 顺序：

| # | 关节 | 左范围 (rad) | 右范围 (rad) |
|---|---|---|---|
| 0 | thumb_0 | −1.047 … 1.047 | −1.047 … 1.047 |
| 1 | thumb_1 | −0.611 … 1.047 | −1.047 … 0.611 |
| 2 | thumb_2 | 0 … 1.745 | −1.745 … 0 |
| 3 | middle_0 | −1.571 … 0 | 0 … 1.571 |
| 4 | middle_1 | −1.745 … 0 | 0 … 1.745 |
| 5 | index_0 | −1.571 … 0 | 0 … 1.571 |
| 6 | index_1 | −1.745 … 0 | 0 … 1.745 |

`mode` 是位域：**低 4 位 = 电机号，第 4–6 位 = 状态（`0x01` 使能），第 7 位 = timeout**。
使能第 *i* 号电机的 mode 就是 `i | 0x10`。

`kp`/`kd` 用官方 grip 的值：**`kp=1.5, kd=0.1`**。
（`kp=0.8` 实测张不开，只能到 −0.46 rad 就卡住，不要用。）

---

## 4. 模型与抓取点

工作区现在加载的是 **`g1_29dof_with_hand_rev_1_0.urdf`**（带 7 自由度手），
不再是橡胶手那版 `g1_29dof_rev_1_0.urdf`。两者 **29 个机身电机完全一致**，
只有手不同，所以状态桥、`/arm_sdk` 映射、机身限位都不用改。

### 抓取点

MoveIt2 的位姿目标打在规划链的**末端**，而掌心比真正夹住东西的位置靠后约 9 cm。
因此 `g1_moveit/model.py` 在加载时追加两个虚拟 link：

```
left_hand_palm_link  --(fixed, xyz 0.090 -0.021 0)-->  left_grasp_link
right_hand_palm_link --(fixed, xyz 0.090  0.021 0)-->  right_grasp_link
```

偏移是**用正运动学算的**：张开状态下 `thumb_2 / index_1 / middle_1` 三个指尖的质心，
投影到掌心坐标系。手的帧被转了 `rpy(0, +90°, 0)`，让**抓取帧的 +z 指向掌心外** ——
也就是俯视抓取的接近方向，和平行夹爪的工具帧约定一致。

真机验证：站立姿下 `torso_link → left_grasp_link` 的 TF 是
`(0.035, 0.228, -0.235)`，模型预测 `(0.035, 0.229, -0.233)`，差 2 mm 量级。

> 注意这是**模型**不是标定。手合拢时真正的抓取点会移动几毫米，要做绝对精度还得做手眼标定。

---

## 5. `hand_bridge`

```bash
# 随 g1_real / g1_moveit / g1_bringup 一起启动（hand:=true 是默认值）
ros2 launch g1_moveit g1_real.launch.py interface:=enp7s0f1 domain_id:=0

# 或者单独跑
ros2 run g1_moveit hand_bridge
```

服务（`std_srvs/SetBool`），**返回时动作已经做完**：

```bash
# 合拢，直到夹住东西或者到达合拢位
ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: true}"
# 张开
ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: false}"
```

`response.message` 就是结果：

| message | 含义 |
|---|---|
| `grasped: fingers stalled 0.42 rad short of the closed pose` | **夹到了**，且被挡住 |
| `grasped: fingers stalled 0.35 rad short of the closed pose; backing off to contact + 0.25 rad preload` | **夹到了**；命令已从完整闭合目标回退到“接触位 + 0.25 rad 预压”并保持（I-58 默认） |
| `closed without contact (err 0.06 rad)` | 合拢到底，手是空的 |
| `open (err 0.15 rad)` | 张开完成（残留误差见下） |
| `open (err 0.15 rad); hand fault present: thumb_2 (index 2) mode=0 motorstate=512` | 张开完成，但仍有电机处于保护/禁用（`success=True`，用于 `--release-hand` 先释放其余手指） |
| `hand fault: thumb_2 (index 2) mode=0 motorstate=512` | **电机保护/禁用**：`success=False`，不算夹住，也不算合手完成 |
| `timeout after …` | 没在预算时间内收敛，`success=False` |

### 安全设计

| 机制 | 行为 |
|---|---|
| 斜坡限速 | 张开 `max_velocity=1.0 rad/s`；合拢默认 `close_velocity=0.5 rad/s`（launch 参数 `hand_close_velocity`，I-57 降低合拢冲击） |
| 起点从实测 | 第一条命令用**实测 q**，不会跳 |
| 限位钳制 | 所有目标按 URDF 限位裁剪 |
| 超时预算 | `行程 / 当前动作速度 + still_time + 1s + close_thumb_delay`（I-64 加延迟时间；含延迟不超过 `grasp_timeout=8s`）；超时消息打印实际 elapsed 与 budget |
| 空闲不发布 | 不动的时候**一条命令都不发**，节点挂了手就停在原地 |
| 单发独占 | 一次只能有一个动作，重复调用返回 `busy` |
| 电机故障检测 | 读 `motor_state[i].mode/motorstate`；`mode!=1` 或 `motorstate!=0` 即 fault。动作中**新出现**故障立即中止并报 `hand fault: …`（`success=False`），不会报 `grasped`；带既有故障合拢时仍会合健康手指（供 retrace 用），但结束时按 hand fault 报失败 |
| 接触限力（I-58） | 合拢时每条手指的命令最多超前实测 `close_max_lead`（默认 **0.35 rad**，launch 参数 `hand_close_max_lead`）；被挡住的手指不会继续积累到完整闭合误差 |
| 回退保持（I-58） | 检测到 `grasped` 后，命令回退到“实测接触位 + `grasp_hold_preload`”（默认 **0.25 rad**，launch 参数 `hand_grasp_hold_preload`）并发送 `0.25 s`，再返回服务 |
| 分阶段合手（I-64） | `close_thumb_delay`（0–2 s，默认 0；launch `hand_close_thumb_delay`，execute `--close-thumb-delay`）：前 `delay` 秒拇指（`FINGERS` 0–2）保持不动、食/中指（3–6）按 0.5 rad/s 先合；延迟窗口内不判 `stalled`/`grasped`，窗口结束后照常执行接触限力/回退预压/报警；日志带 `(thumb delayed X.XXs)`。参数用 `ParameterDescriptor(dynamic_typing=True)` 声明，`-p close_thumb_delay:=1` 不会崩；execute 传 `1.000` 浮点字面量。 |

### 夹住检测（重要）

`tau_est` **不可用** —— 两只手都报 `5861.08 / 1674.59` 这种明显不是 N·m 的值。
`power_v`/`power_a` 也全是 0。触觉阵列 `press_sensor_state` 有数据但没标定。

所以用的是**位置控制的固有信号**：

> 手指压到东西时，**位置误差大**（> `stall_error=0.2 rad`）且**速度归零**（< `stall_velocity=0.15 rad/s`），
> 并且要**持续** `stall_time=0.25 s` 才算数。

两个条件都要，且要持续 —— 只判误差会把“起步时指令跑在前面”误判成夹住。

### 电机保护 / 手故障（I-57，2026-12-21 真机）

2026-12-21 第三次前向真机合手时，右手 `thumb_2` 被触发保护：
`mode=0, motorstate=512`，`q` 停在约 `-0.15`（闭合目标是 `-1.622`），其余 6 指
仍 `mode=1, motorstate=0` 且合到闭合位。旧版 `hand_bridge` 只看位置 stall，
因此把这次合手报成 `grasped: fingers stalled 1.07 rad short`；`grasp_session`
也把它当成 `EXECUTE_OK`。实际中/食指已合空、拇指没有参与，瓶子没有被夹住。

- **健康判据**：`HandState.motor_state[i].mode == 1` 且 `motorstate == 0`
  （与 `arm_health` 对臂电机的约定一致）；任何其他值都视为 fault。
  `motor_state` 顺序同 `FINGERS`（`thumb_0, thumb_1, thumb_2, middle_0,
  middle_1, index_0, index_1`）。
- **保护锁存不会自恢复**：`mode=0/motorstate=512` 在后续 open/close 命令后
  仍保持；`HandState.error`、`power_v/a` 都是 0，`tau_est` 是无效值，
  不能靠它们判断。需要**断电重启**清锁存；重启后先只读检查
  `mode/motorstate`，`thumb_2` 回到 `mode=1, motorstate=0` 才可继续。
- **代码防线**：
  1. `hand_bridge`：动作中检测到新 fault 立即以 `hand fault: …` 中止
     （`success=False`）；若合拢结束时仍有 fault（包括动作开始前就存在），
     同样报 `hand fault: …` 且 `success=False`，绝不报 `grasped`。
     带既有 fault 时仍会驱动健康手指到目标——这是 retrace 在反向接近前
     把中/食指合上的需要（张着手接近 rest 可能碰到髋，I-22）。
     张开允许带既有 fault（`success=True` + 消息注明），供 `--release-hand`
     释放物体。
  2. `run_live_grasp`：订阅 `/dex3/right/state`，startup 和每次合手前/后检查
     `mode/motorstate`；合手前已有 fault 直接拒绝发送，startup 有 fault
     直接失败（不会先走接近再合手）。
  3. `tools/home_hands.py`：读同一状态；有 fault 时拒绝发合手命令，
     返回 **exit 3**（普通未 home / stall 是 exit 2）。`return_right_arm.sh`
     即使 `home_hands` 失败也会先刷新 `current_pose.json`/`current_hands.json`
     再以该退出码结束（避免下次 preflight 夹具过期）。
  4. `tools/save_hand_state.py` 把 `motor_modes`、`motorstates`、`motor_faults`
     写入 `current_hands.json`；`prepare` 的 `_check_closed_hand` 与
     `tools/ai_preflight.py` 会把非空 `motor_faults` 当作 blocker。
  5. `staged_executor`：retrace 计划里 `close` 步遇到 `hand fault` 时只告警并
     继续把臂沿原路 retrace 回 rest（`hand_fault_tolerable_during_retrace`），
     因为在此中止会把臂留在非 rest；前进计划或普通 stall 仍失败。
  6. `grasp_session.execute`：live 失败时根据输出里的 `right hand open:` /
     `right hand close:` 阶段标记决定失败回位是否带 `--release-hand`
     （手已在低位开/合过才先开手释放；早期接近失败仍用闭手 retrace）。
- **合手更温和**：`close_velocity` 默认由 `1.0` 降到 `0.5 rad/s`（张开仍
  `1.0 rad/s`），减少手指/拇指撞上瓶子的冲击；触觉仍用于确认实际接触。

### 接触限力、回退预压与保持期监控（I-58，2026-12-21 真机成功）

I-57 的 19:54 真机合手曾在 `grasped` 后约 1 s 出现 `thumb_2` 保护：合手斜坡
在手指被挡后仍把命令推到完整闭合目标，拇指持续带着约 1 rad 误差。I-58 修复：

1. **合手限力**：`close_max_lead=0.35 rad`，命令最多领先实测 0.35 rad；实测
   `grasped` 报错从 ~1.0 rad 降到 **0.35 rad**。
2. **回退预压**：`grasped` 后命令回退到 `实测 + 0.25 rad` 向闭合方向（`grasp_hold_preload`），
   保持 0.25 s 再结束服务；不再把闭合目标顶在拇指上。
3. **保持期监控**：`run_live_grasp --post-grasp-hold-s N` 在合手成功后持续
   检查右手 `mode/motorstate`（1.5 s 无新样本也判失败）和臂健康；保持中 fault
   直接失败，不会先打印 `EXECUTE_OK`；`grasp_session execute --post-run-hold-s`
   现在把这个参数传给 live runner。

2026-12-21 21:17 混合方案（前向 wind-up 上桌 + 右侧高位张手 + 右侧低位横移）
真机：合手 `grasped ... 0.35 rad short; backing off to contact + 0.25 rad preload`；
合手前/后/5 s 保持后 7 指均 `mode=1, motorstate=0`；**没有 thumb fault**；
`return_right_arm.sh` exit 0、rest 9.5 mrad。保持时 q：thumb_2 −0.575、thumb_1
−0.06、middle_0 0.689 / middle_1 0.829、index_0 1.496 / index_1 1.684。瓶子被推近约 15 mm；
触觉在合手窗口只有小幅变化（未标定）。详见 `docs/incidents.md` I-58/I-59。

2026-12-21 21:51 标准复验（瓶位更近 `(0.3581,-0.0362)`；`side_up` 0.20 时前向
pre-grasp IK 无解，改用 0.18，其余同标准）：合手保持 5 s 手态
`thumb_1 −0.155 / thumb_2 −0.503 / middle_0 0.537 / middle_1 0.687 /
index_0 0.798 / index_1 0.918`；7 指全健康、无 fault；**用户目视确认“夹住了，
保持稳定”**；回位 exit 0、rest 9.1 mrad（I-60）。合手/保持窗口触觉无明显变化；
21:49:07 `module 7` 出现一次异常跳变（本应恒 30000 的多个通道瞬间到
340k–426k、lost +1410，随后恢复、q 不变），疑为该模块传感器/遥测瞬时异常，
不是接触，待单独排查。

---

### 分阶段合手（I-64，2026-12-23 起；2026-12-24 真机成功）

- **背景**：12-23 20:38 新瓶位真机同时合手时，拇指在瓶后、食/中指在瓶外侧同时
  收拢，把自由站立的瓶子推走（`closed without contact`，瓶心 +48 mm）。
- **机制**：新增 `close_thumb_delay`（0–2 s，默认 0 = 旧同时合手）。前 `delay`
  秒只让食指/中指合，拇指保持；延迟窗口内不触发 `stalled`/`grasped`；之后
  仍按原接触限力 `close_max_lead=0.35`、回退预压 `grasp_hold_preload=0.25`、
  手故障监控执行。预算 `travel/velocity + still_time + 1 + close_thumb_delay`。
- **参数面**：`hand_bridge` 参数 `close_thumb_delay`；三个 launch 参数
  `hand_close_thumb_delay`（`g1.launch.py` / `g1_moveit.launch.py` /
  `g1_real.launch.py`）；`execute --close-thumb-delay`；`prepare
  --close-thumb-delay` 传给 `--sim-verify` 并记录在 preview，execute 省略时
  继承（显式不同值告警）；`mujoco_play_staged.py` / `mujoco_view_staged.py`
  `--close-thumb-delay` 可预演同一合手顺序。
- **注意**：延迟窗口结束后，`stalled()` 按全部手指取最大速度；拇指还在移动时
  会掩盖“延迟期间已停住的食指/中指”，接触要等拇指也停下后才登记（预算已含
  延迟；真机 15°/10 cm 与 0°/8.5 cm 均正常报 `grasped`）。如果要更早判定，
  需要改成逐指 stall，尚未真机验证。
- **启动类型 bug**：execute 最初传 `hand_close_thumb_delay:=1`，ROS 2 按
  INTEGER 解析，`hand_bridge` 声明 DOUBLE 直接崩溃（`/g1_hand/right/grip
  is unavailable`，未发生接近）。已用 `ParameterDescriptor(dynamic_typing=True)`
  + `:.3f` 浮点字面量修复；见 incidents I-64。
- **真机**：12-23 21:32（15°/10 cm）与 12-24 14:20/14:28（0°/8.5 cm）均
  `EXECUTE_OK`；手日志 `thumb delayed 1.00s`、`grasped ... 0.35 rad short;
  backing off to contact + 0.25 rad preload`，5 s 保持 7 指健康。

## 6. 实测记录

### 开合（2026-12-12，`kp=1.5 kd=0.1`）

| 动作 | 耗时 | 残留误差 |
|---|---|---|
| 左手张开 | 3.1 s | 0.15 rad |
| 左手合拢 | 2.6 s | 0.06 rad |
| 右手张开 | 3.1 s | 0.17 rad |
| 右手合拢 | 2.6 s | 0.06 rad |

张开时的 0.15–0.17 rad 残留主要在 `thumb_2`：`kp=1.5` 推不到 0 就停了，属于静摩擦，不是故障。
合拢残留 0.06 rad 也是同样的原因。

左手轨迹（弧度，张开方向）：

| 关节 | 握 | 张开 |
|---|---|---|
| thumb_1 | +0.916 | +0.071 |
| thumb_2 | +1.498 | +0.124 |
| middle_0 | −1.472 | −0.042 |
| middle_1 | −1.666 | −0.024 |
| index_0 | −1.454 | −0.043 |
| index_1 | −1.693 | −0.044 |

两只手在**没人控制**时都会停在半握姿态（就是上表“握”那一列），这是固件行为。

---

## 7. 抓取怎么接

手的闭合**不需要视觉**，视觉只负责把指尖送到目标点。

当前真机抓取（2026-12-24，I-66；**不是**旧的掌心朝下顶抓）：

```
闭手前向 staging（wind-up → forward lift → rise above table → q_pre）
  → 右侧高位 pre-grasp（手从右后侧包住瓶身；0° 手掌竖直，与瓶轴平行）
  → 开手
  → 侧向低位下降到抓取高度（q_pre → q_g；目标 8.5 cm above table）
  → 横向移入瓶身 → /g1_hand/right/grip {data: true}（拇指延后 1.0 s）
  → 看 message 是不是 "grasped"（stall 0.35 rad short + 0.25 rad 预压）
  → 5 s 保持 → 开手释放 → 同栈回 rest（不抬升）
```

旧方案（掌心朝下顶抓）只适用于早期蓝盒子实验，已被 I-12/I-13/I-52/I-65/I-66
取代；不要再按“掌心朝下”规划当前瓶位。

要点：

- **不要松开 `max_excursion`**。手指手臂走**笛卡尔直线**，天然待在同一个 IK 分支里。
- 相机在胸口、手会从相机和物体之间穿过，最后 10–15 cm 是盲区，开环走完。
- 抓取点位于**离地 0.75–1.10 m、身前 0.2–0.45 m**（相机视野 ∩ 手臂可达，按 Dex3 指尖算）。
  普通 72–75 cm 的桌子在边缘上，0.9 m 左右的台面最合适。地面既够不着也看不见。
- 物体尺寸上限约 8–10 cm（张开指尖跨度约 12 cm，要留余量）。

---

## 8. 故障排查

| 现象 | 原因 |
|---|---|
| `no messages` on `/dex3/*/state` | 有线没连／IP 冲突（曾出现 PC 和机器人都是 `192.168.123.164`） |
| `no left hand state yet` | 桥还没收到状态就调了服务，等 1 s |
| 动作 1 ms 就返回 `closed without contact` | 旧版本 bug：第一拍 `commanded == measured` 使误差为 0。已有回归测试 `test_settled_never_fires_before_the_ramp_finishes` |
| `timeout` 但手指其实动了 | `grasp_timeout` 太小；现在是按行程动态预算 |
| 手不动但没报错 | 检查 `mode` 位域是否为 `i | 0x10` |
| 某指不动、`q` 停在半路、`grasped` 仍出现 | 查 `/dex3/<side>/state` 的 `motor_state[i].mode/motorstate`；`mode=0`/`motorstate=512` 是保护锁存。断电重启清锁存；`mode=0` 时不要发合手命令或硬掰（I-57） |
| 合手后 `hand_bridge` 返回 `hand fault: …` | 保护触发，`success=False`；`run_live_grasp` 会按失败处理并触发同栈回位；先只读确认电机状态，必要时断电重启 |
| `home_hands` 退出码 3 | 手电机 fault（不是普通 stall/未 home）；看输出里的 `motor faults:`；先断电重启并复核 `mode/motorstate` |
| 回位后 `current_pose/current_hands` 仍是旧值 | 旧版 `return_right_arm.sh` 在 `home_hands` 失败时会提前退出；I-57 已改为先刷新夹具再退出，必要时手动 `save_pose.py`/`save_hand_state.py` |
| 合手报 `grasped` 后约 1 s 出现 `thumb_2` fault | I-57 之前的根因：命令仍顶在完整闭合目标；I-58 起有限力 0.35 rad + 回退预压 0.25 rad + 保持期监控；若仍出现 fault，更新为断电重启并检查抓取几何 |
| 保持阶段 `LIVE GRASP FAILED: right hand motor fault during grasp hold` | I-58 监控生效：保持中手电机故障，已判失败并走释放/回位；不要把它当抓取成功 |

---

## 9. 触觉阵列（`press_sensor_state`，2026-12-21 补充）

- 触觉在 `HandState.press_sensor_state` 里，随 `/dex3/{left,right}/state` 一起发布：
  **9 个模块 ×（12 路压力 + 12 路温度 + `lost` 标志）**。外部资料称 Dex3-1 触觉版
  单手有 33 个压感点（指尖/指腹/掌）；本机实测也是 **每手 33 路有效**（活跃通道
  约 101,800–103,500 原始计数，其余 75 路恒为 30000），温度 20–24 °C，
  `lost` 约 1612 且基本不增长。**数据是未标定的原始计数，不是 N/Pa**。
- **2026-12-21 真机验证**：手在 rest 闭手姿势时从外面按手指，压力只有约 +100 计数
  的缓慢漂移（触觉垫朝内、没被加载）；把食指/中指**轻轻掰开**、再按压拇指/食指
  指腹或掌心时，压力明显响应：20 个通道变化 ≥100，最大
  **module 6 ch0 +17,400**（101,920→119,320）、module 6 ch2 +10,664、
  module 3 ch6 +8,568、module 8 ch9 +2,928、module 7 ch11 +2,328，松开后回到基线；
  同期电机 q 也对应变化（index_0/1、middle_0/1 约 14.5–16 s 被掰开，thumb_1 约
  18.3 s 移动）。`lost` 25 s 内只 +1。**结论：触觉可用，可做接触/滑脱检测**；但
  模块↔手指的精确映射还要逐个手指单独按一次确认，且要用相对基线的变化量而不是绝对值。
- 当前 `hand_bridge` **只读 `motor_state`**，不读也不记录 `press_sensor_state`；
  合手判断仍是位置误差 + 速度归零的 stall。2026-12-21 真机合手时返回
  `grasped: fingers stalled 0.96 rad short`，但用户观察到**瓶子在手指闭合时滑落**：
  stall 只说明手指被挡住，不等于夹稳；闭合后的实测手态也显示并非所有手指都合到
  闭合目标。
- 只读探针：`tools/read_hand_tactile.py`（订阅 `/dex3/{left,right}/state`，不发任何
  命令，不需要起臂栈；`--watch 25` 可录一段 10 Hz 压力时间线，输出变化最大的通道）：

  ```bash
  python3 tools/read_hand_tactile.py --side right --samples 3 \
      --out log/g1_agent/hand_tactile_baseline.json
  ```

  先在手臂静止时抓一次 baseline，再用手轻压指尖/指腹（或空合一次）再抓一次，比较
  哪些通道的压力变化、`lost` 是否增长，即可判断这台机器的触觉是否可用。注意闭手时
  指腹朝内，从外面按手指可能加载不到传感器；掰开手指或按压指腹/掌心才会明显响应。
- 待办：确认触觉可用后，在合手过程中连续记录压力（可给探针加 watch 模式），用压力
  上升/跌落判断接触与滑脱；同时回位逻辑在手里有物体或瓶子滑落时不能用静态瓶子做
  碰撞校验（先开手释放再 retrace，或加受限的带物体回位模式）。
  2026-12-21 已实现 `--release-hand`（先开手释放再同栈 retrace，不携带物体）和
  触觉 watch；尚未把触觉实时接入合手成功判据，也未做模块↔手指的精确映射。
  下一次真机合手前应先用触觉确认接触，并结合 `motor_state` 判据避免再次触发
  拇指保护（I-57：合手速度已降到 0.5 rad/s）。
