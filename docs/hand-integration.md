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
| 触觉 | `press_sensor_state`：12 通道压力 + 12 通道温度 + `lost` 标志 |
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
| `closed without contact (err 0.06 rad)` | 合拢到底，手是空的 |
| `open (err 0.15 rad)` | 张开完成（残留误差见下） |
| `timeout after …` | 没在预算时间内收敛，`success=False` |

### 安全设计

| 机制 | 行为 |
|---|---|
| 斜坡限速 | `max_velocity=1.0 rad/s`，每拍最多走 `v/rate` |
| 起点从实测 | 第一条命令用**实测 q**，不会跳 |
| 限位钳制 | 所有目标按 URDF 限位裁剪 |
| 超时预算 | `行程 / vmax + still_time + 1s`，上限 `grasp_timeout=8s` |
| 空闲不发布 | 不动的时候**一条命令都不发**，节点挂了手就停在原地 |
| 单发独占 | 一次只能有一个动作，重复调用返回 `busy` |

### 夹住检测（重要）

`tau_est` **不可用** —— 两只手都报 `5861.08 / 1674.59` 这种明显不是 N·m 的值。
`power_v`/`power_a` 也全是 0。触觉阵列 `press_sensor_state` 有数据但没标定。

所以用的是**位置控制的固有信号**：

> 手指压到东西时，**位置误差大**（> `stall_error=0.2 rad`）且**速度归零**（< `stall_velocity=0.15 rad/s`），
> 并且要**持续** `stall_time=0.25 s` 才算数。

两个条件都要，且要持续 —— 只判误差会把“起步时指令跑在前面”误判成夹住。

---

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

```
预抓取（指尖在物体上方 8–10 cm，掌心朝下）
  → 笛卡尔直线下降到物体中心偏上
  → /g1_hand/<side>/grip {data: true}
  → 看 message 是不是 "grasped"
  → 抬起、保持
```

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
