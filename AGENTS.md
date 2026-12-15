# AGENTS.md — 给 AI 助手的第一页

这个仓库控制着一台**真的人形机器人**（Unitree G1 29-DoF + 两只 Dex3-1 手）。
下面的内容是硬规则，不是建议。全部来自真机事故，来源见
[docs/incidents.md](docs/incidents.md)。

## 先读这四份

1. [docs/incidents.md](docs/incidents.md) — 已经真的出过的事故，**读完再动手**
2. [README.md](README.md) 第 7 节「安全（真机必读）」
3. [docs/mujoco.md](docs/mujoco.md) — 哪些结论能信、哪些不能信
4. [docs/moveit-plan.md](docs/moveit-plan.md) — 离线 MoveIt 场景规划 + MuJoCo 回放（domain 77）

## 省时间（2026-12-14 用户要求"不要每次想这么久"）

1. **可达性/IK 用 `tools/ik.py`，不要用 `scipy.optimize.least_squares` 多起点。**
   一条命令约 1 秒（含建模型），200 个起点约 2 秒：
   ```bash
   python3 tools/ik.py --pos 0.459 -0.031 0.09 --zdir 1 0 0 --xdir 0 0 1 --seeds 48
   ```
   之前用 scipy 跑 360 个姿态花了**几分钟**，结果和这个一样（11 mm）。
   输出 `reachable` / `NOT reachable`，`--print-q` 给关节角。
2. **场景数字直接读 `tools/fixtures/bottle_scene.json`**（瓶子、桌面、相机量出来的
   坐标），不要重新推。当前姿态读 `tools/fixtures/current_pose.json`
   （用 `python3 tools/save_pose.py` 刷新，只读 /lowstate）。
   手不在 /lowstate 里：用 `python3 tools/save_hand_state.py` 把 /dex3/{left,right}/state
   存到 `tools/fixtures/current_hands.json`（只读；当前真机两手都是闭手 rest pose）。
3. **`docs/mujoco.md` 和 `tools/mujoco_grasp.py` 里的场景还是 12-14 早上的蓝盒子。**
   现在桌上的瓶子不是那个：尺寸/位置都在 `bottle_scene.json`。别把盒子的结论
   直接套到瓶子上；也先别把那几个常量当现值。
4. **深度测量要先把机器人上的 `teleimager-server` 停掉**（它占着 D435i），
   用 pyrealsense2 直接抓；测完再开回去。只有 waist 三个关节影响
   pelvis→camera 的变换。
5. 测量脚本/数据都放 `tools/fixtures/` 或 `tools/`，**不放 `/tmp`**。
6. **MoveIt 场景规划/回放走 [docs/moveit-plan.md](docs/moveit-plan.md)。** 离线栈用
   隔离 domain（`g1_plan.launch.py` 会拒绝 domain 0），没有 `/arm_sdk`；流程是
   `g1_plan.launch.py` → `tools/moveit_plan.py` → `tools/mujoco_play_moveit.py`。
   跑真机栈前先停掉离线栈，否则 `run_g1_moveit.sh` 的 guard 会把 move_group 当成
   正在运行的 arm stack 而拒绝启动。
7. **瓶子换位置先重测，不改轨迹常量。** 机器人上（先停 teleimager）跑
   `tools/measure_scene.py` 量瓶心/桌面；更新 `bottle_scene.json`，刷新
   `save_pose.py` / `save_hand_state.py`；本地 `g1_plan.launch.py rviz:=false` +
   `tools/moveit_plan.py`。2026-12-15 实测测量约 8.5 s、规划墙钟约 6.6 s。
   **透明 PET 瓶的深度半径不可信，用已知 66.4 mm 瓶径 + 橙色瓶盖中心**（I-13）。

## 硬规则

**1. `/arm_sdk` 只能有一个主人。**
启动前先 `./scripts/run_g1_moveit.sh status`；只用 `start` / `stop`。
不要用 `nohup … & echo $!` 记 pid 再 `kill` 它——那不是 `ros2 launch` 的 pid。
2026-12-14 两个 `g1_trajectory` 节点同时以 500 Hz 发不同目标，**手臂暴走**。
（现在有两层防线：脚本的单实例检查 + 节点启动时的发布者互锁。）

**2. 不要提高手臂增益。**
`kp=60, kd=1.5` 是基准。曾提到 150/3 想压下 0.17 rad 的重力下垂，结果**剧烈震荡**。
要治下垂用前馈 `motor_cmd[i].tau`（见 `docs/mujoco.md` F5），不要用增益。

**3. 不要重放 `tools/fixtures/failed_grasp_plan.json`。**
那是失败尝试的记录，不是配方。仿真证明它会把小臂压到桌面上：手在桌面高度横扫、
贴桌 14.0 s、末端差 8.9 cm、**全程没碰到物体**。详见 `docs/incidents.md` I-5。

**4. 规划场景里没有桌子时，"无碰"只对机器人成立。**
要抓桌上的东西，先把桌子加成 MoveIt 碰撞体。接近段必须**先到目标上方 10 cm、
再垂直下落**（笛卡尔直线 + 逐点 IK），不要关节空间直接扫过去。

**5. 真机规划不等于真机执行。**
kp=60 时全伸有 **0.17 rad / 约 8 cm** 的下垂，规划器不知道这件事。
曾因此把肘部压进躯干。任何"无碰"结论都要按这个误差打折。

**6. 动真机之前，先把数字给用户看，等确认。**
用户要的是"先看数据再动"。第一次上电后不要直接跑任务，先做**单关节 0.1 rad**
的验证动作。机器人没开机就先检查网卡（`enp7s0f1` 有没有 carrier），别猜。

**7. 不要相信"看起来像"的故障原因。**
`/plan_kinematic_path` 返回 `99999` 曾查了很久可达性，真正原因是当前状态本身
被判为碰撞（三处永久自交叠），已在 `g1.srdf` 里 disable，**不要删那些条目**。

**8. 不要为了让大行程通过而提高 `max_excursion`。**
当前（2026-12-15 新瓶位）MoveIt 抓取轨迹的最大行程是 **1.906 rad**（右腕 roll，
按每个 waypoint 统计），真实栈轨迹执行器默认的 `max_excursion=0.6` 仍会拒绝它。
这次没有执行，也没有改护栏；真机前必须先把数字给用户看并确认，不要偷偷调大。
旧计划 2.016 rad（右肩 yaw）是 `xdir` 选反导致翻手 180° 的产物，已在 I-12 修正，
不要拿它当"必须放行"的理由。低行程 IK 分支（1.064 rad）的 OMPL 路径会碰桌，
不能只看目标行程就选它（I-13）。离线 MoveIt 栈也不要和真机 MoveIt 栈同时跑。

## 已知事实，别重新测

| 事实 | 值 |
|---|---|
| 机器人 | G1 29-DoF + Dex3-1（两只手，各 7 自由度） |
| 有线网卡 / 机器人地址 | `enp7s0f1` / `192.168.123.164` |
| 手臂增益 | `kp=60, kd=1.5`（腰 240/6，腿 300/10） |
| 手指增益 | `kp=1.5, kd=0.1` |
| 全伸下垂 | 0.17 rad，约合手上 8 cm（kp=60） |
| 手臂可达半径 | 肩到指尖 54.1 cm，手腕约 45 cm |
| 手指间距 | 食指+中指固定 5.7 cm（俯抓时物体在这个方向的宽度必须 < 5.7 cm 才能跨过去） |
| 手张开时的夹持开口 | 平面插入时拇指指腹到食指/中指指腹约 **3.8 cm**（I-9）；**但先接近再合手能包住 6.6 cm 瓶身**，仿真抬升 ~76–87 mm（h=0.10/0.08；I-10/I-11/I-12/I-13，真机未验证） |
| 真机手位（2026-12-15 13:55） | 左右手都停在闭手 rest pose（约等于 `CLOSED`）；不在 /lowstate，见 `current_hands.json` |
| 当前抓取目标 | `GRASP_HEIGHT=0.10`（h=0.08 静态下指碰桌；h=0.09/0.095 会把瓶子碰下桌），`TARGET_DY=-0.045`，接近方向向下 30°，`xdir=(0,0,-1)`（2026-12-15 手从 rest 旋转 50.1°）；`xdir=(0,0,1)` 是翻手 180° 的 I-12 错误 |
| 当前物体（2026-12-15 13:55） | 橙盖 PET 瓶：直径 66.4 mm、高 179.6 mm，瓶身到 h=115 mm；中心 **(0.3895, 0.0140)**，桌面 z≈-0.0313（用户今天又挪了；视觉中心 ±5 mm，见 I-13） |
| 瓶子到右肩的距离 | 0.4915 m（z=0.047 处）/ 0.4719 m（抓取高度 h=0.08），可达上限 0.541 m — **够得着** |
| 深度相机 | D435i，fx 604.121 / fy 603.755 / cx 323.267 / cy 244.263，深度单位 mm；serial 243122075771 |
| URDF | 用 `g1_29dof_with_hand_rev_1_0.urdf`（**不是** `g1_29dof_rev_1_0.urdf`，那个是橡胶手） |
| 测试 | `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q` |

## 上真机的固定顺序

```bash
cd ~/Desktop/unitree_ws
./scripts/run_g1_moveit.sh status        # 先确认没有残留
./scripts/run_g1_moveit.sh start         # 只用这个启动，它会拒绝双实例
# 然后：单关节 0.1 rad 验证 → 小幅度动作 → 才谈任务
./scripts/run_g1_moveit.sh stop          # 按进程组收，并复查
```

离线的 MoveIt 栈（`g1_plan.launch.py`，domain 77）也算在 `run_g1_moveit.sh` 的
running guard 里；跑真机栈前先把它停掉。

仿真里能先验的（几何、路径形状、抓取姿态），**先在仿真里验**：

```bash
python3 tools/mujoco_grasp.py probe      # 静态干涉
python3 tools/mujoco_grasp.py run --staged 0.10 --grasp-yaw -90 --servo 6
```

## 当前状态（2026-12-15 14:00 左右）

- **今天用户又挪了瓶子**（13:55 用头部 D435i 重新量，`tools/fixtures/bottle_scene.json`）：
  瓶心从 (0.3426, -0.0166) 变到约 **(0.3895, 0.0140)**，总高 179.6 mm，桌面
  z≈-0.0313。右肩到瓶心 0.4915 m（上限 0.541 m）——**够得着**。透明瓶身视觉中心
  约 ±5 mm（I-13）；昨天的场景/轨迹在 `bottle_scene_2026-12-14.json` /
  `moveit_plan_2026-12-14.json`。
- **不用腰，右臂单独**：侧抓瓶身（当前 `GRASP_HEIGHT=0.10`，接近方向向下 30°、
  两指上下分开）IK 残差 **0.02 mm / 0.0°**（`tools/ik.py`，只用 7 个右臂关节）。
  没有发过腰部指令；MuJoCo 里腰的 roll/pitch 会有约 0.012–0.029 rad 的被动下垂（I-13）。
- **`mujoco_bottle.py` 的 TARGET_DY 符号曾经写反了**：`+0.030` 让整个掌/指插进瓶身
  **42 mm**（就是用户说的"穿模"）；改回 `-0.045` 后张开手离瓶身约 **12.8 mm**
  （h=0.10，I-12）。
- **抓取结果**：静态把张开手放目标点再合手（h=0.08）只有 ~9 mm（I-9）；先接近再合手
  的完整序列能托起 ~76–87 mm（h=0.10/0.08，I-10/I-12/I-13）。当前默认 `GRASP_HEIGHT=0.10`
  （桌面余量；h=0.09/0.095 会把瓶子碰下桌）。接触在 thumb_2/index_1/middle_1；
  仿真 mu=0.7、自碰撞关闭、瓶身会滑移并倾斜 ~18–20°。**真机未验证。**
- **MoveIt 离线规划 + MuJoCo 回放（I-11/I-12/I-13）**：[docs/moveit-plan.md](docs/moveit-plan.md)。
  `g1_plan.launch.py rviz:=false`（domain 77，无 /arm_sdk，headless）+ `tools/moveit_plan.py`
  生成当前 `tools/fixtures/moveit_plan.json`（**162 点/16.0 s，瓶心 (0.3895,0.0140)，
  手从 rest 旋转 50.1°**），再 `tools/mujoco_play_moveit.py --headless` 回放。
  OMPL 133 点 + Cartesian 30 点，终点误差 0.0049 rad；规划命令墙钟约 6.6 s。
  规划阶段 `thumb_2`–桌最大 0.1 mm；手位比规划低 11.2 mm（腰被动下垂
  −0.012/+0.029）；合手+抬升瓶子 +76.1 mm、倾斜 19.8°，最大穿透 1.4 mm。
  **最大关节行程 1.906 rad（右腕 roll，按全轨迹统计），真实栈执行器默认
  max_excursion=0.6 会拒绝**。低行程 IK 分支 1.064 rad 的 OMPL 路径撞桌，不能用。
  计划假定右手已张开（真机手现在闭着），用的是 2026-12-15 13:50 刷新的姿态；
  真机前要刷新、重规划，并按单关节 0.1 rad 顺序验证。当前状态是机器人开机、
  teleimager 未运行、无 `/arm_sdk` 发布者；**没有做过真机动作**。
- 上一次真机测试失败后机器人被用户**关机**；2026-12-14 晚用户又开机并换了瓶子，
  没有残留进程在写 `/arm_sdk`（`./scripts/run_g1_moveit.sh status` 复查），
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
  （当前姿态下 MoveIt 回放约 76 mm，h=0.10；旧姿态的 ~81 mm 不再作准）。窗口里 P
  暂停/继续，关窗口退出；`--no-approach` 从目标点（右手已张开）直接合手/抬起，
  用来复现 I-9。
- 桌子/瓶子的边长也进了 `bottle_scene.json`（`table.x_min` 0.2579，
  `x_max` 0.7190，`y` -0.3389..0.3664）：`tools/mujoco_bottle.py` 用它建桌面。
- 新增事故请按 `docs/incidents.md` 的结构往下追加，**不要改写已有条目**。
- 可复现的失败样本放 `tools/fixtures/`，**不要放 `/tmp`**（`/tmp` 会被清掉，
  一份复现不出来的事故记录等于没有）。
