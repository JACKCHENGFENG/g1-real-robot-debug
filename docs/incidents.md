# 事故记录与踩坑清单

> 这个文件是给"下一个人"看的，尤其是**下一位用 AI 助手的人**。
> 每条都按同样的四段写：**看到了什么 / 根因 / 证据 / 现在的防线**。
> 新增事故请往下追加，**不要改写已有的**——被改掉的事故会再发生一次。
>
> 动真机之前先读 `AGENTS.md` 和本文件，再读 `README.md` 第 7 节。

时间线里所有"实测"数字都来自这台 G1（29-DoF + 两只 Dex3-1，站立），不是文档抄的。

---

## I-1｜两个 `/arm_sdk` 发布者同时在线 → 手臂暴走

**日期** 2026-12-14　**严重度** 高（真机失控）

**现象**
用户报"手臂暴走了"，随后直接关掉了 G1 电源。

**根因**
两个 `ros2 launch` 同时在跑，也就是两个 `g1_moveit.trajectory` 节点各自以 500 Hz
往 `/arm_sdk` 发**不同的目标**，手臂在两组目标之间被反复拉扯。

起因是我的重启流程写错了：

```bash
nohup ros2 launch g1_moveit g1_moveit.launch.py ... & echo $! > /tmp/g1_launch.pid
# ...
kill $(cat /tmp/g1_launch.pid)      # ← !!
```

`$!` 记的是**外层包装**的 pid，`kill` 掉它之后真正的 `ros2 launch` 还活着；接着又起了
一套新的，于是两套并存。

**证据**
`pgrep -af move_group` 当时给出两个进程，且分属不同进程组：

```
PID    PGID   ELAPSED  COMMAND
14857  14819  10:26    moveit_ros_move_group/move_group ...
16358  16306   5:39    moveit_ros_move_group/move_group ...
```

**现在的防线**（两层，缺一不可）

1. **`scripts/run_g1_moveit.sh start|stop|status`**——启动前扫描所有会写 `/arm_sdk`
   的进程（launch / trajectory / hand_bridge / state_bridge / move_group），有就
   **直接拒绝启动**；整栈用 `setsid` 放进独立会话，`stop` 按进程组收掉并复查。
2. **节点级互锁**——`g1_moveit.trajectory` 启动时先等 2 s 让 DDS 发现完成，然后查
   `get_publishers_info_by_topic("/arm_sdk")`；只要已经有别的节点在发，就抛异常退出。
   （此时权重还是 0、什么都还没发出去，所以这 2 s 是安全的。）

**不要做**
- 不要用 `nohup … & echo $!` 记 pid 再 `kill` 它——这个 pid 不是你想杀的那个。
- 不要用会匹配到自己的 `pkill -f` 模式（我这样把自己的 shell SIGTERM 了两次）。
- 不要"重启一下试试"——先 `run_g1_moveit.sh status`，看清楚了再动。

---

## I-2｜提高手臂增益治下垂 → 剧烈震荡

**日期** 2026-12-14

**现象**
为了压掉 0.17 rad 的重力下垂，把手臂增益从 `kp=60, kd=1.5` 提到 `kp=150, kd=3.0`，
手臂**剧烈震荡**。

**根因**
下垂是重力造成的稳态误差，不是"增益不够"。加增益等于让反馈环去追一个它本来就
追不上的目标，同时把带宽推到执行器跟不上的地方。

**现在的防线**
`trajectory.py` 的 `GAIN_TABLE` 上方写死了注释：不要动这些数，记着 kp=150 那次
震荡。**手臂增益就停在 60/1.5。**

**如果确实要治下垂**：用**前馈**，不要用增益。`motor_cmd[i].tau` 一直在发 0；
MuJoCo 里验证过，填进模型重力力矩后关节误差从 0.026 rad 变成 **0.000 rad**，
而 PD 环一点没动（见 `docs/mujoco.md` F5）。**这项还没有在真机上验证过**，
系数必须在真机上标定。

---

## I-3｜肘部卡进躯干

**日期** 2026-12-14

**现象**
规划给定的轨迹走完之后，手臂继续运动时卡死，无法再动。实测 `right_elbow_link`
跑到了 `(0.034, -0.126, 0.109)`——在躯干里面。

**根因**
**规划器假设完美跟踪，真机有 0.17 rad 下垂。** kp=60 时全伸 0.17 rad，换算到手
上约 **8 cm**。规划出的无碰路径，真机执行时整条路径下移 8 cm，肘部就进了躯干。
这不是建模噪声，是物理约束。

**后果处理**
用一条**未规划的两点轨迹**把手臂挪出来，目标
`[0.25, -0.25, -0.55, 0.90, 0.60, -0.20, -0.90]`。

**现在的防线**
- 这个偏差必须当成**已知的系统误差**：任何"全程无碰"的结论都只在理想跟踪下成立。
- `max_excursion`（默认 0.6 rad）、`start_tolerance`（0.10）、
  `max_plan_velocity`（0.6）这些守卫不要放松。
- 真机上要动，先做**单关节 0.1 rad** 的小动作，确认跟随正常再往上加。

---

## I-4｜`/plan_kinematic_path` 一直返回 `99999`

**日期** 2026-12-14　**看起来像**"目标不可达"，**实际不是**

**现象**
怎么改目标、怎么换姿态，规划都返回 `99999`，日志里是
`Skipping invalid start state (invalid state)` 和 `start tree could not be initialized`。

**根因**
**当前状态本身被判为碰撞**，OMPL 于是没有任何合法起点。模型里有三处**永久**自交叠：

| 位置 | 重叠量 | 条件 |
|---|---|---|
| 肩壳 ↔ `torso_link` | 3–7 mm | **任何姿态**都在 |
| 拇指 ↔ `right_hip_pitch_link` | 2 mm | 实测站姿下 |
| 掌心 ↔ `thumb_2` | 0.1 mm | 手指弯到实测休息位时 |

**现在的防线**
`src/g1_moveit/config/g1.srdf` 里有 5 对 `disable_collisions`，每对都写了注释和
理由。**不要删。**

**教训**
`99999` 不等于"够不着"。先看日志里有没有 invalid start state，再去看当前姿态是不是
自己跟自己撞上了。这次按"可达性"查了很久，方向全错。

---

## I-5｜重放 `grasp_plan.json` 会把小臂压到桌面上

**日期** 2026-12-14（真机失败，随后在 MuJoCo 里复现）

**现象**
抓取没成功，手臂够不到物体。

**根因**
那份轨迹是**关节空间**规划出来的：从低处起手，先往前平移、再抬高，于是中途在桌子
的高度上扫过去。而且 MoveIt 的规划场景里**没有桌子**——那条路径对机器人自己是
无碰的，对家具不是。

**证据（MuJoCo，同一份 URDF，`docs/mujoco.md` F1）**

| | 仿真结果 |
|---|---|
| 贴桌时间 | **14.0 s / 22.1 s** |
| 最终位置 | `(0.218, -0.079, -0.083)`，目标是 `(0.307, -0.011, 0.007)` → **差 8.9 cm、低了 9.0 cm** |
| 是否碰到物体 | **没有**，峰值接触力 0.0 N |
| 肩关节误差 | 0.36 rad（PD 被桌子顶到饱和） |
| 增益 ×10 | 仍然 0.396 rad 误差、仍然贴桌 15.1 s、仍然碰不到物体 → **是路径形状的问题，不是增益** |

**现在的防线**
- **不要重放 `tools/fixtures/failed_grasp_plan.json`。** 那是一次失败尝试的记录，
  不是配方。（原始路点在 `/tmp/grasp/` 里，`/tmp` 已被清掉；仓库里保存的是**同一对
  端点**的关节空间插值——端点与实测起始姿态一致，失败照样复现。端点才是被真机执行
  的那个数。）
- 接近段必须**先到抓取点上方 10 cm，再垂直下落**（笛卡尔直线，逐点解 IK）。
  仿真里这样走**完全不会碰桌子**（`--staged 0.10`）。
- **把桌子加进 MoveIt 规划场景**再规划。
- 仿真复现命令：`python3 tools/mujoco_grasp.py run --finger-level 0.55 --render …`
  （默认读仓库里的 fixture，不依赖 `/tmp`）

---

## I-6｜抓取几何：手的方向和抓取点都不对

**日期** 2026-12-14（MuJoCo 里发现，真机上未验证）

**现象**
就算把接近段改对了，也抓不起来。

**根因（两条，都是几何的）**

1. **手指只能沿一个方向张开。** 现在规划的朝向（偏航 0°）跨的是物体 **8.3 cm**
   那条边；0.55 屈曲时两个指尖只相距 **5.7 cm**——指尖其实在物体**里面**，
   落在顶棱上就滑掉。绕接近轴转 **±90°**（跨 5.0 cm 那条边）才行：

   | 手绕接近轴 | 抬升 |
   |---|---|
   | 0°（原计划） | −0.6 mm，什么都没抓住 |
   | +90° | +31.0 mm |
   | −90° | +44.3 mm |

2. **抓取点在物体顶面以下 8 mm**，从上往下**只能穿过物体**才能到达。伺服会停在
   比目标高 5.7 mm 的位置——因为手指已经压在盒子顶上了。

**证据** `docs/img/mujoco-fingers-on-box.png`、`docs/mujoco.md` F3/F4。

**尚未解决**
抓取需要重新设计（转 ±90° + 抬高抓取点，或改成从侧面抓）。**当前没有可用的抓取配方。**

---

## I-7｜`g1_29dof_rev_1_0.urdf` 是"橡胶手"

**现象**
抓取帧（`*_grasp_link`）和手指关节全都会消失；RViz 里手是一整块。

**根因**
仓库里有两份 URDF。`g1_29dof_rev_1_0.urdf` 是**橡胶手**版本（一个固定 link，
没有任何手指关节），`g1_29dof_with_hand_rev_1_0.urdf` 才是这台机器用的
Dex3-1 版本。

**现在的防线**
`g1_moveit.model.HAND_URDF` 指向带手的那个，所有 launch 都走它。
`test/test_config.py` 会检查。

---

## I-8｜SRDF 的注释把 XML 写坏了

**日期** 2026-12-14（当天收尾时才发现）

**现象**
`pytest src` 里 `test_config.py` 的 12 个用例一起报
`xml.etree.ElementTree.ParseError: not well-formed (invalid token): line 205`。

**根因**
我给 `g1.srdf` 加说明注释时写了 `current state invalid -- OMPL ...`。
**XML 注释里不允许出现 `--`**（`--` 只允许出现在注释的结束符里）。
标准解析器直接拒绝；MoveIt 用的 tinyxml2 比较宽松，所以当时 `move_group`
照常跑起来了，问题一直没暴露。

**现在的防线**
`test_config.py` 会解析 `g1.srdf`，所以从今往后这条会被测试拦住。
**写 XML 注释别用 `--`，别用 `-->` 结尾以外的双连字符。**

---

## I-9｜瓶身侧抓从头就不成立：手张开的口只有约 3.8 cm

**日期** 2026-12-14（MuJoCo 几何检查 + 合手仿真；真机未验证）

**现象**
1. `tools/mujoco_bottle.py` 渲染出来"G1 穿模"：整个掌和手指插进瓶身
   **42 mm**（用户先发现）。
2. 把穿模修掉后，合手仍然夹不住：瓶子被推走 45 mm 左右，抬升时又掉回桌面。
3. 瓶颈/瓶盖也试过（侧倾 30°/40°/50° + 多种偏移），要么张开手就撞瓶肩，
   要么合手把瓶子推飞（抬升 -3.5 mm ~ -5 m）。**没有一个能抓住。**

**根因（两条）**

1. **偏移符号写反了**：抓取帧的 `TARGET_DY` 写成 `+0.030`，瓶心就落在抓取帧
   捏合轴的 -30 mm 一侧，掌/指整体插进瓶身；改成 `-0.045` 后张开手离瓶身
   **6.2 mm**。这是"穿模"的直接原因，和抓取能力是两回事。
2. **瓶身对手来说太粗**：Dex3-1 张开（手指关节全 0）时，网格 AABB 在捏合方向：
   拇指 `thumb_1` y 30.3–45.3 mm、食指/中指指腹内侧 y ≥ -8.1 mm
   → 拇指到指腹只有 **约 38 mm**；瓶身直径 **66.4 mm**。按指腹可达范围，
   能夹住的圆柱直径上限约 38 mm，**瓶身放不进去**。
   瓶颈 29 mm 能进开口，但瓶颈+瓶盖的窄段只有 **43.8 mm 高**，而食指和中指
   上下相距 **57 mm**，下指必然顶到瓶肩/瓶身（宽 52–66 mm）。

**证据**
- `docs/img/bottle-grasp-open.png`（修正后张开手 + 6.2 mm 间隙）、
- `tools/mujoco_bottle.py` 现在会打印 `open hand-bottle clearance`；
- 合手仿真：body dy=-30/-45、neck 侧倾 30/40/50 全部失败（瓶子位移 40–98 mm，
  抬升 -3.5 mm 到 -5 m）。数字在 2026-12-14 20:45 那次测量的瓶子上复现。

**现在的防线**
- `AGENTS.md` 已知事实里记了"开口 3.8 cm"；
- `mujoco_bottle.py` 的 `TARGET_DY` 注释写明了符号和"不是可用抓法"；
- **别把 `--grasp` 的目标发真机**。瓶身侧抓目前没有配方。

**尚未解决**
要抓这个瓶子，需要换思路：比如先收拢手指做成预抓形状、从上方抓瓶颈/瓶盖，
或者换更细的物体/夹具。动真机前仍要按"单关节 0.1 rad → 小幅度"的顺序验证。

---

## I-10｜对 I-9 的更正：先接近、再合手，仿真里能托起 66 mm 瓶身

**日期** 2026-12-14（MuJoCo；真机未验证）

**更正**
I-9 只测了"把张开的手静态放到目标点，再合手"，据此说瓶身侧抓"从头就不成立"。
用户看了完整 viewer sequence 后说"仿真里能抓住了"；复测确认用户是对的：

| 测法 | 手相对目标 z | 瓶底升高 | 瓶倾斜 | 接触 |
|---|---|---|---|---|
| 手已在目标点，张开→合手→抬 | +58.9 mm | **+8.8 mm** | 20.5° | index_1 / middle_1 / thumb_2 |
| 从 +10 cm 张开手 → 垂直下落 → 合手 → 抬 | +58.9 mm | **+87.3 mm** | 20.5° | 同上 |
| 从 +20 cm、真实闭手 → 先张开 → 下落 → 合手 → 抬 | +58.9 mm | **+87.2 mm** | 20.1° | 同上 |

也就是说：**平面插入的开口（约 3.8 cm）不等于顺序接近后的可抓直径。** 手指/拇指
从不同 z 位置包住圆柱，先接近再合手可以把 66.4 mm 瓶身托起来。静态 `--grasp`
的 8.8 mm 不能代表完整序列。

**但完整序列有几个硬限制，别当配方：**
- **安全起点要 +20 cm**：真实闭手在 +10 cm 处张开手 clearance 只有 **-0.7 mm**
  （已接触瓶子），一开手就把瓶子碰倒（t=1.4 s 时瓶倾 43°，+34.7 mm）；+20 cm
  处闭手 clearance **65.8 mm**，张手安全。viewer 因此从 +20 cm 起步，先张开右手
  再垂直下落。
- **下指会碰桌面**：目标点张开手时 `right_hand_index_1_link` 与 table 有接触
  （`table`–`right_hand_index_1_link`），真机前需要把抓取高度/接近姿态调高或避开。
- **手臂下垂**：合手/抬升期间手相对目标下垂约 18–19 mm（kp=60 + 负载）。
- **仿真参数是猜的**：mu=0.7、自碰撞关闭；瓶子会滑移，末态倾斜约 20°，握持点
  不是原目标点。**真机没有验证过，不能直接发真机。**

**现在的防线**
- `tools/save_hand_state.py` 把真机 `/dex3/{left,right}/state` 的手位存到
  `tools/fixtures/current_hands.json`，MuJoCo 两个工具都用它做初始手位
  （真机当前是闭手；之前仿真从全 0 张开手开始，所以用户看到"和真机不一样"）。
- viewer 起始高度 +20 cm、先张开右手，再走"目标上方 10 cm → 垂直下落"；底部
  实时显示 `hand ±mm | bottle ±mm`，抬升成功会看到 bottle 上升。
- `AGENTS.md` 已改口：不是"不可行"，而是"仿真能托起，真机未验证 + 有碰桌/摩擦疑点"。

**尚未解决**
真机验证前至少要：把下指从桌面抬开、用 MoveIt/路径规划保证接近段无碰、确认摩擦/
负载下的实际握持。当前仍不能把 viewer 的序列直接当作真机指令。

---

## I-11｜离线 MoveIt 场景规划：圆柱尺寸顺序、OMPL 需重试、2.0 rad 行程

**日期** 2026-12-14（离线 MoveIt/RViz + MuJoCo；真机没有动作）

**做了什么**
搭了隔离 domain 的 MoveIt 栈（`g1_plan.launch.py`，没有 state bridge / hand bridge /
轨迹执行器），用保存的 `current_pose.json` + `current_hands.json`（右手设为张开），
把桌子 + 4 段瓶子加入 planning scene，然后：

1. `/plan_kinematic_path`（OMPL）规划到 q_pre（抓取点上方 10 cm）；
2. `/compute_cartesian_path` 垂直下落到抓取点 q_g（抓取高度 h=0.10）；
3. 把 239 点、23.7 s 的轨迹送进 MuJoCo 回放。

**踩坑 / 发现**
- 一开始 `/compute_cartesian_path` 只走了 45%，MoveIt 报 `right_hand_index_1_link`
  与 `bottle` 碰撞，而 MuJoCo 同一目标有 13 mm 间隙。根因是 ROS 2 Humble 的
  `shape_msgs/SolidPrimitive` **CYLINDER 尺寸顺序是 `[height, radius]`**，不是
  `[radius, height]`（MuJoCo 的 cylinder `size` 顺序相反）。按半径 0.033、高 0.115
  填，MoveIt 实际建成半径 0.115 m 的薄饼，产生假碰撞；改成 `[height, radius]` 后
  Cartesian 100%（33 点、3.2 s）。查询 `/get_planning_scene` 能看到实际尺寸，
  以后先看这个。
- OMPL 到 q_pre 在 10 attempts / 15 s 时返回 `-2`：插值路径第 56 个状态
  `table`–`right_hand_index_1_link` 碰撞。30 attempts / 30 s 才找到有效路径
  （207 点、20.6 s）。这条规划有随机性，重试不是可选的。
- 轨迹 239 点、23.7 s，起点与保存姿态误差 0，终点误差 0.0035 rad。
  **最大关节行程 2.016 rad**（右肩 yaw 约 2.01 rad），峰值隐含速度 0.15 rad/s。
  `execute_plan.py` 默认 `max_excursion=0.6 rad` 会拒绝它——这次没有执行，也没有
  改护栏；真机前必须显式决定。
- 离线栈用 `ROS_DOMAIN_ID=77`；launch 拒绝 domain 0。`run_g1_moveit.sh status` 会把
  这里的 move_group 算成“arm stack running”，所以启动真实栈前要先停离线栈。
- `/display_planned_path` 的 `DisplayTrajectory.model_id` 不能为空，否则 RViz 的
  MotionPlanning 不显示这条轨迹；填充为 URDF 的 robot name 后可见。

**MuJoCo 回放（kp=60、右手真实闭手先张开、无自碰撞）**
- 整条 MoveIt 轨迹没有 table 接触；轨迹阶段有一次 `palm`–瓶子 0.1 mm 擦碰。
- 到抓取点时瓶子仍直立，手端点比规划目标低 9.7 mm：右臂关节与轨迹一致，
  但腰部 roll/pitch 有约 −0.023 / +0.026 rad 的**被动下垂**（没有发腰指令）。
- 合手并抬 8 cm：瓶子升高 **81 mm**、倾斜 19.6°，接触在
  `thumb_2` / `index_1` / `middle_1`；没有桌面接触。
- MoveIt 轨迹假定**右手已张开**；真实右手现在是闭手，张开手是真实动作，尚未执行。
- 计划用的是 21:02 的保存姿态，不是执行前的实时姿态；真机前要刷新并重规划。

**未解决**
决定 `max_excursion` 护栏；真机先张开右手；刷新姿态后重规划；按 AGENTS 的单关节
0.1 rad → 小幅度 → 任务的顺序验证；重新评估下垂/碰撞余量。

---

## I-12｜"为什么手要转 180°"：侧抓 xdir 选反；顺带修正 max_excursion 统计

**日期** 2026-12-14（离线 MoveIt/RViz + MuJoCo；真机没有动作）

**用户发现问题**
"为什么手要转180度。你这样还不如用左手。"

**根因**
`ik.rotation_from_axes(zdir, xdir)` 用 `+x` 食指/中指分开方向、`+y = z × x`
捏合轴。侧抓时 `zdir=(cos30°,0,-sin30°)`；原代码用 `xdir=(0,0,1)`，得到的
`+y` 是 **−Y**，而手在 rest 的 `+y` 约为 **+Y**。所以手从当前位到抓取位的
旋转角是 **165.9°**——视觉上就是绕掌法向翻了 180°。旧 `grasp_link` 的四元数
`w=0`（正好 180°）也是同一件事。这不是抓瓶必需的姿态，是选轴错误。

改 `xdir=(0,0,-1)` 后 `+y=+Y`，目标从瓶左移到瓶右（`TARGET_DY` 沿手 +y，
符号不变），手从 rest 到抓取位的旋转降到 **46.7°**。`ik.py` 和
`mujoco_bottle.py` 都加了注释；`moveit_plan.py` 现在会打印并保存
`hand_rotation_from_rest_deg`，以后看到 >120° 先查是不是又翻手了。

**修正后的结果（I-11 的旧计划已被取代）**

| 项目 | 旧（xdir=+Z） | 新（xdir=−Z） |
|---|---|---|
| 抓取点 y（瓶心 −0.0166） | +0.0273（瓶左） | **−0.0627（瓶右）** |
| 手从当前位旋转 | 165.9° | **46.7°** |
| 轨迹 | 239 点 / 23.7 s | **188 点 / 18.6 s** |
| 最大关节行程 | 2.016 rad（肩 yaw） | **1.712 rad（右腕 roll）** |
| 合手抬升（MuJoCo） | 81 mm / 19.6° | **77.0 mm / 18.5°** |

- 新计划：OMPL 156 点/15.4 s + Cartesian 33 点/3.2 s；终点误差 0.0105 rad；
  轨迹阶段没有 table 接触；到抓取点时瓶子仍直立，手比目标低 7.1 mm
  （腰被动 roll/pitch −0.007/+0.022，没发腰指令）；合手/抬升接触在
  `thumb_2`/`index_1`/`middle_1`，最大穿透 1.2 mm；没有桌面接触。
- 新计划仍用 21:02 保存姿态，右手在 MoveIt 中假定张开；真机右手现在闭着。
- **左手的结论**：自然左手的侧抓同样可行（hand rotation 46.3°、开手间隙
  13.38 mm、简单 approach-close-lift 抬 63.6 mm；目标点相对当前的最大关节差
  1.421 rad，这是单点值，不是全轨迹）。修正后的右手对应值是 46.7°、12.77 mm、
  71.8 mm / MoveIt 回放 77.0 mm，目标点单点最大关节差 1.323 rad（全轨迹 1.712
  rad 来自 q_pre 的腕 roll）。右手在这几项上略好；左手也没有消掉 0.6 rad 的行程
  问题，且需要另做左臂 MoveIt 规划/执行。这次保留右手，没有换手；**如果用户更想
  用左手，下一步要做左臂规划，不能直接镜像右手轨迹**。
- 旧的 180° 计划在 MuJoCo 里也能抬 81 mm，所以"能抬"不能证明姿态合理；
  必须同时看手的旋转角和行程。

**顺带发现的验证 bug（比翻手更危险）**
`tools/moveit_plan.py` 原来用 `combined[-1]`（最后一点）计算 max excursion，
新计划因此被低报成 **1.315 rad**；正确口径是对**每个 waypoint** 与当前姿态取
最大值，实际是 **1.712 rad**（右腕 roll，第 155 点）。真实执行器
`trajectory.py` 一直是对每个点检查，所以它仍会拒绝——但规划脚本的
`validation.max_excursion_rad` 会误导人以为离 0.6 护栏更近。已修正，并与
`trajectory.py` 对齐。旧的 I-11 数字 2.016 rad 是旧计划按同一 bug 口径报出的；
这次没有重算旧计划。

**现在的防线**
- `ik.rotation_from_axes` 的 doc 写明 `xdir` 符号会翻转 `+y`，侧抓右手用
  `xdir=(0,0,-1)`；`mujoco_bottle.grasp_pose` 有同样的注释。
- `moveit_plan.py` 输出 `hand_rotation_from_rest_deg`，并把 excursion 按全轨迹
  统计。
- 静态 `mujoco_bottle.py --grasp` 在修正后的姿态会把瓶子打飞（-1360 mm）——它从
  目标点直接合手，本来就不可靠（I-9/I-10）；完整 approach+close 才是有效检查。

**尚未解决**
1.712 rad 仍超过 0.6 的 `max_excursion`；真机前要决定分段还是确认放行。
真机右手仍闭着，`current_pose.json` 仍是 21:02 的保存值。**没有做过真机动作。**

---

## I-13｜瓶子换了位置：相机测量 → 重算 IK → 无界面 MoveIt → MuJoCo

**日期** 2026-12-15 13:50–14:00（机器人开机；teleimager 未运行；真机手臂没有动作）

**用户需求**
"今天瓶子的位置和以前的不一样了。你有办法去解决瓶子位置不一样了，如何快速地去抓取吗"

**结论**
可以不重标定整条轨迹。抓取高度（h=0.10）、接近方向和手的姿态都保持不变，
每次只重测瓶心，然后重新算 q_pre/q_g 并规划。今天实际走了一遍：

- 2026-12-15 13:55 用头部 D435i 测：瓶心从 `(0.3426, -0.0166)` 变到约
  `(0.3895, 0.0140)`，桌面 z≈`-0.0313`，瓶高约 `0.1796 m`；测量（含相机启动、
  5 帧、平面拟合）约 **8.5 s**。
- 目标重算：`[0.38271, -0.03175, 0.06851]`；手从当前位到抓取姿态的旋转
  **50.1°**（仍用 `xdir=(0,0,-1)`，没有翻 180°）。
- 无界面 MoveIt（`rviz:=false`）规划：OMPL 133 点 + Cartesian 30 点，轨迹 162 点、
  16.0 s，终点误差 0.0049 rad；**规划命令墙钟约 6.6 s**（不含 MoveIt 栈启动）。
- MuJoCo 回放：规划阶段最大桌面接触 0.1 mm（`thumb_2`）；合手/抬升阶段没有桌面
  接触；合手抬 8 cm 后瓶子升高 **76.1 mm**、倾斜 19.8°，最大穿透 1.4 mm；
  到抓取点时手比目标低 11.2 mm，腰部被动 roll/pitch −0.012/+0.029 rad。
- **最大关节行程 1.906 rad**（右腕 roll，全轨迹最大值），仍会被真实执行器的
  `max_excursion=0.6` 拒绝；真机没有动。

**踩坑**
- **透明 PET 瓶的深度半径不可信**：自由圆拟合直径今天只有 55 mm（实际 66.4 mm），
  中心也随拟合方式差 5–10 mm。用已知半径的圆柱拟合和橙色瓶盖交叉确认后取
  `(0.3895, 0.0140)`；中心不确定度约 ±5 mm。不能把自由拟合半径写回场景。
- **无界面规划不能用 `/monitored_planning_scene`**：这个 topic 由 RViz 的
  planning-scene monitor 发布，`rviz:=false` 时等不到。`tools/moveit_plan.py`
  改成查询 `/get_planning_scene` 服务后，headless 规划可用了；这也是规划墙钟
  降到 6.6 s 的原因之一。
- **低行程 IK 分支不等于能规划**：`--low-motion` 选中的分支目标最大关节差
  1.064 rad，但 OMPL 找到的中间轨迹在插值点撞桌（`table`–`right_hand_index_1`），
  规划服务返回 `-2`。默认仍用能通过规划的分支（1.906 rad）。
- 5 帧测量里瓶盖/瓶身中心会漂 1–2 mm；今天取已知半径拟合和瓶盖中心的折中。
  最准的是橙色瓶盖（不透明）；透明瓶身只用来确认高度和桌面。

**快速化路线**
当前“测量 + 规划”现场约 15 s 出仿真轨迹（不含 MoveIt 栈启动）。下一步可以固定
桌面上方的安全 staging 位姿，把从 rest 到 staging 的 OMPL 段预计算/缓存；瓶子
移动后只做 10–20 cm 的笛卡尔移动。该优化尚未实现，不能把“快”说成已经做到。

**尚未解决**
1.906 rad 仍超过 0.6 的护栏；真机右手仍闭着；瓶心仍有 ±5 mm 视觉误差；实际
抓取前还要先张手、再按单关节 0.1 rad 的顺序验证。**没有做过真机动作。**

---

## I-14｜arm_sdk 交接/释放后左臂漂移，闭合左手压到左髋

**日期** 2026-12-15 20:04–20:05（真机已开机；机器人站立）

**经过**

- 20:04 做右臂 `approach_closed_1` 分段测试（`gravity_ff:=true`，
  `auto_release_after:=20.0`，右手保持闭合）：去程 32 点/3.10 s、回程
  32 点/3.10 s，两次 action 都是 `error_code=0`。回程验证读到的起点偏差为
  33.1 mrad（节点日志；runner 打印 34.1 mrad），低于 50 mrad。
- 这条轨迹只有右臂 7 个关节，**没有给左臂发过任何目标**。但测试结束、停止
  真机栈后，左臂姿态发生变化：左肩 roll `0.1986 → 0.0911 rad`（-0.1075），
  左肘 `0.9897 → 1.033 rad`（+0.0433）。
- 20:05 用离线 MoveIt 对当前完整姿态做 `/check_state_validity`：
  `valid=false`，左闭合手与左髋发生碰撞：
  `left_hand_index_0_link × left_hip_roll_link` 深 **8.2 mm**，另有
  index_1/middle_1/thumb_1 与左髋 0.2–5.5 mm 的接触。

**结论**

- 不是右臂轨迹本身扫到左髋；右臂轨迹不含左臂关节。现有证据指向 arm_sdk
  交接/释放时，左臂由内置控制器接回后到了另一个目标姿态。原因尚未完全确认。
- 20:04 之前（19:55 姿态）左臂是有效的；20:04 测试后当前姿态本身已无效。
- **19:56 的 `moveit_plan_staged.json` 不能再用**：它基于 19:55 姿态，而当前
  `current_pose.json`（20:05）已不同，且当前状态在 MoveIt 中碰撞。必须先处理
  左臂，再刷新姿态/重规划。`run_staged_plan` 只回放已存轨迹、不做 MoveIt
  碰撞检查，不能拿它绕过这个结论。

**当前状态**

机器人仍站立，`ai_sport` 开着；真机栈和离线栈都已停止，`/arm_sdk` 发布者为 0。
没有继续做任何动作。

**尚未解决**

需要先安全地把左臂移出左髋（或由用户确认如何处理），再刷新夹具、重规划并
重新验证。左臂的恢复动作也必须先给用户看目标/数字并等确认。

**已恢复（2026-12-15 20:23）**

- 用户确认后，执行 `tools/fixtures/left_recovery_plan.json`：31 点/3.0 s 的
  左臂平滑恢复，目标左肩 roll 0.22 rad（较 19:55 安全姿态多外展 0.021 rad）；
  只动左臂，右臂/腰/双手保持。`run_staged_plan --recovery` 在动作前确认：当前
  状态按设计无效、终点有效、起点偏差为 0、最大行程 0.132 rad、峰值
  0.066 rad/s；动作返回 `error_code=0`。
- 停栈释放后左臂稳定。当前左臂
  `[0.2899, 0.1979, -0.0163, 0.9896, 0.1319, 0.0466, -0.0068]`；MoveIt 当前
  状态 `valid=true`、0 contact；本地手–髋间隙 **+18.1 mm**（右臂 +17.9 mm）。
  `current_pose.json` / `current_hands.json` 已刷新为 20:25。
- 20:26 重新生成 15 cm 分段计划 `tools/fixtures/moveit_plan_staged.json`，
  带完整 43 关节 `start_state`；`./scripts/ai_preflight.sh` 返回 0，无阻塞。
- 新增 `run_staged_plan --recovery` 受限模式：只允许单段手臂恢复，要求当前
  状态无效、终点状态有效，仍走 `run_g1_moveit.sh` 的单实例栈和用户确认。

---

## I-15｜执行期安全监视器在首条反馈处崩溃，单个接近段在无监控下执行

**日期** 2026-12-16 14:52–14:54（机器人站立；用户确认只跑 `approach_closed_1`）

**现象**

- 用户确认后，`run_staged_plan --through approach_closed_1` 通过了场景门禁
  （`--scene-max-age-s 3600` 覆盖了默认 180 s 年龄门，因为用户确认桌面/瓶子
  未动；14:51 新测量与计划 scene 的瓶心差 0.7 mm、桌面差 1.5 mm），并通过了
  执行前的 live RGB-D 检查（桌面 1.4 mm / 0.20°，瓶心 0.5 mm）。
- 动作已发出、motion guard 已创建并打印 `motion guard active`，随后客户端在
  第一条 action feedback 上崩溃：

  ```
  TypeError: 'JointTrajectoryPoint' object is not iterable
  ```

- 客户端进程退出，**没有发出 cancel**；trajectory 服务端继续执行了已接受的
  3.20 s 轨迹，20 s 后自动释放。释放前 live joint state 读到的右臂位置
  `[-0.0749, -0.6176, -0.1451, 0.6273, 0.2223, 0.0075, -0.1639]` 接近计划
  终点 `[-0.0855, -0.6477, -0.1663, 0.6131, 0.2253, 0.0029, -0.1670]`
  （最大关节差约 0.03 rad）。动作期间没有运行中的 watcher/guard。
- 自动释放/停栈后刷新姿态：右臂回到接近原 rest 的位置
  `[0.2942, -0.2093, 0.0296, 0.9822, -0.1060, 0.0335, -0.0193]`。停栈后
  live D435i 再次确认桌面 0.91 mm / 0.17°、瓶心 0.72 mm 仍在计划 scene 内；
  离线 MoveIt 对当前状态 `/check_state_validity` 为 `valid=true`、0 contact；
  `ai_preflight.sh` 退出 0，手–髋间隙 >+23 mm。**没有发现碰撞或物体位移。**

**根因**

1. ROS 2 的 `control_msgs/action/FollowJointTrajectory` feedback 中
   `desired` / `actual` / `error` 是 `trajectory_msgs/JointTrajectoryPoint`
   消息，误差值在 `.positions` 里，不是顶层 float 数组。`_feedback_errors()`
   按数组调用 `list(getattr(feedback, "error", []) or [])`，抛出 `TypeError`。
2. 外层只捕获了 `ValueError`，异常从执行循环逃出；action client 进程退出时，
   服务端不会因为客户端消失而取消已经接受的 goal。此前没有 finally 兜底
   cancel，所以这一个段在无监控下继续执行。
3. 另一个运行事实：**arm_sdk 释放/停栈时，手臂会回到内部控制器/rest 位置**。
   只执行一段然后释放的“逐段重规划”流程不能累积到 pre-grasp；要完成抓取，
   必须让 arm_sdk 保持 engaged 跨多段，或在保持状态下逐段重规划。

**修复**

- `_feedback_errors()` 同时支持 `JointTrajectoryPoint.positions` 和裸 list，
  并用 `desired.positions - actual.positions` 兜底；用真实消息形状补了单测。
- 执行循环对 feedback 解析异常采取 fail-safe：任何异常都转为 guard fault、
  取消当前 action，而不是让进程退出。
- 外层 `finally` 若仍有 active goal，会再发一次 cancel 并短暂 spin，然后
  销毁节点。该 finally 在下次真机动作中仍需再验证（尚未真机复测）。
- 全仓测试 `327 passed`，`g1_moveit` 已重新构建。

**尚未解决 / 教训**

- 新安全层的真实动作验证失败：这次不能算“带监控通过”；下一步必须先复测
  一个已确认的动作，确认 feedback 解析、guard fault、cancel 真的工作。
- “执行一段 → 停栈 → 释放 → 重规划”在当前控制器下无法保持进度。后续必须
  设计保持 arm_sdk engaged 的跨段流程（含实时姿态/场景重算），不能假设释放
  后手臂停在段终点。
- 因为场景年龄门用 3600 s 覆盖了默认 180 s，后续不能把这次当成“场景门禁
  已经验证通过”的先例；真正执行前仍需新鲜测量与更新。

## I-16｜真机 live 抓取首次执行：左臂复位成功，右臂接近 2/6 后被抬高桌 guard 拦住（未抓到）

**经过（2026-12-16 20:23–20:28）**

- 用户确认后先关闭 `g1_arm_example`、启动真机栈、确认 `/arm_sdk` 只有一个
  `g1_trajectory`，右肘 0.1 rad 自检两次 action 均 `error_code=0`。
- 启动阶段先后暴露并修复三个问题（均在动作前被拦住）：
  1. `ServiceSwitch("g1_arm_example", False)` 返回成功但紧接着的 `ServiceList`
     仍显示旧值，脚本误判关闭失败；`tools/robot_services.py` 现在轮询 8 s。
  2. live 相机 HTTP 请求阻塞约 2 s 后，手部 `/joint_states` 尚未被本节点处理，
     `ensure_state_valid` 报手状态 stale 1.97 s；现在校验前先等新鲜状态。
  3. `/joint_states` 同时有身体 29、双手 14 和机器人自带 29 关节发布者；
     `execute_plan` 用最后一条消息会缺 `right_elbow_joint`。现在按关节名合并
    并等目标关节齐全；`run_live_grasp` 也过滤非本 URDF 名称。
- 左臂在 arm_sdk 交接后闭合手压左髋（preflight -17.6 mm，I-14 同类）。用户确认
  后，在同一真机栈会话里按当前实测姿态生成
  `tools/fixtures/left_recovery_plan_current.json`（目标左肩 roll 0.22 rad，
  最大 0.119 rad，31 点/3.0 s，只动左臂），`run_staged_plan --recovery`
  返回 `error_code=0`。
- 保持同一个真机栈立即运行 `run_live_grasp`：右手闭手执行接近 checkpoint 1 和
  2（各 3.2 s，action 均 `error_code=0`，MotionGuard 正常）。到 checkpoint 3
  规划前，MoveIt 当前状态检查发现 `right_hand_index_0_link` 与 20 mm 抬高长桌
  guard 侵入 1.5 mm，立即停止；没有张手、下探或合手，瓶子未接触/未抓。
- 该 guard 在实测桌面上方 20 mm，1.5 mm 侵入对应真实桌面间隙约 18.5 mm；
  live 场景桌面差 0.3 mm/0.47°，所以不是实际碰桌。停止原因是我们把**规划
  余量**当成实际状态的硬碰撞门槛：kp=60 的跟踪残差（约 45 mrad）足以让实际
  状态落入 20 mm guard 1.5 mm，但仍远高于硬规则要求的 5 mm。
- 停栈后刷新姿态：左闭合手–髋 +14.3 mm（左臂复位保持），`/arm_sdk` 无发布者，
  视频恢复，相机服务停止。20:06 计划的 `start_state` 与当前右腕 roll 差
  0.717 rad，场景测量也临近 30 min 确认窗，旧计划不能继续使用。

**待决策/未解决**

- 需要确认如何拆分“规划余量（20 mm guard）”与“实际状态安全门槛（至少 5 mm）”，
  或在检测到这种状态时先做右臂小幅撤回/重新规划后再继续；不能在未确认前直接
  放宽安全检查继续。
- 左臂根因（arm_sdk 交接时左臂无重力前馈）仍未修；本次靠用户确认的复位恢复，
  以后可能复发。

## I-17｜双臂回开机初值后的身体复查与左臂重力前馈接入

**经过（2026-12-16 20:45–20:58）**

- 按用户确认，先用左臂平滑回位计划（31 点/2.0 s）移动左臂，再用小幅度 MoveIt
  整组规划分别把左臂、右臂补到开机初值。两次动作 `error_code=0`。期间真机栈的
  120 s auto-release 触发，内置控制器把两臂带回休息位；随后又在栈停止前做了
  0.55 s 的小幅修正并立即 `stop`。最终与 20:06 开机初值最大差：左臂 0.036 rad、
  右臂 0.0197 rad；左手–髋 +5.9 mm、右手–髋 +15.2 mm，均无碰撞。
- 用户反馈回位动作可能导致“整个身体有点偏移”。复查：`mode_machine=5`，
  IMU roll/pitch/yaw 约 -0.394/+2.49/-1.295°，陀螺仪接近 0；腿部相对开机最大
  0.0146 rad（右髋 pitch），腰部 pitch 差 0.0133 rad；头部相机桌面外参相对
  20:06 仅 0.69 mm、法向 0.24°。**没有发现持续失稳或身体相对桌面的偏移**；
  机器人没有全局定位，无法量化整机在地面上的绝对平移。相机在手臂移动期间
  报过瓶心偏 27.5 mm、瓶高 0.271 m（正常约 0.181 m），原因未确认（遮挡或瓶子
  被碰动），因此旧场景不能继续用。
- 左臂重力前馈接入：`gravity.py` 的默认关节改为 `BOTH_ARMS`（左 15–21、右
  22–28），`trajectory.py` 的 `DEFAULT_GRAVITY_JOINTS` 改为 15–28，三个 launch
  描述从“right arm”改为“both arms”；不改 kp/kd，力矩限幅仍为 50%（左臂在
  开机姿态的模型肩 roll 力矩约 1.78 N·m、肘约 -0.93 N·m）。测试 **341 passed**，
  `g1_moveit` 已重建。**尚未真机验证**；下次带 `gravity_ff:=true` 启动真机栈
  时才会生效。
- 当前真机栈、离线栈和相机服务均停，`/arm_sdk` 无发布者，`g1_arm_example`
  关闭，视频恢复。20:06 计划仍因 `start_state` 过期不可用。

**未解决**

- 瓶子相机读数的 27.5 mm / 0.271 m 异常尚未查清；下次抓取前必须重新确认瓶子
  是否还在原位并重测场景。
- 左臂重力前馈只通过单元测试；需要一次低速真机验证后才能视为真机可用。

## I-18｜左臂重力前馈真机测试通过

**2026-12-16 21:00 左右**

- 以 `./scripts/run_g1_moveit.sh start rviz:=false gravity_ff:=true
  auto_release_after:=60.0` 启动真机栈；`/arm_sdk` 恰好一个 `g1_trajectory`，
  日志确认 `gravity feed-forward enabled on joints [15..28] at scale 1.0`
  （左臂 15–21、右臂 22–28）。
- 单关节左肩 roll 慢速测试（`execute_plan --group left_arm`, velocity scale 0.1）：
  起点 `0.16973` → 目标 `0.26973` rad，轨迹 13 点/1.13 s；保持 2 s 后实测
  `0.26642` rad，静态误差仅 `+0.00331` rad（0.19°）。回程到 `0.1698` rad
  （12 点/1.03 s），最终 `0.17231` rad，误差 `+0.00258` rad。去程/回程
  action 均 `error_code=0`，峰值 0.15 rad/s。
- 停栈后刷新：左肩 roll `0.1723` rad（仍比 20:06 开机实测 `0.2057` 低
  约 0.033 rad，这是停栈后的静止位差异），左手–髋 +7.0 mm、右手–髋
  +11.1 mm；MoveIt 栈停、`/arm_sdk` 0、视频恢复、`g1_arm_example` 关闭。
- 测试后只读复查：腿部/腰部相对 20:06 最大约 0.0194 rad，IMU roll/pitch
  约 -0.35/+2.62°，陀螺仪接近零；未再发现踏空或持续失稳。没有再做其他
  手臂动作，也没有用没确认过的力/增益参数。

**结论**

- 左臂重力前馈已在真机上验证到小位移静态保持；此前“未真机验证”的状态
  关闭。它仍只在前馈开启（`gravity_ff:=true`）并处于 `/arm_sdk` 接管时
  生效；停栈后由内置控制器接管。
- 地面绝对位移仍无法用机载定位量化。

## I-19｜live guard 判定修正：实时 5 mm floor 与 20→10→5 mm 规划阶梯

**背景**

I-16 的执行在接近 checkpoint 2 后用 18.5 mm 的实际桌面余量被 20 mm 抬高 guard
判为“当前状态无效”。20 mm 是给离线/规划用的保守余量，不应成为实际状态的
硬碰撞门槛。

**修正（2026-12-16 21:07，尚未用新计划做真机复测）**

- `runtime_guard.table_guard_candidates(plan, live, fallback)` 返回降序的规划
  guard 候选：计划 guard → 配置 fallback（默认 10 mm）→ live floor（默认 5 mm），
  永不把 fallback 压到 live floor 以下。
- `run_live_grasp` 的实时状态检查改为按实测桌面 + `--live-table-margin`
  （默认 5 mm，不能低于 5 mm）应用场景；`ensure_state_valid` 每次都先切回
  live guard。规划前 `prepare_planning_guard` 用 `/check_state_validity` 逐一
  选择最高可用候选：当前状态能在 20 mm 下通过就用 20 mm，否则用 10 mm 或 5 mm。
- 每个规划段仍带 MotionGuard/LiveSceneWatcher，`start_state` 仍是实测 43 关节；
  kp/kd、速度、行程和自检规则未放宽。`run_staged_plan` 的旧静态回放不在本次
  修改范围内，仍不能拿来绕过预先规划要求。
- 全仓测试 **343 passed**，`g1_moveit` 已重建。当前相机瓶心偏 27.5 mm、瓶高
  读数异常，所以尚未用新的测量/计划做真机复测。

## I-20｜新瓶位 live 抓取：接近 5/5 完成，下探规划 96.3% 安全中止

**2026-12-16 21:22 左右**

- 新瓶位重新测量为 `(0.34883, -0.00944)`（相对 20:06 旧位约 28.4 mm；
  两次新测量差 1.2 mm），`plan` 选 15 cm pre-grasp，接近 5 段 / 15.09 s，
  下探 2 段 / 4.16 s，所有段 ≤0.450 rad、峰值 0.150 rad/s。右手先合到闭合
  休息位（最大误差 0.053 rad），由人确认后才执行。
- 真机执行：`/arm_sdk` 唯一发布者 `g1_trajectory`，右肘 0.1 rad 自检去程/
  回程均 `error_code=0`。live runner 依次到达 **5/5 个接近 checkpoint**
  （每个 checkpoint 前实时测量：桌面差 0.1–1.8 mm/0.08–1.10°，瓶心
  1.2–6.4 mm）；每次当前状态在 20 mm 规划 guard 下都有效，所以实际选用的
  规划 guard 一直是 20 mm。到达 pre-grasp 时还剩 37.2 mrad，右手随后打开成功。
- 下探前：`descent pre-plan` 实时桌面 0.6 mm/0.87°、瓶心偏移 5.8 mm；当前
  状态在 20 mm guard 下 valid=True。调用 `compute_cartesian_path (descent)`
  返回 **fraction=0.963**，live runner 立刻中止。未合手、未接触瓶子。
- 停栈后的只读状态（21:22:56，保持到 21:23）：右臂停在 pre-grasp 附近、
  右手张开，左手仍在闭合休息位；右臂 `q=[-1.0619,-0.7830,0.9588,-0.1970,
  1.9208,0.3753,-1.2615]`。右手离髋 **+350.4 mm**，左手离髋 **+9.6 mm**；
  MoveIt 当前状态无碰撞，preflight 唯一 blocker 是计划 `start_state` 相对
  当前右腕 roll 差 2.060 rad。真机栈停、`/arm_sdk` 0、相机服务停、视频恢复。
- 21:19 计划和 `grasp_preview.json` 已不能继续执行；需要重新闭合右手、
  按当前右臂姿态重新测量和规划。**没有继续发送任何未确认的手臂/手爪命令。**

**可能原因（未定论）**

- 下探失败不是实时状态碰撞（状态 valid），而是完整 Cartesian 路径在 20 mm
  虚拟 guard 下只到 96.3%；当前 guard 回退逻辑只在“当前状态落入 guard”时
  降级，不会在“规划失败”时重试 10/5 mm。
- 下探时实测瓶心相对计划偏移 5.8 mm，而 live runner 按设计不重算 target；
  pre-grasp 跟踪残差 37.2 mrad 也可能叠加。两者需分开验证，不能只凭现象
  认定原因。

**工具变更**

- `tools/moveit_plan_staged.py` 新增（默认开启）`--accept-descent-nullspace`：
  若下探终点换了 7-DoF 零空间，但终点 FK 仍在抓取姿态容差内，就把实际
  终点写回 `q_g` 并重解 `q_lift`；可用 `--no-accept-descent-nullspace` 保留
  旧的严格关节等价检查。本次 15 cm 计划终点偏差 0.0067 rad，没有走这个
  回退。

## I-21｜右臂回起始点：慢速计划未完成，安全停止后落回起始点附近

**2026-12-16 21:39 左右**

- 用户要求把右臂从 pre-grasp 回到初始点，并强调动作必须缓慢。右臂当前值
  `[-1.0835,-0.7901,0.9701,-0.1996,1.9216,0.3780,-1.2616]`，起始目标为这次
  抓取前的右臂值 `[0.28225,-0.18717,0.03169,0.98274,-0.13951,0.02480,-0.00152]`，
  右手应回到 CLOSED。
- 先慢速合手（0.25 rad/s，误差 0.045 rad）。用户把桌子移开；移桌后 live scene
  服务仍测不到瓶体（`not enough body points`），因为右臂/右手本身遮挡了
  相机。曾尝试慢速打开手让相机可见，但仍无有效瓶体点；最终回到闭手。
- 为完成“回位”这一恢复动作，新增并构建了显式的
  `run_staged_plan --skip-live-scene-recovery`：仅接受带有
  `scene_occluded_return=true` 的计划，跳过 live RGB-D 场景检查，但仍检查
  MoveIt 当前状态、起始姿态、每段行程/速度上限和 MotionGuard；不用于抓取。
- 回位计划 `tools/fixtures/right_home_plan_current.json`：沿已验证的接近路径
  反向，时间放大 3.0 倍，7 段，总 46.07 s，规划峰值约 0.05 rad/s，计划带
  `scene_occluded_return=true`。dry-run 通过，当前状态 valid=True。
- 真机执行第一段 `right_home_1` 时，MotionGuard 以
  `tracking error 2.049 rad at right_wrist_roll_joint` 对 0.30 s 超限触发
  安全停止。随后按流程停栈。慢速 46 s 路径**没有完整执行**。
- 停栈后的实际状态（21:39）：右臂
  `[0.29394,-0.20914,0.05912,0.98896,-0.13697,0.04008,0.01944]`，与 21:19
  起始目标最大差 **0.02743 rad**（约等于 20:06 开机休息位）；右手已闭合。
  左手–髋 **+20.6 mm**、右手–髋 **+15.0 mm**，无碰撞；真机栈停、`/arm_sdk` 0、
  相机服务停、视频恢复、`g1_arm_example` 关闭。
- 未能把“慢速轨迹完成”与“落回起始点”分开验证：手臂最终位置是停止后
  回到的，不代表 46 s 慢路径走完。下一步若要再动，需要先查清第一段的
  2.049 rad 跟踪误差原因，不能把它当成已通过的慢速回位。

**测试**

- 更新 `test_gravity.py`：左臂重力矩测试改用固定的 20:06 左臂起始姿态，
  不再从移动中的 plan fixture 读取左臂；全仓 **343 passed**。
- 新增恢复开关没有独立的自动化测试；本次通过 dry-run 和一次真机执行
  （被 MotionGuard 中止）验证了其行为路径。

## I-22｜手臂回位的 2.049 rad 偏差：权重交接跟随实测 + 取消时释放

**2026-12-17 检查（机器人已重启，昨晚 /tmp 日志被清）**

- 回位计划第一段的右腕 roll 只要求从 `1.9216` 到 `1.6272` rad
  （**0.294 rad**）；MotionGuard 报的实际跟踪误差是 **2.049 rad**。
  手臂最终停在开机休息位附近（右腕 roll 约 `-0.106`），与起点差约 2.03 rad。
  这个量级与“手臂被带回休息位”一致，不是第一段轨迹本身。
- 代码显示根因在 `/arm_sdk` 权重交接：
  - 真机栈启动后，在没有第一个动作目标前不发送 arm_sdk 帧；第一目标到来才
    开始 weight ramp。
  - 交接期间原实现每个 tick 把 `_desired/_target` 设成**当时的实测值**
    （`trajectory.py` 原 `ENGAGING` 分支）。如果内置控制器/重力把手带离起始
    姿态，arm_sdk 目标会跟着漂移，而不是固定住起点。权重到 1 后轨迹时钟才
    启动，此时手臂已经离 pre-grasp 约 2 rad，触发 MotionGuard。
  - 另外，安全停止取消 goal 时原回调调用 `request_release()`，把权重降回 0；
    此时内置控制器接管，手臂回休息位会进一步掩盖/加重问题。
- 这不是 MotionGuard 阈值错误。0.20 rad / 0.30 s 是保护；放宽它会让大偏差
  继续运动。

**2026-12-17 代码修改（尚未真机复测）**

- `trajectory.py`：交接时为所有 arm/waist 关节固定一个 `_engage_hold` 目标
  （在轨迹里出现的关节用 trajectory 的 t=0 位置，其余用提交时的测量值）；
  ENGAGING 期间只保持该固定目标，不再跟随 measured。
- 新增 `ArmSdkCommander.request_hold()`：保持控制、把 weight 提到 1、把目标
  固定在当前 measured，并设置 `manual_hold`。取消/安全停止时改用它，不再
  `request_release()`；`manual_hold` 期间自动释放被禁用。新动作提交会清除
  manual hold；显式 release/shutdown 仍会释放。
- `g1_grasp_session.py`：`execute` 失败时默认不再自动停栈，而是保留真机栈
  以保持当前姿态，并打印检查/手动停止提示；默认 `--auto-release-after=0`
  （避免失败后 30 s 自动放臂），可用 `--stop-stack-on-failure` 恢复旧行为、
  或显式设置 `--auto-release-after`。
- 单测新增交接漂移、固定保持、取消保持、重置 manual hold 等；全仓
  **348 passed**，`g1_moveit` 已重建。
- 操作约束：`run_staged_plan` 自身在安全停止后不会停栈；若操作者随后执行
  `run_g1_moveit.sh stop`，仍会执行显式释放，手臂可能离开保持姿态。安全停止后
  应先检查并做受控回位，不要直接停栈。

---

## I-23｜固定交接保持仍不足：非休息位 fresh `/arm_sdk` 交接时内置控制器把手臂拉向 rest

**2026-12-17 13:55 真机测试（机器人刚重启；用户已确认方案）**

- 目的：验证 I-22 的“交接固定目标 + 取消保持”能否支持从非休息位
  重新起栈后的首个动作。`g1_arm_example` 临时关闭（`ai_sport` 保持开），
  真机栈以 `gravity_ff:=true`、`auto_release_after=0` 启动。
- 前置自检：右肘 `0.10 rad` 往返成功，两次 action 均为 `error_code=0`。
  随后慢速右肘移到 **0.69365 rad**（-0.30 rad，离线手–髋间隙仍约
  +23.5 mm），停栈后刷新姿态确认手臂保持在非休息位；`/arm_sdk` 发布者 0。
- 重新启动真机栈（`/arm_sdk` 唯一发布者 `g1_trajectory`），计划首段是
  **2 s 原地保持**，目标右肘 0.69365 rad；dry-run 显示 start_dev 0.0 mrad、
  当前状态有效。执行时：
  - `SAFETY STOP (tracking): tracking error 0.250 rad at right_elbow_joint
    exceeds 0.200 rad for 0.30 s`
  - 手臂实际从 **0.69365 rad 移到 0.93354 rad**，即 ramp 初段仍向 rest
    （0.98375 rad）移动了约 0.24 rad；第二条 7.5 s 慢速回位没有执行。
  - 新的取消保持生效：轨迹节点日志
    `goal canceled by client; holding current pose (manual hold)`；栈没有停，
    手臂在 0.93354 rad 稳定保持（2 s 后复查），没有释放回休息位；
    `/arm_sdk` 仍然只有 `g1_trajectory` 一个发布者，`auto_release_after=0`。
- 结论：
  - I-22 固定的 `_engage_hold` 目标是对的，但**慢速 weight ramp 本身不够**：
    ramp 初段内置控制器仍占主要权重，且它的目标姿态是 rest；即使
    arm_sdk 目标固定在 0.69365，手臂也被拉到 0.93354，触发 0.20 rad 跟踪
    保护。I-23 说明 I-22 的根因判断需要补充：不只是在 ramp 时跟随 measured，
    而是**从非休息位做 fresh 交接时内置控制器会把臂拉向 rest**。
  - 新的取消保持和“安全停止后不停栈”有效；停栈/释放后回落的风险在本次
    失败路径没有发生。
  - 不能放宽 0.20 rad / 0.30 s。下一步只能在两者间选择：
    - **硬门禁**：禁止在非休息位从 weight=0 开始 fresh 交接（必须保持同一
      engaged 栈，或先回 rest）；这是确定性安全方案。
    - **立即接管试验**：测试从 weight=0 直接置 1（或极快 ramp）并保持当前
      姿态；若可行才允许非休息位 fresh 交接，但必须重新做真机确认。
- 当前状态（13:55 之后）：真机栈仍在运行并 hold，`/arm_sdk` 一个发布者
  `g1_trajectory`，右臂约 0.93354 rad，`g1_arm_example` 关闭，视频开，
  相机服务停；没有停栈、没有恢复内部手臂服务。测试计划/日志：
  `tools/fixtures/handover_test_plan.json`、
  `tools/fixtures/handover_test_2026-12-17_{stack,dry,exec}.log`。

**2026-12-17 14:05 已加硬门禁（尚未真机验证）**

- 节点在 fresh weight<1 的交接目标进入 `ArmSdkCommander` 之前，检查
  `arm_sdk` 全部关节（腰 + 左右臂）与内置 rest 姿态的偏差；任一关节超过
  `handover_rest_tolerance`（默认 **0.10 rad**）就拒绝该目标：
  - 不产生 weight ramp，不发送轨迹帧；
  - action 返回 `INVALID_GOAL`，topic 路径记录 REJECTED（两者共用 `_guard`）；
  - 同一已 engaged（weight=1）的栈后续目标不受影响，回位/重试仍可继续。
- rest 参考值为 2026-12-17 重启后的实测位姿（`DEFAULT_HANDOVER_REST_Q`）；
  `handover_rest_tolerance` 已暴露到节点参数和三个 launch 文件。
  原 0.30 rad 非休息位测试会被拒绝；原 2.049 rad 场景同理。
- 新增单测覆盖 rest 接受、手臂/腰偏离拒绝、容差边界等；全仓
  **352 passed**，`g1_moveit` 已重建。
- 真机侧：旧进程仍运行并 hold 在 0.93354 rad（加载的是门禁前的代码），
  没有停栈或重启来验证新门禁；`g1_arm_example` 仍关闭。
- 操作结论：以后只能从 rest 启动 fresh `/arm_sdk`；非休息位回位必须在
  同一个 engaged 栈中完成。

**2026-12-17 14:11 硬门禁真机拒绝路径验证通过（测试容差 0.02 rad）**

- 当前旧栈停掉后右臂仍为 0.93356 rad（相对 rest 约 0.050 rad）。
- 用新代码启动真机栈，`handover_rest_tolerance:=0.02`（默认 0.10），确认
  `/arm_sdk` 唯一发布者为 `g1_trajectory`。发送右肘 +0.05 rad 小目标：
  - 节点在进入 commander/发任何 `/arm_sdk` 帧前拒绝，日志：
    `REJECTED goal: refusing fresh /arm_sdk handover: measured
    right_elbow_joint=+0.934 rad is 0.050 rad from the built-in rest pose
    +0.984 rad (tolerance 0.020 rad).`
  - action 返回 `error_code=-1`；右臂前后都是 **0.93354 rad**，无 weight ramp，
    无重量/轨迹帧。
  - 测试后已停栈、恢复 `g1_arm_example`（开）、视频开，`/arm_sdk` 回到内置
    发布者；右臂仍约 0.93354 rad。
- 这次只验证了**拒绝路径**，且用 0.02 测试容差；默认 0.10 的动态拒绝/接受
  路径尚未真机复测（0.29 rad 起点已由单测和离线检查确认会被拒）。
- 证据：`tools/fixtures/guard_test_2026-12-17_goal.log`、
  `tools/fixtures/guard_test_2026-12-17_stack.log`。

**2026-12-17 14:16 默认 0.10 容差的接受路径通过**

- 当前右肘 0.93354 rad（距 rest 约 0.050 rad），用默认
  `handover_rest_tolerance=0.10` 启新栈，关闭 `g1_arm_example`。
- 发送右肘 +0.05 rad 慢速回位目标（0.9335 → 0.9835）：节点允许交接，
  action `error_code=0`；右肘最终约 **0.97374 rad**（距 rest 约 0.010 rad，
  在 0.05 rad settle 容差内）。这说明默认容差不会误拒接近 rest 的交接。
- 随后已停栈、恢复 `g1_arm_example`（开）、视频开，`/arm_sdk` 回到内置
  发布者；右臂约 0.97374 rad。默认 0.10 的**拒绝**路径尚未真机复测。
- 证据：`tools/fixtures/default_accept_test_2026-12-17_goal.log`、
  `tools/fixtures/default_accept_test_2026-12-17_stack.log`。

**2026-12-17 14:20 默认 0.10 拒绝路径通过；0.20 容差受控恢复**

- 用默认栈在 engaged 状态下把右肘移到 **0.8280 rad**（距 rest
  0.15575 rad），停栈后仍保持该姿态。
- 以默认 `handover_rest_tolerance=0.10` 重启，发送右肘 +0.05 rad 小目标：
  节点在发任何帧前拒绝，action `error_code=-1`；右肘保持 0.82794 rad；
  节点日志：
  `refusing fresh /arm_sdk handover: measured right_elbow_joint=+0.828 rad
  is 0.156 rad from the built-in rest pose +0.984 rad (tolerance 0.100 rad)`。
- 为恢复：停栈，以测试容差 0.20 重启，慢速目标 +0.156 rad（0.8279 →
  0.9839）；action `error_code=0`，右臂最终约 0.9758 rad，默认容差偏差 None。
  测试栈已停、`g1_arm_example` 已恢复。
- 证据：`tools/fixtures/default_reject_test_2026-12-17_setup.log`、
  `..._goal.log`、`..._recovery.log`、`..._recovery_stack.log` 和
  `..._rejected_node.log`（从 `~/.ros/log` 取回的默认拒绝节点日志）。

**2026-12-17 14:24 同一 engaged 栈内完整慢速回位通过**

- 默认 0.10 容差启栈（起始右肘 0.9759 rad，距 rest 0.008 rad），全程不
  停栈、不重新起栈，按 `same_stack_return_plan.json` 执行：
  1. `down_to_test_pose`：右肘 0.9758 → **0.69365 rad**，3.0 s，峰值
     0.141 rad/s；
  2. `hold_2s`：在 0.69365 原地保持 2 s（上次 fresh 失败的首个保持点）；
  3. `slow_home`：7.5 s 慢速回 **0.98375 rad**，峰值 0.058 rad/s。
- 三段 action 均为 `error_code=0`；MotionGuard 全程无停止，跟踪峰值最大
  **0.025 rad**（限值 0.18 rad），速度峰值 0.356 rad/s，力矩峰值
  3.56 N·m；2 s 保持的跟踪峰值仅 0.013 rad。
- 测试后停栈（右臂最终约 0.9811 rad），恢复 `g1_arm_example`；`/arm_sdk`
  回到内置发布者。证据：`tools/fixtures/same_stack_return_plan.json`、
  `tools/fixtures/same_stack_return_2026-12-17_{dry,exec,stack}.log`。

## I-24｜真实抓取执行在第一个臂段前因 live scene 服务重复请求超时中止

**2026-12-18 20:03（亚洲/东京）**

- 先在同一 engaged 栈内完成一次 4 关节慢速恢复：左/右肩 roll 和左/右腕
  roll 回到 handover rest。恢复 action `error_code=0`；最大 rest 偏差
  0.04969 rad；手–髋间隙从负值恢复到左 +15.1 mm / 右 +20.2 mm；之后停栈、
  恢复 `g1_arm_example`，重新 preflight 已无手–髋 BLOCKER。
- 随后重新测量场景并生成 20 cm pre-grasp 抓取计划：
  approach 7 段 / 18.94 s，descent 2 段 / 4.98 s，MuJoCo 回放瓶子上抬
  75.0 mm、最大穿透约 0.8 mm。用户确认后运行
  `./scripts/g1_grasp_session.sh execute --yes`。
- 执行进入：
  - 关闭 `g1_arm_example`，启动唯一 `g1_trajectory` 的 `/arm_sdk` 栈；
  - 右肘 0.1 rad 自检去程/回程均 `error_code=0`；
  - `run_live_grasp` 的启动检查成功（当前状态 valid、table 0.9 mm、
    瓶心 7.1 mm）；
  - 但到 `approach checkpoint 1/7 pre-plan` 时失败：
    `live scene service unreachable: timed out`。**没有执行任何抓取臂段，
    也没有张手/合手。**
- 现场复现：重启 live scene 服务后连续请求 `/scene`：
  - 第 1 次约 **1.9 s** 成功；
  - 第 2 次在 **5 s** 客户端超时后报 `timed out`，进程持续约 **99% CPU**；
  - `measure_scene.py` 与工作区 hash 完全一致，机器人侧
    `live_scene_server.py` 是缺少 protocol handshake 的旧版。
- 后续定位（20:12，已确认不是永久卡死）：
  - 直接 RealSense pipeline 连续 6 次抓帧全部成功，每次约 0.07 s；
  - 进程内同一 `CameraService` 连续 `snapshot`：
    - 1.95 s、**9.37 s**、1.49 s、1.46 s、1.45 s；
    - 分段计时显示慢的全部是 `measure_scene._plane()` 的 1500 次 RANSAC：
      正常约 1.4 s，慢时约 **8.6 s**；输入点云都约 12.7 万点；
  - 用 **20 s** 客户端超时连续请求 5 次 `/scene`，5/5 全部成功：
    1.91 s、**9.86 s**、1.79 s、1.77 s、1.75 s；
  - 结论：不是相机服务永久卡死，而是场景计算偶发达约 9 秒，超过 live
    runner / watcher 当前默认的 **5 s** 超时。之前的 99% CPU 是进程在
    执行慢 RANSAC，并非死锁。`live_scene_server.py` 的 legacy 握手缺失
    也不是本次超时的根因。
- 失败路径的安全行为符合预期：新的 `MotionSession` 报告
  `phase=holding, attached=true, stack_running=true, actions=[]`；外层
  `grasp_session` 没有停栈或释放非 rest 姿态。检查确认姿态仍在 rest 附近
  （最大 rest 偏差 0.05124 rad，手–髋 +5.2 / +13.5 mm，`/arm_sdk` 唯一
  `g1_trajectory`），之后才停栈、恢复 `g1_arm_example`、恢复视频并刷新夹具。
- 当前机器人状态：真机栈停、`g1_arm_example` 开、`video_hub_pc4` 开、
  机器人侧 live scene 服务停；夹具已刷新，计划仍带完整 start_state
  （与当前姿态约 24 mrad 偏差，在 50 mrad 起点容差内）。没有执行抓取动作。
- 根因进一步定位（20:25）：
  - 关闭相机 pipeline 后，对同一缓存帧连续调用 `measure`：
    1.55 s、**9.46 s**、1.25 s、1.24 s、1.24 s、1.24 s；确认不是相机线程；
  - 禁用 GC 后第二次仍为 9.53 s；`time.process_time()` 显示第一次
    1.49 s 墙钟 / **10.95 s CPU**，第二次 9.42 s 墙钟 / **75.08 s CPU**；
  - 启动时强制 `OPENBLAS_NUM_THREADS=1` 等单线程 BLAS 后，旧代码连续 6 次
    1.76–2.01 s，CPU 与墙钟基本一致，9 秒尖峰消失；
  - 下采样 `_plane` + 单线程 BLAS 后连续 8 次测量稳定在 **0.63–0.89 s**；
  - 旧服务进程仅在启动时加单线程环境，连续 5 次 `/scene`（客户端 5 s 超时）
    全部成功，耗时 1.96–2.25 s。
  - 根因是 NumPy/OpenBLAS 对大量小矩阵运算的线程过度并行/自旋，不只是
    RANSAC 输入点数；单纯下采样不能消除 9 秒尖峰。
- 本地修复（**尚未部署到机器人**）：
  - `measure_scene._plane()` 对候选搜索点云做确定性均匀下采样（≤30000 点），
    保持 1500 次迭代、全量 inlier 计数和 `_refine_plane()` 全量点云 refine；
    同一真实帧新旧平面最大偏差 0.0565° / 0.485 mm，瓶心最大 0.219 mm；
  - `live_scene_server.py` 和 `measure_scene.py` 在导入 NumPy 前强制
    OPENBLAS/OMP/MKL/NUMEXPR/VECLIB 单线程；
  - 全仓 **439 passed**，新的服务包构建/校验通过；机器人上仍运行旧版服务。
  - 下一次执行前必须先部署并验证连续 `/scene`；不能直接重放本次执行。
    另观察到一个从开机起运行的
  `gst-launch` 视频流引用当前不存在的 `/dev/video0`，未擅自停止；直接
  RealSense 测试已证明它不是本次慢 RANSAC 的根因。证据：
  `log/g1_agent/grasp_execute_2026-12-18.log`、
  `log/runs/20261218T110310Z-grasp_execute-188304-981185/`、
  `log/g1_agent/grasp_prepare_2026-12-18.log`。

- **2026-12-18 20:36 部署完成与部署后复测（用户已确认部署）**：
  - 服务包 `log/g1_agent/robot_service_bundle_2026-12-18.tar.gz`
    （sha256 `963f9bb0e623c6e0e1c96b43489cd4074c38df3a64718c93bd3584d0f7c25178`，
    protocol 2）经控制 PC 局域网只读 HTTP 服务传到机器人
    `/home/unitree/deploy_2026-12-18/`，机器人侧 sha256、manifest 校验通过；
    备份旧文件为 `live_scene_server.py.bak.20261218`（旧 sha256
    `6a5c2e6b…`）和 `measure_scene.py.bak.20261218`（旧 sha256 `4324a147…`），
    再原子替换两个文件。安装后：
    - `live_scene_server.py` sha256
      `eda8d422f7c2a7c59c88004d54195eb56bbd14b28c6dd2d1913c92a62a549abf`；
    - `measure_scene.py` sha256
      `48b2c1133fb507108977bc418784a3210e508976bdf7424d03a9cd7eae7da583`；
    - 两者均与工作区和 manifest 一致；`/health` 返回
      `protocol_version=2`、`service_version=2`、code hashes 校验通过。
  - 服务用 `/usr/bin/python3 /home/unitree/live_scene_server.py --host
    192.168.123.164 --port 8765 --known-radius 0.0332` 启动。启动到端口可连接
    约 9 s（`ThreadingHTTPServer.server_bind` 的 `getfqdn()` 解析慢），
    不是测量变慢；启动后 `/health` 0.006 s 返回。
  - 5 s 客户端超时下连续 6 次 `/scene?frames=2`（当前腰部角
    `[0.002745, -0.002496, -0.016426]`）：**6/6 成功，0.784–1.050 s，
    均值 0.854 s**，无 5 秒尖峰；随后 `LiveSceneWatcher` 同条件
    （`frames=2`，带 `hint`，5 s 超时）连续 5 次 **0.801–0.824 s**，
    对当前计划的校验全部通过：瓶心差 6.4–8.5 mm（限 20 mm）、桌面偏移差
    0.95–3.14 mm（限 10 mm）、法向差 0.09–0.36°（限 2°）。运行时
    `/arm_sdk`、运动控制、`g1_arm_example` 均未参与。
  - 现场 `frames=2` 的瓶高读数约 0.270 m、`axis_source=body_known_radius`；
    用同一帧分别跑旧备份和当前 `measure_scene.py` 对比：高度差 0.028 mm、
    瓶心差 0.03 mm、法向差 0.02°，**旧代码同样复现**，不是本次修改引入。
    保存的深度图显示原因是桌面远边和瓶盖边缘的 depth flying pixels 落进
    瓶 xy 邻域；`prepare` 使用的 5 帧中位数正常（高度 0.180–0.181 m，
    `orange_cap`），live guard 不比较高度（`merged_scene` 也保留计划高度），
    因此不影响本次执行门禁。
  - 随后运行 `./scripts/g1_grasp_session.sh prepare --sim-verify` 成功
    （相机服务运行中、`video_hub_pc4` off、真机栈未运行）：
    - 场景 measured_at `2026-12-18T20:35:27+09:00`，瓶心
      `(0.389088, 0.017997)`（与 19:59 场景差约 1.0 mm），桌面 z
      `-0.02805 m`；
    - 20 cm pre-grasp；approach **220 点 / 7 段 / 21.87 s**（最大段 0.450 rad），
      descent **51 点 / 2 段 / 4.96 s**；
    - MuJoCo 长桌回放：瓶子上抬 **74.8 mm**、倾斜 23.2°，最大穿透约 0.8 mm；
    - plan artifact `500588621ec1228b7258c95d5c42f7bd79c842cadcd97f028af56ac2b1774bba`，
      preview `c70f0322d5898cbba7e071ce7fab87082eccff84793093f7ea62ee53ecc8ba80`；
      `PREPARE_READY`。`prepare` 没有发送任何手臂/手爪命令。
  - 当前状态：机器人侧 live scene 服务运行中、`video_hub_pc4` 为 off、
    `g1_arm_example` 为 on、`ai_sport` 为 on、真机栈未运行；`/arm_sdk` 仍为
    内置发布者，preflight 因此报 BLOCKED（`execute` 会先关闭
    `g1_arm_example`）；夹具与当前姿态偏差约 0.1 mrad，plan start_state
    偏差 0.1 mrad；手–髋间隙左 +5.1 mm / 右 +13.5 mm；**尚未执行抓取，
    等待用户明确确认**。
  - 证据：`log/g1_agent/deploy_2026-12-18/`（内含
    `DEPLOYMENT.md`、`scene_verify_2026-12-18.{json,log}`、
    `diagnose_2026-12-18.json`、`scene_2026-12-18_2033.jpg`、
    `overlay_2026-12-18_2033.jpg`、`live_guard_sim_2026-12-18.log`）、
  `log/g1_agent/grasp_prepare_2026-12-18_after_deploy.log`、
  `tools/fixtures/grasp_preview.json`。全仓测试 **439 passed**。

---

## I-25｜抓取重试在启动真机栈前因服务切换等待过短中止；电池 30%

**2026-12-18 20:39–20:41（亚洲/东京）**

- 背景：I-24 的相机修复部署后，`prepare --sim-verify` 于 20:36 生成新计划；
  用户确认执行 `./scripts/g1_grasp_session.sh execute --yes`。
- 执行记录 `log/runs/20261218T113902Z-grasp_execute-199272-c1a93d/events.jsonl`：
  - 20:39:02 `execute_authorized`；
  - 20:39:12 `execute_failed`：`command failed (exit 1):
    .../robot_services.py switch g1_arm_example off`，脚本报
    `g1_arm_example did not reach the requested state`；
  - 20:39:14 `run_finished status=failed`。
- 原因：`ServiceSwitch("g1_arm_example", False)` 返回 0，但 supervisor 刷新
  `ServiceList` 较慢；`robot_services.py` 只轮询 8 s，超时退出；随后约 15 s
  内状态变为 off。相同现象在 2026-12-17 `A_nosim_execute.log` 也出现过，
  当时直接重试成功（因为服务已 off）。
- 安全影响：失败发生在启动真机栈之前，**未启动 `run_g1_moveit.sh`，未产生
  `/arm_sdk` 目标，没有手臂/手爪动作**。失败收尾停止相机服务、恢复
  `video_hub_pc4`。实测当前 `g1_arm_example=1 (off)`、`/arm_sdk` 发布者 0、
  `ai_sport=0 (on)`、真机栈停；当前关节相对 prepare 姿态最大差 0.00009 rad
  （右/左臂最大 0.00002 rad），无碰撞/漂移。
- 修复（本地）：`tools/robot_services.py` 服务状态轮询从 8 s 改到 30 s，
  覆盖 supervisor 的刷新延迟；下次真机切换时验证。当前 `g1_arm_example`
  已经是 off、`/arm_sdk` 0；若直接重试 `execute`，会跳过该切换步骤。
- 电池检查（20:39–20:41）：`/lf/bmsstate`：SoC 31→30%，bmsvoltage
  46.01–46.14 V，current -2.29～-2.37 A（约 105–109 W 放电），13 串电芯
  3.540–3.556 V（Δ≤8 mV），温度 25–30°C，SoH 94%，循环 14；
  `/lf/battery_alarm` `alarm_status=0`。健康正常、无告警，但电量偏低；
  空闲放电约 2.3 A，臂动作/重试时余量更小。建议换满电电池后再重试；
  换电重启后需重新测量/规划并再次确认。
- 当前（20:41）：真机栈停，`g1_arm_example` off，`/arm_sdk` 0 发布者，
  `ai_sport` on，`video_hub_pc4` on，机器人侧相机服务停；等待用户决定
  是否换电池。证据：`log/g1_agent/grasp_execute_2026-12-18_after_deploy.log`、
  `log/runs/20261218T113902Z-grasp_execute-199272-c1a93d/`、
  `log/g1_agent/bmsstate_2026-12-18.txt`、
  `log/g1_agent/current_pose_2026-12-18_after_failed_switch.json`。

- **2026-12-18 20:43 用户决定换电池**：机器人将关机换电；重启后旧场景/计划
  作废，按 [docs/fast-grasp.md](fast-grasp.md) 的“换电池 / 机器人移位后的最快
  流程”重新 `prepare` 并再次确认；不重复相机性能诊断。当前无正在进行的
  真机动作。

---

## I-26｜右臂在 checkpoint 2 长时间保持后过温/保护掉落；栈已停止

**2026-12-18 20:57–21:13（亚洲/东京）**

- 换电后相机服务、`g1_arm_example` 切换、右肘 0.1 rad 自检均成功；接近
  checkpoint 1→2 执行成功（cp2 分 3 段，均 `error_code=0`）。checkpoint 3
  因固定中间目标与实时 200 mm 桌面 guard 碰撞而无法规划：执行臂段后腰部
  相对计划起始漂移 7.7 mrad，右手中指进入 guard 约 20–33 mm；真实 20 mm
  guard 和物理桌面余量仍安全。
- 20:57–21:10 右臂一直保持在 checkpoint 2 做规划诊断（约 13 分钟）。期间尝试
  `--direct-approach`（跳过固定中间 checkpoint，从 cp2 直接规划到 q_pre）：
  第一次 MoveIt 返回 `-2`（路径在 index 60 与 table 接触），第二次启动检查
  发现当前姿态 invalid；两次都 `actions=0`，没有发送臂/手命令。
  `--direct-approach` 是新增 opt-in 参数（默认关闭），单测 **442 passed**。
- 用户观察到“手臂停下来了”。实测 `/lowstate`：右臂 j22–j28 **全部 mode=0**
  （被禁用），右肩 roll j23 温度 **73–75°C**、`motorstate=512`，右臂其余电机
  41–62°C；左臂和腰仍 mode=1、接近 rest。右臂落到
  `[0.147,-0.097,0.285,1.044,0.331,0.487,-0.307]`；MoveIt 模型与右髋有
  1–7 mm 自碰撞。此前 `/arm_sdk` 仍在发 checkpoint 2 目标（kp=60），但右臂
  不跟随。
- 判断：没有新的命令/目标导致这次运动；最可能是右臂在非休息位长时间保持、
  肩 roll 持续高负载后触发过温/电机保护，控制器把右臂电机置为 mode=0，手臂
  被动落到髋侧。若用户手动按过停止需另行确认；但只有右臂 7 个电机 mode=0、
  左臂/腰仍 mode=1，更像单臂保护而不是整机急停。
- 立即处置：21:12:47 用 `./scripts/run_g1_moveit.sh stop` 停止真机栈，
  `/arm_sdk` 变为 0 发布者，避免继续向已禁用的右臂发送失效目标；没有再发
  任何手臂/手爪命令。随后停止相机服务并恢复 `video_hub_pc4`。当前
  `ai_sport` on、`g1_arm_example` off、真机栈停、视频开；右臂仍 mode=0，
  左臂/腰接近 rest。
- 后续要求：先正常关机让右臂冷却，再开机检查 `/lowstate` 右臂电机 mode/温度
  和 MoveIt 当前状态；在右臂 mode 恢复、温度正常前不要使能
  `g1_arm_example`、不要重启真机栈、不要复用本轮场景/计划。之后需要重新
  `prepare`，并修复固定 checkpoint 对腰部漂移/guard 边缘敏感的问题，再进行
  下一次抓取尝试。
- 教训：非 rest 姿态只能短时间保持；规划/诊断超过约 1 分钟应先受控回
  handover rest，并监控 `/lowstate` 温度与 mode。证据：
  `log/g1_agent/grasp_resume_2026-12-18.log`、
  `grasp_resume_direct_2026-12-18.log`、
  `grasp_resume_direct_retry_2026-12-18.log`、`lowstate_now.txt`、
  `lowstate_after_stack_stop.txt`、`arm_sdk_now.txt`、
  `pose_after_drop_cleanup.json`、
  `log/runs/20261218T115247Z-grasp_execute-204018-4c1e0b/`。
- **21:16 后续（保护解除后自行重新使能并升起）**：用户观察到“手臂又升上去了”。
  只读检查：`/arm_sdk` 0 发布者、栈停、`g1_arm_example` off、无 `g1_moveit`
  控制进程；但右臂 j22–j28 已从 mode=0 回到 **mode=1**，位置为
  `[-0.219,-0.984,0.190,0.637,0.352,0.471,-0.283]`，接近最后命令的
  checkpoint 2；j23 温度读数 **(77,111)°C**、`motorstate=0`。没有新命令，
  判断是保护解除后低层重新使能并朝最后收到的 `/arm_sdk` 目标移动。已要求
  用户立即关机/急停并远离；21:18 机器人 SSH/DDS 均不可达，应为已关机。
  **教训：停栈并不等于机器人会忘记最后的非 rest 目标；在电机被禁用/过温时，
  停栈后仍可能在保护解除后自动重新使能并移动。** 任务失败后的固定收尾必须
  是先回 handover rest（若手臂健康），若手臂已 mode=0/过温则停栈后直接关机
  冷却，不能留在非 rest 目标上等待。重新开机后必须先只读检查右臂
  mode/温度/姿态和 MoveIt 状态，确认正常前不要使能 `g1_arm_example` 或启栈。
  证据：`log/g1_agent/lowstate_now2.txt`、`pose_up_t1.json`。

## I-27｜固定 checkpoint + 200 mm 接近 guard 的边缘敏感性；温度/保持 watchdog 与失败自动回 rest（离线修复，未真机复测）

**2026-12-18 21:30–21:55（亚洲/东京）；机器人 21:18 起关机，全程离线**

- **背景**：I-26 中 checkpoint 3 规划失败的直接触发是腰部在 cp2 后漂移
  7.7 mrad；但根因不是单个 checkpoint 记错，而是 **200 mm 抬高桌 guard 把
  整条接近路径压到了可行域边缘**。用 20:51 的 plan/scene 在离线 MoveIt
  （domain 77）复现：各 checkpoint 能容忍的最大 table guard 为 cp3
  **196.9–200.4 mm**（唯一贴边）、cp4 213.9–220.9 mm、cp5 244.9–251.4 mm、
  `q_pre` 259.6–265.4 mm；cp1/cp2 >299 mm。200 mm guard 下从 cp2 到
  cp3/`q_pre` 的 OMPL 规划随随机性反复返回 `-2`（200 attempts 也可能失败），
  而 180/150 mm 下稳定成功。固定 checkpoint 来自旧路径的段端点，任何小漂移
  都可能让它变成非法目标；继续把它当硬目标必然让整个任务失败。
- **修复 1：接近重规划改为 guard 阶梯 + 自适应目标**（`live_grasp.py`、
  `runtime_guard.py`）：每个接近段依次尝试计划自带的 200 mm → 180 mm →
  150 mm guard；每个 guard 下先当前 checkpoint、再 `q_pre`；目标必须先过
  `/check_state_validity`，否则跳过；规划失败也换下一个目标/guard。任一成功
  即执行，全部失败才返回错误（随后自动回 rest）。`approach_guard_candidates`
  把 **150 mm 写死为下限**；实时 5 mm table floor、10 mm 连续 clearance、
  20/10/5 mm 下探 guard 和瓶子碰撞体都不变；`q_pre` 仍是 20 cm pre-grasp。
  `--direct-approach` 保留（现在也走同一 guard 阶梯）。
- **修复 2：臂健康 watchdog**（新增 `src/g1_moveit/arm_health.py`）：
  `run_live_grasp` 直接订阅 `/lowstate`，实时检查双臂 15–28 电机：
  `mode!=1`、`motorstate!=0` 或温度（两传感器取大）≥65°C **立即 fault**；
  55°C 警告。右臂非 rest 时：无进展 60 s 或绝对 180 s fault（`record_progress`
  仅在动作成功后重置无进展计时）；低状态超时 1 s fault。规划/服务调用带
  hold deadline，不会在非 rest 位阻塞等待超过限制。离线注入真实 I-26
  `lowstate_now.txt`：7 个右臂 mode=0、j23 motorstate=512、75°C 全部命中；
  `lowstate_now2.txt`（mode=1）命中 j22 74°C、j23 111°C 与 j24 60°C 警告。
- **修复 3：失败自动回 handover rest**（`tools/failure_recovery.py`、
  `grasp_session.execute`）：`execute` 启动栈前先跑只读
  `tools/arm_health.py`；任何臂不健康/无 `/lowstate` **或右臂不在
  handover rest（>0.10 rad）** 直接拒绝，不切换 `g1_arm_example`、不启栈
  （I-23 的非 rest fresh 交接风险）。运行失败后自动调用
  `./scripts/recover_after_failure.sh`：
  - 健康且右臂已 rest → 直接停栈；
  - 健康且非 rest → 同一 engaged 栈 `return_right_arm.sh`，以实测姿态
    偏差 ≤0.10 rad 判定成功，**确认 rest 后才停栈**；
  - 任一臂 mode≠1/motorstate≠0/≥65°C/无 `/lowstate` → **不发回位命令**，
    `run_g1_moveit.sh stop` 后明确输出 **POWER OFF NOW**；
  - 回位失败且仍非 rest → 保持 engaged 栈并输出 `left_engaged`，不盲目停栈。
  `--no-auto-return` 才回到旧的“失败保留栈”行为；`--recovery-timeout`
  默认 270 s（覆盖 failure_recovery 约 251 s 的最坏内部预算）。
  `return_right_arm.sh`/`run_g1_moveit.sh stop` 超时时会按进程组
  SIGTERM→SIGKILL，避免只杀 shell 后 `plan_return.py`/`run_staged_plan`
  继续运行。
  手工可用 `./scripts/recover_after_failure.sh [--dry-run]`；
  `./scripts/arm_health.sh` 只读查看双臂状态。
- **修复 4：`ai_preflight` 增加臂健康**：报告双臂 max 温度、mode、
  motorstate、rest 偏差；无栈时若右臂非 rest 或任一臂 mode=0/过温/
  motorstate≠0/无 `/lowstate` 则报 BLOCKER，防止 I-26 状态直接启栈。
- **离线验证**：
  - MoveIt 复现：`log/g1_agent/repro_cp3_2026-12-18.log`、
    `repro_margins_2026-12-18.log`、`repro_guard_plan_2026-12-18.log`；
  - 真实 `_plan_approach_segment`（现网代码 + 离线 MoveIt）从 cp2 出发：
    无漂移→180 mm guard 选 `q_pre`；roll+7.7 mrad→200 mm 目标无效、180 mm
    选 cp3；pitch+7.7 mrad→200 mm 跳过 cp3 选 `q_pre`；yaw+7.7 mrad→
    当前状态 200 mm 无效、180 mm 选 cp3；证据
    `log/g1_agent/validate_adaptive_approach_2026-12-18.log`；
  - 单元测试：`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q`
    → **573 passed**；`g1_moveit` 已重建；`ai_preflight`/`arm_health`/
    `failure_recovery` 在机器人离线时均按预期只读退出（无动作、无启栈）。
- **尚未真机复测**：以上全部是离线代码/单测/离线 MoveIt 结果。重新开机后
  必须先只读检查臂 mode/温度/姿态和 MoveIt 有效性，再重新 `prepare`；旧
  20:51 计划/场景已作废。恢复抓取前仍需给用户看数字并得到确认。
- **残留风险**：`failure_recovery` 的自动回位依赖 `return_right_arm.sh`
  在 20 mm guard 下规划成功；若当前状态本身已进入碰撞或回位路径不可行，
  会按设计保持 engaged 栈并交给操作者，不会自动停栈释放。`arm_health`
  依赖 `/lowstate` 流；无数据按不健康处理（停止栈 + 断电），不会盲发命令。
  这些新路径都还没有真机验证过。

---

## I-28｜I-27 首次真机复测：接近 guard 回退与门禁生效；下探 91.4% 失败，自动回位被 live scene 400 挡住，右肩 pitch 升到 86°C

**2026-12-19 10:04–10:38（亚洲/东京）；机器人一度过温，由用户关机重启**

- **背景**：I-27 的修复首次上真机。10:04 开机后只读检查：双臂健康、温度
  30–39°C，但右腕 roll 偏离 handover rest **104.4 mrad**
  （`right_wrist_roll_joint` -0.2105 vs -0.1062），正好被新的启动门禁
  （>0.10 rad）挡住。经用户确认，临时用 `handover_rest_tolerance:=0.12`
  启栈，只动 j26 **+0.1044 rad** 慢速回位（13 点/1.15 s，峰值 0.15 rad/s，
  `error_code=0`），到位后 rest 偏差 11.2 mrad；随后停栈并恢复
  `g1_arm_example`。证据：`log/g1_agent/wrist_recovery_2026-12-19.log`。
- **prepare**：10:17:32 重新测量，瓶心 (0.37721, 0.00310)，桌面 z@瓶心
  -0.03372 m；20 cm pre-grasp；闭手接近 6 段/15.77 s，开手下探 2 段/5.17 s；
  MuJoCo 抬升 75.1 mm；plan artifact `447cbe7f9f694bee…`。用户确认后
  10:19:34 运行 `execute --yes`。
- **生效的修复**：
  - 启动前臂健康 + rest 门禁通过（healthy，右臂 11.2 mrad）；只切
    `g1_arm_example` off，确认 `/arm_sdk` 0 发布者；真机栈唯一发布者为
    `g1_trajectory`；右肘 ±0.1 rad 去/回自检均 `error_code=0`。
  - 接近 guard 回退在真机生效：200 mm 下 checkpoint 2 被跳过
    （`right_hand_index_0_link x table (0.2 mm)`），改为直接到 `q_pre`；
    `q_pre` 过程中当前状态在 200 mm 下无效
    （`right_hand_middle_0_link x table 26.3 mm`、
    `right_hand_palm_link x table 0.1 mm`）时切到 180 mm guard；最终到达
    `q_pre`（剩余 37.7 mrad），右手张开成功。共 8 个动作（7 个 arm +
    1 个 hand）全部 `error_code=0`，无 MotionGuard 停止；motion guard 峰值
    tracking 0.058 rad、峰值速度 0.423 rad/s、max|tau| 9.50 N·m。
- **失败 1：下探 Cartesian 只到 91.4%**：10:21:09 `compute_cartesian_path
  (descent)` 只跟随 91.43%（33 点；下探按配置用 10 mm preferred guard，
  当前状态在 5 mm live floor 上有效），触发 `LiveGraspError: ...
  only 91.4% (collision?)`；没有执行下探/合手，也没有接触瓶子。接近期间
  live scene 有漂移：桌面法向差 0.24°→1.75°，瓶心 dxy 8.2→16.3 mm（手臂
  进入视野后）；到 `q_pre` 时 waist 漂移 30.7 mrad、`q_pre` 剩余 37.7 mrad。
  初步判断与 live RGB-D 被手臂遮挡/漂移、实际 `q_pre` 与计划起点不同或
  下探终点零空间有关，尚待离线复现。
- **失败 2：自动回位被 live scene 400 挡住**：10:21:10 failure_recovery
  读到右臂健康但非 rest（2.069 rad），启动 `return_right_arm.sh`；4.6 s 后
  退出 1，stderr 为 `live scene unavailable: ... HTTP Error 400: Bad
  Request`。同一时间机器人 `/home/unitree/live_scene_server.log` 出现
  `measure_scene.py:374 RuntimeWarning: Mean of empty slice`；判断是
  `q_pre` 处手臂挡住 D435i，场景测量为空导致 400。`return_right_arm.sh`
  仍强依赖 live scene，没有“被遮挡时改用计划/缓存场景”的回退，所以自动
  回位失败。
- **过温与断电**：右肩 pitch `j22` 在接近阶段从 37°C 升到 55°C（warn）→
  60°C（hand open 前）；failure_recovery 10:21:11 读到 63°C，回位失败后
  10:21:16 读到 **68°C**（sensors 41/68）≥ stop 65°C；恢复逻辑按设计停止
  栈并输出 `POWER OFF NOW`。**栈停后手臂仍使能保持 `q_pre`**：10:21:28
  j22 74°C，10:22:26 **86°C**（sensors 48/86），直到用户关机；用户重启后
  （约 10:34）j22 降至 41°C。过温初判为接近段实际耗时约 51 s（7 次
  `q_pre` 重规划 + 执行，每次规划约 4–5 s 时手臂保持在高负载位）叠加
  `q_pre` 处高肩 pitch 负载；不是 I-26 那种 13 分钟静止保持。55°C warn
  已报但未中止，65°C stop 在任务失败后才触发。**停栈不等于断电**：只要
  电机仍使能保持非 rest 位，就会继续升温。
- **结果**：没有完成下探/合手，没有抓住瓶子；右手在 `q_pre` 张开。栈已停、
  `/arm_sdk` 0、`g1_arm_example` off、相机服务停、视频恢复。用户重启后
  （10:37 只读）：双臂健康、mode=1、motorstate=0；左/右最高 40/44°C
  （j22 41°C）；右臂 rest 偏差 **27.3 mrad**，j26=-0.1062；`g1_arm_example`
  on、栈停、`/arm_sdk` 1 个内置发布者；双手闭手 rest。重启后没有再发任何
  手臂命令，手臂已由内置控制器回到 rest。
- **待修（本次未改代码；后续离线修复见 I-29）**：
  1. `return_right_arm.sh` / `failure_recovery` 在 live scene 被遮挡或返回
     400 时必须能回退到计划/缓存场景（或 MoveIt 当前已应用的场景）完成
     回 rest，并加模拟 400/遮挡的单测；当前自动回位在“手臂挡住相机”这一
     常见姿态下不可用。
  2. 下探 91.4% 需离线复现：记录失败前实际臂关节 `q`，比较 10/20 mm
     guard、计划 `q_pre` 与实际 `q_pre`、live 瓶心/桌面法向漂移；不得用
     关节空间绕过垂直下探。
  3. 接近过热需降低重规划/保持时间或调整预警/停止策略（例如 warn/stop
     阈值、warn 时暂停或先回位），并明确高温/高负载时停栈后仍要继续监控
     和断电。阈值改动需用户确认。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19.log`、
  `grasp_prepare_2026-12-19.log`、`wrist_recovery_2026-12-19.log`、
  `post_failure_restart_2026-12-19.log`；
  `log/runs/20261219T011936Z-grasp_execute-368923-0131c3/`
  （`events.jsonl`、`live_session.json`）；`/tmp/g1_moveit_stack.log`；
  机器人 `/home/unitree/live_scene_server.log`。

---

## I-29｜I-28 后续离线修复：遮挡回位缓存回退、下探漂移门禁/有界目标修正、接近分段复用；11:06 重测发现瓶/桌位移

**2026-12-19 10:40–11:10（亚洲/东京）；除只读测量/camera 外的真机动作均未执行**

- **背景**：I-28 后用户重启机器（10:34 左右），右臂由内置控制器回到 rest；
  随后按“先离线修复再重新 prepare”开始修复。修复前机器人只读检查：双臂
  healthy、mode=1、motorstate=0、右臂 rest 27.3 mrad、`g1_arm_example`
  on、栈停；重启后未再发过手臂命令。
- **I-28 下探 91.4% 的离线复现（`log/g1_agent/descent_repro_2026-12-19.py`
  + `.log`）**：没有保存失败前的精确关节/live 场景，用 planned q_pre +
  `waist_pitch +30.7 mrad` + `right_shoulder_pitch +37.7 mrad`（右侧开手）
  作为起始，构造与日志指标一致的 live-like 场景（桌面法向倾斜 1.76° 使
  瓶处桌面抬高，瓶心向手侧偏 16.2 mm，10 mm guard），复现出与真机完全一致
  的 **91.428571%（33 个几何点、47 TOTG 点）**；接触是
  **开手 × live 瓶碰撞体**（`right_hand_palm_link x bottle` 0.2 mm 或
  `right_hand_thumb_1_link x bottle` 0.2 mm），不是桌子、不是自碰撞；
  last valid 32/35、first failing 33/35（目标上方约 10 mm）。
  - 5/10/20 mm guard 都是 0.914286；只 tilt 或只 bottle shift 都 1.000；
    两者同时出现且方向为“瓶处桌面抬高 + 瓶向手侧移动”才截断（16/144 方向
    组合；起点在倾角约 1.0–1.25°、位移约 14 mm）。
  - 现有 live 门限（瓶心 20 mm / 桌面 2.0° / waist 80 mrad / checkpoint
    50 mrad）允许该状态通过；q_pre 残差不是碰撞原因，只把路径长度从 41 步
    缩到 35 步（plan 状态 + 同场景为 92.68%）。
  - **目标修正实验**（`descent_target_correction_2026-12-19.{py,log}`）：
    原目标 91.43%；把目标按 live−plan 瓶心 xy 平移（V1）或再加
    live 桌面高度（V2）、或按 live 场景重新求解（V3/V4）全部 **100%**、
    无端点接触（修正 16.2–21.4 mm）。结论：**target 与 live 碰撞场景必须
    一致**；但 live 漂移究竟来自真实身体/桌面位移还是手臂入镜导致的
    RGB-D 漂移尚未能区分（启动时已有约 9.5 mm 噪声，且随手臂进入视野增大）。
- **修复 1：自动回位在 live scene 遮挡/不可用时回退到缓存场景**
  （`tools/plan_return.py`、`scripts/return_right_arm.sh`）：
  - live 健康检查或 `/scene` 取得失败（包括 I-28 的 HTTP 400/遮挡）时，
    回退到 `tools/fixtures/bottle_scene.json`（`--fallback-scene`），要求
    `measured_at` 时区有效、非未来、且不超过 `--fallback-scene-max-age-s`
    （默认 1800 s）；缺失/过期/几何不可用一律 fail closed。`--require-live-scene`
    可禁止回退。
  - 回退与 live 使用同一个 20 mm 抬高桌 guard（`x_min - 8 mm`、
    `x_max >= 1.2`、`y ∈ [-1,1]`，拒绝降低 margin）和瓶子碰撞体；
    MoveIt apply/状态检查/OMPL/≤0.45 rad 分段全部保留。计划/场景记录
    `scene_source`、`live_scene_error`、`fallback_scene{path,measured_at,age_s,max_age_s}`；
    回退时 `return_right_arm.sh` 把 `fallback_scene.max_age_s` 传给
    `run_staged_plan --scene-max-age-s`（live 计划仍用默认 180 s 门禁），
    否则 218 s 的缓存场景会被 180 s 场景门禁拒绝。
  - 测试：`tools/test/test_plan_return_fallback.py` 32 项；
    `test_failure_recovery.py` + 新测试 76 passed；`src tools/test` 612 passed。
  - 局限：缓存场景不是新测量，若桌/瓶在窗口内真的移动，回位障碍可能偏旧；
    只有 20 mm over-approximated guard + 运行期 MotionGuard/起始状态检查；
    `return_right_arm.sh` 执行本身仍跳过 live RGB-D（`--skip-live-scene-recovery`）。
    未真机验证。当前 10:17 的 `bottle_scene.json` 已超过 1800 s，默认回退会
    fail closed，必须重新 `prepare` 才有新鲜缓存。
- **修复 2：下探默认 fail-closed 漂移门禁 + 可选有界 live 目标修正**
  （`src/g1_moveit/live_grasp.py`、`live_plan.py`）：
  - 默认（不修正目标）：下探前要求 live vs plan 满足更紧门限
    **瓶心 ≤12 mm、桌面倾角 ≤1.25°**（table offset 仍 10 mm），超过则
    `descent live-scene drift gate` 中止，由 failure_recovery 回 rest；
    这样 I-28 的 16.2 mm/1.76° 状态会在下探前失败而不是碰撞。
  - 可选 `--live-target-correction`（`execute` 同名参数）：下探目标按
    live−plan 瓶心 xy + live 桌面在瓶处的高度修正，保持瓶上方目标高度；
    修正上限 **20 mm xy / 30 mm z / 2°**（`live_plan.corrected_descent_target`），
    超限 fail closed；保留计划姿态，不改变安全 floor/guard。离线复现中
    对应 V2，两个场景均 100%。修正在日志/诊断中记录并写入
    `live_session.predescent.json`。
  - 诊断：`run_live_grasp` 在 `--session-report` 旁写
    `<stem>.predescent.json`（arm q、waist、plan/live 场景、live metrics、
    raw live scene、目标/修正、health）和 `<stem>.descent_failure.json`
    （fraction、partial points、last_q、target、correction）；同时打印
    `pre-descent arm q`、live `axis_source`、`approach complete` 耗时/health。
    I-28 的精确状态/方向没有保存，是本轮无法进一步确认“真实位移 vs 遮挡”
    的关键数据缺口；后续运行会保留。
- **修复 3：接近段复用同一计划的剩余 pieces，降低重规划热负载**
  （`live_grasp.approach`/`_reuse_approach_piece_ok`）：
  - I-28 接近到 q_pre 用了 7 次 OMPL 重规划（每次约 4–5 s 保持，总墙钟约
    51 s），肩 pitch 在张手前就升到 55–60°C。默认现在按同一份计划顺序执行
    剩余 ≤0.45 rad pieces：每片前刷新 live scene、重施当前 approach guard、
    重新 `/check_state_validity`、要求实测起点与 planned start 偏差
    ≤`--start-tolerance`（默认 50 mrad）；任一不通过或场景/状态无效就从
    实测重规划。`--replan-every-approach-piece` 恢复旧的逐段重规划行为。
  - 每片仍受原有 ≤0.45 rad/≤8 s、MotionGuard、LiveSceneWatcher、连续
    10 mm 桌面 clearance guard 约束。离线单测覆盖“复用成功”和“起点偏差 →
    重规划”；**未真机验证**。预期可显著减少 q_pre 重规划次数与保持时间，
    但无法量化真实降温幅度。
- **修复 4：prepare 的接近 guard 回退**
  （`tools/grasp_session.py`）：若 200 mm 下所有候选失败，再用 180 mm /
  150 mm 重试（与 live runner 的 I-27 guard 阶梯一致；5 mm floor、
  10 mm 连续 guard、20 mm 下探 guard 不变）；选中的 guard 写入计划的
  `approach_table_guard`。这解决“新瓶位下 18 cm 可 IK 但 200 mm OMPL
  偶发失败”时的准备失败。
- **11:06 重新 prepare（机器人只读/离线；未发手臂命令）**：
  - 重测发现瓶心从 10:17 的 **(0.37721, 0.00310)** 变为
    **(0.33708, 0.02408)**（**45.5 mm**），桌面边缘 x_min 从 0.332 变
    0.304、y 范围也变化约 10–20 mm；连续 3 次独立 `/scene` 测量瓶心稳定在
    (0.337,0.024)，`axis_source=orange_cap`，瓶高 180.6 mm（直立）。
    可能原因：关机后右臂从 q_pre 被动下落碰到桌子/瓶子，或桌/瓶/底座被移动；
    需要用户确认现场。**旧 10:17 计划/场景作废。**
  - 20/22/25 cm pre-grasp IK 在新瓶位下残差超限；18 cm 在 200 mm guard 下
    成功：approach 7 段/19.99 s，descent 2 段/5.25 s，MuJoCo 抬升 77.3 mm，
    plan artifact `f535ebe2942ddda3…`，scene `2026-12-19T11:06:10+09:00`；
    preview 已写入；preflight plan start_state 偏差 0.1 mrad、手–髋
    +23.9/+20.5 mm。当前机器人右臂 rest、双臂健康（最高 46/49°C）、
    `g1_arm_example` on、栈停；相机服务已停、`video_hub_pc4` 已恢复。
- **尚未真机验证 / 待决策**：
  - 修复 1–4 全部是离线代码/单测/离线 MoveIt；机器人本轮没有执行新的
    `execute`。`--live-target-correction` 与默认严格门禁是两种策略：
    前者可能让 I-28 条件下真正抓到，但依赖 live 场景准确；后者安全中止
    但若 ~16 mm/1.76° 漂移复现则抓不到。建议下一次先做有监控的真机验证，
    或先做一次只到 q_pre、带完整诊断后回的观测运行来判定漂移性质。
  - **成功后的收尾仍未解决**：`execute` 成功后会停栈，`g1_arm_example`
    off，右臂可能停在抓取姿态并继续发热（I-28 已证明停栈不等于断电）；
    需要后续设计成功后的安全回 rest/断电流程，或在人工在场时立即处理。
- **证据**：`log/g1_agent/descent_repro_2026-12-19.{py,log}`、
  `descent_target_correction_2026-12-19.{py,log}`、
  `grasp_prepare_2026-12-19_after_fix.log`、`build_2026-12-19.log`；
  `tools/test/test_plan_return_fallback.py`；
  `src/g1_moveit/test/test_live_grasp_session.py`、
  `test_live_plan.py`；`tools/fixtures/grasp_preview.json`、
  `moveit_plan_staged.json`、`bottle_scene.json`。

---

## I-30｜I-29 首次真机验证：严格 live 门禁在接近 cp2 提前中止，自动回位真机成功；live 瓶测量退化为 body fit 并随手臂入镜漂移

**2026-12-19 11:10–11:14（亚洲/东京）；用户确认“默认严格门禁做一次有监控尝试”**

- **执行前**：机器人右臂 rest 27.3 mrad、双臂 healthy（左/右最高 46/49°C）、
  电量 66%（11:09 读数，49.1 V，-2.46 A）、`g1_arm_example` on、栈停；
  重测场景为 11:06 的 18 cm 新计划（瓶心 (0.33708,0.02408)）。
  重新起 live scene 服务（protocol 2/源码哈希通过），运行
  `./scripts/g1_grasp_session.sh execute --yes`（**未带**
  `--live-target-correction`）。
- **执行过程**：启动前臂健康/rest 门禁通过；只切 `g1_arm_example` off；
  唯一真机栈启动，`/arm_sdk` 唯一发布者 `g1_trajectory`；右肘 ±0.1 rad
  去/回自检两次 `error_code=0`。
  - 接近段：cp1/7 成功（35 点/3.32 s，0.438 rad）；cp2/7 计划 38 点→2 片，
    执行第 1 片（32 点/3.10 s，0.435 rad）成功；随后在复用第 2 片前的
    live scene 刷新中，**瓶心与 plan 相差 37.7 mm > 20 mm 正常 live 门禁**，
    `run_live_grasp` 立即报错退出（`approach checkpoint 2/7 piece 2/2
    pre-plan`）。**没有进入下探、没有张手/合手、没有接触瓶子。**
  - 接近运行时日志：startup `bottle dxy=12.6 mm, axis_source=body_known_radius`；
    cp1 `11.5 mm`；cp2 pre `11.5 mm, table 1.2 mm/0.53°`；cp2 第 1 片后
    **37.7 mm**。**三次都没有检测到 orange_cap**（与 11:06 prepare 时
    `axis_source=orange_cap` 不同）；手臂进入视野后 body fit 明显被污染。
    这与 I-29 中“live 漂移可能是遮挡误差而非真实位移”的判断一致，
    也说明在修好 live 瓶测量前不应启用目标修正。
  - 失败恢复：failure_recovery 读到右臂 healthy、非 rest（0.8358 rad at
    right_elbow_joint），调用 `return_right_arm.sh`；**回位成功**（exit 0，
    18.85 s，live scene 可用：`scene source: live`，bottle 实测 drift 39.8 mm，
    20 mm guard；return 2 段 32 点/3.10 s + 30 点/2.82 s，均 `error_code=0`，
    MotionGuard 无停止，峰值 tracking 0.122 rad / speed 1.186 rad/s /
    |tau| 4.62 N·m）；`home_hands` 右手闭合正常（max error 8 mrad）；
    回读右臂 **rest 17.7 mrad**、healthy。随后按设计 `run_g1_moveit.sh stop`，
    `/arm_sdk` 0 发布者；相机服务停、`video_hub_pc4` 恢复 on；
    手动把 `g1_arm_example` 恢复 on（回位后正常状态）。
  - **结果**：本次没有抓取，但真机验证了：① I-29 的严格 live 门禁能在
    cp2 提前安全中止（比 I-28 的 q_pre+91.4% 失败更早、更低风险）；
    ② 接近 piece 复用的每片 live 复检确实在复用第 2 片前拦下了漂移；
    ③ **自动 `return_right_arm.sh` 在同一 engaged 栈内真机成功**（从 cp2
    0.836 rad 偏差回 rest，约 18.85 s）；④ 全程 max 温度 49°C，无过温。
    **缓存场景 fallback 和 `--live-target-correction` 本次都未被触发/验证**；
    20 mm/12 mm 等门禁也因提前中止未走到下探。
- **当前状态（11:14）**：ai_sport on、g1_arm_example on、video_hub_pc4 on、
  栈停、`/arm_sdk` 1 个内置发布者；右臂 rest 17.7 mrad、双臂 healthy、
  最高 46/49°C；当前姿态/手态已刷新；`bottle_scene.json` 仍是 11:06；
  `grasp_preview.json` 仍是 11:07 的 18 cm 计划（场景年龄会随等待增长，
  超过确认窗口需重新 prepare）。旧 10:17/11:06 的 start_state 因自检/回位
  已变化，需重新 prepare 后才能再次执行。
- **下一步**：先修 live RGB-D 瓶测量（确保 `axis_source=orange_cap` /
  屏蔽手臂像素 / 或对遮挡更稳健），再重新 prepare 并再次验证；在此之前
  不应启用 `--live-target-correction`，默认严格门禁会继续安全中止。
  成功后的非 rest 停栈/过热收尾仍未解决。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_strict.log`；
  `log/runs/20261219T021203Z-grasp_execute-388801-e3fa2b/`（`events.jsonl`、
  `live_session.json`）；`tools/fixtures/right_return_auto.json`、
  `right_return_scene.json`。

---

## I-31｜I-30 后续：live 瓶测量 frames=2 退化根因、orange-cap 锚点门禁、桌 guard 前沿补全与 MuJoCo 回放防呆；11:23 重测/重规划

**2026-12-19 11:16–11:24（亚洲/东京）；仅只读相机/离线 MoveIt/MuJoCo，未发任何手臂命令**

- **live 瓶测量根因（只读相机对比，机器人在 rest）**：
  - `frames=5`（不带/带 hint）：`axis_source=orange_cap`，瓶心
    (0.3328,-0.0036)/(0.3324,-0.0040)，cap 高 **0.181 m**，table 倾角约 4.9°。
  - `frames=2`（I-30 默认）：**`axis_source=body_known_radius`**，瓶心
    (0.3358,0.0083)/(0.3344,0.0072)，**cap 高 0.272 m**（假值），且随手臂
    入镜会进一步偏到 37.7–39.8 mm。I-30 里 orange_cap 未检出不是手臂遮挡
    主导，而是 **`run_live_grasp --scene-frames` 默认 2**（prepare 用 5）。
  - 修复：① `--scene-frames` 默认改为 **5**（接近刷新与 watcher 都用），
    与 prepare 一致；② `runtime_guard.validate_live_scene` 新增：
    plan 用 `orange_cap` 时，live 必须也是 `orange_cap`（`None` 兼容旧响应/
    单测）；body_known_radius 回退直接判“不信任”并拒绝；orange_cap 时
    cap 高度与 plan 差 >30 mm 也拒绝。用真实 `/scene` 数据回放：
    frames=2 命中新锚点拒绝；frames=5 检出 orange_cap（相对旧 11:06 plan
    仍因场景移动 27.5 mm 被瓶心门禁拒绝，符合预期）。新增 3 个单测 +
    parser 默认帧断言；全仓 **615 passed**；`g1_moveit` 已重建并匹配。
- **I-30 后场景再次变化，且瓶子在桌沿**：
  - 11:06 plan：瓶心 (0.33708,0.02408)，table x_min=0.3047，倾角 4.3°，
    z@origin -0.0560。
  - 11:16/11:19/11:23（frames=5、orange_cap）：瓶心
    **(0.3315–0.3331, -0.0032)**、table x_min **0.329–0.333**、倾角
    **4.9–5.3°**、z@origin -0.0636～-0.0649；11:19→11:23 瓶心仅 1.6 mm，
    当前测量稳定。腿部关节相对 11:06 变化（right_hip_pitch +21 mrad、
    right_ankle_pitch -26 mrad），说明姿态/底座相对桌子也变了；
    可能来自 I-30 的手臂动作/回位反作用或桌/瓶被移动，需用户确认。
  - 彩色图 `log/g1_agent/scene_diag_2026-12-19.jpg` 显示瓶子直立但
    **紧靠桌子前沿**；测得 table x_min 几乎等于瓶心 x（0.333），
    即桌沿在瓶中心处/其测量被截断。
  - 11:19 prepare 因此出现 **MuJoCo 回放假成功**：plan table guard
    `x_min=0.333`，瓶心 0.333，回放中瓶子从 guard 桌沿掉落并自由落体
    ~30 s（`bottle_rise_mm ≈ -4.29e6 mm`），准备脚本仍以 exit 0 通过。
  - 修复：① `moveit_plan_staged.py` 构造 table guard 时，`x_min` 取
    `min(测量 table.x_min, 瓶心x - 瓶半径 - 20 mm)`——瓶站在桌上，
    guard 不能短于瓶子足印；向机器人方向延长是保守（增加碰撞体）。
    本次把 x_min 从 0.329 延到 **0.278**；② `mujoco_play_staged.py`
    增加回放合理性检查：final rise 不在 [-20, 200] mm 或 tilt >45°
    则 exit 2，不再把“瓶子掉落/回放发散”当成验证通过。
  - 离线对照：把旧 plan 的 guard x_min 改 0.300 后回放即正常
    （lift 76.7 mm、tilt 23.3°、仅手指×瓶接触 ≤0.8 mm），确认负百万 mm
    就是瓶在 guard 桌沿外的悬空掉落。
- **11:23 重新 prepare（使用修复后的 frames=5 + 桌 guard + 回放检查）**：
  - 场景 `2026-12-19T11:23:20+09:00`，瓶心 **(0.33148, -0.00318)**，
    orange_cap、直立、cap 高 0.1817 m；table guard x_min **0.278**
    （覆盖瓶足印 +20 mm），approach guard 200 mm / descent 20 mm。
  - 18 cm pre-grasp；接近 **7 段 / 20.11 s**；下探 **2 段 / 5.83 s**；
    target `[0.3228, -0.0506, 0.0653]`；q_pre
    `[-1.012,-0.678,0.647,-0.341,1.972,0.606,-1.542]`。
  - MuJoCo `--long-table` 回放**正常**：无桌子接触，手指×瓶最大穿透
    0.8 mm，lift 77.0 mm、final 76.6 mm、tilt 23.1°。
  - plan artifact `1198eafb37276606…`，preview 11:24:16；preflight：
    plan start_state 偏差 0.3 mrad、手–髋 +18.4/+25.7 mm、双臂 healthy
    （左 46 / 右 49°C）、右臂 rest 17.3 mrad；唯一 BLOCKER 仍是内置
    `g1_arm_example` 占用 `/arm_sdk`（execute 会切换）。
  - 相机服务已停、`video_hub_pc4` on、栈停、`g1_arm_example` on；
    **本轮未发任何手臂/手爪命令**。
- **尚未真机验证 / 建议**：
  - frames=5 是否能在手臂入镜时仍稳定检出 orange_cap 尚未真机验证；
    新锚点门禁会在失败时安全中止（而不是用 body fit）。
  - **当前瓶子紧靠桌沿**：虽然 guard 已补到瓶足印，真实抓取时贴边瓶子
    更容易被碰落；建议先把瓶子向桌内（远离机器人）挪 ≥10 cm，并确认
    桌/机器人是否被移动过，再重新 prepare；**不要直接执行当前 11:23
    计划**。若用户确认要以当前位置试，再另做确认。
- **证据**：`log/g1_agent/live_bottle_diag_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_live_fix.log`、
  `scene_diag_2026-12-19.jpg`、`plan_guard_xmin030_test_2026-12-19.json`；
  `src/g1_moveit/runtime_guard.py`、`live_grasp.py`、
  `src/g1_moveit/test/test_runtime_guard.py`、
  `test_live_grasp_session.py`、`tools/moveit_plan_staged.py`、
  `tools/mujoco_play_staged.py`。

---

## I-32｜用户把瓶子向桌内挪 72 mm 后重新 prepare（11:27）；20 cm 计划回放正常，待确认执行

**2026-12-19 11:27–11:29（亚洲/东京）；只读相机/离线规划，未发手臂命令**

- 用户按建议把瓶子向桌内挪动。11:27 frames=5 两次测量：
  `orange_cap`、瓶心 (0.4036,-0.0074)/(0.4028,-0.0079)、cap 高 0.182 m；
  table x_min 0.324–0.327、倾角 5.1–5.3°、z@origin -0.0637～-0.0655。
  相对 11:23 的 (0.33148,-0.00318)，瓶心向内移 **72.4 mm**；瓶心已明显
  离开测得桌沿（约 80 mm）。
- **11:27:57 prepare（scene measured_at 11:27:57）**：
  - 瓶心 **(0.40380,-0.00709)**；table guard x_min **0.3237**
    （`min(table.x_min, 0.40380-0.0332-0.020=0.3506)` 取 0.3237；前沿
    在瓶前方约 80 mm，未触发足印延长但覆盖足够）；20/200 mm 桌面 guard。
  - **20 cm pre-grasp**（20/22/25 cm 中 20 cm 直接 IK 成功，未用 18 cm
    回退）；target `[0.3949,-0.0545,0.0705]`；q_pre
    `[-1.364,-0.700,0.911,0.203,1.962,0.605,-1.112]`。
  - 接近 **6 段 / 16.63 s**；下探 **2 段 / 4.82 s**；均 ≤0.45 rad/段。
  - MuJoCo 回放**正常**：无桌接触，手指×瓶接触最大 0.7 mm，lift 75.8 mm、
    final 74.1 mm、tilt 24.3°。
  - plan artifact `3d2d2d5298b10880…`；preview 11:28:39；preflight：
    plan start_state 偏差 **10.2 mrad**（right_hip_pitch；站姿随时间轻漂），
    手–髋 +20.5/+23.5 mm、右臂 rest 15.4 mrad、双臂 healthy（左 46 /
    右 50°C）；唯一 BLOCKER 仍为内置 `g1_arm_example` 占用 `/arm_sdk`。
  - 相机服务已停、`video_hub_pc4` on、栈停、`g1_arm_example` on；
    **未发任何手臂/手爪命令**。
- **电量**：11:29 读数 **55%**（48.0 V、-2.43 A、电芯 24–29°C），比
  11:09 的 66% 低；若继续真机尝试，建议先换电/充电，或至少尽快执行短尝试；
  电量低时手臂负载下电压余量更小。
- **下一步**：等用户确认后可按默认严格门禁执行（`execute --yes`）；当前
  plan 已按新瓶位/新姿态准备，但 start_state 已有 10.2 mrad 漂移、场景
  时间会随等待过期；若等待较久或机器人被碰动，需重新 `prepare`。
  frames=5 在手臂入镜时仍待真机验证；成功后非 rest 收尾/过热问题未解决。
- **证据**：`log/g1_agent/grasp_reposition_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_reposition.log`；
  `tools/fixtures/grasp_preview.json`、`bottle_scene.json`、
  `moveit_plan_staged.json`。

---

## I-33｜重定位后真机尝试在启动阶段因 `/lowstate` stale 1.22 s 中止（frames=5 阻塞导致）；修复后 11:33 重新 prepare，待确认重试

**2026-12-19 11:29–11:34（亚洲/东京）；仅自检 ±0.1 rad，未进入接近/下探，未碰瓶**

- **执行**：用户确认后 `execute --yes`（默认严格门禁，未启用
  `--live-target-correction`），计划为 11:27 的 20 cm 重定位后计划。
  - 臂健康/rest 门禁、单实例栈、右肘 ±0.1 rad 自检均成功；
    `/arm_sdk` 唯一发布者 `g1_trajectory`。
  - `run_live_grasp` 启动阶段先完成 live scene：**`orange_cap`、table
    d=0.1 mm/0.16°、bottle dxy=1.3 mm`**（证明 frames=5 修复在启动时有效），
    但在进入接近前报
    `arm health guard (startup): stale: no /lowstate for 1.22 s (limit 1 s)`
    退出；**`actions=[]`，没有发送任何接近/下探/手爪动作**。
  - failure_recovery 读到右臂已在 rest（36.4 mrad at right_shoulder_pitch），
    未发回位命令；栈停、视频恢复；手动恢复 `g1_arm_example` on。
    全程最高温度右 51°C / 左 46°C；无过温。
- **根因**：I-31 将 `--scene-frames` 默认改为 5 后，`refresh_scene` 里的
  阻塞 HTTP 抓取在本单线程节点上耗时约 1.2 s（I-30 的 frames=2 <1 s 所以
  未触发），期间 `/lowstate` 回调得不到执行；随后 `ensure_state_valid
  ("startup")` 先调用 `require_arm_health`，`ArmHealthGuard` 的 stale 故障
  **是粘性的**，于 1.22 s 处被记录并中止。不是真实 `/lowstate` 丢失，
  也不是机械/温度/场景门禁问题。
- **修复**：`live_grasp.refresh_scene` 在 5 帧 HTTP 返回并校验后调用新增
  `_refresh_arm_health_after_blocking(label)`：短暂 spin 等待新鲜
  `/lowstate`（超时 `max(2.0 s, 2×lowstate_timeout)`）后再让后续
  `require_arm_health` 检查；若 `/lowstate` 真的断了仍会超时中止；其他
  路径的粘性 stale 不变。新增单测
  `test_refresh_scene_refreshes_lowstate_after_blocking_http`；全仓
  **616 passed**，`g1_moveit` 已重建并匹配。
- **11:33 重新 prepare（修复后，只读/离线，未发手臂命令）**：
  - 场景 `2026-12-19T11:33:13+09:00`，瓶心 **(0.40290,-0.00702)**
    （orange_cap，与 11:27 差 0.9 mm，位置稳定）；table guard x_min
    0.3232；20 cm pre-grasp。
  - 接近 **6 段 / 16.64 s**；下探 **2 段 / 4.83 s**；MuJoCo 无桌接触、
    手指×瓶 ≤0.7 mm、lift 75.7 mm/final 73.8 mm/tilt 24.0°（正常）。
  - plan `eced759e3e00866a…`、preview 11:34:05；preflight：plan start_state
    偏差 **11.4 mrad**（right_hip_pitch，站姿轻漂）、手–髋 +18.9/+14.4 mm、
    右臂 rest 36.4 mrad、双臂 healthy（左 46 / 右 51°C）；唯一 BLOCKER
    仍是内置 `g1_arm_example`。
  - 当前 services 全 on、栈停、相机服务停、视频 on；
    **电量 52%**（11:34 读数，47.7 V、-2.43 A，较 11:29 的 55% 继续下降）。
- **下一步**：等待用户确认是否按新 plan 重试默认严格门禁；若等待较久/
  机器人被碰动/电量继续下降，建议先换电或重新 prepare。成功后的非 rest
  收尾/过热问题仍未解决。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_after_reposition.log`、
  `log/runs/20261219T023001Z-grasp_execute-397344-5cbf78/`、
  `log/g1_agent/grasp_prepare_2026-12-19_after_lowstate_fix.log`；
  `src/g1_moveit/live_grasp.py`、`src/g1_moveit/test/test_live_grasp_session.py`。

---

## I-34｜重定位后重试：启动/接近正常，`q_pre` 规划/保持期间右肩 roll 过热（65°C 停 → 74°C → 85°C），栈停后仍升温；用户已断电

**2026-12-19 11:35–11:39（亚洲/东京）；只在接近段执行了 4 个 arm 动作，未张手、未下探、未抓瓶**

- **执行前**：11:33 新 20 cm 计划（瓶心 (0.40290,-0.00702)，`orange_cap`）；
  右臂 rest 36.4 mrad、双臂 healthy（左 46 / 右 51°C）、电量 52%
  （47.7 V）。`execute --yes`（默认严格门禁，未启用 `--live-target-correction`）。
- **I-33 修复生效**：启动 live scene 正常：`orange_cap`、table 0.1 mm/0.16°、
  bottle dxy 0.7 mm；没有 `/lowstate` stale；臂健康/rest 门禁、单实例栈、
  右肘 ±0.1 rad 自检均通过。
- **接近段（I-29 piece 复用 / frames=5 实测）**：
  - cp1/6：2 片（3.20 s + 0.26 s）成功，`error_code=0`；cp2/6：2 片
    （3.10 s + 0.50 s）成功；共 4 个 arm 动作，MotionGuard 无停止。
  - 全程 live 瓶测量均为 **`orange_cap`**：cp1 pre 1.5 mm、cp1 后
    2.7 mm、cp2 pre 2.1 mm、cp2 后 2.1 mm、cp3 pre 3.0 mm；table
    0.1–1.5 mm / 0.08–1.48°。**帧数/锚点修复在手臂入镜时有效**。
  - 复用检查通过：cp1 第 2 片起点偏差 29.7 mrad、cp2 第 2 片 32.6 mrad；
    waist 从 2.0 mrad 漂到 9.2 mrad（仍在窗内）。
  - cp3/6 目标在 200 mm guard 下被判碰桌（`right_hand_middle_0_link x
    table 35.8 mm`、`middle_1_link 42.6 mm`），被跳过；随后直接规划
    `q_pre`（200 mm guard）：**310 点/10 片**，从 cp2 结束到 `q_pre`
    失败约 **6.8 s**（大部分是规划/保持）。
  - `q_pre` 第 1 片开始前，arm health 报
    `temperature: right_shoulder_roll_joint (index 23) temperature 65 C
    >= stop 65 C`；该动作未发出（`actions[4]` 立即 failed）。
- **温度过程（右肩 roll j23）**：
  - 启动/自检时右臂最高约 50–51°C（j23 本身已偏热）；
  - cp2 执行期间升到 **55–60°C**（多次 warn）；q_pre 规划/保持期间从
    61→64→**65°C** 触发 stop；
  - failure_recovery 时（约 6 s 后）读到 **74°C（sensors 49/74）**、
    右臂非 rest 0.8368 rad、不健康 → **停栈并输出 POWER OFF NOW**；
  - 随后只读检查 j23 已 **85°C（sensors 50/85）**，电机仍 mode=1，
    右臂非 rest；左臂最高 46°C；栈已停、`/arm_sdk` 0、
    `g1_arm_example` off。**停栈后继续升温，与 I-28 一致**；
    用户随后关机。**开机前不要重启栈/使能 g1_arm_example。**
- **本次结论/未决问题**：
  - 感知侧：frames=5 + orange_cap 锚点门禁 + 瓶心门禁**工作正常**；
    I-33 的 `/lowstate` 刷新修复有效；接近 piece 复用也按设计工作。
  - 现在的主要阻塞是 **热/负载**：j23 在 cp1/cp2 + q_pre 规划保持的
    几十秒内从 ~50°C 升到 65°C，停栈后到 85°C。峰值力矩 9.19–9.88 N·m
    （j23 附近），启动温度已 50–51°C、电量 52% 偏低（同力矩下电流更大）。
    两个温度传感器读数相差大（50/85），需在冷却后核对传感器/硬件是否正常；
    在确认前按最高值处理。
  - 待做（离线优先）：① 比较不同 pre-grasp 高度/零空间/腰位下各关节
    重力矩与热负荷，选低负载姿态或减少高负载保持；② 在 q_pre 规划/保持
    前限制非 rest 时间/规划时长，必要时先回 rest 冷却；③ 降低非 rest
    升温阈值/更早受控回 rest（当前 65°C 停太晚，热惯性到 85°C）；
    ④ 冷却到 ≤35–40°C、换满电后再考虑真机；⑤ 开机后先只读检查 j23
    两路温度与 mode，确认冷却/传感器正常。
- **离线重力矩分析（`thermal_torque_analysis_2026-12-19.py/.log`）**：
  - 20 cm 当前计划：approach 168 点/16.64 s；重力矩 j23 峰值
    **6.69 N·m @ t=6.20 s（正是 cp2）**，均值 -4.29，`∫τ²dt=350`；
    j22 峰值 7.39 N·m @ t=14.70 s，`∫τ²dt=481`；q_pre 时 j22=-7.21、
    j23=-1.99。cp1≈(-2.71,-4.95)、cp2≈(-4.17,-6.69)、cp5≈(-7.38,-2.26)
    （j22,j23 重力矩，N·m）。
  - 对当前场景离线重规划的 **18 cm** 计划（157 点/15.53 s，5 片）：
    j23 峰值 6.29 @t=5.30 s、`∫τ²dt=305`；j22 峰值 7.36、`∫=453`；
    q_pre j22=-7.19、j23=-1.98。**单改 18 cm 只降 j23 约 13%、j22 约 6%，
    不足以解决 j23 过热；当前瓶位 x≈0.403 把手臂伸得更远是主因之一。**
  - 对照 11:06 的 18 cm 计划（瓶心 x=0.337、更靠近机器人）：j23 峰值
    仅 3.16、`∫τ²dt=115`；j22 峰值 6.26、`∫=318`；q_pre j22=-6.28、
    j23=-1.42。**瓶位/伸展距离对 j23 热负荷影响很大（约 3×）**；
    但当时瓶子在桌沿，需在“离桌沿足够远”与“不要伸太远”之间折中
    （例如把瓶/桌/底座整体调整到瓶心 x≈0.36–0.37、离桌沿 ≥40–50 mm）。
  - 观测热过程：启动 j23 已 50–51°C；cp1/cp2 运动后 55–60°C；cp2 保持
    下规划 q_pre 的 6.8 s 内 60→65°C；failure_recovery 时 74°C；随后
    只读 85°C。非 rest 加热约 0.7°C/s，且停栈后继续升；65°C 硬停太晚，
    下次应从 ≤35–40°C 开始、满电，并设 55–58°C 软回位。
  - 多 seed IK 找到一个 20 cm 低 j23 分支（q_pre≈
    `[-1.21,0.195,-0.306,0.034,-0.285,1.614,-0.073]`，j23 重力矩 -1.29
    vs 原 -1.99、j24 +0.75 vs -3.12），但肘/腕姿态差异大，**尚未做
    MoveIt 碰撞/手形/桌 guard 验证，不能直接用于真机**；可作为后续
    姿态优化候选。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_retry2.log`、
  `log/runs/20261219T023526Z-grasp_execute-400495-7379a2/`
  （`events.jsonl`、`live_session.json`）；`/tmp/g1_moveit_stack.log`
  （如未覆盖）；`log/g1_agent/thermal_torque_analysis_2026-12-19.{py,log}`、
  `plan_18cm_current_scene_2026-12-19.json`、
  `plan_20cm_1133_backup_2026-12-19.json`。

---

## I-35｜12:01 重启冷却/电量 97% 后，用户把瓶再向机器人挪 33 mm 并重新 prepare；j23/j22 重力矩负荷下降约 35%，仍待更冷/热策略确认

**2026-12-19 12:01–12:04（亚洲/东京）；只读相机 + 离线 MoveIt/MuJoCo，未发手臂命令**

- **重启冷却状态**：12:01 只读检查：右臂 rest 18.8 mrad、双臂 healthy；
  **j23 47°C（sensors 46/47，已一致）**、j22 45°C、左臂最高 44°C；
  **电量 97%**（52.75 V，已换/充）；栈停、`g1_arm_example` on。
  I-34 的 50/85 双传感器分歧在冷却后消失（两路 46/47），暂不支持“传感器
  坏”的假设，按真实热点处理。
- **用户再次挪瓶**（向机器人约 33 mm）：12:01 frames=5 两次 `orange_cap`
  (0.3707,-0.0066)/(0.3705,-0.0069)；prepare 测得
  **(0.36974,-0.00645)**（比 11:33 的 0.40290 近 33.2 mm），cap 高 0.1814 m，
  table x_min 约 0.323–0.335（测得值有波动；瓶足印前缘 0.337，
  guard 已延长到 **0.3165** 覆盖瓶足印 +20 mm）。
- **12:01 新计划**：20 cm pre-grasp（首个 20 cm/200 attempts 的 OMPL 失败，
  第二个 20 cm/80 attempts 成功）；approach **160 点 / 15.85 s / 6 片**，
  后几片以 shoulder pitch 为主；descent **56 点 / 5.46 s / 2 片**；
  target `[0.3639,-0.0525,0.0581]`；q_pre
  `[-1.213,-0.715,0.789,-0.066,1.972,0.592,-1.32]`；MuJoCo 回放正常
  （无桌接触、手指×瓶 ≤0.7 mm、lift 77.4 mm/final 76.1 mm/tilt 21.3°）。
  plan `aa305fb4edc044ae…`；preview 已写入；preflight：plan start_state
  偏差 **1.9 mrad**、手–髋 +20.0/+21.9 mm、右臂 rest 18.8 mrad、双臂
  healthy、最高左 46 / 右 48°C；唯一 BLOCKER 是内置 `g1_arm_example`。
- **力矩/热负荷预检（同 `GravityFeedforward`）**：
  | 计划 | 瓶心 x | approach | j23 峰值/`∫τ²dt` | j22 峰值/`∫τ²dt` | q_pre (j22,j23) |
  |---|---|---|---|---|---|
  | 11:33 20 cm（I-34） | 0.4029 | 168 点/16.64 s | 6.69 / **350** | 7.39 / **481** | (-7.21,-1.99) |
  | **12:01 20 cm（新）** | 0.3697 | 160 点/15.85 s | **5.19 / 221（-37%）** | **6.75 / 324（-33%）** | (-6.69,-1.77) |
  | 11:06 18 cm | 0.337 | 201 点/19.99 s | 3.16 / 115 | 6.26 / 318 | (-6.28,-1.42) |
  - 新瓶位把 j23/j22 的热代理负荷各降约 1/3；**但 j23 峰值仍有 5.19 N·m、
    j22 仍 6.75 N·m，且当前 j23 仍 48°C（不是 ≤40°C）**；cp2/q_pre 规划
    保持触发过热的机制尚未改；I-34 的 65°C 硬停仍偏晚。
- **当前状态**：services 全 on、栈停、相机服务停、视频 on；右臂 rest
  18.8 mrad、j23 48°C、双臂 healthy、电量 97%；本轮未发手臂命令。
- **下一步待确认**：不立即执行。建议先继续冷却（j23 ≤40–42°C）并加
  更早的软回位/温度门禁（或先改代码避免 cp2 长保持），再考虑真机；
  也可把桌+瓶整体再靠近 20–30 mm（保持瓶离桌沿 ≥45–50 mm）进一步降力矩。
  当前 12:01 计划已就绪但**不要直接执行**。
- **证据**：`log/g1_agent/grasp_reposition2_2026-12-19.log`、
  `grasp_prepare_2026-12-19_after_reposition2.log`、
  `plan_12-01_repositioned_2026-12-19.json`、
  `thermal_torque_analysis_2026-12-19.log`、`grasp_preview.json`。

---

## I-36｜低温软停与规划等待期健康轮询：execute 默认 50/58°C，阻塞规划达到温度阈值时立即中止（618 passed，已重建）

**2026-12-19 12:05–12:06（亚洲/东京）；离线修改/单测/重建，未发手臂命令**

- 用户选择“先补低温软停 / 避免 cp2 长保持，冷却到 ≤42°C 再试”。
- **改动 1：`grasp_session.execute` 低温软停参数**
  - 新增 `--arm-temperature-warn`（默认 **50°C**）与
    `--arm-temperature-stop`（默认 **58°C**）；校验 `0 < warn < stop <= 65`。
  - 通过 `run_live_grasp --arm-temperature-warn/--arm-temperature-stop`
    传给执行器；`run_live_grasp` 独立默认仍是 55/65。
  - 选 58°C 是因为 `failure_recovery` 把 ≥65°C 视为不健康并直接停栈/断电；
    58°C 中止时手臂仍视为健康（<65°C），可先走同一 engaged 栈
    `return_right_arm.sh` 回 rest；若实际温度已跳到 ≥65°C，恢复逻辑仍会
    停栈并报 POWER OFF NOW。
- **改动 2：阻塞服务/规划等待期间轮询温度**（`live_grasp._call`）
  - 在 `while not future.done()` 的每次 0.05 s spin 后调用
    `_arm_health_fault()`；一旦温度达到 stop（或其它健康故障），立即抛出
    `arm health guard (...): temperature...`，不再等 OMPL/服务返回。
  - 这正是 I-34 的“cp2 保持下规划 q_pre 6.8 s”场景：以前只在服务返回后
    检查/在 65°C 结束；现在达到软停阈值会在 ~0.05–0.1 s 内中止，随后
    failure_recovery 在 arm 仍健康时尝试回 rest。
  - 动作执行期间原有的 `extra_fault` 健康轮询保持不变；`refresh_scene`
    后的 `/lowstate` 刷新（I-33）也保留。
- **测试/构建**：新增 parser 默认值/覆盖、温度窗口校验、热臂阻塞等待立即
  中止单测；全仓 **618 passed**；`g1_moveit` 已重建并匹配。
  `execute --help` 已确认两个新参数；`g1_grasp_session.sh` 透传正常。
- **当前冷却状态（12:06 只读）**：j23 **49°C（sensors 48/49）**、j22
  46°C、左臂最高 47°C、右臂最高 49°C；左/右 rest 正常、healthy；电量
  97%；栈停、`g1_arm_example` on、相机服务停、视频 on。
  **待机没有继续降到 ≤42°C**（12:01 为 47°C，12:06 为 49°C，可能受环境/
  机身余温影响）。≤42°C 目标暂未达到；可考虑关机/风扇继续冷却，或接受
  约 45–47°C 起步并用新的 58°C 软停（风险高于冷启动，但低于 I-34）。
- **下一步**：等用户决定是否继续冷却（关机/风扇）或按当前温度尝试；
  无论哪种，真机前都需要重新 `prepare`（12:01 的场景/计划会随等待过期/
  姿态漂移）。未发任何手臂命令。
- **证据**：`tools/grasp_session.py`、`src/g1_moveit/live_grasp.py`、
  `src/g1_moveit/test/test_live_grasp_session.py`、
  `test_grasp_session_recovery.py`；`log/g1_agent/build_2026-12-19.log`。

---

## I-37｜按约 49°C 起步验证 50/58°C 软停：cp2 动作中 58°C 自动停，成功回 rest，未过热；未到 q_pre/下探

**2026-12-19 12:08–12:10（亚洲/东京）；在接近 cp2 停止，未张手、未下探、未碰瓶**

- **执行前**：12:07 重新 prepare（瓶心 (0.36938,-0.00733)、table guard
  x_min 0.3162、20 cm、approach **145 点/14.32 s/5 片**、descent
  56 点/5.45 s、MuJoCo lift 77.6/final 76.2 mm/tilt 20.7°，plan
  `9cf5246a6efdeaa4…`）；preflight start_state 2.8 mrad、手–髋
  +20.0/+21.9 mm、右臂 rest 18.8 mrad；启动前 j23 49°C、左/右最高
  48/49°C、电量 97%；用户接受按约 49°C 起步。
- **执行（`execute --yes`，默认软停 50/58°C，未启用目标修正）**：
  - 臂健康/rest 门禁、单实例栈、右肘 ±0.1 rad 自检、I-33 `/lowstate`
    刷新均正常；live scene 全程 `orange_cap`：startup dxy 2.6 mm /
    table 5.7 mm/0.70°；cp1 1.6/9.1 mm；cp2 5.9 mm；table 0.58–1.98°。
  - cp1/5：2 片成功（3.30 s + 0.11 s，`error_code=0`，max|tau|
    6.50/6.88 N·m）；j23 50→52°C。
  - cp2/5 规划期间 j23 53→56°C；执行 cp2 第 1 片（3.35 s）时 57→**58°C**，
    **MotionGuard 的 arm_health 在动作中触发 stop 58°C 并安全停止**
    （`action result after safety stop: 0`）。`actions` 共 3 个，第 3 个
    failed，**未到 q_pre、未张手/下探/合手**。
  - failure_recovery 读到右臂 **healthy、非 rest 0.7417 rad**（j23 未到
    65°C unhealthy），按设计调用 `return_right_arm.sh`：**成功回 rest**
    （回读 rest **7.1 mrad**，exit 0），随后停栈、相机服务停、视频恢复；
    **未触发 POWER OFF NOW**。12:10 只读：j23 **53°C（48/53）**、j22
    47°C、左/右最高 46/53°C、双臂 healthy、右臂 rest 7.1 mrad；
    栈停、`g1_arm_example` off、`/arm_sdk` 0、视频 on。
- **结论**：
  - **I-36 软停/健康轮询按预期工作**：这次在 58°C 而不是 65°C 中止，
    随后成功回 rest，j23 峰值 58°C（I-34 为 85°C），没有过温/断电；
    自动回位、栈收尾、相机/视频恢复均正常。
  - **在 49°C 起步仍不足以完成 20 cm 接近**：cp1/cp2 加规划保持约
    20 s 就用完 9°C 余量（49→58°C）；按 I-34 观测的 ~0.7°C/s 量级，
    要完成整个接近+q_pre+下探，需要更低起始温度（≤40–42°C）或进一步
    降低负载/缩短高负载段（例如把桌+瓶整体再靠近 20–30 mm，或避免
    cp2 规划保持）。这次 j23 53°C，应继续自然冷却/关机冷却。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_final.log`、
  `log/runs/20261219T030845Z-grasp_execute-410732-49e610/`、
  `grasp_prepare_2026-12-19_final.log`。

---

## I-38｜按宇树官方文档复核热阈值：硬停 65→85°C、execute 软停 58→80°C（618 passed，已重建）

**2026-12-19 12:21–12:26（亚洲/东京）；离线修改/单测/重建；机器人已关机，未发手臂命令**

- 用户指出“65°C 太保守”，要求查宇树官方热管理。查到的官方依据：
  - **G1 SDK 运行时保护**：unitree_sdk2
    [`g1/common/terminations.hpp`](https://github.com/unitreerobotics/unitree_sdk2/blob/main/include/unitree/robot/g1/common/terminations.hpp)
    （commit [`6b72f4e`](https://github.com/unitreerobotics/unitree_sdk2/commit/6b72f4e78fc9b0b0bf5fbb27596763f4551dfdb6)，2025-08-08）
    实现 `motor_winding_overheat` 默认 **120°C**、`motor_casing_overheat`
    默认 **85°C**；明确 `temperature[0]` 是 casing、`temperature[1]` 是
    winding，返回 true 时“建议将电机置为 passive”。H2/H2X 的
    `terminations.hpp` 同为 85/120。
  - **IM6014 关节电机产品页**（[unitree.com/cn/IM6014](https://www.unitree.com/cn/IM6014)）：
    工作温度上限写“**驱动板超过 90°C 停机并报过热错误；绕组超过 130°C
    停机并报过热错误**”，并称每秒 400 次温度监测；G1 产品页
    （[unitree.com/g1](https://www.unitree.com/g1)）写明散热为局部风冷。
  - **官方 G1 用户手册**（[marketing.unitree.com](https://marketing.unitree.com/article/en/G1/User_Manual.html)）
    只给环境 0–40°C、局部风冷和异常处理，没有公开“工作停止温度”。
    因此 **85/120°C 是保护停机阈值，不是推荐工作点**；真机社区报告
    G1 热降额约在 80–95°C（如
    [hellobike 踩坑库](https://robotics.hellobike.com/pitfalls/2026-11-03-unitree-g1-continuous-climb-joint-overheat-derating)）。
  - **我们的旧阈值确实过保守**：`arm_health` 取
    `max(temperature[0], temperature[1])`；旧 65°C 硬停实际在 winding
    65°C 就停，casing 通常只有 48–55°C（I-37 12:10 为 48/53），距官方
    casing 85°C / winding 120°C 都很远；I-34“65°C 停后冲到 85°C”也仍
    低于官方 winding 120°C。旧 58°C 软停更早，导致 49°C 起步到 cp2
    就用完 9°C 余量，才需要长时间冷却。

- **改动（对齐官方 + 保留软/硬两级）**：

  | 层 | 旧默认 | 新默认 | 说明 |
  |---|---|---|---|
  | `arm_health` / `failure_recovery` 硬停 | stop **65** / warn **55** / cap 70 | stop **85** / warn **70** / cap **85** | 85 = 官方 G1 casing 停机上限；因取两路最大，对 winding(120) 仍保守 35°C |
  | `execute` 软停 | stop **58** / warn **50** / cap 65 | stop **80** / warn **65** / cap **80** | 保持软停 < 硬停 5°C，failure_recovery 在 80°C 仍视 arm healthy，可先同栈回 rest |
  | standalone `run_live_grasp` | 65 / 55 | 85 / 70 | 与 `arm_health` 默认一致 |

  - 80→85°C 之间留 5°C 给回位/热惯性：I-34 观测到停后仍有约 20°C 余热上升；
    若软停时 winding≈80，余热峰值预计约 100°C，仍低于官方 120°C；若
    casing 先到 80（很少见），硬停 85°C 会先于官方 casing 上限触发。
  - 阈值仍是硬上限：`validate_thresholds` 不允许 stop>85°C，`execute`
    不允许 stop>80°C；不能通过 CLI 放宽到官方 85/120 以外的值。
  - `failure_recovery` 的 POWER OFF 提示改为“重启后温度低于 70°C 警告阈值
    再动作”，`left_engaged` 提示改为“≥85°C 硬停”；`execute` / `arm_health`
    / `live_grasp` 的帮助文本同步更新。
  - 明确保留：`mode!=1` / `motorstate!=0` / `/lowstate` stale 立即 fault；
    非 rest 60 s 无进展 / 绝对 180 s fault；这些与温度无关，未放宽。

- **测试/构建**：更新默认值、上限、边界、I-26 证据、execute 窗口和 parser
  单测；全仓 **618 passed**；`g1_moveit` 已重建且 `cmp` 一致；
  `execute --help` / `arm_health --help` 显示新默认值。
- **顺带修复**：I-37 的 `return_right_arm.sh` 在回位前把非 rest 姿态存入
  `current_pose.json`（12:09），导致 gravity 测试读到非 rest 姿态；已把
  `current_pose.json` 恢复为 12:07 实测 rest 姿态，并在
  `return_right_arm.sh` 成功后只读刷新 `current_pose.json` /
  `current_hands.json`（刷新失败仅警告，不算回位失败）。此前 `prepare`
  本来就会在开头刷新，故不影响 12:07 计划；长期避免夹具残留非 rest 姿态。
- **当前状态与下一步**：12:21 `g1_status` SSH 超时（机器人已关机）；用户已
  同意继续冷却并把桌+瓶整体再靠近 20–30 mm。未发任何手臂命令，未改
  栈/服务状态。开机后先只读检查（j23 两路温度、mode、rest），再起 live
  scene 服务、重测、`prepare --sim-verify`、力矩/热预检；展示新数字并等
  明确确认后才 `execute --yes`（默认 65/80°C 软停，failure_recovery 85°C
  硬停）。**不要复用 12:07 场景/计划。** 官方阈值放宽不代表可以热机起步：
  仍建议低于 65°C 再开始，并全程盯温度。
- **证据**：`src/g1_moveit/arm_health.py`、`tools/arm_health.py`、
  `tools/grasp_session.py`、`src/g1_moveit/live_grasp.py`、
  `tools/failure_recovery.py`、`scripts/return_right_arm.sh`；
  `src/g1_moveit/test/test_arm_health.py`、
  `test_live_grasp_session.py`、`test_grasp_session_recovery.py`、
  `test_gravity.py`、`tools/test/test_failure_recovery.py`；
  `log/g1_agent/build_2026-12-19_I38.log`。

---

## I-43｜回位改为“原路反向 retrace”：14:57 直落推桌的根因修复；首次真机验证成功（651 passed）

**2026-12-19 14:57–15:45（亚洲/东京）**

- **根因（14:57 失败回位）**：`right_return_auto.json` 是
  `scene_source=cached_fallback`（14:35 缓存场景；q_pre 处手臂遮挡 D435i，
  live scene HTTP 400）+ **单条 137 点 `return_to_rest`**，由 MoveIt 从
  q_pre 附近直接规划到 rest；没有按接近 checkpoints 反退。用户观察到手臂
  “没有按升上来的动作回去，而是直接往下”，随后不得不移动桌/瓶。
- **修复（I-43）**：
  - 新增纯模块 `src/g1_moveit/retrace.py`：从 `tools/fixtures/moveit_plan_staged.json`
    读取已准备的 `approach_closed` / `descend_open`，按接近/下探轨迹
    **反向**生成 `retrace_approach`（必要时先 `retrace_descent`），保持原
    0.15 rad/s 节拍、原 checkpoint 顺序和 ≤0.45 rad / ≤8 s 分段，最后
    `return_to_rest`（0.5 s）并闭合右手。
  - 当前姿态到最近已准备路径点：≤5 mrad 直接接上；≤30 mrad 用 0.25 s
    线性桥；更远才请求 MoveIt OMPL 桥（不再有“当前→rest”直落规划）。
  - 手态：接近路径原本是闭手验证，故 `retrace_approach` 用闭手；q_pre 处
    若手是张开的，先在原地 `retrace_prepare`（0.4 s）闭手再退；若失败发生在
    下探段，则 `retrace_descent` 保持当前手态反退到 q_pre，再闭手反退接近。
    所有阶段按“该阶段实际手态”用 `/check_state_validity` 逐点校验。
  - **表 guard 细节**：retrace 起初用回位默认 guard（x_min 比测量桌沿多
    8 mm）离线验证失败：手心/中指与抬高桌在 1.5–5.9 mm 处接触，而前向
    approach 是在其 `approach_table_guard`（x_min=测量桌沿）下验证的。
    Retrace 改为复用准备计划自己的 guard 的 x/y 范围（200 mm 接近高度），
    仅在需要时按 200→180→150 mm 阶梯降低高度；垂直 20 mm 下限和
    x/y 覆盖检查保持不变（前向 guard 的 x_min 必须覆盖桌沿、x_max≥1.2、
    y=±1.0，否则 fail closed）。
  - `tools/plan_return.py` 新增 `--retrace-plan` / `--retrace-time-scale`；
    `scripts/return_right_arm.sh` 默认传
    `--retrace-plan tools/fixtures/moveit_plan_staged.json`，因此
    `failure_recovery` 的自动回位和手动回位都走 retrace。离线验证/CLI
    测试覆盖 bridge 选择、手态、guard、fallback、失败门禁。
- **离线 MoveIt 验证**（domain 77，`log/g1_agent/retrace_offline_validation_2026-12-19.log`、
  `retrace_offline_bridge_validation_2026-12-19.log`）：
  - q_pre 闭手：邻接 0.010 rad / 0.25 s 桥 + 反向 approach 15.38 s + rest
    0.5 s = **16.13 s**；172 点全部 valid（200 mm guard）。
  - q_pre 开手：先 0.4 s 原地闭手，共 16.53 s；174 点 valid。
  - q_g 开手：桥 + 反向 descent 6.5 s + 反向 approach 15.38 s + rest =
    **22.63 s**；238 点 valid（20 mm guard），descent 后闭手。
  - 14:57 实际失败姿态（距保存路径 0.194 rad）：OMPL 桥 1.73 s + 反向
    approach 14.10 s + rest = **16.33 s**；172 点 valid。
  - q_g 闭合且 MoveIt 判手与瓶接触（6.8 mm）：**fail closed**，不发命令，
    不强行下落（旧直落规划也会因起始状态 invalid 被 run_staged_plan 拒绝）。
- **真机 15:33 首次尝试（未进入接近）**：单关节自检通过了，但 `run_live_grasp`
  一启动即报 `ArmHealthGuard.__init__() got an unexpected keyword argument
  'casing_stop_temperature_c'`。这是 I-42 的接线错误：`_temperature_threshold_kwargs`
  返回按通道键，但节点仍把它直接 `**` 传给只接受 `thresholds=` 或旧
  `stop/warn` 的 `ArmHealthGuard`。已加 `_make_arm_health_guard()`，统一经
  `validate_thresholds()` 构造；补回归测试；**651 passed**、重建；本次
  未进入 approach，failure_recovery 见手臂已在 rest（0.0205 rad）。
- **真机 15:35–15:37 重试（I-43 回位真机验证）**：
  - 自检 ±0.1 rad 通过；live 全程 `orange_cap`，table 0.2–2.25°（≤4.0°）、
    bottle dxy 2.6–14.1 mm（≤20 mm）；cp1 成功；cp2 规划在 200 mm guard
    失败后回退直接规划 q_pre（143 点/5 片）成功；q_pre 5 片全部
    `error_code=0`，之后为收敛到 q_pre 又执行了 4 个小段（8/8/10/… 点）。
  - 最后一段 q_pre 调整中，j22 winding 先报 85→87°C 警告（低于 winding
    95°C 软停；casing 51–53°C）；随后 **live scene watcher 在 q_pre 因
    `orange_cap` 被手臂遮挡退化为 `body_known_radius` 而安全中止**
    （I-30 的锚点门禁）。**未张手、未下探、未合手、未碰瓶**。
  - failure_recovery 读到 healthy、非 rest 1.833 rad → 调用
    `return_right_arm.sh`（retrace）：`scene_source=cached_fallback`（q_pre
    遮挡 live scene HTTP 400，缓存场景 age 1584.6 s < 1800 s）；起点偏差
    **1.0 mrad**、当前状态 valid；桥 0.028 rad/0.25 s + 反向 approach
    15.20 s + rest 0.50 s，共 **7 个 arm step，全部 `error_code=0`**，
    MotionGuard 最大 tracking 0.050 rad、max|τ| 9.44 N·m，无安全停止；
    回位程序墙钟 **25.3 s**，最终右臂 rest **0.0069 rad**，右手闭合
    （err 0.015 rad），无 POWER OFF。**全程没有“直接往下”扫桌。**
  - 回位后相机重启实测 3 次：瓶心 (0.4519,-0.0124) / (0.4524,-0.0132)
    / (0.4533,-0.0133)，与执行前 (0.4508,-0.0127) 平均差约 **1.7 mm**
    （测量抖动级别）；桌沿/法向在噪声内；**瓶未被碰倒或明显移动，桌未被推动**。
  - 结束状态：栈停、`/arm_sdk` 0、`g1_arm_example` off、相机服务停、视频 on；
    右臂 rest 0.0069 rad；j22 51°C、j23 52°C、左最高 48°C、healthy。
- **当前阻塞与下一步**：
  1. **q_pre 的 orange_cap 遮挡中止**是本次未进入下探的直接原因。不要直接
     放宽 I-30 锚点门禁；若要继续，需设计有界遮挡处理（例如仅在 q_pre
     最后微调期允许短时使用最近一次有效 orange_cap 场景并保留 table/瓶
     位移门禁；下探前仍要求有效锚点或另行验证），并先离线测试/真机确认。
  2. **j22 热负荷**：本次 q_pre 在 ~28 s 内把 j22 winding 推到 87°C；
     即使解决遮挡，下探/合手还可能触及 95°C 软停。当前 51°C，可冷却后
     再试；per-channel 95/115°C 与 retrace 回位已就绪。
  3. 场景已过期（15:10:33 + 1800 s），瓶心/桌面重新测过；下次必须重新
     `prepare --sim-verify`、展示新数字并等确认，不复用本次计划。
- **证据**：`src/g1_moveit/retrace.py`、`tools/plan_return.py`、
  `scripts/return_right_arm.sh`、`src/g1_moveit/live_grasp.py`；
  `src/g1_moveit/test/test_retrace.py`、
  `tools/test/test_plan_return_retrace.py`；
  `log/g1_agent/build_2026-12-19_I43_retrace.log`、
  `pytest_2026-12-19_I43_retrace.log`、
  `grasp_execute_2026-12-19_I43_retry1.log`、
  `log/runs/20261219T063536Z-grasp_execute-468886-cff34c/`、
  `tools/fixtures/right_return_auto.json`、
  `log/g1_agent/retrace_validation_I43/`。

---

## I-44｜q_pre 张手遮挡的离线对比：25 cm 预抓取更优、锚点短重试/开手 settle、22 cm 不可行；未换高瓶

**2026-12-19 16:00–16:15（亚洲/东京）；机器人充电休息，全部离线/单元测试，未发手臂命令**

- **背景（15:56 真机）**：0.405 瓶位、20 cm 预抓取，cp1–cp4 + q_pre 共 9 段全部
  `error_code=0`、`reached q_pre`，张手成功；随后 `descent pre-plan` 因
  `orange cap not detected` 退化为 body fit、bottle dxy **20.7 mm > 20 mm**
  中止，未下探/合手/碰瓶。失败自动 retrace（q_pre 张手 → `retrace_prepare`
  原地闭手 → 桥 → 反向 approach → rest）成功，26.9 s，rest 0.0092 rad。
  电池 36%→34%；右臂 q_pre 最高 75°C。
- **离线对比：18 / 20 / 22 / 25 cm 预抓取**（当前瓶心 0.40524,-0.00942；
  同场景、同 q_g、200 mm approach guard；25/18 cm 用 `--out` 另存，不覆盖
  fixtures）：

  | 预抓取 | 接近 / 下探 | 张手时相机→瓶盖视线到手部最近距离 | j22 接近 peak/∫τ² | j23 接近 peak/∫τ² | 下探 j22 ∫τ² | MuJoCo 最终 |
  |---|---|---|---|---|---|---|
  | 18 cm | 157 点/15.51 s/5 段；45 点/4.37 s | **56 mm**（更差） | 7.32 / 457 | 6.20 / 267 | 218 | 73.0 mm / tilt 23.0° |
  | 20 cm（当前） | 150 点/14.84 s/5 段；50 点/4.81 s | **70 mm** | 7.39 / 404 | 6.63 / 310 | 241 | 73.7 mm / 23.6° |
  | 22 cm | 200/400 attempts 均在 200 mm guard 下 OMPL `-2` 失败 | — | — | — | — | — |
  | **25 cm** | 157 点/15.54 s/5 段；63 点/6.17 s | **107 mm（+37 mm）** | 7.52 / 423 | 6.28 / 317 | 311 | 72.9 mm / 23.2° |

  - 25 cm 方案的 q_pre 为 `[-1.497,-0.620,0.714,0.369,1.972,0.849,-1.208]`；
    手部离线碰撞/起始状态均 valid；代价是 j22 ∫τ² 比 20 cm 约 +14%、
    下探 6.17 s（+1.36 s）；j23 接近 ∫τ² 仅 +2%。MuJoCo 合手最大穿透
    0.7 mm，接触 index_1/middle_1/thumb_2，与 20 cm 方案一致。
  - **q_pre 零空间分支扫描**：20 cm 下 8 个收敛分支的张手视线间隙均
    **70–73 mm**；25 cm 下 6 个分支均 **107 mm**。老 0.4508 计划的 q_pre
    分支离线算得 101 mm，但当前瓶位/目标下规划器从源计划种子仍收敛到
    ~70 mm 分支；提高预抓取高度比换分支更直接、可复现。
  - **高瓶不建议**：按当前 q_pre 几何把瓶盖抬高，相机→瓶盖视线到手部的
    最近距离从 6–7 cm 缩到 **+5 cm：3–4 cm；+10 cm：1–3 cm；
    +15 cm：2–3 cm**；+20 cm 才回到 5–6 cm，但抓取几何/重心完全变了。
    此外 MuJoCo 射线（d435→瓶盖）在 18/20/25 cm 下都未被机器人 geom
    直接挡住，说明 15:56 的检测失败还包含手部点云/阴影/开手瞬间瞬态因素，
    不只是单纯几何遮挡。

- **代码改进（已单测+重建，未真机复测）**：
  1. **开手后 settle + 锚点短重试（不放松任何门禁）**：
     - `run_live_grasp` 新增 `--open-settle-s`（默认 **0.5 s**），张手后先
       等相机视角稳定再做 descent pre-plan；
     - `refresh_scene` 和 `LiveSceneWatcher` 新增
       `--live-scene-anchor-retries`（默认 **2**）/
       `--live-scene-anchor-retry-delay-s`（默认 **0.4 s**）：**仅**对
       orange-cap 遮挡/锚点回退错误重试；table 高度/倾角、bottle 中心偏移
       等其它 `GuardRejected` 一律第一次就中止。重试不改变任何阈值。
     - `runtime_guard.is_anchor_occlusion_error` 集中定义可重试错误标记。
  2. **prepare 支持偏好高度**：`./scripts/g1_grasp_session.sh prepare
     --pre-grasp-height 0.25 --sim-verify` 会把 25 cm 候选排到最前
     （其它 20/18/15 cm 仍作为回退）；单元测试覆盖候选顺序与 CLI。
  3. 测试：新增锚点重试/非锚点不重试、watcher 发射、refresh_scene 重试、
     开手 settle 顺序、prepare 候选顺序等；全仓 **660 passed**，
     `g1_moveit` 已重建。
- **25 cm 方案与 retrace 兼容性**：离线 `build_retrace_path` 验证通过
  （q_pre 闭手 16.29 s；q_pre 开手先原地闭手 16.69 s；q_g 开手 22.22 s），
  分段均 ≤0.45 rad / ≤8 s。
- **下一步（等电池充好）**：重新测一次场景（瓶心/桌沿），
  `prepare --pre-grasp-height 0.25 --sim-verify`，展示新数字并等确认后执行；
  仍带 `--live-target-correction --live-table-angle-tol-deg 4.0`，新默认
  settle/重试自动生效。若 25 cm 下仍连续丢失 orange cap，再讨论有界遮挡
  策略（会放松 I-30 的“只用 orange_cap”门禁，需单独批准）。
- **当前**：机器人充电休息；栈停、相机服务停、视频 on；电池 34%（15:58）、
  右臂 rest 0.0092 rad、j22/j23 53/54°C、healthy。当前 fixtures 仍是
  15:54 的 20 cm 计划（已过期/待重新 prepare）；25 cm 离线计划仅存
  `log/g1_agent/plan_25cm_after_bottle_move.json`。
- **证据**：`log/g1_agent/plan_18cm_after_bottle_move.json`、
  `plan_25cm_after_bottle_move.json`、`plan_22cm_after_bottle_move.log`、
  `analyze_pregrasp_I44.py/.log`、`qpre_branch_scan_I44.log`、
  `plan_18cm_after_bottle_move_mujoco.log`、
  `plan_25cm_after_bottle_move_mujoco.log`、
  `retrace_25cm_offline_check_I44.log`、
  `build_2026-12-19_I44_anchor_retry.log`、
  `pytest_2026-12-19_I44_anchor_retry.log`；
  `src/g1_moveit/runtime_guard.py`、`src/g1_moveit/live_grasp.py`、
  `tools/grasp_session.py`。

---

## I-45｜25 cm 真机做到 q_pre/张手/下探第 1 段；瓶心离群中止、自动回位 retrace -5 留 engaged，j22 到 114°C；遮挡/离群回退与回位重试修复（673 passed）

**2026-12-19 16:25–17:07（亚洲/东京）**

- **16:25 20 cm 尝试（I-44 之后首次）**：cp1 成功；cp2 回退直接规划 q_pre；
  q_pre 第 2 片动作中因 `left/right hand state stale 1.01s` 中止——根因是
  goal 已被接受、手臂已开始动作后，watcher 初始化才调用 `_waist_vector()`。
  已修为**发 goal 前快照 waist**（`live_grasp._execute_segment`）。自动
  retrace 首次因 live 桌沿 x_min 0.3365 与准备 guard 0.3447 冲突而拒绝；
  相机服务停止后手动重试成功（7.02 s，rest 0.0095 rad）。随后给
  `plan_return.py` 加上“retrace guard 与 live 桌沿冲突时，仅在缓存 prepared
  scene 与 forward plan 完全匹配且新鲜时回退”的分支。
- **16:30–16:43 离线/准备**：25 cm 方案多次重规划；18/20/22 cm 的教训见
  I-44。16:38 一次 25 cm 计划（q_pre 4 片）到达 q_pre 并张手，descent
  pre-plan 成功，但在**下降第 2 段前的 live scene** 因橙盖高度偏 47.6 mm
  （>30 mm）中止；已把 `orange-cap height differs` 纳入“锚点遮挡类”，
  允许有界回退（`--live-scene-anchor-grace-s`，用最近有效 orange_cap +
  当前实时桌面；桌面/偏移/高度/MotionGuard 仍全部执行）。
- **17:04–17:07 25 cm 尝试（`run 20261219T080459Z-grasp_execute-743199-ab7399`）**：
  - 计划 `53fe8c3558c6c6dd…`，场景 16:58:20，瓶心 `(0.42851,-0.02509)`，
    25 cm pre-grasp；approach 5 段/14.51 s，descent 2 段/6.51 s。
  - approach 6 段/41.1 s 到达 q_pre；最后一片 controller 报 `error_code=-5`
    （settle 6 s 后仍差 51.2 mrad），`--checkpoint-tolerance 0.08` 判定可继续；
    张手成功；**下降第 1 段 34 点/3.30 s 成功**。
  - 下降第 2 段规划时橙盖高度偏 40.6/41.2 mm，两次重试后按 20 s grace
    回退到 7.49 s 前的有效橙盖 + 当前桌面；目标修正
    `xy=(-5.0,+5.5) mm, dz=+20.4 mm, tilt=2.86°`；规划 21 点/1.92 s。
  - 第 2 段执行中，watcher 把**真实检测到的瓶心**判成偏 **30.1 mm > 20 mm**，
    MotionGuard `live_scene` 停止；当时手已接近瓶、橙盖被手/臂部分遮挡。
  - 自动 `return_right_arm.sh`（首轮，相机服务仍在）retrace bridge + 部分
    descent 后，在反放 `retrace_descend_open_1_1` 又报 `-5`（0.488 rad），
    退出 1；failure_recovery 未重试，留下 **`left_engaged`**、栈保持运行。
  - 手臂在 q_pre 附近保持期间 **j22 winding 从 93 升到 114°C**（官方
    winding 120°C、硬停 115°C；casing 60°C）；failure_recovery 的自动路径
    因首轮 retrace 失败而没有执行第二轮。
  - 手动重跑 `./scripts/return_right_arm.sh`（相机服务已停，走缓存场景）
    成功：bridge、descent 反放、全部 approach 反放、return_to_rest 均
    `error_code=0`，rest 0.0125 rad；随后 `run_g1_moveit.sh stop` 干净停栈。
    j22 在 17:07:24 已降到 75°C，17:07:36 为 66°C，17:07:50 为 61°C。
- **已修复（I-45 / I-46，均单测；全仓 673 passed，已重建）**：
  1. 发 goal 前快照 waist（避免 goal 接受后读手状态 stale）。
  2. `failure_recovery`：回位失败且**仍健康/非 rest/未超时**时，同栈自动
     重试一次（默认 `--return-attempts 2`，`--return-retry-delay 0.5`）；
     超时不自动重试以保留恢复时间预算；`return_attempts` 记录每次结果、
     回读健康和最终动作，`left_engaged` 时给出尝试次数。
  3. 下降段瓶心离群有界回退（I-46）：仅 `descent*` 标签、仅 grace 内、
     仅最近有效 orange_cap + 当前实时桌面，重算并复验所有门禁；非下降段
     的真实瓶心漂移仍 fail closed。
  4. 左臂 I-14 复发（execute_plan 因左闭合手压髋、MoveIt current invalid
     无法从碰撞起态规划）：用当前实测姿态生成单段 `--recovery` 计划
     （j16 0.1519→0.29 rad，0.138 rad/2.0 s），endpoint valid 后执行，
     error_code=0；回位后左臂 rest 66.6 mrad、手–髋间隙恢复。
- **当前（17:08）**：右臂 rest 0.0124 rad、左臂 rest 0.0656 rad、双手闭合；
  j22 61°C（已从 114 降下）、j23 57°C；healthy、faults none；电池 73%
  （50.57 V）；栈停、`/arm_sdk` 0、`g1_arm_example` off、相机服务停、
  视频 on；`current_pose.json` / `current_hands.json` 已按 rest 刷新。
- **必须记住**：j22 到 114°C 说明“自动回位失败后留 engaged”本身会把
  q_pre 高扭矩保持变成热事故；**回位失败必须尽快同栈重试/人工接管**。
  本轮修复尚未真机复测；在冷却/热策略与 pause/resume 方案确认前不要
  直接重跑。16:58 场景/计划已不再可靠，下次必须重新 prepare、展示数字并
  等用户明确确认。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_retry11_checkpoint.log`、
  `log/g1_agent/return_after_live_scene_fault_2026-12-19.log`、
  `log/g1_agent/left_recovery_2026-12-19.log`、
  `log/runs/20261219T080459Z-grasp_execute-743199-ab7399/events.jsonl`、
  `.../live_session.predescent.json`、
  `log/g1_agent/pytest_2026-12-19_I46_retry_outlier.log`。

---

## I-46｜下降段瓶心离群的有界回退：仅 descent、最近有效 orange_cap + 当前实时桌面（673 passed，未真机复测）

**2026-12-19 17:10–17:20（亚洲/东京）；离线/单测**

- **问题**：I-45 的 17:06 下降中，手/臂进入视野后 live 检测仍报出
  `axis_source=orange_cap`，但瓶心相对 plan 偏 **30.1 mm**（限 20 mm），
  导致 MotionGuard 触发 `live_scene` 停止，下探中断。它与“橙盖缺失/
  高度跳变”同属下降段手部遮挡造成的测量失真，但错误文本是
  `bottle centre differs`，原锚点回退不会覆盖。
- **修复**：
  - `runtime_guard.is_bottle_outlier_error` 单独识别瓶心离群；
  - `LiveSceneWatcher(allow_bottle_outlier_fallback=True)` 仅由
    `live_grasp._execute_segment` 在 `descent*` 标签传入；非下降段默认
    false，真实瓶心漂移仍立即故障；
  - `refresh_scene` 仅在 `descent*` 标签把离群纳入重试/回退；`resume
    descent startup`、`q_pre pre-plan`、`startup` 仍 fail closed；
  - 回退时只用**最近有效 orange_cap 瓶心**（`--live-scene-anchor-grace-s`
    窗口内）+ **当前实时桌面**；合成场景重新跑全部 table/offset/angle/
    anchor-height 门禁，失败仍故障；目标修正继续受 20 mm xy/30 mm z/4°
    上限约束。
- **不做什么**：不放松桌面门禁，不把真实瓶心位移当成遮挡，不在 startup/
  approach 阶段启用离群回退；不改变 `SafetyProfile` 默认值。
- **测试**：watcher 的 opt-in/非 opt-in、桌面漂移仍故障、grace 过期仍
  故障；`refresh_scene` 的 descent 标签通过、非 descent 标签仍拒绝；
  `_is_descent_label` 窄判定。全仓 **673 passed**，`g1_moveit` 已重建。
- **限制**：仍假设“下一帧有效/离群前最近有效”是可信的；若瓶子真的在
  下降中移动 >20 mm 并持续超过 grace，系统会再次停止；最终需要在线
  不确定性估计/多帧一致性来区分“真移动”与“遮挡离群”。
- **证据**：`src/g1_moveit/runtime_guard.py`、`src/g1_moveit/live_grasp.py`、
  `src/g1_moveit/test/test_runtime_guard.py`、
  `src/g1_moveit/test/test_live_grasp_session.py`、
  `log/g1_agent/build_2026-12-19_I46_retry_outlier.log`、
  `log/g1_agent/pytest_2026-12-19_I46_retry_outlier.log`。

---

## I-47｜25 cm + 20 mm 回撤真机：瓶盖不再卡住、下探到底，但手只推到瓶身未抓住；交接容差与回位教训

**2026-12-19 17:48–19:30（亚洲/东京）**

- **17:49 开机后只读检查**：左臂 45°C、右臂 48°C（j22 46/45、j23 47/48）、
  faults 无、右臂 rest 偏差 63 mrad；电池 84%；栈停、`g1_arm_example` on。
- **17:51 重新 prepare（无回撤，25 cm）**：瓶心相对 16:58 移动 **17.9 mm**，
  新瓶心 `(0.41699,-0.01138)`；目标 `[0.4106,-0.0573,0.0616]`。
- **17:54 真机尝试**（`20261219T085435Z-grasp_execute-1088051-e3916d`）：
  6 个接近 checkpoint、q_pre、张手、**下探第 1 段**（34 点/3.30 s）均成功；
  下探第 2 段 `settle timeout: still 0.062 rad from target`（`-5`）中止。
  I-45/I-46 的同栈回位重试首次尝试即成功：rest 0.0046 rad，栈停、视频恢复；
  右臂峰值 72°C。**未抓住瓶子**。用户观察：开手下去时手指每次都会碰到瓶盖，
  建议下去时“手往机器人方向回一点，再抓”。
- **离线修复（I-47）**：
  - `grasp_offsets.py` + `moveit_plan_staged.py` + `grasp_session.py` 增加
    `--target-retract-x` / `--pre-grasp-retract-x`：把目标/预抓取向机器人
    （pelvis −x）回撤，硬边界 0.08/0.10 m，预抓取不得小于目标回撤。
  - 离线对比 A0/A15/A20/A22/A25：A20 在 MuJoCo 抬升 85.4 mm、倾斜 21.8°，
    合手仍接触 index_1/middle_1/thumb_2；A25 抬升降到 54 mm，A30 后瓶子掉落。
  - OMPL 对“返回值无效（`error_code=-2`）”增加 `--ompl-retries`（默认 3）；
    `trajectory.py` 的 settle timeout 日志现在打印偏差最大的关节及实际/目标角。
- **19:15 重新开机 prepare（`--target-retract-x 0.02`）**：瓶心再次变化
  16.3 mm → `(0.43239,-0.00594)`；3 次 5 帧复测差 2.5–3.0 mm，`orange_cap`。
  25 cm 计划，回撤 20 mm，目标 `[0.4061,-0.0519,0.0635]`；MuJoCo 抬升
  85.4 mm/tilt 21.8°。
  - 执行前发现右腕 roll 开机偏差 **104 mrad**，略超默认 0.10 rad 交接门禁。
    第一次 execute 因 `--handover-rest-tolerance 0.12` 未传到前置门禁被拒；
    修前置门禁后，`arm_health --rest-tolerance 0.12` 又被其自身 0.10 rad 上限
    拒绝；最终改为**保留 arm_health 的 0.10 上限，由前置门禁直接比较实测偏差
    与本次显式交接容差**（execute 上限 0.20）。两次拒绝都发生在启栈前，
    **未动臂**。
- **19:18 真机执行**（`20261219T101824Z-grasp_execute-1122544-cdcc8b`，
  `--handover-rest-tolerance 0.12`、回撤 20 mm）：
  - 接近 6 个 checkpoint（11 段、58.7 s 墙钟）到 q_pre，右臂峰值 71°C；
    张手成功；**下探两段均成功**（第 1 段 33 点/3.20 s，第 2 段 22 点/2.04 s；
    `full live Cartesian path reached the target, end joint error 7.2 mrad`），
    **没有再出现 -5**。
  - 合手返回 `grasped: fingers stalled 0.95 rad short of the closed pose`，
    `EXECUTE_OK`。但**用户确认没有抓住瓶子，只是碰到/推开了**。
  - 日志复盘：下探第 1 段后 live 瓶心偏移从 8.5 mm 跳到 **19.9 mm**（瓶子被
    向机器人方向推了约 20 mm），`--live-target-correction` 跟随修正
    `xy=(-19.8,+2.4) mm`，把第 2 段目标从 0.4061 后移到 **0.3863**。相对
    被推后的瓶子，手仍在后方约 26 mm 处合手，手指只碰到瓶身，没有包住。
    结论：20 mm 回撤解决了“顶瓶盖”，但**最终合手点也留在后方**；一旦瓶子
    被推走，实时目标修正还会继续跟随，手离瓶身过远。
  - 成功路径按默认流程**在抓取位停栈**（未回 rest），`/arm_sdk` 释放、
    `g1_arm_example` off；右臂非 rest（1.49 rad）、j22 winding 缓升到 72°C。
- **回位教训**：按用户要求重新开启 `g1_arm_example` 并执行内置
  `release_arm`（ID 99，返回 code 0），但 `/arm/action/state` 仍为
  `holding=false`，手臂没有动作；此时又不能用 1.49 rad 非 rest 位强起新的
  `/arm_sdk` 栈（I-23 门禁）。用户最终断电重启，开机后手臂回初始位。
  `release_arm` 只在有内置动作保持时有效；成功路径需要显式的**同栈回 rest**
  收尾（见 I-48 的 `--return-after-close`）。
- **证据**：`log/g1_agent/grasp_execute_2026-12-19_grasp_retest.log`、
  `grasp_execute_2026-12-19_retract20*.log`、`prepare_2026-12-19_retract20.log`、
  `log/runs/20261219T085435Z-...`、`log/runs/20261219T101824Z-...`；
  离线候选在 `log/g1_agent/retract_candidates/`，关键运行副本见
  `tools/fixtures/grasp_2026-12-19_retract20/`。

---

## I-48｜retract-then-forward 下探 + 合手后同栈回 rest（离线，未真机复测；722 passed）

**2026-12-19 19:25–19:35（亚洲/东京）；离线/单测**

- **问题**：I-47 的 20 mm 回撤让开手避开了瓶盖，但合手点也在后方；若要
  留足下降避让距离，就不能同时把最终抓取点回撤。
- **方案**：`--descent-retract-x`（prepare/planner，0–0.08 m）：
  1. 闭手接近到 q_pre；q_pre 位于 `grasp_x - retract` 上方 25 cm；
  2. 张手后**竖直下探**到 `grasp_x - retract` 的抓取高度（离瓶盖有完整
     retract 间隙）；
  3. 在抓取高度**向前平移** retract 到**未回撤**的原抓取目标；
  4. 合手。
  plan 的 `target.descent_retract_x_m` 记录该模式；规划器向
  `/compute_cartesian_path` 传两个 waypoint（回撤点 + 最终抓取点）。
  live runner 的 `descend()` 拆成 `descent_retract`（`goal_q=None`）与
  `descent` 两个阶段，各自保留场景门禁、guard 回退、live target correction、
  行程/时长分段、MotionGuard、anchor grace 与 hold watchdog；阶段标签均以
  `descent` 开头，I-46 的离群回退仍适用。无该字段的旧 plan 行为不变。
- **合手后同栈回位**：`execute --return-after-close`（opt-in）在合手成功、
  `post-run-hold` 之后，用同一 engaged 栈调用 `failure_recovery` 的
  `return_right_arm.sh`；只有确认 rest（或栈已停）才停栈，返回失败则保留
  engaged 栈 holding。**注意**：若确实抓住物体，回位会沿反向路径带着物体
  移动；默认仍是合手后在抓取位停栈。
- **离线验证（当前场景 `0.43239,-0.00594`，C40）**：
  - 计划：target `[0.4261,-0.0519,0.0635]`（未回撤），
    `descent_retract_x_m=0.04`；approach 5 段/15.41 s，
    descent 99 点/9.78 s/3 段；Cartesian fraction **1.000**，终点 nullspace
    调整（FK pos 0.00 mm/rot 0.00°）。
  - MuJoCo 回放：抬升 **72.3 mm**、倾斜 22.4°；合手仅接触
    index_1/middle_1/thumb_2，最大穿透 0.7 mm；抓取位/合手误差 0.0/0.013 rad。
  - 未做真机验证；**机器人当前仍离线/NO-CARRIER**（I-47 后用户断电重启）。
- **测试**：新增 `test_grasp_offsets.py`、`test_live_plan.py`、
  `test_live_grasp_session.py`、`test_grasp_session_recovery.py` 等用例；
  全仓 **722 passed**，`g1_moveit` 已重建。
- **下一步（真机）**：待机器人重新开机、只读检查后：
  `./scripts/g1_grasp_session.sh prepare --sim-verify --pre-grasp-height 0.25 --descent-retract-x 0.04`；
  展示新瓶位/目标/两段下探数字并等明确确认后 execute；如需合手后自动回
  rest，再显式加 `--return-after-close`（会带着可能抓住的物体回位）。

---

## I-49｜I-47 正反馈根因的确证与离线收口：freeze 首测修正 + C40 证据自检（纯离线，未真机；729 passed）

**2026-12-19 19:40–19:50（离线，未连接/未动机器人）**

- **根因确证**：把 19:18 现场日志与 `live_grasp._descent_target` /
  `live_plan.corrected_descent_target` 对读，I-47“碰得到、抓不住”是**物理
  正反馈**：开手从上方下探指尖推到瓶身→瓶子朝机器人移动约 20 mm→
  `--live-target-correction` 每段重测、跟随被自己推走的瓶子（−19.8 mm）→
  目标继续后退→手在瓶后约 26 mm 合手。不是规划器或夹爪 bug。
- **修复（opt-in）**：新增 `--freeze-descent-correction`（`live_grasp` 与
  `grasp_session execute` 两处 CLI），首次下探测量锁定、后续 descent /
  descent_retract 段复用该修正，不再逐段重测。仅当 `--live-target-correction`
  打开时生效；锁定值本身仍是有界、过门禁的测量，20 mm xy / 30 mm z / 2°
  边界与全部 live-scene/漂移/桌面/温度门禁不变，默认关闭。
  `descend()` 每次运行清零冻结值。+3 个单测（锁定/无目标修正时 no-op/
  跨运行清零），CLI 转发 1 个断言。
- **C40 离线证据自检**：`tools/test/test_c40_offline_evidence.py` 静态校验
  C40 计划的 retract 字段与互斥、`artifact_id`、安全策略 hash、阶段校验
  与回放日志的三指接触/抬升窗口。用保存的 `plan_C40.json` 重跑 MuJoCo：
  **抬升 72.3 mm、tilt 22.4°、index_1/middle_1/thumb_2 接触、最大穿透
  0.7 mm**，与 I-48 记录一致、可复现。+4 个单测。
- **复测步骤**：`docs/fast-grasp.md` 新增「C40 复测步骤」——开机只读体检 →
  重新 prepare → 临时让出相机/启动 live scene → 展示数字等确认 →
  `execute --live-target-correction --freeze-descent-correction
  --return-after-close` → cleanup/回位。两个 flag 都默认关、缺一退回旧行为；
  `--return-after-close` 带物体回位需先目视确认。
- **candidate blocker 离线收口**：`test_policy.py` 把两个 blocker 钉死
  （7/7 coverage 仍 `promotion_ready=false`、blocker 集合恰为
  `thermal_peak_114c` + `auto_return_retry_real_unverified`），防止把 7/7
  误读成安全/抓取认证。`docs/rsi-architecture.md` 明确清除判据表：两项都
  需真机 canary/复验 evidence + 操作者签字，AI 不得自行清除或晋升；
  I-47 的同栈回位首次成功算部分证据但完整链路未覆盖，blocker 保留。
- **状态**：全仓 **729 passed**；提交 `24cf3c8`（freeze）及本轮文档/测试。
  **机器人仍离线，未做任何真机复测；candidate 仍不晋升**（blocker
  `thermal_peak_114c`、`auto_return_retry_real_unverified` 需真机数据）。
  下一次必须重新开机、重测、展示数字并等明确确认，不要复用任何旧计划。

---

## I-50｜复核另一 AI 的 I-49 离线收口：重建安装版、补全 execute flags、修正 freeze 与交接 rest 说明

**2026-12-19 20:00–20:15（复核 + 文档/构建；未发机器人命令）**

- **复核结论**：另一 AI 的离线工作（freeze opt-in、C40 证据自检、blocker
  判据、复测清单）整体扎实，未绕过 preflight、未起栈/未发命令；全仓
  **729 passed** 复跑通过（复核修复后补 2 个回归测试为 **731 passed**）。
  但**不能按原清单直接真机复测**：
  1. **未重建 `g1_moveit`**：`install/.../live_grasp.py` 仍为 19:30 版本，
     `ros2 run g1_moveit run_live_grasp --help` 没有
     `--freeze-descent-correction`；原推荐命令会在启栈/自检后因未知参数失败。
     已重新 `colcon build --packages-select g1_moveit` 并确认安装版 help
     包含该 flag。
  2. **execute flags 漏项**：原清单只有
     `--live-target-correction --freeze-descent-correction --return-after-close`，
     缺少 19:18 实跑已验证的 `--gravity-waist`、
     `--live-table-angle-tol-deg 4.0`（live 倾斜 2.5–2.9° > 默认 2°）、
     `--live-scene-anchor-grace-s 20`（橙盖遮挡）、
     `--checkpoint-tolerance 0.08`、`--handover-rest-tolerance`。
     已在 checklist/fast-grasp 补全完整命令。
  3. **交接 rest 误判**：19:59 右腕 roll 126.5 mrad 是开机自然 boot rest 的
     腕偏置（healthy、mode=1、无悬空），不是 I-26；清单要求 preflight 退出
     码 0/无 BLOCKERS 与“仅 owner blocker 可接受”自相矛盾，且未给出可执行
     的回 rest 路径。实际可在目视确认自然 rest 后显式用
     `--handover-rest-tolerance 0.14`（上限 0.20；19:18 已用 0.12 真机验证
     该门禁路径）；异常时仍不得执行。已重写阶段 0 接手说明。
  4. **freeze 根因/用法修正**：19:18 手在瓶后 ~26 mm 主因是 A20 把**最终
     合手点**回撤 20 mm；live correction 只是保持计划-瓶子相对偏移。C40 目标
     未回撤，瓶子真被推动时跟随修正才保持正确相对位置；冻结首测只在确认是
     遮挡/离群假位移时考虑，且冻结后
     `_enforce_descent_scene_gate` 不再重验后续漂移。已改为“默认不启用、
     不纳入首次 C40 命令”。
  5. **`--return-after-close` 说明修正**：它在 `--post-run-hold-s` 后**自动**
     同栈回位，不能“合手后再决定”；抓住物体会被带回。已在清单写明执行前
     选择；首次 C40 不强制开启。
  6. **真实 prepare 时新发现并修复**：
     - `grasp_session._generate_plan` 的参数拼接有语法错误（列表后误加逗号
       再接 `+ (...)`，报 `bad operand type for unary +: 'list'`），prepare
       在进入规划前就崩溃；已抽出 `_planner_command` 并加回归测试。
     - `plan_metrics` 把各 segment 从 t=0 开始的点直接拼接：stage duration 只
       等于最后一段（C40 四段下探报 0.798 s 而非 10.198 s）；已按累计时间
       拼接并加测试，KPI 数值不变、duration 正确。
- **文档/仓库**：更新 `AGENTS.md`、`README.md`（722→731、当前在线/BLOCKED
  状态）、`docs/fast-grasp.md`、`docs/c40-retest-checklist.md`、本 I-50；
  提交并推送另一 AI 的 6 个本地提交与本轮修正。`.workbuddy/` 仍为未跟踪
  工作目录，不纳入仓库。
- **真机状态**：机器人当前在线，双臂 healthy（左 44 / 右 48°C）、
  preflight 仍 BLOCKED（`g1_arm_example` owner + 右腕 roll 约 126 mrad）；
  栈停、视频 on；**C40 尚未真机执行**。下一步：按修订后的清单重新
  `prepare --descent-retract-x 0.04`、展示数字并等用户明确确认后再执行。

---

## I-57｜合手把拇指保护误报成 `grasped`：手电机故障检测、0.5 rad/s 合手、失败回位 `--release-hand` 与夹具刷新

**2026-12-21 19:48–20:20（真机一次 + 离线修复/测试；未提高 kp/kd）**

背景（同日早先的真机结论，详见 `log/g1_agent/evidence_2026-12-21_forward*/`）：

- 14:01 前向 `h=0.10` 走到 11/11 检查点、`q_pre`、张手和下探，最后 30 mm 被
  桌面 clearance guard 拦下（指尖离桌 9.8 mm < 10 mm）；未合手。→ 增加
  `--grasp-height-above-table`，选 **0.115 m**（I-55）。
- 14:29 `h=0.115`：合手报 `grasped: fingers stalled 0.96 rad short`、`EXECUTE_OK`，
  但用户看到**瓶子滑落**；`--return-after-close` 带闭手回位时 MoveIt 报
  当前状态与静态瓶子碰撞（index/middle 0.2–4.0 mm），无法规划，j22 升到 85 °C
  后停栈。→ 新增 `--release-hand`：先开手释放，再同栈 retrace（I-56）。
- 触觉探针确认可用（9 模块/33 路原始计数，未标定）。

**本次真机（第三次 h=0.115，19:48 prepare / 19:54 execute，新场景）**

- 新场景瓶子 `(0.40178,-0.01812)`，比 14:26 靠近 36.3 mm；计划 artifact
  `9f8a87a8d74aab9f`；live scene 下探修正 `xy(+7.4,+7.5) mm, dz(+13.4) mm`；
  **接近/回撤下降/最后 30 mm 前移全部成功**，桌面 guard 未触发；右臂峰值 61 °C。
- 合手返回 `grasped: fingers stalled 1.07 rad short`、`EXECUTE_OK`、保持 5 s；
  但**右手 `thumb_2` 电机保护停机**：`mode=0, motorstate=512, q=-0.153`
  （闭合目标 `-1.622`），其余 6 指 `mode=1, motorstate=0`，中/食指已完全闭合
  （1.498/1.496），手是空的；用户确认**右手没有异物**。
- 触觉 watch（200 s、1985 样本）：合手瞬间只有 `module 1 ch3` 约 +480 → −608
  （t≈135–138 s），其余仅慢漂移；5 s 保持期间无持续接触压力。→ 支持“拇指被
  顶到保护锁存、未形成夹持”，不是触觉/异物问题。
- 回位：`--release-hand` 先开手（`open err 0.15`）→ retrace；`q_pre` 处再合手
  失败（`grasped: fingers stalled 1.47 rad short`，因 `thumb_2` 已保护）；
  retrace approach 仍安全完成；**手臂回到 rest 9.5 mrad**；`home_hands` 因拇指
  未闭合返回 2，导致 `return_right_arm.sh` 在刷新夹具前退出（fix 见下）。
- 20:02 只读复核 `thumb_2` 仍 `mode=0, motorstate=512`；保护锁存不会自恢复，
  需断电重启清锁存。**开机后先只读检查 `mode/motorstate`，不要用 mode=0 的手
  发命令或硬掰。**

**代码修复（离线；全部测试 761 passed；已 `colcon build --packages-select g1_moveit`）**

- `src/g1_moveit/hand_bridge.py`：
  - 新增 `MotorFault` / `motor_faults` / `format_motor_faults`：`mode!=1` 或
    `motorstate!=0` 即 fault；`HandState` 回调记录并打印故障变化。
  - 动作中**新出现** fault 立即中止，消息 `hand fault: …`、`success=False`，
    且先于 stall 检测，绝不报 `grasped`。
  - 带**既有** fault 合拢时仍驱动健康手指（retrace 在反向接近前需要中/食指
    合上，张手近 rest 可能碰髋），但结束时报 `hand fault: …`、`success=False`；
    张开允许带既有 fault（`success=True` + 消息注明），供 `--release-hand`。
  - 新增 `close_velocity`（默认 **0.5 rad/s**，launch 参数
    `hand_close_velocity`）；张开仍 `max_velocity=1.0 rad/s`。
- `src/g1_moveit/live_grasp.py`：订阅 `/dex3/right/state`；startup 检查右手
  电机健康；合手前/后检查，合手前已有 fault 直接拒绝发送。失败输出保留
  `right hand open:/close:` 阶段标记。
- `tools/grasp_session.py`：`_run` 超时保留部分 stdout；execute 失败回位按
  阶段标记决定是否给 `failure_recovery` 传 `--release-hand`（手在低位开/合过
  才先开手释放；早期接近失败仍闭手 retrace）；`_check_closed_hand` 拒绝
  `current_hands.json` 中的 `motor_faults`（prepare 阶段即挡住坏手）。
- `tools/home_hands.py`：读 `mode/motorstate`；有 fault 拒绝发合手命令并返回
  **exit 3**（普通未 home/stall 为 exit 2）；合手过程中出现 fault 同样 exit 3。
- `scripts/return_right_arm.sh`：捕获 `home_hands` 退出码，**先刷新**
  `current_pose.json`/`current_hands.json` 再以该码退出；明确提示“臂可能已
  rest，但手未 home”。
- `src/g1_moveit/staged_executor.py`：`hand_fault_tolerable_during_retrace`：
  retrace 计划的 `close` 步遇 `hand fault` 只告警并继续 retrace 回 rest
  （避免把臂留在非 rest）；前进计划/普通 stall 仍失败。
- `tools/save_hand_state.py`：写入 `motor_modes`/`motorstates`/`motor_faults`；
  `tools/ai_preflight.py` 把非空右手/左手 `motor_faults` 列为 blocker。
- 测试：`test_hand_bridge.py`（fault 解析/格式/close 速度）、
  `test_live_grasp_session.py`（合手前拒绝、release 开手允许、startup 健康）、
  `test_grasp_session_recovery.py`（阶段标记、超时部分输出、prepare 拒绝
  fault）、`test_staged_executor.py`（retrace 容错边界）、
  `test_plan_return_retrace.py`（回位脚本先刷新后带码退出）。
- 文档：`docs/hand-integration.md` §5/§8/§9 更新；本 I-57。

**机器人状态/下一步**：20:02 时栈停、`g1_arm_example off`、`video_hub_pc4 on`、
电池 81%、臂 rest 健康；右手 `thumb_2` 仍保护。待用户断电重启清锁存 → 只读
确认 7 指 `mode=1/motorstate=0` 且手回闭合 rest → 无接触手开合自检 → 重新
`prepare`（瓶子位置可能已变；h=0.115，展示新数字并等明确确认）→ execute。
触觉实时判据与模块↔手指映射仍未接入。

---

## I-58｜接触限力 + 回退预压 + 保持期手电机监控：混合方案真机完整跑到合手并保持 5 s 无故障（当前抓取标准）

**2026-12-21 21:17–21:20（真机；离线修复后首次完整成功跑到“合手 + 5 s 保持”的受控流程）**

**背景**：I-57 的 19:54 真机合手报 `grasped: fingers stalled 1.07 rad short`，
但 `thumb_2` 在合手完成后约 1 s 触发保护（`mode=0, motorstate=512`），
`EXECUTE_OK` 已提前打印、5 s 保持期没有手电机监控。根因是合手斜坡在手指被
挡后仍把命令推到完整闭合目标，拇指持续带着约 1 rad 误差顶了约 1 s。

**代码修复（I-58）**

- `hand_bridge`：
  - 新增 `close_max_lead`（默认 **0.35 rad**）：合手时每条手指的命令最多超前
    实测 0.35 rad，被挡住的手指不会再积到 ~1 rad 误差；
  - 新增 `grasp_hold_preload`（默认 **0.25 rad**）：检测到 `grasped` 后，命令
    回退到“实测接触位 + 0.25 rad 向闭合方向”，保持 0.25 s 再返回服务；
  - stall 判定仍用位置误差 + 速度，但带既有 fault 的合拢、以及 open 逻辑保持
    I-57 的语义；
  - 新增纯函数 `limit_lead` / `grasp_hold_command` / `grip_succeeded` 及测试。
  - launch 参数：`hand_close_max_lead`（默认 0.35）、`hand_grasp_hold_preload`
    （默认 0.25）。
- `run_live_grasp`：新增 `--post-grasp-hold-s`（默认 0）；合手成功后把保持
  放进 live runner，持续检查右手 `mode/motorstate`（1.5 s 无新样本也判失败）
  和臂健康；保持期间出现 hand fault 直接失败，不再先报 `EXECUTE_OK`。
- `grasp_session execute`：`--post-run-hold-s` 传给 `run_live_grasp`，本层不再
  单独 `sleep`；`EXECUTE_OK` 只在保持完成后打印。
- 测试：全仓 **770 passed**；`g1_moveit` 已重建。

**真机（混合方案 = 前向 staging + 侧向低位进入；I-59）**

- 场景（21:12:26）：瓶心 `(0.37462,-0.02602)`，表 z `-0.03211`；计划 artifact
  `5fe57086365e3dad`；目标 `[0.3651,-0.0723,0.0825]`；q_pre
  `[-0.947,-0.847,-0.108,0.113,1.390,1.454,-0.665]`；q_g
  `[-0.458,-0.240,0.388,0.098,0.738,0.696,-0.641]`；q_side_low
  `[0.3651,-0.2123,0.0825]`。
- 执行：`--gravity-waist --live-target-correction --live-table-angle-tol-deg 4.0
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 --return-attempts 2
  --arm-casing-temperature-warn 70 --arm-casing-temperature-stop 78
  --arm-winding-temperature-warn 85 --arm-winding-temperature-stop 95
  --return-after-close --post-run-hold-s 5`。
- 结果：
  - 接近 17 臂段 / 91.7 s（含 wind-up → forward lift → rise above table → 右侧
    高位 q_pre），右臂峰值 **70 °C**（warn，未到 stop）；张手 `open (err 0.06)`；
    右侧下降 + 横移 + 前移全部成功。
  - 合手：`grasped: fingers stalled 0.35 rad short of the closed pose; backing off
    to contact + 0.25 rad preload`。合手前、合手后、**5.0 s 保持后** 7 指均
    `mode=1, motorstate=0`；`grasp hold complete (5.0s); right hand motors healthy`。
  - **没有再次触发 thumb_2 保护**；`EXECUTE_OK` 在保持完成后打印。
  - 保持时 q：thumb_1 −0.06、thumb_2 −0.575、middle_0 0.689 / middle_1 0.829、
    index_0 1.496 / index_1 1.684（保持 5 s 稳定）。
  - 回位：`--release-hand` 开手（`open err 0.05`）→ retrace 全部 `error_code=0`
    → `return_right_arm.sh` **exit 0**；右臂 rest **9.5 mrad**、右手回闭合 rest、
    `home_hands` 通过；栈停、视频恢复。
  - 瓶子被推近：21:12 `(0.37462,-0.02602)` → 21:22 `(0.36291,-0.03519)`（约
    15 mm）；后续前向尝试后 21:30 测到 `(0.35917,-0.03994)`（累计约 19 mm）。
    触觉 watch（`hand_tactile_grasp_2026-12-21_hybrid.json`）在合手/保持窗口
    只有小幅变化（最大约 −232 counts，无强正压信号），仍未标定；是否“夹稳”
    需结合目视与后续抬升验证。**本次没有抬升**（execute 只到合手+保持）。

**证据**：`log/g1_agent/evidence_2026-12-21_hybrid_grasp/`（execute log、plan、
scene、preview、live_session、触觉、MuJoCo 拼图/GIF、prepare log）；
run `log/runs/20261221T121719Z-grasp_execute-109599-d9b537`。

**当前状态（21:41）**：栈停、`g1_arm_example off`、`video_hub_pc4 on`、右手
健康闭合（误差 0.018 rad、无故障）、右臂 rest 8.8 mrad、最高 51 °C。

---

## I-59｜侧向低位 vs 前向接近：桌面间隙、相机遮挡与两次前向尝试的安全中止；标准定为混合方案

**2026-12-21 20:45–21:40（离线对比 + 两次真机前向尝试；未合手）**

**用户提出的侧向思路**：不要总从上往下压，而是手在右侧低位、从右往左横移到
瓶子，这样相机能看到瓶子全貌；同时担心“手升到桌子上”会撞桌，要求第一步
保持前向 staging 的 wind-up（`q=[0.66,-1.37,0.09,0.45,0.02,-0.54,0.18]`）。

**离线实测（MuJoCo 手–桌几何最小间隙，未含 ~13 mm 实际下垂）**

| 方案 | 接近 guard | 闭手接近 min 间隙 | 张手下探到目标 | MuJoCo 抬升 / tilt |
|---|---|---|---|---|
| 前向（20:24 h=0.115 计划） | 200 mm | 90.7 mm | 39.9 mm | 74.3 mm / 16.1° |
| 侧向低位（side_up=0.14，150 mm） | 150 mm | 50.3–57.1 mm | 39.7 mm | 74.3 mm / 16.8° |
| 侧向高位（side_up=0.20，200 mm） | 200 mm | 80.3 mm（旧场景） | 39.7 mm | 74.3 mm / 16.8° |
| **混合：前向 staging + 侧向高位（side_up=0.20，side_low=0）** | **200 mm** | **98.2 mm**（21:12 场景） | 38.8 mm | **71.4 mm / 17.5°** |

结论：低侧向（14 cm）确实比前向更贴桌，余量小约 34 mm；混合方案既保留
wind-up 第一步与 200 mm guard，又保持 98 mm 接近间隙与侧向可见性，因此作为
**标准方案**。`tools/grasp_session.py` 的 `side_approach_margin`：`side_up>=0.20`
或 `forward_approach=True` 时用 200 mm，否则 150 mm（纯侧向低位）。

**两次纯前向真机尝试（均安全中止，未合手）**

1. 21:32 第一次：接近到第 7/12 段后，在 `ensure_state_valid` 的
   `apply_planning_scene (approach checkpoint 8/12 live guard 5mm)` 期间
   `/lowstate` 连续 **1.00 s** 无新样本，触发 arm health guard；`return_right_arm.sh`
   exit 0，回 rest 9.1 mrad。属瞬时通信/调度抖动（同一计划再跑可通过该点）。
2. 21:38 重试同一计划（前向 no-retract、pre-grasp 18 cm、h=0.115；plan
   `ceb0848d10ef`）：接近 12 段 + q_pre 共 16 臂段 / 95.8 s 成功；接近末段
   实际状态低于 200 mm 虚拟 guard，runner 自动降到 180 mm（硬下限 150 mm）
   继续（实际桌面间隙离线 104.8 mm，无真实桌碰）；右臂接近末峰值 **78 °C**
   （casing stop 阈值，未触发停机）；张手成功后 **`descent pre-plan` 因手掌
   遮挡橙盖**、锚点退回不可信的 body fit，重试 + 20 s grace 用尽 → 中止；
   回 rest 8.8 mrad，手健康。

**决定（用户 21:40 确认）**：抓取以 **I-58 的混合方案为唯一标准**；纯前向/
其他方案不再真机测试。以后准备命令：

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify \
  --forward-approach --side-approach \
  --side-right 0.14 --side-up 0.20 --side-low-up 0.0 \
  --grasp-height-above-table 0.115
```

执行仍用 I-58 的完整 flags（`--post-run-hold-s 5 --return-after-close`）。
**每次瓶位变化都必须重新 prepare/展示/确认**；本次合手把瓶子推近了约
19 mm，当前 `tools/fixtures/moveit_plan_staged.json` 是 21:30 的前向尝试计划，
不是标准混合计划（标准计划保存在 `log/g1_agent/evidence_2026-12-21_hybrid_grasp/plan.json`）。

**证据**：`log/g1_agent/evidence_2026-12-21_forward_attempts/`；
`log/g1_agent/table_clearance_2026-12-21.log`；`log/g1_agent/hybrid_final_demo/`。

---

## I-60｜标准混合方案复验：瓶位更近时 `side_up=0.18`，用户确认“夹住并保持稳定”

**2026-12-21 21:46–21:52（真机；标准混合方案第二次完整执行，首次得到操作者“夹住了”确认）**

- 场景（21:46:51）：瓶心 `(0.35807,-0.03622)`，表 z `-0.03462`。
- 因瓶位比 21:12 又近约 17 mm，`side_up=0.20` 时前向 pre-grasp IK 无解；
  改用 **`side_up=0.18`**，其余同标准（前向 staging wind-up、200 mm guard、
  右侧横移 140 mm、`side_low_up=0`）。`grasp_session.side_approach_margin`
  仍取 200 mm（`forward_approach=True`）。
- 计划 artifact `9bd7551db555`；目标 `[0.3496,-0.0814,0.0801]`；q_pre
  `[-0.799,-0.785,-0.282,-0.052,1.332,1.550,-0.650]`；q_g
  `[-0.353,-0.227,0.319,-0.054,0.660,0.783,-0.612]`；侧低位
  `[0.3496,-0.2214,0.0801]`；第一步 wind-up
  `q=[0.66,-1.37,0.09,0.45,0.02,-0.54,0.18]`。
- 规划：接近 13 段 / 34.92 s；下探+横移 3 段 / 9.96 s；MuJoCo 闭手接近
  最小桌隙 **109.6 mm**、开手下探 38.5 mm；回放 **lift 73.5 mm / tilt 14.8°**，
  三指接触、最大穿透 1.7 mm。
- 真机执行（同标准 flags，`--post-run-hold-s 5`）：
  - 接近 19 臂段 / 92.8 s，右臂峰值 **68 °C**；q_pre 残差 78.3 mrad（≤0.08
    容差）；张手 `open (err 0.05)`；右侧下降 + 横移全部成功（末端误差 20.3 mrad）。
    期间 live scene 橙盖始终可读，桌面/瓶心修正正常。
  - 合手：`grasped: fingers stalled 0.35 rad short; backing off to contact +
    0.25 rad preload`；5 s 保持时手态 `thumb_1 −0.155, thumb_2 −0.503,
    middle_0 0.537, middle_1 0.687, index_0 0.798, index_1 0.918`（稳定 5 s）；
    合手前/后/保持后 7 指全 `mode=1, motorstate=0`，**无 thumb fault**；
    `EXECUTE_OK` 在保持完成后打印。
  - 用户目视确认：**“夹住了，保持稳定”**（首次确认的稳定夹持；本次仍无抬升）。
  - 回位：`--release-hand` 开手（err 0.06）→ retrace 成功 → `return_right_arm.sh`
    **exit 0**；右臂 rest **9.1 mrad**、手回闭合 rest；`home_hands` 通过；
    preflight 无 blocker；栈停、视频恢复；右臂 52 °C。
- 触觉：合手/保持窗口（21:51–21:52）**无明显压力变化**（所有相关通道 <100
  counts）；在 21:49:07（wind-up 初、手还在 rest 附近）`module 7` 出现一次
  异常跳变（多个恒 30000 通道瞬间到 340k–426k、`lost` +1410，随后恢复，q 无
  变化），更像该模块传感器/遥测瞬时异常，不是接触。**触觉仍不能作为夹持
  判据**；module 7 异常待后续单独排查。
- 现场记录：本次 execute 的 `current_hands/current_pose` 已刷新；失败回位脚本
  刷新 `right_return_*`；当前 `tools/fixtures/moveit_plan_staged.json` 是本次
  计划 `9bd7551db555`（瓶位已可能被推近，下次必须重新 prepare）。

**证据**：`log/g1_agent/evidence_2026-12-21_hybrid_grasp2_confirmed/`
（plan/scene/preview/live_session/execute.log/prepare.log/触觉）；
run `log/runs/20261221T124843Z-grasp_execute-126040-f1993b`。

---

## I-61｜减少接近检查点（`--forward-stage-checkpoints`）：4 个前向阶段点替代逐段端点；真机接近 62.6 s（-30 s），下探前 live scene 超时中止并自动回位

**2026-12-22 13:18–13:45（亚洲/东京）**

- **用户要求**：检查点少一点，让整个动作执行时间短一点。21:51 标准混合
  （I-60）接近 13 个固定检查点、19 个臂段 / 92.8 s，其中每个检查点都要一次
  OMPL 重规划与场景刷新，约 3 s/次保持；实际运动只有约 48 s。
- **实现（默认行为不变，opt-in）**：
  - `live_plan.extract_recipe` 增加从计划 `target.forward_stage_q` /
    `forward_stage_labels` 提取前向阶段点（wind-up、forward lift、rise above
    table；第 4 腿终点为 `q_pre`），并要求每个阶段点与已保存接近路径
    （任一段端点或 `q_pre`）相差 ≤50 mrad，拒绝路径外的新目标。
  - `live_grasp.forward_stage_recipe` 只保留“阶段点 + `q_pre`”；新增
    `run_live_grasp --forward-stage-checkpoints` 与
    `grasp_session execute --forward-stage-checkpoints`（与
    `--direct-approach` 互斥）。`execute` 会打印
    `approach checkpoints: 12 saved -> 4 forward-stage checkpoints (...)`；
    runner 日志打印 4 个检查点及阶段标签。
  - **未放宽任何门禁**：每个阶段仍由 live runner 从实测状态 OMPL 重规划，
    每个规划仍按 ≤0.45 rad / ≤8 s 切片；每片前仍刷新 live scene、检查
    start、应用 200/180/150 mm guard 阶梯；`MotionGuard`、连续桌隙、温度、
    手电机监控全部不变。
- **离线验证**：全仓 **783 passed**（含新增检查点/超时测试）；
  `g1_moveit` 已重建。用 `20 attempts / 10 s per leg`（与 live runner 默认
  一致）离线规划 4 条前向腿：旧场景（21:51 夹具、`side_up=0.18`）planner
  20.1 s 完成全部 4 腿，approach 35.14 s / 13 片；新场景（13:27 夹具、
  `side_up=0.20`）planner 22.0 s，approach 35.71 s / 12 片；新场景在
  `prepare` 的 200/120 预算下为 32.09 s / 12 片。说明 4 个阶段检查点不是把
  规划难度堆到 live 超时。
- **新场景/计划（2026-12-22 13:27:09 测量，13:28:22 计划）**：
  - 瓶心 `(0.43073, 0.04988)`，较 21:46 的 `(0.3581,-0.0362)` 移动约
    **113 mm**（更靠前、更靠左）；桌面 z `-0.02876`（21:46 为 `-0.03462`）。
  - `side_up=0.20`（IK 成功，未用 0.18）；200 mm approach guard；grasp
    height 11.5 cm；`q_pre=[-1.272,-0.701,0.410,0.457,1.451,1.079,-0.725]`、
    `q_g=[-0.983,0.017,0.691,1.002,0.957,0.264,-0.595]`；计划
    `29384bf006a6`；approach 12 段 / 32.09 s，descent 3 段 / 9.49 s；MuJoCo
    抬升 73.0 mm、tilt 19.8°、三指接触（index_1/middle_1/thumb_2）、最大
    穿透 0.8 mm。
  - 4 个检查点：`wind-up=[0.66,-1.37,0.09,0.45,0.02,-0.54,0.18]` →
    `forward lift=[0.028,-0.014,0.365,-0.117,-0.192,-0.792,0.016]` →
    `rise=[-0.379,0.098,0.230,0.146,-0.193,-0.466,-0.013]` → `q_pre`。
- **真机执行（用户确认 4 检查点 + `--handover-rest-tolerance 0.14`）**：
  run `log/runs/20261222T043027Z-grasp_execute-13053-53d5e3`，
  13:30:27–13:33:30。
  - 启动前：双臂健康（右 43 °C / 左 42 °C，mode=1、motorstate=0）；右腕
    roll boot rest 偏置 125.6 mrad、左腕 103.8 mrad；按 AGENTS/清单约定显式
    用 `--handover-rest-tolerance 0.14`（非 I-26）；右手闭合 rest 健康；
    `g1_arm_example`/`video_hub_pc4` 由 execute 切换，live scene protocol 2
    代码哈希通过。
  - 栈启动、右肘 0.1 rad 自检（去/回 `error_code=0`）通过。
  - **接近：11 臂段 / 62.6 s wall**（21:51 为 19 段 / 92.8 s；4 个检查点替代
    13 个，节省约 30 s）。顺序：checkpoint 1/4（3 片）→ 2/4（3 片）→ 3/4
    （1 片）→ `q_pre`（4 片）；每片 `error_code=0`；`q_pre` 残差 40.5 mrad；
    右臂峰值 59 °C（predescent 63 °C）/左 40 °C；MotionGuard 最大跟踪
    0.056 rad、速度 0.362 rad/s、|tau| 10.5 N·m。
  - 张手成功（`err 0.06 rad`）；`descent_side` 两片成功（右侧 140 mm 低位，
    table tilt 2.54–2.57°、bottle dxy 10.8–11.5 mm；有界修正
    xy −8.1/+7.2 mm、dz +15.7 mm；整条 Cartesian 侧向路径到达，末端关节
    误差 7.6 mrad）。
  - **随后在 `descent pre-plan` 的 live scene 请求 5 s 超时中止**：
    `LiveGraspError: live scene (descent pre-plan): live scene service
    unreachable: timed out`。**未执行主下探、未合手、未夹持、未接触确认**。
    服务进程当时仍在（cleanup 的 `/shutdown` 成功），`/home/unitree/live_scene_server.log`
    只有启动行，无服务端错误日志。
  - **自动回位成功**：`failure_recovery --json --release-hand
    --return-attempts 2` → `return_right_arm.sh` exit 0（曾到 side-low、非
    rest，回位后 rest 9.8 mrad）；随后栈停、live scene 停、视频恢复；右臂
    44 °C / 左 41 °C、手无故障、无需断电。
- **超时根因分析/缓解（部分推断，无服务端耗时日志）**：
  - `prepare` 的 live scene 客户端超时是 20 s，而 `run_live_grasp` 默认是
    **5 s**。机器人 rest 下实测：5 帧 `/scene` 请求 1.03–1.36 s；两个并发
    5 帧请求 2.11/1.14 s（相机锁串行）。
  - 每个臂段运动期间 `LiveSceneWatcher` 持续以 5 帧轮询（interval 0.2 s，
    `stop()` 只 join 0.3 s，在途请求可继续）；动作结束后紧接着的 pre-plan
    请求可能排队在 watcher 的在途请求后；侧低位手/臂遮挡橙盖时测量更慢，
    排队 + 两次测量超过 5 s 客户端超时。这与 I-24 的“慢 RANSAC/5 s 超时”
    同类，但不能仅凭现有日志断定这一次一定是服务端慢还是相机瞬时停顿。
  - **缓解（已实现、离线测试）**：① `execute --scene-timeout`（2–30 s，
    默认 5.0，转发给 `run_live_grasp --scene-timeout`；不放松任何场景门禁）；
    ② `refresh_scene` 对“live scene service unreachable: timed out”允许
    **一次**重试（第二次超时仍失败；connection refused、anchor 遮挡、
    桌面/瓶心漂移的既有语义不变；`anchor_retries=0` 时不重试）。全仓
    **783 passed**、`g1_moveit` 已重建。下次建议显式
    `--scene-timeout 10`。
  - 另修复 `test_gravity`：新 `q_pre`/rest 姿态下 waist roll 重力反力
    变为小而正（13:27 计划 -7.03 pitch / +0.34 roll；旧断言要求 |roll|>0.8
    已过时）；改为断言 pitch 大负、roll 在 clamp 内。测试只改断言，不改
    控制行为。
- **当前阻塞（约 13:40 起，尚未完成重试）**：控制 PC 有线网卡 `enp7s0f1`
  为 DOWN/NO-CARRIER，`192.168.123.164` ping/SSH 不可达，Wi-Fi 默认地址
  也不可达。离线前最后已知状态：栈停、右臂 rest 9.8 mrad、右 44 °C/左
  41 °C、健康、`g1_arm_example off`、`video_hub_pc4 off`（相机交给 live
  scene 服务且服务在跑）、`ai_sport on`。需要用户检查 G1 电源/电量/网线
  （或控制 PC 网卡）；上线后先只读查健康与服务，若重启过或场景过期则重新
  让出相机 → `prepare` → 展示数字并重新确认；重试用
  `--forward-stage-checkpoints --scene-timeout 10`（必要时
  `--handover-rest-tolerance 0.14`）。
- **结论**：4 个前向阶段检查点的接近方案**已在真机验证有效**（62.6 s，
  比 21:51 的 92.8 s 少约 30 s，右臂峰值 59 °C），但本次**未完成抓取**；
  完整 `descent → close → hold → release/retrace` 仍需在机器人恢复后重试。

**证据**：`log/g1_agent/evidence_2026-12-22_reduced_checkpoints/`
（plan/scene/preview/live_session/predescent/events/execute.log/prepare.log/
offline_reduced_checkpoints.log）；
run `log/runs/20261222T043027Z-grasp_execute-13053-53d5e3`；
离线规划日志 `log/g1_agent/offline_reduced_checkpoints_2026-12-22.log`。

---

## I-62｜4 检查点接近到达 q_pre，但前向 pre-grasp 分支翻转导致横移轨迹畸形并触发右肩 roll 跟踪保护

**时间**：2026-12-23 19:50–20:01（机器人重启后首次测试）。
**结果**：接近 11 臂段 / 62.2 s 成功，`descent_side` 成功；横移 `descent`
第 1 段约 1.9 s 时触发 MotionGuard（右肩 roll tracking 0.238 rad > 0.200），
**未合手、未夹持**；自动回位成功。

- **开机/只读体检（19:50–19:51）**：机器人开机约 4 分钟，电量 **74%**（SoH
  94%），双臂健康（左 38 °C / 右 42 °C）、7 指 `mode=1/motorstate=0`、无
  fault，右手闭合 rest 误差 0.021 rad；`ai_sport on`、`g1_arm_example on`、
  `video_hub_pc4 on`、栈停。右腕 roll boot rest 偏置 **104.5 mrad**
  （> 0.10 默认门禁，与 12-22 的 125.6 mrad 同类）；用户目视确认右臂自然
  rest 后按约定用 `--handover-rest-tolerance 0.14`（≤0.20）。
- **第一次测量（19:52）**：瓶心 `(0.51777, 0.02759)`，比 12-22 的
  `(0.43073, 0.04988)` 远 **89.8 mm**；抓取目标距右肩 **564.5 mm**，超过
  右臂最大可达 **541.2 mm**；离线 100 起点 IK 最佳残差 62.3 mm，腰 yaw
  +0.3 rad 仍差 23.8 mm。规划失败，**未发任何手臂/手爪命令**；请用户把瓶子
  朝机器人挪约 8–10 cm。
- **第二次测量/计划（19:55–19:56）**：瓶心 `(0.43235, 0.01836)`（移动
  85.9 mm）；桌面 z@瓶心 `-0.03684 m`，桌 guard 20 mm（x≥0.2733），
  approach guard 200 mm，抓取高度 11.5 cm；目标 `[0.4254, -0.0279,
  0.0779]`；`q_pre=[-1.383,0.025,-0.785,0.415,-1.322,1.143,0.920]`、
  `q_g=[-1.004,0.465,-1.021,0.806,-0.901,0.346,-0.001]`；计划
  `355070da47c41357`；approach 11 段 / 31.82 s、descent 3 段 / 9.31 s；
  MuJoCo 抬升 76.1 mm、tilt 19.9°、三指接触、最大穿透 0.8 mm。用户确认后
  19:57 执行。
- **执行（run `20261223T105736Z-grasp_execute-9684-f7e396`）**：
  - 右肘 0.1 rad 自检通过；接近 **11 臂段 / 62.2 s wall**（4 检查点：
    3+3+1+4 片），`q_pre` 残差 **48.9 mrad**，右臂峰值 **65 °C** / 左 40 °C；
    MotionGuard 接近阶段最大跟踪 0.059 rad。
  - 张手成功（err 0.05 rad）；`descent_side` 2 段（3.30 s + 1.53 s）成功，
    tracking 峰值 0.026/0.021 rad，桌面 tilt 2.70–2.81°、dz 修正
    +19.4/+19.0 mm、瓶心 dxy 8.8–8.9 mm（`axis_source=orange_cap`）；
    但 `descent_side` 结束残差 **38.9 mrad**（21:51 为 10.1 mrad、12-22
    为 7.6 mrad），手实际停在 `[0.4238,-0.1766,0.1098]`，比 side-low 目标
    高约 12 mm、右偏约 14 mm。
  - `descent` 重规划 **187 点 / 6 段**，第 1 段 45 点 / 4.40 s（wrist yaw
    0.445 rad）；动作约 1.9 s 时
    `SAFETY STOP (tracking): tracking error 0.238 rad at
    right_shoulder_roll_joint exceeds 0.200 rad for 0.30 s`，立即取消；
    **未合手、未夹持**。
  - 自动回位成功：`failure_recovery --release-hand --return-attempts 2`
    → `return_right_arm.sh` exit 0，rest **8.5 mrad**；栈停、live scene
    停、视频恢复；右 44 °C / 左 41 °C、手无故障、无需断电。
- **事后测量（20:20）**：瓶心 `(0.42929, 0.00082)`，比 19:55 又移
  **17.8 mm**（y −17.5 mm、x −3.0 mm）；三个拟合（orange_cap / body /
  free）一致。很可能是张手横移/自动回位时碰到瓶身；无法仅凭日志区分
  接触与跟踪问题，但**离线 MuJoCo 用实测起点到 live 目标的直线路径没有
  测到手指碰瓶**。
- **根因（分支翻转 + nullspace 跳变）**：
  - 21:17/21:51 成功与 12-22 计划的 `q_pre`/`q_g` 都在“肩 roll 负、腕 roll 正”
    分支（21:51：`q_pre` 肩 −0.785 / 腕 +1.332；`q_g` 肩 −0.227 / 腕
    +0.660；12-22：`q_pre` 肩 −0.701 / 腕 +1.451；`q_g` 肩 +0.017 / 腕
    +0.957）。
  - 本次前向 pre-grasp IK 搜索的 `comfort = margin − 0.20·|肩 roll −
    当前 rest|` 只看肩 roll 是否靠近 rest，选中的 `random_55`（comfort
    0.426：肩 roll +0.025、腕 roll **−1.322**）压过了几乎等同 12-22 成功
    分支的 `random_34`（comfort 0.400：`q_pre=[-1.258,-0.833,0.514,0.480,
    1.446,1.013,-0.546]`，肩 roll −0.833、腕 roll +1.446），差距仅 0.026。
  - 由 12-15 源计划 `q_g` 种子解出的初始目标 IK 仍是成功系
    `[-1.033,-0.197,1.170,0.910,1.449,0.108,-0.596]`；但从 `random_55`
    出发的张手 Cartesian 下探终点落到另一个 7-DoF nullspace，与初始
    `q_g` 相差 **2.350 rad**（成功三次 0.499 / 0.790 / 0.867 rad），规划器
    按 `--accept-descent-nullspace` 接受并用该终点覆盖 `q_g`。
  - 于是 live `descent_side` 也停在翻转分支
    `[-0.9024,0.1742,-0.9588,0.4543,-0.9697,0.5411,0.5439]`（21:51 为
    `[-0.2423,-0.6481,0.0744,-0.0375,0.7755,0.7506,-0.2016]`），横移需要
    大幅重排腕 yaw/肩 roll，路径变长到 187 点 / 6 段（21:51 为 39 点 /
    2 段）；叠加 live 桌面 tilt 2.79° → 目标被抬高 +19.0 mm，最终在肩 roll
    跟踪上超限。
  - 结论：**不是 4 检查点方案本身失效**（接近 62.2 s 正常）；是分支选择
    评分缺少腕/肩 yaw 连续性，导致抓取分支翻转、下探路径畸形。
- **证据**：`log/g1_agent/evidence_2026-12-23_branch_flip/`（plan/scene/
  preview/live_session/predescent/events/execute.log/prepare.log/stack.log/
  offline_prepare_plan.log）；run
  `log/runs/20261223T105736Z-grasp_execute-9684-f7e396`。

---

## I-63｜修复分支选择 + 下探 nullspace 守卫：4 检查点方案 20:24 完整抓取成功（`EXECUTE_OK`，用户确认夹稳）

**时间**：2026-12-23 20:17–20:26。
**改进（按 21:51/12-22 成功经验）**：

- `src/g1_moveit/grasp_offsets.py` 新增 `forward_branch_comfort()`：在原有
  `margin − 0.20·|肩 roll − rest|` 上，加入与初始目标 IK `q_g` 的连续性
  惩罚 `−0.20·|腕 roll − q_g 腕 roll| − 0.10·|肩 yaw − q_g 肩 yaw|`。
  它只改变候选排序，不改关节限位、碰撞检查、桌面 guard 或分段限值。
  用 19:55 的候选复算：翻转 `random_55` 从 0.426 降到 **−0.324**；成功系
  `random_34` 从 0.400 升到 **0.334**，被选中。
- `tools/moveit_plan_staged.py` 新增 `--max-descent-nullspace-dev`（默认
  **1.2 rad**）：张手 Cartesian 终点与初始 `q_g` 的最大关节偏差超过该值
  即拒绝，不再接受像 2.35 rad 这样的分支跳变；成功三次为 0.50–0.87 rad。
  计划 `validation` 同时记录 `descent_endpoint_nullspace_dev_rad`、
  `forward_pre_grasp_branch_seed` 等字段，便于审计。
- 新增单测（[test_grasp_offsets.py](../src/g1_moveit/test/test_grasp_offsets.py)），
  全仓 **785 passed**；`g1_moveit` 已 `colcon build --packages-select
  g1_moveit` 重建。
- 离线验证（20:17，使用当前姿态 + 19:55 场景）：`random_34` 被选中，
  Cartesian 终点偏差 **0.424 rad**，descent 3 段，MuJoCo 抬升 72.9 mm /
  tilt 18.9°。

**现场 prepare（20:20–20:22）**：

- 相机让给 live scene；重测瓶心 **`(0.42929, 0.00082)`**（比 19:55 移
  17.8 mm），桌面 z@瓶心 `-0.03483 m`，桌 guard 20 mm（x≥0.2703），
  approach guard 200 mm，抓取高度 11.5 cm。
- 目标 `[0.4220, -0.0453, 0.0799]`；side-low `[0.4220, -0.1853,
  0.0799]`。
- `q_pre=[-1.247,-0.888,0.506,0.482,1.419,1.031,-0.471]`（肩 roll −0.888、
  腕 roll **+1.419**）；
  `q_g=[-0.870,-0.210,0.736,0.751,1.031,0.318,-0.577]`（肩 roll −0.210、
  腕 roll **+1.031**、腕 pitch +0.318、腕 yaw −0.577）；与 21:51 的
  `q_g=[-0.353,-0.227,0.319,-0.054,0.660,0.783,-0.612]` 和 12-22 的
  `[-0.983,0.017,0.691,1.002,0.957,0.264,-0.595]` 同族。
- 计划 **`280149fd2f03280e`**；selected branch `random_34`（score 0.343、
  limit margin 0.554）；Cartesian 终点偏差 **0.431 rad**；descent 3 段 /
  9.12 s；approach 11 段 / 30.78 s；MuJoCo 抬升 **72.8 mm**、tilt 18.3°、
  三指接触（index_1/middle_1/thumb_2）、最大穿透 0.8 mm。
- 用户确认时状态：电量 57%、右臂 rest 7.8 mrad（默认 0.10 容差即通过，
  不需要 0.14）、手无故障、左 43 °C / 右 46 °C；preflight 无 blocker。

**真机执行（20:23–20:26，run `20261223T112328Z-grasp_execute-19042-823b5f`）**：

- 右肘 0.1 rad 自检通过（`+0.9816 -> +0.8816` 并返回）。
- 接近：**11 臂段 / 59.6 s wall**（4 检查点；比失败版 62.2 s 略快，比
  21:51 的 92.8 s 少约 33 s）；`q_pre` 残差 **43.0 mrad**；右臂峰值
  **65 °C** / 左 44 °C；接近阶段 MotionGuard 最大跟踪 0.058 rad。
- 张手成功；`descent_side` 2 段（3.40 s + 1.57 s），tracking 峰值
  0.026 / 0.021 rad，终点误差 9.6 mrad；桌面 tilt 2.71°/2.60°、dz 修正
  +16.2/+15.8 mm。
- 横移 `descent`：**39 点 / 1 段 / 3.72 s**，tracking 峰值 **0.047 rad**，
  终点误差 33.0 mrad；tilt 2.64°、dz +16.4 mm、xy (−7.7, +6.9) mm。
  **对比失败版：187 点 / 6 段，第一段 1.9 s 时 tracking 0.238 rad 被停。**
- 合手：`grasped: fingers stalled 0.35 rad short of the closed pose; backing
  off to contact + 0.25 rad preload`（与 21:51 相同）；5 s 保持期 7 指全
  `mode=1/motorstate=0`、无 fault；**`EXECUTE_OK`**。
- **用户目视确认“看到了，夹住稳定”**。
- 开手释放 + 原路 retrace 回 rest：右臂 rest **8.6 mrad**；栈停、live
  scene 停、视频恢复；post preflight **无 blocker**；右 48 °C / 左 44 °C、
  手无故障、电量 54%。

**对比与结论**

| 项 | 19:57 失败（I-62） | 20:24 成功（I-63） |
|---|---|---|
| pre-grasp 分支 | random_55（腕 roll −1.322） | **random_34（腕 roll +1.419）** |
| `q_g` 肩 roll / 腕 roll | +0.465 / −0.901 | **−0.210 / +1.031** |
| 下探终点 nullspace 偏差 | 2.350 rad | **0.431 rad** |
| 横移段数 / 点数 | 6 段 / 187 点 | **1 段 / 39 点** |
| 横移 tracking 峰值 | 0.238 rad → 停止 | **0.047 rad** |
| 合手 / 5 s 保持 | 未到合手 | **grasped；7 指健康；EXECUTE_OK** |

- 结论：**4 检查点方案 + 混合侧向低位抓取在成功分支上完整跑通**；
  I-62 的失败来自 pre-grasp 分支翻转（腕 roll 反号）+ 2.35 rad nullspace
  跳变。分支连续性评分 + 1.2 rad 守卫使计划回到成功系。
- 本次仍是合手 + 5 s 保持后**开手释放并回 rest，没有抬升/搬运**；
  live 桌面 tilt 仍为 2.6–2.8°、dz +16 mm，成功系下可正常完成，暂不需要
  关闭目标修正。

**证据**：`log/g1_agent/evidence_2026-12-23_branch_fix_confirmed/`
（plan/scene/preview/current_pose/current_hands/live_session/predescent/
events/execute.log/prepare.log/offline_branch_fix.log/mujoco_branch_fix.log/
stack.log）；run `log/runs/20261223T112328Z-grasp_execute-19042-823b5f`；
失败对照 `log/g1_agent/evidence_2026-12-23_branch_flip/`。

---

## I-64｜合手把瓶子推走：分阶段合手（拇指延后 1.0 s）+ `close_thumb_delay` 启动类型 bug

**时间**：2026-12-23 20:38–21:36。

**现象**
新瓶位 `(0.44949, -0.08101)` 的 20:38 真机（run
`20261223T113824Z-grasp_execute-25654-4ebe3e`）接近/下探都正常，但合手报
`closed without contact (err 0.06 rad)`；用户确认**手合上时把瓶子推走了**。
事后重测瓶心 `(0.4972, -0.0688)`（+48 mm，已超出当前可达范围）。

**根因**
同时合手时，拇指在瓶子后侧、食指/中指在瓶身外侧；三指同时向中心收拢，
瓶子还自由站在桌上、没有任何一侧先形成止挡，推力把瓶子推离。计划、手电机
和接触检测本身都没有故障——失败点是**合手顺序**。

**修复（I-64 分阶段合手）**
- `src/g1_moveit/hand_bridge.py`：新增 `THUMB_JOINTS=(0, 1, 2)`、
  `close_stage_pending()`、`stage_close_command()`；新参数
  `close_thumb_delay`（0–2 s，默认 0 = 保持旧的同时合手）：前
  `close_thumb_delay` 秒只让食指/中指（FINGERS 3–6）按原 0.5 rad/s 合，
  拇指保持当前命令值；延迟窗口内不判 `stalled`/`grasped`，窗口结束后
  照常执行接触限力 `close_max_lead`、回退预压 `grasp_hold_preload`、stall
  判定和手故障监控；合手预算时间加延迟；日志打印 `(thumb delayed X.XXs)`。
- 三个 launch（`g1.launch.py` / `g1_moveit.launch.py` / `g1_real.launch.py`）
  新增 `hand_close_thumb_delay`（默认 `0.0`）并转发为
  `-p close_thumb_delay:=...`。
- `tools/grasp_session.py execute` 新增 `--close-thumb-delay`（0–2 s）
  并转发 `hand_close_thumb_delay:=...`；`tools/mujoco_view_staged.py` 新增
  `--close-thumb-delay`，可在仿真里查看分阶段合手。
- 离线 MuJoCo 对比（h=0.10、旧 0.4293 瓶位，回放脚本）：
  同时合手 close tilt 18.7° / lift tilt 22.6° / rise 76.0 mm；
  拇指延后 **1.0 s**：12.8° / 17.5° / 72.3 mm；
  1.5 s：8.3° / 13.0° / 64.3 mm。选 1.0 s。
- 新增测试：`test_hand_bridge.py`（延迟中拇指不动/到期跟随/负值拒绝、
  参数声明）、`test_grasp_session_policy.py`（flag/边界/launch 浮点格式）。

**启动类型 bug（同日 21:30，首次 15° 执行）**
- 第一次执行（run `20261223T123038Z-grasp_execute-44464-460824`）：栈启动、
  右肘 0.1 rad 自检通过后，`run_live_grasp` 报
  `/g1_hand/right/grip is unavailable`。栈日志：
  `hand_bridge` 因
  `rclpy.exceptions.InvalidParameterTypeException: Trying to set parameter
  'close_thumb_delay' to '1' of type 'INTEGER', expecting type 'DOUBLE'`
  退出。
- 根因：`execute` 用 `:g` 把 1.0 格式化成 `1`，被 ROS 2 当整数；而
  `close_thumb_delay` 声明为 DOUBLE。**没有发生接近动作**；failure recovery
  确认右臂仍在 rest、栈停、视频恢复。
- 修复：`hand_bridge` 用
  `ParameterDescriptor(dynamic_typing=True)` 声明 `close_thumb_delay`（手动
  `-p close_thumb_delay:=1` 也不会崩）；`execute` 用
  `close_thumb_delay_launch_arg()` 传 `1.00`（保留小数点）。两者都有测试。

**修复后真机（21:32–21:36，run `20261223T123249Z-grasp_execute-45682-e25def`）**
- 场景：瓶心 `(0.37974, -0.01926)`，h=0.10、手掌倾角 15°（I-65）、
  `side_right 0.14`、前向 + 侧向接近、拇指延后 1.0 s。
- 接近 11 臂段 / **61.5 s**、右臂峰值 56 °C；`descent_side` 2 段 +
  `descent` 1 段（3.10 + 3.22 + 3.29 s），tracking 0.027–0.031 rad、
  落点误差 8.1 / 18.7 mrad；live 修正目标
  `[0.3679, -0.0595, 0.0771]`（dz +13.9 mm）。
- 合手：手日志 `right: closing ... (thumb delayed 1.00s)` →
  `grasped: fingers stalled 0.35 rad short of the closed pose; backing off
  to contact + 0.25 rad preload`；5 s 保持 7 指全健康；`EXECUTE_OK`；
  开手释放 + 同栈回 rest 11.7 mrad；右 50 / 44 °C；栈停、视频恢复、
  preflight 无 blocker。
- **用户反馈**：夹住了，但“好像没有夹正，就是把瓶子给夹正起来”，手仍斜着
  桌面 → 推动 I-65/I-66。

**证据**：`log/g1_agent/evidence_2026-12-23_tilt15_staged_close/`（首次
启动失败 + 重试 run、execute/prepare log、15° 计划、MuJoCo staged-close
log）；`evidence_2026-12-23_new_bottle_miss/`（20:38 推走失败）；
`log/g1_agent/mujoco_tilt15_newpos_close_delay1.log`。

---

## I-65｜手掌倾角可调 `--approach-down-deg`（15° 真机夹住但手仍斜）

**时间**：2026-12-23 21:00–21:36（与 I-64 同批）。

**背景**
用户要求“手掌不要太倾斜、抓瓶子更正”，并发了手从右侧包住瓶身、手腕水平的
照片。原 `grasp_pose()` 固定 30° 下倾（`z_g = (cos30°, 0, -sin30°)`）；倾角越大，
食指/中指连线相对瓶轴越斜。

**改动**
- `tools/mujoco_bottle.py grasp_pose(..., approach_down_deg=None)`：只旋转
  手掌朝向，抓取目标位置仍为“瓶心 + 抓高 + `TARGET_DY`”，**位置不变**；
  允许 0–60°（planner 限 0–30°）。
- `tools/moveit_plan_staged.py --approach-down-deg`（默认 30，范围 [0, 30]），
  写入 plan `target.approach_down_deg`；`tools/grasp_session.py prepare
  --approach-down-deg` 透传、preview 记录、`_print_plan` 打印
  `palm approach down: X deg`。
- 新增 `tools/test/test_approach_down.py`：目标不变、`R` 的 z 轴倾角、
  pinch 轴保持 +Y、正交性、越界拒绝；session flag/边界测试。

**离线比较**（20:24 成功瓶位 `(0.42929, 0.00082)`、h=0.10、side_right 0.14、
前向+侧向、同时合手回放；只用于相对比较）：

| 倾角 | 分支 | end_dev | 接近 / 下探 | MuJoCo 抬升 / 最终 tilt |
|---|---|---|---|---|
| 30° | random_34 | 0.437 | 31.0 / 9.4 s | 72.1 mm / 17.0° |
| 20° | random_128 | 0.503 | 30.1 / 10.1 s | 68.4 mm / 14.7° |
| **15°** | random_117 | 0.714 | 30.2 / 11.1 s | 65.7 mm / 12.6° |
| 10° | random_136 | 0.672 | 29.1 / 12.9 s | 63.3 mm / 10.2° |

5°、0° 的 `q_g` IK 失败（6.1 / 15.6 mm）→ 当时 10° 是实用下限，选更稳的 15°。

**真机结果**
21:32–21:36 的 15°/h=0.10 真机跑通（详见 I-64）：`EXECUTE_OK`、夹住、5 s
保持健康；但用户看完反馈“没夹正、手掌斜着桌子”。说明 15° 只是“更直”，
还不是“与瓶子平行”；真正满足要求的是 `0°`（I-66），而 `0°` 在旧瓶位
`x≈0.43 m` 时 IK 够不到，需要瓶位更近（`x≲0.39 m`）。

**证据**：`log/g1_agent/plan_tilt{10,15,20}_h0100.json`；
`prepare_2026-12-23_tilt15_newpos.log`；
`evidence_2026-12-23_tilt15_staged_close/`；
`mujoco_tilt15_newpos_close_delay1.log`。

---

## I-66｜0° 竖直手掌 + 8.5 cm 低抓高：两次真机成功（用户确认并录像）

**时间**：2026-12-24 13:56–14:30。

**动机**
I-64/I-65 的 15°/10.0 cm 夹住了，但用户反馈“没夹正，手斜着桌子”，要求
“手跟瓶子最好平行、再往下移动一点”。`approach_down=0°` 时食指/中指的展开轴
竖直、与瓶轴平行；同时把抓高降到 8.5 cm 后，食指/中指/拇指的接触高度约为
**113 / 56 / 86 mm**（直筒瓶身到 115 mm），两指都落在直筒上；而 10.0 cm 时
食指在 128 mm，已经到瓶肩/颈部（倾斜和夹不正的来源之一）。

**改动**
- 抓高允许范围 `[0.10, 0.13]` → **`[0.08, 0.13]` m**，但 **`h < 0.10 m`
  必须配合 `--approach-down-deg <= 5`**（planner 与 session 双重拒绝；
  0.10 m 仍是默认值）。原因：0° 时手指水平伸出，张开的手相对桌面的间隙
  随抓高降低得更慢——h=0.10 开手间隙 55.8 mm（15° 时 39.5 mm）；h=0.085
  开/合手 40.8 / 43.1 mm；h=0.08 时侧向 waypoint IK 失败（2.8 mm）。
- 低位可达边界（0° / h=0.085）：瓶位 x=0.39 时 `q_g` IK 0.08 mm；
  x=0.395 → 0.99 mm，x=0.40 → 3.9 mm，x=0.427 → **20.6 mm（不可达）**。
  即“竖直手掌 + 低抓高”需要瓶子在 x≲0.39 m；瓶位太远时只能斜着抓或
  把瓶子挪近。2026-12-24 第一次 live 测量就是 `(0.4271, -0.0107)`，
  规划失败后请用户把瓶子挪近 5 cm 到 `(0.3789, 0.0036)` 才通过。
- 新增/更新测试：`test_approach_down.py`（0° 时手指展开轴竖直、与瓶轴平行）、
  `test_grasp_session_policy.py`（低位必须 0–5°、范围）、
  `test_grasp_session_prepare_candidates.py`（0.085 与 0.00 透传）。
- 同批框架改进（见“框架整理”提交）：`mujoco_play_staged.py
  --close-thumb-delay` 使 `prepare --sim-verify` 能预演分阶段合手；
  `prepare --close-thumb-delay` 记录到 preview，`execute` 省略该 flag 时继承
  preview 值（显式不同值会告警）。

**真机两次（均 `EXECUTE_OK`）**

| 项 | Run 1（14:20） | Run 2（14:28，用户录像） |
|---|---|---|
| live 瓶心 | `(0.37893, 0.00362)` | `(0.38121, 0.01623)`（上次释放后 +y 偏 13 mm，重测） |
| 目标 `[x,y,z]` | `[0.3722, -0.0427, 0.0523]` | `[0.3752, -0.0298, 0.0514]` |
| `q_pre` | `[-0.451,-0.790,0.143,-0.248,0.958,0.507,-0.456]` | `[-0.514,-0.877,0.319,-0.232,1.065,0.376,-0.567]` |
| `q_g` | `[-0.485,0.049,0.474,1.047,0.255,-0.583,-0.434]` | `[-0.598,0.105,0.602,1.279,0.396,-0.710,-0.461]` |
| 接近 | 10 段 / **59.0 s**，右臂峰值 47 °C | 10 段 / **55.8 s**，右臂峰值 49 °C |
| 下探 | 侧 3 段 + 横 1 段（3.1+3.2+2.2+3.5 s） | 侧 3 段 + 横 1 段（3.2+3.1+1.3+3.6 s） |
| 下探 tracking / 落点 | 0.018–0.032 rad；18.9 / 28.2 mrad | 0.020–0.033 rad；16.5 / 20.8 mrad |
| live 目标修正 | `[0.3695,-0.0382,0.0598]`（dz +7.5 mm） | `[0.3661,-0.0228,0.0624]`（dz +11 mm） |
| 合手 | `thumb delayed 1.00s`；stalled 0.35 rad short；+0.25 preload；5 s 保持 7 指健康 | 同左 |
| 收尾 | 开手释放 + 回 rest **9.5 mrad**；39/42 °C | 开手释放 + 回 rest **9.1 mrad**；40/44 °C |
| MuJoCo `--sim-verify` | 三指接触、无桌面接触；最终 tilt 4.6°、rise 59.7 mm | 同左；tilt 3.9°、rise 59.9 mm |

- 两次都由同一套参数：`prepare --sim-verify --forward-approach
  --side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0.0
  --grasp-height-above-table 0.085 --approach-down-deg 0`，`execute` 均带
  `--close-thumb-delay 1.0`。**两次 prepare 都早于 `prepare --close-thumb-delay`
  的加入**，所以当次 `--sim-verify` 回放的是同时合手；加入后同一计划用
  `mujoco_play_staged.py --close-thumb-delay 1.0` 回放为 closed 瓶底 +2.5 mm、
  最终 rise 55.0 mm / tilt 5.6°（分阶段合手窗口内先食/中指接触、后拇指接触）。
- 用户反馈：Run 1 后“可以的”；Run 2 录像后“可以的，还不错”。
- 现在仍**只抓不抬升**；合手保持 5 s 后开手释放、同栈回 rest。

**证据**：`log/g1_agent/evidence_2026-12-24_upright_low_grasp/`（两次 run、
execute/prepare log、0°/8.5/9.0/10.0 cm 计划、旧 15° vs 新 0° 对比图、
`NOTES.md`）；run `20261224T052003Z-grasp_execute-189853-b9a6bc`（14:20）、
`20261224T052725Z-grasp_execute-193509-eb0253`（14:28）。

---

## I-67｜腿部原地踏步暴走：整栈并发接入 domain 0 触发 `ai_sport` 联动（2026-12-26）

**日期** 2026-12-26　**严重度** 高（真机失控，用户两次主动断电）

**现象**
按硬规则关 `g1_arm_example`、启真机栈准备接管手臂时，机器人腿部突然原地踏步
暴走，用户看到腿动后主动断电。两次（15:47、16:15）模式一致：启栈后约 6–8 s
起踏步，左右髋/膝反相摆动，膝偏差最大 1.348 rad、腿角速度 28.97 rad/s、
IMU gyro 7.81 rad/s，`mode_machine` 全程 5。断电是处置结果，不是原因。

**根因**
触发条件是 `run_g1_moveit.sh start` 一次性把整栈 5 个节点并发接入 DDS domain 0，
触动机器人端 `ai_sport`/DDS 层的联动而进入原地踏步；**不是我方下发运动命令**
（全仓无 locomotion/sport 发布者，`g1_trajectory` 复现时 `0 frames sent so far`，
一帧 `/arm_sdk` 未发），也不是 I-1 式双发布者互锁（`/arm_sdk` 发布者已归 0）。
逐节点隔离证明任何单个节点单独接入都不触发，只有"整栈并发"才触发。
**具体哪条 DDS 发现/联动消息未能 100% 钉死**（PC 侧无 `ai_sport` 日志）。

**证据**
新增只读监视器 `tools/loco_watch.py` + `tools/test/test_loco_watch.py`（9 passed）。
对照：只关服务不启栈 519 s / 零节点静止 600 s ×3 全程无踏步；逐节点单独接入
`state_bridge` / `trajectory` / `hand_bridge` / 纯 ROS 参与者 / `move_group` 各 12–14 s
均 0 告警；整栈复现 662 告警样本集中在 7 s 窗口。完整时间线、量化峰值、12 关节
形态、逐节点对照表与原始日志索引见 **`docs/leg-stepping-incident-2026-12-26.md`**
（自包含，另一个 AI 可直接读）。原始逐帧 JSONL 在本机 `log/g1_agent/loco_watch_2026-12-26*.jsonl`
（约 3.7 GB，被 `.gitignore` 忽略，未入库）。

**现在的防线**
尚未落地代码级规避（需用户确认方向）。建议：① 改 `run_g1_moveit.sh start` 为
错峰/逐节点启动，间隔 10–15 s 避开并发 discovery 冲击；② 接管手臂期间常驻运行
`tools/loco_watch.py`，腿部/IMU 一有异常立即停栈，并加"连续 N 帧确认"防抖剔除
`/lowstate` 偶发单帧 `mode=0` 坏样本；③ 若要彻底钉死触发消息，需机器人端 `ai_sport`
日志或受控的逐节点累加实验（须有断电预案）。硬规则仍禁止碰 `ai_sport`；
`robot_services.py --json status` 语义为 `0=on、1=off`。

---

## I-68｜I-67 复核：成功参数启栈 + 右肘 0.1 rad 自检未复现踏步；5 节点并发不是充分条件（2026-12-26 晚）

**日期** 2026-12-26 17:19–17:37　**性质** 现场复核实验（只读检查 + 一组经确认的
右肘 0.1 rad 动作；未改代码/安全门禁）

**历史反证**
`log/g1_agent/*.log` 顶层 46 个日志含 `run_g1_moveit.sh start`，其中 16 个含
`EXECUTE_OK`（12-19 至 12-24）。12-24 14:20/14:28 两次成功抓取同样由一条
`ros2 launch` 拉起 5 个节点，launch 日志显示 5 个进程约 1 ms 内启动；12-26 事故
的 15:47/16:15 launch 日志也是同一模式。因此 I-67 的“整栈并发接入 domain 0 触发”
**不是充分条件**，旧报告未对照历史成功记录，**根因仍未钉死**。

**本次**
- 17:19 刚启动机器人；只关 `g1_arm_example`（不动 `ai_sport`），`/arm_sdk` 1→0；
  双臂健康/rest；preflight 唯一 blocker 是内置服务占用 `/arm_sdk`。
- 与事故不同的环境：显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`；用 12-24 成功参数
  `gravity_ff:=true auto_release_after:=0.0 gravity_waist:=true hand_close_thumb_delay:=1.00`；
  DSH 沙箱、`ROS_LOG_DIR` 工作区、后台保持会话；全程 `loco_watch`。
- **只启栈**：5 节点 / `/arm_sdk` 唯一 `g1_trajectory` / `/joint_states` ~600 Hz；
  稳定运行 >60 s；150 s 监视 135,637 样本，最大腿角偏差 12.6 mrad、gyro 0.123 rad/s，
  280 个告警样本均为右踝 roll speed 噪声；无 leg angle/imu/mode 告警。
- **右肘自检**：干跑 `+0.9831 → +0.8831`；实际 outbound `+0.8833` SUCCESS、return
  `+0.9917` SUCCESS；停栈后右肘 `+0.9999`（比初始高约 17 mrad）；150 s 监视 135,304
  样本，最大腿角偏差 11.2 mrad、gyro 0.103 rad/s，3,433 个 speed-only 告警；无
  leg angle/imu/mode 告警。
- **测试后的小姿态变化（用户报告）**：17:34 只读核查无栈、`/arm_sdk` 0、
  `g1_arm_example off`、`ai_sport on`；对比 17:28 夹具，右腿小重排
  （hip pitch -0.041 rad、ankle pitch +0.030、knee -0.013），双臂基本不变；
  8 s 监视最大腿角偏差 1.8 mrad、0 告警。17:29–17:34 无连续日志，原因未定，
  更像 `ai_sport` 小姿势调整/外部扰动；不是 I-67 型踏步证据。17:37 复核稳定，
  preflight 无 blocker，夹具已刷新。
- 结论：未复现 I-67 型踏步；5 节点并发不是充分条件；成功参数 vs 默认参数、RMW、
  进程环境、机器人状态均为未验证嫌疑。**不要把错峰启动当已验证修复。**
- 证据：`docs/leg-stepping-incident-2026-12-26.md` §8；
  `log/g1_agent/loco_watch_2026-12-26_{pretest_baseline,stacktest,stacktest2,selfcheck,after_move_check}.jsonl`；
  `log/g1_agent/evidence_2026-12-26_stack_start_selfcheck/{NOTES.md,summary.json}`；
  历史 launch.log 见 §8.1。

---

## I-69｜I-67/I-68 后标准抓取复验成功：0°/8.5 cm/拇指延后 1.0 s，腿部全程无踏步（2026-12-26 17:42–17:52）

**日期** 2026-12-26 17:42–17:52　**性质** 真机抓取复验（标准配方；只抓不抬升；
用户在场并确认“OK, 还不错”）

**场景与计划（prepare，17:42–17:44）**
- 瓶心 **(0.355726, 0.025105) m**（比 12-24 旧瓶位移动 **27.0 mm**），桌面
  z@瓶心 **−0.03260 m**；`bottle_scene.json` artifact `6cd619c9…`。
- 目标 `[0.3489, −0.0213, 0.0521]`；`q_pre=[−0.381,−0.607,0.010,−0.485,0.846,0.748,−0.508]`；
  `q_g=[−0.327,0.110,0.424,0.805,0.063,−0.458,−0.498]`。
- 计划 artifact `63b13a16…`：前向+侧向、接近 **11 段/29.72 s**、下探
  **4 段/12.57 s**；approach guard 200 mm / descent guard 20 mm；`--close-thumb-delay 1.0`。
- MuJoCo `--sim-verify`：瓶身接触（最大穿透 2.6 mm），最终 rise 55.3 mm / tilt 6.1°；
  无桌面接触。prepare 后 preflight 无 blocker，计划 start_state 偏差 1.4 mrad。

**执行（execute，run `20261226T084731Z-grasp_execute-5-73c4e9`）**
- 17:47:31 开始；17:47:46.5 `stack_started`（成功参数）；17:47:56.1 右肘 0.1 rad
  自检通过（+1.0008 → +0.9008 rad 去/回）；17:49:32.6 live session `succeeded`
  / `grasp_complete`；17:50:36.5 post-close 回 handover rest；17:50:43.2 run_finished
  status=ok，**wall 191.84 s**。
- 接近 4 个 forward-stage checkpoint，实际接近 **11 段 / 62.5 s wall**；
  共 15 个 replanned arm segments、17 个 action。live scene 漂移：瓶心最大约
  7.0 mm、桌面倾角最大约 1.48°；target 修正最大 xy `(−6.9,+1.0) mm`、z
  `+6.7 mm`，均在门限内；descent guard 10 mm（20 mm 计划 / 5 mm floor）。
- 合手：**`grasped: fingers stalled 0.35 rad short of the closed pose; backing off
  to contact + 0.25 rad preload`**；右手 7 电机 modes=[1]*7 / motorstates=[0]*7；
  保持 **5.0 s** 健康后打印 **EXECUTE_OK**。
- 收尾：同一 engaged 栈开手释放、回 handover rest（最大偏差 17.6 mrad at
  `right_shoulder_roll_joint`）；停真机栈、停 live scene、恢复
  `video_hub_pc4 on`；收尾 preflight 无 blocker。
- 腿部/IMU：`loco_watch` 17:47:23–17:52:17，**225,075 样本，0 告警**；最大腿角
  偏差 8.55 mrad（左膝）、最大 gyro 0.038 rad/s、最大腿速 0.276 rad/s；
  12 个腿关节全程 mode=1、motorstate=0、`mode_machine=5`。**启动窗口和全流程
  均无 I-67 型踏步。**
- 最终：`/arm_sdk` 0、真机栈 not running；`ai_sport on`、`g1_arm_example off`、
  `video_hub_pc4 on`；双臂 rest 健康（左 47°C / 16.0 mrad，右 52°C / 17.6 mrad）；
  preflight 无 blocker；`current_pose.json`/`current_hands.json` 收尾后刷新。
- 用户目视确认：**“OK, 还不错。”** 只抓不抬升；合手保持 5 s 后开手释放、同栈
  回 rest。瓶位可能被推动，下一次须重新 `prepare`。

**证据**：`log/g1_agent/evidence_2026-12-26_grasp_after_I68/`（NOTES.md、
prepare.log、execute.log、loco_watch_execute.jsonl、run 目录副本、pre/后夹具快照）。
背景见 I-67/I-68 与 `docs/leg-stepping-incident-2026-12-26.md` §8。

---

## I-70｜live scene 启停后 D435i 节点重编号，video_hub 静默 off（2026-12-26 18:04–18:11）

**日期** 2026-12-26　**严重度** 低（只影响相机/视频服务，不涉及手臂或
`ai_sport`；当时真机栈未运行）

**现象**：I-69 收尾在 17:52 打印 `video_hub_pc4 on`，本地快照也是 0；
用户说没有动过任何东西。18:04 只读查询却是 `ai_sport on`、
`g1_arm_example off`、**`video_hub_pc4 off`**。

**原因与证据**（robot 日志时间为 CST，JST = CST + 1 h）：
- 厂商 `/unitree/module/video_hub_pc4/videohub_pc4` 硬编码
  `/dev/video4`，要求 `YUYV 1920x1080 @15`。
- D435i 在 live scene 启停同一时刻发生 UVC 重枚举：
  `17:41:37`、`17:50:41` JST 有 `uvcvideo: Found UVC ... RealSense 435i`。
  `/dev/videoN` 从 0–5 变成 1–6，`video4` 成了无格式 metadata 节点，
  真正的 YUYV 彩色流在 `video5`。启停与重枚举相关，但是否由 librealsense
  的 USB reset 直接触发尚未再隔离。
- 开机起的 `action4` gst（PID 852）仍占着已删除的旧 `/dev/video0`；它的
  `/tmp/action4-stream.log` 在开机时已有 `not-negotiated`，不是可用视频流。
- `master_service.LOG`：17:41:29 我们切 video_hub off；17:50:42 收尾 start
  success 后每 5 s 重试一次，`ret:1`，到 17:53:17 `protect count:30` 才放弃。
  这 30 次重试期间 ServiceList 仍报 0，所以 17:52 的收尾快照是**假 on**。
- 同样问题在 12-24 I-66 收尾后已出现过（robot 日志 13:23、13:30 CST 两次
  进入 30 次 protect 重试；当时收尾也打印 `on`）。这是长期潜伏问题，不是
  I-69 新引入的。

**恢复（用户确认后执行）**：停 `action4` 推流释放旧 `video0` →
`sudo modprobe -r uvcvideo` → `sudo modprobe uvcvideo debug=0` →
节点回到 0–5，`video4` 恢复 YUYV/BYR2 → `robot_services.py switch
video_hub_pc4 on`。新 PID 10439 保持存活（>2 min，无重试），18:09–18:11
恢复完成。全程未操作手臂、`/arm_sdk`、`ai_sport`；`action4` 留在停止状态
（它的 5002 端口已不监听；当前 `/dev/video0` 是 Z16 depth，不能按它的
MJPEG 1920x1080 假设重启）。

**后续要求**：live scene 停掉、切回 video_hub 后不要只看 ServiceList 的
即时 0；在保护重试窗口内它可能是假 on。先查机器人侧
`/unitree/var/run/videohub_pc4.pid` 对应进程是否存活，再等过重试窗口确认。
若 off 且节点编号为 1–6，按上面的三步恢复（先停占用旧 `video0` 的
`action4`，再重载 `uvcvideo`，最后切 on）。抓取流程本身不依赖 video_hub；
这与手臂安全/腿部监视无关。

**证据**：`log/g1_agent/evidence_2026-12-26_video_hub_index_shift/NOTES.md`；
robot 侧 `/unitree/var/log/master_service/master_service.LOG` 与
`/var/log/kern.log` 的上述时间点。

---

## I-71｜I-67 补充分析：事故两次启栈落回 Fast DDS（RMW 错配），成功路径全锁 CycloneDDS（2026-12-26 18:14–18:30）

**日期** 2026-12-26 18:14–18:30（离线核对 + §9 真机判别实验；护栏随后落地）
**性质** 代码/日志核对 + §9 真机单变量判别实验；未改安全门禁。

**发现**：机器人本体（`ai_sport`/`/lowstate`/`/arm_sdk`）跑 CycloneDDS（`enp7s0f1`），
所有成功启栈路径都显式锁 `rmw_cyclonedds_cpp`；唯独 I-67 两次事故是裸调
`./scripts/run_g1_moveit.sh start emulate_tty:=false rviz:=false`——该脚本只设
`ROS_DOMAIN_ID` 和 `CYCLONEDDS_URI`、**不设 `RMW_IMPLEMENTATION`**，其 source 的
setup.bash 也都不设，于是落回 ROS 2 Humble 默认 `rmw_fastrtps_cpp`（Fast DDS），
且 `CYCLONEDDS_URI` 对 Fast DDS 无效。这是目前**与全部成功路径系统性对应、
且有代码证据的最强差异**（另一个事故独有差异 `emulate_tty:=false` 见下文）。

**同时排除 §8.5 的「默认参数」嫌疑**：`trajectory.py` 在 `CommandState.IDLE`（启栈后
无轨迹目标）时 `tick()` 直接 `return None`，`auto_release_after` / `gravity_ff` /
`hand_close_thumb_delay` 都只在收到轨迹后才起作用，故这些默认值在事故窗口一帧
`/arm_sdk` 都不发，不是踏步触发。第二差异是事故独有的 `emulate_tty:=false`，经
`execute_local.py:541` 确认会覆盖 `g1.launch.py` 硬编码的 `emulate_tty=True`。

**边界**：§9 已做正向单变量对照（显式 CycloneDDS 未复现踏步），但**未做反向
Fast DDS 复现**，**根因仍未 100% 钉死**；`run_g1_moveit.sh` 缺 RMW 锁定是明确工程
缺口。硬规则 14 的监视/防护要求不变。**护栏已落地（用户确认后）**：脚本默认导出
`RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"`，调用者显式值
仍优先；`tools/test/test_run_g1_moveit_rmw.py` 的 2 项离线测试锁住（属降低风险
护栏，不等于已修复根因）。

**证据**：[docs/rmw-mismatch-analysis-2026-12-26.md](rmw-mismatch-analysis-2026-12-26.md)
（含完整证据链、复核命令、§9 真机判别实验）。

**§9 真机判别实验（18:20–18:30）**：用户在场 + 断电预案，与事故**只差一个变量**
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（其余 `emulate_tty:=false rviz:=false`、默认参数
完全相同），常驻 `loco_watch` 下启栈，覆盖 6–8 s 触发窗；600 s / 593,636 样本**零踏步**
（最大腿角偏差 19.6 mrad、gyro 0.037、mode_machine 全程 5；仅 1 帧 `mode=0` 坏样本），
机器人 healthy/rest、链路无断链。强力支持 RMW 错配假设，但未做反向 Fast DDS 复现
（风险高、不做），根因仍未 100% 钉死，硬规则 14 防护不变。证据见报告 §9。

---

## I-72｜抓取尝试被机器人侧 live scene 服务阻塞（SSH 认证被拒，2026-12-26 18:47–18:49）

**日期** 2026-12-26 18:47–18:49　**性质** 只读体检 + 前置条件核查；**未启栈、未发任何运动命令、未改代码或安全门禁、未猜密码**。

**诉求与结论**：用户要求「尝试抓取桌子上的瓶子」。`prepare` 依赖机器人本机只读 live scene 服务（`192.168.123.164:8765`）实时测瓶心/桌面并校验源码哈希；该服务当前未启动（`8765` 连接被拒、`/health` 空），且本会话无法 SSH 登录机器人（`root`/`unitree` 均 `Permission denied (publickey,password)`，agent 仅一把 `g1-ssh-plugin@JACKCHENGFENG` 机器人端不认，无 `g1_exec` 工具）去拉起它。因此抓取未执行，用户要求记录下来交给另一边 AI 解决。

**状态**：链路 `carrier=1`、ping 0% 丢包；`ai_sport on` / `g1_arm_example off` / `video_hub_pc4 on`；真机栈 not running；后台进程 CLEAN。手臂已完成 `/arm_sdk` 权重交接测试（1532 帧、零位置变化、不碰手指），未做单关节动作。安全护栏（硬规则 14 + 显式 CycloneDDS + 站立不张手 + I-70 相机重编号）不变。

**交接与解除路径**：自包含记录见 [docs/grasp-blocked-live-scene-2026-12-26.md](grasp-blocked-live-scene-2026-12-26.md)（含完整只读证据、为什么必须有 live scene、I-69 成功启动方式、两条解除路径 A 用户本机启动 / B 配 SSH 公钥、标准抓取命令、当前安全态）。

---

## I-73｜SSH 通路打通后抓取：首抓裸 `execute` 扑空，I-69 完整配方复抓 `EXECUTE_OK`（2026-12-26 19:11–19:33）

**日期** 2026-12-26 19:11–19:33　**性质** 真机抓取；未改代码或安全门禁；全程 `loco_watch` + 显式 CycloneDDS。

**前置解除（I-72）**：另一边 AI 配好 SSH 公钥授权，`ssh -o BatchMode=yes unitree@192.168.123.164` 免密成功；机器人侧 `live_scene_server.py` / `measure_scene.py` SHA-256 与控制侧一致（`eda8d422…` / `48b2c113…`）。

**环境坑（未改项目文件）**：本机无 `/dev/ptmx`，离线 `g1_plan.launch.py` 的 `moveit_plan_state.py` 节点硬编码 `emulate_tty=True`，首次 `prepare` 卡在 `timeout waiting for /joint_states from g1_plan_state`。用 `/tmp/g1_nopty/sitecustomize.py` 进程内补丁（monkeypatch `launch.actions.ExecuteProcess.__init__`，强制 `emulate_tty=False`）配合 `PYTHONPATH=/tmp/g1_nopty PATH=/usr/bin:$PATH` 绕过；`prepare`/`execute` 均带此补丁。

**首抓失败（19:19，run `20261226T101914Z-grasp_execute-50-81432e`）**：用了裸 `execute --yes`，未带 I-69 成功配方的 `--live-target-correction`（默认 off）。下探阶段瓶心相对 prepare 漂移约 5.3 mm（在 12 mm 门限内故不 fail-closed），但因 `target uncorrected` 未实时修正，合手报 `closed without contact (err 0.06 rad)`，未抓到。20 动作走完但 `EXECUTE_FAILED`；`failure_recovery` 自动回 handover rest（0.0094 rad）。

**复抓成功（19:29–19:33，run `20261226T102936Z-grasp_execute-51-c11323`）**：重新 `prepare`（瓶心 `(0.35582, 0.02160)`，0°/8.5 cm/拇指延后 1.0 s，`--sim-verify` 正常），再按 I-69 完整配方执行：
```
./scripts/g1_grasp_session.sh execute --yes --forward-stage-checkpoints \
  --scene-timeout 10 --close-thumb-delay 1.0 --gravity-waist \
  --live-target-correction --live-table-angle-tol-deg 4.0 \
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 \
  --return-attempts 2 --return-after-close --post-run-hold-s 5
```
下探 `live target correction` 最大约 xy `(-6.6, +0.9) mm` / `dz +6.5 mm`，正好补上瓶心漂移；合手 `grasped: fingers stalled 0.35 rad short of the closed pose; backing off to contact + 0.25 rad preload`，保持 5.0 s 手部电机健康，`EXECUTE_OK`，`live_session phase=succeeded attached=True actions=17`（15 个 replanned arm segments）。`--return-after-close` 同栈开手释放并回 handover rest（0.0092 rad），随后停栈、停 scene service、`video_hub_pc4 on`、`ai_preflight.sh` 无 BLOCKERS。

**安全**：两次 `loco_watch` 分别 156,892 / 157,214 样本、**均 0 告警**，`mode=5` 全程稳定、零踏步（最大腿角偏差 9.8 / 9.2 mrad）；右臂最高 57°C（停 78 / 95°C）；`EXECUTE_OK` 是流程/手部接触信号，视觉确认需用户目视。收尾后台进程 CLEAN。

**结论**：`--live-target-correction`（配合 I-69 完整配方）是本次瓶位漂移下抓取成功的关键；仅靠裸 `execute --yes` 会在 5 mm 级漂移时扑空。此项为操作配方差异，非代码回归。证据见 `log/g1_agent/execute_2026-12-26_1918.log` / `execute_2026-12-26_1929.log`、`log/runs/20261226T101914Z-grasp_execute-50-81432e/` 与 `log/runs/20261226T102936Z-grasp_execute-51-c11323/`。

---

## 附：测量与工具踩坑（不值得各开一节，但很有用）

- **深度相机**：`depth == 0` 的像素反投影会落到相机原点，把 3D 包围盒污染到十几米。
  过滤 `0.2 < d < 1.0`。
- **颜色阈值**：这个蓝盒子在 PIL 的 HSV 里是 **hue 120–152**（PIL 是 0–255 刻度）。
  我一开始按"黄色"找，0 个像素。
- **桌面拟合**：用 3 个相邻像素算平面法向量得到 40.7° 倾角——噪声。用最小二乘/
  协方差，实际倾斜约 5°。
- **MuJoCo 的 C++ 二进制跑不起来**（`libmujoco.so.3.3.6 => not found`，系统里没有）。
  走 `pip3 install --user mujoco`，用 Python 接口（`MUJOCO_GL=glfw` 才能离屏渲染）。
- **`RobotState` 的字段是 `joint_state`**，不是 `joint_states`（请求和响应都是）。
- **`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`** 是必须的，本机 anyio/pytest 版本冲突。
- **仿真的 `geom group 3` 渲染不出来**——默认只画 group 0–2。场景几何要用 group 0。
- **`/tmp` 会被清掉**（2026-12-14 隔了几个小时就没了，`/tmp/grasp` 里的规划产物、
  `/tmp/g1_mujoco` 的渲染图全没了）。**要复现的东西放 `tools/fixtures/`。**

- **事故编号缺口**：I-39..I-42、I-51..I-56 没有独立小节（相关改动记录在相邻条目、
  `AGENTS.md` / `docs/status-log.md` / `docs/fast-grasp.md` 中）；引用这些编号时以正文
  出现处为准。
