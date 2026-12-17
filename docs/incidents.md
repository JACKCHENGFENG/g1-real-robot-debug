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
