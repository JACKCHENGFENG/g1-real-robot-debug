# 重启后的快速抓取流程（2026-12-16 新增）

每次重启后，机器人和瓶子的相对位置都可能变，所以**旧计划不能直接重放**。
这个流程把“重新定位 → 重新规划 → 保持控制权的执行”串起来，并且仍然保留
人工确认和硬规则。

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
2. 确认 `ai_sport` 仍在运行；只关闭 `g1_arm_example`（或它已经关闭），确认
   `/arm_sdk` 发布者为 0；
3. 通过 `./scripts/run_g1_moveit.sh start ...` 启动一次真机栈，参数包含
   `gravity_ff:=true`；确认 `/arm_sdk` 恰好一个发布者且是 `g1_trajectory`；
4. 先做右肘 **0.1 rad** 去程/回程自检（`execute_plan --yes`），要求去程和
   回程都报告成功；
5. 运行 `run_live_grasp`：
   - 整个接近、张手、下探、合手都在**同一个 arm_sdk 会话**里，不因为换段
     而停栈；
   - 每个接近 checkpoint 前和每个 Cartesian 下探段前，都用当前实测关节角、
     实时桌面/瓶子和 MoveIt 重新规划；
   - **guard 判定**：当前状态按真实桌面 + 5 mm 的实时 floor 检查；规划优先用
     计划自带的 20 mm guard，若当前状态已经落在 20 mm 内，则对该段依次用
     10 mm fallback、5 mm floor 重新规划（`--live-table-margin` 不可低于 5 mm）。
     规划 guard 是余量，不是实际碰撞下限；20 mm guard 不再误拦住实际还有
     18.5 mm 余量的状态；
   - 每个动作段仍经过现有的关节限位、起始偏差、分段行程和动作 feedback
     检查，并带 `MotionGuard` 和 `LiveSceneWatcher`；
   - 大范围的桌面/瓶子变化、腰部变化、手形变化或机器人状态碰撞都会中止，
     不会硬跟旧目标；
6. 停止本次启动的真机栈，关掉相机服务，默认恢复 `video_hub_pc4`；
7. 打印 `EXECUTE_OK`，再做一次只读 preflight。

默认的 `execute` 不在成功后做抬升/搬运：流程在右手合手后结束，随后停栈并
释放手臂（之前真机测试的“抓取”也停在合手）。需要保持/抬升时需要另做经过
确认的动作，不要偷偷在现有流程里加。

### 5. 中止时的收尾

如果准备后决定不执行，或者执行开始前任何校验失败：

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
- **相机服务不是自动启动的**：机器人上的 live scene 服务仍需要 SSH 或机器人
  工具来启动；本地 `execute` 只使用已经可达的 `--scene-url`。服务停止和视频
  恢复由 `execute` / `cleanup` 完成。
- **真实机器人未验证**：截至 2026-12-16 20:07，本轮只完成了离线规划、
  MuJoCo 回放和之前的只读测量/单关节验证；新的保持会话执行器还没有真机
  轨迹。第一次必须在用户看到并确认具体数字后运行。

## 当前准备好的场景/计划（2026-12-16 20:06）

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
- 全仓单测当前为 **340 passed**（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m
  pytest src -q`）。

## 相关文件

- `scripts/g1_grasp_session.sh` — 本地入口（`prepare|execute|cleanup`）
- `tools/grasp_session.py` — 会话编排、测量、离线规划、预览/哈希、真机流程
- `src/g1_moveit/live_grasp.py` — `run_live_grasp`，保持 arm_sdk 的逐段重规划
- `src/g1_moveit/live_plan.py` — 计划配方/分段/场景合并纯逻辑
- `src/g1_moveit/scene_objects.py` — 共享的 MoveIt 桌子/瓶子碰撞体
- `tools/robot_services.py` — 只能切换 `g1_arm_example` / `video_hub_pc4`
- `tools/live_scene_server.py`、`tools/measure_scene.py` — 已知瓶径测量、HTTP 服务
- `docs/live-safety.md` — 执行期安全层和限制
