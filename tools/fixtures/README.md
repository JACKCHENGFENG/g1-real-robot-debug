# tools/fixtures — 可以重放的失败样本

`tools/mujoco_grasp.py` 的两个输入默认就读这里，不读 `/tmp`
（`/tmp` 会被系统清掉；一份复现不出来的事故记录等于没有）。

| 文件 | 是什么 | 来源 |
|---|---|---|
| `g1_start_pose.json` | 29 个关节的实测起始姿态（盒子那次） | 2026-12-14 早上的 `/lowstate` |
| `failed_grasp_plan.json` | 150 个路点、14.9 s，只有右臂 7 个关节 | 那次失败的规划，**端点原样保留** |
| `current_pose.json` | 当前 29 关节姿态（最新一次 `tools/save_pose.py`）。2026-12-16 20:06 版本（机器重启后） | 2026-12-16 20:06，`/lowstate` 只读刷新 |
| `current_hands.json` | 左右手实测手态，两手均为闭合手形 | 2026-12-16 20:06，`/dex3/{left,right}/state`，`tools/save_hand_state.py` |
| `bottle_scene.json` | 机器重启后重新测量的当前瓶子和桌面在 pelvis 系的几何；瓶心 **(0.359311, 0.016621)**，桌面在瓶心处 z≈-0.029302，右手闭合 | 2026-12-16 20:06，机器人侧 live_scene_server；5 帧、已知瓶径 0.0332 m；自由拟合中心也保留在测量响应里 |
| `bottle_scene_2026-12-14.json` | 昨天瓶位的场景快照 | 2026-12-14 20:45 |
| `moveit_plan.json` | 19:05 版旧离线轨迹（186 点、18.4 s；旧瓶心 (0.3553,0.0697)；右手按张开规划）。**target 和 start_state 都已过期，不能直接执行；当前 staged 规划器只用它提供 IK seeds** | 2026-12-15 19:05，`tools/moveit_plan.py`（详情见 `docs/moveit-plan.md`，I-13） |
| `moveit_plan_staged.json` | **2026-12-16 20:06 当前分段计划（真机等待确认）**：当前 20:06 场景/姿态，18 cm pre-grasp；闭手接近 162 点/6 段/16.02 s，开手 Cartesian 下探 49 点/2 段/4.79 s；20 mm 长桌 guard；MuJoCo 回放瓶子上抬约 76 mm、倾斜约 22°。含 `scene.measured_at` 和完整 43 关节 `start_state`。执行前仍需用户确认；新的抓取路径应使用 `run_live_grasp`（见 docs/fast-grasp.md），不是旧的静态逐步回放 | 2026-12-16 20:06，`tools/moveit_plan_staged.py`（18 cm / 200 attempts，prepare 自动回退选中） |
| `grasp_preview.json` | 当前快速流程的计划/场景 SHA-256、场景测量时间、准备时间和 selected pre-grasp height；`execute --yes` 只接受与它一致的文件 | 2026-12-16 20:06:51，`tools/moveit_plan_staged.py` + `tools/grasp_session.py` |
| `left_recovery_plan.json` | 20:23 左臂复位轨迹：31 点/3.0 s、最大 0.132 rad，单段、仅左臂；已执行，姿态已变，不能重放 | 2026-12-15 20:23 左臂漂移（I-14）恢复时生成并验证 |
| `staged_replay/` | 新分段计划的 MuJoCo 回放图（闭手接近终点、张手、下探到抓取点、合手、抬升） | `tools/mujoco_play_staged.py --render-dir tools/fixtures/staged_replay` |
| `staged_replay_current/` | 此前（2026-12-16 14:41）分段计划的 MuJoCo 长桌回放图 + GIF；不是新 20:06 计划的渲染 | `MUJOCO_GL=glfw python3 tools/mujoco_play_staged.py --long-table --render-dir tools/fixtures/staged_replay_current --gif tools/fixtures/staged_replay_current/approach_current_table.gif` |
| `moveit_plan_2026-12-14.json` | 昨天瓶位的轨迹快照 | 2026-12-14 晚（I-11/I-12） |

`tools/ik.py` 的默认种子姿态读 `current_pose.json`；`docs/mujoco.md` 和
`tools/mujoco_grasp.py` 的常量仍然只对应**蓝盒子**那次，不要当现值。
场景变了就重新走 `./scripts/g1_grasp_session.sh prepare`（会刷新姿态/手态、
测量、离线规划和预览）；机器人上的 live scene 服务需要先启动，见
[docs/fast-grasp.md](../../docs/fast-grasp.md)。

## 关于 `failed_grasp_plan.json` 的诚实说明

原始的 150 个路点在 `/tmp/grasp/grasp_plan.json`，之后 `/tmp` 被清掉了。
这个文件是**用同一对端点做关节空间线性插值**重建的：

* **起始姿态**（`g1_start_pose.json`）是实测值。用 MuJoCo 正运动学验证过：
  掌心和抓取帧的位置与当时记录的一致到 0.1 mm。
* **终止姿态**是真机实际被命令到的那个姿态（带下垂补偿），原样保留。
* 中间的路点不是 OMPL 那条曲线，但形状相同，失败也照样复现：
  贴桌 14.0 s、末端差 8.9 cm、全程没碰到物体（`docs/mujoco.md` F1）。

**它存在的意义是复现故障，不是当配方用。** 不要把它发给真机。

```bash
python3 tools/mujoco_grasp.py run --finger-level 0.55       # 复现失败
python3 tools/mujoco_grasp.py run --staged 0.10 --grasp-yaw -90 --servo 6   # 对比
```
