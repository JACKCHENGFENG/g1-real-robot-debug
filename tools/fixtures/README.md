# tools/fixtures — 可以重放的失败样本

`tools/mujoco_grasp.py` 的两个输入默认就读这里，不读 `/tmp`
（`/tmp` 会被系统清掉；一份复现不出来的事故记录等于没有）。

| 文件 | 是什么 | 来源 |
|---|---|---|
| `g1_start_pose.json` | 29 个关节的实测起始姿态（盒子那次） | 2026-12-14 早上的 `/lowstate` |
| `failed_grasp_plan.json` | 150 个路点、14.9 s，只有右臂 7 个关节 | 那次失败的规划，**端点原样保留** |
| `current_pose.json` | 当前 29 关节姿态（最新一次 `tools/save_pose.py`）。20:33 抓取后版本；右臂回到休息姿态，MoveIt 当前状态 valid；左臂安全 | 2026-12-15 20:33，`/lowstate` 只读刷新（20:32 右臂抓取后） |
| `current_hands.json` | 左右手实测手态。20:33 后右手停在抓取后的部分闭合手形（用户确认抓住了瓶子）；左手仍闭手 rest | 2026-12-15 20:33，`/dex3/{left,right}/state`，`tools/save_hand_state.py` |
| `bottle_scene.json` | 瓶子和桌面在 pelvis 系的测量结果（尺寸/位置/桌面平面） | 2026-12-15 19:05，头部 D435i 深度，`tools/measure_scene.py`；透明瓶身中心用已知瓶径修正 |
| `bottle_scene_2026-12-14.json` | 昨天瓶位的场景快照 | 2026-12-14 20:45 |
| `moveit_plan.json` | 19:05 版离线 MoveIt 右臂轨迹（186 点、18.4 s；瓶心 (0.3553,0.0697)；右手按张开规划；xdir=-Z，手从 rest 转 46.8°）。**基于测试前姿态；19:25 单关节测试后重规划失败，不能直接执行** | 2026-12-15 19:05，`tools/moveit_plan.py`（详情见 `docs/moveit-plan.md`，I-13） |
| `moveit_plan_staged.json` | **20:26 分段计划（20:32 已执行到合手；抓取后手形变了，计划已过期，不能重放）**：闭手到 15 cm pre-grasp（153 点，5 段，每段 ≤0.45 rad）→ 张手 → 开手 Cartesian 下探（41 点，1 段）；含 `hand_actions` 和完整 43 关节 `start_state` | 2026-12-15 20:26，`tools/moveit_plan_staged.py`（离线栈 `right_hand:=real`，使用 20:25 姿态） |
| `left_recovery_plan.json` | 20:23 左臂复位轨迹：31 点/3.0 s、最大 0.132 rad，单段、仅左臂；已执行，姿态已变，不能重放 | 2026-12-15 20:23 左臂漂移（I-14）恢复时生成并验证 |
| `staged_replay/` | 新分段计划的 MuJoCo 回放图（闭手接近终点、张手、下探到抓取点、合手、抬升） | `tools/mujoco_play_staged.py --render-dir tools/fixtures/staged_replay` |
| `moveit_plan_2026-12-14.json` | 昨天瓶位的轨迹快照 | 2026-12-14 晚（I-11/I-12） |

`tools/ik.py` 的默认种子姿态读 `current_pose.json`；`docs/mujoco.md` 和
`tools/mujoco_grasp.py` 的常量仍然只对应**蓝盒子**那次，不要当现值。
场景变了就重跑 `tools/measure_scene.py`（机器人上，先停 teleimager）并更新
`bottle_scene.json`。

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
