# tools/fixtures — 可以重放的失败样本

`tools/mujoco_grasp.py` 的两个输入默认就读这里，不读 `/tmp`
（`/tmp` 会被系统清掉；一份复现不出来的事故记录等于没有）。

| 文件 | 是什么 | 来源 |
|---|---|---|
| `g1_start_pose.json` | 29 个关节的实测起始姿态（盒子那次） | 2026-12-14 早上的 `/lowstate` |
| `failed_grasp_plan.json` | 150 个路点、14.9 s，只有右臂 7 个关节 | 那次失败的规划，**端点原样保留** |
| `current_pose.json` | 当前 29 关节姿态（最新一次 `tools/save_pose.py`） | 2026-12-15 13:50，`/lowstate` 只读刷新 |
| `current_hands.json` | 左右手各 7 个手指关节的实测姿态（真机是闭手 rest pose） | 2026-12-15 13:55，`/dex3/{left,right}/state`，`tools/save_hand_state.py` |
| `bottle_scene.json` | 瓶子和桌面在 pelvis 系的测量结果（尺寸/位置/桌面平面） | 2026-12-15 13:55，头部 D435i 深度，`tools/measure_scene.py`；透明瓶身中心用已知瓶径+橙盖修正 |
| `bottle_scene_2026-12-14.json` | 昨天瓶位的场景快照 | 2026-12-14 20:45 |
| `moveit_plan.json` | 当前离线 MoveIt 右臂轨迹（162 点、16.0 s；瓶心 (0.3895,0.0140)；右手按张开规划；xdir=-Z，手从 rest 转 50.1°） | 2026-12-15 14:00，`tools/moveit_plan.py`（详情见 `docs/moveit-plan.md`，I-13） |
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
