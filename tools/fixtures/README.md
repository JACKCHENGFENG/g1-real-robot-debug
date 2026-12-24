# tools/fixtures — 运行时夹具与可重放的历史样本

这个目录分两类东西：**每次 `prepare` / 真机运行会覆盖的运行时夹具**，以及
**冻结的历史样本/证据**。不要手工改运行时夹具；不要重放旧计划。

## 运行时夹具（会被脚本覆盖）

| 文件 | 内容 | 谁写 |
|---|---|---|
| `bottle_scene.json` | 当前桌面 + 瓶子几何（pelvis 系，含 `measured_at`、`axis_source`、已知瓶径 0.0332 m、瓶身/瓶肩/瓶盖高度、reach 字段） | `grasp_session.sh prepare`（live RGB-D） |
| `current_pose.json` | 29 关节实测姿态（`/lowstate` 只读） | `tools/save_pose.py` / `prepare` |
| `current_hands.json` | 左右手 7 指实测手态（`/dex3/{left,right}/state`；不在 `/lowstate`） | `tools/save_hand_state.py` / `prepare` |
| `moveit_plan_staged.json` | 当前分段抓取计划（完整 43 关节 `start_state`、内嵌 `scene`、`target` 含 `grasp_height_above_table` / `approach_down_deg`、`stages`、table guard、artifact） | `tools/moveit_plan_staged.py`（经 `prepare`） |
| `grasp_preview.json` | prepare 的计划/场景哈希、测量时间、关键参数（含 `close_thumb_delay_s`）；`execute --yes` 只接受与它一致的文件 | `prepare` |
| `right_return_auto.json`、`right_return_scene.json` | 合手后/失败回位规划的缓存（`return_right_arm.sh` 生成） | 回位/收尾流程 |
| `staged_replay/`、`staged_replay_current/` | 旧 MuJoCo 回放渲染（历史，可按需重新生成） | `mujoco_play_staged.py --render-dir` |

**最后一次快照（2026-12-24 14:30，下一次 `prepare` 会覆盖）：**
- `bottle_scene.json`：2026-12-24 14:25:53 实测，瓶心 `(0.381205, 0.016231)`，
  瓶高 172.1 mm，桌面 z@瓶心 −0.03339，`orange_cap`（已知瓶径 0.0332 m）。
- `moveit_plan_staged.json`：14:26:56 计划 `4acf8bb1…`，h=0.085、0°、
  前向+侧向、approach 10 段/27.44 s、descent 4 段/13.79 s。
- `grasp_preview.json`：14:27:16 生成，**早于 I-64 的 `close_thumb_delay_s`
  字段**；`execute` 省略 `--close-thumb-delay` 时会告警并退回 0.00 s，
  需要显式传 `1.0` 或重新 `prepare --close-thumb-delay 1.0`。
- 瓶位在最后一次释放后可能已移动，**下次必须重新测量/准备**（见
  [docs/fast-grasp.md](../../docs/fast-grasp.md)）。

当前标准参数：`--grasp-height-above-table 0.085 --approach-down-deg 0
--close-thumb-delay 1.0`（0° 竖直手掌 + 8.5 cm + 拇指延后；要求瓶位 x≲0.39 m，
I-66）。旧默认仍是 30°/10 cm/同时合手。

## 冻结的历史样本（不要重放）

| 文件/目录 | 是什么 |
|---|---|
| `g1_start_pose.json`、`failed_grasp_plan.json` | 2026-12-14 蓝盒子失败样本（I-5）；插值重建，**不是配方**，不要发真机 |
| `bottle_scene_2026-12-14.json`、`moveit_plan_2026-12-14.json`、`moveit_plan_staged_above_table.json` | 早期瓶位/计划快照 |
| `moveit_plan.json` | 2026-12-15 旧轨迹；当前 staged 规划器只把它当 IK seeds，**target 已过期** |
| `left_recovery_plan*.json`、`handover_test_*`、`default_*_test_2026-12-17_*`、`guard_test_*`、`exp_ab_2026-12-17/`、`grasp_2026-12-19_retract20/`、`high_stage_*`、`raise_arm_*`、`resume_descent_*` 等 | 历史诊断/离线验证/事故复现证据（I-14/I-23/I-47/I-48 等）；仅追溯用 |

`bottle_scene_2026-12-14.json` 等旧场景的结论不能套到当前瓶子上；当前测量
永远以 `bottle_scene.json` 为准。

## 真机证据在哪

`log/` 被 `.gitignore` 忽略，真机 run/证据放在：

- `log/runs/<utc>-grasp_execute-*/`：每次 execute 的 `plan/scene/preview/live_session/events/run`。
- `log/g1_agent/evidence_<日期>_<主题>/`：挑选过的 run、日志、对比图和 `NOTES.md`。
  最近：`evidence_2026-12-24_upright_low_grasp/`（I-66 两次成功）、
  `evidence_2026-12-23_tilt15_staged_close/`（I-64/I-65）、
  `evidence_2026-12-23_new_bottle_miss/`（推走失败）、
  `evidence_2026-12-23_branch_fix_confirmed/`（I-63）。
- 重要结论必须写进 [docs/incidents.md](../../docs/incidents.md)；历史状态见
  [docs/status-log.md](../../docs/status-log.md)。

## 规则

- `tools/fixtures/` 不放 `/tmp`（`/tmp` 会被清掉）；可复现失败样本长期保留。
- 规划/回放默认读这里；`mujoco_play_staged.py` / `mujoco_view_staged.py` 使用
  计划内嵌的 `scene` 与 `start_state`，旧计划不会和新夹具混用。
- 场景变了就重新走 `./scripts/g1_grasp_session.sh prepare`；不要手改
  `bottle_scene.json` / `current_pose.json` / 计划。
