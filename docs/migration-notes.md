# 迁移对照（旧路径 → 新路径）

整理之后路径变了，命令也变了。这张表是为了让肌肉记忆能快速校准。

## 文件

| 旧 | 新 |
|---|---|
| `moveit2/g1_state_bridge.py` | `src/g1_moveit/state_bridge.py` |
| `moveit2/g1_trajectory.py` | `src/g1_moveit/trajectory.py` |
| `moveit2/execute_plan.py` | `src/g1_moveit/execute_plan.py` |
| `moveit2/arm_sdk_smoke_test.py` | `src/g1_moveit/arm_sdk_smoke_test.py` |
| `moveit2/config/`（SRDF、限位、kinematics…） | `src/g1_moveit/config/` |
| `moveit2/controllers.yaml` | `src/g1_moveit/config/controllers.yaml` |
| `moveit2/g1.launch.py` 等三个 launch | `src/g1_moveit/launch/` |
| `moveit2/g1.rviz`、`g1_moveit.rviz` | `src/g1_moveit/rviz/` |
| `moveit2/test_*.py` | `src/g1_moveit/test/` |
| `g1_teleop/app.py` 等 | `src/g1_teleop/`（文件名不变） |
| `g1_teleop/test_*.py` | `src/g1_teleop/test/` |
| `g1_teleop/architecture.{dot,svg}` | `src/g1_teleop/docs/` |
| `fk_test.py` | `tools/fk_test.py` |
| `run_g1_teleop.sh` | `scripts/run_g1_teleop.sh` |
| `unitree_ros/` | `third_party/unitree_ros/` |
| `unitree/` | `third_party/unitree/` |

## 命令

| 旧 | 新 |
|---|---|
| `ros2 launch moveit2/g1_moveit.launch.py` | `ros2 launch g1_moveit g1_moveit.launch.py` |
| `ros2 launch moveit2/g1.launch.py` | `ros2 launch g1_moveit g1.launch.py` |
| `ros2 launch moveit2/g1_real.launch.py` | `ros2 launch g1_moveit g1_real.launch.py` |
| `python3 moveit2/execute_plan.py --delta …` | `ros2 run g1_moveit execute_plan --delta …` |
| `python3 moveit2/arm_sdk_smoke_test.py …` | `ros2 run g1_moveit arm_sdk_smoke_test …` |
| `./run_g1_teleop.sh …` | `./scripts/run_g1_teleop.sh …` |
| `pytest moveit2` | `pytest src/g1_moveit` |
| `pytest g1_teleop moveit2` | `pytest src` |

不编译也能启动，直接用文件路径即可：

```bash
ros2 launch src/g1_moveit/launch/g1_moveit.launch.py
```

## 模块名

| 旧 import | 新 import |
|---|---|
| `import g1_state_bridge as bridge` | `from g1_moveit import state_bridge as bridge` |
| `import g1_trajectory as tj` | `from g1_moveit import trajectory as tj` |
| `import execute_plan as ep` | `from g1_moveit import execute_plan as ep` |

## 没有变的东西

这些刻意保持不变，减少迁移成本：

- **ROS 节点名**：仍然是 `g1_trajectory`、`g1_state_bridge`、`move_group`、`rviz2`。
  `ros2 node list` 输出和以前一样，`rqt_graph` 里的名字也不变。
- **话题名**：`/joint_states`、`/g1_arm_trajectory`、`/arm_sdk`、`/lowstate`、
  `/imu/data` 全部不变。
- **Action 名**：`/g1_arm_controller/follow_joint_trajectory` 不变。
- **参数名和默认值**：迁移时原有 launch 参数未改名（`max_velocity`、`weight_rate`、
  `max_excursion`、`auto_release_after` …）；**此后新增过** `gravity_ff` /
  `gravity_waist` / `gravity_scale`、`hand_close_*` / `hand_grasp_hold_preload`
  与 `hand_close_thumb_delay` 等（见 `docs/hand-integration.md` 与
  `src/g1_moveit/launch/g1_real.launch.py`）。
- **配置内容**：SRDF、`joint_limits.yaml`、`kinematics.yaml` 只是换了位置。

唯一的行为变化是 **RViz 里 `Camera` 显示的话题**从
`/camera/color/image_raw`（从来没发布过）改成 `/camera/head/left/image_raw`。

## 回滚

整理前打了基线提交 `cbd278d`，含全部 36 个文件：

```bash
git -C ~/Desktop/g1-real-robot-debug log --oneline
git -C ~/Desktop/g1-real-robot-debug diff cbd278d --stat        # 看改了什么
```

`third_party/` 不在这个提交里（它们有自己的仓库），回滚不受影响。
