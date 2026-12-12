# unitree_ws — Unitree G1 工作区

Unitree G1（29 自由度）的运动规划、遥操作与相机接入。代码以 **ROS 2 包**组织，
既可以直接从源码树运行（不需要编译），也可以用 `colcon build` 安装后
`ros2 run` / `ros2 launch`。

```
unitree_ws/
├── src/                    我们自己的代码，四个 ROS 2 包
│   ├── g1_teleop/          关节级遥操作（CycloneDDS，不用 rclpy）
│   ├── g1_moveit/          状态桥、/arm_sdk 轨迹执行器、Dex3 手桥、MoveIt 配置
│   ├── g1_camera/          teleimager → sensor_msgs/Image 桥接 + 相机 TF
│   └── g1_bringup/         汇总启动（机械臂 + 相机 + 手，只含 launch）
├── third_party/            上游仓库，各自独立 git 历史，不纳入本仓库
│   ├── unitree_ros/        URDF / mesh（1.7G）
│   └── unitree/            unitree_sdk2_python、unitree_mujoco、unitree_sdk2
├── scripts/                run_g1_teleop.sh
├── tools/                  fk_test.py（纯 numpy 正运动学自检）
├── docs/                   布局说明、相机接入、灵巧手接入、迁移对照
└── conftest.py             让 pytest 找到 src/ 下的包
```

细节见 [docs/workspace-layout.md](docs/workspace-layout.md)。

---

## 1. 环境

| 项 | 值 |
|---|---|
| ROS 2 | Humble（`/opt/ros/humble`） |
| DDS | CycloneDDS，`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| 消息定义 | `~/unitree_ros2/cyclonedds_ws/install/setup.bash` 提供 `unitree_hg` |
| 有线网卡 | `enp7s0f1`，本机 192.168.123.222，机器人 192.168.123.161 / .164 |
| 无线 | 机器人 192.168.10.183 |

`~/unitree_ros2/setup.sh` 里写死了无线网卡 `wlp0s20f3`，有线连接时必须自己覆盖：

```bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="enp7s0f1"/>
</Interfaces></General></Domain></CycloneDDS>'
```

## 2. 两种运行方式

**A. 直接从源码树跑（改代码立即生效，推荐日常使用）**

```bash
cd ~/Desktop/unitree_ws
set +u
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
set -u
export PYTHONPATH=$PWD/src:$PYTHONPATH
```

**B. 编译后跑（`ros2 run` / `ros2 launch` 用包名）**

```bash
cd ~/Desktop/unitree_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select g1_teleop g1_moveit g1_camera g1_bringup
source install/setup.bash
```

四个包都能编译通过。`build/ install/ log/` 已在 `.gitignore` 里。

## 3. 常用命令

| 想做什么 | 命令 |
|---|---|
| 仿真链路（状态桥 + 执行器 + RViz） | `ros2 launch g1_moveit g1.launch.py` |
| 仿真 + MoveIt 规划 | `ros2 launch g1_moveit g1_moveit.launch.py` |
| 真机（有线） | `ros2 launch g1_moveit g1_real.launch.py interface:=enp7s0f1 domain_id:=0` |
| 真机 + 相机一起 | `ros2 launch g1_bringup g1_bringup.launch.py interface:=enp7s0f1 domain_id:=0` |
| 只跑相机 | `ros2 launch g1_camera camera.launch.py` 或 `ros2 launch g1_bringup g1_bringup.launch.py moveit:=false` |
| 手臂小幅度测试 | RViz 里 `Planning Group=left_arm`、`Goal State=test_left_elbow_up` |
| 命令行执行增量动作 | `ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10` |
| 手张开 / 合拢 | `ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: false}"`（`true` 是合拢） |
| 遥操作（务必先看安全） | `./scripts/run_g1_teleop.sh --dry-run` |

## 4. 相机

头部相机是 **Intel RealSense D435i**（序列号 `243122075771`）。`teleimager`
在机器人上以 ZMQ 发布 JPEG，`g1_camera` 转成标准 ROS 图像并补上 TF。

```bash
# 机器人上
ssh unitree@192.168.10.183
conda activate teleimager && teleimager-server --rs

# 本机
ros2 launch g1_camera camera.launch.py host:=192.168.10.183
ros2 run rqt_image_view rqt_image_view /camera/head/image_raw
```

| 话题 | 内容 |
|---|---|
| `/camera/head/image_raw` | 640×480 `bgr8`，约 30 fps |
| `/camera/head/camera_info` | 出厂内参 fx 604.12 / fy 603.75 / cx 323.27 / cy 244.26 |
| `/camera/head/left|right/image_raw` | 仅当头部是双目（`binocular: true`）时才发布 |

TF：`d435_link → camera_head_optical_frame`（REP-103 光学坐标系）。RViz 里
`g1.rviz` 的 `Camera` 显示已经指向这个话题。

真机实测：30 fps、单核 20% 左右、Wi-Fi 上会掉到 25–30 fps。细节和踩过的坑见
[docs/camera-integration.md](docs/camera-integration.md)。

为什么这样设计、标定怎么补、腕部相机和点云怎么加，见
[docs/camera-integration.md](docs/camera-integration.md)。

## 5. 灵巧手（Dex3-1）

两只手各 7 个自由度，**不在 `/lowstate` 里** —— 它是独立的 DDS 设备，
走 `/dex3/{left,right}/cmd` 和 `/dex3/{left,right}/state`。

```bash
ros2 launch g1_moveit g1_real.launch.py interface:=enp7s0f1 domain_id:=0

ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: true}"   # 合拢
ros2 service call /g1_hand/left/grip std_srvs/srv/SetBool "{data: false}"  # 张开
```

服务返回时动作已经做完，`message` 会告诉你**夹住了没有**
（`grasped: fingers stalled …` / `closed without contact`）。
`hand_bridge` 负责斜坡限速、URDF 限位、超时预算和静止检测，空闲时不发任何命令。

模型已切到 `g1_29dof_with_hand_rev_1_0.urdf`，MoveIt2 的位姿目标打在
`{left,right}_grasp_link`（指尖质心，不是掌心）。协议、参数、实测数据见
[docs/hand-integration.md](docs/hand-integration.md)。

## 6. 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q     # 264 passed
python3 tools/fk_test.py                                      # 正运动学自检
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 是必须的：本机 anyio/pytest 版本冲突会
让插件自动加载失败。

## 7. 安全（真机必读）

- **`/lowcmd` 归机器人自己的步态控制器所有**（约 990 Hz）。`g1_teleop` 会写
  全部 29 个电机，包括腿，**在能行走模式下绝不能对真机运行**。它只用于仿真或
  机器人被吊起/趴下的场景。
- 机械臂走的是 `/arm_sdk` 协议：`motor_cmd[29].q` 里存的是**权重**，0→1 接管、
  1→0 交还。执行器只在收到合法轨迹后才爬权重，15 秒没新目标自动交还。
- 三层防护叠加：URDF 关节限位 → 执行器 slew 限速（默认 0.15 rad/s）→
  单关节相对当前位姿的最大位移 `max_excursion`（默认 0.6 rad）。
- `max_excursion` 是故意的保守值。7 自由度手臂有冗余，只给末端位姿时规划器会
  选出奇怪解：实测末端拖 3 cm 会让 `left_shoulder_yaw_joint` 转 1.08 rad。
  所以自由拖动大多会被拒，这是正确行为；用小幅度命名状态（`test_left_elbow_up` 等）。
- 停止执行器用 `kill -INT`（触发降权重释放）。只关 RViz 不会交还手臂。

## 8. `third_party/` 怎么恢复

这两个目录不纳入本仓库历史（详见 `.gitignore`），它们是上游代码：

```bash
cd third_party/unitree_ros && git remote -v     # unitree_ros 官方仓库
cd ../../third_party/unitree/unitree_mujoco && git remote -v
```

上一轮数据丢失后是用 `git restore .` 从 `third_party/unitree_ros` 自己的
git 历史恢复的，所以**不要删除这些 `.git` 目录**。
