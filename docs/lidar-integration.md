# 雷达接入（Livox MID-360）

## 1. 硬件与事实来源

这台 G1 搭载的 3D 激光雷达是 **Livox MID-360**（速腾聚创），不是 Unitree
自家的 L1/L2 4D 雷达。核对依据：

- `src/g1_moveit/config/g1.srdf` 有 `<disable_collisions link1="torso_link"
  link2="mid360_link" .../>`，URDF 里预留了 `mid360_link`；
- 本机 `/home/kailab0003/unitree_g1_vibes/` 有一整套 Mid-360 工具链
  （`lidar_cheatsheet.html`、`livox2_python.py`、`live_slam.py`、
  `mid360_config.json`、`notes.txt`）。

因此**不要用 `unitree_lidar_sdk` / `unilidar_sdk2`**（那是给 L1/L2 的，
话题 `/utlidar/cloud`），要用 **Livox-SDK2 + `livox_ros_driver2`**。

MID-360 关键参数（官方）：360° 水平视场、3D 位置 + 1D 灰度、内置 IMU、
64000 次/秒测距、UDP 通信，IP `192.168.123.120`；默认网口输出。
点云坐标系 L：原点在底座安装面中心，+X 与出线方向相反，+Z 垂直底面向上。
外参未标定，见第 5 节。

## 2. 网络与本机对应关系

| 项 | 值 |
|---|---|
| 雷达 IP | `192.168.123.120` |
| 雷达端口 | cmd 56100 / push 56200 / point 56300 / imu 56400 / log 56500（UDP） |
| 控制 PC 有线网卡 | `enp7s0f1`，本机 `192.168.123.170`（DHCP） |
| 机器人地址 | `192.168.123.164` |

雷达与机械臂 DDS 控制都在 `192.168.123.0/24`，靠 UDP 端口区分，**可共存**，
不需要为雷达拔掉机械臂网线。

**三个已知坑**（来自 `unitree_g1_vibes` 的实际配置）：

1. `unitree_g1_vibes/mid360_config.json` 的 `host_ip` 写的是 `192.168.123.222`
   （旧机器）。本项目控制 PC 是 `192.168.123.170`，本包提供的
   `src/g1_lidar/config/MID360_config.json` 已改为 `.170`；换主机时须同步改。
2. `unitree_g1_vibes/lidar_cheatsheet.html` 用 `enp68s0f1` 和 ROS Noetic；
   本项目是 `enp7s0f1` + ROS 2 Humble，构建命令是 `./build.sh humble`。
3. 雷达装在头部/躯干内会扫到机身，`notes.txt` 记录需加近距自遮罩：
   `LIDAR_SELF_FILTER_RADIUS=0.30`、`LIDAR_SELF_FILTER_Z=0.24`。

## 3. 一次性安装上游驱动（真机联网时）

```bash
# Livox-SDK2
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd Livox-SDK2 && mkdir build && cd build
cmake .. && make -j$(nproc) && sudo make install && sudo ldconfig

# livox_ros_driver2（ROS 2 Humble；必须 clone 到 src/ 下）
mkdir -p ~/ws_livox/src && cd ~/ws_livox/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2 && source /opt/ros/humble/setup.bash && ./build.sh humble
cd ~/ws_livox && colcon build && source install/setup.bash

# 把本包的 MID360_config.json 拷到驱动配置位置（核对 host_ip）
cp ~/Desktop/g1-real-robot-debug/src/g1_lidar/config/MID360_config.json \
   ~/ws_livox/src/livox_ros_driver2/config/MID360_config.json
```

## 4. 启动与接口

驱动 launch 默认 `xfer_format=1`（Livox CustomMsg）。本包需要标准
`sensor_msgs/PointCloud2`，必须把 `launch_ROS2/msg_MID360_launch.py` 里的
`xfer_format` 改为 `0`（PointXYZRTLT）后再编译：

```bash
# 终端 1：上游驱动（发 /livox/lidar + /livox/imu）
ros2 launch livox_ros_driver2 msg_MID360_launch.py
ros2 topic hz /livox/lidar          # ~10 Hz

# 终端 2：本包只读桥
cd ~/Desktop/g1-real-robot-debug
source install/setup.bash
ros2 launch g1_lidar lidar.launch.py
# 或在 g1_bringup 里 opt-in（默认关，不影响现有启动）：
ros2 launch g1_bringup g1_bringup.launch.py lidar:=true
```

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar` (in) | `sensor_msgs/PointCloud2` | 上游驱动，`xfer_format=0` |
| `/livox/imu` (in) | `sensor_msgs/Imu` | 上游 IMU，本包仅计数 |
| `/lidar/cloud` (out) | `sensor_msgs/PointCloud2` | 自扫 + 距离滤除后点云，字段布局不变 |
| `/lidar/status` (out) | `std_msgs/String` | 1 Hz JSON 状态：帧数、过滤统计、质心、帧率、帧龄 |

`cloud.py` 是纯 numpy、无 ROS 依赖，可直接 import 做二次开发：
`decode_points` / `xyz_intensity` / `self_filter_mask` / `range_mask` /
`filter_cloud` / `filter_rows` / `summarise_cloud`。

## 5. 外参与 TF（未标定，默认不发）

`mid360_link` 已在 URDF 中占位，但本机 MID-360 相对 `mid360_link` 的真实
安装位姿**没有实测**，因此 `config/lidar.yaml` 里 `publish_tf: false`、
`mount_xyz`/`mount_rpy` 全零，节点启动时会打印警告。测出真实外参后再填：

```bash
ros2 launch g1_lidar lidar.launch.py publish_tf:=true parent_frame:=mid360_link
```

不要把全零外参当成已标定值去喂定位/建图算法。

## 6. 安全边界（与抓取链路的关系）

- `g1_lidar` 是**只读感知接口**：只订阅传感器话题、只发布点云/状态话题，
  不碰 `/arm_sdk`、关节、手、`/lowstate` 或 MoveIt，**不是抓取安全门禁的一环**。
  可与机械臂栈并存。
- **不能替代 RGB-D 做抓取定位**：MID-360 装在头部/躯干，测距精度约 ±2 cm、
  近距精度下降；桌面 8.5 cm 低抓高、66.4 mm 瓶径的位姿仍以
  `live_scene_server.py`（D435i RGB-D）为唯一事实源（`docs/live-safety.md`）。
  `docs/rsi-architecture.md` 里两个晋升 blocker 与此无关，保持 `false`。
- 雷达的合理用途：SLAM / 定位、导航避障、大范围粗感知、与 RGB-D 互补做
  安全冗余（需真机标定与 canary 后才谈得上进入安全链路）。

## 7. 当前状态与验证边界

- 本包已实现纯离线可验证部分：**23 passed**（`src/g1_lidar/test`，其中
  17 个纯 numpy + 6 个 rclpy 节点测试）；全仓测试无回归。
- 上游 `Livox-SDK2` / `livox_ros_driver2` 尚未在本机编译安装，`enp7s0f1`
  当前 NO-CARRIER（机器人离线），因此**尚未做真机点云上线验证**。
  真机恢复后按第 3、4 节启动，先用 `ros2 topic hz /livox/lidar` 和
  `/lidar/status` 核对帧率与过滤统计，再消费点云。

## 8. 离线 MuJoCo 仿真（无需真机 / 无需上游驱动）

`tools/mujoco_lidar.py` 用 MuJoCo 原生 `mj_multiRay` 在**同一份 URDF→MJCF**
上按 MID-360 视场（360°×59°）发射线，输出点云直接复用 `g1_lidar/cloud.py`
的过滤与统计，也能打包成 `PointXYZRTLT` 的 `sensor_msgs/PointCloud2` 喂给
`G1LidarNode` 做端到端数据流测试（含一条直接调用 `_on_cloud` 的测试）。

```bash
python3 tools/mujoco_lidar.py                        # 默认 3600 射线，打印命中与过滤统计
python3 tools/mujoco_lidar.py --az 720 --el 20 --json out/diag.json --ply out/scan.ply
python3 tools/mujoco_lidar.py --env-only             # 只打桌面/瓶子，无机器人自扫
python3 tools/mujoco_lidar.py --include-head         # 复现真机头部自扫（自遮罩后 0 点）
python3 tools/mujoco_lidar.py --ros --rate 10        # 离线发 /livox/lidar（切勿与真机驱动同开）
```

要在 MuJoCo 图形界面里直接看到点云（青=桌面、橙=瓶、紫=保留的机器人点、红=被滤掉的自扫）：

```bash
DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py
MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py --no-window --still out/lidar.png --view close
```

注意 URDF 的 `head_link` 粗实心碰撞盒把 `mid360_link` 包在里面，默认用
`bodyexclude=head_link` 排除；`--include-head` 可复现 100% 自扫。仿真是
**几何级**射线：无反射强度、测距噪声、非重复扫描累积、运动畸变和 IMU，
只用于算法开发、自遮罩调参和离线数据流测试，不进抓取安全门禁。
数据与保真度边界详见 [docs/mujoco.md](docs/mujoco.md) 的 MID-360 章节。

## 9. 雷达 + 深度相机是否让抓取更好？（离线定量评估）

问题：把 MID-360 加进头部 D435i 的瓶位估计，能不能让 8.5 cm 低抓高更准/更稳？
`tools/grasp_fusion_eval.py` 用 MuJoCo 精确几何做真值、按 MID-360 官方 1σ
（测距 ≤2 cm@10m / ≤3 cm@0.2m，角度 <0.15°）做蒙特卡洛，相机误差取自
`docs/incidents.md` 实测（正常 0.5–0.7 mm，橙盖漏检/手臂遮挡退化 27–40 mm，
I-30/I-31）：

```bash
python3 tools/grasp_fusion_eval.py --json out/fusion_eval.json
```

结论（当前 12-24 瓶位，瓶距雷达 0.547 m）：

| 量 | 雷达单独（官方噪声） | 相机正常 | 相机退化 |
|---|---|---|---|
| 瓶心 xy | **14.7 mm**（p95 22.2） | 0.5–0.9 mm | 27–40 mm |
| 桌面 z@瓶位 | **1.1 mm**（p95 2.7） | 0.9–1.5 mm | — |
| 桌面法向 | **0.69°**（p95 1.08°） | 0.17–0.20° | — |

- **数值加权融合不改善**：相机权重 99.77%，正常帧 0.88 mm→0.88 mm，退化帧
  33.5 mm→33.4 mm。雷达的 15 mm 级噪声对亚毫米级相机既帮不上正常帧，也拉不回
  退化的错误帧（若仍信相机）。
- **雷达可作独立一致性门控，但只能"报警/要求重测"不能"接管定位"**：
  `|cam − lid| > 30 mm` 时正常帧误报 0.05%、退化帧检出 66%；即便超过阈值改信
  雷达，退化帧平均误差仍有 23.4 mm（p95 38 mm），**过不了项目 live 瓶心 ≤20 mm
  门禁**（I-29）。而且相机已有 `orange_cap` 锚点门禁（I-31），大部分退化帧本就
  被相机自己拒绝，雷达冗余的边际收益有限。
- **雷达真正强的是桌面与粗定位**：桌面平面 z 1.1 mm / 法向 0.69° 接近相机水平，
  且不受光照与橙盖颜色影响；适合 SLAM、导航、避障、场景存在性与粗定位。
- **对雷达是乐观估计**：瓶子在 0.50–0.62 m，落在 MID-360 官方「0.1–1 m 内
  低反射/细小/透明目标检测不保证」区间，且是透明 PET；真实回波可能比几何仿真
  更少更差，瓶心误差只会更大。

因此**不为 8.5 cm 精细抓取接入雷达融合**；保持 `g1_lidar` 只读、与抓取安全
门禁解耦。评估为纯离线分析，两个晋升 blocker 与 live RGB-D 门禁均不变。
