# g1_lidar

读取本机 G1 搭载的 **Livox MID-360** 点云 → 自扫滤除 + 距离门控 → 过滤后的
`sensor_msgs/PointCloud2` + JSON 状态。**只读感知接口，不写机器人。**

> 雷达是 Livox MID-360（不是 Unitree L1/L2），详见
> [../../docs/lidar-integration.md](../../docs/lidar-integration.md)。

## 启动

上游 `livox_ros_driver2`（ROS 2 Humble，`xfer_format=0`）必须先跑起来：

```bash
# 终端 1： Livox 驱动（需先编译 Livox-SDK2 + livox_ros_driver2）
source ~/ws_livox/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py

# 终端 2：本包只读桥
ros2 launch g1_lidar lidar.launch.py
```

查看：

```bash
ros2 topic hz /livox/lidar          # 上游 ~10 Hz
ros2 topic echo /lidar/status       # 帧数 / 过滤统计 / 质心 / 帧率
ros2 run rviz2 rviz2                # Fixed Frame = livox_frame，加 /lidar/cloud
```

| 文件 | 作用 |
|---|---|
| `cloud.py` | 纯 numpy：PointCloud2 字段解析、自扫死区、距离门控、行过滤、统计、TF 四元数 |
| `node.py` | `rclpy` 只读节点：订阅 `/livox/lidar` + `/livox/imu`，发布 `/lidar/cloud` + `/lidar/status` |
| `config/lidar.yaml` | 话题、自扫半径/高度、距离门、TF 开关 |
| `config/MID360_config.json` | 给 `livox_ros_driver2` 用的 MID-360 配置模板（host_ip 已按本项目控制 PC 填写） |
| `launch/lidar.launch.py` | 启动入口 |

## 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/livox/lidar` (in) | `sensor_msgs/PointCloud2` | 上游 `livox_ros_driver2`（`xfer_format=0`，PointXYZRTLT） |
| `/livox/imu` (in) | `sensor_msgs/Imu` | 上游 IMU，本包只计数不转发 |
| `/lidar/cloud` (out) | `sensor_msgs/PointCloud2` | 自扫 + 距离滤除后的点云，字段布局不变 |
| `/lidar/status` (out) | `std_msgs/String` | JSON 状态（1 Hz 节流） |

QoS：Best Effort，depth 1（过期帧比丢帧更糟）。

## 安全边界（重要）

- 本节点**只订阅传感器话题、只发布点云/状态话题**，不碰 `/arm_sdk`、关节、手、
  `/lowstate` 或 MoveIt，**不是抓取安全门禁的一部分**。
- 与机械臂栈可并存，但**不能用于厘米级抓取定位**：MID-360 在头部/躯干、
  ±2 cm 精度、近距精度下降，桌面低抓高瓶位仍以 `live_scene_server.py`（D435i RGB-D）
  为唯一事实源。详见 [../../docs/lidar-integration.md](../../docs/lidar-integration.md)。
- 静态 TF 默认关闭：`mid360_link` Mount 外参未标定，不能凭猜测发变换。

## 测试

```bash
set +u; source /opt/ros/humble/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest src/g1_lidar/test -q   # 23 passed
```
