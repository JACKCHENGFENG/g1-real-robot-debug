# g1_camera

Unitree `teleimager`（ZMQ，单帧 JPEG）→ `sensor_msgs/Image` + `CameraInfo` + 静态 TF。

```bash
# 机器人上
conda activate teleimager && teleimager-server

# 本机
ros2 launch g1_camera camera.launch.py
ros2 run rqt_image_view rqt_image_view /camera/head/left/image_raw
```

| 文件 | 作用 |
|---|---|
| `frames.py` | 纯 numpy：JPEG 解码、双目拆分、内参矩阵、REP-103 光学坐标系变换 |
| `source.py` | ZMQ 层：配置握手（60000/`GET_DATA`）、只留最新帧的 JPEG 订阅 |
| `node.py` | `rclpy` 节点：按固定频率发布图像和 TF |
| `config/camera.yaml` | 地址、端口、安装位姿、基线、内参 |
| `launch/camera.launch.py` | 启动入口 |

## 话题

| 话题 | 说明 |
|---|---|
| `/camera/head/image_raw` | 640×480 `bgr8`（D435i 彩色流，单目） |
| `/camera/head/camera_info` | 出厂内参 |
| `/camera/head/left|right/image_raw` | 仅当 `binocular: true`（双目拼接帧）时发布 |
| `/camera/<name>/image_raw` | 其他单目相机（如腕部） |

QoS：Best Effort，depth 1。上游 30 Hz，积压比丢帧更糟。

## TF

```
d435_link → camera_head_optical_frame
```

`d435_link` 来自 URDF：它挂在 `torso_link` 下，俯仰 0.831 rad（47.6°），就是
Unitree 给 D435 预留的安装位。`intrinsics` 是从设备读出来的实测值，
`mount_xyz` / `mount_rpy` 仍是 0（假设光学中心与 link 原点重合）。详见
[../../docs/camera-integration.md](../../docs/camera-integration.md)。

## 测试

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_camera -q   # 39 passed
```

`test_source.py` 在回环上起真的 ZMQ 套接字（假 REP 配置服务端 + 假 PUB 推流端），
不需要机器人。
