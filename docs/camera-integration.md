# 相机接入

## 1. 这台机器上已有的三路相机

| 相机 | 现状 | 通路 | 状态 |
|---|---|---|---|
| 头部双目 | Unitree 官方 `teleimager` 服务 | ZMQ 55555 / WebRTC 60001 | **已接入 ROS 2** |
| 左右腕部 | 同一服务，配置里有，未必装 | ZMQ 55556 / 55557 | 代码支持，默认关闭 |
| DJI Action 4 | G1 端 gstreamer 硬件编码推流 | TCP 5002 / UDP 5001 | 未接入（另一条路） |

另外 URDF 里预留了 RealSense 位：

```
<link name="d435_link" />
<joint name="d435_joint" type="fixed">
  <origin xyz="0.0576235 0.01753 0.42987" rpy="0 0.8307767239493009 0" />
  <parent link="torso_link" />
  <child link="d435_link" />
</joint>
```

也就是说如果换外置 D435，`parent_frame:=d435_link` 并把 `mount_xyz`/`mount_rpy`
留零即可，不需要改 URDF。

## 2. teleimager 的协议（对着官方客户端核过）

不是猜的，是从 `~/Desktop/teleimager/src/teleimager/image_client.py` 读出来的：

**配置** — ZMQ `REQ`/`REP`，端口 60000。客户端发字面量 `b"GET_DATA"`，
服务端回一个 JSON：

```json
{
  "head_camera":       {"zmq_port": 55555, "image_shape": [480, 1280],
                        "binocular": true,  "fps": 30, "enable_zmq": true},
  "left_wrist_camera": {"zmq_port": 55556, "image_shape": [480, 640], ...},
  "right_wrist_camera":{"zmq_port": 55557, "image_shape": [480, 640], ...}
}
```

**视频** — ZMQ `PUB`/`SUB`。每条消息是**单帧完整 JPEG**，没有 multipart 信封、
没有 metadata 部分。订阅空前缀。

`head_camera` 是 `binocular: true`，`image_shape: [480, 1280]`：
两个 640×480 传感器**并排拼在一张图里，左半是左目**。

## 3. 数据流

```
机器人                                   本机
┌──────────────┐   ZMQ 60000 GET_DATA   ┌─────────────────────────────┐
│ teleimager   │◄───────────────────────│ g1_camera.node              │
│              │                        │                             │
│ head 55555   │─── JPEG (单帧) ───────►│ SUB 只留最新一帧            │
│ wrist 55556  │                        │   → cv2.imdecode → bgr8     │
│ wrist 55557  │                        │   → 双目拆左右              │
└──────────────┘                        │   → Image + CameraInfo      │
                                        │   → 静态 TF                 │
                                        └─────────────────────────────┘
```

三条设计取舍：

1. **只留最新帧**（`RCVHWM=1` + 单槽覆盖）。相机 30 Hz，下游慢一帧就应该丢帧，
   而不是积压 500 ms 后发出一串过期画面。跳过的帧会计进 `stats.dropped`，
   用来区分「链路慢」和「根本没在发」。
2. **JPEG 在消费侧解码**，不在接收线程里解。解码可能几毫秒，不能挡住 ZMQ 收包。
3. **`bgr8` 而不是 `rgb8`**：`cv2.imdecode` 给的就是 BGR，少一次 cvtColor。

## 4. 怎么跑

机器人上（只需一次）：

```bash
ssh unitree@192.168.123.164
conda activate teleimager
teleimager-server
```

本机：

```bash
ros2 launch g1_camera camera.launch.py
# 或连机械臂一起
ros2 launch g1_bringup g1_bringup.launch.py interface:=enp7s0f1 domain_id:=0
# 不看机械臂
ros2 launch g1_bringup g1_bringup.launch.py moveit:=false
```

看画面：

```bash
ros2 run rqt_image_view rqt_image_view /camera/head/left/image_raw
```

或者在 `g1.rviz` 里勾上 `Camera`（已经指向 `/camera/head/left/image_raw`）。

### 话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/camera/head/left/image_raw` | `sensor_msgs/Image` | 左目 640×480 `bgr8` |
| `/camera/head/right/image_raw` | `sensor_msgs/Image` | 右目 640×480 |
| `/camera/head/left/camera_info` | `sensor_msgs/CameraInfo` | |
| `/camera/head/right/camera_info` | `sensor_msgs/CameraInfo` | |

单目相机（腕部、或 `head_binocular:=false`）发布 `/camera/<名字>/image_raw`。

QoS 是 **Best Effort / depth 1**，和图像流匹配。RViz 的 Image 显示默认也是
Best Effort，所以能直接连上。

### TF

```
head_link
├── camera_head_left_optical_frame
└── camera_head_right_optical_frame
```

光学坐标系按 REP-103：x 向右、y 向下、z 向前。从 body 坐标系
（x 前、y 左、z 上）到光学的转换是固定的 `rpy = (-π/2, 0, -π/2)`，
只在 `frames.optical_pose()` 一处实现，并有单元测试断言三个轴的方向。
基线方向也在这里：左目在 body `+y`（左）半个基线，右目在 `-y`。

## 5. 还差什么：三个必须实测的量

代码结构就位，但下面三个量我**没有真机数据**，默认值只是占位：

| 参数 | 默认 | 怎么定 |
|---|---|---|
| `mount_xyz` / `mount_rpy` | 全 0（相机坐标系与 `head_link` 重合） | 量头部相机相对 `head_link` 的安装位置和俯仰角；量好后填 `config/camera.yaml` |
| `baseline` | 0.06 m | 量两个镜头中心距 |
| `intrinsics.fx/fy/cx/cy` | 0（未标定） | 用棋盘格标定 |

**未标定时 `CameraInfo` 发布零矩阵而不是编一个值**。这是故意的：编出来的
内参会让下游投影、点云、抓取全都错得很自然。零矩阵一眼就能看出没标定。
RViz 的图像显示不需要内参，所以现在就能看图。

标定完在 `src/g1_camera/config/camera.yaml` 里填：

```yaml
    intrinsics:
      fx: 500.0      # 像素
      fy: 500.0
      cx: 319.5
      cy: 239.5
```

## 6. 想加腕部相机

`config/camera.yaml` 里把开关打开，端口按 teleimager 的配置：

```yaml
    left_wrist_enabled: true
    left_wrist_zmq_port: 55556
    right_wrist_enabled: true
    right_wrist_zmq_port: 55557
```

节点会自动为它们建订阅和发布，但是**TF 还是错的**：现在所有相机都挂在
`head_link` 上。腕部需要各自的父链接，得给 `PARAMETERS` 加
`left_wrist_parent_frame` 一类参数，然后在 `_publish_transforms()` 里按相机名
取对应的父链接、mount 和 offset。这是下一步真正要改的地方，不是配个开关就行。

## 7. 和其他方案的关系

**DJI Action 4（TCP 5002）** — 现在是 G1 端 gstreamer 把 MJPEG 解了、NVENC 编成
H.264/MPEG-TS 推出来，PC 端 `~/Desktop/robot/camera.py` 用 ffmpeg 显示。这条路
要接进 ROS 2，得在 ROS 节点里起 ffmpeg 子进程解 H.264，比 teleimager 的
「单帧 JPEG」复杂。除非确实需要外挂相机的画质，否则不建议两套并存。

**为什么不让 ROS 节点直连 /dev/video0** — G1 的相机挂在机器人上，本机没有设备。
除了走网络没有别的路径。远程拉 UVC 比在机器人上跑 teleimager 麻烦得多。

## 8. 没有机器人怎么测

`g1_camera` 的测试完全不碰真机：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_camera -q   # 39 passed
```

- `frames` 的测试是纯 numpy（拆图、内参、四元数、REP-103 轴向）；
- `source` 的测试在**回环上起真的 ZMQ 套接字**，包括一个假的 REP 配置服务端和一个
  PUB 推流端。慢加入（slow joiner）问题是真的被测到了，不是被 mock 掉。

如果想连节点一起验证，可以起假 teleimager 再跑节点，实测输出：

```
config request was GET_DATA : True
left images                 : 5
encoding/step               : bgr8 1920
frame_id                    : camera_head_left_optical_frame
size / data bytes           : 640x480 921600
tf_static children          : camera_head_left_optical_frame, camera_head_right_optical_frame
```

注意：本机跑本地 DDS 测试时要用回环网卡，否则会去绑 `enp7s0f1`：

```bash
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
```

## 9. 排障

| 现象 | 原因 / 处理 |
|---|---|
| `teleimager did not answer ...; using local camera config` | 机器人上服务没起，或 IP 不对。节点会退回本地 YAML，图像仍是空的 |
| 图像话题存在但没数据 | 服务起了但相机没被枚举到。机器人上 `ls -l /dev/video0`、`lsusb \| grep 2ca3` |
| `no frames for 5.0s` | 订阅建立但收不到。查 `head_zmq_port` 是否和服务端配置一致 |
| 画面左右反了 | `mount_rpy` 的 yaw 量错了，或者基线符号弄反了 |
| 点云整体偏 | `mount_xyz` / `intrinsics` 没填 |
| `CameraInfo` 全是 0 | 没标定，见第 5 节。这是预期行为 |

## 10. 下一步可以考虑

1. 量 `mount_xyz` / `mount_rpy` / `baseline`，填进配置；
2. 棋盘格标定，填内参；
3. 加深度（双目立体匹配，或者换 D435 走官方 `realsense2_camera`）；
4. 用 `octomap_server` 把点云喂给 MoveIt 做避障；
5. 抓取时用 `tf2` 把目标从相机坐标系转到 `left_hand_palm_link`。
