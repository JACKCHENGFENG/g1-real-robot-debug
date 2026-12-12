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
| `/camera/head/image_raw` | `sensor_msgs/Image` | 640×480 `bgr8`（当前 D435i 彩色流） |
| `/camera/head/camera_info` | `sensor_msgs/CameraInfo` | 出厂内参 |
| `/camera/head/left/image_raw` | `sensor_msgs/Image` | 双目模式才有，左目 640×480 |
| `/camera/head/right/image_raw` | `sensor_msgs/Image` | 双目模式才有，右目 640×480 |

发布哪些话题由**机器人上报的配置**决定：`binocular: true` 就拆成左右两路，
`false` 就发单路 `/camera/<名字>/image_raw`。当前头部是单目彩色，所以是后者。

QoS 是 **Best Effort / depth 1**，和图像流匹配。RViz 的 Image 显示默认也是
Best Effort，所以能直接连上。

### TF

```
d435_link
└── camera_head_optical_frame
```

双目模式下是两个：`camera_head_left_optical_frame`、`camera_head_right_optical_frame`，
分别偏 body `+y` / `-y` 半个基线。

`d435_link` 由 `robot_state_publisher` 从 URDF 发布（`torso_link` 下的固定关节），
所以单独跑相机时这条链是断的——要看到完整 TF 树得同时跑机械臂那一套。

光学坐标系按 REP-103：x 向右、y 向下、z 向前。从 body 坐标系
（x 前、y 左、z 上）到光学的转换是固定的 `rpy = (-π/2, 0, -π/2)`，
只在 `frames.optical_pose()` 一处实现，并有单元测试断言三个轴的方向。

## 5. 当前哪些是实测，哪些还是假设

| 参数 | 状态 | 依据 |
|---|---|---|
| `intrinsics.*` | **实测** | 从 D435i 读出的出厂标定：fx 604.12 / fy 603.75 / cx 323.27 / cy 244.26，畸变全 0 |
| `parent_frame` | **推断** | `d435_link` 是 URDF 给 D435 预留的安装位（`torso_link` 下俯仰 0.831 rad）。实测画面朝下俯视地面，与该俯仰一致；用 `head_link` 会朝前看，与画面不符 |
| `mount_xyz` / `mount_rpy` | **假设** | 全 0，即光学中心与 `d435_link` 原点重合。没做手眼/棋盘格标定 |
| `baseline` | **未使用** | 头部当前是单目彩色流（`binocular: false`），该参数不生效 |

内参没填时 `CameraInfo` 发的是零矩阵，不是编一个看起来合理的值——编出来的内参
会让下游投影、点云、抓取全都错得很自然。现在填的是设备自己的出厂值，所以
`d` 全 0 在这里是**精确**的，不是简化。

要进一步提高精度（尤其点云对齐），仍需手眼标定来量 `mount_xyz` / `mount_rpy`。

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

## 9. 真机实测记录（2026-12-12）

机器人走 Wi-Fi（192.168.10.183），头部是 **Intel RealSense D435i**
（序列号 243122075771，固件 05.15.01.55），`teleimager-server --rs`。

| 项 | 结果 |
|---|---|
| 配置握手（60000 / `GET_DATA`） | 成功，回报 `type: realsense`、640×480、`binocular: false`、`zmq_port: 55555` |
| 纯 ZMQ 收流（不经 ROS） | 31.4 fps，单帧 JPEG 约 72 KB |
| ROS 发布 | 25–30 fps（随 Wi-Fi 抖动），单核 19–23% |
| 帧间隔 | 链路好时 mean 33.6 ms、p95 34.3 ms |
| 内参 | fx 604.12 / fy 603.75 / cx 323.27 / cy 244.26，畸变全 0 |
| TF | `d435_link → camera_head_optical_frame`，四元数 (-0.5, 0.5, -0.5, 0.5) |

⚠️ 机器人当时连的是 **2.4 GHz 的 `aterm-c1f973-g`（ch1, 20 MHz）**，不是笔记里
推荐的 5 GHz `aterm-c1f973-a`。640×480 JPEG × 30 fps ≈ 17 Mbit/s，在拥挤的
2.4G 信道上会抖，这就是帧率在 25–30 之间波动的原因。换 5 GHz 会更稳。

### 两个必须记住的坑

**1. `msg.data = bytes` 慢 100 倍。** rclpy 把 `uint8[]` 存成 `array.array("B")`，
赋 `bytes` 会逐元素走 Python：实测 640×480 一帧 **107 ms**——8.6 MB/s 上限、
吃掉一整个核、帧率被压到 8.6 fps。换成 `array.array("B", payload)` 是 C 层
memcpy：赋值 0.00 ms，`publish` 1.1 ms（819 MB/s）。代码里已改，注释也在。

**2. `ROS_DOMAIN_ID` 别超过约 233。** CycloneDDS 端口是
`7400 + 250 × domain_id`，250 域算出 69900，超出 16 位端口范围，建域失败，
报错是没头没脑的 `failed to create domain, error Error`。

## 10. 排障

| 现象 | 原因 / 处理 |
|---|---|
| `teleimager did not answer ...; using local camera config` | 机器人上服务没起，或 IP 不对。节点会退回本地 YAML，图像仍是空的 |
| 图像话题存在但没数据 | 服务起了但相机没被枚举到。机器人上 `ls -l /dev/video0`、`lsusb \| grep 2ca3` |
| `no frames for 5.0s` | 订阅建立但收不到。查 `head_zmq_port` 是否和服务端配置一致 |
| 画面左右反了 | `mount_rpy` 的 yaw 量错了，或者基线符号弄反了 |
| 点云整体偏 | `mount_xyz` / `intrinsics` 没填 |
| `CameraInfo` 全是 0 | 没加载参数文件。`ros2 run g1_camera camera` 单跑用的是内置默认值，走 `ros2 launch` 或传 `--params-file` |
| `failed to create domain, error Error` | CycloneDDS 建域失败：`CYCLONEDDS_URI` 指定的网卡没插，或 `ROS_DOMAIN_ID` 太大（端口 = 7400 + 250 × id，超过约 233 就溢出 16 位） |
| 改了 `CYCLONEDDS_URI` 却没生效 | CycloneDDS 在第一次 `import rclpy` 时锁定该变量。必须在进程启动前设好；测试里就放在 conftest 而不是 fixture |
| 帧率只有 8–10 fps 且吃满一个核 | 老 bug：`msg.data = bytes` 会逐元素转换，见第 9 节 |

## 11. 下一步可以考虑

1. 量 `mount_xyz` / `mount_rpy` / `baseline`，填进配置；
2. 棋盘格标定，填内参；
3. 加深度（双目立体匹配，或者换 D435 走官方 `realsense2_camera`）；
4. 用 `octomap_server` 把点云喂给 MoveIt 做避障；
5. 抓取时用 `tf2` 把目标从相机坐标系转到 `left_hand_palm_link`。
