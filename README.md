# G1 真机调试项目 — Unitree G1 工作区

Unitree G1（29 自由度）的运动规划、遥操作、相机接入与只读机器人智能体层。
代码以 **ROS 2 包**组织，
既可以直接从源码树运行（不需要编译），也可以用 `colcon build` 安装后
`ros2 run` / `ros2 launch`。

```
g1-real-robot-debug/
├── src/                    我们自己的代码，八个 ROS 2 包
│   ├── g1_teleop/          关节级遥操作（CycloneDDS，不用 rclpy）
│   ├── g1_moveit/          状态桥、/arm_sdk 轨迹执行器、Dex3 手桥、MoveIt 配置
│   ├── g1_camera/          teleimager → sensor_msgs/Image 桥接 + 相机 TF
│   ├── g1_lidar/           Livox MID-360 只读点云接口 + 自扫滤除 + 状态
│   ├── g1_bringup/         汇总启动（机械臂 + 相机 + 手 + 可选雷达，只含 launch）
│   ├── g1_core/            共享机器人模型、安全策略、artifact/runlog 合约
│   ├── g1_agent/           只读机器人智能体层（工具 / 安全门 / 审计 / 模型循环）
│   └── g1_rsi/             有界 RSI：Episode / golden 回放 / scorecard / PolicyBundle
├── third_party/            上游仓库，各自独立 git 历史，不纳入本仓库（恢复方法见第 8 节）
│   ├── unitree_ros/        URDF / mesh（约 1.7G）
│   └── unitree/            unitree_sdk2_python、unitree_mujoco
├── scripts/                run_g1_teleop.sh、run_g1_moveit.sh（单实例启停）、robot_ssh.sh（跨 AI SSH）
├── tools/                  fk_test.py（正运动学自检）、urdf2mjcf.py、mujoco_grasp.py、mujoco_lidar.py
│   └── fixtures/           可复现的失败样本（MuJoCo 的默认输入）
├── docs/                   布局说明、相机接入、灵巧手接入、迁移对照、**事故记录**
├── AGENTS.md               **给 AI 助手的第一页（硬规则）**
└── conftest.py             让 pytest 找到 src/ 下的包
```

细节见 [docs/workspace-layout.md](docs/workspace-layout.md)。

> **动真机之前请先读 [AGENTS.md](AGENTS.md) 和 [docs/incidents.md](docs/incidents.md)。**
> 这两份是踩过的坑：手臂暴走、肘部卡进躯干、规划一直失败、抓取压到桌面。
> 用 AI 编程助手的话，`AGENTS.md` / `CLAUDE.md` 会被自动载入。
> 新 AI 会话的最短路径：读 [docs/ai-quickstart.md](docs/ai-quickstart.md)，然后跑
> `./scripts/ai_preflight.sh`（只读；有 BLOCKERS 就不要动真机）。

> **任何 AI 都能登录机器人**：控制 PC 已配置项目专用 SSH key，入口是
> `./scripts/robot_ssh.sh '<command>'`（本机 `ssh g1` 也可用），不再依赖
> `g1_exec`。配置、安全边界和排障见 [docs/robot-ssh.md](docs/robot-ssh.md)。
> 这只是访问通道，机械臂/手爪的动作安全规则不变。

> **2026-12-26 I-67 — 启栈可能触发腿部原地踏步**：两次 `run_g1_moveit.sh start`
> 把 5 个节点并发接入 domain 0 后约 6–8 s，机器人腿突然原地踏步（我方未发任何
> `/arm_sdk` 帧），用户断电处置。单节点/静止对照不触发，整栈并发可复现；具体
> DDS 消息未钉死。2026-12-26 已加 RMW 默认护栏（I-71），但根因未确认、不等同
> 修复。启栈前必读
> [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)，
> 并按 AGENTS 硬规则 14：另开终端运行只读 `tools/loco_watch.py`，用户在场、
> 周围清空、有断电预案；禁止无准备复现。

> **2026-12-26 晚复核（I-68）**：用成功参数 + 显式 CycloneDDS 启栈、右肘
> 0.1 rad 自检，未复现 I-67 型踏步；历史 16 次成功抓取也同为 5 节点并发。
> **5 节点并发不是充分条件、根因仍未定，“错峰启动”不是已验证修复**；测试后
> 曾观察到右腿约 2° 小姿态调整（无命令源，原因未定）。防护仍按硬规则 14。
> 详见 I-68 / 事故报告 §8。

> **2026-12-26 I-73 — SSH 打通后抓取复验**：首次裸 `execute --yes` 因没有
> `--live-target-correction`，约 5.3 mm 瓶心漂移未修正，合手
> `closed without contact`；重新 `prepare` 后按 I-69 完整配方复抓，
> `EXECUTE_OK`、`grasped` 保持 5 s、自动释放回 rest，两次 `loco_watch`
> 均 0 告警、零踏步。**当前标准 execute 配方必须带该 flag**；详见
> [docs/incidents.md](docs/incidents.md) I-73。

---

## 1. 环境

| 项 | 值 |
|---|---|
| ROS 2 | Humble（`/opt/ros/humble`） |
| DDS | CycloneDDS，`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` |
| 消息定义 | `~/unitree_ros2/cyclonedds_ws/install/setup.bash` 提供 `unitree_hg` |
| 有线网卡 | `enp7s0f1`，本机 192.168.123.170（DHCP），机器人 192.168.123.164 |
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
cd ~/Desktop/g1-real-robot-debug
set +u
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
set -u
export PYTHONPATH=$PWD/src:$PYTHONPATH
```

**B. 编译后跑（`ros2 run` / `ros2 launch` 用包名）**

```bash
cd ~/Desktop/g1-real-robot-debug
source /opt/ros/humble/setup.bash
colcon build --packages-select g1_teleop g1_moveit g1_camera g1_lidar g1_bringup g1_core g1_agent g1_rsi
source install/setup.bash
```

八个包都能编译通过。`build/ install/ log/` 已在 `.gitignore` 里。

## 3. 常用命令

| 想做什么 | 命令 |
|---|---|
| 新会话只读体检 | `./scripts/ai_preflight.sh` |
| 只读监视腿部 + IMU（启栈前必须常驻） | `python3 tools/loco_watch.py --duration 1800` |
| Agent 只读能力列表 / 健康报告 | `PYTHONPATH=src python3 -m g1_agent tools` / `... health` |
| 仿真链路（状态桥 + 执行器 + RViz） | `ros2 launch g1_moveit g1.launch.py` |
| 仿真 + MoveIt 规划 | `ros2 launch g1_moveit g1_moveit.launch.py` |
| 真机（有线） | `ros2 launch g1_moveit g1_real.launch.py interface:=enp7s0f1 domain_id:=0` |
| 真机 + 相机一起 | `ros2 launch g1_bringup g1_bringup.launch.py interface:=enp7s0f1 domain_id:=0` |
| 只跑相机 | `ros2 launch g1_camera camera.launch.py` 或 `ros2 launch g1_bringup g1_bringup.launch.py moveit:=false` |
| 只读雷达（需上游驱动） | `ros2 launch g1_lidar lidar.launch.py` 或 `ros2 launch g1_bringup g1_bringup.launch.py lidar:=true` |
| 手臂小幅度测试 | RViz 里 `Planning Group=left_arm`、`Goal State=test_left_elbow_up` |
| 命令行执行增量动作 | `ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10` |
| 回放存好的分段抓取计划 | `ros2 run g1_moveit run_staged_plan --through approach_closed_1 --return` |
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

### 4.1 激光雷达（Livox MID-360）

本机 G1 还搭载了 **Livox MID-360**（不是 Unitree L1/L2），`src/g1_lidar` 是
**只读点云接口**：订阅上游 `livox_ros_driver2` 的 `/livox/lidar`
（`xfer_format=0`，PointXYZRTLT），滤除头部/躯干自扫与超距点，发布
`/lidar/cloud` 和 1 Hz 的 `/lidar/status`（JSON）。它不碰 `/arm_sdk`、
不参与抓取安全门禁；MID-360 厘米级精度也不替代 D435i 做桌面抓取定位。
上游驱动安装、网络配置、外参未标定的说明见
[docs/lidar-integration.md](docs/lidar-integration.md)。真机停摆期也可用
`python3 tools/mujoco_lidar.py` 在 MuJoCo 里离线仿真 MID-360 射线并喂给
`g1_lidar` 节点做数据流测试（几何级仿真，详见 `docs/mujoco.md`）。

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
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q   # 811 passed
python3 tools/fk_test.py                                      # 正运动学自检
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 是必须的：本机 anyio/pytest 版本冲突会
让插件自动加载失败。

## 6.5 MuJoCo 预演

`tools/urdf2mjcf.py` 把 **`g1_moveit` 用的同一份 URDF**（含 14 个手指关节、两个
抓取帧）转成 MJCF，所以仿真里的机器人就是规划器眼里的机器人（55 个 link 的正运动
学与 URDF 完全一致，0.0000 mm）。**当前抓取**用当前瓶场景 + 分段计划回放：

```bash
pip3 install --user mujoco                     # 一次性
# 回放当前分段计划（--long-table 用计划里的长桌 guard）；--close-thumb-delay 预演 I-64 分阶段合手
python3 tools/mujoco_play_staged.py --long-table --close-thumb-delay 1.0
# 交互查看（只在本机，不动真机）
DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_staged.py \
    --plan tools/fixtures/moveit_plan_staged.json --close-thumb-delay 1.0 --long-table
```

回放直接使用计划内嵌的 `scene` 与 43 关节 `start_state`，所以旧计划也能对它当时
的场景复现。`tools/mujoco_grasp.py` / `mujoco_view_bottle.py` 是 2026-12-14 蓝盒子
失败样本的历史工具，只用于复现 I-5/I-9；**`failed_grasp_plan.json` 会把小臂压到
桌面上、末端差 9 cm、全程没碰到物体——不要重放它。**
结论和边界（哪些能信、哪些不能信）写在 [docs/mujoco.md](docs/mujoco.md)。

## 6.6 机器人智能体层（只读）

2026-12-16 新增 `src/g1_agent`。这是**执行层之上的 Agent 层**，不替换
`g1_moveit` / `g1_camera`；它把已有信息包装成有 schema、风险等级和安全门的
工具，并记录每次运行的审计日志。当前**只注册只读能力，没有动作工具**；世界
状态是 `tools/fixtures` 的带时间戳快照，明确标记 `live=false`。

```bash
cd ~/Desktop/g1-real-robot-debug
PYTHONPATH=src python3 -m g1_agent tools          # 列出能力和风险等级
PYTHONPATH=src python3 -m g1_agent inspect-plan   # 只读计划摘要
PYTHONPATH=src python3 -m g1_agent health         # 组合 preflight / 世界 / 计划检查
```

`ask` 需要一个 OpenAI-compatible 模型环境变量（`G1_AGENT_LLM_BASE_URL`、
`G1_AGENT_LLM_MODEL`、`G1_AGENT_LLM_API_KEY`）；密钥不写进仓库。结构和后续
实时闭环/动作层计划见 [docs/agent-architecture.md](docs/agent-architecture.md)
与 [src/g1_agent/README.md](src/g1_agent/README.md)。动作工具在实时闭环完成
之前不得启用（硬规则 10/11）。

## 6.7 重启后的快速抓取流程

每次重启后瓶子/机器人的相对位置可能变，不能直接重放旧计划。当前标准 =
**0° 竖直手掌 + 8.5 cm 抓高 + 拇指延后 1.0 s**（前向+侧向接近；要求瓶位
`x≲0.39 m`，见 incidents I-66）。2026-12-26 I-69 / I-73 已用同一配方复验
（I-73 含 `--live-target-correction`）。完整步骤、失败收尾和参数说明见
[docs/fast-grasp.md](docs/fast-grasp.md)；历史状态见
[docs/status-log.md](docs/status-log.md)。

> **启栈风险（I-67，2026-12-26）**：`execute` 会调用 `run_g1_moveit.sh start`，
> 当前整栈并发启动可能触发腿部原地踏步。执行前必须按 AGENTS 硬规则 14：
> 另开终端常驻 `python3 tools/loco_watch.py --duration 3600`（只读、确认有
> `/lowstate`）、用户在场、周围清空、断电预案；已加的 RMW 默认护栏不替代这些
> 步骤。
> 详见 [docs/leg-stepping-incident-2026-12-26.md](docs/leg-stepping-incident-2026-12-26.md)。

```bash
# 1) 机器人开机后：释放 /arm_sdk 占用、让出相机
python3 tools/robot_services.py switch g1_arm_example off
python3 tools/robot_services.py switch video_hub_pc4 off
# 等 3–5 s 后用项目共享 SSH 入口在机器人后台启动只读 live scene（任意 AI 可用）：
#   ./scripts/robot_ssh.sh 'setsid nohup /usr/bin/python3 /home/unitree/live_scene_server.py \
#       --host 192.168.123.164 --port 8765 --known-radius 0.0332 \
#       >/tmp/live_scene_server.log 2>&1 </dev/null &'

# 2) 控制 PC：准备（只读 + 离线，不动臂；会刷新夹具、重测、重规划、跑 MuJoCo 预演）
./scripts/g1_grasp_session.sh prepare --sim-verify --forward-approach \
  --side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0.0 \
  --grasp-height-above-table 0.085 --approach-down-deg 0 --close-thumb-delay 1.0

# 3) 把新数字给用户看，得到明确确认后才执行：
./scripts/g1_grasp_session.sh execute --yes \
  --forward-stage-checkpoints --scene-timeout 10 --close-thumb-delay 1.0 \
  --gravity-waist --live-target-correction --live-table-angle-tol-deg 4.0 \
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 --return-attempts 2 \
  --return-after-close --post-run-hold-s 5

# 4) 中止/收尾（停相机服务、恢复视频）：
./scripts/g1_grasp_session.sh cleanup
```

`prepare` 只读刷新姿态/手态、重测桌面/瓶子、离线重规划并打印数字，不发送手臂
命令；`--sim-verify` 会用同一 `--close-thumb-delay` 回放分阶段合手。`execute`
校验计划和场景哈希、只关闭 `g1_arm_example`、启动一次真机栈、先做右肘 0.1 rad
自检，再运行 `run_live_grasp`：整个接近/张手/下探/合手在同一个 arm_sdk 会话里，
每个臂段前从当前实测状态和实时场景重新规划；成功 5 s 保持后开手释放、同栈回
rest，**仍不抬升**。`--close-thumb-delay` 在 execute 省略时继承 prepare 的
preview 值；显式不同值会告警。省略 prepare 的全部 flags 会退回旧默认
（30°/10 cm/同时合手），不是 I-66 标准。

**2026-12-24 最新结果（I-64/I-65/I-66）**：`0°/8.5 cm/拇指延后 1.0 s` 两次
真机 `EXECUTE_OK`（瓶心 `(0.37893,0.00362)` / `(0.38121,0.01623)`，接近 10 段
59.0/55.8 s，5 s 保持健康，回 rest 9.5/9.1 mrad），用户确认“可以的，还不错”
并录像；12-23 的 15°/10 cm 分阶段合手也夹住过。详见
[docs/incidents.md](docs/incidents.md) I-64/I-65/I-66 与
`log/g1_agent/evidence_2026-12-24_upright_low_grasp/`。

## 6.8 自进化（有界 RSI）架构评估

仓库已有确定性执行/安全内核、版本化 artifact、运行记录、I-66 的事故记录、
811 个测试和 MoveIt/MuJoCo 离线验证，具备做**有界 RSI（Safety-Constrained
RSI）**的良好基础；缺的是统一 Episode、自动评测 scorecard、versioned
PolicyBundle 与“提议→离线评测→人工审批→小规模 canary→晋升/回滚”的闭环。
**P0/P1 首批离线闭环已在控制 PC 上跑通**：26 个历史 run 的 Episode、
8 个 golden 场景、PolicyBundle（baseline + candidate）、策略回放 coverage
（2/7 -> 7/7）、候选 scorecard、708 passed；candidate 因热事件/真机
canary 未做而 **未晋升**。下一步是热预算/暂停恢复、多计划选择和人工
canary，不要做无人监督的自修改安全内核或自动上真机。
完整分层、可变/冻结边界、Episode/PolicyBundle 草案、首批实验（25 cm 计划
选择、热预算/暂停恢复、遮挡离群、回位策略）和 P0–P4 路线见
[docs/rsi-architecture.md](docs/rsi-architecture.md)。

```bash
# P0（纯离线，不连接机器人）：导出历史 run → 跑 golden 场景 + pytest → scorecard
python3 tools/rsi_episode.py export-all --runs-root log/runs --out-dir log/episodes --skip-errors
python3 tools/rsi_episode.py export \
  --run log/runs/20261219T080459Z-grasp_execute-743199-ab7399 \
  --log log/g1_agent/grasp_execute_2026-12-19_retry11_checkpoint.log \
  --annotation scenarios/annotations/I45.json
python3 tools/rsi_eval.py --label baseline --run-tests \
  --plan log/runs/20261219T080459Z-grasp_execute-743199-ab7399/plan.json
```

2026-12-19 实测：26 个 Episode 有效；8 个 golden 场景全过；708 passed；
baseline scorecard 位于 `log/rsi/scorecards/`。这只验证离线经验/评测闭环，
**没有发送任何机器人动作**。

### 6.8.1 P1：PolicyBundle 与候选对比（纯离线）

```bash
python3 tools/rsi_policy.py list
python3 tools/rsi_policy.py diff \
  --base policies/grasp/baseline.yaml \
  --candidate policies/grasp/candidate_grace20.yaml
python3 tools/rsi_policy.py flags --policy policies/grasp/candidate_grace20.yaml

# baseline 与 candidate 各跑一次 scorecard（candidate 用 baseline 对比）
python3 tools/rsi_eval.py --label baseline-p1 \
  --policy policies/grasp/baseline.yaml --run-tests \
  --plan log/runs/20261219T080459Z-grasp_execute-743199-ab7399/plan.json \
  --out log/rsi/scorecards/P1-baseline.json
python3 tools/rsi_eval.py --label candidate.grace20 \
  --policy policies/grasp/candidate_grace20.yaml \
  --baseline log/rsi/scorecards/P1-baseline.json --run-tests \
  --plan log/runs/20261219T080459Z-grasp_execute-743199-ab7399/plan.json \
  --out log/rsi/scorecards/P1-candidate-grace20.json
```

2026-12-19 实测：baseline coverage **2/7**；candidate coverage **7/7**；
golden 8/8、pytest 708、`overall_pass=True`；但
`promotion_ready=False`（blockers：`thermal_peak_114c`、
`auto_return_retry_real_unverified`）。`grasp_session execute --policy-bundle`
为 opt-in，默认行为不变；显式 CLI 覆盖 policy 并打印 warning；本机测试
**未运行真机 execute**。`g1_agent` 新增 6 个只读 RSI 工具（仍无动作工具）。

## 7. 安全（真机必读）

- **启动整栈可能触发腿部原地踏步（I-67，2026-12-26）。** 两次整栈并发启动后
  6–8 s 腿原地踏步、用户断电，我方未发 `/arm_sdk` 帧；单节点/静止对照不触发，
  根因未完全钉死。**在代码级缓解验证前，启栈必须另开终端运行只读
  `tools/loco_watch.py`，用户在场、周围清空、有断电预案；不得无准备复现。**
  另：2026-12-26 晚 I-68 复核（成功参数启栈 + 右肘自检）未复现踏步；历史
  16 次成功也同为 5 节点并发，**根因仍未定，错峰启动未验证**。
- **`/lowcmd` 归机器人自己的步态控制器所有**（约 990 Hz）。`g1_teleop` 会写
  全部 29 个电机，包括腿，**在能行走模式下绝不能对真机运行**。它只用于仿真或
  机器人被吊起/趴下的场景。
- 机械臂走的是 `/arm_sdk` 协议：`motor_cmd[29].q` 里存的是**权重**，0→1 接管、
  1→0 交还。执行器只在收到合法轨迹后才爬权重；默认 5 秒没新目标自动交还，
  多步序列把 `auto_release_after` 调到 ≥20 秒（见 I-14 和 `docs/ai-quickstart.md`）。
- 三层防护叠加：URDF 关节限位 → 执行器 slew 限速（默认 0.15 rad/s）→
  单关节相对当前位姿的最大位移 `max_excursion`（默认 0.6 rad）。
- `max_excursion` 是故意的保守值。7 自由度手臂有冗余，只给末端位姿时规划器会
  选出奇怪解：实测末端拖 3 cm 会让 `left_shoulder_yaw_joint` 转 1.08 rad。
  所以自由拖动大多会被拒，这是正确行为；用小幅度命名状态（`test_left_elbow_up` 等）。
- 停止执行器用 `kill -INT`（触发降权重释放）。只关 RViz 不会交还手臂。
- **arm_sdk 交接/释放会动到另一只手臂。** 右臂轨迹不命令左臂，但释放时左臂
  可能被内置控制器带走；I-14 中左闭合手进入左髋 8.2 mm。停栈后必须刷新
  `current_pose.json` / `current_hands.json`，重跑 `./scripts/ai_preflight.sh`，
  并在 MoveIt 中确认当前姿态有效；姿态变了就重规划。分段计划现在保存完整
  43 关节 `start_state`，`run_staged_plan` 会核对并拒绝过期计划。

## 8. `third_party/` 怎么恢复

这三个目录不纳入本仓库历史（详见 `.gitignore`），它们是上游代码。新机器上
可以按下面的命令重建；提交号是本次验证过的那一版：

```bash
mkdir -p third_party/unitree

git clone https://github.com/unitreerobotics/unitree_ros.git \
  third_party/unitree_ros
git -C third_party/unitree_ros checkout deeb607

git clone https://github.com/unitreerobotics/unitree_mujoco.git \
  third_party/unitree/unitree_mujoco
git -C third_party/unitree/unitree_mujoco checkout c598f10

git clone https://github.com/unitreerobotics/unitree_sdk2_python.git \
  third_party/unitree/unitree_sdk2_python
git -C third_party/unitree/unitree_sdk2_python checkout 814556d
```

`third_party/unitree_ros` 约 1.7G（主要是 mesh），不想拉历史可以加
`--filter=blob:none`。`third_party/unitree/opt` 是本机安装的 SDK 产物，不属于
上游仓库，也不入库。

上一轮数据丢失后是用 `git restore .` 从 `third_party/unitree_ros` 自己的
git 历史恢复的，所以本地已有的 `.git` 目录**不要删除**。
