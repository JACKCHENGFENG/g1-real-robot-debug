# G1 真机调试项目 — Unitree G1 工作区

Unitree G1（29 自由度）的运动规划、遥操作、相机接入与只读机器人智能体层。
代码以 **ROS 2 包**组织，
既可以直接从源码树运行（不需要编译），也可以用 `colcon build` 安装后
`ros2 run` / `ros2 launch`。

```
unitree_ws/
├── src/                    我们自己的代码，五个 ROS 2 包
│   ├── g1_teleop/          关节级遥操作（CycloneDDS，不用 rclpy）
│   ├── g1_moveit/          状态桥、/arm_sdk 轨迹执行器、Dex3 手桥、MoveIt 配置
│   ├── g1_camera/          teleimager → sensor_msgs/Image 桥接 + 相机 TF
│   ├── g1_bringup/         汇总启动（机械臂 + 相机 + 手，只含 launch）
│   └── g1_agent/           只读机器人智能体层（工具 / 安全门 / 审计 / 模型循环）
├── third_party/            上游仓库，各自独立 git 历史，不纳入本仓库（恢复方法见第 8 节）
│   ├── unitree_ros/        URDF / mesh（约 1.7G）
│   └── unitree/            unitree_sdk2_python、unitree_mujoco
├── scripts/                run_g1_teleop.sh、run_g1_moveit.sh（单实例启停）
├── tools/                  fk_test.py（正运动学自检）、urdf2mjcf.py、mujoco_grasp.py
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
colcon build --packages-select g1_teleop g1_moveit g1_camera g1_bringup g1_agent
source install/setup.bash
```

五个包都能编译通过。`build/ install/ log/` 已在 `.gitignore` 里。

## 3. 常用命令

| 想做什么 | 命令 |
|---|---|
| 新会话只读体检 | `./scripts/ai_preflight.sh` |
| Agent 只读能力列表 / 健康报告 | `PYTHONPATH=src python3 -m g1_agent tools` / `... health` |
| 仿真链路（状态桥 + 执行器 + RViz） | `ros2 launch g1_moveit g1.launch.py` |
| 仿真 + MoveIt 规划 | `ros2 launch g1_moveit g1_moveit.launch.py` |
| 真机（有线） | `ros2 launch g1_moveit g1_real.launch.py interface:=enp7s0f1 domain_id:=0` |
| 真机 + 相机一起 | `ros2 launch g1_bringup g1_bringup.launch.py interface:=enp7s0f1 domain_id:=0` |
| 只跑相机 | `ros2 launch g1_camera camera.launch.py` 或 `ros2 launch g1_bringup g1_bringup.launch.py moveit:=false` |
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
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src tools/test -q   # 731 passed
python3 tools/fk_test.py                                      # 正运动学自检
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 是必须的：本机 anyio/pytest 版本冲突会
让插件自动加载失败。

## 6.5 MuJoCo 预演

`tools/urdf2mjcf.py` 把 **`g1_moveit` 用的同一份 URDF**（含 14 个手指关节、两个
抓取帧）转成 MJCF，所以仿真里的机器人就是规划器眼里的机器人（55 个 link 的正运动
学与 URDF 完全一致，0.0000 mm）。`tools/mujoco_grasp.py` 在实测的桌子/物体场景里
重放真机的轨迹：

```bash
pip3 install --user mujoco                     # 一次性
python3 tools/mujoco_grasp.py probe            # 最终位姿的静态干涉
MUJOCO_GL=glfw python3 tools/mujoco_grasp.py run \
    --finger-level 0.55 --render /tmp/g1_mujoco/frames
python3 tools/mujoco_grasp.py run --staged 0.10 --grasp-yaw -90 --servo 6
```

结论和边界（哪些能信、哪些不能信）写在 [docs/mujoco.md](docs/mujoco.md)。
最重要的一条：**录下来的那份 `grasp_plan.json` 会把小臂压到桌面上，末端差 9 cm，
全程没碰到物体——不要重放它。**

## 6.6 机器人智能体层（只读）

2026-12-16 新增 `src/g1_agent`。这是**执行层之上的 Agent 层**，不替换
`g1_moveit` / `g1_camera`；它把已有信息包装成有 schema、风险等级和安全门的
工具，并记录每次运行的审计日志。当前**只注册只读能力，没有动作工具**；世界
状态是 `tools/fixtures` 的带时间戳快照，明确标记 `live=false`。

```bash
cd ~/Desktop/unitree_ws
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

每次重启后瓶子/机器人的相对位置可能变，不能直接重放旧计划。2026-12-16 新增
`./scripts/g1_grasp_session.sh`：

```bash
# 先在机器人上临时释放相机、启动只读 live scene 服务：
#   python3 tools/robot_services.py switch video_hub_pc4 off
#   /usr/bin/python3 /home/unitree/live_scene_server.py \
#       --host 192.168.123.164 --port 8765 --known-radius 0.0332

./scripts/g1_grasp_session.sh prepare --sim-verify
# 先看新的计划数字；只有用户明确确认后才执行：
./scripts/g1_grasp_session.sh execute --yes
# 中止/收尾（停相机服务、恢复视频）：
./scripts/g1_grasp_session.sh cleanup
```

`prepare` 只读刷新姿态/手态、重测桌面/瓶子、离线重规划并打印数字，不发送手臂
命令。`execute` 校验计划和场景哈希、只关闭 `g1_arm_example`、启动一次真机栈、
先做右肘 0.1 rad 自检，再运行 `run_live_grasp`：整个接近/张手/下探/合手在同一个
arm_sdk 会话里，每个臂段前从当前实测状态和实时场景重新规划。它仍要求用户先看
数字并确认。完整流程、当前场景/计划数字和限制见
[docs/fast-grasp.md](docs/fast-grasp.md)。

**2026-12-19 真机进展（I-47/I-48/I-49/I-50）**：17:54 无回撤 25 cm 在下探
第 2 段 `settle timeout 0.062 rad` 中止，同栈自动回位首次成功；19:18 加
20 mm 目标回撤后两段下探全部成功（end err 7.2 mrad），但合手只碰到/推开了
瓶子，未抓住（手在瓶后 ~26 mm；主因是最终合手点被回撤 20 mm）。已实现
**retract-then-forward**（`prepare --descent-retract-x`：回撤竖直下降 →
前移到原抓取目标 → 合手）和 **`execute --return-after-close`**（opt-in，
同栈先回 rest 再停栈；带物体回位需执行前确认）。另一 AI 离线补充了
`--freeze-descent-correction`（opt-in，默认不启用）、C40 证据自检和
blocker 判据；复核后已重建 `g1_moveit`、补全 execute 参数、修正交接 rest
与 freeze 说明。离线 C40 的 MuJoCo 抬升 72.3 mm，**尚未真机复测**。
全仓当前 **731 passed**；机器人当前在线但 preflight BLOCKED（boot rest
腕 roll ~126 mrad、`g1_arm_example` owner），栈停、视频 on。下一次按
[docs/c40-retest-checklist.md](docs/c40-retest-checklist.md) 重新 `prepare`、
展示数字并等明确确认后执行。详见 [docs/incidents.md](docs/incidents.md)
I-47–I-50。

**2026-12-21 真机进展（I-51..I-57）**：`--grasp-height-above-table 0.115`
让前向接近、张手、回撤下降和最后 30 mm 前移全部成功（`h=0.10` 时指尖离桌
9.8 mm 触发 10 mm 桌面 guard）。19:54 第三次合手报 `grasped: fingers stalled
1.07 rad short`、`EXECUTE_OK`，但右手 `thumb_2` 电机保护停机
（`mode=0, motorstate=512`），中/食指合空、瓶子未夹住；保护锁存需断电重启。
已修复：`hand_bridge`/`run_live_grasp` 检测 `mode/motorstate`，故障不再被报成
`grasped`；合手速度降到 **0.5 rad/s**；`--return-after-close` 与失败回位改为
**先 `--release-hand` 开手释放，再同栈 retrace 回 rest**（不携带物体）；
`home_hands` 有电机故障时 exit 3，`return_right_arm.sh` 先刷新夹具再退出。
触觉探针 `tools/read_hand_tactile.py` 已真机确认可用（未标定）。全仓当前
**761 passed**；机器人已断电/重启中（20:20 SSH 不可达）。下一次：开机后先
只读确认右手 7 指 `mode=1/motorstate=0` 且闭手 rest，再无接触开合自检、
重新 `prepare`、展示数字并等明确确认后执行。详见
[docs/incidents.md](docs/incidents.md) I-57 与
[docs/hand-integration.md](docs/hand-integration.md)。

**2026-12-22 下午进展（I-61；783 passed）**：为缩短动作时间，新增
`execute --forward-stage-checkpoints`：接近只使用前向 4 阶段点（wind-up →
forward lift → rise above table → `q_pre`）作为检查点，不再对每个
≤0.45 rad 分段端点逐个 OMPL 重规划；每个阶段仍由 live runner 从实测规划、
按 ≤0.45 rad / ≤8 s 切片，全部场景/guard/start/MotionGuard/温度/手电机
门禁保留。新场景（瓶心 `(0.43073, 0.04988)`，比 21:46 移动约 113 mm）计划
`29384bf006a6`，12 段 / 32.09 s。13:30 真机尝试（用户确认 4 检查点 +
`--handover-rest-tolerance 0.14`）：**接近 11 臂段 / 62.6 s**（21:51 为
19 段 / 92.8 s，节省约 30 s），右臂峰值 59 °C，到达 `q_pre` 残差 40.5 mrad，
张手 + `descent_side` 两片成功；**随后 `descent pre-plan` 的 live scene 请求
5 s 超时中止**（未合手、未夹持），失败自动回位成功（`return_right_arm.sh`
exit 0，rest 9.8 mrad，右 44 °C / 左 41 °C，栈停、视频恢复）。已加
`execute --scene-timeout`（2–30 s）与 live scene 超时一次重试；全仓
**783 passed**、`g1_moveit` 已重建。**4 检查点接近已真机验证；完整抓取待重试**；
当前机器人约 13:40 起不可达（控制 PC `enp7s0f1` DOWN/NO-CARRIER），需检查
电源/网线后重新上线、按需 `prepare` 并重新确认。详见
[docs/incidents.md](docs/incidents.md) I-61 与
`log/g1_agent/evidence_2026-12-22_reduced_checkpoints/`。

**2026-12-23 晚间进展（I-62/I-63；785 passed）**：19:57 用 4 检查点方案
接近成功（**11 臂段 / 62.2 s**、`q_pre` 48.9 mrad、右 65 °C），但前向
pre-grasp 分支评分只看肩 roll 离 rest 最近，选中 `random_55`（腕 roll
**−1.322**，成功系是 +1.33～+1.45），张手 Cartesian 终点与初始 `q_g` 差
**2.35 rad**（成功三次 0.50–0.87）并覆盖 `q_g`；横移重规划 187 点 / 6 段，
第 1 段 1.9 s 时右肩 roll 跟踪 0.238 rad 触发 MotionGuard，未合手；
自动回位 rest 8.0 mrad、瓶位事后移动 17.8 mm。已修：
`grasp_offsets.forward_branch_comfort()` 加入与初始 `q_g` 的腕 roll/肩 yaw
连续性惩罚；`moveit_plan_staged.py --max-descent-nullspace-dev` 默认
1.2 rad 拒绝分支不连续；新增单测，全仓 **785 passed**、`g1_moveit` 已重建。
20:20 重测瓶心 `(0.42929, 0.00082)` → 计划 `280149fd2f03280e`，选回成功系
`random_34`（`q_pre` 肩 roll −0.888/腕 roll +1.419；`q_g` 肩 roll −0.210/
腕 roll +1.031），终点偏差 0.431 rad、descent 3 段。20:24 真机（用户确认）：
接近 11 臂段 / **59.6 s**、`q_pre` 43.0 mrad、右 65 °C；`descent_side`
2 段 + `descent` 39 点 / 1 段 / 3.72 s（tracking 0.047 rad）；合手
`grasped ... 0.35 rad short; backing off to contact + 0.25 rad preload`，
5 s 保持 7 指健康，**`EXECUTE_OK`**；开手释放 + retrace 回 rest 8.6 mrad、
栈停、视频恢复、preflight 无 blocker；**用户目视确认“夹住稳定”**；仍不
抬升/不搬运。详见 [docs/incidents.md](docs/incidents.md) I-62/I-63 与
`log/g1_agent/evidence_2026-12-23_branch_fix_confirmed/`。

**2026-12-21 晚间进展（I-58/I-59/I-60；当前抓取标准 = 混合方案）**：手部控制新增
接触限力 `close_max_lead=0.35 rad`、`grasped` 后回退 `grasp_hold_preload=0.25 rad`，
并把 `--post-run-hold-s` 移入 `run_live_grasp` 做保持期手电机监控。21:17
混合方案（前向 wind-up 上桌 + 右侧高位 pre-grasp + 右侧低位横移）真机完整
跑通：合手报 `grasped ... 0.35 rad short; backing off to contact + 0.25 rad
preload`，5 s 保持期 7 指全 `mode=1/motorstate=0`、无 thumb fault；
`return_right_arm.sh` exit 0、rest 9.5 mrad；右臂峰值 70 °C。21:51 标准复验
（瓶位更近，`side_up` 0.20→0.18；仍 200 mm guard、wind-up 第一步）：接近
19 臂段 / 92.8 s、右臂峰值 68 °C；合手保持 5 s 手态稳定、7 指全健康无
thumb fault；**用户目视确认“夹住了，保持稳定”**；回位 exit 0、rest 9.1 mrad、
preflight 无 blocker。**没有抬升**；合手保持窗口触觉无变化，21:49:07
`module 7` 出现一次异常跳变（30k→340–426k、lost +1410，随后恢复），疑为
该模块瞬时异常，待查。纯前向两次尝试均安全
中止、未到合手（① `/lowstate` stale 1 s；② 手掌遮挡橙盖使 descent pre-plan
失败），**不再真机测试**；右臂第二次峰值 78 °C。标准 prepare 命令见
[docs/incidents.md](docs/incidents.md) I-58/I-59/I-60。全仓 **770 passed**；
机器人当前栈停、右手健康闭合、右臂 rest 9.1 mrad、最高 52 °C、视频 on。
证据：`log/g1_agent/evidence_2026-12-21_hybrid_grasp2_confirmed/`（21:51 确认
成功）、`evidence_2026-12-21_hybrid_grasp/`（21:17 首次）、
`evidence_2026-12-21_forward_attempts/`。

## 6.8 自进化（有界 RSI）架构评估

仓库已有确定性执行/安全内核、版本化 artifact、运行记录、I-63 的事故记录、
785 个测试和 MoveIt/MuJoCo 离线验证，具备做**有界 RSI（Safety-Constrained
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
