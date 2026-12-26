# 核心记忆 — WorkBuddy + 混元 4.1 Flash 侧

> 面向「以后用 WorkBuddy + 混元模型按同样方式跑本项目」的接手者。
> 事实源优先级：`AGENTS.md` > `docs/incidents.md` > 本文件 > `sessions/`。
> 本文件只记**这一侧特有的环境坑、操作约定与来之不易的结论**，不重复长篇安全规则。

## 1. 这一侧的运行环境与工具坑（最容易重踩）

| 坑 | 现象 | 解法（不改项目文件） |
|---|---|---|
| **默认 `python3` 是 3.13** | 缺 `_rclpy_pybind11` / `numpy` / `pytest`，ROS 脚本直接报错 | 一律用 `/usr/bin/python3`（3.10）；跑脚本时前置 `PATH=/usr/bin:$PATH`。pytest 必须 `source /opt/ros/humble/setup.bash` + `source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"` + `source ./install/setup.bash`，并 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` |
| **部分沙箱无 `/dev/ptmx`** | 离线 `g1_plan.launch.py` 里 `moveit_plan_state.py` 硬编码 `emulate_tty=True`，`prepare` 卡在 `timeout waiting for /joint_states from g1_plan_state` | 进程内运行时补丁 `/tmp/g1_nopty/sitecustomize.py`（monkey-patch `launch.actions.ExecuteProcess.__init__` 强制 `emulate_tty=False`），用 `PYTHONPATH=/tmp/g1_nopty:$PYTHONPATH` 注入；**不改项目文件**。这是 WorkBuddy 沙箱当时的宿主限制；控制 PC 宿主有 `/dev/ptmx`（19:43 验证 `openpty()` 正常）。补丁在 `/tmp`，**现在已不存在**，再次遇到时需按本节重建 |
| **`CYCLONEDDS_URI` 对 Fast DDS 无效** | 裸调 `run_g1_moveit.sh` 未设 `RMW_IMPLEMENTATION` → 落回 `rmw_fastrtps_cpp`，与 I-67 踏步事故相关（I-71） | 每次显式 `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（`run_g1_moveit.sh` 现已默认导出，但调用者显式值最稳） |
| **SSH 认证** | 早期 `root`/`unitree` `Permission denied`，抓取被阻塞（I-72），由另一边 AI 配好授权后打通（19:11） | 现在 `ssh -o BatchMode=yes unitree@192.168.123.164` 免密通；任何 AI 统一用 `./scripts/robot_ssh.sh '<cmd>'` 或 `ssh g1`（专用 key `~/.ssh/g1_robot_ed25519`），见 `docs/robot-ssh.md`。机器人侧源码哈希与控制侧本地一致 |
| **`robot_services.py --json status` 语义** | `0=on`、`1=off`（易读反） | 按此语义解读；`video_hub_pc4` 静默 off 见 I-70，收尾要查实际子进程不要只信 ServiceList |

## 2. 用户明确表达过的行为偏好（血泪教训）

- **后台监视器不要久挂**：`loco_watch.py` 必须**绑定在单次动作窗口内**——起基线 → 执行 → 立刻 `touch` stop 文件 + `kill` + `wait` + `ps` 复核；**绝不**留独立后台长跑，否则阻塞下一步（用户两次明确不满）。不新增项目文件。
- **站立时手指千万不要张开**（原话）：待机/切换/交接期间双手保持闭合 home 位；禁止在站立时构造 `HandCmd` 张开手指。只做不含 `HandCmd` 的 `/arm_sdk` 权重交接测试。
- **先摆数字、后动真机**：`prepare` 只做只读测量 + 离线规划，把瓶心/目标/配方/仿真预演数字摆给用户确认后再 `execute --yes`（硬规则 6）。
- **出问题用户会强制断电**：每次真机动作前确认用户在机器人旁、周围清空；执行期全程 `loco_watch` 盯腿部 12 关节 + IMU。
- **记录给另一边 AI 看**：事故/阻塞写成自包含文档 + `docs/incidents.md` 条目，方便并行 AI 接手（I-67、I-72 交接文档）。

## 3. 标准抓取配方（已验证成功，I-66 / I-69 / I-73）

**物理配方**：0° 竖直手掌 + 8.5 cm 抓高 + 拇指延后 1.0 s；瓶位要求 `x ≲ 0.39 m`。

**前置**（切相机让出 D435i → 起机器人侧只读 live scene 服务）：
```bash
/usr/bin/python3 tools/robot_services.py switch video_hub_pc4 off && sleep 5
./scripts/robot_ssh.sh 'setsid nohup /usr/bin/python3 /home/unitree/live_scene_server.py \
  --host 192.168.123.164 --port 8765 --known-radius 0.0332 \
  > /home/unitree/live_scene_server.log 2>&1 < /dev/null &'
curl -s http://192.168.123.164:8765/health   # 确认 protocol_version=2、源码哈希一致
```

> 下面两条命令保留了 `PYTHONPATH=/tmp/g1_nopty`，以兼容当时无 ptmx 的
> WorkBuddy 沙箱。该补丁现在已不存在；控制 PC 当前不需要它。再次遇到
> `timeout waiting for /joint_states from g1_plan_state` 时，先按 §1 重建补丁。

**prepare**（只读测量 + 离线规划 + 仿真预演）：
```bash
PYTHONPATH=/tmp/g1_nopty PATH=/usr/bin:$PATH ./scripts/g1_grasp_session.sh prepare \
  --sim-verify --forward-approach --side-approach --side-right 0.14 --side-up 0.20 \
  --side-low-up 0.0 --grasp-height-above-table 0.085 --approach-down-deg 0 --close-thumb-delay 1.0
```

**execute**（I-69 完整成功配方，**关键 flag 一个都不能少**；无 ptmx 沙箱按 §1 注入补丁）：
```bash
PYTHONPATH=/tmp/g1_nopty PATH=/usr/bin:$PATH ./scripts/g1_grasp_session.sh execute --yes \
  --forward-stage-checkpoints --scene-timeout 10 --close-thumb-delay 1.0 \
  --gravity-waist --live-target-correction --live-table-angle-tol-deg 4.0 \
  --live-scene-anchor-grace-s 20 --checkpoint-tolerance 0.08 \
  --return-attempts 2 --return-after-close --post-run-hold-s 5
```
> **`--live-target-correction` 是成败关键（I-73）**：只抓不抬升，保持 5 s 后自动开手释放回 rest。
> 12-26 首抓用裸 `execute --yes`（该 flag 默认 off），下探瓶心漂移 5.3 mm 未修正 →
> `closed without contact` 扑空；补上该 flag 后实时修正 `(-6.6,+0.9) mm / dz +6.5 mm` → `grasped` 成功。

## 4. 关键结论与事故脉络（2026-12-26 一天）

- **I-67 腿部原地踏步**：两次启栈后 6–8 s 原地踏步，用户断电。逐节点隔离均安全，
  单节点/静止对照不触发；历史 16 次同并发成功反证「整栈并发」非充分条件。
- **I-71 RMW 错配线索**：唯一能硬区分事故与成功路径的差异 = 事故裸调落回 Fast DDS，
  成功路径显式 CycloneDDS。显式 CycloneDDS 单变量真机对照 600 s / 593,636 样本零踏步，
  强力支持假设但未 100% 钉死（未做反向 Fast DDS 复现）。详见 `docs/rmw-mismatch-analysis-2026-12-26.md`。
- **I-68/I-69**：另一边 AI 复核并成功抓取，推翻「整栈并发触发」结论。
- **I-70**：`video_hub_pc4` 随 live scene 启停发生 UVC 重枚举（`/dev/videoN` 0–5→1–6），
  厂商节点硬编码 `/dev/video4` 导致静默 off；恢复步骤见 incidents。
- **I-72**：本侧抓取被机器人侧 `8765` 未启动 + SSH 认证拒阻塞，写自包含交接文档后由另一边 AI 解除。
- **I-73**：本侧首次真机抓取（裸 execute）扑空 → 补齐 I-69 完整配方复抓 `EXECUTE_OK`；
  `loco_watch` 157,214 样本 0 告警，零踏步，安全收尾干净。

## 5. 跨 AI 协作约定

- 两边共享同一工作区、同一台真机、同一份 `docs/incidents.md`：追加事件条目时**只增不改**，
  不重写另一边写过的 I-68/I-69 等内容。
- 机器人侧服务由任一边启动；起停前用 `/health` 源码哈希 + `robot_services.py --json status`
  交叉确认，避免双边同时启栈（`/arm_sdk` 只能有一个发布者）。
- 交接写成自包含文档（`docs/*-2026-12-26.md`）+ `incidents.md` 条目，列名关键数字与证据路径。

## 6. 当前工作区状态（2026-12-26 19:48 整理）

- 真机安全待机：栈停、live scene 服务停、`video_hub_pc4` 恢复 on、`ai_sport` on、
  `g1_arm_example` off、双手闭合 home 位、后台进程 CLEAN、`ai_preflight.sh` 无 BLOCKERS。
- 测试：`912 passed`（`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /usr/bin/python3 -m pytest src tools/test -q`）。
- 已提交（WorkBuddy 侧，`1e14961`）：新增 `workbuddy-memory/`、`docs/incidents.md` I-73、
  以及执行期抓取自动更新的 `tools/fixtures/*.json`（7 个）。**未改任何代码或安全门禁**。
- 控制侧随后整理：补齐 `AGENTS.md` 顶部/当前状态与已知事实、`docs/status-log.md`
  的 I-73 索引、`README.md` / `docs/ai-quickstart.md` / `docs/fast-grasp.md` 的
  I-73 指针，并归档 `log/g1_agent/evidence_2026-12-26_I73/`（`log/` 被 gitignore）。
  工作区无未提交改动。
- 19:43–19:48 控制 PC 只读复查时 `enp7s0f1` 无 carrier、机器人 SSH 超时；
  机器人是否关机/断线待确认。最后已知 19:33 收尾安全（栈停、scene 停、
  `video_hub_pc4 on`、`g1_arm_example off`、`ai_sport on`、后台 CLEAN）。
