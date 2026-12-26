# 抓取尝试被阻塞：机器人侧 live scene 服务未启动 / SSH 认证被拒（2026-12-26 18:47–18:49）

> 自包含交接文档，供另一边 AI 接手解决。本会话**未启栈、未发任何运动命令、未改代码或安全门禁、未猜密码或绕过认证**；当前机器人处于安全待机态（见 §6）。

## 1. 用户诉求与结论

- **诉求**（2026-12-26 18:47 JST）：「那你尝试抓取桌子上的瓶子。」
- **结果**：抓取流程的**前置条件未满足**，实机抓取未执行。用户随后要求「把这个记录下来，我让那边 AI 去解决这个问题」——即由另一边 AI 解除阻塞并完成抓取。
- **唯一阻塞点**：抓取流程依赖机器人本机的只读 live scene 服务（`192.168.123.164:8765`），当前该服务没在跑；本会话的控制 PC 无法通过 SSH 登录机器人去启动它，也没有 `g1_exec` 之类的机器人执行通道。

## 2. 阻塞证据（只读体检，2026-12-26 18:47:35 JST）

| 检查项 | 结果 |
|---|---|
| `enp7s0f1/carrier` | `1` |
| `ping 192.168.123.164` | 2/2，`0%` 丢包，rtt 0.393/0.415/0.438 ms |
| `tools/robot_services.py --json status` | `{"ai_sport": 0, "g1_arm_example": 1, "video_hub_pc4": 0}` → 语义 `0=on, 1=off`：ai_sport **on**、g1_arm_example **off**、video_hub_pc4 **on** |
| `./scripts/run_g1_moveit.sh status` | `not running` |
| 后台残留进程（`loco_watch`/`hand_bridge`/`g1_moveit`/`ros2`/`python3`） | `CLEAN` |
| `curl -s --max-time 3 http://192.168.123.164:8765/health` | 空（无响应） |
| TCP `192.168.123.164:22` | open |
| TCP `192.168.123.164:8765` | **连接被拒（closed）** |
| `ssh -o BatchMode=yes unitree@192.168.123.164` | `Permission denied (publickey,password)` |
| `ssh -o BatchMode=yes root@192.168.123.164` | `Permission denied (publickey,password)` |
| `ssh -i ~/.ssh/id_ed25519_github_g1 unitree@192.168.123.164` | 同样被拒 |
| `ssh-add -l` | 仅一把 `g1-ssh-plugin@JACKCHENGFENG (ED25519)`，机器人端不认 |
| `~/.ssh/config` | 只有 `192.168.10.183` 与 `github.com`，无 `192.168.123.164` 条目 |
| `sshpass` | 未安装 |

工具检索（`ToolSearch` 查 "execute command on robot" / "g1_exec" / "robot ssh"）**没有**可用的机器人命令执行工具。因此本会话既不能 SSH 登录机器人，也没有 `g1_exec`，无法替用户拉起 live scene 服务。

## 3. 为什么抓取必须有这个服务

`docs/fast-grasp.md` 与 `tools/grasp_session.py:_require_scene_service` 规定：`g1_grasp_session.sh prepare` 第一步就用当前腰部角请求 `http://192.168.123.164:8765` 的只读 live scene 服务重新测量桌面与瓶心并校验源码哈希（`protocol_version=2`），执行期也做场景 guard。服务未提供时 `prepare` 直接抛 `SessionError` 中止。因此**没有这个服务就没有实时瓶位，离线规划无法进行**；不能用旧计划绕过（每次重启/移位瓶位都会变）。

## 4. 另一边 AI 上次成功的启动方式（I-69 证据）

见 `log/g1_agent/evidence_2026-12-26_grasp_after_I68/NOTES.md` §1：

1. 控制 PC：`python3 tools/robot_services.py switch video_hub_pc4 off`，等 5 s 让出 D435i。
2. 机器人侧启动只读 live scene（I-69 是**在机器人本机/经 `g1_exec`** 执行的）：
   ```bash
   setsid nohup /usr/bin/python3 /home/unitree/live_scene_server.py \
       --host 192.168.123.164 --port 8765 --known-radius 0.0332
   ```
3. `/health` 校验：`protocol_version=2`，`live_scene_server.py` / `measure_scene.py` 的 SHA-256 与本地一致（`eda8d422…` / `48b2c113…`）。

> `docs/fast-grasp.md:96` 与 `docs/ai-quickstart.md:85` 均写明「AI 可以通过 `g1_exec` 启动」。本会话无此工具，另一边 AI 若有 `g1_exec`，应可直接复用 I-69 的启动命令；否则走 §5 方案 A/B。

## 5. 解除阻塞的两条路径（供另一边 AI 选择）

**A. 用户在机器人本机直接启动（最简单）**：用户在机器人旁边，让出 D435i 后执行 §4 步骤 2 的 `setsid nohup ...` 命令；`curl /health` 确认 `protocol_version=2` 与源码哈希一致后即可继续 `prepare`。

**B. 给控制 PC 配 SSH 授权**：把控制 PC 公钥（`~/.ssh/id_ed25519_github_g1.pub`，或 agent 里的 `g1-ssh-plugin@JACKCHENGFENG` 公钥）加入机器人 `unitree` 用户的 `authorized_keys`，即可自行启停服务。

服务就绪后的标准抓取流程（**0° 竖直手掌 + 8.5 cm 抓高 + 拇指延后 1.0 s**，瓶位需 `x≲0.39 m`）：

```bash
./scripts/g1_grasp_session.sh prepare --sim-verify --forward-approach \
  --side-approach --side-right 0.14 --side-up 0.20 --side-low-up 0.0 \
  --grasp-height-above-table 0.085 --approach-down-deg 0 \
  --close-thumb-delay 1.0
# 把 prepare 输出的目标数字摆给用户确认后：
./scripts/g1_grasp_session.sh execute --yes
```

## 6. 安全护栏与当前状态（必须遵守）

- **硬规则 14（I-67 踏步）**：启真机栈前必须常驻只读 `python3 tools/loco_watch.py` 盯腿+IMU，用户在场、周围清空、有断电预案；本会话的操作习惯是监视器寿命绑定动作窗口（前台一条命令内「起监视器 → 等基线 → 执行 → 立刻停 → `ps` 复核」），**不新增项目文件**（用户 18:46 明确「这个还是给你自己用吧，就不要在这项目去改了」）。
- **RMW（I-71）**：`run_g1_moveit.sh` 不设 `RMW_IMPLEMENTATION`，裸调会落回 Fast DDS；启栈务必显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`（`g1_grasp_session.sh` 已内置该导出）。
- **手指**：用户明确「站立时手指千万不要张开」——待机/权重交接/走位待命时双手保持闭合 home 位；标准抓取在瓶口位置的「张手→下探→合手→释放回 rest」是抓取本身所需动作，但**执行前须向用户对齐确认**。
- **I-70**：live scene 启停可能让 D435i UVC 重枚举、`video_hub` 静默 off；收尾不要只看 ServiceList 的 `0`，要确认 `/dev/video4` 恢复 YUYV 或按 I-70 重载 `uvcvideo`。
- **当前机器人安全态**：截至最近一次读数，链路 `carrier=1`、ping 0% 丢包；双臂 healthy / `at_rest`、双手闭合 home 位；`/arm_sdk` 发布者 0、栈未起；**无任何后台进程残留**。本会话已完成 `/arm_sdk` 权重交接测试（1532 帧、权重 0→1→0、零位置变化、未构造 `HandCmd`、手指未动；`loco_watch` 146,738 样本 0 告警），但未做单关节动作，也未发抓取命令。

## 7. 关联记录

- `docs/incidents.md`：I-67（踏步）、I-68/I-69（复核与成功抓取）、I-70（相机重编号）、I-71（RMW 错配）、I-72（本条）
- `docs/fast-grasp.md`：标准抓取流程与 live scene 启动方式
- `docs/rmw-mismatch-analysis-2026-12-26.md`：RMW 判别实验
- `docs/leg-stepping-incident-2026-12-26.md`：踏步事件与监视器

## 8. 后续更新（2026-12-26 19:07）

本记录中的 SSH 认证阻塞已解决：控制 PC 已配置项目专用 key 和
`scripts/robot_ssh.sh`，任何 AI 都可以用标准 SSH 登录机器人，不再需要
`g1_exec`。配置与安全边界见 [docs/robot-ssh.md](robot-ssh.md)。实际 live
scene 服务尚未由本记录作者启动；继续抓取时用新入口按 §4 / `docs/fast-grasp.md`
启动即可。

2026-12-26 19:33 后续：阻塞解除后已完成真机抓取复验。19:19 首抓裸
`execute --yes` 未带 `--live-target-correction`，约 5.3 mm 瓶心漂移未修正而
`closed without contact`；19:29 重新 `prepare` 后按 I-69 完整配方复抓成功
（`EXECUTE_OK`、保持 5 s、自动释放回 rest）。详见 `docs/incidents.md` I-73 和
`log/g1_agent/evidence_2026-12-26_I73/`。

另：本记录 §6 写于 I-71 落地之前，当时“`run_g1_moveit.sh` 不设
`RMW_IMPLEMENTATION`”的说法已过期；I-71 后脚本默认导出
`rmw_cyclonedds_cpp`（调用者显式值仍优先），安全要求（显式设置仍最稳）与
I-67 监视/防护不变。
