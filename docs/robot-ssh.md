# 机器人 SSH 接入（任何 AI 通用）

日期 2026-12-26。目标：不依赖某个 AI 平台自带的 `g1_exec` 工具，让
任何能在控制 PC 上执行命令的 AI 都能用标准 OpenSSH 进入机器人。

## 1. 为什么之前会失败

机器人 `/home/unitree/.ssh/` 原本没有 `authorized_keys`，所以任何外部公钥
都会被拒绝（`Permission denied (publickey)`）。`g1_exec` 是 DSH 这个平台
自己的远程执行工具，其他 AI 没有；`~/.ssh/id_ed25519_github_g1` 以及
ssh-agent 里的 `g1-ssh-plugin@JACKCHENGFENG` 也没有被机器人授权。

解决方法：在控制 PC 放一把**项目专用**的机器人 key，只把公钥授权给机器人
的 `unitree` 用户；仓库提供固定入口，AI 不需要猜 key 路径或依赖 ssh-agent。

## 2. 当前已完成（本控制 PC，2026-12-26）

- 私钥：`~/.ssh/g1_robot_ed25519`（权限 600，**不入库**）。
- 公钥指纹：
  `SHA256:QuyIoLbJOIp6NzDSgpnS082rr6wIFB4qEaKDV6+oRNo`。
- 机器人：`/home/unitree/.ssh/authorized_keys`（文件 600、目录 700）包含
  这把公钥；加之前机器人没有 `authorized_keys`。
- 本机 `~/.ssh/config` 增加了 `Host 192.168.123.164 g1`，使用上面这把
  `IdentityFile`；`192.168.10.183` 也指向同一把 key。因此在本机：
  `ssh g1 '<cmd>'` 和 `ssh unitree@192.168.123.164 '<cmd>'` 都可用。
- 已验证**不带 ssh-agent、不用密码**（`env -u SSH_AUTH_SOCK`）可以登录。
- 原来的 GitHub key 没有授权给机器人，仍只用于 GitHub。

这些配置在本机 home 下，不在 Git 仓库里。换控制 PC 需要重新做一次第 5 节。

## 3. 标准用法

推荐任何 AI 都使用仓库入口，不依赖平台工具：

```bash
./scripts/robot_ssh.sh 'hostname; uptime'
./scripts/robot_ssh.sh 'ls -l /unitree/var/run/videohub_pc4.pid'
```

脚本默认值：

| 项 | 默认 |
|---|---|
| 主机 | `192.168.123.164`（有线） |
| 用户 | `unitree` |
| 端口 | `22` |
| 私钥 | `~/.ssh/g1_robot_ed25519` |

可用环境变量覆盖：`G1_ROBOT_HOST`、`G1_ROBOT_USER`、`G1_ROBOT_PORT`、
`G1_ROBOT_SSH_KEY`。例如走 Wi-Fi：

```bash
G1_ROBOT_HOST=192.168.10.183 ./scripts/robot_ssh.sh 'hostname'
```

脚本无参数时只打印用法，不进入交互 shell。需要交互 shell 时在本机用：

```bash
ssh g1
```

脚本强制 `BatchMode=yes`、`IdentitiesOnly=yes`、只用公钥、严格 host key
检查、5 s 连接超时；它不会弹密码提示或 host key 提示，失败会快速返回。

## 4. 在抓取流程里启动 live scene

任何 AI 都可以这样解除 I-72 的阻塞（先让相机，再启动只读服务）：

```bash
python3 tools/robot_services.py switch video_hub_pc4 off
sleep 5
./scripts/robot_ssh.sh 'setsid nohup /usr/bin/python3 /home/unitree/live_scene_server.py --host 192.168.123.164 --port 8765 --known-radius 0.0332 >/tmp/live_scene_server.log 2>&1 </dev/null &'
curl -s --max-time 3 http://192.168.123.164:8765/health
```

之后照常运行 `prepare` / `execute`。收尾仍要负责恢复 `video_hub_pc4`，并按
[I-70](incidents.md) 检查实际 `videohub_pc4` 子进程，不要只看 ServiceList
的即时 0。

## 5. 新控制 PC / 密钥轮换

一次性配置（需要先有一个可信通道，比如机器人控制台、密码 SSH 或已有的
`g1_exec`）：

1. 生成专用 key（无口令，便于非交互 AI 使用）：
   ```bash
   ssh-keygen -t ed25519 -N '' \
     -C 'g1-real-robot-debug shared robot key' \
     -f ~/.ssh/g1_robot_ed25519
   chmod 600 ~/.ssh/g1_robot_ed25519
   chmod 644 ~/.ssh/g1_robot_ed25519.pub
   ```
2. 把 `~/.ssh/g1_robot_ed25519.pub` 追加到机器人
   `/home/unitree/.ssh/authorized_keys`。先备份已有文件；目录 700、文件 600。
3. （可选）在本机 `~/.ssh/config` 增加主机条目，方便直接 `ssh g1`：
   ```
   Host 192.168.123.164 g1
       HostName 192.168.123.164
       User unitree
       IdentityFile ~/.ssh/g1_robot_ed25519
       IdentitiesOnly yes
   ```
4. 验证：
   ```bash
   env -u SSH_AUTH_SOCK ./scripts/robot_ssh.sh 'echo ok'
   ```

轮换时先追加新公钥并验证，再备份并从机器人 `authorized_keys` 删除旧公钥。
不要删除验证失败的旧 key。私钥、密码和 `authorized_keys` 都不应提交到 Git。

## 6. 安全边界

- 任何能读取 `~/.ssh/g1_robot_ed25519` 的 AI/用户，都等于拥有机器人
  `unitree` 用户的 shell。这是“任何 AI 都能运行本项目”的代价，也是有意的
  设置；控制 PC 账户本身要可信。
- 只授权了 `unitree`，没有给 `root` 加 key。`unitree` 的 sudo 权限和项目原有
  的机器人安全规则不变。
- **能 SSH 不等于可以动机械臂。** 手臂/手爪的动作仍必须遵守 AGENTS 硬规则：
  先展示数字并确认、启栈前 `loco_watch`、用户在场、断电预案等。
- 如果将来要更小权限，可以给每个 AI 单独 key、加 `authorized_keys` 的
  `command=` 限制，或只开放固定的只读服务；当前为了通用排障没有做这些限制。

## 7. 排障

| 现象 | 处理 |
|---|---|
| `robot_ssh: SSH key not found or not readable` | 检查 `~/.ssh/g1_robot_ed25519`；不要把 key 放进仓库 |
| `Permission denied (publickey)` | 对照第 2 节，确认机器人 `authorized_keys` 含当前公钥、权限 600 |
| `Host key verification failed` | 不要盲目 accept；到机器人控制台核对 `/etc/ssh/ssh_host_ed25519_key.pub` 指纹后再更新 `known_hosts` |
| 连接超时 | 检查 `enp7s0f1`、`carrier`、ping；Wi-Fi 可用 `G1_ROBOT_HOST=192.168.10.183` |
| `g1_exec` 能进但 `robot_ssh.sh` 不能 | 说明是 key 未授权或路径/权限问题，不是网络问题 |
