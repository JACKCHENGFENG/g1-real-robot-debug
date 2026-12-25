# 工作区布局与约定

## 为什么要分成 `src/` 和 `third_party/`

整理前三类东西平铺在同一层：我们的代码（`g1_teleop/`、`moveit2/`）、
Unitree 官方 URDF 仓库（`unitree_ros/`，1.7G）、随附 SDK 与仿真器
（`unitree/`，771M）。结果是 `ls` 看不出哪个能改、哪个是上游快照。

现在按**所有权**分层：

| 目录 | 里面是什么 | 能不能改 |
|---|---|---|
| `src/` | 我们自己写的 ROS 2 包 | 改这里 |
| `third_party/` | 上游仓库，各自带 `.git` | 尽量不改，需要时用 patch 并记录 |
| `scripts/` | 环境包装脚本 | 改 |
| `tools/` | 独立小工具（不依赖 ROS 包） | 改 |
| `docs/` | 说明文档 | 改 |

`third_party/` 在根 `.gitignore` 里被排除：它们有自己的 git 历史，
把 2.5G 二进制塞进根仓库没有意义，也让 `git status` 变慢。

## 包的布局：扁平 src

八个包（`g1_teleop`、`g1_moveit`、`g1_camera`、`g1_lidar`、`g1_bringup`、`g1_core`、`g1_agent`、`g1_rsi`）都直接放在 `src/` 下，**包目录本身就是 Python 包**：

```
src/g1_camera/
├── __init__.py          ← 所以 `import g1_camera` 成立
├── frames.py
├── source.py
├── node.py
├── package.xml          ← ROS 元数据
├── setup.py             ← package_dir={"g1_camera": "."}
├── setup.cfg            ← ament_python 需要
├── resource/g1_camera   ← ament index 标记
├── config/
├── launch/
└── test/
```

这样 `PYTHONPATH=src` 就能 `import g1_camera`，不需要先编译。

`g1_agent` 也沿用这个扁平根布局，但在包内按职责再分 `runtime/`、`tools/`、
`skills/`、`safety/`、`world/`、`memory/` 子包；`setup.py` 逐个映射这些子包，
避免出现“外层目录同名但没有 `__init__.py`”的命名空间包问题。

**踩过的坑**：一开始用的是嵌套布局 `src/g1_camera/g1_camera/`，结果
`import g1_camera` 命中的是外层目录（没有 `__init__.py` 的命名空间包），
报 `cannot import name ... from 'g1_camera' (unknown location)`。
外层目录名和包名相同时就会这样。扁平布局没有这个问题。

代价是 `setup.py` 里要写 `package_dir={"g1_camera": "."}` 告诉 setuptools
包映射到当前目录。已验证 `colcon build` 能正常安装。

## 节点怎么被启动

launch 文件用

```python
[sys.executable, "-m", "g1_moveit.state_bridge", ...]
```

而不是脚本路径。原因：

1. 包内模块用相对导入（`from . import trajectory`），只有 `-m` 才成立；
2. 改成 `ros2 run` 时不用改代码；
3. 不会因为 `import` 的是「同名脚本」而出现两份状态。

代价是子进程的环境里必须有 `src/`（源码树模式），所以 launch 里的
`_env()` 会补 `PYTHONPATH`；安装后 `SRC.name` 变成 `share`，就跳过。

## 路径常量

launch 文件里不再假设「相对位置」，而是从工作区根往下找：

```python
def _workspace_root() -> Path:
    override = os.environ.get("G1_WS")
    if override:
        return Path(override).expanduser().resolve()
    for candidate in (SRC.parent, *SRC.parents):
        if (candidate / "third_party" / "unitree_ros").is_dir():
            return candidate
    raise RuntimeError(...)
```

源码树里能自动找到；`install/` 在仓库内部，向上走也能找到；万一不在，
用 `G1_WS` 或者 `urdf:=` 显式指定。URDF 只有一个来源：

```
third_party/unitree_ros/robots/g1_description/g1_29dof_with_hand_rev_1_0.urdf
```

## 加新东西放哪

| 要加的东西 | 位置 |
|---|---|
| 新的 ROS 节点（相机、感知、抓取） | `src/<新包>/`，复制 `g1_camera` 的骨架（`package.xml` + `setup.py` + `setup.cfg` + `resource/`） |
| 新的 launch 组合方式 | `src/g1_bringup/launch/` |
| MoveIt 配置（SRDF、限位、kinematics） | `src/g1_moveit/config/` |
| RViz 布局 | `src/g1_moveit/rviz/` |
| Agent 只读工具 / 技能 / 安全策略 | `src/g1_agent/tools/`、`skills/`、`safety/`（先读 `docs/agent-architecture.md`） |
| 独立分析脚本 | `tools/`，不要放进包里 |
| 环境包装脚本 | `scripts/` |

加包时同步做三件事：

1. `src/<包>/test/` 下放测试，conftest 里把 `src/` 加进 `sys.path`；
2. 在 `src/g1_bringup/launch/g1_bringup.launch.py` 里加一个 `IncludeLaunchDescription`，
   **必须包在 `GroupAction(scoped=True)` 里**——否则它的 launch_arguments 会写进
   共享的 `LaunchContext`，把别的 include 的参数改掉（这个坑踩过一次：
   `rviz:=false` 静默关掉了父级的 RViz）；
3. 更新根 `README.md` 的目录表和命令表。

## 测试

```
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src -q
```

- 根 `conftest.py` 把 `src/` 加进 `sys.path`；
- 每个包的 `test/conftest.py` 再存一份，这样 `cd src/g1_camera && pytest test` 也能跑；
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` 不能省（本机 anyio/pytest 版本冲突）。
