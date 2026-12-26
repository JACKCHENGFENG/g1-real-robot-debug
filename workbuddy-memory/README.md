# WorkBuddy 侧运行记忆（G1 真机项目）

这个文件夹是**用 WorkBuddy + 混元 4.1 Flash 跑本项目时，这一侧 AI 积累的运行记忆**，
单独成目录、纳入项目版本库（可见、可提交），方便以后有人用同样方式（WorkBuddy +
混元模型）接手时快速进入状态，少踩已经踩过的坑。

## 边界（先读）

- **硬规则与事故真相的唯一事实源仍是 [`../AGENTS.md`](../AGENTS.md) 和
  [`../docs/incidents.md`](../docs/incidents.md)**。本文件夹是「运行记忆层」，
  记录的是**这一侧的运行环境特性、操作习惯、踩坑与协作约定**，不替代、不覆盖
  上述任何安全规则。
- 与 `../.workbuddy/`（WorkBuddy 本地工作区，被 `.gitignore` 忽略、不进版本库）
  的区别：本目录是**项目内可见、可提交**的记忆；`sessions/` 里是按日期归档的
  原始工作日志副本。
- 项目里还有「另一边 AI」（另一个会话 / 另一个工具链）在并行操作同一台真机与
  同一份 `docs/incidents.md`。本记忆如实记录两边的分工与交接，避免重复劳动或
  互相覆盖。

## 目录

| 文件 | 内容 |
|---|---|
| [`MEMORY.md`](MEMORY.md) | **核心记忆**：环境特性、工具坑、安全护栏、标准抓取配方、跨 AI 协作、当前状态。接手先读这份。 |
| [`sessions/2026-12-19.md`](sessions/2026-12-19.md) | 12-19 项目审查与离线收口（I-47/I-49，测试体系） |
| [`sessions/2026-12-25.md`](sessions/2026-12-25.md) | 12-25 复核其他 AI 改动（I-50..I-66，抓取首次稳定成功） |
| [`sessions/2026-12-26.md`](sessions/2026-12-26.md) | 12-26 真机踏步事件、RMW 分析、SSH 打通、抓取执行与 I-67..I-73 |

## 30 秒接手提示

1. 读 [`../AGENTS.md`](../AGENTS.md) 与 [`MEMORY.md`](MEMORY.md)。
2. 跑 `./scripts/ai_preflight.sh`（只读；有 `BLOCKERS` 一律不动真机）。
3. 任何真机动作前：显式 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、动作窗口内
   常驻 `loco_watch` 并随动作收尾、**站立时双手保持闭合不张开**、先摆数字给用户确认。
4. 详细标准流程见 [`../docs/ai-quickstart.md`](../docs/ai-quickstart.md) 与
   [`../docs/fast-grasp.md`](../docs/fast-grasp.md)。
