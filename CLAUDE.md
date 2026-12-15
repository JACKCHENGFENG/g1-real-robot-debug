# CLAUDE.md

这份仓库的说明只有一份，在 [AGENTS.md](AGENTS.md)，请读那一份。

最关键的一条：`/arm_sdk` 只能有一个发布者，启动只走
`./scripts/run_g1_moveit.sh start`。2026-12-14 因为同时跑了两个栈，手臂暴走了，
细节见 [docs/incidents.md](docs/incidents.md)。
