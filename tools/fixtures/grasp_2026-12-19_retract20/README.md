# 2026-12-19 25 cm 抓取：20 mm 目标回撤真机尝试与离线 C40

本目录是 [docs/incidents.md](../../../docs/incidents.md) I-47/I-48 的证据副本；
运行时原始日志仍在 `log/`（被 `.gitignore` 忽略）。

## run_1754_baseline — 17:54，无回撤 25 cm

`20261219T085435Z-grasp_execute-1088051-e3916d`

- 瓶心 `(0.41699,-0.01138)`；target `[0.4106,-0.0573,0.0616]`。
- 接近 6 checkpoint、q_pre、张手、下探第 1 段成功；下探第 2 段
  `settle timeout: still 0.062 rad from target`（`-5`）。
- 自动同栈回位（I-45/I-46 重试修复）首次尝试成功：rest 0.0046 rad。
- 未抓住；用户观察开手下去时手指会碰瓶盖。

## run_1918_retract20 — 19:18，目标回撤 20 mm（`--target-retract-x 0.02`）

`20261219T101824Z-grasp_execute-1122544-cdcc8b`

- 19:15 重测瓶心 `(0.43239,-0.00594)`（相对 17:51 再移动 16.3 mm）；
  target `[0.4061,-0.0519,0.0635]`，回撤 20 mm；25 cm。
- 接近 11 段 / 58.7 s；两段下探均成功：
  `full live Cartesian path reached the target (end joint error 7.2 mrad)`；
  **没有 `-5`**。
- 合手 `grasped: fingers stalled 0.95 rad short of the closed pose`，
  `EXECUTE_OK`；但用户确认**只碰到/推开了瓶子，未抓住**。
- `live_session.predescent.json` 显示下探第 2 段目标修正
  `xy=(-19.8,+2.4) mm`（瓶心偏移 19.9 mm）；实际目标 `x=0.3863`。
  相对被推后的瓶子手仍在后方约 26 mm 合手。
- 成功路径停栈后右臂非 rest；`g1_arm_example` + `release_arm` 未使手臂移动，
  用户断电重启。详见 I-47。

## c40_offline — retract-then-forward C40（未真机）

- `--descent-retract-x 0.04`：回撤 40 mm 竖直下降 → 前移 40 mm 到未回撤
  target `[0.4261,-0.0519,0.0635]` → 合手。
- 计划：approach 5 段 / 15.41 s，descent 99 点 / 9.78 s / 3 段，
  Cartesian fraction 1.000，终点 nullspace 调整（FK 0.00 mm / 0.00°）。
- MuJoCo 回放：抬升 **72.3 mm**，倾斜 22.4°；合手接触
  `index_1`/`middle_1`/`thumb_2`，最大穿透 0.7 mm。
- **未真机复测**；真机前必须重新 `prepare`，不要直接使用本目录的 plan。

## logs/

`17:54`、`19:18` 的 execute 日志、两次被交接门禁拒绝的日志，以及 19:15
`prepare --target-retract-x 0.02` 日志。
