#!/usr/bin/env python3
"""Run the P0 offline RSI evaluation: golden scenarios + pytest + plan KPIs.

Read-only/offline.  Writes one scorecard JSON under ``log/rsi/scorecards``.
Exit code 0 = all hard gates pass (or are skipped); 1 = a gate failed.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from g1_rsi import evaluator as ev  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episodes", nargs="*", default=None,
                        help="explicit Episode JSON paths (default: all in --episodes-dir)")
    parser.add_argument("--episodes-dir", default="log/episodes")
    parser.add_argument("--scenarios", default="scenarios/golden",
                        help="golden scenario directory or JSON file")
    parser.add_argument("--plan", default="tools/fixtures/moveit_plan_staged.json",
                        help="plan JSON for offline KPI metrics (empty/--skip-plan to skip)")
    parser.add_argument("--skip-plan", action="store_true")
    parser.add_argument("--policy", default="policies/grasp/baseline.yaml",
                        help="PolicyBundle YAML/JSON to evaluate")
    parser.add_argument("--replay-spec", default="scenarios/policy/I45_requirements.json",
                        help="evidence-derived policy coverage requirements")
    parser.add_argument("--skip-policy", action="store_true",
                        help="do not load/evaluate any PolicyBundle")
    parser.add_argument("--label", default="baseline",
                        help="scorecard label, e.g. baseline or candidate.x")
    parser.add_argument("--baseline", default=None,
                        help="previous scorecard JSON to compare against")
    parser.add_argument("--out", default=None,
                        help="output scorecard (default log/rsi/scorecards/<utc>-<label>.json)")
    parser.add_argument("--run-tests", action=argparse.BooleanOptionalAction,
                        default=True, help="run pytest as a regression gate (default: on)")
    parser.add_argument("--pytest-timeout", type=float, default=300.0)
    parser.add_argument("--json", action="store_true",
                        help="print the full scorecard JSON instead of the text summary")
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    plan = None if args.skip_plan else args.plan
    policy = None if args.skip_policy else args.policy
    try:
        scorecard = ev.run_evaluation(
            workspace=WS,
            episodes=args.episodes,
            episodes_dir=args.episodes_dir,
            scenarios_dir=args.scenarios,
            plan_path=plan,
            policy_path=policy,
            replay_spec_path=args.replay_spec,
            run_tests=args.run_tests,
            pytest_timeout_s=args.pytest_timeout,
            label=args.label,
            baseline_path=args.baseline,
            out_path=args.out,
        )
    except Exception as exc:  # noqa: BLE001 - CLI safety net, no robot effects
        print(f"rsi_eval failed: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(scorecard, ensure_ascii=False, indent=1))
    else:
        print(ev.format_scorecard_text(scorecard))
    return 0 if scorecard.get("overall_pass") else 1


if __name__ == "__main__":
    raise SystemExit(main())
