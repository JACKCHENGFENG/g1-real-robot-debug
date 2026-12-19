"""Command line entry point for the G1 robot-agent layer.

These commands are read-only in this package version, except ``approve``
which only writes a human-issued approval token (it never talks to the robot):

    g1_agent tools
    g1_agent health
    g1_agent inspect-plan
    g1_agent approve --plan plan.json --tool run_plan --arguments '{}'
    g1_agent ask "检查机器人现在能不能规划抓取"

``ask`` calls an OpenAI-compatible model over the environment variables named
in ``config/agent.yaml``. The model may only call the registered read-only
tools; the safety gate refuses anything else.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Any

from g1_core.approval import ApprovalError, ApprovalToken
from g1_core.artifacts import (
    ArtifactError,
    validate_plan_document,
    write_json_atomic,
)

from . import __version__
from .app import build_registry, build_runtime, build_tool_context
from .config import AgentConfig
from .runtime.planner import LLMError, OpenAICompatibleChatModel


def _json(data: Any) -> None:
    print(json.dumps(data, ensure_ascii=False, indent=2, default=str))


def _positive_int(value: str) -> int:
    try:
        number = int(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be an integer") from exc
    if number <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return number


def _positive_float(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a number") from exc
    if not 0.0 < number < 1e9:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return number


def _print_tools(registry, as_json: bool) -> int:
    specs = registry.specs()
    if as_json:
        _json(
            [
                {
                    "name": spec.name,
                    "kind": spec.kind,
                    "risk": spec.risk.value,
                    "description": spec.description,
                    "input_schema": spec.input_schema,
                }
                for spec in specs
            ]
        )
        return 0
    for spec in specs:
        first_line = spec.description.strip().splitlines()[0]
        print(
            f"{spec.name:28} {spec.kind:5} {spec.risk.value:10} {first_line}"
        )
    return 0


def _print_health(report: dict[str, Any]) -> int:
    print(f"agent mode: {report.get('mode')}")
    print(
        "motion tools registered: "
        + (", ".join(report.get("motion_tools_registered") or []) or "none")
    )
    preflight = report.get("preflight") or {}
    if not preflight.get("ok"):
        print(f"preflight: ERROR {preflight.get('error')}")
        preflight_rc = 2
    else:
        print(f"preflight: exit code {preflight.get('exit_code')}")
        output = str(preflight.get("output") or "").strip()
        if output:
            print(output)
        preflight_rc = 0 if preflight.get("exit_code") == 0 else 1

    world = report.get("world") or {}
    print(
        f"world: mode={world.get('mode')} live={world.get('live')} "
        f"stale={world.get('stale_observations')}"
    )
    for name, observation in sorted((world.get("observations") or {}).items()):
        print(
            f"  {name:6} live={observation.get('live')} "
            f"stale={observation.get('stale')} age_s={observation.get('age_s')} "
            f"timestamp={observation.get('timestamp')} "
            f"source={observation.get('timestamp_source')}"
        )
        if observation.get("error"):
            print(f"         error={observation.get('error')}")

    plan = report.get("plan_start_state") or {}
    if "error" in plan:
        print(f"plan start state: ERROR {plan.get('error')}")
    elif plan:
        print(
            "plan start state: "
            f"max {plan.get('max_delta_rad')} rad at {plan.get('worst_joint')} "
            f"(tolerance {plan.get('tolerance_rad')}, "
            f"within={plan.get('within_tolerance')}, live={plan.get('live')})"
        )
        if plan.get("missing_joints"):
            print(f"  missing joints: {plan.get('missing_joints')}")
        if plan.get("stale_observations"):
            print(f"  stale observations: {plan.get('stale_observations')}")
    else:
        print("plan start state: not checked")
    for note in report.get("limitations") or []:
        print(f"note: {note}")
    return preflight_rc


def _print_plan_summary(data: dict[str, Any]) -> int:
    print(f"plan: {data.get('path')} (created {data.get('created_at')})")
    print(f"method: {data.get('method')}")
    print(f"target: {json.dumps(data.get('target'), ensure_ascii=False)}")
    print(f"hand: {json.dumps(data.get('hand'), ensure_ascii=False)}")
    print(f"stages: {data.get('stage_count')}")
    for stage in data.get("stages") or []:
        print(
            f"  {stage.get('name')} ({stage.get('kind')}, "
            f"hand={stage.get('hand')}, segments={len(stage.get('segments') or [])})"
        )
    start_state = data.get("start_state") or {}
    print(
        f"start_state: {start_state.get('joint_count')} joints; "
        f"valid_in_moveit={start_state.get('checked_valid_in_moveit')}"
    )
    return 0


def _ask(args, config: AgentConfig) -> int:
    base_url = os.environ.get(config.llm_base_url_env)
    model_name = os.environ.get(config.llm_model_env)
    if not base_url or not model_name:
        print(
            "LLM is not configured. Set "
            f"{config.llm_base_url_env} and {config.llm_model_env} "
            f"(and usually {config.llm_api_key_env}), or edit config/agent.yaml.",
            file=sys.stderr,
        )
        return 2
    api_key = os.environ.get(config.llm_api_key_env)
    model = OpenAICompatibleChatModel(
        base_url=base_url,
        model=model_name,
        api_key=api_key,
        timeout_s=config.llm_timeout_s,
    )
    runtime = build_runtime(config, model)
    try:
        result = runtime.run(args.task, max_steps=args.max_steps)
    except LLMError as exc:
        print(f"model error: {exc}", file=sys.stderr)
        return 1
    if args.json:
        _json(result.to_dict())
    else:
        print(result.answer)
        print(
            f"[run {result.run_id}; steps={result.steps}; "
            f"tools={result.tool_calls}; stopped={result.stopped_reason}; "
            f"audit={result.audit_path}]",
            file=sys.stderr,
        )
    return 0


def _resolve_plan_path(config: AgentConfig, value: str) -> Path:
    path = Path(value).expanduser()
    if path.is_absolute():
        return path
    candidates = (
        config.workspace / path,
        config.fixtures_dir / path,
        Path.cwd() / path,
    )
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return candidates[0]


def _approve(args, config: AgentConfig) -> int:
    path = _resolve_plan_path(config, args.plan)
    try:
        plan = json.loads(path.read_text(encoding="utf-8"))
        validate_plan_document(plan)
    except (OSError, ValueError, ArtifactError) as exc:
        print(f"plan error: {exc}", file=sys.stderr)
        return 1
    artifact_id = plan.get("artifact_id")
    if not isinstance(artifact_id, str) or not artifact_id:
        print(
            "plan has no artifact_id; regenerate it with the current planner "
            "before approving a motion",
            file=sys.stderr,
        )
        return 1
    try:
        arguments = json.loads(args.arguments)
    except json.JSONDecodeError as exc:
        print(f"--arguments is not valid JSON: {exc}", file=sys.stderr)
        return 2
    if not isinstance(arguments, dict):
        print("--arguments must be a JSON object", file=sys.stderr)
        return 2
    try:
        token = ApprovalToken.issue(
            tool=args.tool,
            arguments=arguments,
            artifact_id=artifact_id,
            ttl_s=args.ttl,
        )
    except ApprovalError as exc:
        print(f"approval error: {exc}", file=sys.stderr)
        return 2
    payload = token.to_dict()
    if args.out:
        try:
            write_json_atomic(args.out, payload)
        except (OSError, ArtifactError) as exc:
            print(f"cannot write approval token: {exc}", file=sys.stderr)
            return 1
        print(
            f"approval token written: {args.out} "
            f"(tool={token.tool}, artifact={token.artifact_id[:12]}..., "
            f"expires={token.expires_at.isoformat()})"
        )
    else:
        _json(payload)
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="g1_agent", description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--config", type=Path, default=None,
        help="agent YAML file (default: config/agent.yaml or $G1_AGENT_CONFIG)",
    )
    parser.add_argument(
        "--version", action="version", version=f"g1_agent {__version__}"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    tools_parser = subparsers.add_parser("tools", help="list registered capabilities")
    tools_parser.add_argument("--json", action="store_true")

    health_parser = subparsers.add_parser(
        "health", help="run the read-only robot health skill"
    )
    health_parser.add_argument("--json", action="store_true")

    plan_parser = subparsers.add_parser(
        "inspect-plan", help="inspect a staged plan in tools/fixtures"
    )
    plan_parser.add_argument("path", nargs="?", default=None)
    plan_parser.add_argument("--json", action="store_true")

    ask_parser = subparsers.add_parser(
        "ask", help="run the model/tool loop for a task"
    )
    ask_parser.add_argument("task")
    ask_parser.add_argument("--max-steps", type=_positive_int, default=None)
    ask_parser.add_argument("--json", action="store_true")

    approve_parser = subparsers.add_parser(
        "approve",
        help="issue a human approval token bound to one plan and argument set",
    )
    approve_parser.add_argument(
        "--plan", required=True,
        help="saved plan path (absolute, or relative to the workspace/fixtures)",
    )
    approve_parser.add_argument("--tool", required=True, help="exact tool name")
    approve_parser.add_argument(
        "--arguments", default="{}",
        help="JSON object of exact tool arguments (default: {})",
    )
    approve_parser.add_argument(
        "--ttl", type=_positive_float, default=300.0,
        help="validity in seconds (default: 300)",
    )
    approve_parser.add_argument(
        "--out", type=Path, default=None,
        help="write token JSON here instead of stdout",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        config = AgentConfig.load(args.config)
    except Exception as exc:  # noqa: BLE001 -- show config errors as CLI text
        print(f"config error: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2

    if args.command == "approve":
        return _approve(args, config)

    registry = build_registry(config)
    try:
        context = build_tool_context(config)
    except Exception as exc:  # noqa: BLE001 -- fail closed on a bad approval file
        print(f"agent context error: {type(exc).__name__}: {exc}", file=sys.stderr)
        return 2
    if args.command == "tools":
        return _print_tools(registry, args.json)
    if args.command == "health":
        result = registry.invoke("robot_health", {}, context)
        if not result.ok:
            print(f"health error: {result.error}", file=sys.stderr)
            return 2
        report = result.data if isinstance(result.data, dict) else {}
        if args.json:
            _json(report)
            preflight = report.get("preflight") or {}
            return 0 if preflight.get("ok") and preflight.get("exit_code") == 0 else 1
        return _print_health(report)
    if args.command == "inspect-plan":
        arguments = {"path": args.path} if args.path else {}
        result = registry.invoke("read_staged_plan", arguments, context)
        if not result.ok:
            print(f"plan error: {result.error}", file=sys.stderr)
            return 1
        data = result.data if isinstance(result.data, dict) else {}
        if args.json:
            _json(data)
            return 0
        return _print_plan_summary(data)
    if args.command == "ask":
        return _ask(args, config)
    raise SystemExit(2)


if __name__ == "__main__":
    raise SystemExit(main())
