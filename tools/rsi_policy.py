#!/usr/bin/env python3
"""Inspect, validate, diff, map and propose PolicyBundles (P1, offline only).

This tool never touches the robot and never promotes a policy.  ``propose``
writes a candidate bundle + a proposal JSON under ``log/rsi/proposals`` for
human review; promotion/canary is a separate, human-gated step.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

WS = Path(__file__).resolve().parent.parent
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from g1_rsi import evaluator as ev  # noqa: E402
from g1_rsi import policy as pol  # noqa: E402


def _resolve(value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else (WS / path).resolve()


def _parse_value(raw: str):
    text = raw.strip()
    lowered = text.lower()
    if lowered in ("true", "false"):
        return lowered == "true"
    if lowered in ("null", "none"):
        return None
    try:
        if text.startswith(("{", "[", '"')):
            return json.loads(text)
        if "." in text or "e" in lowered:
            return float(text)
        return int(text)
    except ValueError:
        return text


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("list", help="list policy bundles under policies/grasp")

    show = sub.add_parser("show", help="show one policy bundle")
    show.add_argument("--policy", default="policies/grasp/baseline.yaml")
    show.add_argument("--json", action="store_true")

    validate = sub.add_parser("validate", help="validate one policy bundle")
    validate.add_argument("--policy", required=True)

    diff = sub.add_parser("diff", help="diff base vs candidate policy")
    diff.add_argument("--base", default="policies/grasp/baseline.yaml")
    diff.add_argument("--candidate", required=True)

    flags = sub.add_parser("flags", help="map policy to operator CLI flags")
    flags.add_argument("--policy", required=True)

    propose = sub.add_parser("propose", help="write a validated candidate proposal")
    propose.add_argument("--base", default="policies/grasp/baseline.yaml")
    propose.add_argument("--set", dest="changes", action="append", default=[],
                         help="section.field=value change (repeatable)")
    propose.add_argument("--policy-id", default=None)
    propose.add_argument("--rationale", required=True)
    propose.add_argument("--episode", action="append", default=[])
    propose.add_argument("--out", default=None,
                         help="candidate YAML path (default log/rsi/proposals/<policy_id>.yaml)")
    propose.add_argument("--replay-spec", default="scenarios/policy/I45_requirements.json")
    propose.add_argument("--json", action="store_true")
    return parser


def _load(path: str) -> dict:
    return pol.load_policy(_resolve(path), workspace=WS)


def _cmd_list(_args) -> int:
    print(json.dumps(pol.list_policies(workspace=WS), ensure_ascii=False, indent=1))
    return 0


def _cmd_show(args) -> int:
    document = _load(args.policy)
    if args.json:
        print(json.dumps(document, ensure_ascii=False, indent=1))
    else:
        report = pol.validate_policy(document)
        print(json.dumps({
            "policy_id": document.get("policy_id"),
            "version": document.get("version"),
            "parent_policy_id": document.get("parent_policy_id"),
            "policy_hash": report["policy_hash"],
            "safety_profile_sha256": report["safety_profile_sha256"],
            "mutable_surface": document.get("mutable_surface"),
            "evidence": document.get("evidence"),
            "flags": pol.policy_to_flags(document),
        }, ensure_ascii=False, indent=1))
    return 0


def _cmd_validate(args) -> int:
    try:
        document = _load(args.policy)
        report = pol.validate_policy(document)
    except pol.PolicyError as exc:
        print(f"INVALID: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0


def _cmd_diff(args) -> int:
    base = _load(args.base)
    candidate = _load(args.candidate)
    print(json.dumps({
        "base": base.get("policy_id"),
        "candidate": candidate.get("policy_id"),
        "changes": pol.diff_policies(base, candidate),
    }, ensure_ascii=False, indent=1))
    return 0


def _cmd_flags(args) -> int:
    try:
        document = _load(args.policy)
        print(json.dumps({
            "policy_id": document.get("policy_id"),
            "policy_hash": pol.policy_hash(document),
            "flags": pol.policy_to_flags(document),
        }, ensure_ascii=False, indent=1))
    except pol.PolicyError as exc:
        print(f"INVALID: {exc}", file=sys.stderr)
        return 1
    return 0


def _cmd_propose(args) -> int:
    try:
        base = _load(args.base)
        changes = {}
        for item in args.changes:
            if "=" not in item:
                raise pol.PolicyError(f"--set must be section.field=value, got {item!r}")
            key, raw = item.split("=", 1)
            changes[key.strip()] = _parse_value(raw)
        candidate = pol.build_candidate_policy(
            base,
            changes,
            policy_id=args.policy_id,
            rationale=args.rationale,
            evidence_episode_ids=args.episode,
        )
        candidate["policy_hash"] = pol.policy_hash(candidate)
        pol.validate_policy(candidate)
    except pol.PolicyError as exc:
        print(f"proposal rejected: {exc}", file=sys.stderr)
        return 1
    replay = None
    replay_path = _resolve(args.replay_spec)
    if replay_path.is_file():
        try:
            replay = ev.evaluate_policy_replay(
                candidate, json.loads(replay_path.read_text(encoding="utf-8"))
            )
            replay["spec_path"] = str(replay_path.relative_to(WS))
        except Exception as exc:  # noqa: BLE001 - proposal still written with warning
            replay = {"error": f"{type(exc).__name__}: {exc}"}
    out = _resolve(args.out) if args.out else (
        WS / "log" / "rsi" / "proposals" / f"{candidate['policy_id']}.yaml"
    )
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(pol.dump_policy_yaml(candidate), encoding="utf-8")
    proposal = {
        "schema_version": 1,
        "kind": "policy_proposal",
        "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "policy_id": candidate["policy_id"],
        "parent_policy_id": candidate["parent_policy_id"],
        "policy_hash": candidate["policy_hash"],
        "base_policy_hash": candidate["provenance"]["base_policy_hash"],
        "candidate_path": str(out.relative_to(WS)) if out.is_relative_to(WS) else str(out),
        "changes": pol.diff_policies(base, candidate),
        "rationale": args.rationale,
        "evidence_episode_ids": list(dict.fromkeys(args.episode)),
        "validation": pol.validate_policy(candidate),
        "policy_replay": replay,
        "promotion_ready": False,
        "note": (
            "Proposal only. Not applied to the robot, not promoted, no approval "
            "token issued. Promotion requires offline gates + human review + "
            "real-robot canary (thermal/recovery evidence)."
        ),
    }
    proposal_path = out.with_suffix(".proposal.json")
    proposal_path.write_text(
        json.dumps(proposal, ensure_ascii=False, indent=1, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    if args.json:
        print(json.dumps(proposal, ensure_ascii=False, indent=1))
    else:
        print(
            f"wrote candidate {out}\nwrote proposal {proposal_path}\n"
            f"policy_id={candidate['policy_id']} changes={len(proposal['changes'])} "
            f"promotion_ready=False"
        )
    return 0


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    handlers = {
        "list": _cmd_list,
        "show": _cmd_show,
        "validate": _cmd_validate,
        "diff": _cmd_diff,
        "flags": _cmd_flags,
        "propose": _cmd_propose,
    }
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
