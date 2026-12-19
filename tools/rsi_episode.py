#!/usr/bin/env python3
"""Export/validate/index Episode v1 records for bounded-RSI P0.

Read-only: only reads ``log/runs``, optional stdout logs/annotations, and
writes Episode JSON under ``log/episodes``.  No ROS node, no robot service,
no motion command.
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

from g1_rsi import episode as ep  # noqa: E402


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    exp = sub.add_parser("export", help="export one run directory as an Episode")
    exp.add_argument("--run", required=True, help="log/runs/<run_id> directory")
    exp.add_argument("--log", default=None, help="stdout log for this run")
    exp.add_argument("--extra-log", action="append", default=[],
                     help="additional evidence log (e.g. manual return)")
    exp.add_argument("--annotation", default=None,
                     help="optional JSON annotations (incident ids, manual recovery, ...)")
    exp.add_argument("--incident", action="append", default=[],
                     help="incident id, e.g. I-45 (repeatable)")
    exp.add_argument("--out", default=None,
                     help="output path (default log/episodes/<episode_id>.json)")
    exp.add_argument("--json", action="store_true", help="print the episode JSON")

    all_p = sub.add_parser("export-all", help="export every run under a runs root")
    all_p.add_argument("--runs-root", default="log/runs")
    all_p.add_argument("--out-dir", default="log/episodes")
    all_p.add_argument("--skip-errors", action="store_true",
                       help="continue past runs that cannot be exported")

    index_p = sub.add_parser("index", help="rebuild log/episodes/index.json")
    index_p.add_argument("--dir", default="log/episodes")
    index_p.add_argument("--out", default=None)

    validate_p = sub.add_parser("validate", help="validate one Episode JSON")
    validate_p.add_argument("--episode", required=True)

    show_p = sub.add_parser("show", help="print a compact Episode summary")
    show_p.add_argument("--episode", required=True)
    show_p.add_argument("--json", action="store_true")
    return parser


def _resolve(value: str) -> Path:
    path = Path(value)
    return path if path.is_absolute() else (WS / path).resolve()


def _load_annotations(path: str | None) -> dict:
    if not path:
        return {}
    data = json.loads(_resolve(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise SystemExit("--annotation must contain a JSON object")
    return data


def _cmd_export(args) -> int:
    annotations = _load_annotations(args.annotation)
    try:
        episode = ep.export_episode(
            _resolve(args.run),
            log_path=_resolve(args.log) if args.log else None,
            extra_logs=[_resolve(p) for p in args.extra_log],
            annotations=annotations,
            incident_ids=args.incident,
            workspace=WS,
        )
    except ep.EpisodeError as exc:
        print(f"episode export failed: {exc}", file=sys.stderr)
        return 1
    out = _resolve(args.out) if args.out else WS / "log" / "episodes" / (
        f"{episode['episode_id']}.json"
    )
    ep.write_episode(episode, out)
    summary = ep.summarize_episode(episode)
    summary["episode_path"] = ep._rel(out, WS)
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    if args.json:
        print(json.dumps(episode, ensure_ascii=False, indent=1))
    return 0


def _cmd_export_all(args) -> int:
    runs_root = _resolve(args.runs_root)
    out_dir = _resolve(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    exported = []
    errors = []
    for run_dir in sorted(p for p in runs_root.iterdir() if p.is_dir()):
        if not (run_dir / "run.json").is_file():
            continue
        try:
            episode = ep.export_episode(run_dir, workspace=WS)
            out = out_dir / f"{episode['episode_id']}.json"
            ep.write_episode(episode, out)
            exported.append(episode["episode_id"])
        except Exception as exc:  # noqa: BLE001 - batch reporting
            errors.append({"run": run_dir.name, "error": f"{type(exc).__name__}: {exc}"})
            if not args.skip_errors:
                print(
                    f"failed to export {run_dir.name}: {type(exc).__name__}: {exc}",
                    file=sys.stderr,
                )
    index = ep.build_index(out_dir, workspace=WS)
    print(json.dumps({
        "exported": len(exported),
        "errors": errors,
        "episodes_dir": ep._rel(out_dir, WS),
        "index_count": index["count"],
        "success_count": index["success_count"],
        "failure_class_counts": index["failure_class_counts"],
    }, ensure_ascii=False, indent=1))
    return 0 if (not errors or args.skip_errors) else 1


def _cmd_index(args) -> int:
    root = _resolve(args.dir)
    out = _resolve(args.out) if args.out else None
    index = ep.build_index(root, out_path=out, workspace=WS)
    print(json.dumps({
        "index": ep._rel(root / "index.json", WS),
        "count": index["count"],
        "success_count": index["success_count"],
        "failure_class_counts": index["failure_class_counts"],
    }, ensure_ascii=False, indent=1))
    return 0


def _cmd_validate(args) -> int:
    try:
        episode = ep.load_episode(_resolve(args.episode))
    except (OSError, ValueError, ep.EpisodeError, json.JSONDecodeError) as exc:
        print(f"INVALID: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(ep.validate_episode(episode), ensure_ascii=False, indent=1))
    return 0


def _cmd_show(args) -> int:
    try:
        episode = ep.load_episode(_resolve(args.episode))
    except (OSError, ValueError, ep.EpisodeError, json.JSONDecodeError) as exc:
        print(f"cannot load episode: {exc}", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(episode, ensure_ascii=False, indent=1))
        return 0
    summary = ep.summarize_episode(episode)
    summary["outcome"] = episode.get("outcome")
    summary["metrics"] = episode.get("metrics")
    summary["recovery"] = {
        k: (episode.get("recovery") or {}).get(k)
        for k in ("outcome", "attempts", "power_off_required", "manual_recovery")
    }
    summary["missing"] = episode.get("missing")
    print(json.dumps(summary, ensure_ascii=False, indent=1))
    return 0


def main(argv=None) -> int:
    args = _parser().parse_args(argv)
    handlers = {
        "export": _cmd_export,
        "export-all": _cmd_export_all,
        "index": _cmd_index,
        "validate": _cmd_validate,
        "show": _cmd_show,
    }
    return handlers[args.command](args)


if __name__ == "__main__":
    raise SystemExit(main())
