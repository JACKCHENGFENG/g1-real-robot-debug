"""Read-only RSI P1 tools: episodes, incidents, scorecards, policies, proposals.

All handlers only read workspace files or compute in memory.  None writes to
the workspace, publishes ROS topics, starts a stack or commands the robot.
``suggest_policy_patch`` returns a validated candidate bundle and its coverage
as data; saving/promoting it is a separate human-reviewed action.
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any, Mapping

from .base import Tool, ToolContext, ToolRisk, ToolSpec, object_schema

_EPISODE_ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,160}$")
_FILENAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,200}$")
_POLICY_ID_RE = re.compile(r"^[a-z][a-z0-9_.-]{2,79}$")
_INCIDENT_HEADING_RE = re.compile(r"^##\s+(I-\d+)[｜|:：-]\s*(.+)$")


def _workspace(context: ToolContext) -> Path:
    return Path(context.workspace).expanduser().resolve()


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _clip(text: str, limit: int = 1200) -> str:
    if len(text) <= limit:
        return text
    return text[:limit] + f"\n...[truncated {len(text) - limit} characters]"


def _episodes_dir(ws: Path) -> Path:
    return ws / "log" / "episodes"


def _scorecards_dir(ws: Path) -> Path:
    return ws / "log" / "rsi" / "scorecards"


def _policies_dir(ws: Path) -> Path:
    return ws / "policies"


def build_list_episodes_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        index_path = _episodes_dir(ws) / "index.json"
        if not index_path.is_file():
            return {
                "available": False,
                "episodes": [],
                "note": (
                    "log/episodes/index.json not found; run "
                    "python3 tools/rsi_episode.py export-all first"
                ),
            }
        index = _read_json(index_path)
        entries = list(index.get("entries") or [])
        failure_class = arguments.get("failure_class")
        include_success = bool(arguments.get("include_success", True))
        if failure_class:
            entries = [
                e for e in entries
                if failure_class in (e.get("failure_classes") or [])
            ]
        if not include_success:
            entries = [e for e in entries if not e.get("success")]
        limit = int(arguments.get("limit", 20))
        selected = entries[:limit]
        return {
            "available": True,
            "episodes_dir": "log/episodes",
            "total": index.get("count"),
            "matched": len(entries),
            "returned": len(selected),
            "episodes": selected,
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="list_episodes",
            description=(
                "List recorded RSI episodes from log/episodes/index.json, optionally "
                "filtered by failure class or success. Read-only; no robot access."
            ),
            input_schema=object_schema({
                "failure_class": {"type": "string", "minLength": 1},
                "limit": {"type": "integer", "minimum": 1, "maximum": 100},
                "include_success": {"type": "boolean"},
            }),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def build_get_episode_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        episode_id = str(arguments.get("episode_id") or "")
        if not _EPISODE_ID_RE.match(episode_id):
            raise ValueError(f"invalid episode_id {episode_id!r}")
        path = _episodes_dir(ws) / f"{episode_id}.json"
        if not path.is_file():
            raise FileNotFoundError(f"episode not found: {episode_id}")
        from g1_rsi.episode import load_episode

        episode = load_episode(path)
        return {
            "available": True,
            "episode_path": f"log/episodes/{episode_id}.json",
            "episode": episode,
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="get_episode",
            description=(
                "Read one Episode v1 JSON (metrics, failure classes, recovery, "
                "evidence, missing fields). Read-only."
            ),
            input_schema=object_schema({
                "episode_id": {"type": "string", "minLength": 1},
            }, required=("episode_id",)),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def build_search_incidents_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        query = str(arguments.get("query") or "").strip()
        if not query:
            raise ValueError("query must be non-empty")
        limit = int(arguments.get("limit", 5))
        path = ws / "docs" / "incidents.md"
        if not path.is_file():
            return {"available": False, "matches": [], "note": "docs/incidents.md not found"}
        text = path.read_text(encoding="utf-8", errors="replace")
        sections = []
        current = None
        for line in text.splitlines():
            heading = _INCIDENT_HEADING_RE.match(line.strip())
            if heading:
                if current is not None:
                    sections.append(current)
                current = {
                    "id": heading.group(1),
                    "title": heading.group(2).strip(),
                    "lines": [],
                }
            elif current is not None:
                current["lines"].append(line)
        if current is not None:
            sections.append(current)
        needle = query.lower()
        matches = []
        for section in sections:
            body = "\n".join(section["lines"])
            haystack = f"{section['id']} {section['title']}\n{body}".lower()
            if needle not in haystack:
                continue
            position = haystack.find(needle)
            start = max(0, position - 180)
            excerpt = haystack[start:start + 700] if position >= 0 else haystack[:700]
            matches.append({
                "id": section["id"],
                "title": section["title"],
                "excerpt": _clip(excerpt.replace("\n", " "), 700),
            })
            if len(matches) >= limit:
                break
        return {
            "available": True,
            "query": query,
            "matches": matches,
            "returned": len(matches),
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="search_incidents",
            description=(
                "Search the local docs/incidents.md knowledge base by keyword and "
                "return matching incident ids, titles and excerpts. Read-only."
            ),
            input_schema=object_schema({
                "query": {"type": "string", "minLength": 1, "maxLength": 200},
                "limit": {"type": "integer", "minimum": 1, "maximum": 20},
            }, required=("query",)),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def build_get_scorecard_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        root = _scorecards_dir(ws)
        if not root.is_dir():
            return {
                "available": False,
                "note": "log/rsi/scorecards not found; run tools/rsi_eval.py first",
            }
        explicit = arguments.get("file")
        files = sorted(root.glob("*.json"))
        if explicit:
            if not _FILENAME_RE.match(str(explicit)) or not str(explicit).endswith(".json"):
                raise ValueError("file must be a plain scorecard JSON filename")
            candidate = root / str(explicit)
            if not candidate.is_file():
                raise FileNotFoundError(f"scorecard not found: {explicit}")
            selected = candidate
        else:
            if not files:
                return {"available": False, "note": "no scorecards yet"}
            label = arguments.get("label")
            if label:
                matching = []
                for path in files:
                    try:
                        doc = _read_json(path)
                    except Exception:
                        continue
                    if doc.get("label") == label or label in path.name:
                        matching.append(path)
                files = matching
            if not files:
                return {"available": False, "note": f"no scorecard matching label {label!r}"}
            selected = sorted(files, key=lambda p: p.stat().st_mtime)[-1]
        try:
            doc = _read_json(selected)
        except Exception as exc:
            raise ValueError(f"cannot read scorecard {selected.name}: {exc}") from exc
        include_full = bool(arguments.get("include_full", False))
        summary = {
            "available": True,
            "scorecard_path": str(selected.relative_to(ws)) if selected.is_relative_to(ws) else str(selected),
            "label": doc.get("label"),
            "generated_at": doc.get("generated_at"),
            "evaluator_version": doc.get("evaluator_version"),
            "overall_pass": doc.get("overall_pass"),
            "promotion_ready": doc.get("promotion_ready"),
            "promotion_blockers": doc.get("promotion_blockers"),
            "hard_gates": doc.get("hard_gates"),
            "golden": {
                k: (doc.get("golden") or {}).get(k)
                for k in ("total", "passed", "failed", "status")
            },
            "pytest": {
                k: (doc.get("pytest") or {}).get(k)
                for k in ("status", "passed", "failed", "duration_s")
            } if isinstance(doc.get("pytest"), Mapping) else None,
            "policy": {
                k: (doc.get("policy") or {}).get(k)
                for k in ("policy_id", "version", "policy_hash", "available", "error")
            },
            "policy_replay": {
                k: (doc.get("policy_replay") or {}).get(k)
                for k in (
                    "requirements_total", "requirements_met", "coverage_ratio",
                    "promotion_ready", "promotion_blockers",
                )
            } if isinstance(doc.get("policy_replay"), Mapping) else None,
            "episode_summary": {
                k: (doc.get("episode_summary") or {}).get(k)
                for k in (
                    "total", "valid", "success_count", "failure_class_counts",
                    "recovery_outcome_counts", "peak_winding_c", "mean_wall_s",
                )
            },
            "comparison": doc.get("comparison"),
            "read_only": True,
        }
        if include_full:
            summary["full"] = doc
        return summary

    return Tool(
        spec=ToolSpec(
            name="get_scorecard",
            description=(
                "Read the latest (or a named/label-matched) RSI scorecard: gates, "
                "episode summary, golden/pytest, policy coverage and blockers. "
                "Read-only; a scorecard is not an approval."
            ),
            input_schema=object_schema({
                "label": {"type": "string", "minLength": 1},
                "file": {"type": "string", "minLength": 1},
                "include_full": {"type": "boolean"},
            }),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def build_get_policy_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        from g1_rsi import policy as pol

        reference = arguments.get("policy")
        if not reference:
            return {
                "available": True,
                "policies": pol.list_policies(workspace=ws),
                "read_only": True,
            }
        reference = str(reference)
        candidates = []
        if reference.endswith((".yaml", ".yml", ".json")):
            path = Path(reference)
            if not path.is_absolute():
                path = ws / path
            resolved = path.resolve()
            policies_root = _policies_dir(ws).resolve()
            if policies_root not in resolved.parents and resolved != policies_root:
                raise ValueError("policy path must stay under policies/")
            candidates = [resolved]
        else:
            if not _POLICY_ID_RE.match(reference):
                raise ValueError(f"invalid policy id {reference!r}")
            for entry in pol.list_policies(workspace=ws):
                if entry.get("valid") and entry.get("policy_id") == reference:
                    candidates = [ws / entry["path"]]
                    break
        if not candidates or not candidates[0].is_file():
            raise FileNotFoundError(f"policy not found: {reference}")
        document = pol.load_policy(candidates[0], workspace=ws)
        report = pol.validate_policy(document)
        return {
            "available": True,
            "policy_path": str(candidates[0].relative_to(ws)) if candidates[0].is_relative_to(ws) else str(candidates[0]),
            "policy": document,
            "validation": report,
            "flags": pol.policy_to_flags(document),
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="get_policy",
            description=(
                "List PolicyBundles or read/validate one by id or path under "
                "policies/. Includes mapped CLI flags. Read-only; policies are "
                "not applied by this tool."
            ),
            input_schema=object_schema({
                "policy": {"type": "string", "minLength": 1},
            }),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )


def build_suggest_policy_patch_tool(workspace: str | Path) -> Tool:
    ws = Path(workspace).expanduser().resolve()

    def handler(arguments, _context):
        from g1_rsi import evaluator as ev
        from g1_rsi import policy as pol

        base_reference = str(arguments.get("base_policy") or "policies/grasp/baseline.yaml")
        base_path = Path(base_reference)
        if not base_path.is_absolute():
            base_path = ws / base_path
        resolved = base_path.resolve()
        policies_root = _policies_dir(ws).resolve()
        if policies_root not in resolved.parents and resolved != policies_root:
            raise ValueError("base_policy must stay under policies/")
        base = pol.load_policy(resolved, workspace=ws)
        changes = arguments.get("changes")
        if not isinstance(changes, Mapping) or not changes:
            raise ValueError("changes must be a non-empty object of dot-path -> value")
        candidate = pol.build_candidate_policy(
            base,
            changes,
            policy_id=arguments.get("policy_id"),
            rationale=str(arguments.get("rationale") or ""),
            evidence_episode_ids=list(arguments.get("evidence_episode_ids") or []),
            author="g1_agent.tools.suggest_policy_patch",
        )
        candidate["policy_hash"] = pol.policy_hash(candidate)
        validation = pol.validate_policy(candidate)
        replay = None
        replay_path = ws / "scenarios" / "policy" / "I45_requirements.json"
        if replay_path.is_file():
            try:
                replay = ev.evaluate_policy_replay(
                    candidate, _read_json(replay_path)
                )
                replay["spec_path"] = "scenarios/policy/I45_requirements.json"
            except Exception as exc:  # noqa: BLE001 - proposal remains usable with warning
                replay = {"error": f"{type(exc).__name__}: {exc}"}
        return {
            "proposal_only": True,
            "written": False,
            "applied": False,
            "promotion_ready": False,
            "note": (
                "In-memory proposal only: no file written, no policy applied, no "
                "robot motion. A human must save/review it and approve any canary."
            ),
            "candidate": candidate,
            "changes": pol.diff_policies(base, candidate),
            "validation": validation,
            "policy_replay": replay,
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="suggest_policy_patch",
            description=(
                "Compute a validated, bounded candidate PolicyBundle from a base "
                "bundle plus dot-path changes (e.g. perception.live_scene_anchor_grace_s). "
                "Returns the candidate, diff, hard-bound validation and I-45 policy "
                "coverage. Does NOT write files, apply the policy or move the robot; "
                "promotion stays blocked on real canary evidence."
            ),
            input_schema=object_schema({
                "base_policy": {"type": "string", "minLength": 1},
                "policy_id": {"type": "string", "minLength": 3, "maxLength": 80},
                "changes": {"type": "object"},
                "rationale": {"type": "string", "minLength": 1, "maxLength": 4000},
                "evidence_episode_ids": {
                    "type": "array", "items": {"type": "string"},
                },
            }, required=("changes", "rationale")),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )
