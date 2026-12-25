"""Offline ranking of already-validated staged grasp plans (P1.5).

This module never touches a robot, ROS, or the safety kernel.  It only ranks
*plans that have already passed MoveIt collision/guard validation and the
artifact checks* by their offline gravity-torque / duration proxy, so that a
prepare run with multiple feasible OMPL candidates can pick a lower thermal
burden instead of blindly taking the first accepted plan (I-45 peaked at 114 C
on j22/j23; see docs/rsi-architecture.md P1 "experiment A").

The score is a *characterisation proxy*, not a thermal certification: it uses
the same gravity feed-forward model as ``plan_metrics`` and normalises each
component against the worst candidate in the set, so the absolute weights have
no physical units and the ranking is deterministic and reproducible.  Safety
margin is never traded away: this module cannot admit a plan that was rejected
by any guard, and a caller must keep the original candidate order as the
fallback when no candidate has usable metrics.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence

WS = Path(__file__).resolve().parents[2]
SCHEMA_VERSION = 1

#: Relative weights of the normalised components (higher = more important).
#: Integral of tau^2 is the dominant copper-loss proxy; peak torque bounds
#: instantaneous current; duration scales energy over time.
DEFAULT_WEIGHTS: Dict[str, float] = {
    "integral_tau2": 0.70,
    "peak_tau": 0.20,
    "duration": 0.10,
}


def _stage_value(stage: Mapping[str, Any], key: str) -> Optional[float]:
    value = stage.get(key)
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if number == number else None  # reject NaN


def extract_cost_features(
    metrics: Mapping[str, Any],
) -> Dict[str, Any]:
    """Pull the comparable cost features out of ``compute_plan_metrics``.

    Returns ``available=False`` with a reason whenever the metrics are
    missing or any required stage is unusable, so a broken candidate is never
    scored as "free".
    """
    if not metrics.get("available"):
        return {
            "available": False,
            "reason": str(metrics.get("error") or "metrics unavailable"),
        }
    approach = metrics.get("approach") or {}
    descent = metrics.get("descent") or {}
    if not approach.get("available") or not descent.get("available"):
        return {
            "available": False,
            "reason": "approach or descent stage metrics unavailable",
        }

    # Integral of tau^2 adds across stages (total thermal load); peak torque
    # is the maximum over both stages and both shoulder joints (worst
    # instantaneous current), never a sum.
    components = {}
    for key in (
        "j22_integral_tau2", "j23_integral_tau2",
        "j22_peak_nm", "j23_peak_nm",
    ):
        values = [
            _stage_value(approach, key),
            _stage_value(descent, key),
        ]
        values = [v for v in values if v is not None]
        if not values:
            return {
                "available": False,
                "reason": f"no usable values for {key}",
            }
        components[key] = sum(values) if key.endswith("integral_tau2") else max(values)

    tau2_sum = (
        components["j22_integral_tau2"]
        + components["j23_integral_tau2"]
    )
    peak_max = max(
        components["j22_peak_nm"],
        components["j23_peak_nm"],
    )
    duration_total = (
        float(approach.get("duration_s") or 0.0)
        + float(descent.get("duration_s") or 0.0)
    )
    return {
        "available": True,
        "tau2_sum": round(tau2_sum, 3),
        "peak_max_nm": round(peak_max, 3),
        "duration_total_s": round(duration_total, 3),
        "j22_integral_tau2": round(components["j22_integral_tau2"], 3),
        "j23_integral_tau2": round(components["j23_integral_tau2"], 3),
        "j22_peak_nm": round(components["j22_peak_nm"], 3),
        "j23_peak_nm": round(components["j23_peak_nm"], 3),
    }


def validate_weights(weights: Optional[Mapping[str, float]] = None) -> Dict[str, float]:
    """Return validated positive weights, or raise ValueError."""
    chosen = dict(DEFAULT_WEIGHTS if weights is None else weights)
    if set(chosen) != set(DEFAULT_WEIGHTS):
        raise ValueError(
            f"weights must contain exactly {sorted(DEFAULT_WEIGHTS)}, "
            f"got {sorted(chosen)}"
        )
    for key, value in chosen.items():
        try:
            number = float(value)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"weight {key} must be numeric") from exc
        if not (number == number) or number < 0.0:
            raise ValueError(f"weight {key} must be finite and >= 0")
        chosen[key] = number
    if sum(chosen.values()) <= 0.0:
        raise ValueError("at least one weight must be positive")
    return chosen


def score_candidates(
    candidates: Sequence[Mapping[str, Any]],
    *,
    weights: Optional[Mapping[str, float]] = None,
) -> Dict[str, Any]:
    """Score candidate feature dicts and return a deterministic ranking.

    Each candidate must be a mapping with ``extract_cost_features`` output
    (``available``, ``tau2_sum``, ``peak_max_nm``, ``duration_total_s``).
    Lower ``score`` is better.  ``score`` is normalised to [0, 1] using the
    maximum of each feature across the usable candidates; ties break on the
    original candidate order.
    """
    w = validate_weights(weights)
    usable: List[Dict[str, Any]] = []
    rejected: List[Dict[str, Any]] = []
    for index, candidate in enumerate(candidates):
        features = candidate.get("features") or extract_cost_features(candidate)
        if not features.get("available"):
            rejected.append({
                "index": index,
                "label": candidate.get("label"),
                "reason": features.get("reason") or "metrics unavailable",
            })
            continue
        usable.append({
            "index": index,
            "label": candidate.get("label"),
            "features": features,
        })

    if not usable:
        return {
            "schema_version": SCHEMA_VERSION,
            "available": False,
            "reason": "no candidate had usable metrics",
            "weights": w,
            "ranking": [],
            "rejected": rejected,
        }

    refs = {
        "integral_tau2": max(
            (item["features"]["tau2_sum"] for item in usable), default=0.0
        ),
        "peak_tau": max(
            (item["features"]["peak_max_nm"] for item in usable), default=0.0
        ),
        "duration": max(
            (item["features"]["duration_total_s"] for item in usable), default=0.0
        ),
    }
    norm = {
        "integral_tau2": refs["integral_tau2"] or 1.0,
        "peak_tau": refs["peak_tau"] or 1.0,
        "duration": refs["duration"] or 1.0,
    }
    ranking: List[Dict[str, Any]] = []
    for item in usable:
        f = item["features"]
        parts = {
            "integral_tau2": w["integral_tau2"] * f["tau2_sum"] / norm["integral_tau2"],
            "peak_tau": w["peak_tau"] * f["peak_max_nm"] / norm["peak_tau"],
            "duration": w["duration"] * f["duration_total_s"] / norm["duration"],
        }
        ranking.append({
            "index": item["index"],
            "label": item["label"],
            "features": f,
            "parts": {k: round(v, 6) for k, v in parts.items()},
            "score": round(sum(parts.values()), 6),
        })
    ranking.sort(key=lambda entry: (entry["score"], entry["index"]))
    for position, entry in enumerate(ranking, start=1):
        entry["rank"] = position
    return {
        "schema_version": SCHEMA_VERSION,
        "available": True,
        "weights": w,
        "references": {k: round(v, 3) for k, v in refs.items()},
        "ranking": ranking,
        "rejected": rejected,
    }


def select_plan(
    plan_paths: Sequence[str | Path],
    *,
    workspace: str | Path = WS,
    weights: Optional[Mapping[str, float]] = None,
) -> Dict[str, Any]:
    """Rank staged-plan JSON files by offline torque/duration cost.

    ``plan_paths`` must already be validated plans.  The returned dict has
    ``selected`` (the winning path, or None when nothing was usable),
    ``fallback`` (the first input path, for callers that must always write a
    plan), ``decision`` (the full ranking), and ``metrics_by_path`` so the
    caller can log the numbers it based the choice on.
    """
    from .plan_metrics import compute_plan_metrics

    ws = Path(workspace).resolve()
    candidates: List[Dict[str, Any]] = []
    metrics_by_path: Dict[str, Any] = {}
    for path in plan_paths:
        p = Path(path)
        if not p.is_absolute():
            p = (ws / p).resolve()
        metrics = compute_plan_metrics(p, workspace=ws)
        metrics_by_path[str(p)] = metrics
        candidates.append({
            "label": str(p),
            "features": extract_cost_features(metrics),
        })
    decision = score_candidates(candidates, weights=weights)
    selected = None
    if decision["available"]:
        best = decision["ranking"][0]
        selected = plan_paths[best["index"]]
    return {
        "schema_version": SCHEMA_VERSION,
        "kind": "plan_selection",
        "available": decision["available"],
        "reason": decision.get("reason"),
        "selected": selected,
        "fallback": plan_paths[0] if plan_paths else None,
        "decision": decision,
        "metrics_by_path": metrics_by_path,
    }
