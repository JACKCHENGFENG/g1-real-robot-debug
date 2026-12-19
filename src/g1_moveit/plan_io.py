"""Loading and default paths for saved staged-plan artifacts.

Kept separate from ``staged_executor`` so the live runner does not import the
static replay module just to read a plan.  The loader applies the shared
``g1_core.artifacts`` contract (schema, content id, safety profile) and is
ROS-free.
"""

from __future__ import annotations

import json
from pathlib import Path

from g1_core.artifacts import ArtifactError, validate_plan_document

from . import model


def default_plan() -> Path:
    return model.workspace_root() / "tools" / "fixtures" / "moveit_plan_staged.json"


def default_scene() -> Path:
    return model.workspace_root() / "tools" / "fixtures" / "bottle_scene.json"


def load_plan(path: Path) -> dict:
    plan = json.loads(Path(path).read_text(encoding="utf-8"))
    try:
        validate_plan_document(plan)
    except ArtifactError as exc:
        raise ValueError(f"{path} is not a valid staged grasp plan: {exc}") from exc
    return plan
