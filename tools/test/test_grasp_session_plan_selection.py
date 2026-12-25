"""Tests for prepare's offline multi-plan torque selection (P1.5)."""

from __future__ import annotations

import json
import shutil
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import grasp_session as gs  # noqa: E402
from g1_rsi import plan_selection  # noqa: E402


def _lighter_copy(src: Path, dst: Path, *, factor: float = 0.5) -> Path:
    doc = json.loads(src.read_text(encoding="utf-8"))
    for stage in doc["stages"]:
        for segment in stage.get("segments") or []:
            for point in segment.get("points") or []:
                if "t" in point:
                    point["t"] = float(point["t"]) * factor
    dst.write_text(json.dumps(doc), encoding="utf-8")
    return dst


def test_prepare_cli_accepts_plan_samples():
    assert gs.build_parser().parse_args(["prepare"]).plan_samples == 1
    assert gs.build_parser().parse_args(
        ["prepare", "--plan-samples", "3"]
    ).plan_samples == 3


def test_planner_command_supports_out_override(tmp_path):
    out = tmp_path / "candidate.json"
    cmd = gs._planner_command(0.25, 200, 120.0, 0.20, out=out)
    assert cmd[cmd.index("--out") + 1] == str(out)
    plain = gs._planner_command(0.25, 200, 120.0, 0.20)
    assert "--out" not in plain


def test_select_best_plan_installs_winner_and_records_decision(tmp_path, monkeypatch):
    plan = gs.PLAN.read_text(encoding="utf-8")
    heavy = tmp_path / "heavy.json"
    heavy.write_text(plan, encoding="utf-8")
    light = _lighter_copy(gs.PLAN, tmp_path / "light.json")
    target = tmp_path / "selected_plan.json"
    monkeypatch.setattr(gs, "PLAN", target)

    selection: dict = {}
    chosen = gs._select_best_plan([heavy, light], selection_out=selection)
    assert chosen == light
    assert json.loads(target.read_text(encoding="utf-8")) == json.loads(
        light.read_text(encoding="utf-8")
    )
    assert selection["enabled"] is True
    assert selection["available"] is True
    assert selection["candidates"] == 2
    assert selection["ranking"][0]["rank"] == 1
    assert selection["ranking"][0]["score"] <= selection["ranking"][1]["score"]


def test_select_best_plan_falls_back_when_no_metrics(tmp_path, monkeypatch):
    heavy = tmp_path / "first.json"
    heavy.write_text(gs.PLAN.read_text(encoding="utf-8"), encoding="utf-8")
    broken = tmp_path / "broken.json"
    broken.write_text('{"stages": []}', encoding="utf-8")
    target = tmp_path / "selected_plan.json"
    monkeypatch.setattr(gs, "PLAN", target)

    selection: dict = {}
    chosen = gs._select_best_plan([heavy, broken], selection_out=selection)
    assert chosen == heavy
    assert selection["available"] is True
    assert len(selection["rejected"]) == 1
    assert json.loads(target.read_text(encoding="utf-8")) == json.loads(
        heavy.read_text(encoding="utf-8")
    )


def test_write_preview_records_plan_selection(tmp_path, monkeypatch):
    shutil.copy(gs.PLAN, tmp_path / "plan.json")
    shutil.copy(gs.SCENE, tmp_path / "scene.json")
    monkeypatch.setattr(gs, "PLAN", tmp_path / "plan.json")
    monkeypatch.setattr(gs, "SCENE", tmp_path / "scene.json")
    monkeypatch.setattr(gs, "PREVIEW", tmp_path / "preview.json")
    plan = json.loads(gs.PLAN.read_text(encoding="utf-8"))
    scene = json.loads(gs.SCENE.read_text(encoding="utf-8"))
    gs._write_preview(plan, scene, 1.0, {"enabled": True, "candidates": 3})
    doc = json.loads(gs.PREVIEW.read_text(encoding="utf-8"))
    assert doc["plan_selection"] == {"enabled": True, "candidates": 3}
    assert doc["close_thumb_delay_s"] == 1.0
    gs._write_preview(plan, scene, 0.0, None)
    doc = json.loads(gs.PREVIEW.read_text(encoding="utf-8"))
    assert doc["plan_selection"] is None
