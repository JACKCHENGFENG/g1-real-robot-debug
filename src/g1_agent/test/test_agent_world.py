from __future__ import annotations

import json
import os
from datetime import datetime, timedelta, timezone

from g1_agent.world.state import WorldStore

NOW = datetime(2026, 12, 16, 0, 0, tzinfo=timezone.utc)
FINGERS = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]


def _write_fixtures(root):
    fixtures = root / "fixtures"
    fixtures.mkdir()
    pose_path = fixtures / "current_pose.json"
    pose_path.write_text(json.dumps({"q": [0.0] * 29}), encoding="utf-8")
    old = (NOW - timedelta(seconds=60)).timestamp()
    os.utime(pose_path, (old, old))
    (fixtures / "current_hands.json").write_text(
        json.dumps(
            {
                "saved_at": (NOW - timedelta(seconds=30)).isoformat(),
                "fingers": FINGERS,
                "left": [0.0] * 7,
                "right": [0.0] * 7,
            }
        ),
        encoding="utf-8",
    )
    (fixtures / "bottle_scene.json").write_text(
        json.dumps({"measured_at": (NOW - timedelta(seconds=600)).isoformat()}),
        encoding="utf-8",
    )
    return fixtures


def test_snapshot_has_provenance_age_and_staleness(tmp_path):
    fixtures = _write_fixtures(tmp_path)
    store = WorldStore(
        tmp_path, fixtures, stale_after_s=300, clock=lambda: NOW
    )
    snapshot = store.snapshot()

    assert snapshot.mode == "fixture_snapshot"
    assert snapshot.live is False
    assert snapshot.stale_observations == ["scene"]
    pose = snapshot.observations["pose"]
    assert pose.timestamp_source == "file_mtime"
    assert pose.age_s == 60
    assert pose.stale is False
    hands = snapshot.observations["hands"]
    assert hands.timestamp_source == "saved_at"
    assert hands.age_s == 30
    scene = snapshot.observations["scene"]
    assert scene.age_s == 600
    assert scene.stale is True

    as_dict = snapshot.to_dict()
    assert as_dict["observations"]["pose"]["data"]["q"] == [0.0] * 29
    assert as_dict["live"] is False


def test_missing_fixture_is_reported_not_raised(tmp_path):
    fixtures = tmp_path / "fixtures"
    fixtures.mkdir()
    store = WorldStore(tmp_path, fixtures, stale_after_s=300, clock=lambda: NOW)
    snapshot = store.snapshot()
    assert snapshot.observations["pose"].data is None
    assert snapshot.observations["pose"].stale is True
    assert snapshot.observations["pose"].error == "file not found"


def test_compact_utc_offset_in_saved_at_is_parsed(tmp_path):
    fixtures = _write_fixtures(tmp_path)
    (fixtures / "current_hands.json").write_text(
        json.dumps(
            {
                "saved_at": "2026-12-16T08:30:00+0900",
                "fingers": FINGERS,
                "left": [0.0] * 7,
                "right": [0.0] * 7,
            }
        ),
        encoding="utf-8",
    )
    store = WorldStore(tmp_path, fixtures, stale_after_s=300, clock=lambda: NOW)
    snapshot = store.snapshot()
    hands = snapshot.observations["hands"]
    assert hands.timestamp_source == "saved_at"
    assert hands.error is None
    assert hands.age_s == 1800.0


def test_summary_omits_bulky_observation_data(tmp_path):
    fixtures = _write_fixtures(tmp_path)
    store = WorldStore(tmp_path, fixtures, stale_after_s=300, clock=lambda: NOW)
    summary = store.snapshot().summary()
    assert "data" not in summary["observations"]["pose"]
    assert summary["observations"]["pose"]["age_s"] == 60
