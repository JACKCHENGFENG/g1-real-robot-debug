"""Structured run records are append-only and self-describing."""

from __future__ import annotations

import json
from pathlib import Path

from g1_core.runlog import RunRecorder


def test_run_recorder_writes_manifest_events_and_artifacts(tmp_path):
    run = RunRecorder.create(
        tmp_path, kind="unit_test", metadata={"plan": "plan.json"}
    )
    run.emit("started", value=1)
    target = run.record_artifact("artifact.json", {"x": 2})
    run.emit("done")
    run.close(status="ok", return_code=0)

    assert target.is_file()
    assert json.loads(target.read_text()) == {"x": 2}
    manifest = json.loads((run.run_dir / "run.json").read_text())
    assert manifest["kind"] == "unit_test"
    assert manifest["plan"] == "plan.json"
    events = [
        json.loads(line)
        for line in (run.run_dir / "events.jsonl").read_text().splitlines()
    ]
    assert [event["event"] for event in events] == [
        "started", "artifact_written", "done", "run_finished"
    ]
    assert [event["seq"] for event in events] == [1, 2, 3, 4]
    assert events[-1]["status"] == "ok"
