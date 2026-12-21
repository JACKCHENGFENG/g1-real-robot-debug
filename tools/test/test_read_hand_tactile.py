"""Tests for the read-only Dex3-1 tactile probe (no ROS / robot needed)."""

from __future__ import annotations

import json
import sys
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
for _path in (WS / "src", WS / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

import read_hand_tactile as rht  # noqa: E402


def _modules(pressure_value=0.0):
    pressures = [[pressure_value] * 12 for _ in range(len(rht.FINGERS))]
    temperatures = [[30.0] * 12 for _ in range(len(rht.FINGERS))]
    lost = [0] * len(rht.FINGERS)
    return pressures, temperatures, lost


def test_summarize_press_finds_touched_channels_and_lost_flags():
    pressures, temperatures, lost = _modules()
    pressures[0][0] = 5.0
    pressures[2][3] = 2.5
    temperatures[2][11] = 41.5
    lost[1] = 7
    summary = rht.summarize_press(
        pressures, temperatures, lost, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]
    )
    assert summary["module_count"] == 7
    assert summary["nonzero_channels"] == 2
    assert summary["pressure_max"] == 5.0
    assert summary["pressure_sum"] == 7.5
    assert summary["lost_count"] == 7
    assert summary["modules"][2]["temperature_max"] == 41.5
    assert summary["modules"][0]["nonzero"] == 1
    assert summary["motor_q"][0] == 0.1


def test_summarize_press_reports_empty_tactile_array():
    summary = rht.summarize_press([], [], [])
    assert summary["module_count"] == 0
    assert summary["nonzero_channels"] == 0
    text = rht.format_report("right", summary)
    assert "no press_sensor_state modules" in text


def test_mean_samples_averages_pressure_and_temperature():
    samples = [
        {
            "pressures": [[0.0] * 12],
            "temperatures": [[20.0] * 12],
            "lost": [0],
            "motor_q": [0.0, 0.0],
        },
        {
            "pressures": [[4.0] * 12],
            "temperatures": [[30.0] * 12],
            "lost": [1],
            "motor_q": [1.0, 2.0],
        },
    ]
    mean = rht.mean_samples(samples)
    assert mean["pressures"][0][0] == 2.0
    assert mean["temperatures"][0][0] == 25.0
    assert mean["lost"] == [1]
    assert mean["motor_q"] == [0.5, 1.0]


def test_report_is_json_serializable_and_names_the_hand():
    pressures, temperatures, lost = _modules()
    summary = rht.summarize_press(pressures, temperatures, lost)
    text = rht.format_report("right", summary)
    assert "hand right" in text
    assert "7 press module(s)" in text
    json.dumps({"hands": {"right": summary}})


def _watch_samples():
    samples = []
    for index, t in enumerate((0.0, 0.2, 0.4, 0.6, 0.8)):
        pressures = [[30000.0] * 12 for _ in range(2)]
        pressures[0][0] = 100000.0
        pressures[1][3] = 102000.0 - 500.0 * index  # falls by 2000 total
        samples.append(
            {
                "t": t,
                "pressures": pressures,
                "temperatures": [[30.0] * 12, [30.0] * 12],
                "lost": [5, 5],
                "motor_q": [0.0] * 7,
            }
        )
    return samples


def test_analyze_watch_finds_changed_channel_and_lost_delta():
    samples = _watch_samples()
    samples[-1]["lost"] = [7, 5]
    analysis = rht.analyze_watch(samples, change_threshold=100.0)
    assert analysis["sample_count"] == 5
    assert analysis["duration_s"] == 0.8
    assert analysis["changed_channels"] == 1
    top = analysis["top_changes"][0]
    assert (top["module"], top["channel"]) == (1, 3)
    assert top["baseline"] == 102000.0
    assert top["min"] == 100000.0
    assert top["delta"] == -2000.0
    assert top["peak_deviation"] == -2000.0
    assert analysis["lost_delta"] == [2, 0]
    text = rht.format_watch_report("right", analysis)
    assert "watch right" in text
    assert "module 1 ch 3" in text


def test_analyze_watch_ignores_steady_channels():
    samples = _watch_samples()
    analysis = rht.analyze_watch(samples, change_threshold=3000.0)
    assert analysis["changed_channels"] == 0
    text = rht.format_watch_report("left", analysis)
    assert "0 channel(s) changed" in text
