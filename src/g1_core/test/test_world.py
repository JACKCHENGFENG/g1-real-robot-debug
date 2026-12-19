"""Shared read-only world snapshot schema and provider protocol."""

from __future__ import annotations

from pathlib import Path

from g1_core.world import Observation, WorldProvider, WorldSnapshot

WORKSPACE = Path(__file__).resolve().parents[3]


def _observation(name, *, live=False, stale=False):
    return Observation(
        name=name, data={"x": 1}, source=f"test/{name}.json",
        timestamp="2026-12-18T00:00:00+00:00", age_s=1.0,
        live=live, stale=stale,
    )


def test_live_and_staleness_are_computed_from_observations():
    snapshot = WorldSnapshot(
        captured_at="2026-12-18T00:00:01+00:00",
        mode="fixture_snapshot",
        observations={
            "pose": _observation("pose"),
            "scene": _observation("scene", stale=True),
        },
    )
    assert snapshot.live is False
    assert snapshot.stale_observations == ["scene"]
    assert snapshot.summary()["observations"]["pose"]["live"] is False
    assert "data" not in snapshot.summary()["observations"]["pose"]
    assert snapshot.to_dict(include_data=False)["observations"]["scene"]["stale"] is True

    live = WorldSnapshot(
        captured_at="2026-12-18T00:00:01+00:00",
        mode="live",
        observations={"pose": _observation("pose", live=True)},
    )
    assert live.live is True


def test_provider_protocol_is_structural():
    class FakeProvider:
        def snapshot(self, *, now=None):
            return WorldSnapshot("now", "live", {})

    assert isinstance(FakeProvider(), WorldProvider)
    from g1_agent.world.state import WorldStore

    store = WorldStore(WORKSPACE, WORKSPACE / "tools" / "fixtures")
    assert isinstance(store, WorldProvider)
    snapshot = store.snapshot()
    assert snapshot.mode == "fixture_snapshot"
    assert all(not observation.live for observation in snapshot.observations.values())


def test_agent_state_reexports_the_shared_types():
    from g1_agent.world import state

    assert state.Observation is Observation
    assert state.WorldSnapshot is WorldSnapshot
