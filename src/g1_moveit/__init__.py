"""MoveIt2 integration for the Unitree G1: DDS bridge, arm executor, CLI tools.

The modules here are meant to be run as ``python3 -m g1_moveit.<module>``:
they use package-relative imports so that ``src/`` on ``PYTHONPATH`` is all
that is needed -- no colcon build, no installed overlay.
"""

from __future__ import annotations

__all__ = [
    "arm_sdk_smoke_test", "execute_plan", "staged_executor", "state_bridge",
    "trajectory",
]
