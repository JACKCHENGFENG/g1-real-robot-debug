"""Regression tests for the stack-start RMW default (I-67/I-71).

The robot's DDS endpoints and all successful grasp paths use CycloneDDS.
Calling ``run_g1_moveit.sh`` without an explicit RMW setting must not fall
back to ROS 2 Humble's Fast DDS default, while an explicit caller value must
still be honored.
"""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

WS = Path(__file__).resolve().parent.parent.parent
SCRIPT = WS / "scripts" / "run_g1_moveit.sh"


def _sourced_rmw(extra_env: dict[str, str] | None = None) -> str:
    """Source the script with ``status`` and return its RMW setting.

    ``status`` only inspects processes; it does not start the stack or talk to
    the robot.  Sourcing lets the test observe the environment the script
    exports on its normal invocation path.
    """
    env = os.environ.copy()
    env.pop("RMW_IMPLEMENTATION", None)
    if extra_env:
        env.update(extra_env)
    result = subprocess.run(
        [
            "bash",
            "-c",
            (
                "set +e; source scripts/run_g1_moveit.sh status "
                ">/dev/null 2>&1 || true; printf '%s' "
                '"${RMW_IMPLEMENTATION-}"'
            ),
        ],
        cwd=WS,
        env=env,
        text=True,
        capture_output=True,
        timeout=20,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    return result.stdout


def test_bare_script_defaults_to_cyclonedds():
    assert SCRIPT.is_file()
    assert _sourced_rmw() == "rmw_cyclonedds_cpp"


def test_explicit_rmw_setting_is_respected():
    assert _sourced_rmw({"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp"}) == (
        "rmw_fastrtps_cpp"
    )
