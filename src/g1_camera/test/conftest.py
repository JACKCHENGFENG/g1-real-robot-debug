"""Make the packages under ``src/`` importable, and pin DDS to loopback.

Two things have to happen before *any* test module is imported:

1. ``src/`` on ``sys.path`` so ``import g1_camera`` works;
2. a loopback ``CYCLONEDDS_URI``.

(2) is not cosmetic. CycloneDDS reads that variable when the rmw library is
loaded, i.e. on the first ``import rclpy`` -- which happens at test-module
import time. A fixture is therefore too late: setting the variable there is
silently ignored and ``Node()`` construction fails with

    rmw_create_node: failed to create domain
    rcl node's rmw handle is invalid

whenever the shell is configured for a NIC that is not currently up (the usual
state when the robot is connected over Wi-Fi instead of the wired port).
Pinning loopback also keeps the tests off the robot's domain.

Set ``G1_TEST_KEEP_DDS_ENV=1`` to opt out and use the ambient DDS settings.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parents[2])  # test/ -> g1_camera/ -> src/
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

if not os.environ.get("G1_TEST_KEEP_DDS_ENV"):
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain><General><Interfaces>'
        '<NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
    )
    # Keep the domain id low: CycloneDDS derives its ports from
    # 7400 + 250 * domain_id, so anything above ~230 overflows the 16-bit port
    # space and domain creation fails with a very unhelpful "error Error".
    os.environ.setdefault("ROS_DOMAIN_ID", "42")
