"""Make ``src/`` importable and pin DDS to loopback before any rclpy import.

Same rationale as ``g1_camera/test/conftest.py``: CycloneDDS reads
``CYCLONEDDS_URI`` when the rmw library is loaded, so setting it in a fixture
is too late. Pinning loopback keeps tests off the robot's domain.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parents[2])  # test/ -> g1_lidar/ -> src/
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)

if not os.environ.get("G1_TEST_KEEP_DDS_ENV"):
    os.environ["CYCLONEDDS_URI"] = (
        '<CycloneDDS><Domain><General><Interfaces>'
        '<NetworkInterface name="lo"/></Interfaces></General></Domain></CycloneDDS>'
    )
    os.environ.setdefault("ROS_DOMAIN_ID", "42")
