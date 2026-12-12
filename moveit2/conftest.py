"""Make the modules in this directory importable from the tests.

``moveit2`` is a plain directory of scripts rather than an installed ROS 2
package, so tests import ``g1_state_bridge`` / ``g1_trajectory`` directly.
"""

from __future__ import annotations

import sys
from pathlib import Path

_HERE = str(Path(__file__).resolve().parent)
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
