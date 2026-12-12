"""Pytest wiring: make the packages under ``src/`` importable.

Everything in this repository is run straight from the source tree, so the
tests import ``g1_teleop`` / ``g1_moveit`` as ordinary packages with ``src/``
on ``sys.path`` rather than from an installed colcon overlay.
"""

from __future__ import annotations

import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parent / "src")
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
