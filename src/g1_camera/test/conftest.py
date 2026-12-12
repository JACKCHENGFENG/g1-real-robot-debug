"""Make the packages under ``src/`` importable when pytest runs from here."""

from __future__ import annotations

import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parents[2])  # test/ -> g1_camera/ -> src/
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
