"""Make the packages under ``src/`` importable when pytest runs from here.

The root ``conftest.py`` already does this; keeping a copy at package level
means ``cd src/g1_teleop && pytest test`` works on its own too.
"""

from __future__ import annotations

import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parents[2])  # test/ -> g1_teleop/ -> src/
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
