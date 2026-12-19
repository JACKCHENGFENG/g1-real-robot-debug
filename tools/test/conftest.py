"""Make ``src/`` and ``tools/`` importable for the tools test suite."""

from __future__ import annotations

import sys
from pathlib import Path

_WS = Path(__file__).resolve().parents[2]  # tools/test -> tools -> workspace
for _path in (_WS / "src", _WS / "tools", _WS):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
