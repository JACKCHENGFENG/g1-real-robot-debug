"""Run the workspace's read-only preflight as a tool."""

from __future__ import annotations

import os
import subprocess
from pathlib import Path

from .base import Tool, ToolRisk, ToolSpec, object_schema


def build_preflight_tool(workspace: str | Path, *, timeout_s: float = 30.0) -> Tool:
    workspace_path = Path(workspace).expanduser().resolve()
    script = workspace_path / "scripts" / "ai_preflight.sh"

    def handler(_arguments, _context):
        if not script.is_file():
            raise FileNotFoundError(f"preflight script not found: {script}")
        completed = subprocess.run(
            [str(script)],
            cwd=str(workspace_path),
            env=os.environ.copy(),
            capture_output=True,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        return {
            "exit_code": completed.returncode,
            "stdout": completed.stdout,
            "stderr": completed.stderr,
            "read_only": True,
        }

    return Tool(
        spec=ToolSpec(
            name="run_preflight",
            description=(
                "Run ./scripts/ai_preflight.sh and return its exit code and output. "
                "It is read-only: it does not start stacks, publish /arm_sdk or "
                "command the hands. It needs the robot link and can take several seconds."
            ),
            input_schema=object_schema(),
            risk=ToolRisk.READ_ONLY,
        ),
        handler=handler,
    )
