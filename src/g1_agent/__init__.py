"""g1_agent -- the robot-agent layer for the Unitree G1 workspace.

The existing ``g1_*`` packages remain the hardware, perception, planning and
execution layer. This package adds the piece above them: typed capabilities,
a safety gate, timestamped world snapshots, an audit log and a model-driven
runtime.

This version is read-only. No capability that writes ``/arm_sdk``, the hands
or the MoveIt stack is registered, and the safety gate refuses motion tools
unless a future configuration explicitly enables them.
"""

__version__ = "0.1.0"
