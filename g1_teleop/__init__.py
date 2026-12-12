"""Keyframe teleoperation for the Unitree G1 humanoid.

Layout
------
``core``          pure logic: joint table, gains, poses, sequencing, safety
``transport``     DDS (and null/recording) link to the robot or MuJoCo
``app``           fixed-rate control loop and command-line entry point
``viewer_server`` zero-dependency HTTP monitor

Typical use::

    python3 -m g1_teleop.app --dry-run
    python3 -m g1_teleop.app --interface lo --domain-id 1 --viewer
"""

from __future__ import annotations

__version__ = "0.1.0"

from .core import (  # noqa: F401
    GAINS,
    JOINTS,
    JOINT_NAMES,
    LOWER_LIMITS,
    NUM_G1_MOTORS,
    UPPER_LIMITS,
    URDF_JOINT_NAMES,
    MotorCommand,
    Phase,
    PoseSequencer,
    SafetyLimiter,
    arms_raised_pose,
    clamp_to_limits,
    default_sequence,
    group_indices,
    interpolate,
    smoothstep,
    stand_pose,
)
from .transport import (  # noqa: F401
    LowStateSnapshot,
    NullTransport,
    RecordingTransport,
    TransportConfig,
    TransportError,
    UnitreeDdsTransport,
    make_transport,
)

__all__ = [
    "__version__",
    "GAINS",
    "JOINTS",
    "JOINT_NAMES",
    "URDF_JOINT_NAMES",
    "LOWER_LIMITS",
    "UPPER_LIMITS",
    "NUM_G1_MOTORS",
    "MotorCommand",
    "Phase",
    "PoseSequencer",
    "SafetyLimiter",
    "arms_raised_pose",
    "clamp_to_limits",
    "default_sequence",
    "group_indices",
    "interpolate",
    "smoothstep",
    "stand_pose",
    "LowStateSnapshot",
    "NullTransport",
    "RecordingTransport",
    "TransportConfig",
    "TransportError",
    "UnitreeDdsTransport",
    "make_transport",
]
