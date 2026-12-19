"""Joint ordering for the fixture-vs-plan comparison.

``tools/fixtures/current_pose.json`` stores only the 29 body angles, in the
same order as ``tools/save_pose.py:ORDER``.  Keep this constant in sync with
that file; ``test_joints.py`` checks the two are identical.
"""

from __future__ import annotations

from g1_core.robot_model import URDF_JOINT_NAMES as BODY_JOINT_NAMES
