"""ROS action-message helpers kept out of the execution state machines.

These functions adapt between plain point dictionaries and the ROS 2
``FollowJointTrajectory`` message shapes.  Importing this module needs no ROS
installation: the message classes are imported lazily inside
``to_trajectory``.  Keeping the helpers here lets the static runner, the live
runner and tests use one implementation without importing either runner.
"""

from __future__ import annotations

from typing import Dict, Iterable, List, Sequence


def to_trajectory(points, joint_names):
    """Build a JointTrajectory from ``[{'t': seconds, 'q': [...]}, ...]``."""
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    msg = JointTrajectory()
    msg.joint_names = list(joint_names)
    for item in points:
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in item["q"]]
        t = float(item["t"])
        point.time_from_start.sec = int(t)
        point.time_from_start.nanosec = int(round((t - int(t)) * 1e9))
        msg.points.append(point)
    return msg


def point_positions(value) -> List[float]:
    """Return positions from a JointTrajectoryPoint or a bare sequence."""
    positions = getattr(value, "positions", None)
    if positions is not None:
        return [float(v) for v in positions]
    if isinstance(value, (list, tuple)):
        return [float(v) for v in value]
    return []


def feedback_errors(feedback, names: Sequence[str]) -> Dict[str, float]:
    """Extract joint errors from a FollowJointTrajectory feedback message.

    In ROS 2 ``control_msgs/FollowJointTrajectory`` the ``desired``, ``actual``
    and ``error`` fields are ``JointTrajectoryPoint`` messages (positions live
    under ``.positions``), not bare float arrays.  Some synthetic callers pass
    a plain list, so both forms are accepted.  Anything else is a hard error:
    the caller converts it into an immediate safety fault (docs/incidents.md
    I-15).
    """
    fb_names = list(getattr(feedback, "joint_names", []) or [])
    errors = point_positions(getattr(feedback, "error", None))
    if not fb_names or len(fb_names) != len(errors):
        desired = point_positions(getattr(feedback, "desired", None))
        actual = point_positions(getattr(feedback, "actual", None))
        if desired and len(desired) == len(actual):
            errors = [d - a for d, a in zip(desired, actual)]
            fb_names = list(names) if len(names) == len(errors) else []
    if not fb_names or len(fb_names) != len(errors):
        raise ValueError("action feedback lacks usable joint errors")
    return {str(name): float(value) for name, value in zip(fb_names, errors)}
