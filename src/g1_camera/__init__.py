"""ROS 2 bridge from Unitree ``teleimager`` (ZMQ) to ``sensor_msgs/Image``.

Entry point: ``python3 -m g1_camera.node`` (or ``ros2 run g1_camera camera``
after a colcon build). The heavy lifting is split into

* :mod:`g1_camera.frames` -- pure numpy geometry/image maths, no ROS
* :mod:`g1_camera.source` -- ZMQ configuration handshake and JPEG subscription
* :mod:`g1_camera.node`   -- the ``rclpy`` node that publishes images and TF
"""

from __future__ import annotations

__all__ = ["frames", "source"]
