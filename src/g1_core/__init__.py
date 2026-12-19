"""Pure domain model shared by the G1 runtime packages.

This package has no ROS, DDS, camera or robot dependencies.  It is the single
home for facts that must agree everywhere: the G1 motor/URDF ordering, the
default safety envelope, and the artifact/run-record formats.

The robot packages (``g1_moveit``, ``g1_teleop``, ``g1_agent``) import these
definitions instead of keeping private copies.  Keeping the module importable
without ROS is what makes the safety logic unit-testable on the control PC.
"""

__version__ = "0.1.0"
