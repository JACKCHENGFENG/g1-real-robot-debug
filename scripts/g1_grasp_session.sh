#!/usr/bin/env bash
# Fast grasp session wrapper: source the robot ROS environment, then call the
# Python session controller.  The controller runs the short-lived offline
# planner on domain 77 itself; this wrapper is the robot-domain 0 environment.
#
#   ./scripts/g1_grasp_session.sh prepare
#   ./scripts/g1_grasp_session.sh execute --yes
#   ./scripts/g1_grasp_session.sh cleanup
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"

if [[ -f /sys/class/net/enp7s0f1/carrier ]]; then
    carrier=$(cat /sys/class/net/enp7s0f1/carrier 2>/dev/null || true)
    echo "enp7s0f1 carrier: ${carrier:-unknown}" >&2
fi

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
fi
# shellcheck disable=SC1091
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enp7s0f1"/></Interfaces></General></Domain></CycloneDDS>'
export G1_WS="$WORKSPACE"

exec python3 "$WORKSPACE/tools/grasp_session.py" "$@"
