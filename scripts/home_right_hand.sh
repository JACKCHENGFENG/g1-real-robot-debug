#!/usr/bin/env bash
# Close the right Dex3 hand to its measured closed-rest shape; no arm motion.
# The arm stack must already be running.
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"

set +u
source /opt/ros/humble/setup.bash
if [[ -f "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" ]]; then
    source "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash"
fi
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="enp7s0f1"/></Interfaces></General></Domain></CycloneDDS>'

exec python3 tools/home_hands.py --side right "$@"
