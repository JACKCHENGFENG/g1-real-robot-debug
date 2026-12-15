#!/usr/bin/env bash
# Read-only status for an AI agent (or a human) starting a new session.
#
#   ./scripts/ai_preflight.sh
#
# Never publishes to /arm_sdk and never starts a MoveIt stack.  Exit 0 means no
# blocking preflight failures; exit 1 means read the BLOCKERS section.
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"

if [[ -f /sys/class/net/enp7s0f1/carrier ]]; then
    carrier=$(cat /sys/class/net/enp7s0f1/carrier 2>/dev/null || true)
    echo "enp7s0f1 carrier: ${carrier:-unknown}"
fi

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

python3 "$WORKSPACE/tools/ai_preflight.py" "$@"
