#!/usr/bin/env bash
# Read-only arm health check: /lowstate mode, temperature, motorstate and
# distance from handover rest.  Sends no arm or hand command.
#
#   ./scripts/arm_health.sh
#   ./scripts/arm_health.sh --json
#
# Exit codes: 0 healthy, 1 unhealthy (mode/temperature/motorstate), 2 no data.
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"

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

exec python3 "$WORKSPACE/tools/arm_health.py" "$@"
