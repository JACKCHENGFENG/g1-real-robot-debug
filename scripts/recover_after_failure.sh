#!/usr/bin/env bash
# Failure recovery helper: return the right arm to handover rest while the
# already-engaged arm stack is still running, or stop the stack if an arm is
# unhealthy/not following.  Never sends commands to a disabled/overheated arm.
#
#   ./scripts/recover_after_failure.sh          # act
#   ./scripts/recover_after_failure.sh --dry-run
#
# `g1_grasp_session.sh execute` calls tools/failure_recovery.py automatically
# after a failed live run; this wrapper is for manual/operator use.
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

exec python3 "$WORKSPACE/tools/failure_recovery.py" "$@"
