#!/usr/bin/env bash
# Run the G1 teleop app with the right environment already sourced.
#
#   ./scripts/run_g1_teleop.sh --dry-run
#   ./scripts/run_g1_teleop.sh --interface lo --domain-id 1 --viewer
#   ./scripts/run_g1_teleop.sh --interface eth0 --domain-id 0 --dof 23
#
# Everything is overridable from the outside:
#   ROS_DISTRO   (default: humble)
#   UNITREE_ROS2 (default: ~/unitree_ros2)
#   G1_SDK_PATH  (default: <workspace>/third_party/unitree/unitree_sdk2_python)

set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"
UNITREE_ROS2="${UNITREE_ROS2:-$HOME/unitree_ros2}"
G1_SDK_PATH="${G1_SDK_PATH:-$WORKSPACE/third_party/unitree/unitree_sdk2_python}"

die() { printf 'run_g1_teleop: %s\n' "$*" >&2; exit 1; }

# --- ROS 2 -----------------------------------------------------------------
ROS_SETUP="/opt/ros/$ROS_DISTRO/setup.bash"
[[ -f $ROS_SETUP ]] || die "ROS $ROS_DISTRO not found at $ROS_SETUP"

# The ROS setup scripts reference variables they never define, which is fatal
# under `set -u`; relax nounset just for the sourcing block.
set +u
# shellcheck disable=SC1090
source "$ROS_SETUP"

# --- unitree_ros2 (CycloneDDS + rmw_cyclonedds_cpp + unitree_hg msgs) ------
CYCLONE_SETUP="$UNITREE_ROS2/cyclonedds_ws/install/setup.bash"
if [[ -f $CYCLONE_SETUP ]]; then
    # shellcheck disable=SC1090
    source "$CYCLONE_SETUP"
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
else
    printf 'run_g1_teleop: warning: %s not found; DDS messages may be missing\n' \
        "$CYCLONE_SETUP" >&2
fi
set -u

# --- Python paths ----------------------------------------------------------
export PYTHONPATH="$WORKSPACE/src:$G1_SDK_PATH${PYTHONPATH:+:$PYTHONPATH}"

if ! python3 -c 'import numpy' >/dev/null 2>&1; then
    die "numpy is not importable by $(command -v python3)"
fi

printf 'run_g1_teleop: ROS_DISTRO=%s RMW_IMPLEMENTATION=%s\n' \
    "$ROS_DISTRO" "${RMW_IMPLEMENTATION:-<unset>}"

cd "$WORKSPACE"
exec python3 -m g1_teleop.app "$@"
