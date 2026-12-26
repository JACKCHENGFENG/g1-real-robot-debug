#!/usr/bin/env bash
# Start/stop the MoveIt stack with a hard single-instance guard.
#
#   ./scripts/run_g1_moveit.sh start interface:=enp7s0f1 domain_id:=0 rviz:=false
#   ./scripts/run_g1_moveit.sh status
#   ./scripts/run_g1_moveit.sh stop
#
# Why this exists (2026-12-14): restarting the stack by hand left the previous
# `ros2 launch` alive twice. Two `g1_moveit.trajectory` nodes then published
# /arm_sdk at 500 Hz with different targets and the arm thrashed. Nothing that
# writes /arm_sdk may ever run twice, so:
#
#   * `start` refuses while *any* arm-commanding node (or launch) is alive;
#   * the stack runs in its own session, so `stop` can kill the whole group;
#   * `stop` re-checks afterwards and force-kills survivors, then verifies.

set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROS_DISTRO="${ROS_DISTRO:-humble}"
INTERFACE="${INTERFACE:-enp7s0f1}"
DOMAIN_ID="${DOMAIN_ID:-0}"
LOG="${G1_MOVEIT_LOG:-/tmp/g1_moveit_stack.log}"

# The robot and every successful grasp path use CycloneDDS.  A bare
# invocation must not quietly fall back to ROS 2's default Fast DDS
# (I-67/I-71); an explicit caller value still wins.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"

# Every pattern that can write /arm_sdk or drive the hand.
ARM_PATTERNS=(
    'g1_moveit.launch.py'
    'g1_moveit.trajectory'
    'g1_moveit.hand_bridge'
    'g1_moveit.state_bridge'
    'moveit_ros_move_group'
)

die() { printf 'run_g1_moveit: %s\n' "$*" >&2; exit 1; }

# pids of any process matching one of the patterns, excluding this script
running_pids() {
    local pat pid seen=""
    for pat in "${ARM_PATTERNS[@]}"; do
        for pid in $(pgrep -f -- "$pat" 2>/dev/null || true); do
            [[ $pid == "$$" || $pid == "$PPID" ]] && continue
            # pgrep matches full command lines; skip shells that merely
            # mention the pattern (e.g. this script, an editor, a grep).
            local cmd
            cmd=$(tr '\0' ' ' <"/proc/$pid/cmdline" 2>/dev/null || true)
            case "$cmd" in
                *bash*"$pat"*|*"$0"*) continue ;;
            esac
            [[ " $seen " == *" $pid "* ]] || { seen+=" $pid"; echo "$pid"; }
        done
    done
}

cmd_status() {
    local pids
    pids=$(running_pids)
    if [[ -z $pids ]]; then
        echo "not running"
        return 0
    fi
    echo "running:"
    ps -o pid,pgid,etime,args -p $(echo "$pids" | tr '\n' ',' | sed 's/,$//') \
        | cut -c1-150
    echo
    echo "WARNING: /arm_sdk must have exactly one owner; run '$0 stop' first"
    return 1
}

cmd_stop() {
    local pids
    pids=$(running_pids)
    if [[ -z $pids ]]; then
        echo "stop: nothing to stop"
        return 0
    fi
    echo "stop: killing $(echo "$pids" | wc -l) process(es)"
    # Kill each process group once, then the stragglers individually.
    for pg in $(ps -o pgid= -p $(echo "$pids" | tr '\n' ',' | sed 's/,$//') | sort -u); do
        [[ $pg == "$$" || $pg == "$(ps -o pgid= -p $$ | tr -d ' ')" ]] && continue
        kill -TERM -- "-$pg" 2>/dev/null || true
    done
    sleep 3
    for pid in $(running_pids); do kill -9 "$pid" 2>/dev/null || true; done
    sleep 1
    if [[ -n $(running_pids) ]]; then
        echo "stop: STILL RUNNING after SIGKILL:" >&2
        running_pids >&2
        return 1
    fi
    echo "stop: clear (no node writes /arm_sdk any more)"
}

cmd_start() {
    [[ -f /opt/ros/$ROS_DISTRO/setup.bash ]] || die "ROS $ROS_DISTRO not found"
    local pids
    pids=$(running_pids)
    if [[ -n $pids ]]; then
        echo "refusing to start: the stack is already running:" >&2
        echo "$pids" | xargs -r ps -o pid,args -p | cut -c1-140 >&2
        die "run '$0 stop' first (/arm_sdk must have a single owner)"
    fi

    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/$ROS_DISTRO/setup.bash"
    # shellcheck disable=SC1090
    source "$WORKSPACE/install/setup.bash"
    set -u

    export ROS_DOMAIN_ID="$DOMAIN_ID"
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$INTERFACE\"/></Interfaces></General></Domain></CycloneDDS>"

    cd "$WORKSPACE"
    # setsid: the stack gets its own session/process group so `stop` can take
    # all of it down, including the nodes ros2 launch spawns.
    setsid nohup ros2 launch g1_moveit g1_moveit.launch.py \
        interface:="$INTERFACE" domain_id:="$DOMAIN_ID" "$@" \
        >"$LOG" 2>&1 &
    local pid=$!
    echo "start: launch pid $pid, log $LOG"
    sleep 12
    if ! kill -0 "$pid" 2>/dev/null; then
        tail -20 "$LOG" >&2
        die "the launch died during start-up (see $LOG)"
    fi
    if [[ $(running_pids | wc -l) -lt 3 ]]; then
        tail -20 "$LOG" >&2
        die "expected several nodes, found fewer (see $LOG)"
    fi
    echo "start: up (verify with '$0 status')"
}

case "${1:-status}" in
    start) shift; cmd_start "$@" ;;
    stop) cmd_stop ;;
    status) cmd_status ;;
    *) die "usage: $0 {start [args...]|stop|status}" ;;
esac
