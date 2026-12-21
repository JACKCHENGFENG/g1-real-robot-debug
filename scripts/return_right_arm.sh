#!/usr/bin/env bash
# Return the right arm to the normal handover rest pose while keeping the
# already-running arm_sdk stack engaged.
#
#   ./scripts/return_right_arm.sh
#   ./scripts/return_right_arm.sh --require-live-scene
#   ./scripts/return_right_arm.sh --release-hand
#
# This is intentionally usable after a safety stop: it refreshes the measured
# pose, builds a retrace path from the prepared forward plan (reverse of the
# approach and, if the arm is below q_pre, the descent first), validates it in
# MoveIt, executes it through run_staged_plan, and finally closes the right
# hand.  It does not stop the stack, release the arm, or switch
# g1_arm_example.
#
# --release-hand (I-56, 2026-12-21): before planning, open the right hand via
# the hand bridge's /g1_hand/right/grip service.  A closed hand at the grasp
# pose that still overlaps the static bottle in the planning scene makes the
# MoveIt current-state check fail ("right_hand_*_link x bottle"), so retrace
# cannot even be planned after a close (including a slipped/failed grip).
# Opening first releases any held object at the grasp pose; retrace then runs
# the reverse descent with the open hand, closes at q_pre and retraces the
# approach with the closed hand.  The object is released, not carried.
#
# Retrace mode (2026-12-19): the old direct q_pre -> rest OMPL path dropped
# the arm straight down and pushed the table during the failed 14:57 run.
# tools/plan_return.py now reverses the prepared approach/descent path by
# default when given --retrace-plan, which this script always passes.  Use
# --retrace-plan PATH to point at a different prepared plan, or
# --retrace-time-scale 1.5 to slow the reverse replay down.  A direct OMPL
# return is still available for manual diagnostics by running plan_return.py
# without --retrace-plan, but the failure-recovery path must use retrace.
#
# If the live scene service is unreachable or returns HTTP 400 because the
# arm occludes the head D435i (incident I-28), plan_return.py falls back to
# the cached prepared scene when it is not stale (1800 s default).  That plan
# carries the cached measured_at, so the run_staged_plan scene gate is given
# the same fallback window instead of the 180 s live-measurement window; the
# table guard, geometry check, start-state check and MotionGuard stay
# enforced.  Extra arguments are passed to tools/plan_return.py (for example
# --require-live-scene or --fallback-scene-max-age-s); --help, --out and
# --scene-out are handled/rejected here so this script cannot execute a plan
# that was written somewhere else.
set -euo pipefail

WORKSPACE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WORKSPACE"

PASSTHRU=()
RELEASE_HAND=0
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            python3 tools/plan_return.py --help
            echo
            echo "return_right_arm.sh options:"
            echo "  --release-hand   open the right hand (release any held object) before retrace"
            exit 0
            ;;
        --release-hand)
            RELEASE_HAND=1
            ;;
        --out|--out=*|--scene-out|--scene-out=*)
            echo "return_right_arm.sh: --out/--scene-out are not supported here;" \
                "this script always runs tools/fixtures/right_return_auto.json" \
                "and tools/fixtures/right_return_scene.json" >&2
            exit 2
            ;;
        *)
            PASSTHRU+=("$arg")
            ;;
    esac
done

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
export G1_WS="$WORKSPACE"

PLAN_PATH="tools/fixtures/right_return_auto.json"
SCENE_PATH="tools/fixtures/right_return_scene.json"
RETRACE_PLAN_PATH="tools/fixtures/moveit_plan_staged.json"

if [[ "$RELEASE_HAND" == "1" ]]; then
    echo "release-hand: opening the right hand to release any held object before retrace ..."
    RELEASE_OUT="$(ros2 service call /g1_hand/right/grip std_srvs/srv/SetBool "{data: false}" 2>&1)" || {
        echo "release-hand: /g1_hand/right/grip service call failed; refusing to plan a return with a closed hand" >&2
        echo "$RELEASE_OUT" >&2
        exit 1
    }
    echo "$RELEASE_OUT"
    if ! grep -q "success=True" <<<"$RELEASE_OUT"; then
        echo "release-hand: right hand did not open cleanly; refusing to plan a return with a closed hand" >&2
        exit 1
    fi
fi

python3 tools/save_pose.py >/dev/null
python3 tools/save_hand_state.py >/dev/null
# The default --retrace-plan comes before "$@" so an explicit caller override
# still wins (argparse keeps the last occurrence).
python3 tools/plan_return.py --retrace-plan "$RETRACE_PLAN_PATH" \
    ${PASSTHRU[@]+"${PASSTHRU[@]}"}

# Mirror plan_return.py's cached-fallback max age only when the plan actually
# used the cached scene.  A live-scene plan keeps run_staged_plan's normal
# 180 s scene window.  The scene gate still validates the plan against the
# scene artifact, the 20 mm table guard and the recorded measurement time.
SCENE_GATE_ARGS=()
FALLBACK_MAX_AGE="$(python3 - "$PLAN_PATH" <<'PY'
import json
import sys

try:
    with open(sys.argv[1], encoding="utf-8") as handle:
        plan = json.load(handle)
except Exception:
    sys.exit(0)
fallback = plan.get("fallback_scene")
if plan.get("scene_source") != "cached_fallback" or not isinstance(fallback, dict):
    sys.exit(0)
try:
    max_age = float(fallback["max_age_s"])
except (KeyError, TypeError, ValueError):
    sys.exit(0)
if max_age > 0:
    print(f"{max_age:g}")
PY
)"
if [[ -n "$FALLBACK_MAX_AGE" ]]; then
    SCENE_GATE_ARGS=(--scene-max-age-s "$FALLBACK_MAX_AGE")
fi

ros2 run g1_moveit run_staged_plan \
    --all --yes --skip-live-scene-recovery \
    --plan "$PLAN_PATH" \
    --scene "$SCENE_PATH" \
    ${SCENE_GATE_ARGS[@]+"${SCENE_GATE_ARGS[@]}"}

# The arm return plan also closes the right hand.  Verify the measured hand
# actually reached the closed-rest shape; a "grasped"/stall message means an
# object or jam is still in the fingers and must be reported rather than
# silently treated as a completed return.  A motor fault (e.g. thumb_2
# mode=0/motorstate=512) is exit 3.  Do NOT exit before refreshing the
# fixtures: the arm itself may already be at rest while the hand is not home,
# and stale current_pose/current_hands fixtures would then block the next
# preflight/prepare (I-57).
HAND_RC=0
python3 tools/home_hands.py --side right || HAND_RC=$?

# Refresh the measured pose/hand fixtures after the return.  The script saves
# them at the start, so without this the fixtures would keep describing the
# pre-return non-rest pose (I-38).  These are read-only observations; failure
# to refresh them must not turn a successful arm return into a failed return.
python3 tools/save_pose.py >/dev/null || \
    echo "WARNING: could not refresh tools/fixtures/current_pose.json" >&2
python3 tools/save_hand_state.py >/dev/null || \
    echo "WARNING: could not refresh tools/fixtures/current_hands.json" >&2

if [[ "$HAND_RC" != "0" ]]; then
    echo "return_right_arm.sh: the right-arm return plan ran, but the right hand" \
        "was not verified home (home_hands exit $HAND_RC).  The arm may already" \
        "be at rest; inspect the right hand before any next grasp" \
        "(python3 tools/home_hands.py --side right --check-only)." >&2
    exit "$HAND_RC"
fi
