# g1_moveit -- MoveIt2 for the Unitree G1

Two nodes that connect MoveIt2 to a G1 — real or simulated — without a
`ros2_control` hardware interface:

```
  unitree_hg/LowState (DDS rt/lowstate)
            |
            |  state_bridge.py
            v
  sensor_msgs/JointState  --->  robot_state_publisher ---> MoveIt2 / RViz2
                                       ^
                                       |  plans against the URDF
                                       v
  MoveIt2  --FollowJointTrajectory-->  trajectory.py  --LowCmd /arm_sdk-->  DDS
```

This is a **re-implementation**: the original sources were lost to a failed
copy from a dying USB drive. Interfaces and behaviour were reconstructed from
the official `unitree_ros2` examples (`example/src/src/g1/…`), whose
`arm_sdk` protocol the executor follows exactly.

## Files

| file | role |
|---|---|
| `state_bridge.py` | `LowState` → `/joint_states` (+ `/imu/data`) |
| `trajectory.py` | `FollowJointTrajectory` action **and** `JointTrajectory` topic → `/arm_sdk` |
| `g1.launch.py` | simulation: domain 1, interface `lo` |
| `g1_real.launch.py` | hardware: domain 0, interface `eth0`, tighter limits |
| `g1_moveit.launch.py` | the full stack: bridge **+** `move_group` **+** RViz planning view |
| `g1_moveit.rviz` | MotionPlanning display, planning group `upper_body` |
| `g1.rviz` | lightweight view (RobotModel + TF), no MoveIt |
| `controllers.yaml` | ros2_control variant (mock/Gazebo path) |
| `config/g1.srdf` | 4 planning groups, home states, collision pairs |
| `config/kinematics.yaml` | KDL IK for the two 7-DoF arms |
| `config/joint_limits.yaml` | limits copied from the URDF `<limit>` elements |
| `config/moveit_controllers.yaml` | what `move_group` calls to execute a plan |
| `config/ompl_planning.yaml` | RRTConnect and friends, per group |
| `test_*.py` | 111 tests; no robot and no DDS required |

## MoveIt2 configuration

`config/` is checked in, generated from the URDF and kept honest by
`test_config.py` — it asserts the SRDF's `upper_body` group is *exactly* the
17 joints `/arm_sdk` drives, that the action name in `moveit_controllers.yaml`
equals `trajectory.DEFAULT_ACTION_NAME`, and that `joint_limits.yaml`
matches the URDF.

Planning groups:

| group | joints | notes |
|---|---|---|
| `left_arm` | 7 | KDL IK available |
| `right_arm` | 7 | KDL IK available |
| `waist` | 3 | yaw / roll / pitch |
| `upper_body` | 17 | = `left_arm` + `right_arm` + `waist`, exactly the `/arm_sdk` set |

`upper_body` deliberately has **no** IK solver: 17-DoF KDL is slow and
redundant, and the useful problems are per-arm. Joint-space goals work fine for
the combined group, which is what the teleop demo uses.

```bash
ros2 launch g1_moveit g1_moveit.launch.py                    # bridge + move_group + rviz
ros2 launch g1_moveit g1_moveit.launch.py rviz:=false        # headless
ros2 launch g1_moveit g1_moveit.launch.py bridge:=false      # move_group only
```


## The `/arm_sdk` protocol (read this before debugging)

The G1 keeps its locomotion controller running; an external process may take
over **the upper body only**, and it has to ask. `motor_cmd[29].q` is a
**weight** channel:

* ramp `0 → 1` to take the arms (we do it over 1/`weight_rate` seconds);
* ramp `1 → 0` to give them back;
* publishing positions **without** ramping the weight does nothing — this is
  the single most common reason "the arms don't move".

A fresh handover is also checked against the built-in rest pose. While the
weight is below 1, a goal is refused before any frame is sent if any arm-sdk
joint differs from rest by more than `handover_rest_tolerance` (default
0.10 rad). Keep the same engaged stack for a return from a lifted pose; do not
stop it and start a new stack there. See `docs/incidents.md` I-23.

Gains follow the reference implementation: arms `kp=60, kd=1.5`, waist
`kp=240, kd=6`. Only arm/waist slots are ever written; every other slot stays
at `mode=0, kp=kd=0` so locomotion keeps full authority.

## Running

```bash
# terminal 1 -- the simulator (robot: "g1", domain_id 1, interface lo)
./third_party/unitree/unitree_mujoco/simulate/build/unitree_mujoco -r g1

# terminal 2 -- the bridge
ros2 launch g1_moveit g1.launch.py
```

Real robot:

```bash
ip link show eth0          # confirm the NIC first
ros2 launch g1_moveit g1_real.launch.py interface:=eth0 dof:=29
```

Send a trajectory by hand:

```bash
ros2 topic pub --once /g1_arm_trajectory trajectory_msgs/msg/JointTrajectory '
joint_names: [left_elbow_joint]
points:
  - positions: [0.0]
    time_from_start: {sec: 0, nanosec: 0}
  - positions: [0.6]
    time_from_start: {sec: 3, nanosec: 0}'
```

## Safety

* **Weight ramp** — the arms are never snatched; hand-over takes 2 s
  (simulation) or 4 s (real).
* **Slew limit** — `--max-velocity` (0.5 rad/s sim, 0.3 real) caps how fast the
  target can move, independent of the trajectory.
* **Joint limits** — every target is clipped to the URDF range;
  `test_config.py` asserts those constants still match the URDF.
* **Watchdog** — no new point within `trajectory_timeout` → hold the last pose.
* **Auto-release** — `auto_release_after` seconds without a goal ramps the
  weight back to zero, so a dead client cannot leave the arms held by a
  process that no longer exists.
* **Release on shutdown** — `SIGINT` ramps the weight down and publishes one
  final empty frame, exactly like the reference example.

## MoveIt2 setup

MoveIt2 2.5.10 is installed (`ros-humble-moveit`, 26 packages). The planning
stack — `move_group`, OMPL, KDL, the RViz MotionPlanning plugin — is complete.
**`moveit_py` (`ros-humble-moveit-py`) is not installed**, so the `MoveItPy`
Python API is unavailable; everything here uses the normal C++ `move_group`
plus services/actions, which does not need it.

The action name the executor serves is
`/g1_arm_controller/follow_joint_trajectory` — that string is the contract
between MoveIt2 and this package, and `test_config.py` enforces it.

## Two config traps worth remembering

Both were hit for real while bringing this up; both are now regression-tested.

1. **`request_adapters` must be a string, not a list.** A YAML list makes
   `move_group` die on startup with

   ```
   parameter 'ompl.request_adapters' has invalid type: expected [string] got [string_array]
   ```

   hence the folded `>-` block in `config/ompl_planning.yaml`.

2. **`FollowJointTrajectory.Feedback.desired/actual/error` are
   `JointTrajectoryPoint` messages, not float arrays.** Assigning a list trips
   an assertion inside the generated message class and aborts the goal.

## Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest src/g1_moveit -q
```

`test_config.py` is the interesting one: it cross-checks the SRDF, both MoveIt
YAML configs, the launch files, both RViz configs, the URDF and the two Python
modules against each other, so the model, the planner, the controller and the
bridge cannot drift apart.

## Verified end to end

Against a live `move_group` with this config:

| check | result |
|---|---|
| `move_group` starts, 4 groups loaded | ok |
| `/compute_ik` on `left_arm` | SUCCESS, solution == the stand pose fed in |
| `/plan_kinematic_path` (`RRTConnect`, elbow → 0.9 rad) | SUCCESS, 9 points, 0.75 s, reaches 0.891 |
| `FollowJointTrajectory` action round trip | SUCCESS, 590 `/arm_sdk` frames, weight 0.015 → 1.0, elbow 0.350 → 0.900 |


## Real robot (verified on hardware)

Bring-up order that was actually used, and why it is in this order:

```bash
# 0. environment: the wired NIC is NOT the one unitree_ros2's setup.sh assumes
source /opt/ros/humble/setup.bash
source ~/unitree_ros2/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
  <NetworkInterface name="enp7s0f1" priority="default" multicast="default" />
</Interfaces></General></Domain></CycloneDDS>'

# 1. read-only: is the robot there, and what is it doing?
ros2 topic hz /lowstate        # ~1050 Hz, type unitree_hg/msg/LowState

# 2. weight-only hand-over, no motion (the smoke test below)
ros2 run g1_moveit arm_sdk_smoke_test --interface enp7s0f1 --yes

# 3. planning, still without executing
ros2 launch g1_moveit g1_moveit.launch.py
```

### Two things that will bite you on hardware

**`/lowcmd` belongs to the locomotion controller.** On a standing G1 it is
already being published at ~1000 Hz by a bare DDS process (the loco
controller):

```
/lowcmd   Publisher count: 1
          Node name: _CREATED_BY_BARE_DDS_APP_
```

`g1_teleop` writes **all 29 motors including the legs** to `/lowcmd`, so it must
never run against a live robot in walking mode — two publishers would fight for
the legs and the robot would fall. It now refuses to start on a non-loopback
interface unless `--allow-real-robot` is passed. On hardware the arms go through
`/arm_sdk`; the legs stay with the loco controller.

**The simulation stand pose is not the robot's pose.** The `STAND_Q` copied from
the MuJoCo scripts puts the elbows at 0.35 rad; a real G1 standing in walking
mode sits at **0.98 rad**. That is a 0.63 rad (36 degrees) difference — enough
to be a real, unwanted arm motion. Do not reuse the sim keyframes on hardware
without re-recording them from `/lowstate`.

### Smoke test results (real G1, 29 DoF)

`arm_sdk_smoke_test.py` holds the measured pose and only ramps the weight
0 -> 1 -> 0 over 3 s each way, 2 s at full weight:

| metric | value |
|---|---|
| frames published | 1525 |
| max deviation from the hold pose | **~30 mrad (1.7°)** |
| `mode_machine` before / after | 5 / 5 |
| loco controller on `/lowcmd` after | still 987 Hz |
| `/arm_sdk` after release | silent |

So the hand-over channel itself is sound: the arms neither jump nor sag when
they change owner. Position commands are the *next* thing to validate, not
this one.

### Position control results (real G1, 29 DoF)

Weight ramp first, then a single-joint move — one joint at a time, nothing
coordinated until the basics hold:

```bash
ros2 run g1_moveit arm_sdk_smoke_test --interface enp7s0f1 --yes
ros2 run g1_moveit arm_sdk_smoke_test --interface enp7s0f1 \
        --delta left_elbow_joint=0.10 --yes
```

| stage | result |
|---|---|
| weight 0 -> 1 -> 0 only | 1525 frames, max deviation **~30 mrad (1.7 deg)** |
| left elbow 0.988 -> 1.088 -> 0.988 rad | 2737 frames, tracking lag a steady **~27 mrad**, returned to within **9 mrad** of start |
| `mode_machine`, loco on `/lowcmd` after | 5, still ~997 Hz |
| `/arm_sdk` after release | silent |

The constant ~27 mrad lag is the normal steady-state error of position PD under
gravity, not a fault: it does not grow as the joint moves.

### Planning against the live robot (no execution)

With `state_bridge.py` republishing the real `/lowstate` and `move_group`
loaded from `config/`:

| check | result |
|---|---|
| `/joint_states` from hardware | 29 joints, `left_elbow_joint = +0.9876` |
| FK of the live pose | `left_wrist_yaw_link` at (0.004, 0.221, -0.062) |
| `/compute_ik` on the live pose | SUCCESS |
| `/plan_kinematic_path`, elbow +0.10 rad | SUCCESS, 14 points, 7 joints, 0.9876 -> 1.0862 |

Nothing was executed: `/arm_sdk` was never written in that run.

### The remaining step

Executing a MoveIt2 *plan* (rather than the hand-written single-joint ramp) is
the one thing not yet tried on hardware. When it is, start with
`max_velocity_scaling_factor = 0.1` and the `left_arm` group only, and keep the
`--max-tracking-error` abort of the smoke test in mind as the pattern to copy.

## Executing a MoveIt2 plan on hardware (verified)

`execute_plan.py` is the tool that closes the loop. It plans with `move_group`,
**validates the plan in software**, and only then hands it to the
`FollowJointTrajectory` action that writes `/arm_sdk`.

```bash
# plan + validate, transmit nothing
ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10

# out and back, staying inside the safe envelope
ros2 run g1_moveit execute_plan --delta left_elbow_joint=0.10 \
        --velocity-scale 0.1 --yes
```

### Checks that must pass before anything is sent

| check | why |
|---|---|
| joints ⊆ `/arm_sdk` set | a plan must never try to move a leg |
| every waypoint inside URDF limits | |
| timestamps strictly increasing | |
| first waypoint ≈ measured pose (50 mrad) | a plan starting elsewhere means `move_group`'s state is stale — that is how you get a jump |
| peak implied velocity ≤ 0.6 rad/s | |
| duration ≤ 20 s | |

A rejected plan prints the reason and transmits nothing.

### Two real bugs this exercise exposed

**1. A one-joint goal lets the other joints go anywhere.** Constraining only
`left_elbow_joint` produced a plan where `left_wrist_roll_joint` swung **0.97
rad (56°)** while the elbow moved the requested 0.09 rad — the validator caught
it before transmission. `execute_plan.py` now pins *every* joint of the group at
its measured value, with only the intended joint moving.

**2. Returning to HOLDING ignored the next goal.** After the first trajectory
finished, the commander sat in `HOLDING`; a second `submit()` retimed the clock
but never left `HOLDING`, so the arm did not move — and the action still
reported `SUCCESS` once the settle timeout expired. Fixed by transitioning
`HOLDING -> RUNNING` on submit, and by making an unreached target return
`GOAL_TOLERANCE_VIOLATED` instead of success.

Both now have regression tests.

### Results (real G1)

| run | points | duration | peak velocity | result |
|---|---|---|---|---|
| reset elbow -0.10 rad | 13 | 1.13 s | 0.150 rad/s | SUCCESS |
| outbound +0.10 rad | 12 | 1.04 s | 0.150 rad/s | SUCCESS |
| return -0.10 rad | 12 | 1.10 s | 0.150 rad/s | SUCCESS |

Start deviation 0.0–0.7 mrad on every leg; no settle warnings; `mode_machine`
stayed 5; the locomotion controller kept `/lowcmd` throughout; `/arm_sdk` went
silent after the release ramp.

### One thing to keep in mind

The real arm pose drifts between runs (the robot's own arm controller keeps
adjusting: the right elbow moved from 0.991 to 1.044 rad across this session
without ever being commanded). Every script here re-reads `/lowstate` at start
rather than trusting `config/real_pose.yaml`; keep it that way.

## Interactive use from RViz

RViz's **Execute** button does not go through `execute_plan.py`, so the
pre-flight validation lives in `trajectory.py` instead and therefore applies
to *every* path that reaches the robot, whatever produced it.

Guards active on every incoming trajectory (all parameterised):

| parameter | default | rejects |
|---|---|---|
| `start_tolerance` | 0.10 rad | a path whose first point is not where the robot actually is |
| `max_excursion` | 0.6 rad | any joint travelling further than this from its current pose |
| `max_plan_velocity` | 0.6 rad/s | a path that implies more than this between waypoints |
| `settle_tolerance` | 0.05 rad | reported as `GOAL_TOLERANCE_VIOLATED`, not success |

Plus the executor's own limits: `max_velocity` (slew, default 0.5, use 0.15 on
hardware) and `weight_rate` (hand-over, use 0.3).

Verified on the real robot: publishing a `left_elbow_joint 0.98 -> 2.00 rad`
trajectory produced

```
REJECTED trajectory: left_elbow_joint would travel 0.997 rad from its current
pose (limit 0.600)
```

and nothing moved.

### A launch-file trap worth knowing

`IncludeLaunchDescription` writes its `launch_arguments` into the **shared**
`LaunchContext`. Passing `rviz:=false` to the included `g1.launch.py` therefore
overwrote the parent's `rviz` value, and the RViz node in `g1_moveit.launch.py`
was silently skipped even though `rviz:=true` had been requested — no error, no
log line, just no window. Fixed by wrapping the include in
`GroupAction(scoped=True)` and evaluating the RViz condition in Python from the
resolved argument rather than through `LaunchConfiguration`.

### Why free dragging in RViz mostly gets rejected

A 7-DoF arm is redundant: infinitely many joint configurations reach the same
end-effector pose, and OMPL is free to pick any of them. Measured on the real
robot, dragging the interactive marker a few centimetres produced:

| drag | plan | what the guard saw |
|---|---|---|
| hand +3 cm in x | 78 points, 7.6 s | `left_shoulder_yaw_joint` travels **1.084 rad** |
| hand +6 cm in x | 193 points, 19.1 s | `left_wrist_yaw_joint` travels **1.599 rad** |
| hand +8 cm in y | planner failed (99999) | — |

A 3 cm drag asking the shoulder to rotate 62 degrees is not a motion anyone
should accept, so `max_excursion = 0.6` rejects it. That is the guard working,
not the guard being wrong.

### Use joint-space goal states instead

`config/g1.srdf` ships small, predictable test poses — select one from
**Goal State** in the RViz Planning tab instead of dragging:

| state | group | motion |
|---|---|---|
| `test_left_elbow_up` | `left_arm` | left elbow +0.15 rad (8.6 deg) |
| `test_left_elbow_down` | `left_arm` | left elbow -0.15 rad |
| `test_right_elbow_up` | `right_arm` | right elbow +0.15 rad |
| `test_right_elbow_down` | `right_arm` | right elbow -0.15 rad |
| `test_both_elbows_up` | `upper_body` | both elbows +0.15 rad |

Because they are full joint configurations, MoveIt constrains every joint of the
group and the planner cannot wander. Verified against the live robot:

| state | result |
|---|---|
| `test_left_elbow_up` | 14 points, 1.25 s, excursion **0.128 rad**, 0.150 rad/s — accepted |
| `test_left_elbow_down` | 17 points, 1.53 s, excursion **0.170 rad**, 0.150 rad/s — accepted |

If you do want wider free-form dragging, relaunch with a larger cap, e.g.
`max_excursion:=1.2`, and accept that redundant joints may swing that far.
