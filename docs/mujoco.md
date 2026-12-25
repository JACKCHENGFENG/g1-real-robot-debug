# MuJoCo rehearsal

> **2026-12-24 update (I-64/I-65/I-66):** current grasping uses the measured
> bottle scene (`tools/fixtures/bottle_scene.json`) with
> `tools/mujoco_play_staged.py --long-table [--close-thumb-delay 1.0]` for the
> staged plan and `tools/mujoco_view_staged.py --plan <plan> --close-thumb-delay 1.0
> --long-table` for interactive viewing. Both now replay the plan's embedded
> `scene` and 43-joint `start_state`, so archived plans reproduce their own
> setup. The blue-box `mujoco_grasp.py` / `failed_grasp_plan.json` sections below
> are historical (I-5/I-9); they are not the current bottle task. The staged-close
> replay takes `--close-thumb-delay` so `prepare --sim-verify` rehearses the same
> close order as `execute --close-thumb-delay 1.0`.

A simulator that disagrees with the planner is worse than no simulator. So this
setup does not have its own robot model: `tools/urdf2mjcf.py` translates *the
same* `g1_29dof_with_hand_rev_1_0.urdf` that `g1_moveit` gives to
`robot_state_publisher` and `move_group`, and injects the same two grasp frames
through `g1_moveit.model.add_grasp_links`.

That translation is verified, not assumed: forward kinematics for **all 55
links** — including the 14 finger joints, both grasp frames and the head camera
— agrees with an independent URDF FK implementation to `0.0000 mm` and
`0.0000 deg`.

```bash
# model + scene, kinematic clearance at the final planned pose
python3 tools/mujoco_grasp.py probe

# replay the failed MoveIt trajectory, close the hand, try to lift
python3 tools/mujoco_grasp.py run --finger-level 0.55

# the same, rendered
MUJOCO_GL=glfw python3 tools/mujoco_grasp.py run --finger-level 0.55 \
    --render /tmp/g1_mujoco/frames
```

The two inputs default to files in the repo, not in `/tmp`:

| file | what it is |
|---|---|
| `tools/fixtures/g1_start_pose.json` | the 29-joint measured start pose (verified: FK reproduces the recorded grasp-frame position to 0.1 mm) |
| `tools/fixtures/failed_grasp_plan.json` | 150 waypoints, 14.9 s, right arm only — the failed plan |

**Provenance, stated plainly.** The original 150 waypoints lived in
`/tmp/grasp/grasp_plan.json` and `/tmp` was wiped afterwards. What the fixture
holds is the **exact two endpoints** (start pose and the commanded grasp pose)
joined by a straight joint-space interpolation. That is not byte-identical to
the OMPL path, but it is the same shape of motion and it reproduces the failure
below within a few millimetres — and the endpoints are the numbers that matter,
because they are what the robot was actually commanded to.

![recorded plan: wrist jammed on the table edge, object untouched](img/mujoco-recorded-plan.png)

| recorded plan | corrected approach |
|---|---|
| wrist jammed under the table edge, 9 cm short, object untouched (F1) | hand sitting on top of the box, fingers with nothing to close around (F4) |
| ![](img/mujoco-recorded-plan.png) | ![](img/mujoco-fingers-on-box.png) |

## What the model contains

| | |
|---|---|
| bodies / joints / actuators | 55 / 54 / 43 (29 body + 14 hand hinges) |
| total mass | 34.4 kg (G1 is ~35 kg) |
| gains | arms `kp=60, kv=1.5`, waist `240/6`, legs `300/10`, Dex3 fingers `1.5/0.1` — copied from `trajectory.GAIN_TABLE` and `hand_bridge` |
| base | pelvis welded to the world; the task does not need balance |
| scene | table slab and blue object at the **measured** coordinates (below) |

Measured scene, pelvis frame (x forward, y left, z up), from the depth camera
after the table was pushed closer:

| | value |
|---|---|
| table top | `z = -0.0316`, spans `x 0.256 … 0.449`, `y ±0.25` |
| object | `x 0.2952 … 0.3456` (5.0 cm), `y -0.0478 … 0.0350` (8.3 cm), top `z = 0.0149` |
| grasp frame target | `(0.307, -0.011, 0.0066)` — 8 mm below the object's top |

## Collision grouping

MuJoCo only auto-excludes *directly jointed* bodies, so torso-vs-shoulder would
collide — the same false-contact class that made OMPL refuse to plan and that
`g1.srdf` patches. Geoms are grouped by bitmask instead:

```
body (contype 2, conaffinity 1)  hand (4, 5)  env (1, 1)
body x env ✓   body x body ✗   body x hand ✗   hand x env ✓   hand x hand ✓
```

**Cost, stated plainly: arm-through-belly is not modelled here.** That is fine
for "do the fingers hit the table", and it is why this cannot be used to
re-check the SRDF.

## Findings

Each is reproducible with the command shown.

### F1 — the recorded trajectory pushes the hand into the table and never reaches the object

`run` with no staging and the recorded 0.55 finger curl (see `docs/img/mujoco-recorded-plan.png`):

* the hand stays in contact with the table for **14.0 s of the 22.1 s**
  simulation;
* it stops at `(0.218, -0.079, -0.083)` instead of `(0.307, -0.011, 0.007)`:
  **8.9 cm short in x and 9.0 cm too low**, wrist jammed against the table edge;
* **it never touches the object** — peak hand→object force 0.0 N;
* shoulder error 0.37 rad: the PD is saturated against the table.

This survives a 10x gain increase (`--arm-gain-scale 10`: still 0.396 rad of
error, still 15.1 s of contact, still never reaches the object), so it is the
**shape of the path**, not the gains. The
recorded plan is a joint-space sweep from a low start pose: it moves forward at
table height and only then rises. The same mechanism, with a different pair of
endpoints, reaches 38.8 mm of penetration — see `--joint-move`.

### F2 — a Cartesian over-the-top approach never touches the table

`--staged 0.10` replaces the sweep with: pre-grasp 10 cm above the grasp pose,
driven along a straight line in Cartesian space with IK at every waypoint, then
a straight descent.

| approach | hand-vs-table |
|---|---|
| recorded joint-space sweep | in contact for 14.0 s, ends 8.9 cm short |
| Cartesian pre-grasp + descent | **never in contact**, reaches the object |

### F3 — the grip needs the hand rotated ~90° about the approach axis

With the hand placed **exactly** at the grasp pose (kinematic teleport, so no
arm error), close to stall and lift 8 cm:

| hand yaw about the approach axis | object rise |
|---|---|
| 0° (what was planned) | **-0.6 mm** — nothing held |
| +90° | +31.0 mm |
| -90° | +44.3 mm |

The fingers spread along one axis only. At 0° that axis lands across the
object's **8.3 cm** side: the two fingertips are 5.7 cm apart at the 0.55 curl
(measured in the model), i.e. *inside* the object, so the pads come down on its
top edges and the box slides out. Rotated 90° they close across the **5.0 cm**
side and it holds.

### F4 — the pose itself is unreachable from above

Run F3's teleport again as a *dynamic* descent instead of a teleport
(`--staged 0.10 --grasp-yaw -90 --servo 6`): the servo converges to
`(0.3126, -0.000, 0.0095)` and then stops **5.7 mm high**, because the fingers
are already resting on the object — `docs/img/mujoco-fingers-on-box.png` shows
the hand sitting on the box with nothing to close around. The grasp point is 8 mm below
the object's top, so a top-down descent can only get there by passing through
the object. The lift then carries nothing (`-0.6 mm`), the box is shoved 2.5 cm
sideways, and the closing force peaks at 78 N against it.

### F5 — gravity feedforward removes the droop exactly

Holding the grasp pose in free space:

| | max joint error | actuator torque |
|---|---|---|
| `kp=60, kv=1.5` | 0.026 rad | -1.59 N·m |
| same, with `tau = model bias` | **0.000 rad** | **0.00 N·m** |

This is the safe form of "make the arm track": `trajectory.py` already fills
`motor_cmd[i].tau` and leaves it zero. Feeding a precomputed gravity torque
there is a feedforward term — it does not touch the PD loop that oscillated at
kp=150.

Caveat: the sim's droop is not the robot's droop. The measured shoulder error on
the bench was 0.17 rad at full reach; here it is 0.11–0.28 rad depending on the
pose and branch. Same order, different number: use the sim to choose the
*mechanism*, measure the coefficient on the robot.

### F6 — open-loop placement error is the size of the object

The grasp frame lands 1.3–1.9 cm from the commanded pose depending on the branch
the IK picked. The object is 5.0 cm across. `--servo N` closes that loop the way
the camera would — measure the grasp frame, map the Cartesian error through the
arm Jacobian, add it to the *command* — and converges to ~6 mm in 4–8
iterations, at which point the object itself blocks further descent (F4).

## What this model does not tell you

* **Friction.** `mu = 0.7` on the fingertip pads is a guess. It was deliberately
  left mid-range; tuning it upward to make the grasp succeed would fit the
  simulation to the answer.
* **Contact stiffness / softness.** `solref 0.008 1`, `condim 4` — plausible,
  unmeasured.
* **Robot self-collision.** Disabled by design (see above).
* **Backlash, cable stiffness, joint friction, the real actuator's internal
  loop.** None of it is here, and the elbow-through-the-torso jam was a real-arm
  phenomenon.
* **The `arm_sdk` hand-over.** The real stack ramps `motor_cmd[29].q` 0→1 before
  the arm accepts positions. The sim starts already in control.
* **Absolute grasp success.** The right reading of a simulation where the box
  slips is "this geometry is marginal", not "the box will slip".

## Bottom line

The simulator was worth building: it found three things that the hand
calculations missed (F1, F3, F4) and one safe improvement (F5), any of which
would have cost another real-robot session. It did **not** produce a working
grasp — the current grasp pose is 8 mm below the object's top and cannot be
approached from above.

Next, in this order:

1. **Do not replay `tools/fixtures/failed_grasp_plan.json`.** It plows the
   table (F1); the fixture is there to reproduce the failure, not to be sent.
2. **Put the table in the MoveIt planning scene.** The plan was collision-free
   for the robot only, which is why it was free to sweep through furniture.
3. **Redesign the grasp**: rotate the hand 90° about the approach axis (F3) and
   raise the grasp point so the fingers can come down beside the object instead
   of through it (F4).
4. **Send `tau` for gravity** (F5), measured on the robot.
5. **Close the loop with the D435i** (F6) before expecting a 5 cm object to be
   caught open-loop.

## MID-360 LiDAR simulation (`tools/mujoco_lidar.py`)

The same MJCF can simulate the Livox MID-360 via MuJoCo's native `mj_multiRay`.
Rays are cast from the `mid360_link` body (URDF:
`xyz=(0.00028, 0.00003, 0.428434)`, `rpy=(pi, 0.0511, 0)` relative to
`torso_link`; world origin `(-0.0037, 0, 0.4724)`), over the MID-360 nominal
FOV of 360 deg azimuth x 59 deg elevation (-7..+52 deg).  Points are returned
in the **LiDAR body frame** so `src/g1_lidar/cloud.py` filters and summarises
them by the exact same code path as the real sensor.

```bash
python3 tools/mujoco_lidar.py                        # default 360x10 rays
python3 tools/mujoco_lidar.py --az 720 --el 20 \
    --json out/lidar.json --ply out/lidar.ply         # denser + diagnostics
python3 tools/mujoco_lidar.py --env-only              # table/bottle only
python3 tools/mujoco_lidar.py --include-head          # reproduce real self-scan
python3 tools/mujoco_lidar.py --ros --rate 10         # offline PointCloud2 on /livox/lidar
```

To *see* the scan in the scene, `tools/mujoco_view_lidar.py` injects the kept
points as visual-only spheres (cyan = table, orange = bottle, green = other
env, purple = kept robot points, red = dropped):

```bash
DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py            # interactive window
MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py --no-window --still out/lidar.png --view close
MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py --include-head --show-dropped --still out/selfscan.png
```

`--view` accepts `wide | close | table | top`; `--cam DIST AZ EL` overrides the
camera.  The spheres have `contype=0 conaffinity=0`, so they never affect
physics.  Example renders: `out/lidar_wide.png`, `out/lidar_close.png`,
`out/lidar_selfscan.png`.

Measured on the 2026-12-25 bottle scene (`3600` rays):

| mode | raycast | hits | kept after `g1_lidar` filter | what is seen |
|---|---|---|---|---|
| default (`bodyexclude=head_link`) | 9.2 ms | 423 | **317** | `table_geom` 212, `bottle_body` 14, `bottle_cap` 5 |
| `--env-only` (group 0 only) | 2.6 ms | 317 | 317 | `table_geom` 298, `bottle_body` 14, `bottle_cap` 5 |
| `--include-head` (raw URDF) | 56.7 ms | 3600 | **0** | 100% `head_link` coarse box at 2.5–7.8 cm |

**Model caveat:** the URDF `head_link` has a coarse solid box collision geom
that encloses `mid360_link`.  Left enabled it absorbs every ray, and the
`g1_lidar` self-filter (`r=0.30 m`, `|z|<0.24 m`) correctly wipes the cloud to
zero — geometrically reproducing the real robot's head self-scan.  By default
the simulator passes `bodyexclude=head_link` so self-scan of the head shell is
excluded *in the raytracer*; arm/torso points that fall inside the dead band are
still removed by `cloud.filter_cloud`, so both layers are exercised.

**Fidelity boundary:** this is a geometry-level raycast — no `intensity` /
reflectivity, range noise, non-repetitive scan accumulation, motion distortion,
built-in IMU or multipath; the uniform ray grid only approximates MID-360's
FOV.  It is for algorithm development, self-filter tuning, and offline
data-flow testing of `g1_lidar` (a test feeds the simulated `PointCloud2`
straight into `G1LidarNode._on_cloud` and checks identical filter stats).  It
is **not** part of the grasp safety gate and cannot replace the D435i RGB-D
for the 8.5 cm low grasp height.  See `docs/lidar-integration.md`.
