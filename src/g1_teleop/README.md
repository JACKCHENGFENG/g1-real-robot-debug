# g1_teleop

Keyframe teleoperation for a Unitree G1 (29 or 23 DoF): a fixed-rate control
loop that publishes `unitree_hg/LowCmd` over DDS, plus a zero-dependency
monitor you can watch in a browser.

This is a **re-implementation**. The original sources for this package were
lost (the working tree held 0-byte files after a copy from a failing USB
drive); the structure, joint tables and control parameters here were
reconstructed from the surviving MuJoCo scripts in
`third_party/unitree/unitree_mujoco/simulate_python/test/` and from the official
`unitree_ros2` examples.

## Layout

| file | role |
|---|---|
| `core.py` | pure logic — joint table, gains, poses, phase sequencer, safety limiter. No I/O, no SDK. |
| `transport.py` | DDS link (`unitree_sdk2py`) plus `null` / `record` implementations for tests and dry runs. |
| `app.py` | fixed-rate control loop, CLI, soft start, release-on-exit. |
| `viewer_server.py` | stdlib HTTP server: `/`, `/state`, `/health`. |
| `test_*.py` | 70 tests, no robot or simulator required. |

## Quick start

```bash
# no hardware, no DDS -- just exercise the loop
python3 -m g1_teleop.app --dry-run --duration 5

# against the MuJoCo simulator (robot: "g1", domain 1, interface lo)
python3 -m g1_teleop.app --interface lo --domain-id 1 --viewer

# real robot, 23-DoF variant, over the robot NIC
python3 -m g1_teleop.app --interface eth0 --domain-id 0 --dof 23
```

Then open <http://127.0.0.1:8765> when `--viewer` is on.

`run_g1_teleop.sh` at the workspace root wraps the common case (sources ROS 2
and `unitree_ros2`, then runs the app).

## Control behaviour

The app plays a three-phase sequence: **hold** (3 s) → **lift** (2 s) →
**return** (2 s), looping. The motion is deliberately small, matching the
"pound mochi" demo: shoulder pitch `-0.23`, shoulder roll `±0.14`, elbow
`0.48` — about 20 % of the earlier large demo motion.

PD gains per group:

| group | kp | kd |
|---|---|---|
| legs | 100 | 5.0 |
| waist | 55 | 3.0 |
| arms | 25 | 1.5 |

## Safety

Three independent guards, all in `core.py` so they are unit-tested:

1. **Soft start** — the first phase ramps from the *measured* pose to the
   stand pose over `--soft-start` seconds (default 2 s). The robot is never
   commanded to jump to a pose it is not already near.
2. **Joint limits** — every target is clipped to the URDF limits for the
   29-DoF G1. `test_core.py` re-reads
   `third_party/unitree_ros/robots/g1_description/g1_29dof_rev_1_0.urdf` and asserts the
   hard-coded table still matches.
3. **Slew limit** — the target moves toward the requested pose by at most
   `max_velocity * dt` per tick (default 2.0 rad/s).

On exit (Ctrl-C, `SIGTERM`, error, or `--duration` elapsing) the app publishes
a **release** command: zero gains, `mode = 0`, so the joints are handed back to
the locomotion controller instead of being left stiff.

## Tests

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest g1_teleop -q
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` works around an unrelated anyio/pytest
version mismatch on this machine.

## Notes

* DDS topic names are `rt/lowcmd` / `rt/lowstate`; the ROS 2 aliases are
  `/lowcmd` / `/lowstate`.
* `motor_cmd` arrays are 35 entries; a 29-DoF G1 uses the first 29.
* The 23-DoF variant has no waist roll/pitch and no wrist pitch/yaw.
