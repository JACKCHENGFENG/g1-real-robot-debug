#!/usr/bin/env python3
"""Build a one-segment same-stack vertical lift out of the guarded table."""
import argparse
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

WS = Path('/home/kailab0003/Desktop/unitree_ws')
sys.path.insert(0, str(WS / 'src'))
sys.path.insert(0, str(WS / 'tools'))
import ik
import mujoco
import mujoco_bottle as mb
from g1_moveit.trajectory import URDF_JOINT_NAMES

parser = argparse.ArgumentParser()
parser.add_argument('--height', type=float, default=0.08,
                    help='vertical lift height in metres (default 0.08)')
parser.add_argument('--step', type=float, default=0.01,
                    help='IK vertical step in metres (default 0.01)')
args = parser.parse_args()
if args.height <= 0.0 or args.step <= 0.0:
    raise SystemExit('height and step must be positive')

FIX = WS / 'tools/fixtures'
OUT = FIX / 'exp_ab_2026-12-17'
plan_old = json.loads((FIX / 'moveit_plan_staged.json').read_text())
scene = json.loads((OUT / 'return_scene_current.json').read_text())
pose = ik.load_pose()
hands = json.loads((FIX / 'current_hands.json').read_text())
model, data, _scene, base, quat = mb.build_scene()
mb.reset(model, data, pose, base, quat)
arm = list(ik.ARM_JOINTS['right'])
cur = np.array([pose[n] for n in arm], float)
body = model.body('right_grasp_link').id
start_p = np.array(data.xpos[body], float)
start_R = np.array(data.xmat[body], float).reshape(3, 3)
normal = np.asarray(scene['table']['plane_normal'], float)
normal /= np.linalg.norm(normal)

# Solve IK for the requested vertical (table-normal) lift in small increments.
qs = [cur.copy()]
q = cur.copy()
steps_n = max(1, int(round(args.height / args.step)))
for i in range(1, steps_n + 1):
    target = start_p + normal * (args.step * i)
    mb.reset(model, data, pose, base, quat)
    for name, value in zip(arm, q):
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = value
    mujoco.mj_forward(model, data)
    q, perr, rerr = ik.solve(
        model, data, target, start_R, arm, q, side='right', max_iter=200
    )
    if perr > 0.002 or rerr > 0.002:
        raise SystemExit(f'IK lift failed at {i} cm: {perr*1000:.1f} mm / {rerr:.4f} rad')
    qs.append(q.copy())

# Smooth the IK samples with linear joint interpolation, 5 samples per cm.
duration = max(2.0, 6.0 * args.height / 0.08)
steps = []
for i in range(len(qs) - 1):
    for j in range(5):
        f = j / 5.0
        steps.append(qs[i] * (1.0 - f) + qs[i + 1] * f)
steps.append(qs[-1])
points = [
    {'t': round(k * duration / (len(steps) - 1), 6),
     'q': [float(v) for v in qv]}
    for k, qv in enumerate(steps)
]
excursion = float(np.max(np.abs(steps[-1] - steps[0])))
if excursion > 0.60:
    raise SystemExit(f'lift excursion {excursion:.3f} rad exceeds 0.60')

start_names = list(URDF_JOINT_NAMES) + [
    f'{side}_hand_{f}_joint' for side in ('left', 'right')
    for f in ('thumb_0', 'thumb_1', 'thumb_2', 'middle_0', 'middle_1', 'index_0', 'index_1')
]
start_positions = [float(pose[n]) for n in URDF_JOINT_NAMES]
for side in ('left', 'right'):
    start_positions.extend(float(v) for v in hands[side])
assert len(start_names) == len(start_positions) == 43

segment = {
    'name': f'vertical_lift_{args.height * 100:.1f}cm',
    'kind': 'arm',
    'hand': 'current',
    'points': points,
    'duration_s': duration,
    'start_q': [float(v) for v in cur],
    'end_q': [float(v) for v in qs[-1]],
    'validation': {
        'max_excursion_rad': excursion,
        'max_excursion_joint': arm[int(np.argmax(np.abs(qs[-1] - qs[0])))],
        'peak_velocity_rad_s': excursion / duration,
    },
}
plan = {
    'created_at': datetime.now().astimezone().isoformat(timespec='seconds'),
    'recovery': True,
    'scene_occluded_return': False,
    'method': 'same-stack vertical table-normal lift from the current pose (one recovery step)',
    'reason': 'retract away from the table before the final return to handover rest',
    'joint_names': arm,
    'hand': {'left': 'current', 'right': 'current'},
    'hand_actions': [],
    'scene': scene,
    'table_guard': plan_old.get('table_guard'),
    'target': {'right_arm_q': [float(v) for v in qs[-1]]},
    'start_state': {
        'joint_names': start_names,
        'positions': start_positions,
        'checked_valid_in_moveit': False,
    },
    'stages': [{
        'name': 'vertical_lift',
        'kind': 'arm',
        'hand': 'current',
        'points': points,
        'segments': [segment],
    }],
}
(OUT / 'lift_recovery_plan.json').write_text(json.dumps(plan, indent=1))
print(f'wrote {OUT / "lift_recovery_plan.json"}')
print(f'lift height {args.height * 100:.1f} cm, step {args.step * 100:.1f} cm')
print('excursion', round(excursion, 4), 'rad; duration', duration, 's')
print('current q', np.round(cur, 5).tolist())
print('lift q   ', np.round(qs[-1], 5).tolist())
print('grasp start', np.round(start_p, 4).tolist(), 'end', np.round(start_p + normal * 0.08, 4).tolist())
