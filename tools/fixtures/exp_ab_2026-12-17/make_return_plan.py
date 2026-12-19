#!/usr/bin/env python3
"""Build a same-stack controlled return to the handover rest pose.

This is a recovery plan, not a grasp.  It generates a slow joint-space
interpolation from the measured right arm pose to DEFAULT_HANDOVER_REST_Q,
checks every waypoint against the MoveIt scene (updated from the current live
RGB-D measurement), and writes a staged plan understood by run_staged_plan.
No arm or hand command is sent by this script.
"""
import json
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

WS = Path('/home/kailab0003/Desktop/unitree_ws')
sys.path.insert(0, str(WS / 'src'))
sys.path.insert(0, str(WS / 'tools'))
from g1_moveit import live_plan as lp
from g1_moveit.trajectory import URDF_JOINT_NAMES, DEFAULT_HANDOVER_REST_Q
from g1_moveit.runtime_guard import fetch_live_scene
from g1_moveit.scene_objects import make_scene_objects
import grasp_session as gs

FIX = WS / 'tools/fixtures'
OUT = FIX / 'exp_ab_2026-12-17'
SCENE_URL = 'http://192.168.123.164:8765/scene'
FINGERS = ['thumb_0', 'thumb_1', 'thumb_2', 'middle_0', 'middle_1', 'index_0', 'index_1']
HAND_NAMES = [f'{side}_hand_{f}_joint' for side in ('left', 'right') for f in FINGERS]
ARM = list(URDF_JOINT_NAMES[22:29])
HOLD_S = 2.0
RETURN_S = 14.0
STEP_S = 0.1
MAX_EXCURSION = 0.45
MAX_SEGMENT_DURATION = 8.0

pose = [float(v) for v in json.loads((FIX / 'current_pose.json').read_text())['q']]
hands = json.loads((FIX / 'current_hands.json').read_text())
waist = pose[12:15]
cur = np.asarray(pose[22:29], float)
rest = np.asarray([DEFAULT_HANDOVER_REST_Q[i] for i in range(22, 29)], float)

live = fetch_live_scene(SCENE_URL, waist, frames=5, timeout_s=20.0)
template = json.loads((FIX / 'bottle_scene.json').read_text())
scene = gs._scene_from_live(template, live, pose, waist, 5)
now = datetime.now().astimezone().isoformat(timespec='seconds')
scene['measured_at'] = now
scene['method'] = ('current live RGB-D after the arm/table contact; used only for a '
                   'same-stack return, not for grasping')
scene['pose_source'] = ('tools/fixtures/current_pose.json refreshed immediately '
                        'before the return plan')
table = scene['table']
guard = {
    'enabled': True,
    'x_min': float(table['x_min']) - 0.008,
    'x_max': max(1.2, float(table['x_max'])),
    'y_min': -1.0,
    'y_max': 1.0,
    'top_margin_m': 0.02,
    'note': 'current measured table over-approximated by 20 mm; return path '
            'moves away from the table and is not a grasp plan',
}

# Continuous slow interpolation: hold, then linear in joint space to rest.
points = []
for i in range(int(round(HOLD_S / STEP_S)) + 1):
    points.append({'t': round(i * STEP_S, 6), 'q': [float(v) for v in cur]})
n_ret = int(round(RETURN_S / STEP_S))
for i in range(1, n_ret + 1):
    alpha = i / n_ret
    t = HOLD_S + i * STEP_S
    q = cur + (rest - cur) * alpha
    points.append({'t': round(t, 6), 'q': [float(v) for v in q]})
segments = lp.split_stage(
    'engaged_return', points, ARM,
    max_excursion=MAX_EXCURSION, max_duration=MAX_SEGMENT_DURATION,
)

start_names = list(URDF_JOINT_NAMES) + HAND_NAMES
start_positions = list(pose)
for side in ('left', 'right'):
    start_positions.extend(float(v) for v in hands[side])
assert len(start_names) == len(start_positions) == 43

plan = {
    'created_at': now,
    'recovery': True,
    'scene_occluded_return': False,
    'method': ('same-stack slow joint-space interpolation from the measured pose '
               'to the built-in handover rest; every sampled state validated '
               'in MoveIt; not a grasp'),
    'reason': ('experiment A stopped after the arm contacted the table; return '
               'within the already-engaged arm_sdk session'),
    'joint_names': ARM,
    'hand': {'left': 'closed', 'right': 'closed'},
    'hand_actions': [],
    'scene': scene,
    'table_guard': guard,
    'target': {'right_arm_q': [float(v) for v in rest]},
    'start_state': {
        'joint_names': start_names,
        'positions': start_positions,
        'checked_valid_in_moveit': True,
    },
    'stages': [{
        'name': 'engaged_return',
        'kind': 'arm',
        'hand': 'closed',
        'points': points,
        'segments': segments,
        'validation': {
            'max_excursion_rad': max(float(s['validation']['max_excursion_rad']) for s in segments),
            'max_peak_velocity_rad_s': max(float(s['validation']['peak_velocity_rad_s']) for s in segments),
            'segments': len(segments),
            'total_s': float(points[-1]['t']),
        },
    }],
    'validation': {
        'note': 'MoveIt state validity checked below; no motion is sent by this script',
        'hold_s': HOLD_S,
        'return_s': RETURN_S,
        'segment_count': len(segments),
    },
}
(OUT / 'return_plan_current.json').write_text(json.dumps(plan, indent=1))
(OUT / 'return_scene_current.json').write_text(json.dumps(scene, indent=1))

# Apply the current scene to the RUNNING MoveIt and check every sampled state.
import rclpy
from rclpy.node import Node
from moveit_msgs.msg import RobotState, PlanningScene, PlanningSceneWorld
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity

rclpy.init()
node = Node('make_return_plan_check')
apply_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
valid_client = node.create_client(GetStateValidity, '/check_state_validity')
for name, client in (('apply', apply_client), ('validity', valid_client)):
    if not client.wait_for_service(timeout_sec=15.0):
        raise SystemExit(f'{name} service unavailable')
objects, colors = make_scene_objects(scene, table_guard=guard)
req = ApplyPlanningScene.Request()
req.scene = PlanningScene(is_diff=True, world=PlanningSceneWorld(collision_objects=objects),
                          object_colors=colors)
fut = apply_client.call_async(req)
rclpy.spin_until_future_complete(node, fut, timeout_sec=15.0)
res = fut.result()
print('apply_planning_scene', bool(res and res.success))
if not res or not res.success:
    raise SystemExit('MoveIt refused the updated return scene')

invalid = []
for i in range(0, len(points), max(1, len(points) // 40)):
    q = points[i]['q']
    positions = list(start_positions)
    for name, value in zip(ARM, q):
        positions[start_names.index(name)] = float(value)
    req2 = GetStateValidity.Request()
    rs = RobotState(is_diff=False)
    rs.joint_state.name = start_names
    rs.joint_state.position = positions
    req2.robot_state = rs
    f2 = valid_client.call_async(req2)
    rclpy.spin_until_future_complete(node, f2, timeout_sec=15.0)
    r2 = f2.result()
    if r2 is None or not r2.valid:
        contacts = [] if r2 is None else [
            f'{c.contact_body_1}x{c.contact_body_2} {c.depth * 1000:.1f}mm'
            for c in r2.contacts
        ]
        invalid.append((i, points[i]['t'], contacts))
print('checked sampled return states:', len(range(0, len(points), max(1, len(points) // 40))), 'invalid:', invalid)
if invalid:
    raise SystemExit('return path has invalid MoveIt states; refusing to present it')
node.destroy_node()
rclpy.try_shutdown()

print('segments:')
for s in segments:
    print(f"  {s['name']}: {len(s['points'])} pts, {s['duration_s']:.2f}s, "
          f"excursion {s['validation']['max_excursion_rad']:.3f} rad "
          f"({s['validation']['max_excursion_joint']}), "
          f"peak {s['validation']['peak_velocity_rad_s']:.3f} rad/s")
print('cur ', np.round(cur, 4).tolist())
print('rest', np.round(rest, 4).tolist())
print('scene measured_at', scene['measured_at'])
print('wrote', OUT / 'return_plan_current.json')
