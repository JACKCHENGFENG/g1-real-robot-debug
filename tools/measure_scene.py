#!/usr/bin/env python3
"""One-shot RGB-D scene measurement with the head D435i, in the pelvis frame.

Runs **on the robot** (the D435i is a USB device there) and needs the camera
free: stop ``teleimager-server`` first, restart it afterwards.  No ROS needed.

    # robot, teleimager stopped
    /usr/bin/python3 tools/measure_scene.py --waist 0.0014 0.0002 -0.0331

It prints the dominant table plane and the largest object standing on it
(centre, radius, height, top), which is what the grasp planner needs.  The
numbers land in the pelvis frame using the same waist chain the URDF uses; only
the three waist joints matter for pelvis -> torso.

Why not use teleimager: its ZMQ stream is colour only.  Its RealSense wrapper
does have a depth stream, but the server never enables or publishes it.
"""

from __future__ import annotations

import argparse
import json
import math
import sys

import numpy as np


# ---------------------------------------------------------------- kinematics
def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def _tf(R, t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


#: URDF numbers for pelvis -> waist -> torso -> d435_link; see the URDF.
def pelvis_to_optical(yaw: float, roll: float, pitch: float) -> np.ndarray:
    T = _tf(_rz(yaw))
    T = T @ _tf(_rx(roll), (-0.0039635, 0.0, 0.044))
    T = T @ _tf(_ry(pitch))
    T = T @ _tf(_ry(0.8307767239493009), (0.0576235, 0.01753, 0.42987))
    T = T @ _tf(_rz(-math.pi / 2) @ _rx(-math.pi / 2))  # body -> optical (REP-103)
    return T


# ---------------------------------------------------------------- capture
def capture(color_width=640, color_height=480, frames=5, serial='243122075771'):
    import pyrealsense2 as rs

    pipeline = rs.pipeline()
    config = rs.config()
    if serial:
        config.enable_device(serial)
    config.enable_stream(rs.stream.color, color_width, color_height, rs.format.bgr8, 30)
    config.enable_stream(rs.stream.depth, color_width, color_height, rs.format.z16, 30)
    profile = pipeline.start(config)
    align = rs.align(rs.stream.color)
    depths = []
    colour = None
    intr = None
    try:
        for _ in range(30):  # let auto-exposure settle
            align.process(pipeline.wait_for_frames())
        for _ in range(frames):
            fs = align.process(pipeline.wait_for_frames())
            depths.append(np.asanyarray(fs.get_depth_frame().get_data()))
            colour = np.asanyarray(fs.get_color_frame().get_data())
            intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        depth = np.median(np.stack(depths), axis=0).astype(np.float32)
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
    finally:
        pipeline.stop()
    return depth * scale, colour, (intr.fx, intr.fy, intr.ppx, intr.ppy)


# ---------------------------------------------------------------- analysis
def _align_z(up: np.ndarray) -> np.ndarray:
    """Rigid rotation R with columns [u, v, up] so local z is ``up``."""
    up = up / np.linalg.norm(up)
    ref = np.array([1.0, 0, 0]) if abs(up[0]) < 0.9 else np.array([0, 1.0, 0])
    u = ref - up * (ref @ up)
    u /= np.linalg.norm(u)
    v = np.cross(up, u)
    return np.column_stack([u, v, up])


def _plane(points: np.ndarray, threshold=0.004, iterations=1500, seed=0):
    rng = np.random.default_rng(seed)
    best = None
    n_pts = len(points)
    for _ in range(iterations):
        a, b, c = points[rng.choice(n_pts, 3, replace=False)]
        n = np.cross(b - a, c - a)
        norm = np.linalg.norm(n)
        if norm < 1e-8:
            continue
        n /= norm
        if n[2] < 0:
            n = -n
        if n[2] < 0.9:  # looking for a near-horizontal surface
            continue
        d = float(n @ a)
        inliers = int((np.abs(points @ n - d) < threshold).sum())
        if best is None or inliers > best[0]:
            best = (inliers, n, d)
    return best


def _circle_fit(xy: np.ndarray):
    a, b = xy[:, 0], xy[:, 1]
    A = np.column_stack([2 * a, 2 * b, np.ones_like(a)])
    sol, *_ = np.linalg.lstsq(A, a * a + b * b, rcond=None)
    cu, cv, s = sol
    return float(cu), float(cv), float(math.sqrt(max(0.0, s + cu * cu + cv * cv)))


def _circle_fit_fixed_radius(xy: np.ndarray, radius: float,
                            initial: tuple = None, iterations: int = 50):
    """Fit a circle centre with the radius fixed to a known value.

    The transparent PET body only returns a partial depth arc, and its
    algebraic free-circle fit can drift in diameter (seen as 64 mm instead of
    the known 66.4 mm).  For this bottle the physical diameter is known, so
    use it to constrain the centre fit.  Gauss-Newton on
    ``sum((|p-c|-r)^2)``, started from the free-fit centre.
    """
    radius = float(radius)
    if radius <= 0.0:
        raise ValueError("known radius must be positive")
    xy = np.asarray(xy, float)
    if initial is None:
        cu, cv, _ = _circle_fit(xy)
        centre = np.array([cu, cv], float)
    else:
        centre = np.asarray(initial, float).copy()
    for _ in range(int(iterations)):
        deltas = xy - centre
        distances = np.linalg.norm(deltas, axis=1)
        good = distances > 1e-9
        if int(good.sum()) < 3:
            break
        jac = -deltas[good] / distances[good, None]
        residual = distances[good] - radius
        normal = jac.T @ jac
        gradient = jac.T @ residual
        step = np.linalg.solve(normal + 1e-9 * np.eye(2), -gradient)
        magnitude = float(np.linalg.norm(step))
        if magnitude > 0.05:  # do not let one noisy point throw the centre away
            step *= 0.05 / magnitude
        centre += step
        if magnitude < 1e-10:
            break
    return float(centre[0]), float(centre[1])


def measure(depth, colour, intrinsics, transform, out=None, object_hint=None,
            known_radius=None):
    """Measure table/object; optionally restrict objects to an xy neighbourhood.

    ``object_hint`` is ``(x, y, radius)`` in the pelvis frame.  The live scene
    service passes the planned bottle centre so the approaching arm cannot be
    selected as the "largest object above the table".

    ``known_radius`` constrains the body-centre fit to a known bottle radius
    (for the current PET bottle, 0.0332 m).  The free-fit geometry is still
    reported for diagnostics and as a fallback if no known radius is given.
    """
    fx, fy, cx, cy = intrinsics
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    x = (u - cx) * depth / fx
    y = (v - cy) * depth / fy
    z = depth
    pts = np.stack([x, y, z, np.ones_like(z)], axis=-1).reshape(-1, 4) @ transform.T
    pts = pts.reshape(h, w, 4)

    valid = (depth > 0.1) & (depth < 2.0)
    region = valid & (pts[..., 0] > 0.15) & (pts[..., 0] < 0.85) & (np.abs(pts[..., 1]) < 0.45) \
        & (pts[..., 2] > -0.15) & (pts[..., 2] < 0.05)
    cloud = pts[region][:, :3]
    found = _plane(cloud)
    if found is None:
        raise SystemExit("no table plane found")
    inliers, normal, offset = found

    signed = pts[..., 0] * normal[0] + pts[..., 1] * normal[1] + pts[..., 2] * normal[2] - offset
    object_mask = valid & (signed > 0.010) & (pts[..., 0] > 0.2) & (pts[..., 0] < 0.75) \
        & (np.abs(pts[..., 1]) < 0.35)
    if object_hint is not None:
        hx, hy, hr = (float(v) for v in object_hint)
        if hr <= 0.0:
            raise ValueError("object_hint radius must be positive")
        object_mask &= ((pts[..., 0] - hx) ** 2 + (pts[..., 1] - hy) ** 2) < hr ** 2
    above = pts[object_mask][:, :3]
    if len(above) < 50:
        raise SystemExit("no object above the table")
    heights = signed[object_mask]

    # densest 2D cell picks the object; the surrounding box is its cluster
    hist, xedges, yedges = np.histogram2d(above[:, 0], above[:, 1], bins=30)
    i, j = np.unravel_index(np.argmax(hist), hist.shape)
    keep = (above[:, 0] > xedges[i] - 0.06) & (above[:, 0] < xedges[i + 1] + 0.06) \
        & (above[:, 1] > yedges[j] - 0.06) & (above[:, 1] < yedges[j + 1] + 0.06)
    obj = above[keep]
    hs = heights[keep]

    # horizontal circle fit at body height (3-10 cm above the table)
    body = (hs > 0.03) & (hs < 0.10)
    up = normal
    R = _align_z(up)
    local = (obj - (obj.mean(axis=0) @ up) * up) @ R
    cu, cv, radius = _circle_fit(local[body][:, :2])
    centre = cu * R[:, 0] + cv * R[:, 1]
    t = obj[body].mean(axis=0) @ up - centre @ up
    centre_free = centre + t * up
    centre_used = centre_free
    known_error_m = None
    if known_radius is not None:
        if int(body.sum()) < 20:
            raise SystemExit("not enough body points for the known-radius fit")
        kcu, kcv = _circle_fit_fixed_radius(
            local[body][:, :2], float(known_radius), initial=(cu, cv)
        )
        kcentre = kcu * R[:, 0] + kcv * R[:, 1]
        kt = obj[body].mean(axis=0) @ up - kcentre @ up
        centre_used = kcentre + kt * up
        local_diff = local[body][:, :2] - np.array([kcu, kcv])
        known_error_m = float(np.mean(np.abs(
            np.linalg.norm(local_diff, axis=1) - float(known_radius)
        )))

    inlier_mask = np.abs(cloud @ normal - offset) < 0.004
    tab = cloud[inlier_mask]
    body_pts = local[body]
    u_width = float(body_pts[:, 0].max() - body_pts[:, 0].min())
    v_width = float(body_pts[:, 1].max() - body_pts[:, 1].min())
    result = {
        "points": int(obj.shape[0]),
        "table": {"normal": normal.tolist(), "offset": float(offset),
                  "inliers": int(inliers),
                  "z_at_origin": float(offset / normal[2]),
                  "x_min": float(tab[:, 0].min()), "x_max": float(tab[:, 0].max()),
                  "y_min": float(tab[:, 1].min()), "y_max": float(tab[:, 1].max())},
        "object": {
            "x": float(obj[:, 0].min()), "x_max": float(obj[:, 0].max()),
            "y": float(obj[:, 1].min()), "y_max": float(obj[:, 1].max()),
            "height": float(hs.max()),
            "axis_point": centre_used.tolist(),
            "axis_point_free": centre_free.tolist(),
            "known_radius_m": (None if known_radius is None
                               else float(known_radius)),
            "known_radius_fit_error_m": known_error_m,
            "radius": radius,
            "diameter": 2 * radius,
            "body_silhouette_u": u_width,
            "body_silhouette_v": v_width,
            "top_z": float(obj[:, 2].max()),
        },
        "colour_shape": list(colour.shape) if colour is not None else None,
    }
    if out:
        with open(out, "w") as fh:
            json.dump(result, fh, indent=1)
        print(f"wrote {out}")
    return result


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--waist", nargs=3, type=float, default=[0.0, 0.0, 0.0],
                    metavar=("YAW", "ROLL", "PITCH"),
                    help="current waist joints (read tools/fixtures/current_pose.json)")
    ap.add_argument("--out", default=None)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--known-radius", type=float, default=None,
                    help="known bottle body radius in metres; for the current "
                         "66.4 mm bottle use 0.0332")
    ap.add_argument("--hint", nargs=3, type=float, default=None,
                    metavar=("X", "Y", "RADIUS"),
                    help="restrict the object search to this xy disc in pelvis frame")
    args = ap.parse_args(argv)

    depth, colour, intr = capture(frames=args.frames)
    transform = pelvis_to_optical(*args.waist)
    result = measure(depth, colour, intr, transform, out=args.out,
                     object_hint=args.hint, known_radius=args.known_radius)
    print(json.dumps(result, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
