#!/usr/bin/env python3
"""Offline baseline for RGB-D 2D-bbox -> 3D-centroid back-projection.

This reproduces the arithmetic of ``project_to_3d_node.cpp`` from
``kahramanmk/unitree_g1_dex3_stack`` (lines 128-270) so any future
"2D detection -> 3D object position" pipeline for this robot can be checked
against a fixed, reproducible numerical baseline.  It is deliberately
self-contained: plain numpy + stdlib, no ROS, no DDS, no robot, no external
checkout of that repository.

Why this matters for the G1 grasp stack
--------------------------------------
* The external node's frame conversion is **correct** (matches
  ``g1_camera/frames.py``), and with ideal depth its centroid is within
  ~2 mm of the bottle's horizontal centre.
* However it returns the centroid of the **visible depth points**, not the
  bottle axis: on the frozen 2026-12-24 scene
  (`tools/fixtures/bottle_scene_2026-12-24.json`) that is ~14 mm below the axis
  midpoint.  A systematic depth bias of +/-20..40 mm (the transparent-PET
  failure mode of I-30/I-31) pushes the horizontal error to 11..27 mm,
  beyond the I-29 live bottle-centre gate (<=20 mm).  Random noise is
  harmless (<=2.2 mm at sigma=30 mm); table pixels leaking into the bbox
  are not (10% leakage -> ~57 mm).
* The external node also depends on ``bboxes_ex_msgs``, ``yolox_ros_cpp``,
  PCL and ``realsense2_camera``'s ``/camera/aligned_depth_to_color`` topic,
  none of which exist in this workspace (the head camera is a teleimager
  ZMQ JPEG stream bridged by ``g1_camera`` into Image/CameraInfo only).

Usage
-----
    python3 tools/project_to_3d_baseline.py
    python3 tools/project_to_3d_baseline.py --json out/project_to_3d_baseline.json

Read-only offline analysis.  Never talks to the real robot and is not part of
any grasp safety gate.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

WS = Path(__file__).resolve().parents[1]
LOC_URDF = WS / "third_party/unitree_ros/robots/g1_description/g1_29dof_lock_waist_with_hand_rev_1_0.urdf"
SCENE = WS / "tools/fixtures/bottle_scene_2026-12-24.json"
CAM_CFG = WS / "src/g1_camera/config/camera.yaml"

# D435i 640x480@30 calibration read from the sensor on 2026-12-12 (camera.yaml).
DEFAULT_INTRINSICS = (604.12, 603.75, 323.27, 244.26)  # fx, fy, cx, cy
IMAGE_W, IMAGE_H = 640, 480
SOR_MEAN_K, SOR_STDDEV_MUL = 20, 1.0
COVERAGE_GATE = 0.10  # project_to_3d_node.cpp line 198


def rpy_to_R(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ROS/URDF roll-pitch-yaw to 3x3 rotation matrix (Rz @ Ry @ Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def load_intrinsics(cfg_path: Path = CAM_CFG) -> Tuple[float, float, float, float]:
    """Read fx/fy/cx/cy from ``g1_camera/config/camera.yaml`` without PyYAML."""
    text = Path(cfg_path).read_text()
    vals = {}
    for key in ("fx", "fy", "cx", "cy"):
        m = re.search(rf"^\s*{key}:\s*([0-9.]+)", text, flags=re.M)
        if not m:
            raise ValueError(f"missing {key} in {cfg_path}")
        vals[key] = float(m.group(1))
    return vals["fx"], vals["fy"], vals["cx"], vals["cy"]


def joint_origin(urdf_root: ET.Element, joint_name: str) -> Tuple[np.ndarray, np.ndarray]:
    """Return (xyz, R) of a joint's <origin>."""
    for j in urdf_root.findall("joint"):
        if j.attrib["name"] == joint_name:
            o = j.find("origin")
            xyz = np.array([float(x) for x in o.attrib.get("xyz", "0 0 0").split()])
            rpy = np.array([float(x) for x in o.attrib.get("rpy", "0 0 0").split()])
            return xyz, rpy_to_R(*rpy)
    raise KeyError(joint_name)


def optical_to_body(opt: np.ndarray) -> np.ndarray:
    """project_to_3d_node.cpp lines 217-222: body = (z_opt, -x_opt, -y_opt)."""
    arr = np.asarray(opt, dtype=float)
    return np.stack([arr[..., 2], -arr[..., 0], -arr[..., 1]], axis=-1)


def camera_transforms(
    urdf_path: Path = LOC_URDF, waist_yaw: float = 0.0020
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return (T_pb, T_pelvis_opt, T_opt_pelvis) for the lock-waist URDF.

    ``T_pb`` maps camera-body (REP-103) coordinates to pelvis; ``T_pelvis_opt``
    maps optical coordinates to pelvis (its 3rd column is the view direction).
    """
    root = ET.parse(urdf_path).getroot()
    waist_xyz, waist_R = joint_origin(root, "waist_yaw_joint")
    T_pt = np.eye(4)
    T_pt[:3, :3] = waist_R @ rpy_to_R(0, 0, waist_yaw)
    T_pt[:3, 3] = waist_xyz

    d435_xyz, d435_R = joint_origin(root, "d435_joint")
    T_td = np.eye(4)
    T_td[:3, :3] = d435_R
    T_td[:3, 3] = d435_xyz

    # g1_camera/frames.py BODY_TO_OPTICAL_RPY = (-pi/2, 0, -pi/2); the resulting
    # rotation maps optical -> body, equivalent to optical_to_body().
    R_opt_to_body = rpy_to_R(-math.pi / 2, 0, -math.pi / 2)
    T_pb = T_pt @ T_td
    T_pelvis_opt = T_pb @ np.block([[R_opt_to_body, np.zeros((3, 1))], [np.zeros((1, 3)), 1.0]])
    return T_pb, T_pelvis_opt, np.linalg.inv(T_pelvis_opt)


def sor_np(pts: np.ndarray, mean_k: int = SOR_MEAN_K, stddev_mul: float = SOR_STDDEV_MUL) -> np.ndarray:
    """Simplified equivalent of PCL StatisticalOutlierRemoval."""
    if len(pts) <= mean_k:
        return pts.copy()
    d = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=2)
    d = np.sort(d, axis=1)[:, 1:mean_k + 1]
    mean, std = d.mean(axis=1), d.std(axis=1)
    return pts[mean <= mean + stddev_mul * std]


def backproject_roi(
    depth_roi: np.ndarray,
    xmin: int,
    ymin: int,
    intrinsics: Tuple[float, float, float, float] = DEFAULT_INTRINSICS,
    apply_sor: bool = True,
) -> np.ndarray:
    """Reproduce project_to_3d_node.cpp lines 172-242, returning body-frame points."""
    fx, fy, cx, cy = intrinsics
    pts_body = []
    for dv in range(depth_roi.shape[0]):
        for du in range(depth_roi.shape[1]):
            Z = float(depth_roi[dv, du])
            if not math.isfinite(Z) or Z <= 0 or Z > 3.0:
                continue
            u, v = du + xmin, dv + ymin
            X = (u - cx) * Z / fx
            Y = (v - cy) * Z / fy
            if not (math.isfinite(X) and math.isfinite(Y)):
                continue
            pts_body.append([Z, -X, -Y])  # optical -> camera_link/body
    pts = np.asarray(pts_body, dtype=float).reshape(-1, 3)
    return sor_np(pts) if apply_sor else pts


def synthetic_bottle_scene(
    scene_path: Path = SCENE,
    urdf_path: Path = LOC_URDF,
    intrinsics: Tuple[float, float, float, float] = DEFAULT_INTRINSICS,
    waist_yaw: float = 0.0020,
    seed: int = 42,
) -> Dict[str, object]:
    """Build a synthetic aligned-depth frame from the real 2026-12-24 scene."""
    scene = json.loads(Path(scene_path).read_text())
    b = scene["bottle"]
    n = np.array(scene["table"]["plane_normal"])
    off = scene["table"]["plane_offset"]
    axis_xy = np.array(b["axis_base_xy"])
    r = b["body_radius_m"]
    z0 = (off - n[0] * axis_xy[0] - n[1] * axis_xy[1]) / n[2]

    T_pb, T_pelvis_opt, T_opt_pelvis = camera_transforms(urdf_path, waist_yaw)
    fx, fy, cx, cy = intrinsics

    thetas = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    hs = np.linspace(0.0, b["body_top_h_m"], 40)
    body_pts = np.array([[axis_xy[0] + r * math.cos(th),
                          axis_xy[1] + r * math.sin(th),
                          z0 + h] for h in hs for th in thetas])
    cap_h = np.linspace(b["body_top_h_m"] + 0.02, b["cap_top_h_m"], 8)
    cap_pts = np.array([[axis_xy[0] + 0.0145 * math.cos(th),
                         axis_xy[1] + 0.0145 * math.sin(th),
                         z0 + h] for h in cap_h for th in thetas])
    gt_pts = np.vstack([body_pts, cap_pts])
    gt_axis_mid = np.array([axis_xy[0], axis_xy[1], z0 + b["cap_top_h_m"] / 2])

    opt_gt = (T_opt_pelvis[:3, :3] @ gt_pts.T).T + T_opt_pelvis[:3, 3]
    u = fx * opt_gt[:, 0] / opt_gt[:, 2] + cx
    v = fy * opt_gt[:, 1] / opt_gt[:, 2] + cy
    xmin, xmax = int(np.floor(u.min())), int(np.ceil(u.max()))
    ymin, ymax = int(np.floor(v.min())), int(np.ceil(v.max()))

    depth = np.zeros((IMAGE_H, IMAGE_W), dtype=np.float32)
    ui, vi = np.round(u).astype(int), np.round(v).astype(int)
    for i in np.argsort(opt_gt[:, 2]):  # nearest surface wins per pixel
        if 0 <= ui[i] < IMAGE_W and 0 <= vi[i] < IMAGE_H:
            depth[vi[i], ui[i]] = opt_gt[i, 2]
    mask = depth > 0
    roi = depth[ymin:ymax + 1, xmin:xmax + 1]
    coverage = float((roi > 0).sum() / roi.size)

    return {
        "depth": depth,
        "mask": mask,
        "bbox": (xmin, ymin, xmax, ymax),
        "coverage": coverage,
        "z0": z0,
        "table_normal": n,
        "table_offset": off,
        "gt_axis_mid": gt_axis_mid,
        "T_pb": T_pb,
        "T_pelvis_opt": T_pelvis_opt,
        "T_opt_pelvis": T_opt_pelvis,
        "rng": np.random.default_rng(seed),
    }


def centroid_error_mm(pts_body: np.ndarray, T_pb: np.ndarray, gt_axis_mid: np.ndarray) -> Dict[str, float]:
    """Return centroid in pelvis and errors vs the bottle axis midpoint."""
    pts_pelvis = (T_pb[:3, :3] @ pts_body.T).T + T_pb[:3, 3]
    c = pts_pelvis.mean(axis=0)
    return {
        "n": int(len(pts_pelvis)),
        "centre_x": float(c[0]),
        "centre_y": float(c[1]),
        "centre_z": float(c[2]),
        "xy_err_mm": float(np.linalg.norm(c[:2] - gt_axis_mid[:2]) * 1000),
        "d3_err_mm": float(np.linalg.norm(c - gt_axis_mid) * 1000),
    }


def run_cases(
    scene_path: Path = SCENE,
    urdf_path: Path = LOC_URDF,
    intrinsics: Tuple[float, float, float, float] = DEFAULT_INTRINSICS,
) -> Dict[str, List[Dict[str, object]]]:
    """Run the four offline degradation cases; return structured results."""
    s = synthetic_bottle_scene(scene_path, urdf_path, intrinsics)
    depth, mask, (xmin, ymin, xmax, ymax) = s["depth"], s["mask"], s["bbox"]  # type: ignore[misc]
    T_pb, gt, z0 = s["T_pb"], s["gt_axis_mid"], s["z0"]  # type: ignore[misc]
    n, off, rng = s["table_normal"], s["table_offset"], s["rng"]  # type: ignore[misc]
    cam_pos = s["T_pelvis_opt"][:3, 3]  # type: ignore[index]

    def evaluate(depth_map: np.ndarray, tag: str) -> Dict[str, object]:
        pts = backproject_roi(depth_map[ymin:ymax + 1, xmin:xmax + 1], xmin, ymin, intrinsics)
        return {"tag": tag, **centroid_error_mm(pts, T_pb, gt)}

    out: Dict[str, List[Dict[str, object]]] = {"ideal": [], "bias_dropout": [], "noise": [], "table_leak": []}

    # Case 1: ideal depth
    out["ideal"].append(evaluate(depth, "ideal + SOR"))

    # Case 2: transparent-PET systematic bias + 25% dropouts (I-30/I-31)
    for bias_mm in (-30, -20, 20, 30, 40):
        d = depth.copy()
        d[mask] = np.maximum(0.01, d[mask] + bias_mm / 1000.0)
        drop = rng.random(mask.sum()) < 0.25
        idx = np.where(mask)
        d[idx[0][drop], idx[1][drop]] = 0
        out["bias_dropout"].append(evaluate(d, f"bias={bias_mm:+d}mm + 25% dropouts"))

    # Case 3: random depth noise only
    for sigma_mm in (10, 20, 30):
        d = depth.copy()
        d[mask] = np.maximum(0.01, d[mask] + rng.normal(0, sigma_mm / 1000.0, mask.sum()))
        out["noise"].append(evaluate(d, f"sigma={sigma_mm}mm"))

    # Case 4: tabletop pixels leaking into an oversized bbox
    for frac in (0.1, 0.3, 0.5):
        d = depth.copy()
        roi = d[ymin:ymax + 1, xmin:xmax + 1]
        sel = (rng.random(roi.shape) < frac) & (roi == 0)
        for dv, du in zip(*np.where(sel)):
            u, v = du + xmin, dv + ymin
            ray_body = np.array([(u - intrinsics[2]) / intrinsics[0],
                                 -(v - intrinsics[3]) / intrinsics[1], -1.0])
            ray_pelvis = T_pb[:3, :3] @ ray_body
            t = (z0 - cam_pos[2]) / ray_pelvis[2]
            if t > 0:
                p = cam_pos + t * ray_pelvis
                d[v, u] = (s["T_opt_pelvis"][:3, :3] @ p + s["T_opt_pelvis"][:3, 3])[2]
        out["table_leak"].append(evaluate(d, f"{frac:.0%} of empty bbox filled with table"))
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--json", type=Path, help="write results as JSON")
    args = ap.parse_args(argv)
    results = run_cases()
    for group, rows in results.items():
        print(f"=== {group} ===")
        for r in rows:
            print(f"  {r['tag']:40s} n={r['n']:5d}  xy_err={r['xy_err_mm']:5.1f} mm  "
                  f"3D_err={r['d3_err_mm']:5.1f} mm")
    print("Reference: I-29 live gate requires bottle centre within 20 mm.")
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(results, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
