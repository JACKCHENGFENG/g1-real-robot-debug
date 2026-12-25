#!/usr/bin/env python3
"""Offline, reproducible evaluation: does adding the MID-360 LiDAR to the head
D435i improve bottle grasping?

Short answer from the numbers below: **no for the 8.5 cm low-grasp bottle
localisation**, but the LiDAR gives an independent, coarse consistency check
and is strong on the table plane.  This tool makes that claim reproducible.

Setup
-----
* Ground truth comes from the exact MuJoCo scene geometry (``mujoco_bottle`` /
  ``bottle_scene.json``), the same URDF->MJCF whose FK error is 0.0000 mm.
* The LiDAR scan is simulated by ``mujoco_lidar.scan_scene`` and then corrupted
  with the **official MID-360 1-sigma errors** (Livox spec: <=2 cm @10 m,
  <=3 cm @0.2 m, angular <0.15 deg).  We use 2.5 cm range sigma at the ~0.5 m
  bottle distance (conservative interpolation of the two spec points).
* Camera error uses **measured** figures from ``docs/incidents.md``:
  normal ``orange_cap`` bottle-centre error 0.5-0.7 mm (up to ~0.9 mm),
  table 0.9-1.5 mm / 0.17-0.20 deg; degraded ``body_known_radius`` fallback
  (orange cap missed / arm occlusion) 27-40 mm bias (I-30/I-31).

Because the LiDAR cannot see colour, it cannot anchor on the orange cap; it fits
a circle to the ``bottle_body`` points in the plane perpendicular to the tilted
bottle axis (a world-XY circle fit would be biased by the 4-degree tilt).
Because the bottle is at 0.50-0.62 m (inside MID-360's 0.1-1 m
"low-reflectivity / thin / transparent targets not guaranteed" zone) and is
transparent PET, real returns are likely *worse* than this geometry-level
simulation, so these numbers are optimistic for the LiDAR.

Usage
-----
    python3 tools/grasp_fusion_eval.py
    python3 tools/grasp_fusion_eval.py --trials 800 --json out/fusion_eval.json

This is a read-only offline analysis.  It never touches the real robot and is
not part of the grasp safety gate.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

WS = Path(__file__).resolve().parent.parent
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))

import mujoco_lidar as ml  # noqa: E402

#: Official Livox MID-360 spec (https://www.livoxtech.com/mid-360/specs).
MID360_RANGE_SIGMA_M = 0.025          # <=3 cm @0.2 m, <=2 cm @10 m -> ~2.5 cm @0.5 m
MID360_ANGULAR_SIGMA_DEG = 0.15       # <0.15 deg (1 sigma)
MID360_BLIND_ZONE_M = 0.10

#: Measured head D435i errors from docs/incidents.md (pelvis frame, bottle centre).
CAM_NORMAL_SIGMA_M = 0.0007           # 0.5-0.7 mm typical (I-18..I-23), ~0.9 mm worst
CAM_DEGRADED_BIAS_M = (0.027, 0.040)  # orange cap missed -> body_known_radius (I-30/I-31)

#: Project live scene gates (docs/incidents.md I-29/I-31).
GATE_BOTTLE_XY_M = 0.020              # 20 mm (I-29); tightened to 12 mm in some stages


def fit_circle_known_radius(pts: np.ndarray, radius: float) -> np.ndarray:
    """Algebraic circle fit with fixed radius: solve 2c.(p_i - p_0) = |p_i|^2-|p_0|^2.

    ``pts`` is (N, 3) or (N, 2); returns (2,) centre ``c`` in xy.  Pure numpy,
    no MuJoCo dependency.  Raises ValueError if fewer than 2 points.
    """
    p = np.asarray(pts, dtype=np.float64)[:, :2]
    if len(p) < 2:
        raise ValueError("need at least 2 points for a circle fit")
    A = 2.0 * (p[1:] - p[0])
    b = np.sum(p[1:] ** 2, axis=1) - np.sum(p[0] ** 2)
    return np.linalg.lstsq(A, b, rcond=None)[0]


def fit_bottle_axis_base(
    pts: np.ndarray, plane_n: np.ndarray, plane_d: float
) -> np.ndarray:
    """Fit a circle in the plane perpendicular to the (tilted) bottle axis and
    project its centre back onto the table plane -> bottle axis base (3,).

    The bottle axis follows the table normal (``bottle_scene.json``), so its
    cross-section is a circle only in the plane orthogonal to ``plane_n``, NOT
    in the world XY plane (where a 4-degree tilt makes it an ellipse whose
    centre drifts with height).  A free-radius fit also tolerates the few rays
    that hit the cylinder end caps instead of the side wall.  Uses no ground
    truth about the bottle centre -- only the known table plane.
    """
    n = np.asarray(plane_n, dtype=np.float64)
    n = n / np.linalg.norm(n)
    e1 = np.cross(n, [0.0, 1.0, 0.0])
    e1 = e1 / np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    u = np.column_stack([pts @ e1, pts @ e2])
    A = np.column_stack([2 * u[:, 0], 2 * u[:, 1], np.ones(len(u))])
    sol = np.linalg.lstsq(A, np.sum(u ** 2, axis=1), rcond=None)[0]
    c = sol[:2]
    return c[0] * e1 + c[1] * e2 + float(plane_d) * n


def fit_plane_up(pts: np.ndarray) -> tuple[np.ndarray, float]:
    """Least-squares plane n.p = d via SVD of centred points; n forced upward."""
    p = np.asarray(pts, dtype=np.float64)
    if len(p) < 3:
        raise ValueError("need at least 3 points for a plane fit")
    mean = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - mean)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    return n, float(n @ mean)


def plane_z_at(n: np.ndarray, d: float, xy: np.ndarray) -> float:
    """Height z on plane n.p = d at horizontal position ``xy``."""
    return float((d - n[0] * xy[0] - n[1] * xy[1]) / n[2])


def _noisy_points(
    xyz: np.ndarray,
    origin: np.ndarray,
    dirs: np.ndarray,
    rng: np.random.Generator,
    range_sigma: float,
    angular_sigma_deg: float,
) -> np.ndarray:
    """Apply MID-360 range (1-sigma) and angular jitter to hit points."""
    dist = np.linalg.norm(xyz - origin, axis=1)
    dr = rng.normal(0.0, range_sigma, size=len(dist))
    if angular_sigma_deg > 0.0:
        j = rng.normal(0.0, np.deg2rad(angular_sigma_deg), size=(len(dist), 3))
        j -= (np.sum(j * dirs, axis=1))[:, None] * dirs
        return origin + (dirs + j) * (dist + dr)[:, None]
    return origin + dirs * (dist + dr)[:, None]


def lidar_localisation_distribution(
    result: dict,
    trials: int = 400,
    range_sigma: float = MID360_RANGE_SIGMA_M,
    angular_sigma_deg: float = MID360_ANGULAR_SIGMA_DEG,
    seed: int = 20261225,
) -> dict:
    """Monte-Carlo bottle-centre / table-plane errors of the simulated LiDAR.

    Uses only geometry (no ``geom_name`` inside the estimator) to fit the
    bottle circle and the table plane; ``geom_name`` is used solely to select
    which rays belong to the bottle vs the table, mimicking a segmented scan.
    """
    rng = np.random.default_rng(seed)
    rays, keep, scene = result["rays"], result["keep"], result["scene"]
    origin = rays["origin"]
    xyz = rays["xyz_world"][keep]
    dirs = (xyz - origin) / np.linalg.norm(xyz - origin, axis=1)[:, None]
    names = rays["geom_name"][keep]
    bottle = scene["bottle"]
    table = scene["table"]
    true_xy = np.array(bottle["axis_base_xy"], dtype=np.float64)
    r_body = float(bottle["body_radius_m"])
    true_n = np.array(table["plane_normal"], dtype=np.float64)
    true_off = float(table["plane_offset"])
    true_z = plane_z_at(true_n, true_off, true_xy)

    is_bottle = np.array([n == "bottle_body" for n in names])
    is_table = np.array([n == "table_geom" for n in names])
    if is_bottle.sum() < 8 or is_table.sum() < 30:
        raise ValueError("simulated scan has too few bottle/table points")

    xy_err, n_err, z_err = [], [], []
    for _ in range(trials):
        p = _noisy_points(xyz, origin, dirs, rng, range_sigma, angular_sigma_deg)
        bp = p[is_bottle & (p[:, 2] > -0.04) & (p[:, 2] < 0.09)]
        tp = p[is_table]
        if len(tp) >= 30:
            n, d = fit_plane_up(tp)
            n_err.append(float(np.rad2deg(np.arccos(np.clip(n @ true_n, -1.0, 1.0)))))
            z_err.append(abs(plane_z_at(n, d, true_xy) - true_z))
        if len(bp) >= 8:
            # use the estimated table plane (not the true one) for realism
            base = fit_bottle_axis_base(bp, n if len(tp) >= 30 else true_n,
                                        d if len(tp) >= 30 else true_off)
            xy_err.append(float(np.linalg.norm(base[:2] - true_xy)))
    return {
        "trials": trials,
        "range_sigma_m": range_sigma,
        "angular_sigma_deg": angular_sigma_deg,
        "bottle_points": int(is_bottle.sum()),
        "table_points": int(is_table.sum()),
        "bottle_xy_err_m": np.asarray(xy_err),
        "table_normal_err_deg": np.asarray(n_err),
        "table_z_err_m": np.asarray(z_err),
        "true_bottle_xy": true_xy.tolist(),
        "true_z_at_bottle": true_z,
    }


def _summary(arr: np.ndarray, scale: float = 1.0) -> dict:
    return {
        "mean": round(float(arr.mean()) * scale, 3),
        "p50": round(float(np.percentile(arr, 50)) * scale, 3),
        "p95": round(float(np.percentile(arr, 95)) * scale, 3),
    }


def compare_strategies(
    lidar: dict,
    trials: int = 20000,
    cam_sigma: float = CAM_NORMAL_SIGMA_M,
    degraded_bias: tuple[float, float] = CAM_DEGRADED_BIAS_M,
    gate_tau_m: float = 0.035,
    seed: int = 7,
) -> dict:
    """Compare precision-weighted fusion vs LiDAR consistency gate on normal /
    degraded camera frames.  Returns errors in mm and detection percentages."""
    rng = np.random.default_rng(seed)
    true_xy = np.array(lidar["true_bottle_xy"], dtype=np.float64)
    # bootstrap lidar xy error vectors (magnitudes from MC, random directions)
    err_mag = lidar["bottle_xy_err_m"]
    ang = rng.uniform(0.0, 2.0 * np.pi, size=trials)
    sampled_mag = err_mag[rng.integers(0, len(err_mag), size=trials)]
    lid = true_xy + np.stack(
        [sampled_mag * np.cos(ang), sampled_mag * np.sin(ang)],
        axis=1,
    )
    cam_ok = true_xy + rng.normal(0.0, cam_sigma, size=(trials, 2))
    bias = rng.uniform(*degraded_bias, size=trials)
    bang = rng.uniform(0.0, 2.0 * np.pi, size=trials)
    cam_bad = true_xy + np.stack([bias * np.cos(bang), bias * np.sin(bang)], axis=1) \
        + rng.normal(0.0, cam_sigma, size=(trials, 2))

    lid_sigma = float(lidar["bottle_xy_err_m"].mean())
    w_c, w_l = 1.0 / cam_sigma ** 2, 1.0 / lid_sigma ** 2
    fused_ok = (w_c * cam_ok + w_l * lid) / (w_c + w_l)
    fused_bad = (w_c * cam_bad + w_l * lid) / (w_c + w_l)

    def err_mm(est: np.ndarray) -> np.ndarray:
        return np.linalg.norm(est - true_xy, axis=1) * 1000.0

    gate_rows = []
    for tau_mm in (25, 30, 35, 40, 45):
        tau = tau_mm / 1000.0
        diff_ok = np.linalg.norm(cam_ok - lid, axis=1)
        diff_bad = np.linalg.norm(cam_bad - lid, axis=1)
        gate_rows.append({
            "tau_mm": tau_mm,
            "normal_false_alarm_pct": round(float((diff_ok > tau).mean()) * 100, 2),
            "degraded_detect_pct": round(float((diff_bad > tau).mean()) * 100, 1),
        })

    tau = gate_tau_m
    accept_ok = np.linalg.norm(cam_ok - lid, axis=1) <= tau
    accept_bad = np.linalg.norm(cam_bad - lid, axis=1) <= tau
    e_cam_ok, e_cam_bad, e_lid = err_mm(cam_ok), err_mm(cam_bad), err_mm(lid)
    fallback_ok = np.where(accept_ok, e_cam_ok, e_lid)
    fallback_bad = np.where(accept_bad, e_cam_bad, e_lid)

    return {
        "trials": trials,
        "camera_weight_share": round(float(w_c / (w_c + w_l)), 6),
        "weighted_fusion": {
            "normal": {"camera_only_mm": _summary(e_cam_ok), "fused_mm": _summary(err_mm(fused_ok))},
            "degraded": {"camera_only_mm": _summary(e_cam_bad), "fused_mm": _summary(err_mm(fused_bad))},
        },
        "consistency_gate": gate_rows,
        "gate_with_lidar_fallback": {
            "tau_mm": round(tau * 1000, 1),
            "normal": {
                "err_mm": _summary(fallback_ok),
                "fallback_rate_pct": round(float((~accept_ok).mean()) * 100, 2),
            },
            "degraded": {
                "err_mm": _summary(fallback_bad),
                "fallback_rate_pct": round(float((~accept_bad).mean()) * 100, 1),
            },
        },
        "gate_bottle_xy_m": GATE_BOTTLE_XY_M,
    }


def evaluate(
    n_az: int = 720,
    n_el: int = 20,
    mc_trials: int = 400,
    strategy_trials: int = 20000,
    seed: int = 20261225,
) -> dict:
    """Run the full offline evaluation and return a JSON-serialisable report."""
    res = ml.scan_scene(n_az=n_az, n_el=n_el, apply_self_filter=True)
    lidar = lidar_localisation_distribution(res, trials=mc_trials, seed=seed)
    strategies = compare_strategies(lidar, trials=strategy_trials)
    return {
        "scene": res["scene"]["bottle"]["axis_base_xy"],
        "lidar_origin_world": res["rays"]["origin"].tolist(),
        "lidar_bottle_distance_m": round(float(np.linalg.norm(
            res["rays"]["xyz_world"][res["keep"]][
                np.array([n.startswith("bottle_") for n in res["rays"]["geom_name"][res["keep"]]])
            ] - res["rays"]["origin"], axis=1
        ).mean()), 4),
        "geom_counts": res["geom_counts"],
        "lidar_localisation": {
            "bottle_xy_err_mm": _summary(lidar["bottle_xy_err_m"], 1000.0),
            "table_normal_err_deg": _summary(lidar["table_normal_err_deg"]),
            "table_z_err_mm": _summary(lidar["table_z_err_m"], 1000.0),
            "trials": mc_trials,
            "range_sigma_m": lidar["range_sigma_m"],
            "angular_sigma_deg": lidar["angular_sigma_deg"],
        },
        "strategies": strategies,
        "caveats": [
            "geometry-level raycast: no intensity, transparent-PET reflection loss, "
            "non-repetitive scan accumulation, motion distortion or IMU; a few rays "
            "hit the cylinder end caps, so even zero-noise circle fit has ~2 mm bias",
            "bottle at 0.50-0.62 m lies inside MID-360's 0.1-1 m zone where the "
            "datasheet does not guarantee thin/transparent/low-reflectivity targets; "
            "real LiDAR bottle returns are likely worse than simulated",
            "camera degraded bias 27-40 mm is from docs/incidents.md I-30/I-31, "
            "but the project already gates on orange_cap so most such frames are "
            "rejected by the camera's own consistency check",
            "offline analysis only; not part of the grasp safety gate",
        ],
    }


def format_report(rep: dict) -> str:
    wf = rep["strategies"]["weighted_fusion"]
    lines = [
        "=== LiDAR + D435i grasp localisation: offline evaluation ===",
        f"bottle true xy: {rep['scene']}, lidar origin: {rep['lidar_origin_world']}",
        f"mean bottle distance from lidar: {rep['lidar_bottle_distance_m']} m",
        f"simulated kept points: {rep['geom_counts']}",
        "",
        "[1] LiDAR alone (MID-360 official 1-sigma noise, geometry-only estimators):",
        f"  bottle xy error : mean {rep['lidar_localisation']['bottle_xy_err_mm']['mean']:5.1f} mm "
        f"p95 {rep['lidar_localisation']['bottle_xy_err_mm']['p95']:5.1f} mm",
        f"  table normal err: mean {rep['lidar_localisation']['table_normal_err_deg']['mean']:.2f} deg "
        f"p95 {rep['lidar_localisation']['table_normal_err_deg']['p95']:.2f} deg",
        f"  table z@bot err : mean {rep['lidar_localisation']['table_z_err_mm']['mean']:5.1f} mm "
        f"p95 {rep['lidar_localisation']['table_z_err_mm']['p95']:5.1f} mm",
        "",
        "[2] Precision-weighted fusion (camera trusted at 0.7 mm):",
        f"  camera weight share: {rep['strategies']['camera_weight_share']*100:.4f}%",
    ]
    for case in ("normal", "degraded"):
        c = wf[case]["camera_only_mm"]["mean"]
        f = wf[case]["fused_mm"]["mean"]
        lines.append(f"  {case:8s} camera: {c:5.2f} mm -> fused: {f:5.2f} mm")
    lines.append("")
    lines.append("[3] LiDAR as independent consistency gate (|cam - lid| > tau -> flag):")
    for row in rep["strategies"]["consistency_gate"]:
        lines.append(f"  tau={row['tau_mm']:2d} mm: normal false-alarm {row['normal_false_alarm_pct']:5.2f}% "
                     f"| degraded detect {row['degraded_detect_pct']:5.1f}%")
    fb = rep["strategies"]["gate_with_lidar_fallback"]
    lines.append("")
    lines.append(f"[4] Gate (tau={fb['tau_mm']} mm) + fallback to LiDAR on reject:")
    for case in ("normal", "degraded"):
        d = fb[case]
        lines.append(f"  {case:8s}: mean err {d['err_mm']['mean']:5.1f} mm "
                     f"p95 {d['err_mm']['p95']:5.1f} mm "
                     f"(fallback {d['fallback_rate_pct']:.1f}%)")
    lines.append(f"  project live bottle-xy gate: <= {rep['strategies']['gate_bottle_xy_m']*1000:.0f} mm "
                 "(I-29); LiDAR fallback alone cannot pass it")
    lines.append("")
    lines.append("VERDICT: LiDAR does NOT improve 8.5 cm fine bottle localisation; "
                 "it is strong on the table plane and useful only as a coarse "
                 "independent consistency check / for SLAM & navigation.")
    return "\n".join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--az", type=int, default=720)
    ap.add_argument("--el", type=int, default=20)
    ap.add_argument("--mc-trials", type=int, default=400)
    ap.add_argument("--strategy-trials", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=20261225)
    ap.add_argument("--json", type=Path, help="write full JSON report here")
    args = ap.parse_args(argv)

    rep = evaluate(
        n_az=args.az, n_el=args.el, mc_trials=args.mc_trials,
        strategy_trials=args.strategy_trials, seed=args.seed,
    )
    print(format_report(rep))
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(rep, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print("wrote", args.json)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
