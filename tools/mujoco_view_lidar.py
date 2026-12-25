#!/usr/bin/env python3
"""Open the measured bottle scene in MuJoCo with the simulated MID-360 point cloud.

The point cloud comes from ``tools/mujoco_lidar.py`` (``mj_multiRay`` from the
``mid360_link`` body, filtered by ``g1_lidar/cloud.py``) and is injected as tiny
visual-only spheres so both the interactive viewer and offscreen renderer show
the exact same geometry:

    # interactive window (needs DISPLAY + MUJOCO_GL=glfw)
    DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py

    # offscreen still, no window
    MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py --no-window --still out/lidar.png

    # show the head self-scan that the g1_lidar self-filter drops (red dots)
    DISPLAY=:0 MUJOCO_GL=glfw python3 tools/mujoco_view_lidar.py --include-head --show-dropped

Colour key: cyan = table, orange = bottle, green = other env, purple = kept
robot points, red = dropped (self-scan / range).  Visual-only geoms
(``contype=0 conaffinity=0``) never affect physics -- this is a read-only
display, not part of the grasp gate.
"""

from __future__ import annotations

import argparse
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Optional, Sequence

import numpy as np

WS = Path(__file__).resolve().parent.parent
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402
from PIL import Image  # noqa: E402

import mujoco_bottle as mb  # noqa: E402
import mujoco_lidar as ml  # noqa: E402
from g1_lidar import cloud  # noqa: E402

#: rgba by hit category (kept points).
COLOURS = {
    "table": (0.05, 0.75, 0.95, 1.0),
    "bottle": (1.00, 0.45, 0.05, 1.0),
    "env": (0.25, 0.90, 0.35, 1.0),
    "robot": (0.72, 0.25, 0.95, 1.0),
    "dropped": (0.95, 0.12, 0.12, 0.75),
}

VIEWS = {
    # (distance, azimuth deg, elevation deg, lookat)
    "wide": (1.35, 100.0, -12.0, (0.18, -0.02, 0.03)),
    "close": (0.55, 110.0, -10.0, (0.32, -0.02, 0.12)),
    "table": (0.90, 130.0, -22.0, (0.35, -0.02, 0.22)),
    "top": (1.10, 90.0, -65.0, (0.30, -0.02, 0.25)),
}


def _category(geom_name: object) -> str:
    name = str(geom_name or "")
    if name.startswith("table"):
        return "table"
    if name.startswith("bottle"):
        return "bottle"
    if name:
        return "env"
    return "robot"


def build_cloud_view(
    n_az: int = 360,
    n_el: int = 10,
    exclude_body: Optional[object] = ml.HEAD_BODY,
    geomgroup: Sequence[int] = ml.ALL_GROUPS,
    include_head: bool = False,
    show_dropped: bool = False,
    dot_size: float = 0.004,
    self_radius: float = cloud.DEFAULT_SELF_FILTER_RADIUS,
    self_z_half: float = cloud.DEFAULT_SELF_FILTER_Z,
):
    """Build model + data with the simulated cloud injected as visual spheres.

    Returns ``(model, data, info)`` where ``info`` holds the ray/filter stats.
    """
    base_model, data, _scene, _base, _q, mjcf = mb.build_scene(return_mjcf=True)
    mujoco.mj_forward(base_model, data)
    dirs = ml.scan_pattern(n_az, n_el)
    if include_head:
        exclude_body = -1
    rays = ml.trace_rays(
        base_model, data, dirs, exclude_body=exclude_body, geomgroup=geomgroup
    )
    keep, stats = cloud.filter_cloud(
        rays["xyz_lidar"], self_radius, self_z_half
    )
    xyz = rays["xyz_world"]
    names = rays["geom_name"]
    hit = rays["hit"]

    world = mjcf.find("worldbody")
    points = ET.SubElement(world, "body", {"name": "lidar_points"})
    counts = {k: 0 for k in COLOURS}
    drawn = 0
    for i in range(len(keep)):
        dropped = bool(hit[i] and not keep[i])
        if not keep[i] and not (dropped and show_dropped):
            continue
        cat = "dropped" if dropped else _category(names[i])
        rgba = COLOURS[cat]
        pos = xyz[i]
        if not np.isfinite(pos).all():
            continue
        size = dot_size * (0.65 if dropped else 1.0)
        ET.SubElement(points, "geom", {
            "type": "sphere",
            "size": f"{size:.5f}",
            "pos": " ".join(f"{v:.6f}" for v in pos),
            "rgba": " ".join(f"{v:.3f}" for v in rgba),
            "contype": "0",
            "conaffinity": "0",
            "group": "2",
        })
        counts[cat] += 1
        drawn += 1

    model = mujoco.MjModel.from_xml_string(ET.tostring(mjcf, encoding="unicode"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    info = {
        "rays": len(hit),
        "hits": int(hit.sum()),
        "filter": stats,
        "drawn": drawn,
        "by_colour": counts,
        "origin": [float(v) for v in rays["origin"]],
        "elapsed_s": rays["elapsed_s"],
    }
    return model, data, info


def render_still(model, data, out: Path, view: str, width: int, height: int,
                 cam: Optional[Sequence[float]] = None) -> Path:
    dist, az, el, lookat = VIEWS[view]
    if cam:
        dist, az, el = (float(v) for v in cam)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance, camera.azimuth, camera.elevation = dist, az, el
    camera.lookat[:] = lookat
    renderer = mujoco.Renderer(model, height, width)
    try:
        renderer.update_scene(data, camera)
        img = renderer.render()
    finally:
        renderer.close()
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img).save(out)
    return out


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--az", type=int, default=ml.DEFAULT_N_AZ)
    ap.add_argument("--el", type=int, default=ml.DEFAULT_N_EL)
    ap.add_argument("--env-only", action="store_true")
    ap.add_argument("--include-head", action="store_true",
                    help="keep head_link coarse box (reproduce real self-scan)")
    ap.add_argument("--show-dropped", action="store_true",
                    help="also show points removed by the g1_lidar self-filter (red)")
    ap.add_argument("--dot-size", type=float, default=0.004)
    ap.add_argument("--still", type=Path, help="save a rendered PNG here")
    ap.add_argument("--no-window", action="store_true", help="do not open the interactive viewer")
    ap.add_argument("--view", choices=tuple(VIEWS), default="wide")
    ap.add_argument("--cam", type=float, nargs=3, metavar=("DIST", "AZ", "EL"))
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=640)
    args = ap.parse_args(argv)

    model, data, info = build_cloud_view(
        n_az=args.az, n_el=args.el,
        geomgroup=ml.ENV_ONLY_GROUPS if args.env_only else ml.ALL_GROUPS,
        include_head=args.include_head, show_dropped=args.show_dropped,
        dot_size=args.dot_size,
    )
    print(f"MID-360 sim cloud: {info['rays']} rays, {info['hits']} hits, "
          f"kept {info['filter'].get('kept')}, drawn {info['drawn']} dot(s) "
          f"({info['elapsed_s']*1000:.1f} ms)")
    print("by colour:", {k: v for k, v in info["by_colour"].items() if v})
    print("colour key: cyan=table, orange=bottle, green=env, purple=kept robot, red=dropped")
    if args.still:
        out = render_still(model, data, args.still, args.view, args.width, args.height, args.cam)
        print("wrote", out)
    if args.no_window:
        return 0
    print("opening interactive MuJoCo viewer (close the window to exit) ...", flush=True)
    mujoco.viewer.launch(model, data)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
