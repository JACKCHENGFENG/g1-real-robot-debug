#!/usr/bin/env python3
"""Offline Livox MID-360 LiDAR simulation in the project's MuJoCo scene.

This is a **geometry-level** raycast sensor, not a photorealistic LiDAR model.
It fires rays from the ``mid360_link`` body of the *same* MJCF that
``tools/mujoco_bottle.py`` / ``tools/mujoco_play_staged.py`` use (URDF translated
by ``tools/urdf2mjcf.py``, FK verified to 0.0000 mm), then reuses the exact
filtering and statistics in ``src/g1_lidar/cloud.py`` so simulated and real
point clouds go through one code path.

    # one scan of the current measured bottle scene (default 360x10 rays)
    python3 tools/mujoco_lidar.py

    # denser scan, environment only (no self-scan), export diagnostics + PLY
    python3 tools/mujoco_lidar.py --az 720 --el 20 --env-only \
        --json out/lidar.json --ply out/lidar.ply

    # publish a synthetic PointCloud2 on /livox/lidar for the g1_lidar node
    # (ROS 2 Humble only; OFFLINE USE ONLY -- never run alongside the real driver)
    python3 tools/mujoco_lidar.py --ros --rate 10

Conventions
-----------
* Rays are cast in the **LiDAR body frame**, matching ``src/g1_lidar/cloud.py``:
  origin at ``mid360_link``, +X forward, +Z up in the LiDAR's own frame.  The
  URDF mounts ``mid360_link`` upside down (``rpy=(pi, 0.0511, 0)`` relative to
  ``torso_link``), so the MID-360's -7..+52 deg elevation actually points
  downward/forward toward the table -- which is why ``bottle_body`` and
  ``table_geom`` appear in the scan.
* ``xyz_lidar`` is in that LiDAR body frame and feeds ``cloud.self_filter_mask``
  directly; ``xyz_world`` is in the MuJoCo world frame.
* MID-360 nominal FOV: 360 deg azimuth x 59 deg elevation (-7..+52 deg).
  The ray grid here is a uniform approximation of the non-repetitive scan,
  **not** the real time-accumulating pattern.
* MuJoCo collision groups from ``urdf2mjcf.py``: 0 = env (table/bottle),
  1 = visual, 3 = body/hand.  ``geomgroup`` selects which groups can be hit.

Known model caveat
------------------
The URDF ``head_link`` has a coarse solid box collision geom that encloses
``mid360_link``.  Left enabled, 100% of rays hit it at 2.5-7.8 cm and the
``g1_lidar`` self-filter wipes the cloud to zero.  By default this module
passes ``bodyexclude=head_link`` so the head shell does not mask the scene;
use ``--include-head`` to reproduce the real self-scan geometry instead.

What this does NOT simulate: intensity/reflectivity, range noise, non-repetitive
scan accumulation, motion distortion, the built-in IMU, or multipath.  It is
for algorithm development, self-filter tuning, and offline data-flow testing of
``g1_lidar`` -- never for the grasp safety gate.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Iterable, Optional, Sequence

import numpy as np

WS = Path(__file__).resolve().parent.parent
if str(WS / "tools") not in sys.path:
    sys.path.insert(0, str(WS / "tools"))
if str(WS / "src") not in sys.path:
    sys.path.insert(0, str(WS / "src"))

import mujoco  # noqa: E402
import mujoco_bottle as mb  # noqa: E402
from g1_lidar import cloud  # noqa: E402

#: MID-360 nominal field of view (degrees).
MID360_AZIMUTH_DEG = 360.0
MID360_EL_MIN_DEG = -7.0
MID360_EL_MAX_DEG = 52.0
MID360_SITE_BODY = "mid360_link"
HEAD_BODY = "head_link"

DEFAULT_CUTOFF_M = 10.0
DEFAULT_N_AZ = 360
DEFAULT_N_EL = 10
ALL_GROUPS = (1, 1, 1, 1, 1, 1)
ENV_ONLY_GROUPS = (1, 0, 0, 0, 0, 0)

#: PointXYZRTLT layout published by ``livox_ros_driver2`` with ``xfer_format=0``.
POINTXYZRTLT_FIELDS: tuple[dict, ...] = (
    {"name": "x", "offset": 0, "datatype": 7, "count": 1},
    {"name": "y", "offset": 4, "datatype": 7, "count": 1},
    {"name": "z", "offset": 8, "datatype": 7, "count": 1},
    {"name": "intensity", "offset": 12, "datatype": 7, "count": 1},
    {"name": "tag", "offset": 16, "datatype": 2, "count": 1},
    {"name": "line", "offset": 17, "datatype": 2, "count": 1},
    {"name": "timestamp", "offset": 24, "datatype": 6, "count": 1},
)
POINTXYZRTLT_STEP = 32


def _unit_dirs_from_angles(az: np.ndarray, el: np.ndarray) -> np.ndarray:
    """Spherical (azimuth, elevation) in radians -> (M, 3) unit directions."""
    az_g, el_g = np.meshgrid(az, el)
    ce = np.cos(el_g).ravel()
    return np.stack(
        [ce * np.cos(az_g).ravel(), ce * np.sin(az_g).ravel(), np.sin(el_g).ravel()],
        axis=1,
    )


def scan_pattern(
    n_az: int = DEFAULT_N_AZ,
    n_el: int = DEFAULT_N_EL,
    el_min_deg: float = MID360_EL_MIN_DEG,
    el_max_deg: float = MID360_EL_MAX_DEG,
) -> np.ndarray:
    """(n_az * n_el, 3) unit ray directions in the LiDAR body frame.

    ``n_az`` rays cover 0..2*pi (endpoint excluded); ``n_el`` rays cover
    ``el_min_deg``..``el_max_deg`` inclusively.  Pure numpy, no MuJoCo needed.
    """
    n_az, n_el = int(n_az), int(n_el)
    if n_az < 1 or n_el < 1:
        raise ValueError("n_az and n_el must be >= 1")
    if not (-90.0 <= el_min_deg < el_max_deg <= 90.0):
        raise ValueError("elevation range must lie in [-90, 90] with min < max")
    az = np.linspace(0.0, 2.0 * math.pi, n_az, endpoint=False)
    el = np.deg2rad(np.linspace(el_min_deg, el_max_deg, n_el))
    return _unit_dirs_from_angles(az, el)


def lidar_pose(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str = MID360_SITE_BODY,
) -> tuple[np.ndarray, np.ndarray, int]:
    """Return ``(origin_world, rot_world_from_lidar, body_id)`` of the LiDAR."""
    bid = int(model.body(body_name).id)
    return (
        np.asarray(data.body(bid).xpos, dtype=np.float64).copy(),
        np.asarray(data.body(bid).xmat, dtype=np.float64).reshape(3, 3).copy(),
        bid,
    )


def _resolve_exclude(model: mujoco.MjModel, exclude_body: Optional[object]) -> int:
    if exclude_body is None or exclude_body == -1:
        return -1
    if isinstance(exclude_body, str):
        return int(model.body(exclude_body).id)
    return int(exclude_body)


def trace_rays(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    dirs_lidar: np.ndarray,
    exclude_body: Optional[object] = HEAD_BODY,
    geomgroup: Sequence[int] = ALL_GROUPS,
    cutoff: float = DEFAULT_CUTOFF_M,
    body_name: str = MID360_SITE_BODY,
) -> dict:
    """Cast rays from ``mid360_link`` via ``mujoco.mj_multiRay``.

    ``dirs_lidar`` is (M, 3) in the LiDAR body frame (does not have to be unit
    length; distances are scaled accordingly).  Returns a dict with:

    * ``xyz_lidar`` / ``xyz_world``: (M, 3) hit points; misses are ``+inf`` so
      ``cloud.range_mask`` drops them automatically.
    * ``dist``: (M,) hit distance in metres; ``+inf`` on a miss.
    * ``geom_id``: (M,) int32 MuJoCo geom id, -1 on a miss.
    * ``geom_name``: (M,) object array of geom names (``""`` if unnamed/miss).
    * ``hit``: (M,) bool; ``origin``, ``rot``, ``excluded_body``, ``elapsed_s``.

    The caller is responsible for calling ``mujoco.mj_forward`` so ``xpos`` and
    ``xmat`` reflect the current pose.
    """
    dirs = np.asarray(dirs_lidar, dtype=np.float64)
    if dirs.ndim != 2 or dirs.shape[1] != 3 or len(dirs) == 0:
        raise ValueError("dirs_lidar must be a non-empty (M, 3) array")
    if cutoff <= 0.0:
        raise ValueError("cutoff must be > 0")
    gg = np.asarray(geomgroup, dtype=np.uint8).reshape(6, 1)
    nray = len(dirs)

    origin, rot, _ = lidar_pose(model, data, body_name)
    dirs_world = dirs @ rot.T
    pnt = origin.reshape(3, 1)
    vec = np.ascontiguousarray(dirs_world.reshape(-1, 1), dtype=np.float64)
    geomid = np.zeros((nray, 1), dtype=np.int32)
    dist_ratio = np.zeros((nray, 1), dtype=np.float64)
    excluded = _resolve_exclude(model, exclude_body)

    t0 = time.perf_counter()
    mujoco.mj_multiRay(
        model, data, pnt, vec, gg, True, excluded,
        geomid, dist_ratio, None, nray, float(cutoff),
    )
    elapsed = time.perf_counter() - t0

    gid = geomid.ravel()
    dist = np.where(gid >= 0, np.linalg.norm(dirs_world, axis=1) * dist_ratio.ravel(), np.inf)
    hit = gid >= 0
    xyz_lidar = np.full((nray, 3), np.inf, dtype=np.float64)
    xyz_world = np.full((nray, 3), np.inf, dtype=np.float64)
    xyz_lidar[hit] = dirs[hit] * dist_ratio.ravel()[hit, None]
    xyz_world[hit] = origin + dirs_world[hit] * dist_ratio.ravel()[hit, None]
    names = np.array(
        [model.geom(int(g)).name or "" if g >= 0 else "" for g in gid],
        dtype=object,
    )
    return {
        "xyz_lidar": xyz_lidar,
        "xyz_world": xyz_world,
        "dist": dist,
        "geom_id": gid,
        "geom_name": names,
        "hit": hit,
        "origin": origin,
        "rot": rot,
        "excluded_body": excluded,
        "elapsed_s": elapsed,
    }


def scan_scene(
    scene_override: Optional[dict] = None,
    n_az: int = DEFAULT_N_AZ,
    n_el: int = DEFAULT_N_EL,
    el_min_deg: float = MID360_EL_MIN_DEG,
    el_max_deg: float = MID360_EL_MAX_DEG,
    exclude_body: Optional[object] = HEAD_BODY,
    geomgroup: Sequence[int] = ALL_GROUPS,
    cutoff: float = DEFAULT_CUTOFF_M,
    self_radius: float = cloud.DEFAULT_SELF_FILTER_RADIUS,
    self_z_half: float = cloud.DEFAULT_SELF_FILTER_Z,
    max_range: float = cloud.DEFAULT_MAX_RANGE,
    apply_self_filter: bool = True,
) -> dict:
    """Build the measured bottle scene, cast one MID-360 scan, filter & summarise.

    Reuses ``g1_lidar.cloud.filter_cloud`` / ``summarise_cloud`` so thresholds
    and diagnostics are identical to the real-node path.  ``apply_self_filter``
    can be turned off to inspect the raw self-scan cloud.
    """
    model, data, scene, _base, _q = mb.build_scene(scene_override)
    mujoco.mj_forward(model, data)
    dirs = scan_pattern(n_az, n_el, el_min_deg, el_max_deg)
    rays = trace_rays(model, data, dirs, exclude_body, geomgroup, cutoff)

    if apply_self_filter:
        keep, filter_stats = cloud.filter_cloud(
            rays["xyz_lidar"], self_radius, self_z_half, max_range=max_range
        )
    else:
        keep = rays["hit"] & cloud.range_mask(
            rays["xyz_lidar"], max_range=max_range
        )
        filter_stats = {"total": int(len(keep)), "kept": int(keep.sum())}
    summary = cloud.summarise_cloud(rays["xyz_lidar"][keep])
    kept_names = rays["geom_name"][keep]
    unique, counts = np.unique(kept_names, return_counts=True)
    geom_counts = {
        (str(name) or "(unnamed)"): int(cnt)
        for name, cnt in zip(unique, counts)
        if name
    }
    return {
        "model": model,
        "data": data,
        "scene": scene,
        "rays": rays,
        "keep": keep,
        "filter_stats": filter_stats,
        "summary": summary,
        "geom_counts": geom_counts,
        "params": {
            "n_az": int(n_az),
            "n_el": int(n_el),
            "el_min_deg": float(el_min_deg),
            "el_max_deg": float(el_max_deg),
            "geomgroup": list(geomgroup),
            "exclude_body": rays["excluded_body"],
            "cutoff_m": float(cutoff),
            "apply_self_filter": bool(apply_self_filter),
            "self_radius": float(self_radius),
            "self_z_half": float(self_z_half),
            "max_range": float(max_range),
        },
    }


def pack_pointxyzrtlt(
    xyz: np.ndarray,
    intensity: Optional[np.ndarray] = None,
    tag: int = 0,
    line: int = 0,
    timestamp: int = 0,
) -> bytes:
    """Pack ``(N, 3)`` xyz into a PointXYZRTLT ``PointCloud2.data`` buffer.

    Matches :data:`POINTXYZRTLT_FIELDS`, so ``g1_lidar.cloud.decode_points``
    and ``xyz_intensity`` can read it back unchanged.  A synthetic constant
    intensity is written only for pipeline testing -- MuJoCo does not model
    LiDAR reflectivity.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError("expected (N, 3) xyz")
    n = len(xyz)
    dt = np.dtype(
        {
            "names": ["x", "y", "z", "intensity", "tag", "line", "timestamp"],
            "formats": ["f4", "f4", "f4", "f4", "u1", "u1", "u8"],
            "offsets": [0, 4, 8, 12, 16, 17, 24],
            "itemsize": POINTXYZRTLT_STEP,
        }
    )
    rec = np.zeros(n, dtype=dt)
    rec["x"] = xyz[:, 0]
    rec["y"] = xyz[:, 1]
    rec["z"] = xyz[:, 2]
    if intensity is not None:
        rec["intensity"] = np.asarray(intensity, dtype=np.float32)
    rec["tag"] = int(tag)
    rec["line"] = int(line)
    rec["timestamp"] = int(timestamp)
    return rec.tobytes()


def to_ros_pointcloud2(
    xyz: np.ndarray,
    frame_id: str = "livox_frame",
    stamp: Optional[object] = None,
    intensity: Optional[np.ndarray] = None,
):
    """Wrap :func:`pack_pointxyzrtlt` in a ``sensor_msgs/PointCloud2``.

    Imports ``rclpy``/``sensor_msgs`` lazily so the rest of this module stays
    usable with no ROS installation.
    """
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Header

    msg = PointCloud2()
    msg.header = Header(frame_id=frame_id)
    if stamp is not None:
        msg.header.stamp = stamp
    msg.fields = [
        PointField(name=f["name"], offset=f["offset"], datatype=f["datatype"], count=f["count"])
        for f in POINTXYZRTLT_FIELDS
    ]
    msg.height = 1
    msg.width = len(xyz)
    msg.is_dense = False
    msg.is_bigendian = False
    msg.point_step = POINTXYZRTLT_STEP
    msg.row_step = POINTXYZRTLT_STEP * msg.width
    msg.data = pack_pointxyzrtlt(xyz, intensity)
    return msg


def write_ply(path: Path, xyz_world: np.ndarray) -> int:
    """Write finite world-frame points to a minimal ASCII PLY file."""
    pts = np.asarray(xyz_world, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as fh:
        fh.write("ply\nformat ascii 1.0\n")
        fh.write(f"element vertex {len(pts)}\n")
        fh.write("property float x\nproperty float y\nproperty float z\nend_header\n")
        for x, y, z in pts:
            fh.write(f"{x:.6f} {y:.6f} {z:.6f}\n")
    return len(pts)


def diagnostics(result: dict) -> dict:
    """Small JSON-serialisable summary (no raw point arrays)."""
    rays, summary = result["rays"], result["summary"]
    return {
        "params": result["params"],
        "lidar_origin_world": [float(v) for v in rays["origin"]],
        "rays": int(len(rays["hit"])),
        "hits": int(rays["hit"].sum()),
        "trace_ms": round(rays["elapsed_s"] * 1000.0, 2),
        "filter_stats": result["filter_stats"],
        "summary": summary,
        "geom_counts": result["geom_counts"],
        "caveats": [
            "geometry-level raycast only: no intensity, noise, motion distortion or IMU",
            "uniform ray grid approximates MID-360 FOV, not its non-repetitive pattern",
            "not part of the grasp safety gate; cannot replace D435i RGB-D for fine grasp",
        ],
    }


def _ros_publish_loop(result: dict, topic: str, rate_hz: float) -> int:
    """Publish the simulated scan on ``topic`` until interrupted (opt-in)."""
    import rclpy
    from rclpy.node import Node

    rclpy.init()
    node = Node("g1_mujoco_lidar_sim")
    pub = node.create_publisher(
        __import__("sensor_msgs.msg", fromlist=["PointCloud2"]).PointCloud2, topic, 10
    )
    xyz = result["rays"]["xyz_lidar"][result["keep"]]
    counter = {"n": 0, "stop": False}

    def _tick():
        counter["n"] += 1
        stamp = node.get_clock().now().to_msg()
        pub.publish(to_ros_pointcloud2(xyz, stamp=stamp, timestamp=counter["n"]))
        if counter["n"] % max(1, int(rate_hz)) == 0:
            node.get_logger().info(f"published {len(xyz)} sim points on {topic}")

    node.create_timer(1.0 / rate_hz, _tick)
    node.get_logger().warning(
        "OFFLINE-ONLY simulated LiDAR publisher; never run alongside the real "
        "livox_ros_driver2 on /livox/lidar"
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return counter["n"]


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--az", type=int, default=DEFAULT_N_AZ, help="azimuth rays (default 360)")
    ap.add_argument("--el", type=int, default=DEFAULT_N_EL, help="elevation rays (default 10)")
    ap.add_argument("--el-min", type=float, default=MID360_EL_MIN_DEG)
    ap.add_argument("--el-max", type=float, default=MID360_EL_MAX_DEG)
    ap.add_argument("--cutoff", type=float, default=DEFAULT_CUTOFF_M)
    ap.add_argument("--env-only", action="store_true",
                    help="only hit MuJoCo env group (table/bottle), no robot self-scan")
    ap.add_argument("--include-head", action="store_true",
                    help="do not exclude the coarse head_link collision box (reproduces self-scan)")
    ap.add_argument("--no-self-filter", action="store_true",
                    help="skip g1_lidar.cloud self-filter (inspect raw scan)")
    ap.add_argument("--self-radius", type=float, default=cloud.DEFAULT_SELF_FILTER_RADIUS)
    ap.add_argument("--self-z", type=float, default=cloud.DEFAULT_SELF_FILTER_Z)
    ap.add_argument("--json", type=Path, help="write JSON diagnostics here")
    ap.add_argument("--ply", type=Path, help="write kept world-frame points as ASCII PLY")
    ap.add_argument("--ros", action="store_true",
                    help="publish synthetic PointCloud2 on --topic (offline only)")
    ap.add_argument("--topic", default="/livox/lidar")
    ap.add_argument("--rate", type=float, default=10.0)
    args = ap.parse_args(argv)

    exclude = None if args.include_head else HEAD_BODY
    gg = ENV_ONLY_GROUPS if args.env_only else ALL_GROUPS
    result = scan_scene(
        n_az=args.az, n_el=args.el, el_min_deg=args.el_min, el_max_deg=args.el_max,
        exclude_body=exclude, geomgroup=gg, cutoff=args.cutoff,
        self_radius=args.self_radius, self_z_half=args.self_z,
        apply_self_filter=not args.no_self_filter,
    )
    diag = diagnostics(result)
    print(f"MID-360 sim: {diag['rays']} rays, {diag['hits']} hits, "
          f"{diag['trace_ms']} ms, lidar origin {diag['lidar_origin_world']}")
    print(f"kept {diag['filter_stats']['kept']}/{diag['filter_stats']['total']} "
          f"(self-filter={diag['params']['apply_self_filter']}, "
          f"exclude={diag['params']['exclude_body']}, groups={diag['params']['geomgroup']})")
    print("hit geoms:", diag["geom_counts"])
    print("summary:", diag["summary"])
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(diag, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print("wrote", args.json)
    if args.ply:
        n = write_ply(args.ply, result["rays"]["xyz_world"][result["keep"]])
        print(f"wrote {args.ply} ({n} points)")
    if args.ros:
        return 0 if _ros_publish_loop(result, args.topic, args.rate) >= 0 else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
