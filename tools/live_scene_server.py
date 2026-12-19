#!/usr/bin/env python3
"""Read-only live RGB-D scene HTTP service for supervised robot motion.

Runs **on the G1** where the D435i is attached.  It keeps a RealSense pipeline
open and answers ``GET /scene?waist=YAW,ROLL,PITCH&frames=2`` with the same
table/bottle measurement that ``tools/measure_scene.py`` produces, using the
robot's current waist joints for the pelvis->camera transform.  A companion
check in ``g1_moveit.runtime_guard`` compares this live measurement with the
scene embedded in the staged plan and stops if the table or bottle moved.

The service only reads the camera.  It never opens /arm_sdk and it does not
drive the robot.  The camera must be free of the video hub while it runs::

    # on the robot, with video_hub_pc4 disabled
    /usr/bin/python3 /home/unitree/live_scene_server.py \
        --host 192.168.123.164 --port 8765

Then from the control PC::

    curl 'http://192.168.123.164:8765/scene?waist=0,0,0&frames=2'
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import threading
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

# NumPy/OpenBLAS otherwise spawns worker threads for the many tiny
# matrix-vector products in the RANSAC plane fit.  On this Jetson the
# multithreaded path occasionally spun for ~9 s, which tripped the 5 s
# live-scene client timeout even though the camera was healthy.  This must be
# set before NumPy is imported; it applies only to this service process.
for _thread_env in (
    "OPENBLAS_NUM_THREADS",
    "OMP_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
):
    os.environ[_thread_env] = "1"

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import measure_scene as ms  # noqa: E402

DEFAULT_SERIAL = "243122075771"
COLOR_WIDTH = 640
COLOR_HEIGHT = 480
SERVICE_NAME = "g1-live-scene"
PROTOCOL_VERSION = 2
SERVICE_VERSION = "2"
SERVICE_FILES = ("live_scene_server.py", "measure_scene.py")
SERVICE_STARTED_AT = datetime.now().astimezone().isoformat(timespec="seconds")


def _file_sha256(path: Path) -> str | None:
    try:
        return hashlib.sha256(path.read_bytes()).hexdigest()
    except OSError:
        return None


def _service_code() -> dict:
    files = {
        "live_scene_server.py": Path(__file__),
        "measure_scene.py": Path(ms.__file__),
    }
    return {name: _file_sha256(files[name]) for name in SERVICE_FILES}


_SERVICE_CODE = _service_code()


def service_metadata() -> dict:
    """The identity block included in /health and /scene responses."""
    return {
        "service": SERVICE_NAME,
        "protocol_version": PROTOCOL_VERSION,
        "service_version": SERVICE_VERSION,
        "service_started_at": SERVICE_STARTED_AT,
        "code": dict(_SERVICE_CODE),
    }


class CameraService:
    """Persistent RealSense pipeline with a locked one-snapshot-at-a-time API."""

    def __init__(self, serial: str | None = None, settle_frames: int = 30,
                 known_radius: float | None = None):
        import pyrealsense2 as rs

        self._rs = rs
        self._serial = serial
        self._known_radius = known_radius
        self._lock = threading.Lock()
        self._pipeline = rs.pipeline()
        config = rs.config()
        if serial:
            config.enable_device(serial)
        config.enable_stream(rs.stream.color, COLOR_WIDTH, COLOR_HEIGHT,
                             rs.format.bgr8, 30)
        config.enable_stream(rs.stream.depth, COLOR_WIDTH, COLOR_HEIGHT,
                             rs.format.z16, 30)
        self._profile = self._pipeline.start(config)
        self._align = rs.align(rs.stream.color)
        try:
            for _ in range(settle_frames):
                self._align.process(self._pipeline.wait_for_frames())
            intr = self._profile.get_stream(
                rs.stream.color
            ).as_video_stream_profile().get_intrinsics()
            self._intrinsics = (intr.fx, intr.fy, intr.ppx, intr.ppy)
            self._depth_scale = float(
                self._profile.get_device().first_depth_sensor().get_depth_scale()
            )
        except Exception:
            self._pipeline.stop()
            raise
        self._closed = False

    def close(self) -> None:
        with self._lock:
            if not self._closed:
                self._pipeline.stop()
                self._closed = True

    def snapshot(self, waist, frames: int, hint=None) -> dict:
        if len(waist) != 3:
            raise ValueError("waist must contain yaw, roll, pitch")
        if not (1 <= frames <= 5):
            raise ValueError("frames must be between 1 and 5")
        with self._lock:
            if self._closed:
                raise RuntimeError("camera service is closed")
            depths = []
            colour = None
            for _ in range(frames):
                frameset = self._align.process(self._pipeline.wait_for_frames())
                depths.append(np.asanyarray(frameset.get_depth_frame().get_data()))
                colour = np.asanyarray(frameset.get_color_frame().get_data())
            depth = (np.median(np.stack(depths), axis=0).astype(np.float32)
                     * self._depth_scale)
            transform = ms.pelvis_to_optical(*[float(v) for v in waist])
            try:
                result = ms.measure(
                    depth, colour, self._intrinsics, transform,
                    object_hint=hint, known_radius=self._known_radius,
                )
            except SystemExit as exc:
                # measure_scene reports no-plane/no-object with SystemExit; a
                # measurement failure must not tear down the HTTP service.
                raise RuntimeError(f"scene measurement failed: {exc}") from exc

        table = result["table"]
        obj = result["object"]
        return {
            "ok": True,
            "measured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            "waist": [float(v) for v in waist],
            "frames": int(frames),
            "points": int(result["points"]),
            "table": {
                "plane_normal": table["normal"],
                "plane_offset": table["offset"],
                "z_at_origin": table["z_at_origin"],
                "x_min": table["x_min"],
                "x_max": table["x_max"],
                "y_min": table["y_min"],
                "y_max": table["y_max"],
            },
            "bottle": {
                "axis_base_xy": obj.get("axis_base_xy", obj["axis_point"][:2]),
                "axis_base_xy_free": obj.get(
                    "axis_base_xy_free", obj["axis_point_free"][:2]
                ),
                "axis_base_xy_body": obj.get("axis_base_xy_body"),
                "axis_source": obj.get("axis_source"),
                "body_radius_m": obj["known_radius_m"],
                "cap_top_h_m": obj["height"],
                "top_z_m": obj["top_z"],
                "radius_m": obj["radius"],
            },
        }


def _parse_waist(raw: str) -> list[float]:
    parts = [p for p in raw.split(",") if p.strip()]
    if len(parts) != 3:
        raise ValueError("waist must be YAW,ROLL,PITCH")
    return [float(p) for p in parts]


def _parse_hint(raw: str) -> tuple[float, float, float]:
    parts = [p for p in raw.split(",") if p.strip()]
    if len(parts) != 3:
        raise ValueError("hint must be X,Y,RADIUS")
    x, y, radius = (float(p) for p in parts)
    if radius <= 0.0:
        raise ValueError("hint radius must be positive")
    return x, y, radius


def make_handler(camera: CameraService):
    class Handler(BaseHTTPRequestHandler):
        server_version = "G1LiveScene/1.0"

        def log_message(self, fmt, *args):
            # Keep the service quiet; the controller logs what it needs.
            return

        def _send(self, status: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802 - BaseHTTPRequestHandler API
            parsed = urlparse(self.path)
            if parsed.path == "/health":
                self._send(200, {"ok": True, **service_metadata()})
                return
            if parsed.path != "/scene":
                self._send(404, {"ok": False, "error": "unknown path"})
                return
            query = parse_qs(parsed.query)
            try:
                waist = _parse_waist(query.get("waist", ["0,0,0"])[0])
                frames = int(query.get("frames", ["2"])[0])
                hint = None
                if "hint" in query:
                    hint = _parse_hint(query["hint"][0])
                result = camera.snapshot(waist, frames, hint=hint)
            except (ValueError, TypeError, RuntimeError) as exc:
                self._send(400, {"ok": False, "error": str(exc)})
                return
            except Exception as exc:  # camera/USB error: keep server alive
                self._send(503, {"ok": False, "error": f"{type(exc).__name__}: {exc}"})
                return
            result = dict(result)
            result.update(service_metadata())
            self._send(200, result)

        def do_POST(self):  # noqa: N802 - BaseHTTPRequestHandler API
            """Stop this camera-only helper after a supervised run.

            This endpoint only closes the read-only scene service.  It cannot
            move the robot or change /arm_sdk.  It exists so the controller can
            release the D435i without needing an interactive SSH session.
            """
            parsed = urlparse(self.path)
            if parsed.path != "/shutdown":
                self._send(404, {"ok": False, "error": "unknown path"})
                return
            self._send(200, {"ok": True, "closing": True})
            threading.Thread(target=self.server.shutdown, daemon=True).start()

    return Handler


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("--host", default="192.168.123.164")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--serial", default=DEFAULT_SERIAL)
    ap.add_argument("--settle-frames", type=int, default=30)
    ap.add_argument("--known-radius", type=float, default=0.0332,
                    help="known bottle body radius (default: current 66.4 mm bottle)")
    args = ap.parse_args(argv)

    camera = CameraService(serial=args.serial, settle_frames=args.settle_frames,
                           known_radius=args.known_radius)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(camera))
    print(f"live scene service on http://{args.host}:{args.port}/scene", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        camera.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
