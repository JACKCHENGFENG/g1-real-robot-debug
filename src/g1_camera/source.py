"""ZMQ side of the bridge: talk to Unitree's ``teleimager`` service.

The protocol is small and was taken from the official client shipped with
``teleimager`` (``src/teleimager/image_client.py``), not guessed:

* **Configuration** -- ZMQ ``REQ``/``REP`` on port 60000. The client sends the
  literal payload ``b"GET_DATA"`` and receives a JSON document mapping camera
  names (``head_camera``, ``left_wrist_camera``, ``right_wrist_camera``) to
  their settings, including the ZMQ port each one publishes on.
* **Video** -- ZMQ ``PUB``/``SUB``. Every message is a *single* frame
  containing one complete JPEG. There is no multipart envelope and no
  metadata part, which is the one thing most hand-written bridges get wrong:
  ``recv_multipart`` would return a single part anyway, but treating part 0
  as JSON would fail.

Ports are therefore never hard-coded here; they come from the config reply
when the service is reachable and from our own YAML otherwise.
"""

from __future__ import annotations

import json
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import zmq

#: Port of teleimager's configuration REP socket on the robot.
DEFAULT_CONFIG_PORT = 60000

#: Payload the service expects before it will answer. Literal string.
CONFIG_REQUEST = b"GET_DATA"

#: Keys teleimager uses for the three cameras it can serve.
CAMERA_KEYS = ("head_camera", "left_wrist_camera", "right_wrist_camera")


@dataclass
class CameraSpec:
    """One stream we know how to subscribe to."""

    name: str  #: short name used in topic and frame ids, e.g. "head"
    zmq_port: int
    width: int = 640
    height: int = 480
    fps: float = 30.0
    binocular: bool = False
    enabled: bool = True

    @property
    def frame_id(self) -> str:
        return f"camera_{self.name}_optical_frame"


def fetch_camera_config(
    host: str,
    port: int = DEFAULT_CONFIG_PORT,
    timeout: float = 1.0,
    context: Optional[zmq.Context] = None,
) -> Optional[dict]:
    """Ask teleimager for its camera configuration.

    Returns the parsed JSON document, or ``None`` when the service is not
    reachable within ``timeout`` seconds. ``None`` is not an error: the node
    falls back to its local YAML so the topic layout can be inspected while
    the robot is off.
    """
    own_context = context is None
    ctx = context or zmq.Context()
    socket = ctx.socket(zmq.REQ)
    socket.setsockopt(zmq.LINGER, 0)
    try:
        socket.connect(f"tcp://{host}:{port}")
        socket.send(CONFIG_REQUEST)
        poller = zmq.Poller()
        poller.register(socket, zmq.POLLIN)
        if not dict(poller.poll(timeout=int(timeout * 1000))):
            return None
        raw = socket.recv()
        try:
            return json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return None
    except zmq.ZMQError:
        return None
    finally:
        socket.close()
        if own_context:
            ctx.term()


def specs_from_config(
    config: Optional[dict],
    defaults: Optional[Dict[str, CameraSpec]] = None,
) -> List[CameraSpec]:
    """Turn a teleimager config document into :class:`CameraSpec` objects.

    ``defaults`` supplies entries for cameras the service did not mention (or
    when ``config`` is ``None``); the service values win when both exist.
    """
    specs: Dict[str, CameraSpec] = dict(defaults or {})

    for key in CAMERA_KEYS:
        entry = (config or {}).get(key)
        if not isinstance(entry, dict):
            continue
        name = key[: -len("_camera")]
        shape = entry.get("image_shape") or []
        height = int(shape[0]) if len(shape) == 2 else specs.get(name, CameraSpec(name, 0)).height
        width = int(shape[1]) if len(shape) == 2 else specs.get(name, CameraSpec(name, 0)).width
        specs[name] = CameraSpec(
            name=name,
            zmq_port=int(entry.get("zmq_port") or 0),
            width=width,
            height=height,
            fps=float(entry.get("fps") or 30.0),
            binocular=bool(entry.get("binocular", False)),
            enabled=bool(entry.get("enable_zmq", False)),
        )

    ordered = [specs[key[: -len("_camera")]] for key in CAMERA_KEYS if key[: -len("_camera")] in specs]
    return [spec for spec in ordered if spec.zmq_port > 0]


@dataclass
class SubscriberStats:
    received: int = 0
    dropped: int = 0
    last_frame_at: float = 0.0
    fps: float = 0.0
    _window: list = field(default_factory=list, repr=False)


class JpegSubscriber:
    """Background SUB socket that keeps only the most recent JPEG frame.

    A camera at 30 Hz must never build a backlog: if the consumer (our ROS
    timer, or a slow JPEG decode) falls behind, the right behaviour is to skip
    frames, not to publish them 500 ms late. So the reader thread overwrites a
    single slot and the consumer takes whatever is there.
    """

    def __init__(self, host: str, port: int, name: str = "camera") -> None:
        if port <= 0:
            raise ValueError(f"{name}: invalid ZMQ port {port}")
        self.host = host
        self.port = port
        self.name = name
        self.stats = SubscriberStats()

        self._context = zmq.Context()
        self._socket: Optional[zmq.Socket] = None
        self._lock = threading.Lock()
        self._frame: Optional[bytes] = None
        self._frame_seq = 0
        self._consumed_seq = 0
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._ready = threading.Event()

    # -- lifecycle ---------------------------------------------------------
    def start(self, timeout: float = 2.0) -> bool:
        """Start the reader thread; returns False if the socket never bound."""
        self._running = True
        self._thread = threading.Thread(target=self._run, name=f"zmq-{self.name}", daemon=True)
        self._thread.start()
        return self._ready.wait(timeout)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        self._context.term()

    # -- consumer API ------------------------------------------------------
    def latest(self) -> Optional[bytes]:
        """Most recent JPEG bytes, or ``None`` if nothing new arrived.

        Also counts a dropped frame each time the consumer skips a sequence
        number, which is the only honest way to tell "the link is slow" from
        "nobody is publishing".
        """
        with self._lock:
            if self._frame is None or self._frame_seq == self._consumed_seq:
                return None
            if self._frame_seq > self._consumed_seq + 1:
                self.stats.dropped += self._frame_seq - self._consumed_seq - 1
            self._consumed_seq = self._frame_seq
            return self._frame

    def peek_age(self) -> float:
        """Seconds since the newest frame arrived (``inf`` if none yet)."""
        if not self.stats.last_frame_at:
            return float("inf")
        return time.monotonic() - self.stats.last_frame_at

    # -- reader ------------------------------------------------------------
    def _run(self) -> None:
        socket = self._context.socket(zmq.SUB)
        socket.setsockopt(zmq.RCVHWM, 1)  # keep only the latest message
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt_string(zmq.SUBSCRIBE, "")
        socket.connect(f"tcp://{self.host}:{self.port}")
        self._socket = socket
        self._ready.set()

        poller = zmq.Poller()
        poller.register(socket, zmq.POLLIN)

        while self._running:
            try:
                if not dict(poller.poll(timeout=100)):
                    continue
                data = socket.recv(zmq.NOBLOCK)
            except zmq.Again:
                continue
            except zmq.ZMQError:
                if self._running:
                    continue
                break

            now = time.monotonic()
            with self._lock:
                self._frame = data
                self._frame_seq += 1
                self.stats.received += 1
                self.stats.last_frame_at = now
            self._update_fps(now)


    def _update_fps(self, now: float) -> None:
        window = self.stats._window
        window.append(now)
        cutoff = now - 2.0
        while window and window[0] < cutoff:
            window.pop(0)
        if len(window) > 1:
            self.stats.fps = (len(window) - 1) / (window[-1] - window[0])
