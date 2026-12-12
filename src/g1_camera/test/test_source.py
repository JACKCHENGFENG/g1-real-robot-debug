"""ZMQ protocol tests.

These run entirely on loopback with throwaway sockets, so they exercise the
real wire behaviour (including the slow-joiner problem a fake would hide)
without needing the robot.
"""

from __future__ import annotations

import json
import threading
import time

import numpy as np
import pytest
import zmq

from g1_camera import source


# ---------------------------------------------------------------------------
# Helpers: loopback teleimager stand-ins
# ---------------------------------------------------------------------------

def _endpoint_port(socket: zmq.Socket) -> int:
    return int(socket.getsockopt(zmq.LAST_ENDPOINT).decode().rsplit(":", 1)[1])


@pytest.fixture
def config_server():
    """A REP socket that answers one GET_DATA request with ``payload``."""

    def start(payload: dict):
        context = zmq.Context()
        socket = context.socket(zmq.REP)
        socket.setsockopt(zmq.RCVTIMEO, 5000)
        socket.bind("tcp://127.0.0.1:*")
        port = _endpoint_port(socket)
        received = {}

        def serve():
            try:
                received["request"] = socket.recv()
                socket.send(json.dumps(payload).encode("utf-8"))
            finally:
                socket.close()
                context.term()

        thread = threading.Thread(target=serve, daemon=True)
        thread.start()

        def cleanup():
            thread.join(timeout=2.0)

        return port, received, cleanup

    return start


def _free_port() -> int:
    """A port that was just bound and released, so nothing is listening."""
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    socket.bind("tcp://127.0.0.1:*")
    port = _endpoint_port(socket)
    socket.close()
    context.term()
    return port


def _jpeg(fill: int, size=(24, 32)) -> bytes:
    image = np.full((size[0], size[1], 3), fill, dtype=np.uint8)
    import cv2

    ok, buffer = cv2.imencode(".jpg", image)
    assert ok
    return buffer.tobytes()


# ---------------------------------------------------------------------------
# specs_from_config
# ---------------------------------------------------------------------------

def test_specs_come_from_the_remote_document_in_camera_order():
    config = {
        "head_camera": {
            "zmq_port": 55555,
            "image_shape": [480, 1280],
            "binocular": True,
            "fps": 30,
            "enable_zmq": True,
        },
        "left_wrist_camera": {
            "zmq_port": 55556,
            "image_shape": [480, 640],
            "binocular": False,
            "fps": 30,
            "enable_zmq": True,
        },
        "right_wrist_camera": {
            "zmq_port": 55557,
            "image_shape": [480, 640],
            "binocular": False,
            "fps": 30,
            "enable_zmq": False,
        },
    }
    specs = source.specs_from_config(config)
    assert [spec.name for spec in specs] == ["head", "left_wrist", "right_wrist"]
    head = specs[0]
    assert (head.zmq_port, head.width, head.height) == (55555, 1280, 480)
    assert head.binocular is True
    assert specs[2].enabled is False


def test_specs_fall_back_to_defaults_when_the_service_is_silent():
    defaults = {"head": source.CameraSpec("head", 55555, 1280, 480, binocular=True)}
    specs = source.specs_from_config(None, defaults)
    assert len(specs) == 1
    assert specs[0].zmq_port == 55555


def test_specs_ignore_cameras_without_a_usable_port():
    config = {"head_camera": {"zmq_port": 0, "image_shape": [480, 1280], "enable_zmq": True}}
    assert source.specs_from_config(config) == []


def test_spec_frame_id_is_derived_from_the_name():
    assert source.CameraSpec("head", 55555).frame_id == "camera_head_optical_frame"


# ---------------------------------------------------------------------------
# fetch_camera_config
# ---------------------------------------------------------------------------

def test_fetch_sends_get_data_and_parses_the_reply(config_server):
    port, received, cleanup = config_server({"head_camera": {"zmq_port": 55555}})
    try:
        config = source.fetch_camera_config("127.0.0.1", port, timeout=2.0)
    finally:
        cleanup()
    assert config == {"head_camera": {"zmq_port": 55555}}
    assert received["request"] == b"GET_DATA"


def test_fetch_returns_none_when_nothing_is_listening():
    port = _free_port()
    assert source.fetch_camera_config("127.0.0.1", port, timeout=0.3) is None


def test_fetch_returns_none_on_a_non_json_reply():
    context = zmq.Context()
    socket = context.socket(zmq.REP)
    socket.bind("tcp://127.0.0.1:*")
    port = _endpoint_port(socket)

    def serve():
        socket.recv()
        socket.send(b"\xff\xfe not json")
        socket.close()
        context.term()

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    try:
        assert source.fetch_camera_config("127.0.0.1", port, timeout=2.0) is None
    finally:
        thread.join(timeout=2.0)


# ---------------------------------------------------------------------------
# JpegSubscriber
# ---------------------------------------------------------------------------

@pytest.fixture
def publisher():
    context = zmq.Context()
    socket = context.socket(zmq.PUB)
    socket.bind("tcp://127.0.0.1:*")
    port = _endpoint_port(socket)
    yield socket, port
    socket.close()
    context.term()


def _await_first_frame(subscriber, socket, payload, timeout=5.0) -> bytes:
    """Publish until the subscription is live -- PUB silently drops early sends."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        socket.send(payload)
        got = subscriber.latest()
        if got is not None:
            return got
        time.sleep(0.02)
    raise AssertionError("subscriber never received a frame")


def test_subscriber_receives_the_published_jpeg(publisher):
    socket, port = publisher
    payload = _jpeg(64)
    subscriber = source.JpegSubscriber("127.0.0.1", port, name="head")
    assert subscriber.start()
    try:
        assert _await_first_frame(subscriber, socket, payload) == payload
    finally:
        subscriber.stop()


def test_latest_returns_each_frame_only_once(publisher):
    socket, port = publisher
    subscriber = source.JpegSubscriber("127.0.0.1", port, name="head")
    assert subscriber.start()
    try:
        _await_first_frame(subscriber, socket, _jpeg(64))
        assert subscriber.latest() is None, "a frame must not be delivered twice"
    finally:
        subscriber.stop()


def test_peek_age_is_infinite_before_any_frame_and_finite_after(publisher):
    socket, port = publisher
    subscriber = source.JpegSubscriber("127.0.0.1", port, name="head")
    assert subscriber.start()
    try:
        assert subscriber.peek_age() == float("inf")
        _await_first_frame(subscriber, socket, _jpeg(64))
        assert subscriber.peek_age() < 5.0
    finally:
        subscriber.stop()


def test_subscriber_counts_received_frames(publisher):
    socket, port = publisher
    subscriber = source.JpegSubscriber("127.0.0.1", port, name="head")
    assert subscriber.start()
    try:
        _await_first_frame(subscriber, socket, _jpeg(64))
        deadline = time.monotonic() + 2.0
        while subscriber.stats.received < 2 and time.monotonic() < deadline:
            socket.send(_jpeg(64))
            time.sleep(0.02)
        assert subscriber.stats.received >= 2
    finally:
        subscriber.stop()


def test_subscriber_rejects_a_bad_port():
    with pytest.raises(ValueError, match="invalid ZMQ port"):
        source.JpegSubscriber("127.0.0.1", 0)


def test_subscriber_stops_cleanly_without_any_publisher():
    subscriber = source.JpegSubscriber("127.0.0.1", _free_port(), name="head")
    assert subscriber.start()
    subscriber.stop()
