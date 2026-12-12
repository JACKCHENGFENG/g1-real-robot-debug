#!/usr/bin/env python3
"""Minimal full-window viewer for the G1 camera topics.

RViz shows an Image display in a small dock panel, and rqt_image_view is not
installed on this machine, so this is the "just look at the camera" window.

    python3 tools/camera_viewer.py
    python3 tools/camera_viewer.py /camera/head/image_raw
    python3 tools/camera_viewer.py --fullscreen

Keys: F toggles fullscreen, Q or Esc quits.

The subscription is Best Effort on purpose: g1_camera publishes with
SensorDataQoS, and a Reliable subscriber gets "offering incompatible QoS" and
never receives a frame.

Needs the same ROS environment as the publisher, e.g.

    export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces>
        <NetworkInterface name="wlp0s20f3"/></Interfaces></General></Domain></CycloneDDS>'
    export ROS_DOMAIN_ID=42
"""

from __future__ import annotations

import sys
import time

import rclpy
from PyQt5 import QtCore, QtGui, QtWidgets
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

DEFAULT_TOPIC = "/camera/head/image_raw"
FORMATS = {"bgr8": QtGui.QImage.Format_BGR888, "rgb8": QtGui.QImage.Format_RGB888}


class Viewer(QtWidgets.QWidget):
    def __init__(self, node: Node, topic: str, fullscreen: bool = False):
        super().__init__()
        self.image: QtGui.QImage | None = None
        self._stamp = (0, 0)
        self._scaled: QtGui.QImage | None = None
        self._scaled_key: tuple | None = None
        self._painted_stamp = (0, 0)
        self.text = "waiting for frames"
        self.frames = 0
        self.t0 = time.monotonic()
        self.fps = 0.0
        self.closed = False

        self.setWindowTitle(f"G1 camera - {topic}")
        self.setStyleSheet("background: #1e2228;")
        self.resize(960, 720)
        if fullscreen:
            self.showFullScreen()

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Image, topic, self._on_image, qos)
        self.node = node

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(15)

    def _on_image(self, msg: Image) -> None:
        fmt = FORMATS.get(msg.encoding)
        if fmt is None:
            self.text = f"unsupported encoding {msg.encoding}"
            return
        # Keep a reference: QImage does not copy the buffer.
        self._buf = bytes(msg.data)
        self.image = QtGui.QImage(self._buf, msg.width, msg.height, msg.step, fmt)
        self._stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.frames += 1
        age = time.time() - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.text = (
            f"{msg.width}x{msg.height} {msg.encoding} | {self.fps:.1f} fps | "
            f"frame {msg.header.frame_id} | age {age * 1000:.0f} ms"
        )

    def _tick(self) -> None:
        now = time.monotonic()
        changed = False
        if now - self.t0 >= 1.0:
            self.fps = self.frames / (now - self.t0)
            self.frames, self.t0 = 0, now
            changed = True
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if self._stamp != self._painted_stamp or changed:
            self.update()

    def paintEvent(self, _event) -> None:
        p = QtGui.QPainter(self)
        p.fillRect(self.rect(), self.palette().window())
        if self.image is not None:
            key = (self.width(), self.height(), self._stamp)
            if key != self._scaled_key:
                # Scaling 640x480 up every 15 ms is the expensive part of this
                # window; only redo it when the frame or the window changed.
                self._scaled = self.image.scaled(
                    self.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation
                )
                self._scaled_key = key
            scaled = self._scaled
            p.drawImage(
                (self.width() - scaled.width()) // 2,
                (self.height() - scaled.height()) // 2,
                scaled,
            )
        else:
            p.setPen(QtGui.QColor("#8b949e"))
            p.drawText(self.rect(), QtCore.Qt.AlignCenter, "waiting for frames")
        p.setPen(QtGui.QColor("#c9d1d9"))
        p.drawText(8, self.height() - 8, self.text)
        self._painted_stamp = self._stamp

    def keyPressEvent(self, event) -> None:
        key = event.key()
        if key in (QtCore.Qt.Key_Q, QtCore.Qt.Key_Escape):
            self.closed = True
            self.close()
        elif key == QtCore.Qt.Key_F:
            self.showNormal() if self.isFullScreen() else self.showFullScreen()

    def closeEvent(self, event) -> None:
        self.closed = True
        super().closeEvent(event)


def main(argv: list[str]) -> int:
    args = [a for a in argv[1:] if a != "--fullscreen"]
    topic = args[0] if args else DEFAULT_TOPIC

    rclpy.init()
    node = Node("camera_viewer")
    app = QtWidgets.QApplication(sys.argv[:1])
    view = Viewer(node, topic, fullscreen="--fullscreen" in sys.argv[1:])
    view.show()
    app.exec_()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
