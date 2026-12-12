"""A tiny, dependency-free monitor for the teleop process.

Deliberately built on ``http.server`` so it can run on the robot's onboard
computer, inside the simulator container, or on a laptop without installing
Flask/websockets. It exposes three things:

``GET /``       an HTML page that polls ``/state`` and draws joint bars
``GET /state``  the latest snapshot as JSON
``GET /health`` ``{"ok": true}`` for supervisors and smoke tests

The server never writes to the robot; it is read-only telemetry.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, Optional

LOGGER = logging.getLogger(__name__)

SnapshotSource = Callable[[], Dict[str, Any]]

_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>G1 teleop monitor</title>
<style>
  :root { color-scheme: dark; }
  body { font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
         background:#11151c; color:#d7dce3; margin:0; padding:24px; }
  h1 { font-size:16px; font-weight:600; margin:0 0 4px; letter-spacing:.04em; }
  .meta { color:#7f8b9c; font-size:12px; margin-bottom:20px; }
  .bar { display:grid; grid-template-columns:180px 1fr 64px 64px;
         gap:8px; align-items:center; font-size:11px; margin:3px 0; }
  .track { position:relative; height:12px; background:#1c222c; border-radius:2px; }
  .zero { position:absolute; left:50%; top:0; bottom:0; width:1px; background:#2f3946; }
  .cmd, .meas { position:absolute; top:1px; bottom:1px; border-radius:1px; }
  .cmd { background:#3d7dff; }
  .meas { background:#f0a020; opacity:.75; }
  .num { color:#8f9aa8; text-align:right; }
  .legend { margin-bottom:14px; font-size:11px; color:#7f8b9c; }
  .sw { display:inline-block; width:10px; height:10px; border-radius:2px;
        margin:0 4px 0 12px; vertical-align:middle; }
</style>
</head>
<body>
<h1>G1 TELEOP MONITOR</h1>
<div class="meta" id="meta">connecting…</div>
<div class="legend">
  <span class="sw" style="background:#3d7dff"></span>command
  <span class="sw" style="background:#f0a020"></span>measured
</div>
<div id="bars"></div>
<script>
const NAMES = __NAMES__;
const LIMITS = __LIMITS__;
let built = false;

function build() {
  const bars = document.getElementById('bars');
  bars.innerHTML = '';
  NAMES.forEach((n, i) => {
    const row = document.createElement('div');
    row.className = 'bar';
    row.innerHTML = `<span>${n}</span>
      <span class="track"><span class="zero"></span>
        <span class="cmd" id="c${i}"></span>
        <span class="meas" id="m${i}"></span></span>
      <span class="num" id="cv${i}"></span>
      <span class="num" id="mv${i}"></span>`;
    bars.appendChild(row);
  });
  built = true;
}

function place(el, value, lo, hi) {
  const span = hi - lo || 1;
  const frac = Math.max(0, Math.min(1, (value - lo) / span));
  el.style.left = (frac * 100) + '%';
  el.style.width = '2px';
}

function render(s) {
  if (!built) build();
  document.getElementById('meta').textContent =
    `phase ${s.phase || '-'} | t ${(s.t ?? 0).toFixed(2)}s | ` +
    `ticks ${s.ticks ?? 0} | rate ${s.rate_hz ?? 0}Hz | ` +
    `${s.transport}@${s.interface} | err ${(s.max_abs_error ?? 0).toFixed(3)}rad | ` +
    `age ${(s.state_age ?? 0).toFixed(2)}s`;
  (s.q_cmd || []).forEach((v, i) => {
    const lo = LIMITS.lower[i], hi = LIMITS.upper[i];
    const c = document.getElementById('c' + i);
    if (c) place(c, v, lo, hi);
    const cv = document.getElementById('cv' + i);
    if (cv) cv.textContent = v.toFixed(2);
    if (s.q_meas) {
      const m = document.getElementById('m' + i);
      if (m) place(m, s.q_meas[i], lo, hi);
      const mv = document.getElementById('mv' + i);
      if (mv) mv.textContent = s.q_meas[i].toFixed(2);
    }
  });
}

async function tick() {
  try {
    const r = await fetch('state', { cache: 'no-store' });
    render(await r.json());
  } catch (e) {
    document.getElementById('meta').textContent = 'disconnected: ' + e;
  }
}
setInterval(tick, 200);
tick();
</script>
</body>
</html>
"""


def render_page(names: Any, limits: Dict[str, Any]) -> str:
    """Fill the static page template with joint names and limits.

    ``str.replace`` rather than ``%`` formatting: the page contains literal
    percent signs in its CSS and JS, which ``%``-formatting would choke on.
    """
    return (
        _PAGE.replace("__NAMES__", json.dumps(names))
        .replace("__LIMITS__", json.dumps(limits))
    )


class _Handler(BaseHTTPRequestHandler):
    server_version = "G1TeleopViewer/1.0"

    def log_message(self, fmt: str, *args: Any) -> None:  # noqa: A003
        # Route through logging instead of stderr noise on every poll.
        LOGGER.debug("viewer: " + fmt, *args)

    def _send(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self) -> None:  # noqa: N802
        server: "ViewerServer" = self.server.owner  # type: ignore[attr-defined]
        path = self.path.split("?", 1)[0].rstrip("/") or "/"
        if path == "/":
            snap = server.snapshot()
            html = render_page(
                snap.get("joint_names", []),
                snap.get("limits", {"lower": [], "upper": []}),
            )
            self._send(200, html.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/state":
            body = json.dumps(server.snapshot(), default=_json_default).encode("utf-8")
            self._send(200, body, "application/json")
        elif path == "/health":
            self._send(200, b'{"ok": true}', "application/json")
        else:
            self._send(404, b'{"error": "not found"}', "application/json")


def _json_default(value: Any) -> Any:
    # numpy scalars/arrays occasionally leak into the snapshot dict.
    if hasattr(value, "tolist"):
        return value.tolist()
    if hasattr(value, "item"):
        return value.item()
    return str(value)


class ViewerServer:
    """Background HTTP server exposing the latest telemetry snapshot."""

    def __init__(
        self,
        port: int = 8765,
        host: str = "127.0.0.1",
        source: Optional[SnapshotSource] = None,
    ) -> None:
        self.port = int(port)
        self.host = host
        self._source = source
        self._latest: Dict[str, Any] = {
            "joint_names": [],
            "limits": {"lower": [], "upper": []},
        }
        self._lock = threading.Lock()
        self._httpd: Optional[ThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self.started_at: Optional[float] = None
        self.requests_served = 0

    # -- lifecycle ---------------------------------------------------------

    def start(self) -> None:
        if self._httpd is not None:
            return
        httpd = ThreadingHTTPServer((self.host, self.port), _Handler)
        httpd.daemon_threads = True
        httpd.owner = self  # type: ignore[attr-defined]
        self._httpd = httpd
        self._thread = threading.Thread(
            target=httpd.serve_forever, name="g1-viewer", daemon=True
        )
        self._thread.start()
        self.started_at = time.time()
        LOGGER.info("viewer serving http://%s:%d", self.host, self.port)

    def stop(self, timeout: float = 2.0) -> None:
        httpd, self._httpd = self._httpd, None
        if httpd is not None:
            httpd.shutdown()
            httpd.server_close()
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=timeout)
        LOGGER.info("viewer stopped, %d requests served", self.requests_served)

    @property
    def url(self) -> str:
        return f"http://{self.host}:{self.port}"

    # -- data --------------------------------------------------------------

    def update(self, snapshot: Dict[str, Any]) -> None:
        """Push a new snapshot (used when there is no ``source`` callable)."""
        with self._lock:
            self._latest = dict(snapshot)
            self.requests_served += 1

    def snapshot(self) -> Dict[str, Any]:
        if self._source is not None:
            try:
                return self._source()
            except Exception:  # pragma: no cover - a broken source must not kill the server
                LOGGER.debug("snapshot source failed", exc_info=True)
        with self._lock:
            return dict(self._latest)
