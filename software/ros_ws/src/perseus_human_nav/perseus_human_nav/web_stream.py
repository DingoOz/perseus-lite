"""Lightweight stdlib HTTP MJPEG + telemetry viewer for headless Jetson operation."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import socket
import threading
import time

import cv2
import numpy as np

INDEX_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Perseus Lite - Human Nav Live View</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0f1318;
      --card: #181f27;
      --border: #2a3441;
      --text: #e8eef5;
      --muted: #93a4b8;
      --accent: #4fd1c5;
      --ok: #48bb78;
      --warn: #ecc94b;
      --danger: #f56565;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 16px;
      background: var(--bg);
      color: var(--text);
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 14px;
      flex-wrap: wrap;
      gap: 8px;
    }
    h1 { margin: 0; font-size: 1.2rem; }
    .badge {
      padding: 4px 10px;
      border-radius: 999px;
      font-weight: 600;
      font-size: 0.85rem;
      background: #24303e;
      border: 1px solid var(--border);
    }
    .grid {
      display: grid;
      grid-template-columns: minmax(320px, 1.55fr) minmax(300px, 1.15fr) minmax(250px, 0.9fr);
      gap: 14px;
      align-items: start;
    }
    @media (max-width: 1180px) { .grid { grid-template-columns: 1fr 1fr; } }
    @media (max-width: 780px) { .grid { grid-template-columns: 1fr; } }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 10px;
      padding: 12px;
    }
    .stream-wrap img {
      width: 100%;
      height: auto;
      display: block;
      border-radius: 6px;
      background: #000;
    }
    .map-head {
      display: flex;
      justify-content: space-between;
      align-items: center;
      margin-bottom: 8px;
    }
    .map-head select {
      background: #10161d;
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 2px 6px;
      font-size: 0.82rem;
    }
    #overhead-map {
      width: 100%;
      aspect-ratio: 1 / 1;
      display: block;
      border-radius: 8px;
      background: #0b1016;
      border: 1px solid #222b36;
    }
    .legend {
      display: flex;
      flex-wrap: wrap;
      gap: 10px;
      margin-top: 8px;
      font-size: 0.78rem;
      color: var(--muted);
    }
    .dot {
      display: inline-block;
      width: 9px;
      height: 9px;
      border-radius: 50%;
      margin-right: 4px;
      vertical-align: middle;
    }
    .kv {
      display: grid;
      grid-template-columns: 1fr auto;
      gap: 8px 12px;
      font-size: 0.92rem;
    }
    .k { color: var(--muted); }
    .v { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-weight: 600; }
    h2 { margin: 0 0 10px; font-size: 0.98rem; color: var(--accent); }
    table { width: 100%; border-collapse: collapse; font-size: 0.84rem; }
    td { padding: 4px 0; border-bottom: 1px solid #222b36; }
    td:first-child { font-weight: 600; color: var(--text); width: 42%; }
    td:last-child { color: var(--muted); }
    .links { margin-top: 10px; font-size: 0.82rem; color: var(--muted); }
    .links a { color: var(--accent); text-decoration: none; margin-right: 12px; }
  </style>
</head>
<body>
  <header>
    <h1>Perseus Lite &mdash; Human Nav (Logitech C920)</h1>
    <span id="drive-badge" class="badge">Connecting...</span>
  </header>
  <div class="grid">
    <div class="card stream-wrap">
      <img id="stream" src="/stream.mjpg" alt="Annotated live camera stream" />
      <div class="links">
        <a href="/stream.mjpg" target="_blank">Raw MJPEG</a>
        <a href="/snapshot.jpg" target="_blank">Snapshot JPEG</a>
        <a href="/status.json" target="_blank">Status JSON</a>
      </div>
    </div>
    <div class="card">
      <div class="map-head">
        <h2 style="margin:0;">Overhead Map (Lidar + Humans)</h2>
        <select id="map-range" aria-label="Map range">
          <option value="2.5">2.5 m</option>
          <option value="4.0" selected>4.0 m</option>
          <option value="6.0">6.0 m</option>
        </select>
      </div>
      <canvas id="overhead-map" width="420" height="420"></canvas>
      <div class="legend">
        <span><i class="dot" style="background:#38bdf8;"></i>Lidar</span>
        <span><i class="dot" style="background:#48bb78;"></i>Nearest Human</span>
        <span><i class="dot" style="background:#94a3b8;"></i>Other Human</span>
        <span><i class="dot" style="background:#f56565;"></i>Stop Zone</span>
        <span><i class="dot" style="background:#ecc94b;"></i>Slow Zone</span>
      </div>
    </div>
    <div style="display:flex; flex-direction:column; gap:14px;">
      <div class="card">
        <h2>Live Telemetry</h2>
        <div class="kv">
          <span class="k">Mode</span><span class="v" id="t-mode">--</span>
          <span class="k">Status</span><span class="v" id="t-status">--</span>
          <span class="k">Arm State</span><span class="v" id="t-arm">--</span>
          <span class="k">Active Signal</span><span class="v" id="t-cmd">--</span>
          <span class="k">Velocity (v / w)</span><span class="v" id="t-vel">--</span>
          <span class="k">Humans / Nearest</span><span class="v" id="t-human">--</span>
          <span class="k">Lidar Safety</span><span class="v" id="t-lidar">--</span>
        </div>
      </div>
      <div class="card">
        <h2>TC 3-21.60 Controls</h2>
        <table>
          <tr><td>Point at camera</td><td>Arm signals (0.6s)</td></tr>
          <tr><td>Thumb Up</td><td>MOVE OUT (forward)</td></tr>
          <tr><td>Point / Arm Left</td><td>FLANK LEFT (turn left)</td></tr>
          <tr><td>Point / Arm Right</td><td>FLANK RIGHT (turn right)</td></tr>
          <tr><td>Point Up / Wave</td><td>FILE / RALLY (follow human)</td></tr>
          <tr><td>Open Palm / Fist</td><td>HALT / FREEZE (immediate stop)</td></tr>
          <tr><td>Victory (V)</td><td>OBSERVE (hold)</td></tr>
        </table>
      </div>
    </div>
  </div>
  <script>
    const mapCanvas = document.getElementById('overhead-map');
    const mapCtx = mapCanvas.getContext('2d');
    const rangeSelect = document.getElementById('map-range');
    let lastData = null;

    function drawOverheadMap(d) {
      const W = mapCanvas.width;
      const H = mapCanvas.height;
      const cx = W / 2;
      const cy = H * 0.62;
      const maxRange = parseFloat(rangeSelect.value) || 4.0;
      const pxPerM = (H * 0.56) / maxRange;

      // Helper: robot base_link (+x forward = up, +y left = left) -> canvas (px, py)
      const toPx = (xFwd, yLeft) => [cx - yLeft * pxPerM, cy - xFwd * pxPerM];

      mapCtx.clearRect(0, 0, W, H);
      mapCtx.fillStyle = '#0b1016';
      mapCtx.fillRect(0, 0, W, H);

      // Range rings
      const step = maxRange <= 3.0 ? 0.5 : 1.0;
      mapCtx.strokeStyle = '#1e293b';
      mapCtx.lineWidth = 1;
      mapCtx.fillStyle = '#64748b';
      mapCtx.font = '11px ui-monospace, monospace';
      for (let r = step; r <= maxRange + 0.01; r += step) {
        mapCtx.beginPath();
        mapCtx.arc(cx, cy, r * pxPerM, 0, Math.PI * 2);
        mapCtx.stroke();
        mapCtx.fillText(`${r.toFixed(step < 1 ? 1 : 0)}m`, cx + 4, cy - r * pxPerM + 12);
      }

      // Crosshairs
      mapCtx.strokeStyle = '#17202e';
      mapCtx.beginPath();
      mapCtx.moveTo(cx, 8); mapCtx.lineTo(cx, H - 8);
      mapCtx.moveTo(8, cy); mapCtx.lineTo(W - 8, cy);
      mapCtx.stroke();

      const m = (d && d.map) ? d.map : {};
      const stopM = Number(m.safety_stop_m ?? 0.58);
      const slowM = Number(m.safety_slow_m ?? 0.85);
      const halfDeg = Number(m.safety_half_angle_deg ?? 25.0);
      const hfovDeg = Number(m.camera_hfov_deg ?? 62.2);
      const targetM = Number(m.follow_target_m ?? 1.4);

      // Camera FOV wedge (subtle)
      const camHalf = (hfovDeg * Math.PI / 180) / 2;
      mapCtx.fillStyle = 'rgba(79, 209, 197, 0.06)';
      mapCtx.beginPath();
      mapCtx.moveTo(cx, cy);
      mapCtx.arc(cx, cy, maxRange * pxPerM, -Math.PI / 2 - camHalf, -Math.PI / 2 + camHalf);
      mapCtx.closePath();
      mapCtx.fill();

      // Target follow standoff arc inside camera FOV
      mapCtx.strokeStyle = 'rgba(72, 187, 120, 0.35)';
      mapCtx.setLineDash([4, 4]);
      mapCtx.beginPath();
      mapCtx.arc(cx, cy, targetM * pxPerM, -Math.PI / 2 - camHalf, -Math.PI / 2 + camHalf);
      mapCtx.stroke();
      mapCtx.setLineDash([]);

      // Forward lidar slow & stop cones
      const safHalf = halfDeg * Math.PI / 180;
      mapCtx.fillStyle = 'rgba(236, 201, 75, 0.13)';
      mapCtx.beginPath();
      mapCtx.moveTo(cx, cy);
      mapCtx.arc(cx, cy, slowM * pxPerM, -Math.PI / 2 - safHalf, -Math.PI / 2 + safHalf);
      mapCtx.closePath();
      mapCtx.fill();

      mapCtx.fillStyle = 'rgba(245, 101, 101, 0.24)';
      mapCtx.beginPath();
      mapCtx.moveTo(cx, cy);
      mapCtx.arc(cx, cy, stopM * pxPerM, -Math.PI / 2 - safHalf, -Math.PI / 2 + safHalf);
      mapCtx.closePath();
      mapCtx.fill();

      // Lidar scan points
      const pts = Array.isArray(m.lidar_xy) ? m.lidar_xy : [];
      for (let i = 0; i < pts.length; i++) {
        const x = pts[i][0];
        const y = pts[i][1];
        const r = Math.hypot(x, y);
        const ang = Math.abs(Math.atan2(y, x));
        const inCone = x > 0 && ang <= safHalf;
        if (inCone && r <= stopM) {
          mapCtx.fillStyle = '#f56565';
        } else if (inCone && r <= slowM) {
          mapCtx.fillStyle = '#ecc94b';
        } else {
          mapCtx.fillStyle = '#38bdf8';
        }
        const [px, py] = toPx(x, y);
        mapCtx.fillRect(px - 1.5, py - 1.5, 3, 3);
      }

      // Detected humans
      const humans = Array.isArray(m.humans) ? m.humans : [];
      for (const h of humans) {
        const [px, py] = toPx(h.x, h.y);
        const isNear = !!h.nearest;
        if (isNear) {
          mapCtx.strokeStyle = 'rgba(72, 187, 120, 0.45)';
          mapCtx.lineWidth = 2;
          mapCtx.beginPath();
          mapCtx.arc(px, py, 12, 0, Math.PI * 2);
          mapCtx.stroke();
        }
        mapCtx.fillStyle = isNear ? '#48bb78' : '#94a3b8';
        mapCtx.beginPath();
        mapCtx.arc(px, py, isNear ? 6.5 : 5, 0, Math.PI * 2);
        mapCtx.fill();
        mapCtx.fillStyle = isNear ? '#bbf7d0' : '#cbd5e1';
        mapCtx.font = 'bold 11px ui-monospace, monospace';
        mapCtx.fillText(`${Number(h.dist).toFixed(1)}m`, px + 9, py + 4);
      }

      // Robot footprint (~0.40m x 0.38m) + heading arrow
      const rw = 0.38 * pxPerM;
      const rl = 0.44 * pxPerM;
      mapCtx.fillStyle = '#1e293b';
      mapCtx.strokeStyle = '#e2e8f0';
      mapCtx.lineWidth = 1.5;
      mapCtx.fillRect(cx - rw / 2, cy - rl / 2, rw, rl);
      mapCtx.strokeRect(cx - rw / 2, cy - rl / 2, rw, rl);

      // Forward arrow on robot
      mapCtx.strokeStyle = '#4fd1c5';
      mapCtx.lineWidth = 2;
      mapCtx.beginPath();
      mapCtx.moveTo(cx, cy);
      mapCtx.lineTo(cx, cy - rl / 2 - 8);
      mapCtx.stroke();

      // Commanded velocity vector
      if (d && (Math.abs(d.linear_x) > 0.01 || Math.abs(d.angular_z) > 0.01)) {
        const [vxPx, vyPx] = toPx(Number(d.linear_x) * 2.0, Number(d.angular_z) * 0.6);
        mapCtx.strokeStyle = '#facc15';
        mapCtx.lineWidth = 2.5;
        mapCtx.beginPath();
        mapCtx.moveTo(cx, cy);
        mapCtx.lineTo(vxPx, vyPx);
        mapCtx.stroke();
      }

      // Orientation hint
      mapCtx.fillStyle = '#64748b';
      mapCtx.font = '11px ui-monospace, monospace';
      mapCtx.fillText('FWD (+X)', cx - 26, 16);
      if (pts.length === 0) {
        mapCtx.fillStyle = '#94a3b8';
        mapCtx.fillText('No /scan_filtered data', 10, H - 10);
      }
    }

    rangeSelect.addEventListener('change', () => { if (lastData) drawOverheadMap(lastData); });

    async function poll() {
      try {
        const res = await fetch('/status.json', { cache: 'no-store' });
        const d = await res.json();
        lastData = d;
        const badge = document.getElementById('drive-badge');
        badge.textContent = d.enable_cmd_vel ? 'LIVE DRIVE (/human_vel)' : 'DRY-RUN (wheels off)';
        badge.style.borderColor = d.enable_cmd_vel ? '#48bb78' : '#ecc94b';
        badge.style.color = d.enable_cmd_vel ? '#48bb78' : '#ecc94b';
        document.getElementById('t-mode').textContent = d.mode ?? '--';
        document.getElementById('t-status').textContent = d.status ?? '--';
        document.getElementById('t-arm').textContent = d.arm_state ?? '--';
        document.getElementById('t-cmd').textContent = d.active_command ?? '--';
        const vx = Number(d.linear_x ?? 0).toFixed(2);
        const wz = Number(d.angular_z ?? 0).toFixed(2);
        document.getElementById('t-vel').textContent = `${vx} m/s / ${wz} rad/s`;
        const dist = d.nearest_distance_m != null ? `~${Number(d.nearest_distance_m).toFixed(1)}m` : '--';
        document.getElementById('t-human').textContent = `${d.humans_detected ?? 0} (${dist})`;
        const ldist = d.lidar_min_range_m != null ? `${Number(d.lidar_min_range_m).toFixed(2)}m` : '--';
        document.getElementById('t-lidar').textContent = `${d.lidar_status ?? '--'} (${ldist})`;
        drawOverheadMap(d);
      } catch (e) {
        document.getElementById('drive-badge').textContent = 'Disconnected';
      }
    }
    setInterval(poll, 200);
    poll();
  </script>
</body>
</html>
"""


def get_local_ip_addresses() -> list[str]:
    """Return non-loopback IPv4 addresses for display in startup logs."""
    ips: list[str] = []
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(('8.8.8.8', 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith('127.'):
                ips.append(ip)
    except OSError:
        pass
    return ips or ['127.0.0.1']


class MjpegStreamServer:
    """Thread-safe MJPEG + JSON telemetry HTTP server."""

    def __init__(
        self,
        host: str = '0.0.0.0',
        port: int = 8085,
        jpeg_quality: int = 80,
    ) -> None:
        self._host = host
        self._port = int(port)
        self._jpeg_quality = int(max(30, min(95, jpeg_quality)))
        self._cond = threading.Condition()
        self._latest_jpeg: bytes | None = None
        self._frame_seq = 0
        self._latest_status: dict = {}
        self._running = False
        self._server: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @property
    def port(self) -> int:
        if self._server is not None:
            return int(self._server.server_address[1])
        return self._port

    def update(self, frame_bgr: np.ndarray, status: dict) -> None:
        """Encode one annotated BGR frame to JPEG and notify streaming clients."""
        ok, buf = cv2.imencode(
            '.jpg',
            frame_bgr,
            [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality],
        )
        if not ok:
            return
        jpeg_bytes = buf.tobytes()
        with self._cond:
            self._latest_jpeg = jpeg_bytes
            self._latest_status = dict(status)
            self._frame_seq += 1
            self._cond.notify_all()

    def _get_status_json(self) -> bytes:
        with self._cond:
            payload = dict(self._latest_status)
        return json.dumps(payload).encode('utf-8')

    def _get_snapshot(self) -> bytes | None:
        with self._cond:
            return self._latest_jpeg

    def _wait_next_frame(
        self, last_seq: int, timeout: float = 1.0
    ) -> tuple[int, bytes | None]:
        with self._cond:
            if self._frame_seq == last_seq and self._running:
                self._cond.wait(timeout=timeout)
            return self._frame_seq, self._latest_jpeg

    def start(self) -> None:
        """Start the background HTTP server thread."""
        if self._running:
            return
        self._running = True
        parent = self

        class _Handler(BaseHTTPRequestHandler):
            def log_message(self, format: str, *args) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                path = self.path.split('?', 1)[0]
                if path in {'/', '/index.html'}:
                    body = INDEX_HTML.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == '/status.json':
                    body = parent._get_status_json()
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return

                if path == '/snapshot.jpg':
                    jpg = parent._get_snapshot()
                    if jpg is None:
                        self.send_error(503, 'No frame captured yet')
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                    return

                if path == '/stream.mjpg':
                    self.send_response(200)
                    self.send_header(
                        'Content-Type', 'multipart/x-mixed-replace; boundary=frame'
                    )
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Pragma', 'no-cache')
                    self.end_headers()
                    last_seq = -1
                    while parent._running:
                        seq, jpg = parent._wait_next_frame(last_seq, timeout=1.0)
                        if jpg is None or seq == last_seq:
                            if not parent._running:
                                break
                            time.sleep(0.05)
                            continue
                        last_seq = seq
                        try:
                            self.wfile.write(
                                b'--frame\r\n'
                                b'Content-Type: image/jpeg\r\n'
                                + f'Content-Length: {len(jpg)}\r\n\r\n'.encode('ascii')
                                + jpg
                                + b'\r\n'
                            )
                            self.wfile.flush()
                        except (BrokenPipeError, ConnectionResetError, OSError):
                            break
                    return

                self.send_error(404, 'Not Found')

        class _ReusableThreadingHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._server = _ReusableThreadingHTTPServer((self._host, self._port), _Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            name='human_nav_web_stream',
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        """Stop the HTTP server and wake any waiting stream clients."""
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
