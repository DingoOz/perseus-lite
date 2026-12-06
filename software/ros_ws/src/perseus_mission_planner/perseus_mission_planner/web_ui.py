"""Lightweight stdlib HTTP Mission Planner Web UI + REST API + MJPEG stream."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import socket
import threading
import time
from typing import Any, Callable
from urllib.parse import urlparse

import cv2
import numpy as np

INDEX_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Perseus Lite &mdash; Recon Mission Planner</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #0c1117;
      --card: #151c25;
      --card-2: #1b2430;
      --border: #2a3646;
      --text: #e6edf5;
      --muted: #8fa2b7;
      --accent: #38bdf8;
      --ok: #48bb78;
      --warn: #f6ad55;
      --danger: #f56565;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 14px;
      background: var(--bg);
      color: var(--text);
      font-family: system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
      font-size: 13.5px;
    }
    header {
      display: flex;
      justify-content: space-between;
      align-items: center;
      flex-wrap: wrap;
      gap: 10px;
      margin-bottom: 12px;
      padding-bottom: 10px;
      border-bottom: 1px solid var(--border);
    }
    h1 { margin: 0; font-size: 1.18rem; letter-spacing: 0.02em; }
    h2 { margin: 0 0 8px; font-size: 0.92rem; color: var(--accent); text-transform: uppercase; letter-spacing: 0.04em; }
    .badges { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
    .badge {
      padding: 4px 10px;
      border-radius: 999px;
      font-weight: 600;
      font-size: 0.78rem;
      background: #202b38;
      border: 1px solid var(--border);
    }
    .badge.ok { border-color: var(--ok); color: var(--ok); }
    .badge.warn { border-color: var(--warn); color: var(--warn); }
    .badge.danger { border-color: var(--danger); color: var(--danger); }
    .main-grid {
      display: grid;
      grid-template-columns: minmax(420px, 1.45fr) minmax(340px, 1fr);
      gap: 12px;
      align-items: start;
    }
    @media (max-width: 1040px) { .main-grid { grid-template-columns: 1fr; } }
    .card {
      background: var(--card);
      border: 1px solid var(--border);
      border-radius: 9px;
      padding: 11px;
    }
    .stack { display: flex; flex-direction: column; gap: 12px; }
    .row { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
    .between { display: flex; justify-content: space-between; align-items: center; gap: 8px; }
    #map-canvas {
      width: 100%;
      height: 490px;
      display: block;
      border-radius: 7px;
      background: #0a0f15;
      border: 1px solid var(--border);
      cursor: crosshair;
    }
    button {
      background: #223040;
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 6px 11px;
      font-size: 0.82rem;
      font-weight: 600;
      cursor: pointer;
    }
    button:hover { background: #2b3d52; }
    button.primary { background: #1d4ed8; border-color: #2563eb; }
    button.primary:hover { background: #2563eb; }
    button.ok { background: #166534; border-color: #22c55e; }
    button.ok:hover { background: #15803d; }
    button.warn { background: #92400e; border-color: #f59e0b; }
    button.danger { background: #991b1b; border-color: #ef4444; }
    button.danger:hover { background: #b91c1c; }
    button.sm { padding: 3px 7px; font-size: 0.76rem; }
    input, select, textarea {
      background: #0f151d;
      color: var(--text);
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 5px 8px;
      font-size: 0.82rem;
    }
    label { font-size: 0.78rem; color: var(--muted); display: flex; flex-direction: column; gap: 3px; }
    .form-grid {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      margin-bottom: 8px;
    }
    .wp-list {
      max-height: 205px;
      overflow-y: auto;
      display: flex;
      flex-direction: column;
      gap: 5px;
    }
    .wp-item {
      display: flex;
      justify-content: space-between;
      align-items: center;
      gap: 6px;
      padding: 5px 8px;
      border-radius: 6px;
      background: var(--card-2);
      border: 1px solid #243040;
      font-size: 0.8rem;
    }
    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
    .muted { color: var(--muted); font-size: 0.78rem; }
    .stream-img {
      width: 100%;
      max-height: 240px;
      object-fit: contain;
      background: #000;
      border-radius: 6px;
      border: 1px solid var(--border);
      display: block;
    }
    .teleop-pad {
      display: grid;
      grid-template-columns: repeat(3, 52px);
      gap: 4px;
    }
    .bottom-grid {
      display: grid;
      grid-template-columns: 1.1fr 0.9fr;
      gap: 12px;
      margin-top: 12px;
    }
    @media (max-width: 1040px) { .bottom-grid { grid-template-columns: 1fr; } }
    .captures-strip {
      display: grid;
      grid-template-columns: repeat(auto-fill, minmax(150px, 1fr));
      gap: 8px;
      max-height: 250px;
      overflow-y: auto;
    }
    .cap-card {
      background: var(--card-2);
      border: 1px solid var(--border);
      border-radius: 6px;
      overflow: hidden;
      font-size: 0.75rem;
    }
    .cap-card img { width: 100%; height: 96px; object-fit: cover; display: block; }
    .cap-card .meta { padding: 5px 6px; }
    .event-log {
      max-height: 240px;
      overflow-y: auto;
      font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
      font-size: 0.75rem;
      background: #0d1218;
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 8px;
    }
    .event-line { padding: 2px 0; border-bottom: 1px solid #18212c; }
    .aar-preview {
      max-height: 300px;
      overflow-y: auto;
      white-space: pre-wrap;
      font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
      font-size: 0.76rem;
      background: #0d1218;
      border: 1px solid var(--border);
      border-radius: 6px;
      padding: 10px;
      margin-top: 8px;
    }
    .legend { display: flex; flex-wrap: wrap; gap: 10px; font-size: 0.76rem; color: var(--muted); margin-top: 6px; }
    .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 4px; vertical-align: middle; }
  </style>
</head>
<body>
  <header>
    <h1>PERSEUS LITE &mdash; SLAM Mapping &amp; Recon Mission Planner</h1>
    <div class="badges">
      <span id="phase-badge" class="badge">CONNECTING...</span>
      <span id="detector-badge" class="badge">DETECTOR: --</span>
      <span id="pose-badge" class="badge mono">POSE: --</span>
      <button class="danger" onclick="sendAction('/api/mission/estop')">E-STOP</button>
    </div>
  </header>

  <div class="main-grid">
    <!-- Left: Interactive Map & Drive Controls -->
    <div class="stack">
      <div class="card">
        <div class="between" style="margin-bottom:6px;">
          <h2 style="margin:0;">Interactive SLAM Map &amp; Waypoint Planner</h2>
          <div class="row">
            <span id="map-meta" class="muted mono">Waiting for /map...</span>
            <button class="sm" onclick="zoomMap(1.25)">+</button>
            <button class="sm" onclick="zoomMap(0.8)">-</button>
            <button class="sm" onclick="resetView()">Reset View</button>
          </div>
        </div>
        <canvas id="map-canvas" width="760" height="490"></canvas>
        <div class="legend">
          <span>Click map to place waypoint (drag to set arrival heading) &bull; Scroll to zoom</span>
          <span><i class="dot" style="background:#facc15;"></i>Robot</span>
          <span><i class="dot" style="background:#38bdf8;"></i>Active WP</span>
          <span><i class="dot" style="background:#48bb78;"></i>Reached / Human</span>
          <span><i class="dot" style="background:#f6ad55;"></i>Skipped / Item</span>
        </div>
      </div>

      <div class="card">
        <div class="between" style="flex-wrap:wrap;">
          <div>
            <h2>Step 1: Drive &amp; Build Map</h2>
            <div class="row">
              <input id="map-name" value="recon_map" style="width:160px;" placeholder="Map name" />
              <button class="primary" onclick="saveMap()">Save SLAM Map</button>
              <span id="map-save-msg" class="muted"></span>
            </div>
          </div>
          <div>
            <div class="muted" style="margin-bottom:4px;">Web Drive Pad (/web_vel)</div>
            <div class="teleop-pad">
              <div></div>
              <button onmousedown="startDrive(0.32,0)" onmouseup="stopDrive()" onmouseleave="stopDrive()" ontouchstart="startDrive(0.32,0)" ontouchend="stopDrive()">&#9650;</button>
              <div></div>
              <button onmousedown="startDrive(0,0.65)" onmouseup="stopDrive()" onmouseleave="stopDrive()" ontouchstart="startDrive(0,0.65)" ontouchend="stopDrive()">&#9664;</button>
              <button class="danger" onclick="stopDrive()">&#9632;</button>
              <button onmousedown="startDrive(0,-0.65)" onmouseup="stopDrive()" onmouseleave="stopDrive()" ontouchstart="startDrive(0,-0.65)" ontouchend="stopDrive()">&#9654;</button>
              <div></div>
              <button onmousedown="startDrive(-0.28,0)" onmouseup="stopDrive()" onmouseleave="stopDrive()" ontouchstart="startDrive(-0.28,0)" ontouchend="stopDrive()">&#9660;</button>
              <div></div>
            </div>
          </div>
        </div>
      </div>
    </div>

    <!-- Right: Mission Controls, Waypoints, Live Camera -->
    <div class="stack">
      <div class="card">
        <h2>Step 2 &amp; 3: Mission Controls</h2>
        <div class="form-grid">
          <label>Mission Name
            <input id="mission-name" value="Recon Sortie" />
          </label>
          <label>Area of Operations
            <input id="ao-name" value="LOCAL TEST RANGE" />
          </label>
          <label>WP Max Timeout (s)
            <input id="wp-timeout" type="number" min="10" max="600" value="60" />
          </label>
          <label>Stuck Give-Up (s)
            <input id="stuck-timeout" type="number" min="5" max="120" value="18" />
          </label>
          <label>Local AAR Model (Ollama)
            <select id="ollama-model">
              <option value="qwen3.5:4b">qwen3.5:4b (preferred)</option>
            </select>
          </label>
          <label>Items of Interest (comma-sep)
            <input id="items-input" value="person, backpack, handbag, suitcase, bottle, laptop, cell phone, knife, scissors, bicycle, car, motorcycle, truck" />
          </label>
        </div>
        <div class="row">
          <button class="ok" onclick="startMission()">Start Mission</button>
          <button class="warn" onclick="sendAction('/api/mission/pause')">Pause</button>
          <button class="primary" onclick="sendAction('/api/mission/resume')">Resume</button>
          <button onclick="sendAction('/api/mission/skip')">Skip WP</button>
          <button class="danger" onclick="endMission()">End &amp; Make AAR</button>
          <button class="sm" onclick="applyConfig()">Save Settings</button>
        </div>
      </div>

      <div class="card">
        <div class="between" style="margin-bottom:6px;">
          <h2 style="margin:0;">Planned Waypoints (<span id="wp-count">0</span>)</h2>
          <button class="sm" onclick="sendAction('/api/waypoints/clear')">Clear All</button>
        </div>
        <div id="wp-list" class="wp-list">
          <div class="muted">Click on the map to place waypoints.</div>
        </div>
      </div>

      <div class="card">
        <div class="between" style="margin-bottom:6px;">
          <h2 style="margin:0;">Live Camera &amp; YOLO / Human ISR</h2>
          <span id="isr-counts" class="muted mono">Humans: 0 | Items: 0</span>
        </div>
        <img class="stream-img" src="/stream.mjpg" alt="Annotated live camera feed" />
        <div id="detector-warn" class="muted" style="margin-top:5px;color:var(--warn);"></div>
      </div>
    </div>
  </div>

  <!-- Bottom: ISR Captures, Event Log, and Formal Military AAR -->
  <div class="bottom-grid">
    <div class="card">
      <h2>ISR Captures (Humans &amp; Items of Interest)</h2>
      <div id="captures-strip" class="captures-strip">
        <div class="muted">No captures yet.</div>
      </div>
    </div>
    <div class="card">
      <h2>Key Mission Events Log</h2>
      <div id="event-log" class="event-log">
        <div class="muted">No events yet.</div>
      </div>
    </div>
  </div>

  <div class="card" style="margin-top:12px;">
    <div class="between" style="flex-wrap:wrap;">
      <div class="row">
        <h2 style="margin:0;">Formal US Military After Action Report (AAR)</h2>
        <span id="aar-badge" class="badge">IDLE</span>
      </div>
      <div class="row">
        <button class="primary" onclick="generateAar()">Generate / Regenerate AAR</button>
        <a id="dl-md" href="/api/aar/md" target="_blank" style="display:none;"><button class="ok">Download .MD</button></a>
        <a id="dl-pdf" href="/api/aar/pdf" target="_blank" style="display:none;"><button class="ok">Download .PDF</button></a>
      </div>
    </div>
    <div id="aar-error" class="muted" style="color:var(--danger);margin-top:4px;"></div>
    <div id="aar-preview" class="aar-preview">AAR will be generated automatically when the mission ends (or click Generate AAR).</div>
  </div>

  <script>
    const canvas = document.getElementById('map-canvas');
    const ctx = canvas.getContext('2d');
    let state = null;
    let mapImg = new Image();
    let mapLoaded = false;
    let lastMapVersion = -1;
    let view = { scale: 1.0, offsetX: 0, offsetY: 0, initialized: false };
    let draggingWp = null;
    let teleopTimer = null;
    let lastAarPath = '';
    let modelsPopulated = false;

    function resetView() {
      if (!state || !state.map || !state.map.width) return;
      const sx = canvas.width / state.map.width;
      const sy = canvas.height / state.map.height;
      view.scale = Math.min(sx, sy) * 0.94;
      view.offsetX = (canvas.width - state.map.width * view.scale) * 0.5;
      view.offsetY = (canvas.height - state.map.height * view.scale) * 0.5;
      view.initialized = true;
      drawMap();
    }

    function zoomMap(factor) {
      const cx = canvas.width * 0.5;
      const cy = canvas.height * 0.5;
      view.offsetX = cx - (cx - view.offsetX) * factor;
      view.offsetY = cy - (cy - view.offsetY) * factor;
      view.scale *= factor;
      drawMap();
    }

    function worldToCanvas(wx, wy) {
      const m = state.map;
      const gx = (wx - m.origin_x) / m.resolution;
      const gy = (wy - m.origin_y) / m.resolution;
      const ix = gx;
      const it = (m.height - 1) - gy;
      return [view.offsetX + ix * view.scale, view.offsetY + it * view.scale];
    }

    function canvasToWorld(cx, cy) {
      const m = state.map;
      const ix = (cx - view.offsetX) / view.scale;
      const it = (cy - view.offsetY) / view.scale;
      const gx = ix;
      const gy = (m.height - 1) - it;
      return [m.origin_x + gx * m.resolution, m.origin_y + gy * m.resolution];
    }

    function drawMap() {
      ctx.fillStyle = '#0a0f15';
      ctx.fillRect(0, 0, canvas.width, canvas.height);

      if (!state || !state.map || !state.map.width) {
        ctx.fillStyle = '#8fa2b7';
        ctx.font = '14px system-ui';
        ctx.fillText('Waiting for /map OccupancyGrid from SLAM Toolbox...', 24, 42);
        return;
      }

      if (!view.initialized) resetView();

      if (mapLoaded) {
        ctx.imageSmoothingEnabled = false;
        ctx.drawImage(
          mapImg,
          view.offsetX,
          view.offsetY,
          state.map.width * view.scale,
          state.map.height * view.scale
        );
      }

      // Draw trail
      const trail = state.trail || [];
      if (trail.length >= 2) {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 2;
        ctx.beginPath();
        trail.forEach(([x, y], i) => {
          const [px, py] = worldToCanvas(x, y);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
      }

      // Planned route line
      const wps = state.mission.waypoints || [];
      if (wps.length >= 2) {
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.55)';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 5]);
        ctx.beginPath();
        wps.forEach((w, i) => {
          const [px, py] = worldToCanvas(w.x, w.y);
          if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
        });
        ctx.stroke();
        ctx.setLineDash([]);
      }

      // Waypoints
      const statusColor = {
        REACHED: '#48bb78',
        ACTIVE: '#38bdf8',
        PENDING: '#cbd5e1',
        SKIPPED_TIMEOUT: '#f6ad55',
        SKIPPED_STUCK: '#f56565',
        SKIPPED_MANUAL: '#a78bfa',
        FAILED: '#ef4444',
        CANCELLED: '#64748b',
      };
      wps.forEach((w, idx) => {
        const [px, py] = worldToCanvas(w.x, w.y);
        const col = statusColor[w.status] || '#cbd5e1';
        // Yaw arrow
        ctx.strokeStyle = col;
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(px, py);
        ctx.lineTo(px + Math.cos(w.yaw) * 18, py - Math.sin(w.yaw) * 18);
        ctx.stroke();

        ctx.fillStyle = col;
        ctx.beginPath();
        ctx.arc(px, py, 9, 0, Math.PI * 2);
        ctx.fill();
        ctx.strokeStyle = '#0c1117';
        ctx.lineWidth = 1.5;
        ctx.stroke();

        ctx.fillStyle = '#0c1117';
        ctx.font = 'bold 10px system-ui';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(String(idx + 1), px, py);
      });

      // ISR capture pins
      (state.mission.captures || []).forEach(c => {
        const [px, py] = worldToCanvas(c.robot_x, c.robot_y);
        ctx.fillStyle = c.category === 'human' ? '#22c55e' : '#fb923c';
        ctx.beginPath();
        if (c.category === 'human') {
          ctx.moveTo(px, py - 7); ctx.lineTo(px + 7, py);
          ctx.lineTo(px, py + 7); ctx.lineTo(px - 7, py);
        } else {
          ctx.moveTo(px, py - 7); ctx.lineTo(px + 6, py + 5); ctx.lineTo(px - 6, py + 5);
        }
        ctx.closePath();
        ctx.fill();
        ctx.strokeStyle = '#0c1117';
        ctx.lineWidth = 1;
        ctx.stroke();
      });

      // Robot pose
      const rp = state.mission.robot_pose;
      if (rp && rp.valid) {
        const [rx, ry] = worldToCanvas(rp.x, rp.y);
        ctx.strokeStyle = '#facc15';
        ctx.lineWidth = 2.5;
        ctx.beginPath();
        ctx.moveTo(rx, ry);
        ctx.lineTo(rx + Math.cos(rp.yaw) * 22, ry - Math.sin(rp.yaw) * 22);
        ctx.stroke();
        ctx.fillStyle = '#facc15';
        ctx.beginPath();
        ctx.arc(rx, ry, 6, 0, Math.PI * 2);
        ctx.fill();
      }

      // Drag preview for new waypoint
      if (draggingWp) {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(draggingWp.startPx, draggingWp.startPy);
        ctx.lineTo(draggingWp.curPx, draggingWp.curPy);
        ctx.stroke();
        ctx.fillStyle = 'rgba(56, 189, 248, 0.5)';
        ctx.beginPath();
        ctx.arc(draggingWp.startPx, draggingWp.startPy, 9, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    function getCanvasCoords(ev) {
      const rect = canvas.getBoundingClientRect();
      return [
        (ev.clientX - rect.left) * (canvas.width / rect.width),
        (ev.clientY - rect.top) * (canvas.height / rect.height),
      ];
    }

    canvas.addEventListener('mousedown', ev => {
      if (ev.button !== 0 || !state || !state.map || !state.map.width) return;
      const [cx, cy] = getCanvasCoords(ev);
      draggingWp = { startPx: cx, startPy: cy, curPx: cx, curPy: cy };
      drawMap();
    });
    canvas.addEventListener('mousemove', ev => {
      if (!draggingWp) return;
      const [cx, cy] = getCanvasCoords(ev);
      draggingWp.curPx = cx;
      draggingWp.curPy = cy;
      drawMap();
    });
    canvas.addEventListener('mouseup', async ev => {
      if (!draggingWp) return;
      const d = draggingWp;
      draggingWp = null;
      const [wx, wy] = canvasToWorld(d.startPx, d.startPy);
      const dx = d.curPx - d.startPx;
      const dy = -(d.curPy - d.startPy);
      const yaw = (Math.hypot(dx, dy) > 8) ? Math.atan2(dy, dx) : 0.0;
      const timeoutS = parseFloat(document.getElementById('wp-timeout').value) || 60;
      await fetch('/api/waypoints', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({ x: wx, y: wy, yaw: yaw, timeout_s: timeoutS }),
      });
      await pollState();
    });
    canvas.addEventListener('wheel', ev => {
      ev.preventDefault();
      zoomMap(ev.deltaY < 0 ? 1.15 : 0.87);
    }, { passive: false });

    async function sendAction(url, body = {}) {
      await fetch(url, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body),
      });
      await pollState();
    }

    function parseItemsInput() {
      return document.getElementById('items-input').value
        .split(',').map(s => s.trim()).filter(Boolean);
    }

    async function applyConfig() {
      await sendAction('/api/config', {
        waypoint_timeout_s: parseFloat(document.getElementById('wp-timeout').value) || 60,
        stuck_timeout_s: parseFloat(document.getElementById('stuck-timeout').value) || 18,
        ollama_model: document.getElementById('ollama-model').value,
        items_of_interest: parseItemsInput(),
      });
    }

    async function startMission() {
      await sendAction('/api/mission/start', {
        mission_name: document.getElementById('mission-name').value,
        area_of_operations: document.getElementById('ao-name').value,
        waypoint_timeout_s: parseFloat(document.getElementById('wp-timeout').value) || 60,
        stuck_timeout_s: parseFloat(document.getElementById('stuck-timeout').value) || 18,
        ollama_model: document.getElementById('ollama-model').value,
        items_of_interest: parseItemsInput(),
      });
    }

    async function endMission() {
      await sendAction('/api/mission/end', {
        ollama_model: document.getElementById('ollama-model').value,
      });
    }

    async function generateAar() {
      await sendAction('/api/aar/generate', {
        ollama_model: document.getElementById('ollama-model').value,
      });
    }

    async function saveMap() {
      const name = document.getElementById('map-name').value || 'recon_map';
      const resp = await fetch('/api/map/save', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({ map_name: name }),
      });
      const data = await resp.json();
      document.getElementById('map-save-msg').textContent = data.message || (data.ok ? 'Saved!' : 'Failed');
    }

    function startDrive(lin, ang) {
      stopDrive();
      const pulse = () => fetch('/api/teleop', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({ linear: lin, angular: ang }),
      });
      pulse();
      teleopTimer = setInterval(pulse, 150);
    }
    function stopDrive() {
      if (teleopTimer) { clearInterval(teleopTimer); teleopTimer = null; }
      fetch('/api/teleop', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({ linear: 0, angular: 0 }),
      });
    }

    function renderUi() {
      if (!state) return;
      const m = state.mission;
      const pb = document.getElementById('phase-badge');
      pb.textContent = 'PHASE: ' + m.phase;
      pb.className = 'badge ' + (
        m.phase === 'EXECUTING' ? 'ok' :
        (m.phase === 'ABORTED' ? 'danger' : 'warn')
      );

      document.getElementById('detector-badge').textContent = 'DETECTOR: ' + state.detector.backend;
      document.getElementById('detector-warn').textContent = state.detector.warning || '';

      const rp = m.robot_pose;
      document.getElementById('pose-badge').textContent = rp && rp.valid
        ? `POSE: (${rp.x.toFixed(2)}, ${rp.y.toFixed(2)}) ${(rp.yaw * 57.3).toFixed(0)} deg`
        : 'POSE: waiting TF';

      if (state.map && state.map.width) {
        document.getElementById('map-meta').textContent =
          `${state.map.width}x${state.map.height} @ ${state.map.resolution.toFixed(2)}m/px (${state.map.explored_m2.toFixed(1)} m2)`;
        if (state.map.version !== lastMapVersion) {
          lastMapVersion = state.map.version;
          const img = new Image();
          img.onload = () => { mapImg = img; mapLoaded = true; drawMap(); };
          img.src = '/map.png?v=' + lastMapVersion;
        }
      }

      // Populate Ollama models dropdown once
      if (!modelsPopulated && state.ollama_models) {
        const sel = document.getElementById('ollama-model');
        const all = Array.from(new Set([state.ollama_preferred, ...state.ollama_models].filter(Boolean)));
        sel.innerHTML = '';
        all.forEach(name => {
          const opt = document.createElement('option');
          opt.value = name;
          opt.textContent = name + (state.ollama_models.includes(name) ? ' (installed)' : ' (pull via ollama)');
          sel.appendChild(opt);
        });
        sel.value = state.ollama_preferred;
        modelsPopulated = true;
      }

      // Waypoints list
      const wps = m.waypoints || [];
      document.getElementById('wp-count').textContent = String(wps.length);
      const wpList = document.getElementById('wp-list');
      if (!wps.length) {
        wpList.innerHTML = '<div class="muted">Click on the map to place waypoints.</div>';
      } else {
        wpList.innerHTML = wps.map((w, i) => `
          <div class="wp-item">
            <div>
              <strong>#${i + 1} ${w.name}</strong>
              <span class="mono muted">(${w.x.toFixed(2)}, ${w.y.toFixed(2)})</span>
              <span class="badge" style="padding:1px 6px;font-size:0.7rem;">${w.status}</span>
            </div>
            <div class="row" style="gap:3px;">
              <button class="sm" onclick="sendAction('/api/waypoints/${w.id}/move', {direction:-1})">&uarr;</button>
              <button class="sm" onclick="sendAction('/api/waypoints/${w.id}/move', {direction:1})">&darr;</button>
              <button class="sm danger" onclick="fetch('/api/waypoints/${w.id}', {method:'DELETE'}).then(pollState)">&times;</button>
            </div>
          </div>
        `).join('');
      }

      // Captures
      const caps = m.captures || [];
      const humans = caps.filter(c => c.category === 'human').length;
      const items = caps.filter(c => c.category === 'item').length;
      document.getElementById('isr-counts').textContent = `Humans: ${humans} | Items: ${items}`;
      const strip = document.getElementById('captures-strip');
      if (!caps.length) {
        strip.innerHTML = '<div class="muted">No captures yet.</div>';
      } else {
        strip.innerHTML = caps.slice().reverse().map(c => {
          const fname = c.image_relpath.split('/').pop();
          return `
            <div class="cap-card">
              <a href="/captures/${fname}" target="_blank">
                <img src="/captures/${fname}" alt="${c.label}" />
              </a>
              <div class="meta">
                <div><strong>${c.label.toUpperCase()}</strong> ${(c.confidence * 100).toFixed(0)}%</div>
                <div class="mono muted">(${c.robot_x.toFixed(2)}, ${c.robot_y.toFixed(2)})</div>
                <div class="muted">${c.timestamp_iso.slice(11, 19)}Z</div>
              </div>
            </div>
          `;
        }).join('');
      }

      // Events
      const evs = m.events || [];
      const evBox = document.getElementById('event-log');
      if (!evs.length) {
        evBox.innerHTML = '<div class="muted">No events yet.</div>';
      } else {
        evBox.innerHTML = evs.slice().reverse().map(e =>
          `<div class="event-line">[+${e.elapsed_s.toFixed(1)}s] <strong>${e.event_type}</strong>: ${e.message}</div>`
        ).join('');
      }

      // AAR section
      const aarBadge = document.getElementById('aar-badge');
      aarBadge.textContent = m.aar_status || 'IDLE';
      aarBadge.className = 'badge ' + (
        m.aar_status === 'READY' ? 'ok' :
        (m.aar_status === 'ERROR' ? 'danger' : 'warn')
      );
      document.getElementById('aar-error').textContent = m.aar_error || '';
      const hasMd = Boolean(m.aar_md_path);
      const hasPdf = Boolean(m.aar_pdf_path);
      document.getElementById('dl-md').style.display = hasMd ? 'inline-block' : 'none';
      document.getElementById('dl-pdf').style.display = hasPdf ? 'inline-block' : 'none';
      if (hasMd && m.aar_md_path !== lastAarPath) {
        lastAarPath = m.aar_md_path;
        fetch('/api/aar/md').then(r => r.text()).then(txt => {
          document.getElementById('aar-preview').textContent = txt;
        });
      }

      drawMap();
    }

    async function pollState() {
      try {
        const resp = await fetch('/api/state');
        if (!resp.ok) return;
        state = await resp.json();
        renderUi();
      } catch (err) {
        // ignore transient errors
      }
    }

    pollState();
    setInterval(pollState, 600);
  </script>
</body>
</html>
"""


class MissionWebServer:
    """Threaded stdlib HTTP server exposing the interactive Mission Planner UI & API."""

    def __init__(
        self,
        host: str = '0.0.0.0',
        port: int = 8086,
        get_state: Callable[[], dict[str, Any]] | None = None,
        get_map_png: Callable[[], bytes | None] | None = None,
        get_mission_dir: Callable[[], Path | None] | None = None,
        get_aar_paths: Callable[[], tuple[Path | None, Path | None]] | None = None,
        on_add_waypoint: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        on_delete_waypoint: Callable[[int], bool] | None = None,
        on_move_waypoint: Callable[[int, int], bool] | None = None,
        on_clear_waypoints: Callable[[], bool] | None = None,
        on_start_mission: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        on_pause_mission: Callable[[], dict[str, Any]] | None = None,
        on_resume_mission: Callable[[], dict[str, Any]] | None = None,
        on_skip_waypoint: Callable[[], dict[str, Any]] | None = None,
        on_end_mission: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        on_estop: Callable[[], dict[str, Any]] | None = None,
        on_save_map: Callable[[str], dict[str, Any]] | None = None,
        on_generate_aar: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        on_update_config: Callable[[dict[str, Any]], dict[str, Any]] | None = None,
        on_teleop: Callable[[float, float], None] | None = None,
    ) -> None:
        self.host = host
        self.port = int(port)
        self._get_state = get_state or (lambda: {})
        self._get_map_png = get_map_png or (lambda: None)
        self._get_mission_dir = get_mission_dir or (lambda: None)
        self._get_aar_paths = get_aar_paths or (lambda: (None, None))
        self._on_add_waypoint = on_add_waypoint
        self._on_delete_waypoint = on_delete_waypoint
        self._on_move_waypoint = on_move_waypoint
        self._on_clear_waypoints = on_clear_waypoints
        self._on_start_mission = on_start_mission
        self._on_pause_mission = on_pause_mission
        self._on_resume_mission = on_resume_mission
        self._on_skip_waypoint = on_skip_waypoint
        self._on_end_mission = on_end_mission
        self._on_estop = on_estop
        self._on_save_map = on_save_map
        self._on_generate_aar = on_generate_aar
        self._on_update_config = on_update_config
        self._on_teleop = on_teleop

        self._frame_lock = threading.Lock()
        self._latest_jpeg: bytes = self._make_placeholder_jpeg()
        self._frame_seq: int = 0
        self._stop_event = threading.Event()
        self._httpd: ThreadingHTTPServer | None = None
        self._thread: threading.Thread | None = None

    @staticmethod
    def _make_placeholder_jpeg() -> bytes:
        img = np.full((360, 640, 3), (14, 20, 28), dtype=np.uint8)
        cv2.putText(
            img,
            'Perseus Lite Mission Planner - Waiting for camera...',
            (46, 184),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (180, 200, 220),
            1,
            cv2.LINE_AA,
        )
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else b''

    def update_frame(self, frame_bgr: np.ndarray, jpeg_quality: int = 78) -> None:
        """Encode and store the latest annotated camera frame for MJPEG clients."""
        ok, buf = cv2.imencode(
            '.jpg', frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, int(jpeg_quality)]
        )
        if not ok:
            return
        with self._frame_lock:
            self._latest_jpeg = buf.tobytes()
            self._frame_seq += 1

    def _get_latest_jpeg(self) -> tuple[bytes, int]:
        with self._frame_lock:
            return self._latest_jpeg, self._frame_seq

    def start(self) -> int:
        """Start the HTTP server in a daemon thread and return the bound port."""
        parent = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = 'HTTP/1.1'

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def _send_bytes(
                self,
                status: int,
                content_type: str,
                body: bytes,
                extra_headers: dict[str, str] | None = None,
            ) -> None:
                self.send_response(status)
                self.send_header('Content-Type', content_type)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                if extra_headers:
                    for k, v in extra_headers.items():
                        self.send_header(k, v)
                self.end_headers()
                self.wfile.write(body)

            def _send_json(self, status: int, data: Any) -> None:
                self._send_bytes(
                    status,
                    'application/json; charset=utf-8',
                    json.dumps(data).encode('utf-8'),
                )

            def _read_json_body(self) -> dict[str, Any]:
                length = int(self.headers.get('Content-Length', '0') or '0')
                if length <= 0:
                    return {}
                raw = self.rfile.read(min(length, 1_000_000))
                try:
                    parsed = json.loads(raw.decode('utf-8'))
                    return parsed if isinstance(parsed, dict) else {}
                except json.JSONDecodeError:
                    return {}

            def do_GET(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                if path in {'/', '/index.html'}:
                    self._send_bytes(
                        200, 'text/html; charset=utf-8', INDEX_HTML.encode('utf-8')
                    )
                    return
                if path == '/api/state':
                    self._send_json(200, parent._get_state())
                    return
                if path == '/map.png':
                    png = parent._get_map_png()
                    if not png:
                        self._send_bytes(404, 'text/plain', b'No map yet')
                    else:
                        self._send_bytes(200, 'image/png', png)
                    return
                if path == '/snapshot.jpg':
                    jpg, _ = parent._get_latest_jpeg()
                    self._send_bytes(200, 'image/jpeg', jpg)
                    return
                if path == '/stream.mjpg':
                    self.send_response(200)
                    self.send_header(
                        'Content-Type', 'multipart/x-mixed-replace; boundary=frame'
                    )
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    last_seq = -1
                    try:
                        while not parent._stop_event.is_set():
                            jpg, seq = parent._get_latest_jpeg()
                            if seq != last_seq or last_seq < 0:
                                last_seq = seq
                                part = (
                                    b'--frame\r\n'
                                    b'Content-Type: image/jpeg\r\n'
                                    + f'Content-Length: {len(jpg)}\r\n\r\n'.encode(
                                        'ascii'
                                    )
                                    + jpg
                                    + b'\r\n'
                                )
                                self.wfile.write(part)
                                self.wfile.flush()
                            time.sleep(0.08)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        return
                    return
                if path.startswith('/captures/'):
                    fname = Path(path).name
                    mdir = parent._get_mission_dir()
                    if mdir is not None and fname:
                        target = (mdir / 'captures' / fname).resolve()
                        cap_root = (mdir / 'captures').resolve()
                        if str(target).startswith(str(cap_root)) and target.is_file():
                            self._send_bytes(200, 'image/jpeg', target.read_bytes())
                            return
                    self._send_bytes(404, 'text/plain', b'Capture not found')
                    return
                if path == '/api/aar/md':
                    md_path, _ = parent._get_aar_paths()
                    if md_path and md_path.is_file():
                        self._send_bytes(
                            200,
                            'text/markdown; charset=utf-8',
                            md_path.read_bytes(),
                            {
                                'Content-Disposition': f'inline; filename="{md_path.name}"'
                            },
                        )
                        return
                    self._send_bytes(
                        404, 'text/plain', b'AAR Markdown not generated yet'
                    )
                    return
                if path == '/api/aar/pdf':
                    _, pdf_path = parent._get_aar_paths()
                    if pdf_path and pdf_path.is_file():
                        self._send_bytes(
                            200,
                            'application/pdf',
                            pdf_path.read_bytes(),
                            {
                                'Content-Disposition': f'attachment; filename="{pdf_path.name}"'
                            },
                        )
                        return
                    self._send_bytes(404, 'text/plain', b'AAR PDF not generated yet')
                    return
                self._send_bytes(404, 'text/plain', b'Not found')

            def do_POST(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                body = self._read_json_body()

                if path == '/api/waypoints' and parent._on_add_waypoint:
                    self._send_json(200, parent._on_add_waypoint(body))
                    return
                if path == '/api/waypoints/clear' and parent._on_clear_waypoints:
                    ok = parent._on_clear_waypoints()
                    self._send_json(200, {'ok': ok})
                    return
                if path.startswith('/api/waypoints/') and path.endswith('/move'):
                    parts = path.strip('/').split('/')
                    if (
                        len(parts) == 4
                        and parts[2].isdigit()
                        and parent._on_move_waypoint
                    ):
                        ok = parent._on_move_waypoint(
                            int(parts[2]), int(body.get('direction', 0))
                        )
                        self._send_json(200, {'ok': ok})
                        return
                if path == '/api/mission/start' and parent._on_start_mission:
                    self._send_json(200, parent._on_start_mission(body))
                    return
                if path == '/api/mission/pause' and parent._on_pause_mission:
                    self._send_json(200, parent._on_pause_mission())
                    return
                if path == '/api/mission/resume' and parent._on_resume_mission:
                    self._send_json(200, parent._on_resume_mission())
                    return
                if path == '/api/mission/skip' and parent._on_skip_waypoint:
                    self._send_json(200, parent._on_skip_waypoint())
                    return
                if path == '/api/mission/end' and parent._on_end_mission:
                    self._send_json(200, parent._on_end_mission(body))
                    return
                if path == '/api/mission/estop' and parent._on_estop:
                    self._send_json(200, parent._on_estop())
                    return
                if path == '/api/map/save' and parent._on_save_map:
                    self._send_json(
                        200, parent._on_save_map(str(body.get('map_name', 'recon_map')))
                    )
                    return
                if path == '/api/aar/generate' and parent._on_generate_aar:
                    self._send_json(200, parent._on_generate_aar(body))
                    return
                if path == '/api/config' and parent._on_update_config:
                    self._send_json(200, parent._on_update_config(body))
                    return
                if path == '/api/teleop' and parent._on_teleop:
                    parent._on_teleop(
                        float(body.get('linear', 0.0)),
                        float(body.get('angular', 0.0)),
                    )
                    self._send_json(200, {'ok': True})
                    return
                self._send_json(404, {'ok': False, 'error': 'Unknown endpoint'})

            def do_DELETE(self) -> None:  # noqa: N802
                path = urlparse(self.path).path
                if path.startswith('/api/waypoints/') and parent._on_delete_waypoint:
                    wp_str = path.rsplit('/', 1)[-1]
                    if wp_str.isdigit():
                        ok = parent._on_delete_waypoint(int(wp_str))
                        self._send_json(200, {'ok': ok})
                        return
                self._send_json(404, {'ok': False})

        class ReusableThreadingHTTPServer(ThreadingHTTPServer):
            allow_reuse_address = True
            daemon_threads = True

        self._stop_event.clear()
        self._httpd = ReusableThreadingHTTPServer((self.host, self.port), Handler)
        actual_port = int(self._httpd.server_address[1])
        self._thread = threading.Thread(
            target=self._httpd.serve_forever,
            kwargs={'poll_interval': 0.2},
            daemon=True,
            name='mission-planner-web',
        )
        self._thread.start()
        return actual_port

    def stop(self) -> None:
        """Shut down the HTTP server cleanly."""
        self._stop_event.set()
        if self._httpd is not None:
            self._httpd.shutdown()
            self._httpd.server_close()
            self._httpd = None
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None


def guess_local_ip() -> str:
    """Return the primary LAN IP for printing a convenient web UI URL."""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect(('8.8.8.8', 80))
            return str(sock.getsockname()[0])
    except OSError:
        return '127.0.0.1'
