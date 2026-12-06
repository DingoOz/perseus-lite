"""Unit tests for the Mission Planner HTTP Web UI and REST endpoints."""

from __future__ import annotations

import json
from pathlib import Path
import urllib.request

from perseus_mission_planner.mission_core import MissionState
from perseus_mission_planner.web_ui import MissionWebServer


def _http_json(url: str, method: str = 'GET', payload: dict | None = None) -> dict:
    data = json.dumps(payload).encode('utf-8') if payload is not None else None
    req = urllib.request.Request(
        url,
        data=data,
        headers={'Content-Type': 'application/json'} if data is not None else {},
        method=method,
    )
    with urllib.request.urlopen(req, timeout=5.0) as resp:
        return json.loads(resp.read().decode('utf-8'))


def test_web_ui_waypoints_and_state_endpoints(tmp_path: Path) -> None:
    """MissionWebServer serves HTML, state JSON, snapshot JPEG, and waypoint CRUD."""
    state = MissionState(missions_dir=tmp_path)
    srv = MissionWebServer(
        host='127.0.0.1',
        port=0,
        get_state=lambda: {'mission': state.to_mission_dict()},
        get_mission_dir=lambda: state.mission_dir,
        on_add_waypoint=lambda b: {
            'ok': True,
            'waypoint': state.add_waypoint(b['x'], b['y'], b.get('yaw', 0.0)).to_dict(),
        },
        on_delete_waypoint=state.remove_waypoint,
        on_move_waypoint=state.reorder_waypoint,
        on_clear_waypoints=state.clear_waypoints,
    )
    port = srv.start()
    base = f'http://127.0.0.1:{port}'
    try:
        with urllib.request.urlopen(base + '/', timeout=5.0) as resp:
            html = resp.read().decode('utf-8')
            assert 'PERSEUS LITE' in html

        with urllib.request.urlopen(base + '/snapshot.jpg', timeout=5.0) as resp:
            jpg = resp.read()
            assert jpg[:2] == b'\xff\xd8'

        r1 = _http_json(
            base + '/api/waypoints', 'POST', {'x': 1.5, 'y': 2.5, 'yaw': 0.5}
        )
        assert r1['ok'] is True
        wp1_id = r1['waypoint']['id']

        r2 = _http_json(
            base + '/api/waypoints', 'POST', {'x': 3.0, 'y': 1.0, 'yaw': 0.0}
        )
        assert r2['ok'] is True

        st = _http_json(base + '/api/state')
        assert len(st['mission']['waypoints']) == 2

        del_res = _http_json(f'{base}/api/waypoints/{wp1_id}', 'DELETE')
        assert del_res['ok'] is True

        st2 = _http_json(base + '/api/state')
        assert len(st2['mission']['waypoints']) == 1
    finally:
        srv.stop()
