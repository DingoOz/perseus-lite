"""Unit tests for formal US military AAR generation (Markdown + PDF) and Ollama parsing."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, HTTPServer
import json
from pathlib import Path
import threading

import cv2
import numpy as np

from perseus_mission_planner.aar_generator import (
    _extract_json_object,
    generate_after_action_report,
)
from perseus_mission_planner.mission_core import (
    MissionState,
    WaypointStatus,
    render_map_snapshot,
)


def _create_sample_mission(tmp_path: Path) -> MissionState:
    state = MissionState(missions_dir=tmp_path)
    state.update_robot_pose(0.0, 0.0, 0.0)
    state.add_waypoint(2.0, 0.0, 0.0, name='ALPHA')
    state.add_waypoint(4.0, 1.5, 0.5, name='BRAVO')
    state.start_mission(
        mission_name='Operation Desert Watch', area_of_operations='SECTOR 4', now=10.0
    )

    img = np.full((180, 240, 3), (35, 90, 60), dtype=np.uint8)
    cv2.rectangle(img, (40, 30), (140, 160), (72, 220, 95), 2)
    state.update_robot_pose(1.5, 0.2, 0.1)
    state.record_capture(img, 'human', 'person', 0.93, (40, 30, 140, 160), now=18.0)
    state.record_capture(img, 'item', 'backpack', 0.81, (80, 60, 120, 130), now=22.0)
    # Low-confidence item (<75%) should be excluded from AAR report & PDF
    state.record_capture(img, 'item', 'bottle', 0.62, (10, 10, 30, 40), now=24.0)

    state.mark_waypoint_outcome(WaypointStatus.REACHED, 'Arrived cleanly', now=28.0)
    state.mark_waypoint_outcome(
        WaypointStatus.SKIPPED_STUCK, 'Blocked by debris', now=64.0
    )

    assert state.mission_dir is not None
    grid = np.full((60, 80), 0, dtype=np.int8)
    grid[0, :] = 100
    snap = render_map_snapshot(
        grid, 0.05, 0.0, 0.0, state.trail, state.waypoints, state.captures
    )
    cv2.imwrite(str(state.mission_dir / 'map_snapshot.jpg'), snap)
    return state


def test_extract_json_strips_think_tags() -> None:
    """Thinking-model <think> blocks and code fences should be stripped cleanly."""
    raw = '<think>reasoning here</think>\n```json\n{"bluf": "Mission succeeded."}\n```'
    parsed = _extract_json_object(raw)
    assert parsed == {'bluf': 'Mission succeeded.'}


def test_generate_aar_fallback_produces_md_and_valid_pdf(tmp_path: Path) -> None:
    """When Ollama is offline, fallback still generates formal US military .md and .pdf."""
    state = _create_sample_mission(tmp_path)
    assert state.mission_dir is not None

    res = generate_after_action_report(
        mission_dir=state.mission_dir,
        ollama_url='http://127.0.0.1:1',  # unreachable port -> instant fallback
        preferred_model='qwen3.5:4b',
        timeout_s=2.0,
    )
    assert res.llm_used is False
    assert res.md_path.is_file()
    assert res.pdf_path.is_file()

    md = res.md_path.read_text(encoding='utf-8')
    assert 'AFTER ACTION REPORT (AAR)' in md
    assert '1. EXECUTIVE SUMMARY (BLUF)' in md
    assert '4. INTELLIGENCE, SURVEILLANCE & RECONNAISSANCE (ISR) FINDINGS' in md
    assert '5. SUSTAIN' in md
    assert '6. IMPROVE' in md
    assert '7. RECOMMENDATIONS & ACTION PLAN' in md
    assert 'ALPHA' in md and 'BRAVO' in md
    assert 'BACKPACK' in md
    assert 'BOTTLE' not in md
    assert 'bottle' not in md.lower()
    assert '>= 75% conf' in md

    pdf_bytes = res.pdf_path.read_bytes()
    assert pdf_bytes.startswith(b'%PDF-1.4')
    assert b'%%EOF' in pdf_bytes
    assert b'/DCTDecode' in pdf_bytes  # map snapshot + capture JPEGs embedded
    assert len(pdf_bytes) > 5000


def test_generate_aar_with_mock_ollama_server(tmp_path: Path) -> None:
    """Local Ollama mock returning qwen3.5:4b JSON populates AAR sections."""
    state = _create_sample_mission(tmp_path)
    assert state.mission_dir is not None

    class MockOllama(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args) -> None:  # noqa: A002
            return

        def do_GET(self) -> None:  # noqa: N802
            body = json.dumps({'models': [{'name': 'qwen3.5:4b'}]}).encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self) -> None:  # noqa: N802
            length = int(self.headers.get('Content-Length', '0'))
            _ = self.rfile.read(length)
            llm_json = json.dumps(
                {
                    'bluf': 'BLUF: Perseus Lite completed 1 of 2 waypoints and logged 2 ISR contacts.',
                    'mission_assessment': 'Navigation reached ALPHA cleanly; BRAVO was bypassed due to debris.',
                    'sustains': [
                        'Accurate human and backpack ISR capture with map coordinates.'
                    ],
                    'improves': [
                        'Clear corridor leading to BRAVO prior to next sortie.'
                    ],
                    'recommendations': [
                        {
                            'issue': 'BRAVO blockage',
                            'recommendation': 'Re-route via southern flank.',
                            'owner': 'UGV Operator',
                            'priority': 'HIGH',
                        }
                    ],
                }
            )
            body = json.dumps({'response': f'<think>ok</think>{llm_json}'}).encode(
                'utf-8'
            )
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    server = HTTPServer(('127.0.0.1', 0), MockOllama)
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        res = generate_after_action_report(
            mission_dir=state.mission_dir,
            ollama_url=f'http://127.0.0.1:{port}',
            preferred_model='qwen3.5:4b',
            timeout_s=10.0,
        )
    finally:
        server.shutdown()
        server.server_close()

    assert res.llm_used is True
    assert res.model_used == 'qwen3.5:4b'
    md = res.md_path.read_text(encoding='utf-8')
    assert 'BLUF: Perseus Lite completed 1 of 2 waypoints' in md
    assert 'Re-route via southern flank.' in md
    assert res.pdf_path.is_file()
