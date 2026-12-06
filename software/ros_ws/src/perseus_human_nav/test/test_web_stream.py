"""Unit tests for the headless MJPEG web stream server."""

from __future__ import annotations

import json
import urllib.request

import numpy as np

from perseus_human_nav.web_stream import MjpegStreamServer


def test_web_stream_serves_index_status_and_snapshot():
    server = MjpegStreamServer(host='127.0.0.1', port=0, jpeg_quality=75)
    server.start()
    try:
        base = f'http://127.0.0.1:{server.port}'
        frame = np.zeros((120, 160, 3), dtype=np.uint8)
        frame[:, :, 1] = 180
        server.update(frame, {'mode': 'HAND_CONTROL', 'active_command': 'MOVE OUT'})

        with urllib.request.urlopen(f'{base}/') as resp:
            html = resp.read().decode('utf-8')
            assert resp.status == 200
            assert '/stream.mjpg' in html
            assert 'overhead-map' in html

        with urllib.request.urlopen(f'{base}/status.json') as resp:
            data = json.loads(resp.read().decode('utf-8'))
            assert data['mode'] == 'HAND_CONTROL'
            assert data['active_command'] == 'MOVE OUT'

        with urllib.request.urlopen(f'{base}/snapshot.jpg') as resp:
            jpg = resp.read()
            assert resp.status == 200
            assert jpg[:2] == b'\xff\xd8'  # JPEG SOI marker
    finally:
        server.stop()
