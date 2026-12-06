"""Dedicated curses cockpit TUI for Perseus Lite Human Nav (hand controls + follow).

Runs over SSH with zero GUI dependencies. Launches/stops `human_nav.launch.py`
in its own process group and displays live telemetry from `/human_nav/command`.
"""

from __future__ import annotations

from collections import deque
import curses
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

from perseus_human_nav.web_stream import get_local_ip_addresses

PRESETS: dict[str, dict[str, object]] = {
    '1': {
        'label': 'Dry-Run Hand Controls (wheels OFF)',
        'mode': 'hand_control',
        'enable_cmd_vel': False,
        'require_precursor': False,
    },
    '2': {
        'label': 'Live Hand Controls (wheels ON)',
        'mode': 'hand_control',
        'enable_cmd_vel': True,
        'require_precursor': None,
    },
    '3': {
        'label': 'Live Follow Nearest Human (wheels ON)',
        'mode': 'follow',
        'enable_cmd_vel': True,
        'require_precursor': None,
    },
    '4': {
        'label': 'Live Hybrid (Hand + FILE/RALLY Follow)',
        'mode': 'hybrid',
        'enable_cmd_vel': True,
        'require_precursor': None,
    },
}

HAND_CHEATSHEET: tuple[tuple[str, str], ...] = (
    ('Point at camera', 'Arm signals (0.6s)'),
    ('Thumb Up', 'MOVE OUT (forward)'),
    ('Point / Arm Left', 'FLANK LEFT'),
    ('Point / Arm Right', 'FLANK RIGHT'),
    ('Point Up / Wave', 'FILE / RALLY (follow)'),
    ('Open Palm / Fist', 'HALT / FREEZE (stop)'),
    ('Victory (V)', 'OBSERVE (hold)'),
)


def build_launch_argv(
    mode: str,
    enable_cmd_vel: bool,
    require_precursor: bool,
    require_lidar: bool,
    web_stream_port: int = 8085,
) -> list[str]:
    """Build the `ros2 launch` argv for a chosen Human Nav preset."""
    return [
        'ros2',
        'launch',
        'perseus_human_nav',
        'human_nav.launch.py',
        f'mode:={mode}',
        f'enable_cmd_vel:={"True" if enable_cmd_vel else "False"}',
        f'require_precursor:={"True" if require_precursor else "False"}',
        f'require_lidar:={"True" if require_lidar else "False"}',
        'web_stream_enabled:=True',
        f'web_stream_port:={int(web_stream_port)}',
    ]


def format_velocity_bar(value: float, max_abs: float, width: int = 16) -> str:
    """Render a centered ASCII gauge for linear or angular velocity."""
    half = max(2, width // 2)
    norm = max(-1.0, min(1.0, value / max(1e-6, max_abs)))
    filled = int(round(abs(norm) * half))
    if norm < 0:
        left = ' ' * (half - filled) + '<' * filled
        right = ' ' * half
    elif norm > 0:
        left = ' ' * half
        right = '>' * filled + ' ' * (half - filled)
    else:
        left = ' ' * half
        right = ' ' * half
    return f'[{left}|{right}]'


class _CommandTelemetry:
    """Background rclpy subscriber for `/human_nav/command` JSON telemetry."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest: dict = {}
        self._last_rx: float | None = None
        self._error: str = ''
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(
            target=self._run, name='human_nav_tui_ros', daemon=True
        )
        self._thread.start()

    def _run(self) -> None:
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from std_msgs.msg import String
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._error = f'ROS monitor unavailable: {exc}'
            return

        ctx = Context()
        try:
            rclpy.init(context=ctx)
            node = Node('human_nav_tui_monitor', context=ctx)

            def _on_msg(msg: String) -> None:
                try:
                    data = json.loads(msg.data)
                except json.JSONDecodeError:
                    return
                with self._lock:
                    self._latest = data
                    self._last_rx = time.monotonic()

            node.create_subscription(String, '/human_nav/command', _on_msg, 10)
            executor = SingleThreadedExecutor(context=ctx)
            executor.add_node(node)
            while not self._stop.is_set() and ctx.ok():
                executor.spin_once(timeout_sec=0.1)
            executor.shutdown()
            node.destroy_node()
            rclpy.try_shutdown(context=ctx)
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                self._error = f'ROS monitor stopped: {exc}'

    def snapshot(self) -> tuple[dict, float | None, str]:
        with self._lock:
            age = (
                (time.monotonic() - self._last_rx)
                if self._last_rx is not None
                else None
            )
            return dict(self._latest), age, self._error

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)


class _LaunchRunner:
    """Manage one `human_nav.launch.py` child process group and tail its logs."""

    def __init__(self, max_logs: int = 80) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None
        self._logs: deque[str] = deque(maxlen=max_logs)
        self._active_label: str = 'STOPPED'
        self._reader: threading.Thread | None = None

    @property
    def is_running(self) -> bool:
        with self._lock:
            return self._proc is not None and self._proc.poll() is None

    @property
    def active_label(self) -> str:
        with self._lock:
            if self._proc is not None and self._proc.poll() is not None:
                self._active_label = f'EXITED ({self._proc.returncode})'
            return self._active_label

    def logs(self) -> list[str]:
        with self._lock:
            return list(self._logs)

    def start(self, argv: list[str], label: str) -> None:
        self.stop()
        with self._lock:
            self._logs.append(f'>>> Starting: {label}')
            self._active_label = label
            self._proc = subprocess.Popen(
                argv,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True,
                cwd=str(Path.cwd()),
            )
            proc = self._proc

        def _tail() -> None:
            assert proc.stdout is not None
            for line in proc.stdout:
                text = line.rstrip('\r\n')
                if text:
                    with self._lock:
                        self._logs.append(text)

        self._reader = threading.Thread(target=_tail, daemon=True)
        self._reader.start()

    def stop(self) -> None:
        with self._lock:
            proc = self._proc
        if proc is None:
            return
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=2.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
        with self._lock:
            self._proc = None
            self._active_label = 'STOPPED'
            self._logs.append('>>> Stopped human_nav_node.')


def _safe_addnstr(win, y: int, x: int, text: str, max_len: int, attr: int = 0) -> None:
    h, w = win.getmaxyx()
    if y < 0 or y >= h or x >= w or max_len <= 0:
        return
    avail = min(max_len, w - x - 1)
    if avail <= 0:
        return
    try:
        win.addnstr(y, x, text, avail, attr)
    except curses.error:
        pass


def _run_tui(stdscr) -> None:
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(100)

    has_color = curses.has_colors()
    if has_color:
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_CYAN, -1)
        curses.init_pair(2, curses.COLOR_GREEN, -1)
        curses.init_pair(3, curses.COLOR_YELLOW, -1)
        curses.init_pair(4, curses.COLOR_RED, -1)
        curses.init_pair(5, curses.COLOR_WHITE, curses.COLOR_BLUE)

    c_cyan = curses.color_pair(1) if has_color else 0
    c_green = curses.color_pair(2) if has_color else 0
    c_yellow = curses.color_pair(3) if has_color else 0
    c_red = curses.color_pair(4) if has_color else 0
    c_header = (curses.color_pair(5) | curses.A_BOLD) if has_color else curses.A_REVERSE

    telemetry = _CommandTelemetry()
    telemetry.start()
    runner = _LaunchRunner()

    require_precursor = True
    require_lidar = False
    web_port = 8085
    ip = get_local_ip_addresses()[0]
    web_url = f'http://{ip}:{web_port}/'
    status_msg = 'Press [1] Dry-Run, [2] Live Hand, [3] Live Follow, [4] Live Hybrid, [s] Stop, [q] Quit'

    try:
        while True:
            key = stdscr.getch()
            if key != -1:
                ch = chr(key).lower() if 0 <= key < 256 else ''
                if ch == 'q':
                    break
                if ch in ('s', ' '):
                    runner.stop()
                    status_msg = 'Stopped human_nav_node.'
                elif ch == 'p':
                    require_precursor = not require_precursor
                    status_msg = (
                        f'Precursor arming set to {"ON" if require_precursor else "OFF"} '
                        '(press 2/3/4 to restart with new setting)'
                    )
                elif ch == 'l':
                    require_lidar = not require_lidar
                    status_msg = (
                        f'Require lidar set to {"ON" if require_lidar else "OFF"} '
                        '(press 1/2/3/4 to restart with new setting)'
                    )
                elif ch in PRESETS:
                    preset = PRESETS[ch]
                    prec = (
                        require_precursor
                        if preset['require_precursor'] is None
                        else bool(preset['require_precursor'])
                    )
                    argv = build_launch_argv(
                        mode=str(preset['mode']),
                        enable_cmd_vel=bool(preset['enable_cmd_vel']),
                        require_precursor=prec,
                        require_lidar=require_lidar,
                        web_stream_port=web_port,
                    )
                    runner.start(argv, str(preset['label']))
                    status_msg = f'Launched: {preset["label"]}'

            data, age, ros_err = telemetry.snapshot()
            fresh = age is not None and age < 2.0

            stdscr.erase()
            h, w = stdscr.getmaxyx()

            # Header bar
            title = f' PERSEUS LITE — HUMAN NAV COCKPIT   |   Web Viewer: {web_url} '
            _safe_addnstr(stdscr, 0, 0, title.ljust(max(0, w - 1)), w - 1, c_header)

            # Row 2: Process & option toggles
            proc_attr = c_green | curses.A_BOLD if runner.is_running else c_yellow
            _safe_addnstr(
                stdscr,
                2,
                2,
                f'Process: {runner.active_label}',
                w - 4,
                proc_attr,
            )
            _safe_addnstr(
                stdscr,
                3,
                2,
                f'Options: [p] Precursor Arming={"ON" if require_precursor else "OFF"}   '
                f'[l] Require Lidar={"ON" if require_lidar else "OFF"}',
                w - 4,
                c_cyan,
            )

            # Row 5: Controls strip
            _safe_addnstr(
                stdscr,
                5,
                2,
                '[1] Dry-Run Hand   [2] Live Hand   [3] Live Follow   [4] Live Hybrid   [s/Space] STOP   [q] Quit',
                w - 4,
                curses.A_BOLD,
            )

            # Split middle area: Left = Live Telemetry, Right = Hand Signals Cheat Sheet
            mid_y = 7
            split_x = max(44, int(w * 0.58))

            _safe_addnstr(
                stdscr,
                mid_y,
                2,
                '=== LIVE TELEMETRY (/human_nav/command) ===',
                split_x - 3,
                c_cyan | curses.A_BOLD,
            )
            if ros_err:
                _safe_addnstr(stdscr, mid_y + 1, 2, ros_err, split_x - 3, c_red)
            elif not fresh:
                _safe_addnstr(
                    stdscr,
                    mid_y + 1,
                    2,
                    'Waiting for /human_nav/command ... (press 1-4 to launch)',
                    split_x - 3,
                    c_yellow,
                )
            else:
                drive_live = bool(data.get('enable_cmd_vel', False))
                drive_str = (
                    'LIVE (/human_vel)' if drive_live else 'DRY-RUN (wheels off)'
                )
                drive_attr = (c_green if drive_live else c_yellow) | curses.A_BOLD
                _safe_addnstr(
                    stdscr,
                    mid_y + 1,
                    2,
                    f'Drive Gate : {drive_str}',
                    split_x - 3,
                    drive_attr,
                )

                mode = str(data.get('mode', '--'))
                status = str(data.get('status', '--'))
                arm_state = str(data.get('arm_state', '--'))
                cmd = str(data.get('active_command', 'NONE'))
                cmd_attr = (
                    c_red | curses.A_BOLD
                    if cmd in {'HALT', 'FREEZE', 'GET DOWN'}
                    else c_green | curses.A_BOLD
                    if cmd != 'NONE'
                    else 0
                )
                _safe_addnstr(
                    stdscr, mid_y + 2, 2, f'Mode       : {mode} ({status})', split_x - 3
                )
                _safe_addnstr(
                    stdscr, mid_y + 3, 2, f'Arm State  : {arm_state}', split_x - 3
                )
                _safe_addnstr(
                    stdscr, mid_y + 4, 2, f'Signal     : {cmd}', split_x - 3, cmd_attr
                )

                vx = float(data.get('linear_x', 0.0))
                wz = float(data.get('angular_z', 0.0))
                _safe_addnstr(
                    stdscr,
                    mid_y + 5,
                    2,
                    f'Linear  v  : {vx:+.2f} m/s   {format_velocity_bar(vx, 0.40)}',
                    split_x - 3,
                )
                _safe_addnstr(
                    stdscr,
                    mid_y + 6,
                    2,
                    f'Angular w  : {wz:+.2f} rad/s {format_velocity_bar(wz, 0.70)}',
                    split_x - 3,
                )

                humans = int(data.get('humans_detected', 0))
                ndist = data.get('nearest_distance_m')
                ndist_s = f'~{float(ndist):.1f} m' if ndist is not None else '--'
                _safe_addnstr(
                    stdscr,
                    mid_y + 7,
                    2,
                    f'Humans     : {humans} detected  |  Nearest: {ndist_s}',
                    split_x - 3,
                )

                lstatus = str(data.get('lidar_status', '--'))
                ldist = data.get('lidar_min_range_m')
                ldist_s = f'{float(ldist):.2f} m' if ldist is not None else '--'
                l_attr = (
                    c_red | curses.A_BOLD
                    if lstatus in {'STOP', 'NO_SCAN_STOP'}
                    else c_yellow
                    if lstatus in {'SLOW', 'NO_LIDAR'}
                    else c_green
                )
                _safe_addnstr(
                    stdscr,
                    mid_y + 8,
                    2,
                    f'Lidar Gate : {lstatus} ({ldist_s})',
                    split_x - 3,
                    l_attr,
                )

            # Right pane: TC 3-21.60 hand signals
            if w > split_x + 20:
                _safe_addnstr(
                    stdscr,
                    mid_y,
                    split_x,
                    '=== TC 3-21.60 SIGNALS ===',
                    w - split_x - 2,
                    c_cyan | curses.A_BOLD,
                )
                for idx, (gesture, action) in enumerate(HAND_CHEATSHEET):
                    _safe_addnstr(
                        stdscr,
                        mid_y + 1 + idx,
                        split_x,
                        f'{gesture:<18} -> {action}',
                        w - split_x - 2,
                    )

            # Bottom pane: Node logs
            log_top = mid_y + 10
            if h > log_top + 3:
                _safe_addnstr(
                    stdscr,
                    log_top,
                    2,
                    '=== NODE LOGS ===',
                    w - 4,
                    c_cyan | curses.A_BOLD,
                )
                log_lines = runner.logs()
                avail_rows = h - log_top - 3
                for i, line in enumerate(log_lines[-avail_rows:]):
                    _safe_addnstr(stdscr, log_top + 1 + i, 2, line, w - 4)

            # Footer status bar
            _safe_addnstr(
                stdscr, h - 1, 0, f' {status_msg}'.ljust(max(0, w - 1)), w - 1, c_header
            )
            stdscr.refresh()
    finally:
        runner.stop()
        telemetry.stop()


def main() -> None:
    curses.wrapper(_run_tui)


if __name__ == '__main__':
    main()
