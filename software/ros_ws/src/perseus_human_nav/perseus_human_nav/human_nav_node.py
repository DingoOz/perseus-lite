"""ROS 2 node for human hand-signal control, safe nearest-human following, and terrain nav."""

from __future__ import annotations

import json
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import TwistStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from perseus_human_nav.audio import CommandAcknowledger
from perseus_human_nav.camera import open_c920_camera
from perseus_human_nav.controller import (
    ControlOutput,
    ControllerConfig,
    HumanNavController,
    compute_forward_min_range,
    scan_to_base_xy,
)
from perseus_human_nav.pose_signals import PoseSignalTracker
from perseus_human_nav.terrain import (
    CaptureSession,
    PathEstimator,
    TerrainInferenceEngine,
    draw_safe_path_arrow,
)
from perseus_human_nav.web_stream import MjpegStreamServer, get_local_ip_addresses


def resolve_pose_model_dir(configured: str) -> Path:
    """Locate MediaPipe .task models in configured path or standard fallback locations."""
    if configured.strip():
        return Path(configured).expanduser()

    here = Path(__file__).resolve()
    candidates = [
        Path.home() / '.cache' / 'perseus_human_nav' / 'models' / 'pose',
        Path.cwd() / 'models' / 'pose',
        here.parents[4] / 'models' / 'pose'
        if len(here.parents) > 4
        else Path('models/pose'),
        Path.home() / 'Programming' / 'simple_nav_plan_b' / 'models' / 'pose',
    ]
    for cand in candidates:
        if (cand / 'pose_landmarker_lite.task').exists() and (
            cand / 'gesture_recognizer.task'
        ).exists():
            return cand
    return candidates[0]


def render_hud(
    frame_bgr: np.ndarray,
    pose_tracker: PoseSignalTracker,
    pose_result: dict,
    ctrl: ControlOutput,
    fps: float,
    enable_cmd_vel: bool,
    terrain_engine: TerrainInferenceEngine | None = None,
    terrain_mask: np.ndarray | None = None,
    path_info: dict | None = None,
    terrain_alpha: float = 0.40,
    recording: bool = False,
) -> np.ndarray:
    """Render skeletons, nearest human, optional terrain overlay, and safety/velocity HUD."""
    h, w = frame_bgr.shape[:2]
    if terrain_engine is not None and terrain_mask is not None:
        mask_full = cv2.resize(terrain_mask, (w, h), interpolation=cv2.INTER_NEAREST)
        color_mask = terrain_engine.lut_bgr[
            np.clip(mask_full, 0, len(terrain_engine.lut_bgr) - 1)
        ]
        canvas = cv2.addWeighted(
            frame_bgr, 1.0 - terrain_alpha, color_mask, terrain_alpha, 0.0
        )
    else:
        canvas = frame_bgr.copy()

    pose_tracker.draw(canvas, pose_result, x_offset=0, panel_w=w)

    if path_info is not None:
        draw_safe_path_arrow(
            canvas,
            w,
            h,
            path_info,
            human_command=str(pose_result.get('active_command', 'NONE')),
        )

    # Bottom-left status box (mode, velocity, lidar, dry-run badge).
    box_h = 84
    y0 = max(0, h - box_h - 8)
    overlay = canvas.copy()
    cv2.rectangle(overlay, (8, y0), (min(w - 8, 390), h - 8), (18, 18, 18), -1)
    canvas = cv2.addWeighted(overlay, 0.70, canvas, 0.30, 0.0)

    drive_tag = 'LIVE' if enable_cmd_vel else 'DRY-RUN'
    mode_color = (
        (60, 235, 90)
        if ctrl.active_mode == 'FOLLOW'
        else (50, 60, 240)
        if ctrl.active_mode == 'STOP'
        else (80, 225, 255)
    )
    cv2.putText(
        canvas,
        f'MODE: {ctrl.active_mode} [{drive_tag}] | {fps:4.1f} FPS',
        (16, y0 + 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        mode_color,
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f'CMD: v={ctrl.linear_x:+.2f} m/s  w={ctrl.angular_z:+.2f} rad/s ({ctrl.status})',
        (16, y0 + 46),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        (240, 240, 240),
        1,
        cv2.LINE_AA,
    )

    lidar_dist = (
        f'{ctrl.lidar_min_range_m:.2f}m' if ctrl.lidar_min_range_m is not None else '--'
    )
    lidar_color = (
        (50, 60, 240)
        if ctrl.lidar_status in {'STOP', 'NO_SCAN_STOP'}
        else (40, 195, 245)
        if ctrl.lidar_status in {'SLOW', 'NO_LIDAR'}
        else (70, 225, 90)
    )
    cv2.putText(
        canvas,
        f'LIDAR: {ctrl.lidar_status} ({lidar_dist}) | Humans: {pose_result.get("humans_detected", 0)}',
        (16, y0 + 70),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        lidar_color,
        1,
        cv2.LINE_AA,
    )

    if recording:
        cv2.rectangle(canvas, (w - 86, 10), (w - 10, 36), (20, 20, 20), -1)
        cv2.circle(canvas, (w - 70, 23), 6, (40, 40, 240), -1, cv2.LINE_AA)
        cv2.putText(
            canvas,
            'REC',
            (w - 56, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.52,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )

    return canvas


class HumanNavNode(Node):
    """ROS 2 node connecting Logitech C920, MediaPipe signals/follow, and twist_mux."""

    def __init__(self) -> None:
        super().__init__('human_nav_node')

        # Camera / input parameters
        self._camera_device = str(self.declare_parameter('camera_device', 'auto').value)
        self._image_topic = str(self.declare_parameter('image_topic', '').value)
        self._camera_width = int(self.declare_parameter('camera_width', 640).value)
        self._camera_height = int(self.declare_parameter('camera_height', 480).value)
        self._camera_fps = float(self.declare_parameter('camera_fps', 30.0).value)
        self._camera_vfov_deg = float(
            self.declare_parameter('camera_vfov_deg', 49.0).value
        )
        self._use_mjpg = bool(self.declare_parameter('use_mjpg', True).value)

        # Output / debug parameters
        self._cmd_vel_topic = str(
            self.declare_parameter('cmd_vel_topic', '/human_vel').value
        )
        self._base_frame = str(self.declare_parameter('base_frame', 'base_link').value)
        self._scan_topic = str(
            self.declare_parameter('scan_topic', '/scan_filtered').value
        )
        self._enable_cmd_vel = bool(
            self.declare_parameter('enable_cmd_vel', False).value
        )
        self._publish_annotated = bool(
            self.declare_parameter('publish_annotated', True).value
        )
        self._show_window = bool(self.declare_parameter('show_window', False).value)
        self._capture_dir = str(self.declare_parameter('capture_dir', '').value)
        self._web_stream_enabled = bool(
            self.declare_parameter('web_stream_enabled', True).value
        )
        self._web_stream_host = str(
            self.declare_parameter('web_stream_host', '0.0.0.0').value
        )
        self._web_stream_port = int(
            self.declare_parameter('web_stream_port', 8085).value
        )
        self._web_stream_jpeg_quality = int(
            self.declare_parameter('web_stream_jpeg_quality', 80).value
        )

        # Command acknowledgement audio (OpenRA WAVs if present, else built-in chimes)
        audio_enabled = bool(self.declare_parameter('audio_enabled', True).value)
        audio_sounds_dir = str(self.declare_parameter('audio_sounds_dir', '').value)
        audio_cooldown_sec = float(
            self.declare_parameter('audio_cooldown_sec', 4.0).value
        )
        audio_device = str(self.declare_parameter('audio_device', 'auto').value)
        audio_volume = float(self.declare_parameter('audio_volume', 0.70).value)

        # Pose / gesture parameters
        pose_model_dir_str = str(self.declare_parameter('pose_model_dir', '').value)
        num_poses = int(self.declare_parameter('max_humans', 3).value)
        require_precursor = bool(
            self.declare_parameter('require_precursor', True).value
        )
        precursor_hold_sec = float(
            self.declare_parameter('precursor_hold_sec', 0.6).value
        )
        arm_timeout_sec = float(self.declare_parameter('arm_timeout_sec', 6.0).value)
        known_torso_m = float(self.declare_parameter('known_torso_m', 0.52).value)

        # Optional terrain segmentation parameters (simple_nav_plan_b)
        terrain_model_dir_str = str(
            self.declare_parameter('terrain_model_dir', '').value
        )
        terrain_backend = str(self.declare_parameter('terrain_backend', 'onnx').value)
        terrain_device = str(self.declare_parameter('terrain_device', 'CPU').value)
        self._terrain_alpha = float(self.declare_parameter('terrain_alpha', 0.40).value)

        # Controller parameters
        ctrl_cfg = ControllerConfig(
            mode=str(self.declare_parameter('mode', 'hybrid').value),
            hand_linear_speed=float(
                self.declare_parameter('hand_linear_speed', 0.25).value
            ),
            hand_angular_speed=float(
                self.declare_parameter('hand_angular_speed', 0.60).value
            ),
            invert_turn=bool(self.declare_parameter('invert_turn', False).value),
            follow_target_distance_m=float(
                self.declare_parameter('follow_target_distance_m', 1.4).value
            ),
            follow_min_distance_m=float(
                self.declare_parameter('follow_min_distance_m', 0.95).value
            ),
            follow_distance_deadband_m=float(
                self.declare_parameter('follow_distance_deadband_m', 0.20).value
            ),
            follow_center_deadband=float(
                self.declare_parameter('follow_center_deadband', 0.08).value
            ),
            follow_linear_kp=float(
                self.declare_parameter('follow_linear_kp', 0.35).value
            ),
            follow_angular_kp=float(
                self.declare_parameter('follow_angular_kp', 1.6).value
            ),
            follow_max_linear_speed=float(
                self.declare_parameter('follow_max_linear_speed', 0.35).value
            ),
            follow_max_angular_speed=float(
                self.declare_parameter('follow_max_angular_speed', 0.70).value
            ),
            target_lost_timeout_sec=float(
                self.declare_parameter('target_lost_timeout_sec', 0.8).value
            ),
            safety_stop_distance_m=float(
                self.declare_parameter('safety_stop_distance_m', 0.58).value
            ),
            safety_slow_distance_m=float(
                self.declare_parameter('safety_slow_distance_m', 0.85).value
            ),
            safety_sector_half_angle_deg=float(
                self.declare_parameter('safety_sector_half_angle_deg', 25.0).value
            ),
            lidar_timeout_sec=float(
                self.declare_parameter('lidar_timeout_sec', 1.0).value
            ),
            require_lidar=bool(self.declare_parameter('require_lidar', False).value),
        )
        self._controller = HumanNavController(ctrl_cfg)

        self._audio = CommandAcknowledger(
            enabled=audio_enabled,
            sounds_dir=audio_sounds_dir,
            cooldown_sec=audio_cooldown_sec,
            alsa_device=audio_device,
            volume=audio_volume,
        )
        self.get_logger().info(
            f'Audio ack ready: enabled={audio_enabled}, device={self._audio.alsa_device}, '
            f'cooldown={audio_cooldown_sec:.1f}s, custom_wavs={self._audio.custom_sound_count}'
        )

        pose_dir = resolve_pose_model_dir(pose_model_dir_str)
        self._tracker = PoseSignalTracker(
            pose_dir,
            num_poses=num_poses,
            require_precursor=require_precursor,
            precursor_hold_sec=precursor_hold_sec,
            arm_timeout_sec=arm_timeout_sec,
            camera_vfov_deg=self._camera_vfov_deg,
            known_torso_m=known_torso_m,
        )
        self.get_logger().info(
            f'Loaded MediaPipe pose & gesture models from {pose_dir} '
            f'(max_humans={num_poses}, require_precursor={require_precursor})'
        )

        self._terrain_engine: TerrainInferenceEngine | None = None
        self._path_estimator: PathEstimator | None = None
        if terrain_model_dir_str.strip():
            tdir = Path(terrain_model_dir_str).expanduser()
            self._terrain_engine = TerrainInferenceEngine(
                tdir, backend=terrain_backend, device=terrain_device
            )
            self._path_estimator = PathEstimator(self._terrain_engine.class_names)
            self.get_logger().info(
                f'Loaded terrain model from {tdir} '
                f'({self._terrain_engine.backend}:{self._terrain_engine.device_label})'
            )

        self._bridge = CvBridge()
        self._vel_pub = self.create_publisher(TwistStamped, self._cmd_vel_topic, 10)
        self._cmd_pub = self.create_publisher(String, '/human_nav/command', 10)
        self._img_pub = (
            self.create_publisher(Image, '/human_nav/annotated_image', 5)
            if self._publish_annotated
            else None
        )

        self._lidar_min_range_m: float | None = None
        self._lidar_points_xy: list[list[float]] = []
        self._lidar_last_rx: float | None = None
        self._scan_sub = self.create_subscription(
            LaserScan, self._scan_topic, self._on_scan, qos_profile_sensor_data
        )

        self._cap: cv2.VideoCapture | None = None
        self._img_sub = None
        self._source_desc = ''
        if self._image_topic.strip():
            self._source_desc = f'ros:{self._image_topic}'
            self._img_sub = self.create_subscription(
                Image, self._image_topic, self._on_image, qos_profile_sensor_data
            )
            self.get_logger().info(f'Subscribed to camera topic: {self._image_topic}')
        else:
            self._cap, self._source_desc = open_c920_camera(
                device=self._camera_device,
                width=self._camera_width,
                height=self._camera_height,
                fps=self._camera_fps,
                use_mjpg=self._use_mjpg,
            )
            period = 1.0 / max(1.0, self._camera_fps)
            self._timer = self.create_timer(period, self._on_timer)
            self.get_logger().info(f'Opened camera: {self._source_desc}')

        self._capture_session: CaptureSession | None = None
        if self._capture_dir.strip():
            self._capture_session = CaptureSession(
                Path(self._capture_dir).expanduser(), self._source_desc
            )

        self._web_stream: MjpegStreamServer | None = None
        if self._web_stream_enabled:
            self._web_stream = MjpegStreamServer(
                host=self._web_stream_host,
                port=self._web_stream_port,
                jpeg_quality=self._web_stream_jpeg_quality,
            )
            self._web_stream.start()
            ips = get_local_ip_addresses()
            urls = ', '.join(f'http://{ip}:{self._web_stream.port}/' for ip in ips)
            self.get_logger().info(f'Live web viewer ready at: {urls}')

        self._ema_fps = 0.0
        self._last_frame_t = time.monotonic()
        self._was_publishing_vel = False

        self.get_logger().info(
            f'HumanNavNode ready: mode={ctrl_cfg.mode}, '
            f'enable_cmd_vel={self._enable_cmd_vel}, cmd_vel_topic={self._cmd_vel_topic}'
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self._lidar_min_range_m = compute_forward_min_range(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            sector_half_angle_deg=self._controller.cfg.safety_sector_half_angle_deg,
        )
        self._lidar_points_xy = scan_to_base_xy(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            upside_down=True,
            max_points=240,
        )
        self._lidar_last_rx = time.monotonic()

    def _on_image(self, msg: Image) -> None:
        frame = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self._process_frame(frame)

    def _on_timer(self) -> None:
        if self._cap is None:
            return
        ok, frame = self._cap.read()
        if not ok or frame is None:
            self.get_logger().warn(
                'Failed to read frame from camera', throttle_duration_sec=2.0
            )
            return
        self._process_frame(frame)

    def _publish_twist(self, linear_x: float, angular_z: float) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._base_frame
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._vel_pub.publish(msg)

    def _process_frame(self, frame_bgr: np.ndarray) -> None:
        now = time.monotonic()
        dt = max(1e-4, now - self._last_frame_t)
        self._last_frame_t = now
        inst_fps = 1.0 / dt
        self._ema_fps = (
            inst_fps if self._ema_fps == 0.0 else 0.85 * self._ema_fps + 0.15 * inst_fps
        )

        pose_result = self._tracker.process(frame_bgr)

        terrain_mask = None
        path_info = None
        if self._terrain_engine is not None and self._path_estimator is not None:
            terrain_mask, _ = self._terrain_engine.predict(frame_bgr)
            path_info = self._path_estimator.estimate(terrain_mask)

        lidar_age = (
            (now - self._lidar_last_rx) if self._lidar_last_rx is not None else None
        )
        ctrl = self._controller.step(
            pose_result,
            now=now,
            lidar_min_range_m=self._lidar_min_range_m,
            lidar_age_sec=lidar_age,
        )

        ack_cmd = str(pose_result.get('active_command', 'NONE'))
        if ack_cmd == 'NONE' and pose_result.get('emergency_stop'):
            ack_cmd = str(pose_result.get('emergency_stop_command', 'HALT'))
        if ack_cmd != 'NONE':
            self._audio.acknowledge(ack_cmd, now=now)

        if self._enable_cmd_vel:
            if ctrl.should_publish:
                self._publish_twist(ctrl.linear_x, ctrl.angular_z)
                self._was_publishing_vel = True
            elif self._was_publishing_vel:
                # Send one explicit zero twist when transitioning back to idle.
                self._publish_twist(0.0, 0.0)
                self._was_publishing_vel = False

        nearest = pose_result.get('nearest_human')
        h_img, w_img = frame_bgr.shape[:2]
        aspect = float(w_img) / max(1.0, float(h_img))
        hfov_rad = 2.0 * math.atan(
            math.tan(math.radians(self._camera_vfov_deg) * 0.5) * aspect
        )
        humans_map = []
        for obs in pose_result.get('all_humans') or []:
            bearing = (0.5 - obs.center_x) * hfov_rad
            hx = obs.estimated_distance_m * math.cos(bearing)
            hy = obs.estimated_distance_m * math.sin(bearing)
            humans_map.append(
                {
                    'x': round(hx, 2),
                    'y': round(hy, 2),
                    'dist': obs.estimated_distance_m,
                    'nearest': nearest is not None and obs.index == nearest.index,
                }
            )
        lidar_fresh = (
            lidar_age is not None
            and lidar_age <= self._controller.cfg.lidar_timeout_sec
        )
        status_payload = {
            'mode': ctrl.active_mode,
            'status': ctrl.status,
            'active_command': pose_result.get('active_command', 'NONE'),
            'arm_state': pose_result.get('arm_state', 'IDLE'),
            'humans_detected': pose_result.get('humans_detected', 0),
            'nearest_distance_m': (
                nearest.estimated_distance_m if nearest is not None else None
            ),
            'linear_x': ctrl.linear_x,
            'angular_z': ctrl.angular_z,
            'lidar_status': ctrl.lidar_status,
            'lidar_min_range_m': ctrl.lidar_min_range_m,
            'enable_cmd_vel': self._enable_cmd_vel,
            'map': {
                'lidar_xy': self._lidar_points_xy if lidar_fresh else [],
                'humans': humans_map,
                'safety_stop_m': self._controller.cfg.safety_stop_distance_m,
                'safety_slow_m': self._controller.cfg.safety_slow_distance_m,
                'safety_half_angle_deg': self._controller.cfg.safety_sector_half_angle_deg,
                'follow_target_m': self._controller.cfg.follow_target_distance_m,
                'camera_hfov_deg': round(math.degrees(hfov_rad), 1),
            },
        }
        cmd_msg = String()
        cmd_msg.data = json.dumps(status_payload)
        self._cmd_pub.publish(cmd_msg)

        need_canvas = (
            self._img_pub is not None
            or self._show_window
            or self._capture_session is not None
            or self._web_stream is not None
        )
        if need_canvas:
            canvas = render_hud(
                frame_bgr=frame_bgr,
                pose_tracker=self._tracker,
                pose_result=pose_result,
                ctrl=ctrl,
                fps=self._ema_fps,
                enable_cmd_vel=self._enable_cmd_vel,
                terrain_engine=self._terrain_engine,
                terrain_mask=terrain_mask,
                path_info=path_info,
                terrain_alpha=self._terrain_alpha,
                recording=self._capture_session is not None,
            )
            if self._img_pub is not None:
                img_msg = self._bridge.cv2_to_imgmsg(canvas, encoding='bgr8')
                img_msg.header.stamp = self.get_clock().now().to_msg()
                img_msg.header.frame_id = 'c920_camera_frame'
                self._img_pub.publish(img_msg)

            if self._web_stream is not None:
                self._web_stream.update(canvas, status_payload)

            if self._capture_session is not None:
                self._capture_session.write_frame(frame_bgr, canvas, status_payload)

            if self._show_window:
                cv2.imshow('Perseus Lite - Human Nav (C920)', canvas)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord('q'), 27):
                    rclpy.shutdown()
                elif key == ord('p'):
                    self._tracker.require_precursor = (
                        not self._tracker.require_precursor
                    )
                    self.get_logger().info(
                        f'require_precursor -> {self._tracker.require_precursor}'
                    )

    def destroy_node(self) -> bool:
        if self._enable_cmd_vel and self._was_publishing_vel:
            try:
                self._publish_twist(0.0, 0.0)
            except Exception:
                pass
        if self._web_stream is not None:
            self._web_stream.stop()
        self._audio.close()
        if self._capture_session is not None:
            self._capture_session.close()
        if self._cap is not None:
            self._cap.release()
        self._tracker.close()
        if self._show_window:
            cv2.destroyAllWindows()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HumanNavNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
