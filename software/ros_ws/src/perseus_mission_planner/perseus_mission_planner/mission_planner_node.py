"""ROS 2 node for interactive SLAM mapping, waypoint mission planning, ISR, and AAR."""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from typing import Any

from action_msgs.msg import GoalStatus
import cv2
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image as RosImage
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from perseus_mission_planner.aar_generator import (
    generate_after_action_report,
    list_ollama_models,
)
from perseus_mission_planner.camera import open_camera
from perseus_mission_planner.detector import (
    CaptureDeduplicator,
    DEFAULT_ITEMS_OF_INTEREST,
    Detection,
    ReconDetector,
    annotate_detections,
)
from perseus_mission_planner.mission_core import (
    MissionPhase,
    MissionState,
    Waypoint,
    WaypointStatus,
    render_map_snapshot,
    sanitize_slug,
    utc_now_iso,
)
from perseus_mission_planner.web_ui import MissionWebServer, guess_local_ip


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class MissionPlannerNode(Node):
    """Coordinates SLAM map visualization, Nav2 waypoint execution, ISR, and AAR."""

    def __init__(self) -> None:
        super().__init__('mission_planner_node')

        # Declare parameters
        self.declare_parameter('web_host', '0.0.0.0')
        self.declare_parameter('web_port', 8086)
        self.declare_parameter('camera_device', 'auto')
        self.declare_parameter('camera_topic', '')
        self.declare_parameter('camera_width', 640)
        self.declare_parameter('camera_height', 480)
        self.declare_parameter('camera_fps', 20.0)
        self.declare_parameter('camera_use_mjpg', True)
        self.declare_parameter('enable_camera', True)

        self.declare_parameter(
            'yolo_model_path', '~/.cache/perseus_mission_planner/models/yolov8n.onnx'
        )
        self.declare_parameter('yolo_input_size', 640)
        self.declare_parameter('yolo_conf_threshold', 0.45)
        self.declare_parameter('yolo_iou_threshold', 0.45)
        self.declare_parameter('yolo_inference_hz', 4.0)
        self.declare_parameter('items_of_interest', list(DEFAULT_ITEMS_OF_INTEREST))
        self.declare_parameter('capture_cooldown_s', 8.0)
        self.declare_parameter('capture_spatial_grid_m', 1.0)

        self.declare_parameter('waypoint_timeout_s', 60.0)
        self.declare_parameter('waypoint_stuck_timeout_s', 18.0)
        self.declare_parameter('waypoint_min_progress_m', 0.12)
        self.declare_parameter('waypoint_max_retries', 1)
        self.declare_parameter('waypoint_goal_tolerance_m', 0.35)

        self.declare_parameter('ollama_url', 'http://localhost:11434')
        self.declare_parameter('ollama_model', 'qwen3.5:4b')
        self.declare_parameter('ollama_timeout_s', 180.0)
        self.declare_parameter('auto_generate_aar', True)
        self.declare_parameter('aar_min_capture_confidence', 0.75)

        self.declare_parameter('missions_dir', '~/perseus_missions')
        self.declare_parameter('maps_dir', '~/perseus_maps')
        self.declare_parameter('unit_designation', 'PERSEUS-LITE UGV RECON ELEMENT')
        self.declare_parameter(
            'classification_banner', 'UNCLASSIFIED // FOR TRAINING / EXERCISE USE'
        )
        self.declare_parameter('area_of_operations', 'LOCAL TEST RANGE')

        self.declare_parameter('teleop_max_linear_mps', 0.45)
        self.declare_parameter('teleop_max_angular_rps', 0.90)

        # Read parameters
        self.web_host = str(self.get_parameter('web_host').value)
        self.web_port = int(self.get_parameter('web_port').value)
        self.camera_device = str(self.get_parameter('camera_device').value)
        self.camera_topic = str(self.get_parameter('camera_topic').value).strip()
        self.camera_width = int(self.get_parameter('camera_width').value)
        self.camera_height = int(self.get_parameter('camera_height').value)
        self.camera_fps = float(self.get_parameter('camera_fps').value)
        self.camera_use_mjpg = bool(self.get_parameter('camera_use_mjpg').value)
        self.enable_camera = bool(self.get_parameter('enable_camera').value)

        self.yolo_inference_hz = max(
            0.5, float(self.get_parameter('yolo_inference_hz').value)
        )
        self.ollama_url = str(self.get_parameter('ollama_url').value)
        self.ollama_model = str(self.get_parameter('ollama_model').value)
        self.ollama_timeout_s = float(self.get_parameter('ollama_timeout_s').value)
        self.auto_generate_aar = bool(self.get_parameter('auto_generate_aar').value)
        self.aar_min_capture_confidence = float(
            self.get_parameter('aar_min_capture_confidence').value
        )
        self.maps_dir = Path(str(self.get_parameter('maps_dir').value)).expanduser()
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        self.teleop_max_lin = float(self.get_parameter('teleop_max_linear_mps').value)
        self.teleop_max_ang = float(self.get_parameter('teleop_max_angular_rps').value)

        # Core mission state
        self.state = MissionState(
            missions_dir=str(self.get_parameter('missions_dir').value),
            unit_designation=str(self.get_parameter('unit_designation').value),
            classification_banner=str(
                self.get_parameter('classification_banner').value
            ),
            area_of_operations=str(self.get_parameter('area_of_operations').value),
            default_waypoint_timeout_s=float(
                self.get_parameter('waypoint_timeout_s').value
            ),
            stuck_timeout_s=float(self.get_parameter('waypoint_stuck_timeout_s').value),
            min_progress_m=float(self.get_parameter('waypoint_min_progress_m').value),
            max_retries=int(self.get_parameter('waypoint_max_retries').value),
        )

        # Detector + capture deduplicator
        self.detector = ReconDetector(
            model_path=str(self.get_parameter('yolo_model_path').value),
            input_size=int(self.get_parameter('yolo_input_size').value),
            conf_threshold=float(self.get_parameter('yolo_conf_threshold').value),
            iou_threshold=float(self.get_parameter('yolo_iou_threshold').value),
            items_of_interest=list(self.get_parameter('items_of_interest').value),
        )
        self.dedup = CaptureDeduplicator(
            cooldown_s=float(self.get_parameter('capture_cooldown_s').value),
            spatial_grid_m=float(self.get_parameter('capture_spatial_grid_m').value),
        )
        self.get_logger().info(f'ISR Detector backend: {self.detector.backend_name}')
        if self.detector.load_error:
            self.get_logger().warn(self.detector.load_error)

        # Cached map state
        self._map_lock = threading.Lock()
        self._map_grid: np.ndarray | None = None
        self._map_resolution: float = 0.05
        self._map_origin_x: float = 0.0
        self._map_origin_y: float = 0.0
        self._map_version: int = 0
        self._map_explored_m2: float = 0.0
        self._map_png_bytes: bytes | None = None

        # Cached Ollama models list (refreshed in background)
        self._ollama_models: list[str] = []
        threading.Thread(
            target=self._refresh_ollama_models, daemon=True, name='ollama-probe'
        ).start()

        # Nav2 action client & active goal tracking
        self._nav_lock = threading.Lock()
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._active_goal_handle: Any = None
        self._goal_seq: int = 0
        self._aar_running: bool = False

        # TF2 listener for map -> base_link
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # ROS subscriptions & publishers
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_odom, 10)

        # Web teleop publishes to /web_vel (twist_mux priority 80)
        self._web_vel_pub = self.create_publisher(TwistStamped, '/web_vel', 10)
        self._status_pub = self.create_publisher(String, '/mission_planner/status', 10)
        self._markers_pub = self.create_publisher(
            MarkerArray, '/mission_planner/markers', 10
        )

        # Camera input (ROS topic or direct V4L2 C920 thread)
        self._stop_event = threading.Event()
        self._last_infer_time: float = 0.0
        self._latest_detections: list[Detection] = []
        self._cam_thread: threading.Thread | None = None

        if self.enable_camera and self.camera_topic:
            self.create_subscription(RosImage, self.camera_topic, self._on_ros_image, 5)
            self.get_logger().info(f'Using ROS camera topic: {self.camera_topic}')

        # Start interactive Web UI server
        self.web_server = MissionWebServer(
            host=self.web_host,
            port=self.web_port,
            get_state=self._build_web_state,
            get_map_png=self._get_map_png,
            get_mission_dir=lambda: self.state.mission_dir,
            get_aar_paths=self._get_aar_paths,
            on_add_waypoint=self._api_add_waypoint,
            on_delete_waypoint=self.state.remove_waypoint,
            on_move_waypoint=self.state.reorder_waypoint,
            on_clear_waypoints=self.state.clear_waypoints,
            on_start_mission=self._api_start_mission,
            on_pause_mission=self._api_pause_mission,
            on_resume_mission=self._api_resume_mission,
            on_skip_waypoint=self._api_skip_waypoint,
            on_end_mission=self._api_end_mission,
            on_estop=self._api_estop,
            on_save_map=self._api_save_map,
            on_generate_aar=self._api_generate_aar,
            on_update_config=self._api_update_config,
            on_teleop=self._api_teleop,
        )
        bound_port = self.web_server.start()
        ip = guess_local_ip()
        self.get_logger().info(
            f'Mission Planner Web UI listening at http://{ip}:{bound_port} '
            f'(local: http://localhost:{bound_port})'
        )

        if self.enable_camera and not self.camera_topic:
            self._cam_thread = threading.Thread(
                target=self._camera_loop, daemon=True, name='mission-camera'
            )
            self._cam_thread.start()

        # Timers: pose/watchdog tick (5 Hz) and RViz/status publish (2 Hz)
        self.create_timer(0.2, self._tick_mission)
        self.create_timer(0.5, self._publish_status_and_markers)

    # --- Helpers --------------------------------------------------------------

    def _refresh_ollama_models(self) -> None:
        self._ollama_models = list_ollama_models(self.ollama_url)

    def _get_aar_paths(self) -> tuple[Path | None, Path | None]:
        md = Path(self.state.aar_md_path) if self.state.aar_md_path else None
        pdf = Path(self.state.aar_pdf_path) if self.state.aar_pdf_path else None
        return md, pdf

    def _get_map_png(self) -> bytes | None:
        with self._map_lock:
            return self._map_png_bytes

    def _build_web_state(self) -> dict[str, Any]:
        with self._map_lock:
            h, w = (
                (int(self._map_grid.shape[0]), int(self._map_grid.shape[1]))
                if self._map_grid is not None
                else (0, 0)
            )
            map_meta = {
                'width': w,
                'height': h,
                'resolution': self._map_resolution,
                'origin_x': self._map_origin_x,
                'origin_y': self._map_origin_y,
                'version': self._map_version,
                'explored_m2': self._map_explored_m2,
            }
        return {
            'mission': self.state.to_mission_dict(),
            'trail': list(self.state.trail[-400:]),
            'map': map_meta,
            'detector': {
                'backend': self.detector.backend_name,
                'warning': self.detector.load_error,
                'items_of_interest': sorted(self.detector.items_of_interest),
            },
            'ollama_preferred': self.ollama_model,
            'ollama_models': self._ollama_models,
        }

    # --- ROS Callbacks --------------------------------------------------------

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)
        known_cells = int(np.count_nonzero(grid >= 0))
        explored_m2 = known_cells * (res * res)

        # Render PNG for web canvas (flipped vertically so +Y is up)
        img = np.full((h, w, 3), (26, 33, 42), dtype=np.uint8)
        img[(grid >= 0) & (grid < 50)] = (225, 232, 240)
        img[grid >= 50] = (18, 22, 28)
        img = np.flipud(img)
        ok, buf = cv2.imencode('.png', img)

        with self._map_lock:
            self._map_grid = grid
            self._map_resolution = res
            self._map_origin_x = ox
            self._map_origin_y = oy
            self._map_explored_m2 = explored_m2
            self._map_version += 1
            if ok:
                self._map_png_bytes = buf.tobytes()

    def _on_odom(self, msg: Odometry) -> None:
        # Used only as fallback if map->base_link TF is not yet available
        if not self.state.robot_pose.valid:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self.state.update_robot_pose(
                float(p.x), float(p.y), _quat_to_yaw(q.x, q.y, q.z, q.w)
            )

    def _update_tf_pose(self) -> None:
        try:
            tf = self._tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=0.05)
            )
            t = tf.transform.translation
            q = tf.transform.rotation
            self.state.update_robot_pose(
                float(t.x), float(t.y), _quat_to_yaw(q.x, q.y, q.z, q.w)
            )
        except TransformException:
            pass

    # --- Camera & ISR Detection ----------------------------------------------

    def _process_frame(self, frame_bgr: np.ndarray) -> None:
        now = time.monotonic()
        if (now - self._last_infer_time) >= (1.0 / self.yolo_inference_hz):
            self._last_infer_time = now
            detections = self.detector.detect(frame_bgr)
            self._latest_detections = detections

            # Record human & item-of-interest captures during active mission
            if detections and self.state.phase in {
                MissionPhase.EXECUTING,
                MissionPhase.PAUSED,
            }:
                rp = self.state.robot_pose
                ts_label = utc_now_iso()
                annotated = annotate_detections(
                    frame_bgr, detections, rp.x, rp.y, ts_label
                )
                for det in detections:
                    if self.dedup.should_capture(det.label, rp.x, rp.y, now=now):
                        self.state.record_capture(
                            frame_bgr=annotated,
                            category=det.category,
                            label=det.label,
                            confidence=det.confidence,
                            bbox_px=det.bbox_px,
                            now=now,
                        )
                self.web_server.update_frame(annotated)
                return

        rp = self.state.robot_pose
        annotated = annotate_detections(
            frame_bgr, self._latest_detections, rp.x, rp.y, utc_now_iso()
        )
        self.web_server.update_frame(annotated)

    def _on_ros_image(self, msg: RosImage) -> None:
        try:
            from cv_bridge import CvBridge  # lazy import

            if not hasattr(self, '_cv_bridge'):
                self._cv_bridge = CvBridge()
            frame = self._cv_bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self._process_frame(frame)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'ROS image conversion failed: {exc}')

    def _camera_loop(self) -> None:
        cap = None
        while not self._stop_event.is_set():
            if cap is None:
                try:
                    cap, desc = open_camera(
                        device=self.camera_device,
                        width=self.camera_width,
                        height=self.camera_height,
                        fps=self.camera_fps,
                        use_mjpg=self.camera_use_mjpg,
                    )
                    self.get_logger().info(f'Opened camera: {desc}')
                except RuntimeError as exc:
                    self.get_logger().warn(
                        f'Camera open failed ({exc}); retrying in 3s'
                    )
                    time.sleep(3.0)
                    continue
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                time.sleep(1.0)
                continue
            self._process_frame(frame)
            time.sleep(0.01)
        if cap is not None:
            cap.release()

    # --- Nav2 Waypoint Execution & Smart Give-Up -----------------------------

    def _dispatch_waypoint(self, wp: Waypoint) -> None:
        if not self._nav_client.wait_for_server(timeout_sec=1.5):
            self.get_logger().warn(
                'Nav2 /navigate_to_pose action server not ready; retrying on next tick.'
            )
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(wp.x)
        goal_msg.pose.pose.position.y = float(wp.y)
        qx, qy, qz, qw = _yaw_to_quat(wp.yaw)
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        with self._nav_lock:
            self._goal_seq += 1
            seq = self._goal_seq

        future = self._nav_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda fut, s=seq: self._on_goal_response(fut, s))

    def _on_goal_response(self, future: Any, seq: int) -> None:
        with self._nav_lock:
            if seq != self._goal_seq:
                return
        try:
            goal_handle = future.result()
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Failed to send Nav2 goal: {exc}')
            return

        if not goal_handle.accepted:
            self.get_logger().warn('Nav2 rejected waypoint goal.')
            next_wp = self.state.mark_waypoint_outcome(
                WaypointStatus.FAILED, reason='Goal rejected by Nav2'
            )
            self._advance_or_finish(next_wp)
            return

        with self._nav_lock:
            self._active_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(lambda fut, s=seq: self._on_goal_result(fut, s))

    def _on_goal_result(self, future: Any, seq: int) -> None:
        with self._nav_lock:
            if seq != self._goal_seq:
                return
            self._active_goal_handle = None

        if self.state.phase != MissionPhase.EXECUTING:
            return

        try:
            result = future.result()
            status = result.status
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'Nav2 result error: {exc}')
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            next_wp = self.state.mark_waypoint_outcome(
                WaypointStatus.REACHED, reason='Arrived at waypoint'
            )
            self._advance_or_finish(next_wp)
        elif status == GoalStatus.STATUS_ABORTED:
            wp = self.state.active_waypoint()
            if (
                wp is not None
                and self.state.monitor.attempts <= self.state.monitor.max_retries
            ):
                self.state.note_waypoint_retry('Nav2 aborted; retrying waypoint')
                self._dispatch_waypoint(wp)
            else:
                next_wp = self.state.mark_waypoint_outcome(
                    WaypointStatus.FAILED, reason='Nav2 aborted navigation'
                )
                self._advance_or_finish(next_wp)

    def _cancel_active_goal(self) -> None:
        with self._nav_lock:
            self._goal_seq += 1
            handle = self._active_goal_handle
            self._active_goal_handle = None
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass

    def _advance_or_finish(self, next_wp: Waypoint | None) -> None:
        if next_wp is not None:
            self._dispatch_waypoint(next_wp)
        elif self.state.phase in {MissionPhase.COMPLETED, MissionPhase.ABORTED}:
            self._save_map_snapshot()
            if self.auto_generate_aar:
                self._trigger_aar_async()

    def _tick_mission(self) -> None:
        self._update_tf_pose()
        if self.state.phase != MissionPhase.EXECUTING:
            return
        wp = self.state.active_waypoint()
        if wp is None:
            return

        rp = self.state.robot_pose
        decision = self.state.monitor.evaluate(time.monotonic(), (rp.x, rp.y))
        if decision.action == 'CONTINUE':
            return
        if decision.action == 'RETRY':
            self.get_logger().warn(f'[{wp.name}] {decision.reason}')
            self._cancel_active_goal()
            self.state.note_waypoint_retry(decision.reason)
            self._dispatch_waypoint(wp)
            return
        if decision.action == 'SKIP_TIMEOUT':
            self.get_logger().warn(
                f'[{wp.name}] Giving up (timeout): {decision.reason}'
            )
            self._cancel_active_goal()
            next_wp = self.state.mark_waypoint_outcome(
                WaypointStatus.SKIPPED_TIMEOUT, reason=decision.reason
            )
            self._advance_or_finish(next_wp)
            return
        if decision.action == 'SKIP_STUCK':
            self.get_logger().warn(f'[{wp.name}] Giving up (stuck): {decision.reason}')
            self._cancel_active_goal()
            next_wp = self.state.mark_waypoint_outcome(
                WaypointStatus.SKIPPED_STUCK, reason=decision.reason
            )
            self._advance_or_finish(next_wp)

    # --- Map Snapshot & AAR Generation ---------------------------------------

    def _save_map_snapshot(self) -> Path | None:
        if self.state.mission_dir is None:
            return None
        with self._map_lock:
            if self._map_grid is None:
                return None
            grid = self._map_grid.copy()
            res = self._map_resolution
            ox = self._map_origin_x
            oy = self._map_origin_y

        snapshot = render_map_snapshot(
            grid_data=grid,
            resolution=res,
            origin_x=ox,
            origin_y=oy,
            trail=list(self.state.trail),
            waypoints=list(self.state.waypoints),
            captures=list(self.state.captures),
            robot_pose=self.state.robot_pose,
        )
        out = self.state.mission_dir / 'map_snapshot.jpg'
        cv2.imwrite(str(out), snapshot, [cv2.IMWRITE_JPEG_QUALITY, 90])
        return out

    def _trigger_aar_async(self, model_override: str = '') -> None:
        if self._aar_running or self.state.mission_dir is None:
            return
        self._aar_running = True
        self.state.aar_status = 'GENERATING'
        self.state.aar_error = ''
        model = model_override.strip() or self.ollama_model
        mdir = self.state.mission_dir
        mission_data = self.state.to_mission_dict()

        def worker() -> None:
            try:
                self._save_map_snapshot()
                res = generate_after_action_report(
                    mission_dir=mdir,
                    mission_data=mission_data,
                    ollama_url=self.ollama_url,
                    preferred_model=model,
                    timeout_s=self.ollama_timeout_s,
                    min_capture_confidence=self.aar_min_capture_confidence,
                )
                self.state.aar_md_path = str(res.md_path)
                self.state.aar_pdf_path = str(res.pdf_path)
                self.state.aar_status = 'READY'
                self.state.aar_error = res.note
                self.state.record_event(
                    'AAR_GENERATED',
                    f'Generated formal AAR ({res.model_used}): {res.md_path.name} & {res.pdf_path.name}',
                    details={'model': res.model_used, 'llm_used': res.llm_used},
                )
                self.state.save_mission_log()
                self.get_logger().info(
                    f'AAR ready: {res.md_path} and {res.pdf_path} (model={res.model_used})'
                )
            except Exception as exc:  # noqa: BLE001
                self.state.aar_status = 'ERROR'
                self.state.aar_error = str(exc)
                self.get_logger().error(f'AAR generation failed: {exc}')
            finally:
                self._aar_running = False

        threading.Thread(target=worker, daemon=True, name='aar-generator').start()

    # --- Web API Handlers -----------------------------------------------------

    def _api_add_waypoint(self, body: dict[str, Any]) -> dict[str, Any]:
        wp = self.state.add_waypoint(
            x=float(body.get('x', 0.0)),
            y=float(body.get('y', 0.0)),
            yaw=float(body.get('yaw', 0.0)),
            name=str(body.get('name', '')),
            timeout_s=float(body.get('timeout_s', 0.0)) or None,
        )
        return {'ok': True, 'waypoint': wp.to_dict()}

    def _api_update_config(self, body: dict[str, Any]) -> dict[str, Any]:
        if 'waypoint_timeout_s' in body or 'stuck_timeout_s' in body:
            self.state.update_timeouts(
                default_timeout_s=body.get('waypoint_timeout_s'),
                stuck_timeout_s=body.get('stuck_timeout_s'),
            )
        if 'items_of_interest' in body and isinstance(body['items_of_interest'], list):
            self.detector.set_items_of_interest(
                [str(x) for x in body['items_of_interest']]
            )
        if body.get('ollama_model'):
            self.ollama_model = str(body['ollama_model']).strip()
        return {'ok': True}

    def _api_start_mission(self, body: dict[str, Any]) -> dict[str, Any]:
        self._api_update_config(body)
        self.dedup.reset()
        first_wp = self.state.start_mission(
            mission_name=str(body.get('mission_name', '')),
            area_of_operations=str(body.get('area_of_operations', '')),
        )
        if first_wp is None:
            return {'ok': False, 'error': 'Place at least one waypoint first.'}
        self._dispatch_waypoint(first_wp)
        return {'ok': True, 'mission_id': self.state.mission_id}

    def _api_pause_mission(self) -> dict[str, Any]:
        self._cancel_active_goal()
        ok = self.state.pause_mission()
        return {'ok': ok}

    def _api_resume_mission(self) -> dict[str, Any]:
        wp = self.state.resume_mission()
        if wp is None:
            return {'ok': False}
        self._dispatch_waypoint(wp)
        return {'ok': True}

    def _api_skip_waypoint(self) -> dict[str, Any]:
        if self.state.phase != MissionPhase.EXECUTING:
            return {'ok': False}
        self._cancel_active_goal()
        next_wp = self.state.mark_waypoint_outcome(
            WaypointStatus.SKIPPED_MANUAL, reason='Skipped by operator'
        )
        self._advance_or_finish(next_wp)
        return {'ok': True}

    def _api_end_mission(self, body: dict[str, Any]) -> dict[str, Any]:
        self._cancel_active_goal()
        self._publish_stop_twist()
        self.state.abort_mission(reason='Ended by operator')
        self._save_map_snapshot()
        model = str(body.get('ollama_model', '')).strip() or self.ollama_model
        self._trigger_aar_async(model_override=model)
        return {'ok': True, 'mission_id': self.state.mission_id}

    def _api_estop(self) -> dict[str, Any]:
        self._cancel_active_goal()
        self._publish_stop_twist()
        if self.state.phase in {MissionPhase.EXECUTING, MissionPhase.PAUSED}:
            self.state.abort_mission(reason='Emergency Stop triggered')
        return {'ok': True}

    def _api_save_map(self, map_name: str) -> dict[str, Any]:
        with self._map_lock:
            if self._map_grid is None:
                return {'ok': False, 'message': 'No /map data received yet.'}
            grid = self._map_grid.copy()
            res = self._map_resolution
            ox = self._map_origin_x
            oy = self._map_origin_y

        slug = sanitize_slug(map_name, fallback='recon_map')
        pgm_path = self.maps_dir / f'{slug}.pgm'
        yaml_path = self.maps_dir / f'{slug}.yaml'

        # Standard Nav2 map_server PGM convention (254=free, 0=occupied, 205=unknown)
        pgm = np.full(grid.shape, 205, dtype=np.uint8)
        pgm[(grid >= 0) & (grid < 50)] = 254
        pgm[grid >= 50] = 0
        pgm = np.flipud(pgm)
        cv2.imwrite(str(pgm_path), pgm)

        meta = {
            'image': pgm_path.name,
            'mode': 'trinary',
            'resolution': float(res),
            'origin': [float(ox), float(oy), 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
        }
        yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding='utf-8')
        self.state.saved_map_path = str(yaml_path)
        self.state.record_event('MAP_SAVED', f'Saved SLAM map to {yaml_path}')
        return {'ok': True, 'message': f'Saved {yaml_path}'}

    def _api_generate_aar(self, body: dict[str, Any]) -> dict[str, Any]:
        if self.state.mission_dir is None:
            self.state.abort_mission(reason='Ad-hoc AAR generation')
        model = str(body.get('ollama_model', '')).strip() or self.ollama_model
        self._trigger_aar_async(model_override=model)
        return {'ok': True}

    def _api_teleop(self, linear: float, angular: float) -> None:
        lin = max(-self.teleop_max_lin, min(self.teleop_max_lin, float(linear)))
        ang = max(-self.teleop_max_ang, min(self.teleop_max_ang, float(angular)))
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = lin
        msg.twist.angular.z = ang
        self._web_vel_pub.publish(msg)

    def _publish_stop_twist(self) -> None:
        self._api_teleop(0.0, 0.0)

    # --- Status & RViz2 Markers ----------------------------------------------

    def _publish_status_and_markers(self) -> None:
        status_msg = String()
        status_msg.data = json.dumps(
            {
                'phase': self.state.phase.value,
                'mission_id': self.state.mission_id,
                'waypoint_counts': self.state.waypoint_counts(),
                'captures': len(self.state.captures),
                'aar_status': self.state.aar_status,
            }
        )
        self._status_pub.publish(status_msg)

        markers = MarkerArray()
        now_stamp = self.get_clock().now().to_msg()
        for idx, wp in enumerate(self.state.waypoints, start=1):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now_stamp
            m.ns = 'waypoints'
            m.id = idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wp.x
            m.pose.position.y = wp.y
            m.pose.position.z = 0.15
            m.scale.x = m.scale.y = m.scale.z = 0.28
            m.color.a = 0.9
            if wp.status == WaypointStatus.REACHED:
                m.color.g = 0.85
            elif wp.status == WaypointStatus.ACTIVE:
                m.color.b = 0.95
                m.color.g = 0.6
            elif wp.status in {
                WaypointStatus.SKIPPED_TIMEOUT,
                WaypointStatus.SKIPPED_STUCK,
            }:
                m.color.r = 0.95
                m.color.g = 0.55
            else:
                m.color.r = m.color.g = m.color.b = 0.8
            markers.markers.append(m)
        self._markers_pub.publish(markers)

    def shutdown(self) -> None:
        """Stop camera, cancel active Nav2 goal, and shut down HTTP server."""
        self._stop_event.set()
        self._cancel_active_goal()
        self.web_server.stop()
        if self._cam_thread is not None:
            self._cam_thread.join(timeout=2.0)


def main(args: list[str] | None = None) -> None:
    """Entry point for mission_planner_node."""
    rclpy.init(args=args)
    node = MissionPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
