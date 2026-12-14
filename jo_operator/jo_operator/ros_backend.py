"""ROS 2 (Jazzy) backend: connects the Controller to Nav2, robot_localization and the Bunker."""

from __future__ import annotations

import json
import math
import os
import threading
import time
from dataclasses import fields
from typing import Optional, Sequence

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from robot_localization.srv import FromLL
from sensor_msgs.msg import Image, NavSatFix
from std_msgs.msg import Bool, String

try:
    from nmea_msgs.msg import Sentence
except ImportError:  # without it the app stays on the degraded-GPS profile
    Sentence = None

try:
    from bunker_msgs.msg import BunkerStatus
except ImportError:  # the app still runs without the Bunker driver installed
    BunkerStatus = None

from . import logs
from .controller import Controller, Params
from .mission import GeoPoint as MGeoPoint
from .mission import Pose2D, build_corridor, list_mission_files, load_mission_file


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosBackend(Node):
    is_sim = False

    def __init__(self):
        super().__init__('jo_operator')
        # Log file first, so everything after (controller events included) is in it. jo-zotac's adapter puts it
        # in /home/ros/bags/jo_operator_logs (on the host); '' = /rosout and the launch log only.
        self.declare_parameter('log_dir', '')
        path = logs.setup(self.get_parameter('log_dir').value, self.get_logger())
        if path:
            self.get_logger().info(f'log file: {path}')
        cbg = ReentrantCallbackGroup()

        # Topics, frames and files
        self.declare_parameter('mission_dir', '/home/ros/src/jo_navigation/missions')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_topic', '/odometry/global')
        self.declare_parameter('gnss_topic', '/gnss')
        self.declare_parameter('bunker_status_topic', '/bunker_status')
        # Raw colour (sensor_msgs/Image), subscribed best effort and only while a browser shows the camera.
        # Never a compressed transport: the camera driver would encode it in its frame thread (jo-zotac
        # AGENTS.md rule 12). JPEG encoding happens here, at camera_rate, scaled to camera_max_width.
        self.declare_parameter('camera_topic', '/back_camera/camera/color/image_raw')
        self.declare_parameter('camera_rate', 2.0)
        self.declare_parameter('camera_max_width', 640)
        self.declare_parameter('camera_jpeg_quality', 70)
        # Heading alignment: navsat (wait_for_datum: true) publishes /odometry/gps only once heading_align
        # has applied the datum, so a live /odometry/gps means "aligned". /heading_alignment/ready marks
        # each new alignment (False while heading_align runs, True when it applies a datum).
        self.declare_parameter('nmea_topic', '/nmea')   # GGA fix quality -> RTK or degraded GPS profile
        self.declare_parameter('gps_odom_topic', '/odometry/gps')
        self.declare_parameter('gps_odom_timeout', 2.0)
        self.declare_parameter('heading_ready_topic', '/heading_alignment/ready')
        self.declare_parameter('status_topic', '/jo_operator/status')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('fromll_service', '/fromLL')
        self.declare_parameter('navigate_to_pose_action', 'navigate_to_pose')
        self.declare_parameter('navigate_through_poses_action', 'navigate_through_poses')
        self.declare_parameter('through_poses_bt', 'package')
        # The id of the goal being executed, kept on disk: if the app dies mid-motion, the Nav2 goal it sent would
        # keep driving. At (re)start the app cancels a goal it finds here, before anything else.
        self.declare_parameter('active_goal_file', '/tmp/jo_operator_active_goal.json')
        self.declare_parameter('to_pose_bt', 'package')
        # Controller parameters (names match controller.Params)
        defaults = Params()
        for f in fields(Params):
            self.declare_parameter(f.name, getattr(defaults, f.name))
        params = Params(**{f.name: self._param(f.name) for f in fields(Params)})
        params.advance_steps = [float(v) for v in params.advance_steps]
        if BunkerStatus is None and params.require_bunker:
            self.get_logger().warn('bunker_msgs is not installed: battery and base checks are disabled')
            params.require_bunker = False

        self.mission_dir = self._param('mission_dir')
        self.map_frame = self._param('map_frame')
        self.through_bt = self._resolve_bt(self._param('through_poses_bt'), 'through_poses_no_recovery.xml')
        self.to_pose_bt = self._resolve_bt(self._param('to_pose_bt'), 'to_pose_no_recovery.xml')
        self.controller = Controller(self, params)

        self.create_subscription(Odometry, self._param('odom_topic'), self._on_odom, 10, callback_group=cbg)
        self.create_subscription(NavSatFix, self._param('gnss_topic'), self._on_gnss,
                                 qos_profile_sensor_data, callback_group=cbg)
        if BunkerStatus is not None:
            self.create_subscription(BunkerStatus, self._param('bunker_status_topic'), self._on_bunker,
                                     10, callback_group=cbg)
        if Sentence is not None:
            self.create_subscription(Sentence, self._param('nmea_topic'), self._on_nmea, 50, callback_group=cbg)
        else:
            logs.log.warning('nmea_msgs is not installed: GPS quality unknown, degraded-GPS profile only')
        self._gps_odom_t = -math.inf
        self._gps_odom_timeout = float(self._param('gps_odom_timeout'))
        self._align_running = False   # heading_align is driving/measuring (ready: False)
        self._new_alignment = False   # a new datum was applied (ready: True), consumed by _tick
        self.create_subscription(Odometry, self._param('gps_odom_topic'), self._on_gps_odom,
                                 qos_profile_sensor_data, callback_group=cbg)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, self._param('heading_ready_topic'), self._on_heading_ready, latched,
                                 callback_group=cbg)
        self._cbg = cbg
        self._cam_topic = self._param('camera_topic')
        self._cam_period = 1.0 / max(0.1, float(self._param('camera_rate')))
        self._cam_width = int(self._param('camera_max_width'))
        self._cam_quality = int(self._param('camera_jpeg_quality'))
        self._cam_sub = None
        self._cam_req_t = -math.inf   # last browser request for a frame
        self._cam_enc_t = -math.inf   # last frame encoded
        self._jpeg_t = -math.inf

        self.cmd_pub = self.create_publisher(Twist, self._param('cmd_vel_topic'), 10)
        self.speed_pub = self.create_publisher(SpeedLimit, self._param('speed_limit_topic'), 10)
        # Mission state for the bags (JSON: state, reason, progress, checks), 1 Hz and on every change
        self.status_pub = self.create_publisher(String, self._param('status_topic'), latched)
        self._last_status = ''
        self.fromll = self.create_client(FromLL, self._param('fromll_service'), callback_group=cbg)
        self._to_name = self._param('navigate_to_pose_action')
        self._through_name = self._param('navigate_through_poses_action')
        self.nav_to = ActionClient(self, NavigateToPose, self._to_name, callback_group=cbg)
        self.nav_through = ActionClient(self, NavigateThroughPoses, self._through_name, callback_group=cbg)
        self._goal_file = self._param('active_goal_file')
        self._orphan = self._read_goal_file()   # (action name, uuid) left by a previous run, or None
        self._orphan_client = None
        self._orphan_t0 = time.monotonic()
        self._orphan_sent = False

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._stop_ticks = 0
        self._tick_n = 0
        self._jpeg: Optional[bytes] = None
        self.create_timer(0.1, self._tick, callback_group=cbg)
        self._executor = None
        if not params.drive_enabled:
            self.get_logger().warn('DRY RUN (drive_enabled: false): goals and velocity commands are not '
                                   'wired to the robot, missions cannot be armed')
        self.get_logger().info(f'jo_operator ready, missions in {self.mission_dir}')

    def _param(self, name):
        return self.get_parameter(name).value

    # ------------------------------------------------- goal left by a previous run
    def _read_goal_file(self):
        try:
            with open(self._goal_file) as f:
                d = json.load(f)
            return str(d['action']), [int(b) for b in d['uuid']]
        except FileNotFoundError:
            return None
        except Exception as e:  # noqa: BLE001 - a broken file still means "maybe a goal is running"
            logs.log.error(f'unreadable {self._goal_file} ({e}): removing it')
            self._clear_goal_file()
            return None

    def _write_goal_file(self, action: str, handle) -> None:
        try:
            with open(self._goal_file, 'w') as f:
                json.dump({'action': action, 'uuid': [int(b) for b in handle.goal_id.uuid]}, f)
        except OSError as e:
            logs.log.error(f'cannot write {self._goal_file}: {e}')

    def _clear_goal_file(self) -> None:
        try:
            os.remove(self._goal_file)
        except FileNotFoundError:
            pass
        except OSError as e:
            logs.log.error(f'cannot remove {self._goal_file}: {e}')

    def _cancel_orphan(self) -> None:
        """Called by _tick until the goal left by a previous run is cancelled (or 60 s have passed)."""
        action, uuid = self._orphan
        if self._orphan_client is None:
            logs.log.warning(f'a goal of a previous run may still be active on {action}: cancelling it')
            self.controller._log('Riavvio: annullo l\'obiettivo di navigazione rimasto attivo')
            self._orphan_client = self.create_client(CancelGoal, action.rstrip('/') + '/_action/cancel_goal',
                                                     callback_group=self._cbg)
            self._stop_ticks = 10
        if self._orphan_sent:
            return
        if self._orphan_client.service_is_ready():
            req = CancelGoal.Request()
            req.goal_info = GoalInfo()
            req.goal_info.goal_id.uuid = uuid
            self._orphan_sent = True
            self._orphan_client.call_async(req).add_done_callback(self._on_orphan_cancelled)
        elif time.monotonic() - self._orphan_t0 > 60.0:
            logs.log.error(f'{action} cancel service not available for 60 s: goal of the previous run '
                                    'not cancelled (Nav2 down?)')
            self._orphan = None
            self._clear_goal_file()

    def _on_orphan_cancelled(self, fut) -> None:
        res = fut.result()
        n = len(res.goals_canceling) if res else 0
        logs.log.warning(f'goal of the previous run: {n} goal(s) cancelling (return code '
                               f'{res.return_code if res else "?"})')
        self._stop_ticks = 10
        self._orphan = None
        self._clear_goal_file()

    def _resolve_bt(self, value: str, filename: str) -> str:
        if value != 'package':
            return value
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('jo_operator'), 'behavior_trees', filename)
        self.get_logger().info(f'Using behaviour tree {path}')
        return path

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> None:
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self)
        threading.Thread(target=self._spin, name='ros_spin', daemon=True).start()

    def _spin(self) -> None:
        """An exception in a ROS callback ends executor.spin(): log it, stop the robot if it was moving, spin on
        (without this the web app would keep running blind: no odometry, no watchdog)."""
        while rclpy.ok():
            try:
                self._executor.spin()
                return
            except Exception as e:  # noqa: BLE001
                if not rclpy.ok() or isinstance(e, rclpy.executors.ExternalShutdownException):
                    return
                logs.log.exception('exception in a ROS callback', extra={'data': {'source': 'ros'}})
                try:
                    with self.controller.lock:
                        if self.controller.state in ('GOING_TO_START', 'ADVANCING', 'GOING_TO_EXIT', 'HOLD'):
                            self.controller._safe_stop(f'errore interno del robot ({type(e).__name__})')
                except Exception:  # noqa: BLE001
                    logs.log.exception('safe stop after the callback error failed')
                    self.cancel_navigation()
                    self.stop_robot()

    def shutdown(self) -> None:
        if getattr(self, '_shut', False):
            return
        self._shut = True
        logs.event('stopping: navigation cancelled, zero velocity', source='ros')
        try:
            self.cancel_navigation()
            self.cmd_pub.publish(Twist())
            time.sleep(0.2)  # let the cancel request and the zero velocity go out before the node is destroyed
        finally:
            if self._executor:
                self._executor.shutdown(timeout_sec=2.0)
            self.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    # ------------------------------------------------------------- subscribers
    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose
        self.controller.update_pose(p.position.x, p.position.y, _yaw_from_quat(p.orientation))

    def _on_nmea(self, msg) -> None:
        s = msg.sentence.strip()
        if not s.startswith('$') or s[3:6] != 'GGA':
            return
        fields = s.split('*')[0].split(',')
        if len(fields) > 6 and fields[6].isdigit():
            self.controller.update_gga_quality(int(fields[6]))

    def _on_gps_odom(self, msg: Odometry) -> None:
        self._gps_odom_t = time.monotonic()

    def _on_heading_ready(self, msg: Bool) -> None:
        self._align_running = not msg.data
        if msg.data:
            self._new_alignment = True

    def _on_gnss(self, msg: NavSatFix) -> None:
        self.controller.update_gnss(int(msg.status.status), msg.latitude, msg.longitude)

    def _on_bunker(self, msg) -> None:
        self.controller.update_bunker(float(msg.battery_voltage), int(msg.error_code))

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._cam_enc_t < self._cam_period:
            return
        self._cam_enc_t = now
        try:
            import cv2
            import numpy as np
            enc = msg.encoding.lower()
            ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(enc)
            if ch is None:
                self.get_logger().warn(f'camera: unsupported encoding {msg.encoding}', throttle_duration_sec=30.0)
                return
            img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
            img = img.reshape(msg.height, msg.width, ch) if ch > 1 else img.reshape(msg.height, msg.width)
            if enc == 'rgb8':
                img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            if self._cam_width > 0 and msg.width > self._cam_width:
                h = int(msg.height * self._cam_width / msg.width)
                img = cv2.resize(img, (self._cam_width, h), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self._cam_quality])
            if ok:
                self._jpeg, self._jpeg_t = buf.tobytes(), now
        except Exception as e:  # noqa: BLE001 - the camera is optional
            self.get_logger().warn(f'camera: {e}', throttle_duration_sec=30.0)

    def _update_camera_subscription(self) -> None:
        """Subscribe to the colour stream only while a browser asked for a frame in the last 5 s."""
        wanted = bool(self._cam_topic) and time.monotonic() - self._cam_req_t < 5.0
        if wanted and self._cam_sub is None:
            self._cam_sub = self.create_subscription(Image, self._cam_topic, self._on_image,
                                                     qos_profile_sensor_data, callback_group=self._cbg)
        elif not wanted and self._cam_sub is not None:
            self.destroy_subscription(self._cam_sub)
            self._cam_sub, self._jpeg = None, None

    def _publish_status(self, force: bool) -> None:
        snap = self.controller.snapshot()
        status = {k: snap[k] for k in ('state', 'stop_reason', 'alarms', 'speed_limit', 'drive_enabled', 'gps_profile')}
        status['mission'] = snap['mission'] and {k: snap['mission'][k] for k in ('name', 'length')}
        status['progress'] = snap['progress']
        status['checks'] = {c['id']: c['ok'] for c in snap['checks']}
        status['heading_aligned'] = snap['robot']['heading_aligned']
        text = json.dumps(status, sort_keys=True)
        if force or text != self._last_status:
            self._last_status = text
            self.status_pub.publish(String(data=text))

    def _tick(self) -> None:
        if self._orphan is not None:
            self._cancel_orphan()
        fresh = time.monotonic() - self._gps_odom_t < self._gps_odom_timeout
        new, self._new_alignment = self._new_alignment, False
        self.controller.update_heading_aligned(fresh and not self._align_running, new_alignment=new)
        self.controller.set_nav_ready(self.nav_to.server_is_ready() and self.nav_through.server_is_ready())
        self.controller.tick()
        if self._stop_ticks > 0:
            self._stop_ticks -= 1
            self.cmd_pub.publish(Twist())
        self._tick_n += 1
        self._update_camera_subscription()
        self._publish_status(force=self._tick_n % 10 == 0)
        if self._tick_n % 5 == 0:
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.percentage = False
            msg.speed_limit = float(self.controller.speed_limit())
            self.speed_pub.publish(msg)

    # ------------------------------------------------------------ backend API
    def list_missions(self):
        return list_mission_files(self.mission_dir)

    def camera_available(self) -> bool:
        return bool(self._cam_topic)

    def camera_jpeg(self) -> Optional[bytes]:
        self._cam_req_t = time.monotonic()
        if self._jpeg is None or time.monotonic() - self._jpeg_t > 3.0:
            return None
        return self._jpeg

    def load_mission(self, client_id: str, name: str):
        path = None
        for ext in ('.yaml', '.yml'):
            p = os.path.join(self.mission_dir, os.path.basename(name) + ext)
            if os.path.isfile(p):
                path = p
        if not path:
            return False, f'Missione "{name}" non trovata'
        problem = self.controller.heading_problem()
        if problem:  # never call /fromLL before the datum: its answer would not be in the aligned map
            return False, f'Impossibile caricare la missione: {problem}'
        try:
            mf = load_mission_file(path)
            if not self.fromll.wait_for_service(timeout_sec=2.0):
                return False, 'Servizio /fromLL non disponibile: la localizzazione GPS è avviata?'
            corridor = build_corridor(mf.corridor, self._from_ll)
            exit_xy = [self._from_ll(p) for p in mf.exit]
        except Exception as e:  # noqa: BLE001 - shown to the operator
            return False, f'Errore nel caricamento della missione: {e}'
        return self.controller.load_mission(client_id, mf, corridor, exit_xy)

    def _from_ll(self, p: MGeoPoint):
        req = FromLL.Request()
        req.ll_point = GeoPoint(latitude=p.lat, longitude=p.lon, altitude=p.alt)
        done = threading.Event()
        fut = self.fromll.call_async(req)
        fut.add_done_callback(lambda _: done.set())
        if not done.wait(3.0) or fut.result() is None:
            raise RuntimeError(f'conversione lat/lon non riuscita per "{p.label}"')
        pt = fut.result().map_point
        return pt.x, pt.y

    # ------------------------------------------------------ controller Actions
    def _pose_msg(self, pose: Pose2D) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self.map_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(pose[0]), float(pose[1])
        ps.pose.orientation.z = math.sin(pose[2] / 2.0)
        ps.pose.orientation.w = math.cos(pose[2] / 2.0)
        return ps

    def navigate_to(self, pose: Pose2D, token: int) -> None:
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_msg(pose)
        goal.behavior_tree = self.to_pose_bt
        self._send(self.nav_to, self._to_name, goal, token)

    def navigate_through(self, poses: Sequence[Pose2D], token: int) -> None:
        goal = NavigateThroughPoses.Goal()
        msgs = [self._pose_msg(p) for p in poses]
        if hasattr(goal.poses, 'goals'):  # Kilted+ uses nav_msgs/Goals
            goal.poses.goals = msgs
        else:                             # Jazzy: PoseStamped[]
            goal.poses = msgs
        goal.behavior_tree = self.through_bt
        self._send(self.nav_through, self._through_name, goal, token)

    def _send(self, client: ActionClient, action: str, goal, token: int) -> None:
        self.cancel_navigation()
        if not client.server_is_ready():
            self.controller.nav_result(token, False, 'server di navigazione non pronto')
            return
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_goal_response(f, action, token))

    def _on_goal_response(self, fut, action: str, token: int) -> None:
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.controller.nav_result(token, False, 'obiettivo rifiutato da Nav2')
            return
        if token != self.controller.token:  # superseded or cancelled while being sent
            handle.cancel_goal_async()
            return
        with self._goal_lock:
            self._goal_handle = handle
            self._write_goal_file(action, handle)
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, handle, token))

    def _on_result(self, fut, handle, token: int) -> None:
        with self._goal_lock:
            if self._goal_handle is handle or self._goal_handle is None:
                self._clear_goal_file()
        res = fut.result()
        status = res.status if res else GoalStatus.STATUS_UNKNOWN
        ok = status == GoalStatus.STATUS_SUCCEEDED
        msg = ''
        if not ok:
            err = getattr(res.result, 'error_msg', '') if res else ''
            code = getattr(res.result, 'error_code', None) if res else None
            logs.event('Nav2 goal ended without success', logs.logging.WARNING, source='nav', status=status,
                       error_code=code, error_msg=err or None)
            msg = err or {GoalStatus.STATUS_ABORTED: 'percorso bloccato o non raggiungibile',
                          GoalStatus.STATUS_CANCELED: 'annullato'}.get(status, f'stato {status}')
        self.controller.nav_result(token, ok, msg)

    def cancel_navigation(self) -> None:
        with self._goal_lock:
            handle, self._goal_handle = self._goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()
            # the file stays until the result arrives (_on_result): if the app dies before, the next run cancels it

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())
        self._stop_ticks = 10  # keep publishing zero velocity for 1 s
