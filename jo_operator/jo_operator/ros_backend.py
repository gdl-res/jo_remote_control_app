"""ROS 2 (Jazzy) backend: connects the Controller to Nav2, robot_localization and the Bunker."""

from __future__ import annotations

import math
import os
import threading
from dataclasses import fields
from typing import Optional, Sequence

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from action_msgs.msg import GoalStatus
from geographic_msgs.msg import GeoPoint
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from robot_localization.srv import FromLL
from sensor_msgs.msg import CompressedImage, NavSatFix

try:
    from bunker_msgs.msg import BunkerStatus
except ImportError:  # the app still runs without the Bunker driver installed
    BunkerStatus = None

from .controller import Controller, Params
from .mission import GeoPoint as MGeoPoint
from .mission import Pose2D, build_corridor, list_mission_files, load_mission_file


def _yaw_from_quat(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosBackend(Node):
    is_sim = False

    def __init__(self):
        super().__init__('jo_operator')
        cbg = ReentrantCallbackGroup()

        # Topics, frames and files
        self.declare_parameter('mission_dir', '/home/ros/src/jo_navigation/missions')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_topic', '/odometry/global')
        self.declare_parameter('gnss_topic', '/gnss')
        self.declare_parameter('bunker_status_topic', '/bunker_status')
        self.declare_parameter('camera_topic', '/back_camera/camera/color/image_raw/compressed')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('speed_limit_topic', '/speed_limit')
        self.declare_parameter('fromll_service', '/fromLL')
        self.declare_parameter('navigate_to_pose_action', 'navigate_to_pose')
        self.declare_parameter('navigate_through_poses_action', 'navigate_through_poses')
        self.declare_parameter('through_poses_bt', 'package')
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
        self.create_subscription(CompressedImage, self._param('camera_topic'), self._on_image,
                                 qos_profile_sensor_data, callback_group=cbg)

        self.cmd_pub = self.create_publisher(Twist, self._param('cmd_vel_topic'), 10)
        self.speed_pub = self.create_publisher(SpeedLimit, self._param('speed_limit_topic'), 10)
        self.fromll = self.create_client(FromLL, self._param('fromll_service'), callback_group=cbg)
        self.nav_to = ActionClient(self, NavigateToPose, self._param('navigate_to_pose_action'),
                                   callback_group=cbg)
        self.nav_through = ActionClient(self, NavigateThroughPoses,
                                        self._param('navigate_through_poses_action'), callback_group=cbg)

        self._goal_handle = None
        self._goal_lock = threading.Lock()
        self._stop_ticks = 0
        self._tick_n = 0
        self._jpeg: Optional[bytes] = None
        self.create_timer(0.1, self._tick, callback_group=cbg)
        self._executor = None
        self.get_logger().info(f'jo_operator ready, missions in {self.mission_dir}')

    def _param(self, name):
        return self.get_parameter(name).value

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
        threading.Thread(target=self._executor.spin, daemon=True).start()

    def shutdown(self) -> None:
        try:
            self.cancel_navigation()
            self.cmd_pub.publish(Twist())
        finally:
            if self._executor:
                self._executor.shutdown()
            self.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    # ------------------------------------------------------------- subscribers
    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose
        self.controller.update_pose(p.position.x, p.position.y, _yaw_from_quat(p.orientation))

    def _on_gnss(self, msg: NavSatFix) -> None:
        self.controller.update_gnss(int(msg.status.status), msg.latitude, msg.longitude)

    def _on_bunker(self, msg) -> None:
        self.controller.update_bunker(float(msg.battery_voltage), int(msg.error_code))

    def _on_image(self, msg: CompressedImage) -> None:
        if 'jpeg' in msg.format or 'jpg' in msg.format:
            self._jpeg = bytes(msg.data)

    def _tick(self) -> None:
        self.controller.set_nav_ready(self.nav_to.server_is_ready() and self.nav_through.server_is_ready())
        self.controller.tick()
        if self._stop_ticks > 0:
            self._stop_ticks -= 1
            self.cmd_pub.publish(Twist())
        self._tick_n += 1
        if self._tick_n % 5 == 0:
            msg = SpeedLimit()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.percentage = False
            msg.speed_limit = float(self.controller.speed_limit())
            self.speed_pub.publish(msg)

    # ------------------------------------------------------------ backend API
    def list_missions(self):
        return list_mission_files(self.mission_dir)

    def camera_jpeg(self) -> Optional[bytes]:
        return self._jpeg

    def load_mission(self, client_id: str, name: str):
        path = None
        for ext in ('.yaml', '.yml'):
            p = os.path.join(self.mission_dir, os.path.basename(name) + ext)
            if os.path.isfile(p):
                path = p
        if not path:
            return False, f'Missione "{name}" non trovata'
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
        self._send(self.nav_to, goal, token)

    def navigate_through(self, poses: Sequence[Pose2D], token: int) -> None:
        goal = NavigateThroughPoses.Goal()
        msgs = [self._pose_msg(p) for p in poses]
        if hasattr(goal.poses, 'goals'):  # Kilted+ uses nav_msgs/Goals
            goal.poses.goals = msgs
        else:                             # Jazzy: PoseStamped[]
            goal.poses = msgs
        goal.behavior_tree = self.through_bt
        self._send(self.nav_through, goal, token)

    def _send(self, client: ActionClient, goal, token: int) -> None:
        self.cancel_navigation()
        if not client.server_is_ready():
            self.controller.nav_result(token, False, 'server di navigazione non pronto')
            return
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_goal_response(f, token))

    def _on_goal_response(self, fut, token: int) -> None:
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.controller.nav_result(token, False, 'obiettivo rifiutato da Nav2')
            return
        if token != self.controller.token:  # superseded or cancelled while being sent
            handle.cancel_goal_async()
            return
        with self._goal_lock:
            self._goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_result(f, token))

    def _on_result(self, fut, token: int) -> None:
        res = fut.result()
        status = res.status if res else GoalStatus.STATUS_UNKNOWN
        ok = status == GoalStatus.STATUS_SUCCEEDED
        msg = ''
        if not ok:
            err = getattr(res.result, 'error_msg', '') if res else ''
            msg = err or {GoalStatus.STATUS_ABORTED: 'percorso bloccato o non raggiungibile',
                          GoalStatus.STATUS_CANCELED: 'annullato'}.get(status, f'stato {status}')
        self.controller.nav_result(token, ok, msg)

    def cancel_navigation(self) -> None:
        with self._goal_lock:
            handle, self._goal_handle = self._goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())
        self._stop_ticks = 10  # keep publishing zero velocity for 1 s
