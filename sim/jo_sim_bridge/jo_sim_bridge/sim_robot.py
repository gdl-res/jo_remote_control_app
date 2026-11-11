"""Simulated robot-side interfaces that jo_sim does not provide.

Publishes, from the Gazebo ground-truth pose, the topics that the real JO robot (jo-zotac) has:
  /gnss                                             sensor_msgs/NavSatFix  (Xsens + NTRIP on the robot)
  /bunker_status                                    bunker_msgs/BunkerStatus (bunker_base on the robot)
  /back_camera/camera/color/image_raw/compressed    JPEG of the simulated back RealSense
  /glim_ros/odom  (only with publish_odom:=true)     ground-truth odometry in place of GLIM

Fault injection for testing the operator app (std_srvs):
  ~/gnss_outage   SetBool  stop publishing /gnss
  ~/gnss_no_fix   SetBool  publish /gnss with STATUS_NO_FIX
  ~/battery_low   SetBool  report battery_low_fault_v on /bunker_status
  ~/bunker_silent SetBool  stop publishing /bunker_status
  ~/spawn_obstacle Trigger  drop a box 4 m in front of the robot
  ~/clear_obstacles Trigger remove the boxes
"""

from __future__ import annotations

import math
import random
import subprocess
import threading
from typing import List, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, NavSatFix, NavSatStatus
from std_srvs.srv import SetBool, Trigger

from .geo import relative_pose_2d, xy_to_ll, yaw_from_quat

try:
    from bunker_msgs.msg import BunkerStatus
except ImportError:  # the sim image builds bunker_msgs, but keep running without it
    BunkerStatus = None


class SimRobot(Node):
    def __init__(self):
        super().__init__('jo_sim_robot')
        p = self.declare_parameter
        p('origin_lat', 43.68508334)
        p('origin_lon', 10.48699834)
        p('x_bearing_deg', 0.0)
        p('ground_truth_topic', '/jo_sim/ground_truth')
        p('world_name', 'jo_road')

        p('gnss_topic', '/gnss')
        p('gnss_frame', 'imu_link')
        p('gnss_rate', 10.0)
        p('gnss_sigma', 0.02)
        p('gnss_status', NavSatStatus.STATUS_GBAS_FIX)
        p('gnss_altitude', 10.0)

        p('publish_odom', False)
        p('odom_topic', '/glim_ros/odom')
        p('odom_rate', 30.0)

        p('bunker_status_topic', '/bunker_status')
        p('bunker_rate', 10.0)
        p('battery_start_v', 51.0)
        p('battery_drain_v_per_h', 0.5)
        p('battery_low_fault_v', 44.0)

        p('camera_in', '/back_camera/camera/color/image_raw')
        p('camera_out', '/back_camera/camera/color/image_raw/compressed')
        p('camera_rate', 5.0)
        p('jpeg_quality', 70)

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.lat0, self.lon0 = float(g('origin_lat')), float(g('origin_lon'))
        self.x_bearing = float(g('x_bearing_deg'))
        self.world = g('world_name')

        self._lock = threading.Lock()
        self._gt: Optional[Tuple[float, float, float]] = None  # x, y, yaw (world)
        self._gt_twist = (0.0, 0.0)  # vx (body), wz
        self._odom_ref: Optional[Tuple[float, float, float]] = None
        self._t0 = None
        self._last_cam = None
        self._obstacles: List[str] = []
        self._obstacle_n = 0
        self.fault = {'gnss_outage': False, 'gnss_no_fix': False, 'battery_low': False, 'bunker_silent': False}

        self.create_subscription(Odometry, g('ground_truth_topic'), self._on_gt, 10)

        self.gnss_pub = self.create_publisher(NavSatFix, g('gnss_topic'), qos_profile_sensor_data)
        self.create_timer(1.0 / float(g('gnss_rate')), self._pub_gnss)

        self.odom_pub = None
        if g('publish_odom'):
            self.odom_pub = self.create_publisher(Odometry, g('odom_topic'), 10)
            self.create_timer(1.0 / float(g('odom_rate')), self._pub_odom)
            self.get_logger().info(f'Ground-truth odometry on {g("odom_topic")} (replaces GLIM)')

        self.bunker_pub = None
        if BunkerStatus is None:
            self.get_logger().warn('bunker_msgs not found: /bunker_status will NOT be published')
        else:
            self.bunker_pub = self.create_publisher(BunkerStatus, g('bunker_status_topic'), 10)
            self.create_timer(1.0 / float(g('bunker_rate')), self._pub_bunker)

        self.cam_pub = self.create_publisher(CompressedImage, g('camera_out'), qos_profile_sensor_data)
        self.create_subscription(Image, g('camera_in'), self._on_image, qos_profile_sensor_data)

        for name in self.fault:
            self.create_service(SetBool, f'~/{name}', self._fault_cb(name))
        self.create_service(Trigger, '~/spawn_obstacle', self._spawn_obstacle)
        self.create_service(Trigger, '~/clear_obstacles', self._clear_obstacles)

        self.get_logger().info(
            f'jo_sim_robot ready: origin {self.lat0:.6f}, {self.lon0:.6f}, Gazebo +x bearing {self.x_bearing:.1f} deg')

    # ---------------------------------------------------------------- inputs
    def _on_gt(self, msg: Odometry) -> None:
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self._lock:
            self._gt = (p.x, p.y, yaw_from_quat(q.x, q.y, q.z, q.w))
            self._gt_twist = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            if self._odom_ref is None:
                self._odom_ref = self._gt

    def _on_image(self, msg: Image) -> None:
        now = self.get_clock().now()
        period = 1.0 / float(self.get_parameter('camera_rate').value)
        if self._last_cam is not None and (now - self._last_cam).nanoseconds < period * 1e9:
            return
        self._last_cam = now
        try:
            import cv2
            import numpy as np
        except ImportError:
            self.get_logger().error('python3-opencv / numpy missing: no compressed camera', once=True)
            return
        enc = msg.encoding.lower()
        ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(enc)
        if ch is None:
            self.get_logger().warn(f'Unsupported image encoding {msg.encoding}', once=True)
            return
        img = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * ch].reshape(msg.height, msg.width, ch) if ch > 1 else img[:, :msg.width]
        conv = {'rgb8': cv2.COLOR_RGB2BGR, 'rgba8': cv2.COLOR_RGBA2BGR, 'bgra8': cv2.COLOR_BGRA2BGR}.get(enc)
        if conv is not None:
            img = cv2.cvtColor(img, conv)
        ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), int(self.get_parameter('jpeg_quality').value)])
        if not ok:
            return
        out = CompressedImage()
        out.header = msg.header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        self.cam_pub.publish(out)

    # --------------------------------------------------------------- outputs
    def _pub_gnss(self) -> None:
        with self._lock:
            gt = self._gt
        if gt is None or self.fault['gnss_outage']:
            return
        sigma = float(self.get_parameter('gnss_sigma').value)
        x = gt[0] + random.gauss(0.0, sigma)
        y = gt[1] + random.gauss(0.0, sigma)
        lat, lon = xy_to_ll(x, y, self.lat0, self.lon0, self.x_bearing)
        msg = NavSatFix()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter('gnss_frame').value
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.status.status = (NavSatStatus.STATUS_NO_FIX if self.fault['gnss_no_fix']
                             else int(self.get_parameter('gnss_status').value))
        msg.latitude, msg.longitude = lat, lon
        msg.altitude = float(self.get_parameter('gnss_altitude').value)
        var = max(sigma * sigma, 1e-4)
        msg.position_covariance = [var, 0.0, 0.0, 0.0, var, 0.0, 0.0, 0.0, 4 * var]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.gnss_pub.publish(msg)

    def _pub_odom(self) -> None:
        with self._lock:
            gt, ref, tw = self._gt, self._odom_ref, self._gt_twist
        if gt is None or ref is None:
            return
        x, y, yaw = relative_pose_2d(ref, gt)
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        for i, v in enumerate((1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4)):
            cov[i * 7] = v
        msg.pose.covariance = cov
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = tw
        msg.twist.covariance = cov
        self.odom_pub.publish(msg)

    def _pub_bunker(self) -> None:
        if self.fault['bunker_silent']:
            return
        now = self.get_clock().now()
        if self._t0 is None:
            self._t0 = now
        hours = (now - self._t0).nanoseconds / 3.6e12
        msg = BunkerStatus()
        msg.header.stamp = now.to_msg()
        msg.linear_velocity, msg.angular_velocity = (float(v) for v in self._gt_twist)
        msg.vehicle_state = 0
        msg.control_mode = 1  # CAN command mode
        msg.error_code = 0
        if self.fault['battery_low']:
            msg.battery_voltage = float(self.get_parameter('battery_low_fault_v').value)
        else:
            msg.battery_voltage = float(self.get_parameter('battery_start_v').value
                                        - self.get_parameter('battery_drain_v_per_h').value * hours)
        self.bunker_pub.publish(msg)

    # ------------------------------------------------------------- faults
    def _fault_cb(self, name):
        def cb(req, resp):
            self.fault[name] = bool(req.data)
            resp.success = True
            resp.message = f'{name} = {self.fault[name]}'
            self.get_logger().warn(f'Fault injection: {resp.message}')
            return resp
        return cb

    def _gz_service(self, args: List[str]) -> None:
        """Calls a Gazebo service in a thread so the timers (GNSS, Bunker) never stall."""
        def run():
            try:
                out = subprocess.run(['gz', 'service', '--timeout', '3000'] + args,
                                     capture_output=True, text=True, timeout=10)
                if out.returncode != 0 or 'false' in out.stdout:
                    self.get_logger().error(f'gz service failed: {out.stdout} {out.stderr}')
            except (OSError, subprocess.TimeoutExpired) as e:
                self.get_logger().error(f'gz service failed: {e}')
        threading.Thread(target=run, daemon=True).start()

    def _spawn_obstacle(self, req, resp):
        with self._lock:
            gt = self._gt
        if gt is None:
            resp.success, resp.message = False, 'no ground-truth pose yet'
            return resp
        x, y = gt[0] + 4.0 * math.cos(gt[2]), gt[1] + 4.0 * math.sin(gt[2])
        self._obstacle_n += 1
        name = f'jo_obstacle_{self._obstacle_n}'
        sdf = (f"<sdf version='1.10'><model name='{name}'><static>true</static>"
               f"<pose>{x:.3f} {y:.3f} 0.5 0 0 {gt[2]:.3f}</pose><link name='link'>"
               "<collision name='c'><geometry><box><size>0.6 1.2 1.0</size></box></geometry></collision>"
               "<visual name='v'><geometry><box><size>0.6 1.2 1.0</size></box></geometry>"
               "<material><ambient>1 0.4 0 1</ambient><diffuse>1 0.4 0 1</diffuse></material></visual>"
               "</link></model></sdf>")
        self._gz_service(['-s', f'/world/{self.world}/create', '--reqtype', 'gz.msgs.EntityFactory',
                          '--reptype', 'gz.msgs.Boolean', '--req', f'sdf: "{sdf}", name: "{name}"'])
        self._obstacles.append(name)
        resp.success, resp.message = True, f'{name} requested at ({x:.1f}, {y:.1f})'
        self.get_logger().warn(resp.message)
        return resp

    def _clear_obstacles(self, req, resp):
        for name in self._obstacles:
            self._gz_service(['-s', f'/world/{self.world}/remove', '--reqtype', 'gz.msgs.Entity',
                              '--reptype', 'gz.msgs.Boolean', '--req', f'name: "{name}", type: MODEL'])
        resp.success, resp.message = True, f'removing {len(self._obstacles)} obstacle(s)'
        self._obstacles = []
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = SimRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
