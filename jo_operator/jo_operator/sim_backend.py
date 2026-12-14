"""A simulated robot, used to try the app and train operators without ROS.

Run it with:  python3 -m jo_operator.main --sim --missions <dir>
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Optional, Sequence, Tuple

from .controller import Controller, Params
from .mission import (GeoPoint, Pose2D, build_corridor, list_mission_files,
                      load_mission_file, local_enu)

R = 6378137.0


class SimBackend:
    is_sim = True

    def __init__(self, mission_dir: str, params: Optional[Params] = None,
                 origin: Tuple[float, float] = (43.68512, 10.48694)):
        self.mission_dir = mission_dir
        self.controller = Controller(self, params)
        self.controller.update_heading_aligned(True)  # the simulated map is north-aligned
        self.origin = origin
        self.to_map = local_enu(*origin)
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.goal: list = []
        self.goal_token = 0
        self.battery = 52.0
        self.faults = {'gps': False, 'battery': False, 'obstacle': False, 'base': False}
        self.stop_until = 0.0
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._loop, daemon=True)

    # ---------------------------------------------------------------- backend API
    def start(self) -> None:
        self._thread.start()

    def shutdown(self) -> None:
        pass

    def list_missions(self):
        return list_mission_files(self.mission_dir)

    def load_mission(self, client_id: str, name: str):
        try:
            mf = load_mission_file(self._path(name))
            corridor = build_corridor(mf.corridor, self.to_map)
            exit_xy = [self.to_map(p) for p in mf.exit]
        except Exception as e:  # noqa: BLE001 - shown to the operator
            return False, f'Errore nel file missione: {e}'
        # Put the simulated robot in a "parking" spot 8 m to the side of the start,
        # unless it is already nearby.
        sx, sy, syaw = corridor.pose_at(0.0)
        if math.hypot(self.x - sx, self.y - sy) > 100:
            with self._lock:
                self.x = sx - 8 * math.sin(syaw) - 5 * math.cos(syaw)
                self.y = sy + 8 * math.cos(syaw) - 5 * math.sin(syaw)
                self.yaw = syaw
        return self.controller.load_mission(client_id, mf, corridor, exit_xy)

    def camera_available(self) -> bool:
        return False

    def camera_jpeg(self) -> Optional[bytes]:
        return None

    def set_fault(self, name: str, value: bool) -> None:
        if name in self.faults:
            self.faults[name] = value

    def _path(self, name: str) -> str:
        for ext in ('.yaml', '.yml'):
            p = os.path.join(self.mission_dir, os.path.basename(name) + ext)
            if os.path.isfile(p):
                return p
        raise FileNotFoundError(name)

    # ---------------------------------------------------------- controller Actions
    def navigate_to(self, pose: Pose2D, token: int) -> None:
        with self._lock:
            self.goal, self.goal_token = [pose], token

    def navigate_through(self, poses: Sequence[Pose2D], token: int) -> None:
        with self._lock:
            self.goal, self.goal_token = list(poses), token

    def cancel_navigation(self) -> None:
        with self._lock:
            self.goal = []

    def stop_robot(self) -> None:
        self.stop_until = time.monotonic() + 1.0

    # ---------------------------------------------------------------- simulation
    def _latlon(self, x: float, y: float) -> Tuple[float, float]:
        lat0, lon0 = self.origin
        return (lat0 + math.degrees(y / R), lon0 + math.degrees(x / (R * math.cos(math.radians(lat0)))))

    def _loop(self) -> None:
        dt = 0.05
        while True:
            time.sleep(dt)
            c = self.controller
            result = None
            with self._lock:
                if self.goal and time.monotonic() > self.stop_until:
                    if self.faults['obstacle']:
                        result = (self.goal_token, False, 'ostacolo rilevato (simulato)')
                        self.goal = []
                    else:
                        gx, gy, _ = self.goal[0]
                        d = math.hypot(gx - self.x, gy - self.y)
                        if d < (0.3 if len(self.goal) == 1 else 1.0):
                            self.goal.pop(0)
                            if not self.goal:
                                result = (self.goal_token, True, '')
                        else:
                            target = math.atan2(gy - self.y, gx - self.x)
                            err = math.atan2(math.sin(target - self.yaw), math.cos(target - self.yaw))
                            self.yaw += max(-1.0 * dt, min(1.0 * dt, err))
                            if abs(err) < 0.5:
                                v = min(c.speed_limit(), d)
                                self.x += v * dt * math.cos(self.yaw)
                                self.y += v * dt * math.sin(self.yaw)
                x, y, yaw = self.x, self.y, self.yaw
            self.battery = max(40.0, self.battery - 0.0005)
            c.update_pose(x, y, yaw)
            if not self.faults['gps']:
                lat, lon = self._latlon(x, y)
                c.update_gnss(2, lat, lon)
                c.update_gga_quality(4)  # the simulated receiver is always RTK fixed
            if not self.faults['base']:
                c.update_bunker(44.0 if self.faults['battery'] else round(self.battery, 2), 0)
            c.set_nav_ready(True)
            c.tick()
            if result:
                c.nav_result(*result)
