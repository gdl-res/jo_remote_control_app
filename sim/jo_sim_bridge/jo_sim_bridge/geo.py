"""Geodesy helpers for the simulated GNSS (pure Python, no ROS).

Gazebo world coordinates (x, y) are mapped to WGS84 around an origin with a local tangent plane
using the WGS84 meridian and prime-vertical radii at the origin latitude. Over the few hundred
metres of a sim world this is accurate to well under 1 cm, far below the simulated GNSS noise.

`x_bearing_deg` is the compass bearing (0 = north, 90 = east) of the Gazebo +x axis.
"""

from __future__ import annotations

import math
from typing import Tuple

WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def _radii(lat_deg: float) -> Tuple[float, float]:
    """Meridian radius M and prime-vertical radius N at a latitude, in metres."""
    s = math.sin(math.radians(lat_deg))
    w = math.sqrt(1.0 - WGS84_E2 * s * s)
    m = WGS84_A * (1.0 - WGS84_E2) / (w ** 3)
    n = WGS84_A / w
    return m, n


def xy_to_en(x: float, y: float, x_bearing_deg: float = 0.0) -> Tuple[float, float]:
    """Gazebo (x, y) -> (east, north) in metres."""
    b = math.radians(x_bearing_deg)
    # +x points along bearing b: (east, north) = (sin b, cos b)
    # +y is 90 deg counter-clockwise from +x, i.e. bearing b - 90: (east, north) = (-cos b, sin b)
    east = x * math.sin(b) - y * math.cos(b)
    north = x * math.cos(b) + y * math.sin(b)
    return east, north


def en_to_xy(east: float, north: float, x_bearing_deg: float = 0.0) -> Tuple[float, float]:
    """(east, north) in metres -> Gazebo (x, y). Inverse of xy_to_en."""
    b = math.radians(x_bearing_deg)
    x = east * math.sin(b) + north * math.cos(b)
    y = -east * math.cos(b) + north * math.sin(b)
    return x, y


def en_to_ll(east: float, north: float, lat0: float, lon0: float) -> Tuple[float, float]:
    m, n = _radii(lat0)
    lat = lat0 + math.degrees(north / m)
    lon = lon0 + math.degrees(east / (n * math.cos(math.radians(lat0))))
    return lat, lon


def ll_to_en(lat: float, lon: float, lat0: float, lon0: float) -> Tuple[float, float]:
    m, n = _radii(lat0)
    north = math.radians(lat - lat0) * m
    east = math.radians(lon - lon0) * n * math.cos(math.radians(lat0))
    return east, north


def xy_to_ll(x: float, y: float, lat0: float, lon0: float, x_bearing_deg: float = 0.0) -> Tuple[float, float]:
    return en_to_ll(*xy_to_en(x, y, x_bearing_deg), lat0, lon0)


def ll_to_xy(lat: float, lon: float, lat0: float, lon0: float, x_bearing_deg: float = 0.0) -> Tuple[float, float]:
    return en_to_xy(*ll_to_en(lat, lon, lat0, lon0), x_bearing_deg)


def yaw_from_quat(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def relative_pose_2d(ref: Tuple[float, float, float], cur: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """Pose `cur` (x, y, yaw) expressed in the frame of pose `ref` (x, y, yaw)."""
    dx, dy = cur[0] - ref[0], cur[1] - ref[1]
    c, s = math.cos(ref[2]), math.sin(ref[2])
    yaw = math.atan2(math.sin(cur[2] - ref[2]), math.cos(cur[2] - ref[2]))
    return c * dx + s * dy, -s * dx + c * dy, yaw
