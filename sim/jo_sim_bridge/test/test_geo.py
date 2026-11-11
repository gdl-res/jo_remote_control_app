import math

import pytest
import yaml

from jo_sim_bridge.geo import ll_to_xy, relative_pose_2d, xy_to_en, xy_to_ll

LAT0, LON0 = 43.68508334, 10.48699834


def test_north_is_plus_x_by_default():
    lat, lon = xy_to_ll(100.0, 0.0, LAT0, LON0)
    assert lat > LAT0 and lon == pytest.approx(LON0)
    assert (lat - LAT0) * 111_100 == pytest.approx(100.0, rel=0.01)  # ~111.1 km per degree at 43.7 N


def test_plus_y_is_west_by_default():
    lat, lon = xy_to_ll(0.0, 50.0, LAT0, LON0)
    assert lon < LON0 and lat == pytest.approx(LAT0)


def test_round_trip():
    for bearing in (0.0, 30.0, 90.0, -135.0):
        for x, y in ((0, 0), (120.5, -40.2), (-300, 250)):
            lat, lon = xy_to_ll(x, y, LAT0, LON0, bearing)
            bx, by = ll_to_xy(lat, lon, LAT0, LON0, bearing)
            assert bx == pytest.approx(x, abs=1e-6) and by == pytest.approx(y, abs=1e-6)


def test_bearing_rotates_axes():
    e, n = xy_to_en(1.0, 0.0, 90.0)  # +x pointing east
    assert e == pytest.approx(1.0) and n == pytest.approx(0.0, abs=1e-12)


def test_distance_matches_haversine():
    lat, lon = xy_to_ll(150.0, -90.0, LAT0, LON0)
    p1, p2 = math.radians(LAT0), math.radians(lat)
    dl = math.radians(lon - LON0)
    h = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    d = 2 * 6371008.8 * math.asin(math.sqrt(h))
    assert d == pytest.approx(math.hypot(150.0, 90.0), rel=0.005)


def test_relative_pose():
    x, y, yaw = relative_pose_2d((1.0, 2.0, math.pi / 2), (1.0, 5.0, math.pi))
    assert (x, y, yaw) == pytest.approx((3.0, 0.0, math.pi / 2))


def test_origin_file_matches_node_defaults():
    import os
    import re
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, '..', 'config', 'jo_road_origin.yaml')) as f:
        p = yaml.safe_load(f)['jo_sim_robot']['ros__parameters']
    with open(os.path.join(here, '..', 'jo_sim_bridge', 'sim_robot.py')) as f:
        src = f.read()
    assert float(re.search(r"p\('origin_lat', ([0-9.]+)\)", src).group(1)) == p['origin_lat']
    assert float(re.search(r"p\('origin_lon', ([0-9.]+)\)", src).group(1)) == p['origin_lon']
