import math
import os

import pytest

from jo_operator.mission import (Corridor, GeoPoint, Vertex, build_corridor,
                                 load_mission_file, local_enu)

HERE = os.path.dirname(__file__)


def l_corridor():
    # 10 m east, then 10 m north
    return Corridor([Vertex(0, 0, 0, 0), Vertex(10, 0, 0, 1), Vertex(10, 10, 1, 1)])


def test_length_and_pose():
    c = l_corridor()
    assert c.length == pytest.approx(20)
    x, y, yaw = c.pose_at(5)
    assert (x, y) == pytest.approx((5, 0)) and yaw == pytest.approx(0)
    x, y, yaw = c.pose_at(15)
    assert (x, y) == pytest.approx((10, 5)) and yaw == pytest.approx(math.pi / 2)
    assert c.pose_at(-3)[:2] == pytest.approx((0, 0))
    assert c.pose_at(99)[:2] == pytest.approx((10, 10))


def test_project():
    c = l_corridor()
    s, d = c.project(4, 1.0)
    assert s == pytest.approx(4) and d == pytest.approx(1.0)
    s, d = c.project(11, 7)
    assert s == pytest.approx(17) and d == pytest.approx(1.0)


def test_project_with_hint_on_folded_corridor():
    # Out and back on two parallel lines 1 m apart
    c = Corridor([Vertex(0, 0, 0, 0), Vertex(20, 0, 0, 0), Vertex(20, 1, 0, 0), Vertex(0, 1, 0, 0)])
    s, _ = c.project(5, 0.6, s_hint=5)
    assert s == pytest.approx(5)          # stays on the outbound leg
    s, _ = c.project(5, 0.6, s_hint=36)
    assert s == pytest.approx(36)         # stays on the return leg


def test_slice_includes_corner_and_end():
    c = l_corridor()
    poses = c.slice(6, 14, spacing=2)
    pts = [p[:2] for p in poses]
    assert pts[-1] == pytest.approx((10, 4))
    assert any(p == pytest.approx((10, 0)) for p in pts)  # corner kept
    assert all(math.hypot(b[0] - a[0], b[1] - a[1]) <= 2.01 for a, b in zip(pts, pts[1:]))
    assert c.slice(20, 25) == []


def test_latlon_interpolation():
    c = l_corridor()
    assert c.latlon_at(15) == pytest.approx((0.5, 1))


def test_load_demo_mission_and_build():
    mf = load_mission_file(os.path.join(HERE, '..', 'missions', 'demo_strada.yaml'))
    assert [p.label for p in mf.corridor] == ['start', 'p1', 'p2', 'p3', 'fine']
    assert [p.label for p in mf.exit] == ['parking']
    c = build_corridor(mf.corridor, local_enu(mf.corridor[0].lat, mf.corridor[0].lon))
    assert 150 < c.length < 220


def test_bad_mission(tmp_path):
    f = tmp_path / 'bad.yaml'
    f.write_text('points: {a: {lat: 1, lon: 2}}\nmission: [a, b]\n')
    with pytest.raises(ValueError):
        load_mission_file(str(f))


def test_degenerate_corridor():
    with pytest.raises(ValueError):
        build_corridor([GeoPoint('a', 1, 1), GeoPoint('b', 1, 1)], local_enu(1, 1))
