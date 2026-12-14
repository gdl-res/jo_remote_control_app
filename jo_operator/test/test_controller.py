import pytest

from jo_operator import controller as C
from jo_operator.mission import Corridor, MissionFile, GeoPoint, Vertex


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class FakeActions:
    def __init__(self):
        self.calls = []

    def navigate_to(self, pose, token):
        self.calls.append(('to', pose, token))

    def navigate_through(self, poses, token):
        self.calls.append(('through', list(poses), token))

    def cancel_navigation(self):
        self.calls.append(('cancel',))

    def stop_robot(self):
        self.calls.append(('stop',))

    def last_token(self):
        return [c for c in self.calls if c[0] in ('to', 'through')][-1][2]


CORRIDOR = Corridor([Vertex(0, 0, 43.0, 10.0), Vertex(100, 0, 43.0, 10.001)])
MISSION = MissionFile('test', [GeoPoint('a', 43, 10), GeoPoint('b', 43, 10.001)])


@pytest.fixture
def env():
    clock, act = FakeClock(), FakeActions()
    c = C.Controller(act, C.Params(gps_auto_profile=False), clock=clock)  # fixed (RTK) tolerances
    def healthy(x=-5.0, y=3.0):
        c.update_pose(x, y, 0.0)
        c.update_gnss(2, 43.0, 10.0)
        c.update_bunker(50.0, 0)
        c.set_nav_ready(True)
        c.update_heading_aligned(True)
        c.heartbeat('A')
    healthy()
    return c, act, clock, healthy


def to_hold(c, act):
    assert c.command('A', 'take_control')[0]
    assert c.load_mission('A', MISSION, CORRIDOR, [(110, 5)])[0]
    for k, _ in C.MANUAL_CHECKS:
        assert c.command('A', 'set_check', {'id': k, 'value': True})[0]
    assert c.command('A', 'arm')[0]
    assert c.state == C.READY
    assert c.command('A', 'authorize')[0]
    assert c.state == C.GOING_TO_START
    c.nav_result(act.last_token(), True)
    assert c.state == C.HOLD


def test_full_mission(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    ok, _ = c.command('A', 'advance', {'meters': 10})
    assert ok and c.state == C.ADVANCING
    kind, poses, token = act.calls[-1]
    assert kind == 'through' and poses[-1][:2] == pytest.approx((10, 0))
    healthy(10.0, 0.0)
    c.nav_result(token, True)
    assert c.state == C.HOLD and c.s == pytest.approx(10)
    ok, _ = c.command('A', 'end_mission')
    assert ok and c.state == C.GOING_TO_EXIT
    c.nav_result(act.last_token(), True)
    assert c.state == C.DONE


def test_arm_requires_all_checks(env):
    c, act, clock, healthy = env
    c.command('A', 'take_control')
    c.load_mission('A', MISSION, CORRIDOR, [])
    ok, msg = c.command('A', 'arm')
    assert not ok and c.state == C.PRECHECK


def test_only_controller_can_command_but_anyone_can_stop(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    c.heartbeat('B')
    ok, _ = c.command('B', 'advance', {'meters': 5})
    assert not ok
    ok, _ = c.command('B', 'stop')
    assert ok and c.state == C.SAFE_STOP and ('stop',) in act.calls


def test_comm_loss_while_moving_stops(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    c.command('A', 'advance', {'meters': 10})
    clock.t += 1.0
    healthy(1.0, 0.0)
    c.tick()
    assert c.state == C.ADVANCING
    c.disconnect('A')
    c.tick()
    assert c.state == C.SAFE_STOP and 'tablet' in c.stop_reason


def test_comm_loss_in_hold_does_not_stop(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    c.disconnect('A')
    c.tick()
    assert c.state == C.HOLD


def test_localization_loss_stops(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    c.command('A', 'advance', {'meters': 10})
    clock.t += 3.0
    c.update_pose(1.0, 0.0, 0.0)   # odometry is still alive, GNSS is stale
    c.heartbeat('A')
    c.tick()
    assert c.state == C.SAFE_STOP


def test_off_corridor_stops(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(5.0, 2.0)
    c.tick()
    assert c.state == C.SAFE_STOP and 'percorso' in c.stop_reason


def test_low_battery_blocks_and_resume(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    c.update_bunker(44.0, 0)
    c.tick()
    assert c.state == C.SAFE_STOP
    ok, _ = c.command('A', 'resume')
    assert not ok
    c.update_bunker(50.0, 0)
    healthy(0.0, 0.0)
    ok, _ = c.command('A', 'resume')
    assert ok and c.state == C.HOLD


def test_nav_failure_stops_and_stale_results_ignored(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    c.command('A', 'advance', {'meters': 10})
    tok = act.last_token()
    c.nav_result(tok - 1, True)           # stale result
    assert c.state == C.ADVANCING
    c.nav_result(tok, False, 'ostacolo')
    assert c.state == C.SAFE_STOP and 'ostacolo' in c.stop_reason


def test_advance_limits(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    healthy(0.0, 0.0)
    assert not c.command('A', 'advance', {'meters': 100})[0]
    assert not c.command('A', 'advance', {'meters': -1})[0]
    healthy(99.8, 0.0)
    assert not c.command('A', 'advance', {'meters': 5})[0]


def test_authorize_when_already_on_corridor_skips_approach(env):
    c, act, clock, healthy = env
    healthy(30.0, 0.2)
    c.command('A', 'take_control')
    c.load_mission('A', MISSION, CORRIDOR, [])
    for k, _ in C.MANUAL_CHECKS:
        c.command('A', 'set_check', {'id': k, 'value': True})
    c.command('A', 'arm')
    c.command('A', 'authorize')
    assert c.state == C.HOLD and c.s == pytest.approx(30)


def test_takeover(env):
    c, act, clock, healthy = env
    c.command('A', 'take_control')
    c.heartbeat('B')
    assert not c.command('B', 'take_control')[0]
    assert c.command('B', 'take_control', {'force': True})[0]
    assert c.controller_id == 'B'


def test_end_without_exit_goes_done(env):
    c, act, clock, healthy = env
    c.command('A', 'take_control')
    c.load_mission('A', MISSION, CORRIDOR, [])
    for k, _ in C.MANUAL_CHECKS:
        c.command('A', 'set_check', {'id': k, 'value': True})
    c.command('A', 'arm')
    c.command('A', 'authorize')
    c.nav_result(act.last_token(), True)
    healthy(0.0, 0.0)
    assert c.command('A', 'end_mission')[0] and c.state == C.DONE


def test_snapshot_serializable(env):
    import json
    c, act, clock, healthy = env
    to_hold(c, act)
    json.dumps(c.snapshot('A'))


# ----------------------------------------------------------- heading alignment, dry run
def test_mission_refused_before_heading_alignment():
    clock, act = FakeClock(), FakeActions()
    c = C.Controller(act, C.Params(), clock=clock)
    c.heartbeat('A')
    assert c.command('A', 'take_control')[0]
    ok, msg = c.load_mission('A', MISSION, CORRIDOR, [])
    assert not ok and 'heading_align' in msg
    c.update_heading_aligned(True)
    assert c.load_mission('A', MISSION, CORRIDOR, [])[0]


def test_new_alignment_after_loading_stops_and_requires_reload(env):
    c, act, clock, healthy = env
    to_hold(c, act)
    assert c.state == C.HOLD
    c.update_heading_aligned(False)   # GPS dropout: stops, but the mission stays valid
    c.tick()
    assert c.state == C.SAFE_STOP
    c.update_heading_aligned(True)
    assert c.command('A', 'resume')[0]
    c.update_heading_aligned(True, new_alignment=True)  # heading_align applied a new datum
    c.tick()
    assert c.state == C.SAFE_STOP
    ok, msg = c.command('A', 'resume')
    assert not ok and 'ricaricare' in msg
    assert c.command('A', 'abort')[0]
    assert c.load_mission('A', MISSION, CORRIDOR, [])[0]
    assert not [a for a in c._anomalies() if a[0] == 'heading']


def test_dry_run_cannot_arm():
    clock, act = FakeClock(), FakeActions()
    c = C.Controller(act, C.Params(drive_enabled=False), clock=clock)
    c.update_pose(-5.0, 3.0, 0.0)
    c.update_gnss(2, 43.0, 10.0)
    c.update_bunker(50.0, 0)
    c.set_nav_ready(True)
    c.update_heading_aligned(True)
    c.heartbeat('A')
    assert c.command('A', 'take_control')[0]
    assert c.load_mission('A', MISSION, CORRIDOR, [])[0]
    for k, _ in C.MANUAL_CHECKS:
        c.command('A', 'set_check', {'id': k, 'value': True})
    ok, msg = c.command('A', 'arm')
    assert not ok and c.state == C.PRECHECK
    assert not c.snapshot('A')['drive_enabled']


# ----------------------------------------------------------- automatic GPS profile
@pytest.fixture
def env_auto():
    clock, act = FakeClock(), FakeActions()
    c = C.Controller(act, C.Params(), clock=clock)
    def healthy(x=-5.0, y=3.0):
        c.update_pose(x, y, 0.0)
        c.update_gnss(2, 43.0, 10.0)
        c.update_bunker(50.0, 0)
        c.set_nav_ready(True)
        c.update_heading_aligned(True)
        c.heartbeat('A')
    healthy()
    return c, act, clock, healthy


def test_gps_profile_follows_rtk_fix(env_auto):
    c, act, clock, healthy = env_auto
    assert not c.gps_precise                      # no /nmea yet: degraded profile
    assert c.max_cross_track() == 3.0 and c.p.gps_degraded_work_speed == 0.4
    c.update_gga_quality(4)
    c.tick()
    assert not c.gps_precise                      # RTK must hold for rtk_hold s first
    clock.t += 6.0
    healthy()
    c.update_gga_quality(4)
    c.tick()
    assert c.gps_precise and c.max_cross_track() == 1.5
    c.update_gga_quality(5)                       # RTK float: degraded at once
    c.tick()
    assert not c.gps_precise and c.max_cross_track() == 3.0


def test_degraded_corridor_tolerance_and_no_stop_when_rtk_returns(env_auto):
    c, act, clock, healthy = env_auto
    to_hold(c, act)
    c.nav_result(act.last_token(), True)
    assert c.state == C.HOLD
    healthy(x=10.0, y=2.5)                        # 2.5 m off: fine without RTK (3.0 m)
    c.tick()
    assert c.state == C.HOLD
    for _ in range(3):                            # RTK comes back, but 2.5 m > 1.5 m: stay degraded
        clock.t += 3.0
        healthy(x=10.0, y=2.5)
        c.update_gga_quality(4)
        c.tick()
    assert c.state == C.HOLD and not c.gps_precise
    healthy(x=12.0, y=0.5)
    c.update_gga_quality(4)
    c.tick()
    assert c.gps_precise and c.state == C.HOLD
