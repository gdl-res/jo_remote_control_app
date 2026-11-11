"""Mission state machine and safety checks (pure Python, no ROS imports).

All mission logic is here so it can be unit-tested and run against either
backend: the real ROS 2 robot (ros_backend.py) or the simulator (sim_backend.py).

States, simplified from the mission proposal (Idle, Pre-check, waiting for
authorization, positioning, follow, safe hold, end):

  IDLE -> PRECHECK -> READY -> GOING_TO_START -> HOLD <-> ADVANCING
       HOLD -> GOING_TO_EXIT -> DONE
  any motion state, or HOLD -> SAFE_STOP (operator STOP or a detected anomaly)
  SAFE_STOP -> HOLD or READY (Resume, once no anomaly is active) | DONE (Abort)
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Protocol, Sequence, Tuple

from .mission import Corridor, MissionFile, Pose2D

IDLE = 'IDLE'
PRECHECK = 'PRECHECK'
READY = 'READY'
GOING_TO_START = 'GOING_TO_START'
HOLD = 'HOLD'
ADVANCING = 'ADVANCING'
GOING_TO_EXIT = 'GOING_TO_EXIT'
SAFE_STOP = 'SAFE_STOP'
DONE = 'DONE'

MOTION_STATES = (GOING_TO_START, ADVANCING, GOING_TO_EXIT)

STATE_LABELS = {
    IDLE: 'Nessuna missione',
    PRECHECK: 'Controlli pre-partenza',
    READY: 'Pronto - in attesa di autorizzazione',
    GOING_TO_START: 'In movimento verso il cantiere',
    HOLD: 'In posizione - fermo',
    ADVANCING: 'Avanzamento in corso',
    GOING_TO_EXIT: 'Uscita dal cantiere',
    SAFE_STOP: 'FERMO DI SICUREZZA',
    DONE: 'Missione terminata',
}

MANUAL_CHECKS = [
    ('lights', 'Luci / lampeggianti accesi'),
    ('sign', 'Cartello / pannello montato e visibile'),
    ('estop', 'Pulsante di emergenza testato'),
    ('brakes', 'Freni / radiocomando verificati'),
    ('area', 'Area intorno al robot libera'),
]

AUTO_CHECK_LABELS = {
    'loc': 'Localizzazione GPS',
    'base': 'Base robot (Bunker) connessa',
    'battery': 'Batteria',
    'nav': 'Sistema di navigazione',
    'comms': 'Collegamento con questo dispositivo',
}


class Actions(Protocol):
    """What the controller needs from a backend. Every call must return immediately."""

    def navigate_to(self, pose: Pose2D, token: int) -> None: ...
    def navigate_through(self, poses: Sequence[Pose2D], token: int) -> None: ...
    def cancel_navigation(self) -> None: ...
    def stop_robot(self) -> None: ...


@dataclass
class Params:
    comm_timeout: float = 2.0          # s without a heartbeat from the controlling device
    takeover_timeout: float = 5.0      # a stale controller can be replaced without force
    odom_timeout: float = 1.0
    gnss_timeout: float = 2.0
    min_gnss_status: int = 0           # NavSatFix status: -1 no fix, 0 fix, 1 SBAS, 2 GBAS/RTK
    require_bunker: bool = True
    bunker_timeout: float = 2.0
    battery_low_v: float = 46.0        # Bunker Pro: 48 V pack
    max_cross_track: float = 1.5       # m from the corridor before SAFE_STOP
    on_corridor_tolerance: float = 1.0  # robot already on corridor -> skip GOING_TO_START
    work_speed: float = 0.5            # m/s cap while advancing
    approach_speed: float = 0.3        # m/s cap while entering/leaving the road
    advance_steps: List[float] = field(default_factory=lambda: [5.0, 10.0, 20.0])
    max_advance: float = 30.0
    slice_spacing: float = 2.0
    end_tolerance: float = 0.5         # m: corridor considered finished


class Controller:
    def __init__(self, actions: Actions, params: Optional[Params] = None, clock=time.monotonic):
        self.actions = actions
        self.p = params or Params()
        self.clock = clock
        self.lock = threading.RLock()

        self.state = IDLE
        self.mission: Optional[MissionFile] = None
        self.corridor: Optional[Corridor] = None
        self.exit_poses: List[Pose2D] = []
        self.exit_latlon: List[Tuple[float, float]] = []
        self.manual_checks: Dict[str, bool] = {}
        self.on_site = False
        self.s = 0.0
        self.cross_track = float('inf')
        self.target_s: Optional[float] = None
        self.stop_reason = ''
        self.token = 0

        self.controller_id: Optional[str] = None
        self.heartbeats: Dict[str, float] = {}

        self.pose: Optional[Pose2D] = None
        self.odom_t = -math.inf
        self.gnss = {'status': None, 'lat': None, 'lon': None}
        self.gnss_t = -math.inf
        self.bunker = {'voltage': None, 'error_code': None}
        self.bunker_t = -math.inf
        self.nav_ready = False

        self.events: deque = deque(maxlen=30)
        self._log('Sistema avviato')

    # ------------------------------------------------------------------ inputs
    def update_pose(self, x: float, y: float, yaw: float) -> None:
        with self.lock:
            self.pose = (x, y, yaw)
            self.odom_t = self.clock()
            if self.corridor:
                hint = self.s if self.on_site else None
                self.s, self.cross_track = self.corridor.project(x, y, hint)

    def update_gnss(self, status: int, lat: float, lon: float) -> None:
        with self.lock:
            self.gnss = {'status': status, 'lat': lat, 'lon': lon}
            self.gnss_t = self.clock()

    def update_bunker(self, voltage: float, error_code: int) -> None:
        with self.lock:
            self.bunker = {'voltage': voltage, 'error_code': error_code}
            self.bunker_t = self.clock()

    def set_nav_ready(self, ready: bool) -> None:
        with self.lock:
            self.nav_ready = ready

    def heartbeat(self, client_id: str) -> None:
        with self.lock:
            self.heartbeats[client_id] = self.clock()

    def disconnect(self, client_id: str) -> None:
        with self.lock:
            self.heartbeats.pop(client_id, None)

    def nav_result(self, token: int, success: bool, message: str = '') -> None:
        with self.lock:
            if token != self.token or self.state not in MOTION_STATES:
                return
            if not success:
                self._safe_stop(f'Navigazione non riuscita: {message or "errore"}')
                return
            if self.state == GOING_TO_START:
                self.on_site = True
                self._set_state(HOLD, 'Robot in posizione in coda al cantiere')
            elif self.state == ADVANCING:
                self.target_s = None
                self._set_state(HOLD, f'Avanzamento completato ({self.s:.0f} m)')
            elif self.state == GOING_TO_EXIT:
                self.on_site = False
                self._set_state(DONE, 'Robot uscito dal cantiere')

    # ---------------------------------------------------------------- commands
    def command(self, client_id: str, cmd: str, args: Optional[dict] = None) -> Tuple[bool, str]:
        """Entry point for every UI command. Returns (ok, message)."""
        args = args or {}
        with self.lock:
            if cmd == 'stop':  # every connected device may press STOP
                return self._cmd_stop(client_id)
            if cmd == 'take_control':
                return self._take_control(client_id, bool(args.get('force')))
            if client_id != self.controller_id:
                return False, 'Questo dispositivo non ha il controllo. Premi "Prendi controllo".'
            handler = getattr(self, f'_cmd_{cmd}', None)
            if handler is None or cmd not in self._allowed():
                return False, f'Comando non disponibile nello stato attuale ({STATE_LABELS[self.state]})'
            return handler(**args)

    def load_mission(self, client_id: str, mission: MissionFile, corridor: Corridor,
                     exit_xy: Sequence[Tuple[float, float]]) -> Tuple[bool, str]:
        """Called by the backend after it converts lat/lon to the map frame."""
        with self.lock:
            if client_id != self.controller_id:
                return False, 'Questo dispositivo non ha il controllo.'
            if 'load_mission' not in self._allowed():
                return False, 'Impossibile caricare una missione ora.'
            self.mission, self.corridor = mission, corridor
            self.exit_latlon = [(p.lat, p.lon) for p in mission.exit]
            self.exit_poses = []
            prev = corridor.pose_at(corridor.length)[:2]
            for x, y in exit_xy:
                yaw = math.atan2(y - prev[1], x - prev[0])
                self.exit_poses.append((x, y, yaw))
                prev = (x, y)
            self.manual_checks = {k: False for k, _ in MANUAL_CHECKS}
            self.on_site, self.target_s, self.stop_reason = False, None, ''
            self.s, self.cross_track = 0.0, float('inf')
            if self.pose:
                self.s, self.cross_track = corridor.project(self.pose[0], self.pose[1])
            self._set_state(PRECHECK, f'Missione "{mission.name}" caricata ({corridor.length:.0f} m)')
            return True, 'Missione caricata'

    def _take_control(self, client_id: str, force: bool) -> Tuple[bool, str]:
        if self.controller_id == client_id:
            return True, 'Hai già il controllo'
        cur_hb = self.heartbeats.get(self.controller_id or '', -math.inf)
        stale = self.clock() - cur_hb > self.p.takeover_timeout
        if self.controller_id and not stale and not force:
            return False, 'Un altro dispositivo ha il controllo. Conferma per prenderlo comunque.'
        self.controller_id = client_id
        self.heartbeat(client_id)
        if self.state in MOTION_STATES:
            self._safe_stop('Cambio dispositivo di controllo')
        self._log('Controllo assunto da un nuovo dispositivo')
        return True, 'Controllo acquisito'

    def _cmd_stop(self, client_id: str) -> Tuple[bool, str]:
        if self.state in MOTION_STATES or self.state == HOLD:
            self._safe_stop('STOP premuto dall\'operatore')
        else:
            self.actions.cancel_navigation()
            self.actions.stop_robot()
            self._log('STOP premuto')
        return True, 'Robot fermato'

    def _cmd_unload(self) -> Tuple[bool, str]:
        self.mission = self.corridor = None
        self.exit_poses, self.exit_latlon = [], []
        self._set_state(IDLE, 'Missione scaricata')
        return True, 'Missione scaricata'

    def _cmd_set_check(self, id: str, value: bool) -> Tuple[bool, str]:
        if id not in self.manual_checks:
            return False, 'Controllo sconosciuto'
        self.manual_checks[id] = bool(value)
        return True, ''

    def _cmd_arm(self) -> Tuple[bool, str]:
        failed = [c['label'] for c in self._checks() if not c['ok']]
        if failed:
            return False, 'Controlli non superati: ' + ', '.join(failed)
        self._set_state(READY, 'Sistema armato')
        return True, 'Sistema armato'

    def _cmd_disarm(self) -> Tuple[bool, str]:
        self._set_state(PRECHECK, 'Sistema disarmato')
        return True, ''

    def _cmd_authorize(self) -> Tuple[bool, str]:
        assert self.corridor
        anomalies = self._anomalies()
        if anomalies:
            return False, 'Impossibile partire: ' + '; '.join(m for _, m in anomalies)
        if self.cross_track <= self.p.on_corridor_tolerance and self.s < self.corridor.length - self.p.end_tolerance:
            self.on_site = True
            self._set_state(HOLD, f'Robot già sul percorso ({self.s:.0f} m): in posizione')
            return True, 'Robot già sul percorso'
        self.token += 1
        self._set_state(GOING_TO_START, 'Ingresso nel cantiere autorizzato')
        self.actions.navigate_to(self.corridor.pose_at(0.0), self.token)
        return True, 'Ingresso autorizzato'

    def _cmd_advance(self, meters: float) -> Tuple[bool, str]:
        assert self.corridor
        meters = float(meters)
        if not 0 < meters <= self.p.max_advance:
            return False, f'Avanzamento non valido (max {self.p.max_advance:.0f} m)'
        if self.s >= self.corridor.length - self.p.end_tolerance:
            return False, 'Fine del percorso raggiunta'
        anomalies = self._anomalies()
        if anomalies:
            return False, 'Impossibile avanzare: ' + '; '.join(m for _, m in anomalies)
        self.target_s = min(self.s + meters, self.corridor.length)
        poses = self.corridor.slice(self.s, self.target_s, self.p.slice_spacing)
        if not poses:
            return False, 'Nulla da percorrere'
        self.token += 1
        self._set_state(ADVANCING, f'Avanzamento di {self.target_s - self.s:.0f} m')
        self.actions.navigate_through(poses, self.token)
        return True, 'Avanzamento avviato'

    def _cmd_end_mission(self) -> Tuple[bool, str]:
        if self.exit_poses:
            anomalies = self._anomalies()
            if anomalies:
                return False, 'Impossibile uscire: ' + '; '.join(m for _, m in anomalies)
            self.token += 1
            self._set_state(GOING_TO_EXIT, 'Uscita dal cantiere autorizzata')
            self.actions.navigate_through(self.exit_poses, self.token)
            return True, 'Uscita avviata'
        self.on_site = False
        self._set_state(DONE, 'Missione terminata (nessun percorso di uscita: guidare con radiocomando)')
        return True, 'Missione terminata'

    def _cmd_resume(self) -> Tuple[bool, str]:
        anomalies = self._anomalies()
        if anomalies:
            return False, 'Anomalie ancora attive: ' + '; '.join(m for _, m in anomalies)
        self.stop_reason = ''
        if self.on_site:
            self._set_state(HOLD, 'Ripresa: robot in posizione')
        else:
            self._set_state(READY, 'Ripresa: in attesa di autorizzazione')
        return True, 'Ripresa'

    def _cmd_abort(self) -> Tuple[bool, str]:
        self.on_site = False
        self._set_state(DONE, 'Missione interrotta (guida manuale)')
        return True, 'Missione interrotta'

    def _cmd_new_mission(self) -> Tuple[bool, str]:
        return self._cmd_unload()

    # ------------------------------------------------------------------- logic
    def tick(self) -> None:
        """Call this periodically (about 10 Hz). It runs the watchdog and anomaly checks."""
        with self.lock:
            if self.state in MOTION_STATES:
                anomalies = self._anomalies()
                if anomalies:
                    self._safe_stop('; '.join(m for _, m in anomalies))
                    return
                if self.state == ADVANCING and self.target_s is not None and self.s > self.target_s + 3.0:
                    self._safe_stop('Il robot ha superato il punto di arrivo')
            elif self.state == HOLD:
                anomalies = [a for a in self._anomalies() if a[0] != 'comms']
                if anomalies:
                    self._safe_stop('; '.join(m for _, m in anomalies))

    def _anomalies(self) -> List[Tuple[str, str]]:
        now = self.clock()
        out = []
        hb = self.heartbeats.get(self.controller_id or '', -math.inf)
        if now - hb > self.p.comm_timeout:
            out.append(('comms', 'collegamento con il tablet perso'))
        if now - self.odom_t > self.p.odom_timeout:
            out.append(('loc', 'localizzazione assente'))
        elif now - self.gnss_t > self.p.gnss_timeout:
            out.append(('loc', 'GPS assente'))
        elif self.gnss['status'] is None or self.gnss['status'] < self.p.min_gnss_status:
            out.append(('loc', 'segnale GPS insufficiente'))
        if self.p.require_bunker:
            if now - self.bunker_t > self.p.bunker_timeout:
                out.append(('base', 'base robot non risponde'))
            elif self.bunker['voltage'] is not None and self.bunker['voltage'] < self.p.battery_low_v:
                out.append(('battery', f'batteria scarica ({self.bunker["voltage"]:.1f} V)'))
        if not self.nav_ready:
            out.append(('nav', 'navigazione non disponibile'))
        if self.on_site and self.state in (HOLD, ADVANCING) and self.cross_track > self.p.max_cross_track:
            out.append(('corridor', f'robot fuori dal percorso ({self.cross_track:.1f} m)'))
        return out

    def _checks(self) -> List[dict]:
        bad = {k for k, _ in self._anomalies()}
        checks = [{'id': k, 'label': lbl, 'ok': k not in bad, 'auto': True}
                  for k, lbl in AUTO_CHECK_LABELS.items()
                  if self.p.require_bunker or k not in ('base', 'battery')]
        checks += [{'id': k, 'label': lbl, 'ok': self.manual_checks.get(k, False), 'auto': False}
                   for k, lbl in MANUAL_CHECKS]
        return checks

    def _allowed(self) -> List[str]:
        s = self.state
        allowed = {
            IDLE: ['load_mission'],
            PRECHECK: ['load_mission', 'unload', 'set_check', 'arm'],
            READY: ['authorize', 'disarm'],
            GOING_TO_START: [],
            HOLD: ['advance', 'end_mission'],
            ADVANCING: [],
            GOING_TO_EXIT: [],
            SAFE_STOP: ['resume', 'abort'],
            DONE: ['new_mission', 'load_mission'],
        }[s]
        return allowed

    def _safe_stop(self, reason: str) -> None:
        self.token += 1  # ignore results from the cancelled goal
        self.actions.cancel_navigation()
        self.actions.stop_robot()
        self.target_s = None
        self.stop_reason = reason
        self._set_state(SAFE_STOP, f'FERMO: {reason}')

    def _set_state(self, state: str, msg: str) -> None:
        self.state = state
        self._log(msg)

    def _log(self, msg: str) -> None:
        self.events.appendleft({'t': time.strftime('%H:%M:%S'), 'msg': msg})

    def speed_limit(self) -> float:
        with self.lock:
            return self.p.approach_speed if self.state in (GOING_TO_START, GOING_TO_EXIT) else self.p.work_speed

    # ---------------------------------------------------------------- snapshot
    def snapshot(self, client_id: Optional[str] = None) -> dict:
        with self.lock:
            now = self.clock()
            c = self.corridor
            hb = self.heartbeats.get(self.controller_id or '', -math.inf)
            return {
                'state': self.state,
                'state_label': STATE_LABELS[self.state],
                'stop_reason': self.stop_reason,
                'has_control': client_id is not None and client_id == self.controller_id,
                'controller_present': self.controller_id is not None and now - hb < self.p.takeover_timeout,
                'allowed': self._allowed(),
                'checks': self._checks() if self.state in (PRECHECK, READY, SAFE_STOP) else [],
                'alarms': [m for _, m in self._anomalies()] if self.state not in (IDLE, DONE) else [],
                'advance_steps': self.p.advance_steps,
                'speed_limit': self.speed_limit(),
                'mission': None if not c else {
                    'name': self.mission.name,
                    'description': self.mission.description,
                    'length': round(c.length, 1),
                    'corridor': c.latlon_polyline(),
                    'exit': self.exit_latlon,
                    'has_exit': bool(self.exit_poses),
                },
                'progress': None if not c else {
                    's': round(self.s, 1),
                    'cross_track': None if math.isinf(self.cross_track) else round(self.cross_track, 2),
                    'target_s': None if self.target_s is None else round(self.target_s, 1),
                    'target_latlon': None if self.target_s is None else c.latlon_at(self.target_s),
                    'remaining': round(max(0.0, c.length - self.s), 1),
                    'on_site': self.on_site,
                },
                'robot': {
                    'lat': self.gnss['lat'], 'lon': self.gnss['lon'],
                    'gnss_status': self.gnss['status'],
                    'gnss_age': None if math.isinf(self.gnss_t) else round(now - self.gnss_t, 1),
                    'odom_age': None if math.isinf(self.odom_t) else round(now - self.odom_t, 1),
                    'battery_v': self.bunker['voltage'],
                    'battery_low_v': self.p.battery_low_v,
                    'bunker_error': self.bunker['error_code'],
                    'heading': None if not self.pose else self.pose[2],
                },
                'events': list(self.events)[:10],
            }
