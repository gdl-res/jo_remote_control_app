#!/usr/bin/env python3
"""Generates the architecture diagrams (SVG) used by docs/ARCHITECTURE.md and the HTML overview.

  python3 docs/architecture/make_diagrams.py

Writes, for each diagram:
  docs/architecture/<name>.svg          standalone (white background, dark ink), for Markdown viewers
  docs/architecture/inline/<name>.svg   no background, ink = currentColor, for embedding in the HTML page
"""

from __future__ import annotations

import os
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
ACC = '#E06A00'    # road-works orange: the component this project adds
STOP = '#D4372A'   # safety stop
INK = '#1E2A30'


class D:
    def __init__(self, name, w, h, label):
        self.name, self.w, self.h, self.label = name, w, h, label
        self.parts = []

    # ------------------------------------------------------------ primitives
    def text(self, x, y, s, size=11, anchor='middle', weight='normal', color=None, halo=False, italic=False):
        fill = color or 'currentColor'
        style = ' style="paint-order:stroke;stroke:var(--bg,#fff);stroke-width:4px;stroke-linejoin:round"' if halo else ''
        it = ' font-style="italic"' if italic else ''
        self.parts.append(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
                          f'font-weight="{weight}" fill="{fill}"{it}{style}>{escape(s)}</text>')

    def box(self, x, y, w, h, title, lines=(), kind='normal', dashed=False, title_size=13, align='middle'):
        col = {'normal': 'currentColor', 'acc': ACC, 'stop': STOP}[kind]
        fo = '0.04' if kind == 'normal' else '0.13'
        dash = ' stroke-dasharray="5 4"' if dashed else ''
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="{col}" fill-opacity="{fo}" '
                          f'stroke="{col}" stroke-opacity="{0.55 if kind == "normal" else 1}" stroke-width="1.4"{dash}/>')
        n = len(lines)
        block = title_size + n * 14
        ty = y + (h - block) / 2 + title_size - 2
        tx = x + w / 2 if align == 'middle' else x + 12
        self.text(tx, ty, title, title_size, align if align == 'middle' else 'start', 'bold',
                  None if kind == 'normal' else col)
        for i, line in enumerate(lines):
            self.text(tx, ty + 15 + i * 14, line, 11, align if align == 'middle' else 'start')

    def frame(self, x, y, w, h, title):
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="none" '
                          f'stroke="currentColor" stroke-opacity="0.35" stroke-width="1.2" stroke-dasharray="6 5"/>')
        self.text(x + 12, y + 18, title, 11, 'start', 'bold')

    def arrow(self, pts, label=None, lx=None, ly=None, anchor='middle', kind='normal', dashed=False, both=False):
        col = {'normal': 'currentColor', 'acc': ACC, 'stop': STOP}[kind]
        mk = f'{self.name}-{kind}'
        dash = ' stroke-dasharray="5 4"' if dashed else ''
        start = f' marker-start="url(#{mk}-s)"' if both else ''
        p = ' '.join(f'{x},{y}' for x, y in pts)
        self.parts.append(f'<polyline points="{p}" fill="none" stroke="{col}" stroke-width="1.4"{dash} '
                          f'marker-end="url(#{mk})"{start}/>')
        if label:
            for i, part in enumerate(label.split('\n')):
                self.text(lx, ly + i * 13, part, 11, anchor, color=None if kind == 'normal' else col, halo=True)

    def line(self, pts, kind='normal', dashed=False):
        col = {'normal': 'currentColor', 'acc': ACC, 'stop': STOP}[kind]
        dash = ' stroke-dasharray="5 4"' if dashed else ''
        p = ' '.join(f'{x},{y}' for x, y in pts)
        self.parts.append(f'<polyline points="{p}" fill="none" stroke="{col}" stroke-width="1.4"{dash}/>')

    def dot(self, x, y, kind='normal'):
        col = {'normal': 'currentColor', 'acc': ACC, 'stop': STOP}[kind]
        self.parts.append(f'<circle cx="{x}" cy="{y}" r="3" fill="{col}"/>')

    # --------------------------------------------------------------- output
    def svg(self, standalone):
        defs = []
        for kind, col in (('normal', 'currentColor'), ('acc', ACC), ('stop', STOP)):
            mk = f'{self.name}-{kind}'
            defs.append(f'<marker id="{mk}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" '
                        f'orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="{col}"/></marker>')
            defs.append(f'<marker id="{mk}-s" viewBox="0 0 10 10" refX="1" refY="5" markerWidth="7" markerHeight="7" '
                        f'orient="auto"><path d="M10,0 L0,5 L10,10 z" fill="{col}"/></marker>')
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.w} {self.h}" role="img" '
                f'aria-label="{escape(self.label)}" font-family="Inter, Segoe UI, Helvetica, Arial, sans-serif"')
        if standalone:
            head += f' width="{self.w}" height="{self.h}" color="{INK}"'
        out = [head + '>', '<defs>' + ''.join(defs) + '</defs>']
        if standalone:
            out.append(f'<rect width="{self.w}" height="{self.h}" fill="#FFFFFF"/>')
        out += self.parts
        out.append('</svg>')
        return '\n'.join(out) + '\n'

    def write(self):
        os.makedirs(os.path.join(HERE, 'inline'), exist_ok=True)
        with open(os.path.join(HERE, f'{self.name}.svg'), 'w') as f:
            f.write(self.svg(True))
        with open(os.path.join(HERE, 'inline', f'{self.name}.svg'), 'w') as f:
            f.write(self.svg(False))


# ======================================================================== 1. deployment
def deployment():
    d = D('01-deployment', 1000, 440,
          'Tablets talk only to jo_operator on the robot through the 4G router; the E-STOP and RC act on the Bunker '
          'directly, outside the software.')
    d.box(20, 40, 200, 100, 'Operator tablet', ['browser (PWA, Italian UI)', 'holds control of the mission',
                                                 'heartbeat every 0.5 s'])
    d.box(20, 180, 200, 70, 'Other devices', ['watch the status', 'STOP only'])
    d.box(290, 90, 160, 80, '4G/5G router', ['Wi-Fi (WPA2)', 'fixed lease for the Zotac'])
    d.box(290, 260, 160, 70, 'Internet', ['NTRIP caster', 'OSM tiles · Leaflet CDN'])
    d.frame(520, 20, 460, 280, 'Robot · Zotac PC · Docker "jo-zotac" · ROS 2 Jazzy · CycloneDDS')
    d.box(545, 50, 410, 70, 'jo_operator  (port 8080)', ['FastAPI + rclpy in one process',
                                                         'state machine · watchdog · anomaly checks'], kind='acc')
    d.box(545, 160, 200, 80, 'jo_navigation', ['EKF odom + EKF map', 'navsat_transform · Nav2'])
    d.box(760, 160, 195, 80, 'Drivers', ['Xsens + NTRIP · Velodyne', 'RealSense ×2 · GLIM', 'bunker_base'])
    d.box(545, 350, 200, 70, 'Bunker Pro base', ['tracks · battery · CAN'])
    d.box(760, 350, 195, 70, 'Sensors', ['MTi IMU/GNSS · VLP-16', '2× D455 cameras'])
    d.box(290, 350, 160, 70, 'E-STOP + RC remote', ['primary safety devices'], kind='stop')

    d.arrow([(220, 115), (290, 115)], both=True, label='HTTP · WS', lx=255, ly=108)
    d.arrow([(220, 215), (255, 215), (255, 155), (290, 155)], both=True, label='STOP', lx=255, ly=238)
    d.arrow([(450, 105), (545, 105)], both=True, label=':8080', lx=497, ly=98, kind='acc')
    d.arrow([(370, 170), (370, 260)], both=True, label='NTRIP · tiles', lx=378, ly=219, anchor='start')
    d.arrow([(645, 120), (645, 160)], both=True, label='actions · /fromLL', lx=653, ly=144, anchor='start')
    d.arrow([(760, 200), (745, 200)])
    d.text(752, 190, 'topics', 11, 'middle', halo=True)
    d.arrow([(645, 240), (645, 350)], label='/cmd_vel → bunker_base → CAN', lx=653, ly=330, anchor='start')
    d.arrow([(857, 350), (857, 240)], label='USB · Ethernet', lx=865, ly=330, anchor='start')
    d.arrow([(450, 385), (545, 385)], kind='stop', label='direct', lx=497, ly=378)
    d.write()


# ======================================================================== 2. ROS graph
def ros_graph():
    d = D('02-ros-graph', 1000, 470,
          'ROS data flow on the robot: drivers feed GLIM and two EKFs; navsat_transform turns GNSS into map '
          'coordinates; jo_operator reads the global odometry, GNSS, Bunker status and camera, and drives Nav2.')
    d.box(50, 30, 170, 50, 'Xsens MTi', ['/imu/data'])
    d.box(50, 100, 170, 50, 'Xsens GNSS + NTRIP', ['/gnss'])
    d.box(50, 170, 170, 50, 'Velodyne VLP-16', ['/velodyne_points'])
    d.box(50, 240, 170, 50, 'RealSense D455 ×2', ['color · depth points'])
    d.box(280, 30, 180, 50, 'EKF odom', ['/odometry/local · odom→base'])
    d.box(280, 150, 180, 50, 'GLIM', ['lidar + IMU odometry'])
    d.box(510, 30, 190, 50, 'EKF map', ['/odometry/global · map→odom'])
    d.box(510, 110, 150, 40, 'navsat_transform', [], title_size=12)
    d.box(750, 30, 220, 110, 'Nav2 (GPS config)', ['planner + Graceful controller', 'costmaps: lidar + depth',
                                                  'BT sent by jo_operator', '(no Spin/BackUp)'])
    d.box(840, 220, 130, 60, 'bunker_base', ['CAN to the tracks'])
    d.box(10, 380, 960, 70, 'jo_operator', ['mission corridor (YAML → map poses) · state machine · watchdog · '
                                            'web UI on :8080'], kind='acc', title_size=14)

    d.arrow([(220, 55), (280, 55)], label='/imu/data', lx=250, ly=48)
    d.arrow([(220, 185), (280, 185)], label='points', lx=250, ly=178)
    d.arrow([(370, 150), (370, 80)], label='/glim_ros/odom', lx=378, ly=118, anchor='start')
    d.arrow([(460, 55), (510, 55)])
    d.arrow([(220, 130), (510, 130)], label='/gnss', lx=245, ly=123)
    d.arrow([(585, 110), (585, 80)], label='/odometry/gps', lx=593, ly=100, anchor='start')
    d.arrow([(700, 55), (750, 55)], label='TF', lx=725, ly=48)
    d.arrow([(915, 140), (915, 220)], label='/cmd_vel', lx=907, ly=185, anchor='end')
    # into jo_operator
    d.line([(50, 125), (28, 125), (28, 375)], kind='acc')
    d.arrow([(28, 370), (28, 380)], kind='acc')
    d.text(36, 335, '/gnss', 11, 'start', color=ACC, halo=True)
    d.arrow([(135, 290), (135, 380)], label='back camera (JPEG)', lx=143, ly=340, anchor='start', kind='acc')
    d.arrow([(690, 80), (690, 380)], label='/odometry/global', lx=682, ly=330, anchor='end', kind='acc')
    d.arrow([(560, 380), (560, 150)], label='/fromLL', lx=552, ly=300, anchor='end', kind='acc')
    d.arrow([(790, 380), (790, 140)], label='NavigateThroughPoses\nNavigateToPose · /speed_limit', lx=782, ly=240,
            anchor='end', kind='acc')
    d.arrow([(900, 280), (900, 380)], label='/bunker_status', lx=908, ly=330, anchor='start', kind='acc')
    d.write()


# ======================================================================== 3. state machine
def state_machine():
    d = D('03-state-machine', 1000, 390,
          'Mission state machine: the robot only moves in GOING_TO_START, ADVANCING and GOING_TO_EXIT; any anomaly '
          'there or in HOLD leads to SAFE_STOP, which only a human can leave.')
    y = 140
    d.box(420, 20, 160, 44, 'SAFE_STOP', [], kind='stop')
    d.box(20, y, 90, 44, 'IDLE', [], title_size=12)
    d.box(150, y, 120, 44, 'PRECHECK', [], title_size=12)
    d.box(310, y, 100, 44, 'READY', [], title_size=12)
    d.box(450, y, 160, 44, 'GOING_TO_START', [], kind='acc', title_size=12)
    d.box(660, y, 100, 44, 'HOLD', [], title_size=12)
    d.box(820, y, 130, 44, 'ADVANCING', [], kind='acc', title_size=12)
    d.box(640, 280, 160, 44, 'GOING_TO_EXIT', [], kind='acc', title_size=12)
    d.box(860, 280, 100, 44, 'DONE', [], title_size=12)

    d.arrow([(110, 162), (150, 162)], label='load', lx=130, ly=155)
    d.arrow([(270, 155), (310, 155)], label='arm', lx=290, ly=148)
    d.arrow([(310, 172), (270, 172)], label='disarm', lx=290, ly=196)
    d.arrow([(410, 162), (450, 162)], label='authorize', lx=430, ly=124)
    d.arrow([(610, 162), (660, 162)], label='at start', lx=635, ly=155)
    d.arrow([(760, 155), (820, 155)], label='advance N m', lx=790, ly=124)
    d.arrow([(820, 172), (760, 172)], label='target reached', lx=790, ly=200)
    d.arrow([(370, 184), (370, 215), (680, 215), (680, 184)], label='already on the corridor (≤ 1 m)', lx=525, ly=232)
    d.arrow([(705, 184), (705, 280)], label='end mission', lx=699, ly=262, anchor='end')
    d.arrow([(745, 184), (745, 245), (910, 245), (910, 280)], label='no exit path', lx=828, ly=262)
    d.arrow([(800, 302), (860, 302)], label='exited', lx=830, ly=295)
    # anomaly bus into SAFE_STOP
    d.line([(530, 140), (530, 100)], kind='stop')
    d.line([(710, 140), (710, 100)], kind='stop')
    d.line([(885, 140), (885, 100)], kind='stop')
    d.line([(720, 324), (720, 360), (978, 360), (978, 100)], kind='stop')
    d.line([(500, 100), (978, 100)], kind='stop')
    for x in (530, 710, 885):
        d.dot(x, 100, 'stop')
    d.arrow([(500, 100), (500, 64)], kind='stop')
    d.text(805, 92, 'STOP · anomaly · Nav2 abort/reject · tablet lost (while moving)', 11, color=STOP, halo=True)
    # leaving SAFE_STOP
    d.arrow([(420, 42), (360, 42), (360, 140)], label='resume, not on site', lx=352, ly=60, anchor='end',
            dashed=True)
    d.arrow([(580, 34), (640, 34), (640, 120), (690, 120), (690, 140)], label='resume, on site', lx=648, ly=60,
            anchor='start', dashed=True)
    d.arrow([(580, 26), (992, 26), (992, 302), (960, 302)], label='abort → manual driving', lx=780, ly=19,
            dashed=True)
    d.write()


# ======================================================================== 4. sequence
def sequence():
    d = D('04-advance-sequence', 1000, 610,
          'Sequence of one “AVANZA 10 m”: the tablet sends one command, the robot slices the corridor and runs one '
          'Nav2 goal; the watchdog runs in parallel the whole time.')
    cols = [('Tablet', 80), ('FastAPI / WS', 250), ('Controller', 420), ('ros_backend', 590), ('Nav2', 760),
            ('Bunker + EKF', 920)]
    for name, x in cols:
        kind = 'acc' if name in ('Controller', 'ros_backend', 'FastAPI / WS') else 'normal'
        d.box(x - 70, 20, 140, 36, name, [], kind=kind, title_size=12)
        d.line([(x, 56), (x, 590)], dashed=True)
    X = dict(cols)
    yy = [92]

    def msg(a, b, label, kind='normal', dashed=False):
        y = yy[0]
        xa, xb = X[a], X[b]
        d.arrow([(xa, y), (xb + (-4 if xb > xa else 4), y)], label=label, lx=(xa + xb) / 2, ly=y - 6, kind=kind,
                dashed=dashed)
        yy[0] += 36

    def note(at, label):
        y = yy[0]
        x = X[at]
        d.parts.append(f'<rect x="{x - 8}" y="{y - 14}" width="16" height="22" fill="currentColor" fill-opacity="0.12"/>')
        d.text(x + 14, y + 1, label, 11, 'start', italic=True, halo=True)
        yy[0] += 32

    msg('Tablet', 'FastAPI / WS', 'POST /api/command  advance 10')
    msg('FastAPI / WS', 'Controller', 'command(client, "advance")')
    note('Controller', 'is caller in control? HOLD? no anomaly? → slice corridor s … s+10 m, one pose every 2 m')
    msg('Controller', 'ros_backend', 'navigate_through(poses, token)')
    msg('ros_backend', 'Nav2', 'NavigateThroughPoses + no-recovery BT', kind='acc')
    msg('ros_backend', 'Nav2', '/speed_limit 0.5 m/s (every 0.5 s)')
    msg('Nav2', 'Bunker + EKF', '/cmd_vel')
    msg('Bunker + EKF', 'ros_backend', '/odometry/global · /gnss · /bunker_status', dashed=True)
    msg('ros_backend', 'Controller', 'update_pose → s, cross-track', dashed=True)
    note('Controller', 'tick() at 10 Hz: anomaly found → cancel goal + zero /cmd_vel → SAFE_STOP')
    msg('Tablet', 'FastAPI / WS', 'heartbeat {"type":"hb"} every 0.5 s', dashed=True)
    msg('FastAPI / WS', 'Tablet', 'status snapshot 5×/s', dashed=True)
    msg('Nav2', 'ros_backend', 'result SUCCEEDED')
    msg('ros_backend', 'Controller', 'on_nav_result(token)  (stale tokens ignored)')
    note('Controller', 'state → HOLD, "Avanzamento completato"')
    d.write()


# ======================================================================== 5. robot vs sim
def robot_vs_sim():
    d = D('05-robot-vs-sim', 1000, 470,
          'The simulation replaces only the sources of each topic; the topic names and the whole stack that reads '
          'them are the same as on the robot.')
    d.text(160, 30, 'On the robot (jo-zotac)', 13, weight='bold')
    d.text(500, 30, 'Same ROS names', 13, weight='bold')
    d.text(840, 30, 'In simulation (sim/)', 13, weight='bold')
    rows = [
        ('Xsens MTi driver', '/imu/data', 'Gazebo IMU sensor', False),
        ('Velodyne driver', '/velodyne_points', 'RGL lidar plugin', False),
        ('RealSense ×2 driver', '/…/camera/… (color, points)', 'Gazebo RGB-D, renamed by the bridge', False),
        ('Xsens GNSS + NTRIP', '/gnss', 'jo_sim_robot: ground truth → lat/lon', True),
        ('bunker_base (CAN)', '/bunker_status', 'jo_sim_robot: simulated battery', True),
        ('GLIM (robot config)', '/glim_ros/odom', 'ground truth, or GLIM (sim config)', True),
        ('bunker_base → tracks', '/cmd_vel', 'TrackedVehicle plugin', False),
    ]
    y = 50
    for left, topic, right, synth in rows:
        d.box(20, y, 280, 32, left, [], title_size=12)
        d.box(360, y, 280, 32, topic, [], title_size=12)
        d.box(700, y, 280, 32, right, [], kind='acc' if synth else 'normal', title_size=12)
        if topic == '/cmd_vel':
            d.arrow([(360, y + 16), (300, y + 16)])
            d.arrow([(640, y + 16), (700, y + 16)])
        else:
            d.arrow([(300, y + 16), (360, y + 16)])
            d.arrow([(700, y + 16), (640, y + 16)], kind='acc' if synth else 'normal')
        y += 44
    d.arrow([(500, y - 12), (500, y + 22)])
    d.box(250, y + 22, 500, 80, 'Unchanged in both', ['jo_navigation @ 7781883: localization_gps + navigation_gps',
                                                      'jo_operator: operator.yaml (+ sim time, mission folder)',
                                                      'web app on :8080'])
    d.write()


if __name__ == '__main__':
    for f in (deployment, ros_graph, state_machine, sequence, robot_vs_sim):
        f()
    print('ok')
