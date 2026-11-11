#!/usr/bin/env python3
"""Generates the Gazebo world and the GNSS origin for a mission YAML.

The world has a road along the mission corridor, an area for the exit/parking points,
poles and buildings beside the road (structure for the lidar and GLIM), and the robot spawn
point beside the start of the corridor, so that the operator app goes through the approach phase.

Usage (from sim/jo_sim_bridge):
  python3 tools/make_road_world.py ../../jo_operator/missions/demo_strada.yaml \
      --world worlds/jo_road.sdf --origin config/jo_road_origin.yaml

Gazebo +x points north (x_bearing_deg = 0) to match jo_navigation's navsat_transform config
(see the README, "Heading").
"""

from __future__ import annotations

import argparse
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from jo_sim_bridge.geo import en_to_ll, ll_to_en, ll_to_xy  # noqa: E402

ROAD_WIDTH = 6.0
POLE_SPACING = 12.0
POLE_OFFSET = 4.5  # m from the road centre line
SPAWN_OFFSET = 7.0  # m from the corridor start, to the right of the driving direction
WORLD_NAME = 'jo_road'


def box(name, x, y, z, yaw, sx, sy, sz, rgb, collide=True, static=True):
    geom = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    col = f'<collision name="c">{geom}</collision>' if collide else ''
    r, g, b = rgb
    return (f'<model name="{name}"><static>{str(static).lower()}</static>'
            f'<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose><link name="link">{col}'
            f'<visual name="v">{geom}<material><ambient>{r} {g} {b} 1</ambient>'
            f'<diffuse>{r} {g} {b} 1</diffuse></material></visual></link></model>\n')


def cylinder(name, x, y, radius, height, rgb):
    geom = f'<geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry>'
    r, g, b = rgb
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>'
            f'<link name="link"><collision name="c">{geom}</collision><visual name="v">{geom}'
            f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>'
            f'</visual></link></model>\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mission')
    ap.add_argument('--world', required=True)
    ap.add_argument('--origin', required=True)
    a = ap.parse_args()

    with open(a.mission) as f:
        m = yaml.safe_load(f)
    pts = m['points']
    corridor = [(pts[k]['lat'], pts[k]['lon']) for k in m['mission']]
    exit_pts = [(pts[k]['lat'], pts[k]['lon']) for k in m.get('exit', [])]

    # Spawn point: SPAWN_OFFSET metres to the right of the corridor start.
    lat_s, lon_s = corridor[0]
    e1, n1 = ll_to_en(*corridor[1], lat_s, lon_s)
    d = math.hypot(e1, n1)
    right_e, right_n = n1 / d, -e1 / d  # driving direction rotated -90 deg
    origin = en_to_ll(right_e * SPAWN_OFFSET, right_n * SPAWN_OFFSET, lat_s, lon_s)

    to_xy = lambda ll: ll_to_xy(ll[0], ll[1], origin[0], origin[1], 0.0)  # noqa: E731
    cxy = [to_xy(p) for p in corridor]
    exy = [to_xy(p) for p in exit_pts]

    models = []
    # Road: one box per corridor segment, slightly longer to close the joints
    for i, ((x0, y0), (x1, y1)) in enumerate(zip(cxy, cxy[1:])):
        L = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        models.append(box(f'road_{i}', (x0 + x1) / 2, (y0 + y1) / 2, 0.005, yaw, L + ROAD_WIDTH * 0.3,
                          ROAD_WIDTH, 0.01, (0.18, 0.18, 0.18), collide=False))
        # dashed white centre line
        n_dash = int(L // 6)
        for k in range(n_dash):
            t = (k + 0.5) / max(n_dash, 1)
            models.append(box(f'dash_{i}_{k}', x0 + t * (x1 - x0), y0 + t * (y1 - y0), 0.012, yaw, 3.0, 0.15,
                              0.005, (0.95, 0.95, 0.95), collide=False))
        # poles on both sides (structure for the lidar / GLIM)
        nx, ny = -math.sin(yaw), math.cos(yaw)
        n_pole = int(L // POLE_SPACING)
        for k in range(n_pole + 1):
            t = k / max(n_pole, 1)
            px, py = x0 + t * (x1 - x0), y0 + t * (y1 - y0)
            for side in (1, -1):
                off = POLE_OFFSET if side == 1 else POLE_OFFSET + 1.5
                models.append(cylinder(f'pole_{i}_{k}_{side}', px + side * nx * off, py + side * ny * off, 0.12,
                                       2.5, (0.6, 0.6, 0.6)))
        # a building every other segment, alternating sides
        side = 1 if i % 2 == 0 else -1
        bx, by = (x0 + x1) / 2 + side * nx * 16, (y0 + y1) / 2 + side * ny * 16
        models.append(box(f'building_{i}', bx, by, 3.0, yaw, min(L * 0.6, 25), 8, 6, (0.75, 0.68, 0.55)))

    # Parking / exit area
    for j, (x, y) in enumerate(exy):
        models.append(box(f'parking_{j}', x, y, 0.006, 0.0, 10, 10, 0.012, (0.35, 0.35, 0.38), collide=False))
    # Spawn pad at the origin
    models.append(box('spawn_pad', 0, 0, 0.004, 0.0, 4, 4, 0.008, (0.55, 0.5, 0.4), collide=False))

    xs = [p[0] for p in cxy + exy] + [0.0]
    ys = [p[1] for p in cxy + exy] + [0.0]
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    size = max(max(xs) - min(xs), max(ys) - min(ys)) + 120

    world = f"""<?xml version="1.0"?>
<!-- GENERATED by tools/make_road_world.py from {os.path.basename(a.mission)}. Do not edit by hand.
     Gazebo origin = robot spawn = lat {origin[0]:.7f}, lon {origin[1]:.7f}; +x = north, +y = west. -->
<sdf version="1.10">
  <world name="{WORLD_NAME}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name="rgl::RGLServerPluginManager" filename="RGLServerPluginManager">
      <do_ignore_entities_in_lidar_link>true</do_ignore_entities_in_lidar_link>
    </plugin>
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin name="gz::sim::systems::Contact" filename="gz-sim-contact-system"/>
    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.7 0.8 0.9 1</background>
      <shadows>true</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 50 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <pose>{cx:.1f} {cy:.1f} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{size:.0f} {size:.0f}</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{size:.0f} {size:.0f}</size></plane></geometry>
          <material><ambient>0.35 0.5 0.25 1</ambient><diffuse>0.35 0.5 0.25 1</diffuse></material>
        </visual>
      </link>
    </model>
{''.join(models)}  </world>
</sdf>
"""
    os.makedirs(os.path.dirname(os.path.abspath(a.world)), exist_ok=True)
    with open(a.world, 'w') as f:
        f.write(world)

    os.makedirs(os.path.dirname(os.path.abspath(a.origin)), exist_ok=True)
    with open(a.origin, 'w') as f:
        f.write(f'# GENERATED by tools/make_road_world.py from {os.path.basename(a.mission)}.\n'
                f'# GNSS origin of the Gazebo world {WORLD_NAME} (= robot spawn point).\n'
                'jo_sim_robot:\n  ros__parameters:\n'
                f'    origin_lat: {origin[0]:.8f}\n    origin_lon: {origin[1]:.8f}\n'
                f'    x_bearing_deg: 0.0\n    world_name: "{WORLD_NAME}"\n')
    print(f'world: {a.world} ({len(models)} models)\norigin: {origin[0]:.7f}, {origin[1]:.7f}')
    for name, p in zip(m['mission'], cxy):
        print(f'  {name:8s} x={p[0]:7.1f} y={p[1]:7.1f}')


if __name__ == '__main__':
    main()
