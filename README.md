# JO Operator: web app for the tail-of-worksite robot (MVP)

This is a simple app for **untrained operators** to run the Bunker Pro "JO" robot as the tail signalling
vehicle of a mobile road-mowing worksite, as described in the 4ISAM mission proposal (not included in this repository).
The operator uses a phone or tablet browser and gets a few large buttons: **checks → authorize → ADVANCE 5/10/20 m → end**,
with a **STOP** button that is always visible.

```
 Tablet / phone (browser, PWA)                       Robot: Zotac, Docker "jo-zotac", ROS 2 Jazzy
 ┌─────────────────────────┐   Wi-Fi via the 4G   ┌──────────────────────────────────────────────┐
 │ index.html + app.js     │   router on robot    │ jo_operator (one Python process)             │
 │  big buttons, map, STOP │ ── HTTP /api/command ─▶  FastAPI ──▶ Controller (state machine,      │
 │  heartbeat every 0.5 s  │ ◀──── WS /ws 5 Hz ───┤             watchdog, anomaly checks)        │
 └─────────────────────────┘                      │                 │ rclpy                       │
                                                  │   /fromLL  navigate_to_pose  navigate_through_poses
                                                  │   /speed_limit  /cmd_vel(0 on STOP)           │
                                                  │   ◀ /odometry/global /gnss /bunker_status     │
                                                  │ jo_navigation: robot_localization + Nav2 (GPS)│
                                                  └──────────────────────────────────────────────┘
```

## Architecture video (2 min)

[![Architecture video: click to play](docs/video/poster.jpg)](docs/video/jo_operator_architecture.mp4)

A 2-minute tour of the mission, the app, the deployment, the ROS interfaces, one advance along the corridor, the state machine
and the safety stops. Click the image to play it (`docs/video/jo_operator_architecture.mp4`). It is generated from code by
`docs/video/make_video.py` (frames) and `docs/video/make_audio.py` (soundtrack); the full write-up is in
[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Screenshots (phone, 412 px wide, simulator)

| Choose mission | Pre-checks | Entering the worksite |
|---|---|---|
| ![](docs/screenshots/1_scegli_missione.png) | ![](docs/screenshots/2_controlli.png) | ![](docs/screenshots/3_ingresso.png) |
| **In position (Advance)** | **Advancing** | **Safety stop** |
| ![](docs/screenshots/5_in_posizione.png) | ![](docs/screenshots/4_avanzamento.png) | ![](docs/screenshots/6_fermo_sicurezza.png) |

## Why this architecture

* **Web app instead of a native Android app.** It was the faster option to build: one HTML/JS page, no build step, and no APK to
  sign and distribute. It runs on any tablet, phone or laptop. Updating it means restarting the container.
  "Add to Home screen" makes it open full-screen like an app.
* **All logic and safety run on the robot; the browser only displays and sends commands.** The mission state machine, the comms-loss
  watchdog and the anomaly checks run in `jo_operator` on the Zotac. If the tablet dies, sleeps or loses Wi-Fi,
  **the robot stops on its own** (fail-safe). The browser only sends high-level commands (`advance`, `stop`, …). It never
  sends raw ROS topics, so an operator cannot publish arbitrary messages (as they could through rosbridge).
* **The existing stack is reused as it is.** Missions use the same YAML format as `jo_navigation/missions`. Lat/lon is converted
  with robot_localization's `/fromLL`, as `send_gps_waypoints.py` does. Motion uses the standard Nav2 actions.
* **Following the crew is manual (Advance button), as decided.** The robot holds its position until the operator presses
  *AVANZA N m*. It then moves **along the corridor polyline** (not a straight line) to `s + N` metres and stops again.
  This works without any perception and is predictable for the crew.
* **No Nav2 recovery behaviours.** Each goal is sent with its own behaviour tree
  (`jo_operator/behavior_trees/*.xml`) that only plans and follows the path. The default Nav2 trees *Spin* and *BackUp* when
  something fails, and on a road that means moving toward traffic. With these trees any failure → **SAFE_STOP** → a human decides.

## Repository layout

```
jo_operator/                 ROS 2 ament_python package (copy it into the jo-zotac repo root)
  jo_operator/controller.py  state machine and safety checks (pure Python, unit-tested)
  jo_operator/mission.py     mission YAML and corridor geometry (projection, slicing)
  jo_operator/ros_backend.py rclpy node: Nav2 actions, /fromLL, topics
  jo_operator/sim_backend.py simulated robot (try the app or train operators without the robot)
  jo_operator/server.py      FastAPI: REST commands, WebSocket status, static UI
  jo_operator/static/        UI (Italian): index.html, app.js, style.css, manifest
  behavior_trees/            no-recovery BTs for NavigateToPose and NavigateThroughPoses
  config/operator.yaml       all parameters (topics, speeds, timeouts, battery threshold)
  missions/demo_strada.yaml  synthetic demo mission (for the simulator)
  test/                      pytest tests
integration/
  jo-zotac.patch             compose mount, Dockerfile deps, entrypoint build, operator:=true launch arg,
                             mission_mode script and alias, systemd auto-start unit
  jo_navigation-speed-cap.patch  OPTIONAL: velocity_smoother hard cap 2.0 → 0.8 m/s in the GPS config
```

## Install on the robot

```bash
cd ~/jo-zotac                                    # the robot's checkout
cp -r /path/to/jo_remote_control_app/jo_operator .
git apply /path/to/jo_remote_control_app/integration/jo-zotac.patch
(cd jo_navigation && git apply /path/to/jo_remote_control_app/integration/jo_navigation-speed-cap.patch)  # optional
docker compose build                             # only adds a small apt layer at the end
docker compose up -d
docker compose exec jo-zotac bash -ic mission_mode   # or: install the service below
```

Then open **`http://<robot-ip>:8080`** on the tablet. Give the Zotac a fixed DHCP lease on the 4G router, stick a QR code with
that URL on the robot, and on the tablet choose *Add to Home screen*.

Auto-start at boot (optional): `sudo bash host/install_mission_service.sh` → `journalctl -u jo-mission -f`.

Put real mission files in `jo_navigation/missions/` (record them with the Emlid and `csv_to_mission.py`). The format is unchanged, with
two optional keys:

```yaml
description: "SP24 km 3+200 → 3+900"
points: {...}
mission: [a, b, c, d]   # work corridor, in driving order
exit: [d_side, parking] # OPTIONAL: path from the end of work to the parking area. Without it, "End mission"
                        # just finishes and the robot is driven out with the RC.
```

## Try it without the robot (simulator)

```bash
python3 -m venv .venv && .venv/bin/pip install fastapi 'uvicorn[standard]' pyyaml pytest httpx
cd jo_operator
../.venv/bin/python -m jo_operator.main --sim --missions missions --port 8080   # open http://localhost:8080
../.venv/bin/python -m pytest -q test                                           # 22 tests
```

The simulator has a "Simulatore: guasti" panel for injecting GPS loss, low battery, an obstacle, or a dead base.
You can also use it to **train operators** before going out on the road.

To run the **real ROS stack** (jo_navigation localization + Nav2 + the ROS backend) against a Gazebo robot, use
`sim/` (jo_sim adapted to the robot's topics); see [sim/README.md](sim/README.md).

## Quick guide for operators (Italian, the language of the UI)

1. **Prendi controllo** (only one device controls the robot; the others are view-only. **Anyone can press STOP.**)
2. Choose the mission → **Controlli pre-partenza**: the automatic checks (GPS, base, battery, navigation, link) turn green on
   their own. Tap the manual ones after checking them on the robot (lights, sign, emergency button, brakes and RC, area clear) → **ARMA**.
3. **AUTORIZZA INGRESSO**: the robot goes to the start of the route at 0.3 m/s and stops there.
4. When the crew has moved away: **AVANZA 5 / 10 / 20 m**. The robot moves along the route at no more than 0.5 m/s, then stops.
5. **STOP** (red, always visible) → the robot stops. **RIPRENDI** once the situation is safe.
6. **Termina missione** at the end of the work.

## Safety behaviour (summary)

| Event | Reaction |
|---|---|
| STOP button (any device) | cancel the Nav2 goal + 1 s of zero `/cmd_vel` → SAFE_STOP |
| No heartbeat from the controlling tablet for > 2 s, or its WebSocket closes, **while moving** | SAFE_STOP |
| Odometry > 1 s old, GNSS > 2 s old, or fix below `min_gnss_status` | SAFE_STOP (moving or holding) |
| Bunker status missing or battery < `battery_low_v` | SAFE_STOP |
| More than 1.5 m from the corridor | SAFE_STOP |
| Nav2 goal aborted or rejected (e.g. blocked by an obstacle) | SAFE_STOP |
| Robot more than 3 m past the advance target | SAFE_STOP |
| Speed | `/speed_limit` 0.3 m/s (entering/leaving) or 0.5 m/s (work), plus the optional smoother cap of 0.8 m/s |

SAFE_STOP can only be left with **RIPRENDI** once no anomaly is active, or with *Interrompi missione*
(after which the robot is driven manually). **The software STOP is not an emergency stop**: the Bunker's physical E-STOP and the RC
stay the primary safety devices. The app reminds operators of this.

## Before the first field test: check these on the robot

* [ ] `battery_low_v` (default 46.0 V): set it from the real Bunker Pro pack voltage (`ros2 topic echo /bunker_status`).
* [ ] `/gnss` `status.status` with RTK fixed: if the Xsens reports RTK as `2`, set `min_gnss_status: 2`.
* [ ] The custom BTs load (watch the `bt_navigator` log on the first Advance). The ids `GridBased`/`FollowPath` match the
      `nav2_local_gps_voxel.yaml` config. If they fail to load, set `through_poses_bt: ""` and `to_pose_bt: ""` to use the defaults
      (which bring back the recoveries).
* [ ] `/speed_limit` is applied (watch `/cmd_vel` while advancing).
* [ ] The Bunker driver sometimes needs restarts at start-up (README of jo-zotac): check `/bunker_status` before arming.
* [ ] Turn off the tablet's Wi-Fi during an Advance → the robot must stop within about 2 s.
* [ ] Field test progression as in the mission proposal: closed area → controlled vehicles → closed road → open road.

## Known limitations (MVP)

* No traffic-from-behind detection and no person detection (Nav2 obstacle stop via the lidar costmap only). The
  engineers on site cover these.
* Lights and the sign are not monitored (they are a manual pre-check item).
* The map uses OSM tiles over the 4G router. Without internet, the progress bar still shows position along the route.
* Plain HTTP on the local network: the screen wake-lock needs HTTPS, so set the tablet's screen timeout to "never" during missions.
* There is no login: anyone on the robot's Wi-Fi can open the page. Use a WPA2 password on the router.
