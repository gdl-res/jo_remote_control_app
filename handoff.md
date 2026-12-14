# Handoff: JO Operator App (MVP)

*Date: 2026-11-08, updated 2026-12-14. Status: integrated into jo-zotac `dev` as the experiment `jo_operator` (§5); the ROS
backend ran under ROS 2 Jazzy against fake inputs (dry run). **Not yet run with the real stack or on the robot.***

## 1. Goal

An app that lets **untrained operators** run the AgileX Bunker Pro "JO" robot as the **tail signalling vehicle** of a mobile
road-mowing worksite. The robot carries the warning signs, follows a pre-loaded GPS corridor behind the crew and stops safely
on any anomaly. The source is the 4ISAM mission proposal PDF (`mission_proposal_4isam_20260714v1 (1).pdf`), kept in the local
folder only: it is git-ignored and is not in the GitHub repository. Engineers are on site during
operations, so the target is an MVP that works, not a finished product.

Robot software (upstream, not modified on GitHub):
- https://github.com/mlisi1/jo-zotac: Docker, bring-up, ROS 2 **Jazzy**, CycloneDDS, host networking
- https://github.com/mlisi1/jo_navigation: robot_localization (navsat, `/fromLL`) + Nav2 GPS config + mission YAMLs

## 2. Decisions taken (with the user)

| Topic | Decision | Reason |
|---|---|---|
| Platform | **Web app (PWA) served by the robot**, not native Android | Fastest to build, no APK distribution, works on any device, update = restart the container |
| Where the logic runs | **On the robot** (FastAPI + rclpy in one Python process); the browser only displays and sends commands | Fail-safe: a dead or asleep tablet stops the robot. Operators cannot publish raw ROS topics (unlike rosbridge). |
| Crew following | **Manual "AVANZA 5/10/20 m"** buttons; the robot moves along the corridor polyline, then holds | No perception needed; predictable for the crew |
| Lights / sign | **Switched manually**; they are a manual pre-check item only | Hardware is independent |
| Network | **4G/5G router on the robot** (Wi-Fi for tablets + internet for NTRIP and map tiles) | — |
| Nav2 recoveries | **Disabled**: custom BTs sent with every goal | Default recoveries (Spin/BackUp) would move the robot toward traffic |
| UI language | Italian | Operators |

## 3. What was built

```
jo_remote_control_app/
├── README.md                      architecture, install, operator quick guide, safety table, limitations
├── handoff.md                     this file
├── .gitignore                     Python/pytest caches, ROS build dirs, *.pdf
├── docs/
│   ├── ARCHITECTURE.md            full architecture write-up (diagrams from docs/architecture/)
│   ├── architecture/              make_diagrams.py → SVG diagrams, png/ exports, architecture.html
│   ├── screenshots/*.png          6 phone screenshots (412 px wide) of the main flow
│   └── video/                     2-min architecture video (mp4 + poster.jpg) and the scripts that generate it (§10)
├── sim/                           Gazebo simulation with the real robot interfaces (§9)
└── jo_operator/                   ROS 2 ament_python package
    ├── jo_operator/
    │   ├── controller.py          state machine + safety checks (pure Python, no ROS)
    │   ├── mission.py             mission YAML loading, corridor geometry (project/slice/pose_at)
    │   ├── ros_backend.py         rclpy node: Nav2 actions, /fromLL, subscriptions, /speed_limit, zero /cmd_vel
    │   ├── sim_backend.py         simulated robot plus fault injection (GPS loss, battery, obstacle, base)
    │   ├── server.py              FastAPI: POST /api/command, GET /api/missions, GET /api/camera.jpg, WS /ws
    │   ├── main.py                entry point: ROS mode (default) or --sim
    │   └── static/                index.html, app.js, style.css, manifest.json, icon.svg (Leaflet from unpkg CDN)
    ├── behavior_trees/            through_poses_no_recovery.xml, to_pose_no_recovery.xml
    ├── config/operator.yaml       all parameters (topics, speeds, timeouts, battery threshold, BT selection)
    ├── launch/jo_operator.launch.py  respawn=true
    ├── missions/demo_strada.yaml  SYNTHETIC demo corridor near Pisa (simulator only, not a real survey)
    └── test/                      pytest: test_mission.py, test_controller.py (27 tests, incl. test_logging.py)
```

### State machine (`controller.py`)
`IDLE → PRECHECK → READY → GOING_TO_START → HOLD ⇄ ADVANCING → GOING_TO_EXIT → DONE`, and from any motion state or HOLD
**→ SAFE_STOP**. SAFE_STOP is left with **Resume** (only once no anomaly is active; goes to HOLD, or to READY if not yet on site)
or with **Abort** (→ DONE, robot driven manually).

- Only one device has control ("Prendi controllo"; force takeover asks for confirmation and stops the robot if it is moving).
  **Any connected device can press STOP.**
- If the robot is already on the corridor (≤ 1 m) when authorized, it skips the approach and goes straight to HOLD.
- Mission YAML: same format as `jo_navigation/missions`, plus the optional `exit:` (path to parking) and `description:` keys.

### Safety reactions
| Trigger | When | Reaction |
|---|---|---|
| STOP button | always | cancel goal + 1 s of zero `/cmd_vel` → SAFE_STOP |
| No heartbeat from the controlling tablet for > 2 s, or its WebSocket closes | while moving | SAFE_STOP |
| Odometry > 1 s old, GNSS > 2 s old, fix status < `min_gnss_status` | moving or HOLD | SAFE_STOP |
| `/bunker_status` > 2 s old, battery < `battery_low_v` | moving or HOLD | SAFE_STOP |
| Cross-track > 1.5 m | HOLD/ADVANCING | SAFE_STOP |
| Nav2 goal aborted or rejected; robot > 3 m past the target | moving | SAFE_STOP |
| Speed | — | `/speed_limit` 0.3 m/s approach/exit, 0.5 m/s work |

### ROS interfaces used (verified by reading the repos, **not by running them**)
- In: `/odometry/global` (map-frame EKF), `/gnss` (NavSatFix), `/bunker_status` (`bunker_msgs/BunkerStatus.battery_voltage`,
  confirmed in bunker_ros2 jazzy), `/back_camera/camera/color/image_raw/compressed`
- Out: `navigate_to_pose`, `navigate_through_poses` (Jazzy `PoseStamped[]`; the code also handles Kilted `nav_msgs/Goals`),
  `/speed_limit` (`nav2_msgs/SpeedLimit`, absolute m/s), `/cmd_vel` (zero only)
- Service: `/fromLL` (robot_localization), used at mission load, so it needs a GPS datum (localization_gps running)
- BT plugin ids assumed: planner `GridBased`, controller `FollowPath` (both match `nav2_local_gps_voxel.yaml`)

## 4. Verification done

| Check | Result |
|---|---|
| Unit tests (`pytest`, 22) | ✅ pass: geometry, every transition, every anomaly, takeover, stale nav results |
| End-to-end over HTTP+WS against the simulator | ✅ no-control rejected → take control → load → checks → arm → authorize → HOLD → advance 5 m → injected obstacle → SAFE_STOP → resume → STOP → resume |
| Watchdog: closing the WebSocket mid-advance | ✅ SAFE_STOP within 0.6 s |
| UI in headless Chromium (Playwright) | ✅ no console errors; 6 screenshots; narrow-phone layout fixed (Advance labels, status chips) |
| Python compile of ros_backend / launch files, XML parse of the BTs | ✅ |
| **Running under ROS 2 / on the robot** | ❌ **not done**: ROS is not installed on the development machine |
| ROS backend under ROS 2 Jazzy (2026-12-14), adapter launch, fake inputs, domain 57 | ✅ publishers = manifest topics; mission refused before `/odometry/gps`, loaded after (via a fake `/fromLL`); arm refused in dry run; camera JPEG 640×360; camera unsubscribed when idle; clean SIGINT exit |

## 5. Integration (jo-zotac experiment, 2026-12-14)

jo-zotac `dev` takes new nodes only as experiments (its `AGENTS.md`, handbook `docs/stack/experiments.md`). The old
`integration/jo-zotac.patch` (against `f20f125`: compose mount, Dockerfile layer, `operator:=true`, `mission_mode`, systemd unit)
and `jo_navigation-speed-cap.patch` were removed: the first is replaced by the experiment, the second is upstream now (GPS
Nav2 capped at 1.0 m/s, and the app's `/speed_limit` 0.3/0.5 m/s is honoured by the graceful controller).

In jo-zotac, `experiments/jo_operator/`:
- `experiment.yaml`: source = this repository at a pinned commit (private: cloned by hand on the robot), package
  `jo_operator`, topics `/jo_operator/{status,cmd_vel,speed_limit}`, apt `python3-fastapi python3-uvicorn python3-websockets`,
  DendROS `OPR` `#00B8D9`. `jo_exp check` OK.
- `launch/jo.launch.py` (the adapter): Jo's topics; **dry run by default** (actions, `/cmd_vel`, `/speed_limit` under
  `/jo_operator/`, `drive_enabled: false` → the app refuses to arm); `jo_operator_drive:=true` wires them to the core Nav2.
  Overrides only with the `jo_operator_` prefix (host, port, params, camera_topic).

Changes to the app for the current stack:
- **Heading alignment**: navsat now waits for a datum from `heading_align` (`wait_for_datum: true`). Missions are refused
  until `/odometry/gps` is live (published only after the datum); a new alignment (`/heading_alignment/ready` True) makes a
  loaded mission stale → anomaly "ricaricare la missione". New check "Direzione della mappa allineata".
- **Camera**: the colour is no longer published compressed by default and the driver must not encode for us (rule 12): the
  app subscribes to the raw `/back_camera/camera/color/image_raw` best effort, only while a browser shows the camera, and
  encodes JPEG itself (2 Hz, 640 px).
- `/jo_operator/status` (std_msgs/String JSON) for the bags; PROVA badge in the UI in dry run.
- **Log** `jo_operator.log` (`logs.py`): JSON lines, rotated; controller events/commands, SAFE_STOP with pose, Nav2
  failures, server exceptions (HTTP middleware, ROS callbacks — the executor is restarted and a moving robot is stopped —
  threads, uvicorn) and browser errors via `POST /api/client_log` (window errors, unhandled rejections, failed requests,
  lost/restored WebSocket; queued in localStorage while offline; 30/min per client). WARNING+ also to `/rosout`.
- **Respawn safety**: the active Nav2 goal id is kept in `/tmp/jo_operator_active_goal.json`; at (re)start the app
  cancels it (CancelGoal on the action's cancel service) and sends zero velocity. A respawned app starts IDLE, nobody in
  control, nothing re-sent. If the app dies and does NOT come back, the goal runs to the end of its slice (≤ 30 m).
- **Automatic GPS profile** (2026-12-14): `/nmea` GGA quality 4 (RTK fixed) → the base tolerances/speeds; anything
  else → `gps_degraded_*` (corridor ±3.0 m, on-corridor 2.0 m, 0.4/0.3 m/s); back to RTK after `rtk_hold` 5 s, only
  if within the RTK corridor. Replaces the hand-edited field params file.
- **Shutdown**: uvicorn owns SIGINT/SIGTERM (rclpy's handler off); the robot stop (cancel goal, zero velocity) runs in
  the web server's shutdown hook for both signals. Before, Ctrl-C took 3.5 s and ended in a core dump, and SIGTERM
  skipped the stop.
- **Field notes**: drive mode approved by Michele (2026-12-14); never run it together with another driving experiment
  (`operator_follow`: two motion owners; its Nav2 also listens to the absolute `/speed_limit` until it is made relative);
  drive tests with `record_all` or `record_compressed` (`/speed_limit` is not in `record_sensors`);
  the manifest's apt packages need a `docker compose build` on the robot (mobile data).
- `sim/COLCON_IGNORE` so the experiment build skips jo_sim_bridge (the sim container mounts it directly; jo_sim does not
  support `experiment:=` yet).

The `docker-operator` branch (standalone `jo-operator` container) was evaluated and not merged: see §11.

## 6. Next steps (estimate ≈ 1.5–2 working weeks to a closed-road test)

1. **First run on the robot** (1–2 d): README "Install on the robot", first in dry run, then (maintainer's decision)
   `jo_operator_drive:=true`. Still unverified: BT loading in bt_navigator, `bunker_msgs` fields of the mlisi1 fork,
   `/fromLL` behaviour, the apt packages' versions (fastapi/uvicorn from Ubuntu noble).
2. **Bench test** (1 d): STOP, Wi-Fi loss → stop within about 2 s, `/speed_limit` actually applied, `/bunker_status` received.
3. **Tuning in a closed area** (1–2 d), all in `config/operator.yaml`:
   - `battery_low_v` (placeholder **46.0 V**: measure the real pack)
   - `min_gnss_status` (set 2 if the Xsens reports RTK as GBAS)
   - `max_cross_track` against real GPS noise, speeds, and how smoothly short advances run
4. **Network** (0.5 d): router, fixed DHCP lease, QR code with the URL, tablet screen timeout set to "never".
5. **Real routes** (0.5 d per site): survey with the Emlid → `csv_to_mission.py` → add `exit:` if wanted.
6. **Operator trial** (0.5 d) with someone who has not seen the app.
7. **Validation levels 1–3** from the proposal (3–5 d, depends on logistics). Level 4 (open road) needs authorization.

Risks that could add 3–5 days:
- reliability of the existing GPS localization and Nav2 stack (frequent safety stops)
- the Bunker driver needing restarts at start-up
- `use_sim_time: True` in the Nav2 YAMLs
- choppy motion on short advances. Fallback: send the slice directly to the controller's `follow_path` action (about 1 d).

## 7. Known limitations (accepted for the MVP)
- No traffic-from-behind or person detection (Nav2 lidar costmap only); the engineers on site cover this.
- Lights and the sign are not monitored. The software STOP is **not** an emergency stop; the physical E-STOP and the RC remain primary.
- No authentication: protect the router Wi-Fi with WPA2. Plain HTTP, so the screen wake-lock is unavailable.
- The map needs internet (OSM tiles + Leaflet CDN). The progress bar works offline. To make the app fully offline, vendor
  `leaflet.js`/`leaflet.css` into `static/`.

## 8. How to run locally (simulator)

```bash
python3 -m venv .venv && .venv/bin/pip install fastapi 'uvicorn[standard]' pyyaml pytest httpx
cd jo_operator
../.venv/bin/python -m jo_operator.main --sim --missions missions --port 8080   # http://localhost:8080
../.venv/bin/python -m pytest -q test
```
The simulator UI has a "Simulatore: guasti" panel for fault injection, which is also useful for training operators.

## 9. Gazebo simulation with the real robot interfaces (added 2026-11-11)

`sim/` makes mlisi1/jo_sim expose the same ROS interfaces as the robot (`/gnss`, `/bunker_status`, RealSense topic
names, `/glim_ros/odom`) so the robot's `localization_gps` + `navigation_gps` (jo_navigation @ `7781883`, the commit
jo-zotac pins) and `jo_operator` run unchanged. See `sim/README.md`. Status: written, syntax-checked, geodesy unit-tested
(7 tests); **not launched yet** (Docker needs the `docker` group + nvidia-container-toolkit on this machine).
Open question found while doing it: navsat_transform appears to assume the robot starts facing north (see sim/README.md,
"Heading convention").

## 10. Architecture video (added 2026-11-11)

`docs/video/jo_operator_architecture.mp4`: 2 minutes, 1920×1080, 30 fps, ~14 MB, linked from the README through
`docs/video/poster.jpg`. Scenes: mission, app, deployment, inside jo_operator, ROS interfaces, one advance, state machine
and safety, simulation and tests, outro. Everything is generated from code, so it can be edited and re-rendered:

```bash
/usr/bin/python3 docs/video/make_video.py               # frames (pycairo, Fira Sans/Mono, ffmpeg) → *_silent.mp4, ~1 min
python3 docs/video/make_audio.py                        # synthesized soundtrack (numpy) → soundtrack.wav
cd docs/video && ffmpeg -i jo_operator_architecture_silent.mp4 -i soundtrack.wav -c:v copy -c:a aac -b:a 192k \
  -movflags +faststart -shortest jo_operator_architecture.mp4
/usr/bin/python3 docs/video/make_video.py --still 42 out.png   # one frame, for checking a layout
```

`make_video.py` needs the system Python because pycairo is installed there; scene text and timings are in its `s_*`
functions and the `SCENES` list. The phone mockups use the crops in `docs/video/assets/`. The soundtrack was never
listened to by the author of the script: check it before showing the video.

## 11. Repository and session leftovers
- The folder is now a git repository, pushed to the **private** GitHub repo `gdl-res/jo_remote_control_app` (branch
  `main`). The PDF was removed from its history; it stays only in the local folder.
- The README still mentions the proposal without the file name; `docs/ARCHITECTURE.md` and
  `docs/architecture/architecture.html` still name the PDF file.
- The simulator servers used during development (ports 18080 and 18081) have been stopped. No processes are left running.
- The scratchpad (venv, Playwright Chromium, repo clones, e2e scripts) is temporary and is not needed to continue.
- Nothing was committed or pushed to the upstream GitHub repos (jo-zotac, jo_navigation).

## 11. The `docker-operator` branch (Francesco Iotti, 2026-11-13) — evaluated 2026-12-14, not merged

A standalone `ros:jazzy-ros-base` container next to jo-zotac (host network, CycloneDDS), app copied into the image,
missions mounted from the jo-zotac checkout. What made sense: keeping jo-zotac's core untouched, mounting
`jo_navigation/missions`, `restart: unless-stopped`, mounting `operator.yaml`. Why it was not merged:
- jo-zotac now has a sanctioned way in (experiments: manifest, recording, DendROS, build checks, dry-run rules);
  sidecar containers are reserved there for experiments whose dependencies conflict with the image, which is not the case.
- `CYCLONEDDS_URI` empty by default: jo-zotac runs with `docker/utils/cyclonedds.xml` (MaxAutoParticipantIndex 120, raised
  after a field session ran out of participants); a different config risks discovery problems.
- **It cannot work**: Nav2 goals carry the path of the app's behaviour-tree XML, and `bt_navigator` (in jo-zotac) reads
  it from its own filesystem; a path inside another container doesn't exist there, so every goal would be rejected.
- `bunker_msgs` built from `agilexrobotics/bunker_ros2` jazzy, while the robot uses the `mlisi1/bunker_ros2` fork (dev).
- It drives the robot by default and nothing records its state or shows its logs in DendROS.
- Its "Option B" (`integration/jo-zotac.patch`) no longer applies to jo-zotac `dev`.
