# Handoff: JO Operator App (MVP)

*Date: 2026-11-08, updated 2026-11-11. Status: code complete and tested against a simulated robot. **Not yet run on the real robot or under ROS.***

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
├── integration/
│   ├── jo-zotac.patch             changes to the jo-zotac repo (see §5)
│   └── jo_navigation-speed-cap.patch  OPTIONAL: velocity_smoother max 2.0 → 0.8 m/s (GPS config)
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
    └── test/                      pytest: test_mission.py, test_controller.py (22 tests)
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
| `jo_bringup.launch.py` patch | compiles only; never launched |

## 5. Integration (jo-zotac.patch)

Generated against jo-zotac `f20f125`. It includes:
- `compose.yaml`: mounts `./jo_operator` → `/home/ros/src/jo_operator`
- `docker/Dockerfile`: a late layer `apt install python3-fastapi python3-uvicorn python3-websockets`, so the rtabmap/GLIM cache is kept
- `docker/entrypoint.sh`: builds `jo_operator` and touches `/tmp/jo_build_done` when the build finishes
- `jo_bringup/launch/jo_bringup.launch.py`: `operator:=true` argument (jo_operator is resolved lazily with FindPackageShare)
- `docker/utils/mission_mode.sh` + `mission_mode` alias: waits for the build, then launches cameras + GNSS + localization_gps +
  navigation_gps + bunker + operator (no RViz)
- `host/jo-mission.service` + `host/install_mission_service.sh`: optional systemd auto-start at boot

Install steps are in README.md, "Install on the robot". The app is at `http://<robot-ip>:8080`.

## 6. Next steps (estimate ≈ 1.5–2 working weeks to a closed-road test)

1. **First run on the robot** (1–2 d): apply the patch, `docker compose build`, `mission_mode`. Expect small bugs in
   `ros_backend.py`: message fields, BT loading in bt_navigator, `/fromLL` timing, QoS.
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
