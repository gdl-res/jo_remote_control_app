# jo_operator as a standalone Docker container

This runs the operator web app in its **own container**, next to the robot's `jo-zotac` container. Nothing in jo-zotac
has to change. Both containers use the host network and CycloneDDS, so they see the same ROS 2 graph.

```
 Zotac host
 ├── jo-zotac     (drivers, localization_gps, Nav2)   ─┐ DDS, host network,
 └── jo-operator  (this image: FastAPI + rclpy, :8080) ─┘ same ROS_DOMAIN_ID
```

The image is `ros:jazzy-ros-base` plus `nav2_msgs`, `robot_localization`, `geographic_msgs`, CycloneDDS, FastAPI/uvicorn,
and `bunker_msgs` (built from `agilexrobotics/bunker_ros2`, branch `jazzy`, as in jo-zotac).

## Run on the robot

```bash
cd /path/to/jo_remote_control_app
# Start the stack in jo-zotac WITHOUT the operator, e.g. full_gps_navigation without RViz, plus bunker:=true
JO_ZOTAC_DIR=~/jo-zotac docker compose -f docker/compose.yaml up -d --build
docker compose -f docker/compose.yaml logs -f        # expect "jo_operator ready, missions in /missions"
```

Then open `http://<robot-ip>:8080`.

| Variable | Default | Meaning |
|---|---|---|
| `JO_ZOTAC_DIR` | `../../jo-zotac` | jo-zotac checkout; `jo_navigation/missions` is mounted read-only as `/missions` |
| `ROS_DOMAIN_ID` | `0` | **must match the jo-zotac container** |
| `CYCLONEDDS_URI` | empty | set it to the same value as jo-zotac if that container uses a custom CycloneDDS config |

`jo_operator/config/operator.yaml` is mounted into the container: after editing it, run `docker compose -f docker/compose.yaml restart`.
After changing the Python code or the UI, rebuild with `up -d --build`.
The container has `restart: unless-stopped`, so it starts again after a reboot.

## Check the connection

```bash
docker exec -it jo-operator bash -ic 'ros2 node list; ros2 topic hz /odometry/global'
```

If the jo-zotac topics are not listed, the usual cause is a different `ROS_DOMAIN_ID` or CycloneDDS config between the two containers.

## Later: moving it inside jo-zotac

Option A: keep this as a separate image and add the service to jo-zotac's `compose.yaml` (copy this folder and `jo_operator/`
into the jo-zotac repo, then fix the `build.context` and volume paths).
Option B: build it inside the jo-zotac image instead, with `integration/jo-zotac.patch` (see the main README).
