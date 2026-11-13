# Standalone jo_operator container: talks to the jo-zotac container over DDS (same host, host network).
# Build from the repository root:  docker compose -f docker/compose.yaml build
FROM ros:jazzy-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# ROS interfaces used by ros_backend.py, CycloneDDS (same RMW as jo-zotac) and the web server
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-rmw-cyclonedds-cpp \
      ros-jazzy-nav2-msgs \
      ros-jazzy-robot-localization \
      ros-jazzy-geographic-msgs \
      python3-fastapi python3-uvicorn python3-websockets python3-yaml \
      git \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
# bunker_msgs (same repo and branch as jo-zotac). bunker_base needs ugv_sdk + CAN, so only the messages are built.
RUN mkdir -p src \
 && git clone --depth 1 -b jazzy https://github.com/agilexrobotics/bunker_ros2.git src/bunker_ros2 \
 && touch src/bunker_ros2/bunker_base/COLCON_IGNORE \
 && source /opt/ros/jazzy/setup.bash \
 && colcon build --packages-select bunker_msgs \
 && rm -rf build log

# The app itself (copied, so the image is self-contained)
COPY jo_operator src/jo_operator
RUN source /opt/ros/jazzy/setup.bash \
 && colcon build --packages-select jo_operator \
 && rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
EXPOSE 8080
ENTRYPOINT ["/entrypoint.sh"]
CMD ["ros2", "run", "jo_operator", "operator_server", "--ros-args", \
     "--params-file", "/config/operator.yaml", "-p", "mission_dir:=/missions"]
