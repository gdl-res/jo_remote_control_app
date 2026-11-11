# jo_sim image (built by setup.sh from mlisi1/jo_sim) + what the operator stack needs.
# Only late layers are added, so the jo_sim layers (RGL, GLIM, CUDA) stay cached.
FROM jo-sim

USER ros
SHELL ["/bin/bash", "-c"]

# jo_operator (FastAPI web app) + JPEG compression in jo_sim_robot
RUN sudo apt-get update \
 && sudo apt-get install -y --no-install-recommends \
      python3-fastapi python3-uvicorn python3-websockets python3-opencv python3-numpy \
      ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-geographic-msgs ros-jazzy-std-srvs \
 && sudo rm -rf /var/lib/apt/lists/*

# bunker_msgs (same repo/branch as jo-zotac). bunker_base needs ugv_sdk + CAN, so only the messages are built.
RUN cd /home/ros/src \
 && git clone --depth 1 -b jazzy https://github.com/agilexrobotics/bunker_ros2.git \
 && touch bunker_ros2/bunker_base/COLCON_IGNORE \
 && source /opt/ros/jazzy/setup.bash \
 && cd /home/ros && colcon build --packages-select bunker_msgs

COPY docker/entrypoint.sh /entrypoint_sim.sh
RUN sudo chmod +x /entrypoint_sim.sh \
 && echo "alias jo_sim_operator='ros2 launch jo_sim_bridge jo_sim_operator.launch.py'" >> ~/.bashrc

ENTRYPOINT ["/entrypoint_sim.sh"]
