#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
cd /home/ros
colcon build --symlink-install \
  --packages-select jo_description jo_sim jo_navigation jo_operator jo_sim_bridge
source install/setup.bash
exec "$@"
