"""Full mission stack in simulation: the same nodes that mission_mode starts on the robot.

  robot (jo-zotac mission_mode)            simulation (this file)
  ---------------------------------------  ----------------------------------------------------
  velodyne, xsens, realsense drivers        Gazebo + robot_topics_bridge.yaml (same topic names)
  ntrip / Xsens GNSS  -> /gnss              jo_sim_robot (ground truth -> NavSatFix)
  bunker_base         -> /bunker_status     jo_sim_robot (simulated battery)
  GLIM                -> /glim_ros/odom     GLIM with jo_sim's sim config (odom_source:=glim)
                                            or jo_sim_robot ground truth (odom_source:=truth, default)
  jo_navigation localization_gps.launch.py  the same file, use_sim_time:=true, visodom:=false
  jo_navigation navigation_gps.launch.py    the same file, use_sim_time:=true
  jo_operator                               the same node, operator.yaml + config/operator_sim.yaml

Usage: ros2 launch jo_sim_bridge jo_sim_operator.launch.py [odom_source:=truth|glim] [rviz:=true]
Then open http://localhost:8080
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def sim_localization_params() -> str:
    """jo_navigation's localization_gps.yaml with use_sim_time added to every node.

    localization_gps.launch.py does not pass use_sim_time to navsat_transform_node, so it has to come
    from the parameter file. The robot file is read at launch time, so it never goes out of sync.
    """
    src = os.path.join(get_package_share_directory('jo_navigation'), 'config', 'localization_gps.yaml')
    with open(src) as f:
        params = yaml.safe_load(f)
    for node in params.values():
        node.setdefault('ros__parameters', {})['use_sim_time'] = True
    fd, path = tempfile.mkstemp(prefix='jo_sim_localization_gps_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(params, f)
    return path


def launch_setup(context):
    pkg = get_package_share_directory('jo_sim_bridge')
    nav = get_package_share_directory('jo_navigation')
    operator = get_package_share_directory('jo_operator')

    odom_source = LaunchConfiguration('odom_source').perform(context)
    if odom_source not in ('truth', 'glim'):
        raise RuntimeError(f"odom_source must be 'truth' or 'glim', not '{odom_source}'")

    world = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim_world.launch.py')),
        launch_arguments={'glim': 'true' if odom_source == 'glim' else 'false',
                          'world': LaunchConfiguration('world'),
                          'gz_extra_args': LaunchConfiguration('gz_extra_args')}.items(),
    )

    sim_robot = Node(
        package='jo_sim_bridge', executable='sim_robot', name='jo_sim_robot', output='screen',
        parameters=[LaunchConfiguration('origin_params'),
                    {'use_sim_time': True, 'publish_odom': odom_source == 'truth'}],
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'localization_gps.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'glim': 'false',      # GLIM (if any) is started by sim_world with the sim config
                          'visodom': 'false',   # RTAB-Map visual odometry is not in the jo_sim image
                          'localization_params': sim_localization_params()}.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav, 'launch', 'navigation_gps.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'rviz': LaunchConfiguration('rviz')}.items(),
    )

    operator_node = Node(
        package='jo_operator', executable='operator_server', name='jo_operator',
        output='screen', emulate_tty=True, respawn=True, respawn_delay=2.0,
        parameters=[os.path.join(operator, 'config', 'operator.yaml'),
                    os.path.join(pkg, 'config', 'operator_sim.yaml')],
    )

    return [
        world,
        sim_robot,
        TimerAction(period=8.0, actions=[localization]),   # after the robot has landed and /clock runs
        TimerAction(period=12.0, actions=[navigation]),
        TimerAction(period=16.0, actions=[operator_node]),
    ]


def generate_launch_description():
    pkg = get_package_share_directory('jo_sim_bridge')
    return LaunchDescription([
        DeclareLaunchArgument('odom_source', default_value='truth',
                              description="'truth' = ground-truth /glim_ros/odom (light), 'glim' = run GLIM"),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'jo_road.sdf')),
        DeclareLaunchArgument('origin_params', default_value=os.path.join(pkg, 'config', 'jo_road_origin.yaml'),
                              description='GNSS origin of the world (written by tools/make_road_world.py)'),
        DeclareLaunchArgument('gz_extra_args', default_value='', description='"-s" = Gazebo without GUI'),
        OpaqueFunction(function=launch_setup),
    ])
