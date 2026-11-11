"""Gazebo world + JO robot, with the sensors bridged under the real robot's ROS names.

Equivalent to jo_sim/launch/launch_sim.launch.py, with three differences:
  * the robot description gets a ground-truth OdometryPublisher (Gazebo system), used only by jo_sim_robot
    to synthesise GNSS; the robot model itself (jo_description) is unchanged;
  * config/robot_topics_bridge.yaml replaces jo_sim's gz_bridge.yaml (real-robot topic names);
  * the default world is worlds/jo_road.sdf (generated from the demo mission).
"""

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

GROUND_TRUTH_PLUGIN = """
  <gazebo>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>jo_sim_world</odom_frame>
      <robot_base_frame>base_link</robot_base_frame>
      <odom_topic>/model/jo/ground_truth</odom_topic>
      <tf_topic>/model/jo/ground_truth_tf</tf_topic>
      <dimensions>3</dimensions>
      <odom_publish_frequency>50</odom_publish_frequency>
    </plugin>
  </gazebo>
"""


def robot_state_publisher(context):
    xacro_file = os.path.join(get_package_share_directory('jo_description'), 'urdf', 'jo_main.urdf.xacro')
    urdf = xacro.process_file(xacro_file).toxml()
    idx = urdf.rfind('</robot>')
    urdf = urdf[:idx] + GROUND_TRUTH_PLUGIN + urdf[idx:]
    return [Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
    )]


def generate_launch_description():
    pkg = get_package_share_directory('jo_sim_bridge')
    jo_sim = get_package_share_directory('jo_sim')

    world_arg = DeclareLaunchArgument('world', default_value=os.path.join(pkg, 'worlds', 'jo_road.sdf'))
    glim_arg = DeclareLaunchArgument('glim', default_value='false',
                                     description='Run GLIM (jo_sim simulation config) for /glim_ros/odom')
    gz_args_arg = DeclareLaunchArgument('gz_extra_args', default_value='',
                                        description='Extra gz sim arguments, e.g. "-s" for server only (no GUI)')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v3 ', LaunchConfiguration('gz_extra_args'), ' ',
                                      LaunchConfiguration('world')],
                          'on_exit_shutdown': 'true'}.items(),
    )

    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-topic', 'robot_description', '-name', 'jo', '-x', '0.0', '-y', '0.0', '-z', '1.7'])

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=['--ros-args', '-p', 'config_file:=' + os.path.join(pkg, 'config', 'robot_topics_bridge.yaml')],
    )

    # jo_navigation/config/nav2_local_gps_voxel.yaml uses the RealSense optical frame name for the front
    # camera's sensor_frame; the sim model only has front_camera_link (the cloud origin is the same point).
    front_optical_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='log',
        arguments=['--frame-id', 'front_camera_link', '--child-frame-id', 'front_camera_depth_optical_frame'],
        parameters=[{'use_sim_time': True}],
    )

    glim = Node(
        package='glim_ros', executable='glim_rosnode', output='screen', emulate_tty=True,
        additional_env={'__NV_PRIME_RENDER_OFFLOAD': '0', '__GLX_VENDOR_LIBRARY_NAME': ''},
        parameters=[{'config_path': os.path.join(jo_sim, 'config', 'glim', 'glim_config_bunker_sim')},
                    {'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('glim')),
    )

    return LaunchDescription([
        world_arg, glim_arg, gz_args_arg,
        OpaqueFunction(function=robot_state_publisher),
        gazebo, spawn, bridge, front_optical_tf,
        TimerAction(period=4.0, actions=[glim]),
    ])
