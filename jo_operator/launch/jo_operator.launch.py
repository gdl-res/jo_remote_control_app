import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('jo_operator'), 'config', 'operator.yaml')
    params = DeclareLaunchArgument('operator_params', default_value=default_params,
                                   description='jo_operator parameter file')
    node = Node(
        package='jo_operator',
        executable='operator_server',
        name='jo_operator',
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=2.0,
        parameters=[LaunchConfiguration('operator_params')],
    )
    return LaunchDescription([params, node])
