"""Panel de control HTTP solo (el resto del stack se lanza aparte).

    ros2 launch uav_dashboard dashboard.launch.py port:=8443
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory('uav_dashboard'), 'config', 'dashboard.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8443'),
        DeclareLaunchArgument('token', default_value=''),
        Node(package='uav_dashboard', executable='dashboard_node', name='dashboard_node',
             output='screen',
             parameters=[config, {'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                                  'token': ParameterValue(LaunchConfiguration('token'), value_type=str)}]),
    ])
