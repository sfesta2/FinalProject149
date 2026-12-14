"""Validated SLAM geometry/matcher only; does not start a mission."""
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).parent
    vendor = Path(get_package_share_directory('microros_v2_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('start_base', default_value='false'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(vendor/'launch/car_base.launch.py')),
            launch_arguments={'use_camera': LaunchConfiguration('use_camera')}.items(),
            condition=IfCondition(LaunchConfiguration('start_base'))),
        ExecuteProcess(cmd=[sys.executable, str(root/'scan_geometry.py')], output='screen'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node',
             name='slam_toolbox', parameters=[str(root/'mapper.yaml'), {'use_sim_time': False}], output='screen'),
    ])
