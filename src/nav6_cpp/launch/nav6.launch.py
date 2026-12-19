"""Launch the node with one configuration; tasks require a topic or Action trigger."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    path = LaunchConfiguration('config_file').perform(context)
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    return [Node(package='nav6_cpp', executable='nav6_node', output='screen',
                 parameters=[{'config_file': path,
                              'use_sim_time': config['ros_communication']['use_sim_time']}])]


def generate_launch_description():
    default = str(Path(get_package_share_directory('nav6_cpp')) / 'config/config.yaml')
    return LaunchDescription([DeclareLaunchArgument('config_file', default_value=default),
                              OpaqueFunction(function=setup)])
