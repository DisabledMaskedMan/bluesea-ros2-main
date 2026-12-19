"""Start the adapter without issuing detector start/stop commands."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'sdk_root': str(Path.home() / 'shijue_nav'),
        'direction': 'both',
        'poll_interval': '1.0',
        'start_timeout': '45.0',
        'stop_timeout': '30.0',
        'status_timeout': '5.0',
    }
    arguments = [
        DeclareLaunchArgument(name, default_value=value)
        for name, value in defaults.items()
    ]
    parameters = {
        name: ParameterValue(
            LaunchConfiguration(name),
            value_type=str if name in ('sdk_root', 'direction') else float
        )
        for name in defaults
    }
    return LaunchDescription(arguments + [
        Node(
            package='person_detect', executable='person_detect_node',
            name='person_detect_node', output='screen', parameters=[parameters]
        ),
    ])
