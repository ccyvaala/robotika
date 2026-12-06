import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('line_follower')
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'sim.launch.py'))
    )

    ir_node = Node(
        package='line_follower',
        executable='ir_sensor_node',
        output='screen',
    )

    detector_node = Node(
        package='line_follower',
        executable='line_detector',
        parameters=[params_file],
        output='screen',
    )

    controller_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='line_follower',
                executable='pid_controller',
                parameters=[params_file],
                output='screen',
            )
        ],
    )

    return LaunchDescription([
        sim_launch,
        ir_node,
        detector_node,
        controller_node,
    ])
