import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    desc_dir = get_package_share_directory('line_follower_description')
    gazebo_dir = get_package_share_directory('gazebo_ros')

    urdf_path = os.path.join(desc_dir, 'urdf', 'line_follower.urdf')
    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_dir, 'launch', 'gazebo.launch.py'))
    )

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'line_follower',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '2.0',
            '-z', '0.05',
            '-Y', '0.0',
        ],
        output='screen',
    )

    track_gen = Node(
        package='line_follower',
        executable='track_generator',
        output='screen',
    )

    return LaunchDescription([
        gazebo,
        robot_state_pub,
        spawn_robot,
        track_gen,
    ])
