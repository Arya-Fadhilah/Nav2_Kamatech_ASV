import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sam_bot_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(pkg_share, 'worlds', 'my_world.sdf')
    sdf_path = os.path.join(pkg_share, 'src', 'description', 'sam_bot_description.sdf')
    bridge_config_path = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')

    robot_description = Command(['xacro ', sdf_path])

    # 1. Start Gazebo (gz sim) dengan world kosong + ground plane
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    # 2. Spawn sam_bot ke dalam world yang sedang berjalan
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'sam_bot',
            '-topic', 'robot_description',
            '-z', '0.5',
        ],
        output='screen',
    )

    # 3. robot_state_publisher: publish TF statis (sensor, chassis) dari robot_description
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # 4. Bridge topic Gazebo <-> ROS2 (cmd_vel, odom, tf, clock, joint_states)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config_path,
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher_node,
        spawn_robot,
        bridge,
    ])