#!/usr/bin/env python3
# =============================================================================
#  asv_control.launch.py
#
#  Menjalankan controller_manager dengan AsvSystemHardware, lalu memuat
#  joint_state_broadcaster dan diff_drive_controller.
#
#  DUA MODE, satu argumen:
#
#    backend:=gz_topic  (default) -- SIMULASI VRX.
#        Jalankan SETELAH competition.launch.py hidup, karena
#        AsvSystemHardware menerbitkan ke topic thrust yang dibridge VRX.
#
#    backend:=serial              -- HARDWARE di Jetson.
#        Butuh /dev/ttyUSB0 (atau device lain) bisa diakses.
#
#  URUTAN MENJALANKAN DI SIMULASI:
#    1. competition.launch.py       (Gazebo + bridge VRX)
#    2. launch ini                  (controller_manager + controller)
#    3. odom_from_sim atau ORB-SLAM3 (sumber /odom dan TF)
#    4. nav2_bringup navigation_launch.py
#
#  CATATAN: launch ini TIDAK menjalankan robot_state_publisher secara
#  default di mode simulasi, karena di VRX pohon TF robot sudah datang
#  dari PosePublisher lewat pose_tf_broadcaster. Menjalankan dua sumber
#  TF untuk frame yang sama membuat TF berkedip tanpa pesan error.
#  Pakai rsp:=true hanya di hardware, atau di simulasi kalau kamu sengaja
#  mematikan jalur PosePublisher.
# =============================================================================

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    RegisterEventHandler,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    backend = LaunchConfiguration('backend')
    max_speed = LaunchConfiguration('max_speed')
    use_sim_time = LaunchConfiguration('use_sim_time')
    rsp = LaunchConfiguration('rsp')

    # URDF dibangun dari asv_description -- SATU sumber geometri.
    # use_ros2_control:=true mengaktifkan xacro:include blok ros2_control.
    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('asv_description'), 'urdf', 'asv.urdf.xacro',
        ]),
        ' use_ros2_control:=true',
        ' hw_backend:=', backend,
        ' max_speed:=', max_speed,
    ])
    # ParameterValue dengan value_type=str WAJIB di sini. Tanpa itu launch_ros
    # mencoba mengurai string URDF sebagai YAML dan gagal dengan
    # "Unable to parse the value of parameter robot_description as yaml".
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    controllers_file = PathJoinSubstitution([
        FindPackageShare('asv_hardware'), 'config', 'asv_controllers.yaml',
    ])

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            robot_description,
            controllers_file,
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    # Opsional, dan default MATI di simulasi. Lihat catatan di kepala file.
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'use_sim_time': use_sim_time}],
        condition=IfCondition(rsp),
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    # Dimuat SETELAH joint_state_broadcaster selesai. Kalau dua spawner
    # jalan bersamaan, keduanya menembak controller_manager yang belum
    # selesai mengonfigurasi hardware dan salah satunya bisa gagal dengan
    # pesan timeout yang menyesatkan.
    base_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['asv_base_controller',
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'backend', default_value='gz_topic',
            choices=['gz_topic', 'serial'],
            description='gz_topic = simulasi VRX, serial = hardware Jetson ke Raspi'),

        DeclareLaunchArgument(
            'max_speed', default_value='2.72',
            description='Kecepatan maju (m/s) yang dianggap setara effort 1.0. '
                        'BELUM TERUKUR -- ganti dengan hasil ukur run effort tetap.'),

        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='true saat jalan dengan Gazebo, false di hardware'),

        DeclareLaunchArgument(
            'rsp', default_value='false',
            description='Jalankan robot_state_publisher. Biarkan false di VRX '
                        '(TF sudah dari PosePublisher), true di hardware.'),

        control_node,
        robot_state_pub_node,
        jsb_spawner,
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=jsb_spawner,
                on_exit=[base_controller_spawner],
            )
        ),
    ])