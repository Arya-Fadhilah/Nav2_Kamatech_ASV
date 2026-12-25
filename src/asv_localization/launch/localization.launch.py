# =============================================================================
#  localization.launch.py  --  Option A: dual-EKF IMU + GPS
# =============================================================================
#
#  URUTAN JALAN (localization harus hidup SEBELUM Nav2, karena Nav2 gagal
#  aktivasi kalau map -> odom belum ada):
#
#    1. VRX / Gazebo
#    2. asv_hardware  (ros2_control, berlangganan /cmd_vel)
#    3. odom_from_sim  DENGAN publish_tf:=false   <-- WAJIB, lihat di bawah
#    4. launch file ini
#    5. Nav2
#
#  YANG PALING MUDAH BIKIN RUSAK DAN PALING SULIT DILIHAT:
#  dua penerbit untuk satu panah TF. Di Option A, odom -> wamv/base_link
#  dimiliki ekf_filter_node_odom. Kalau odom_from_sim masih menerbitkan TF,
#  TIDAK ADA pesan error; RViz cuma menggambar sumbu yang berkedip dan
#  lokalisasi kelihatan ngaco tanpa sebab. Jalankan odom_from_sim dengan
#  publish_tf:=false dan topiknya /odom_ground_truth.
#
#  ORB-SLAM3 TIDAK dijalankan di percobaan ini. Dia percobaan kedua,
#  perannya deteksi rintangan, bukan lokalisasi.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('asv_localization')
    cfg = os.path.join(pkg, 'config')

    use_sim_time = LaunchConfiguration('use_sim_time')
    imu_topic = LaunchConfiguration('imu_topic')
    gps_topic = LaunchConfiguration('gps_topic')
    base_frame = LaunchConfiguration('base_link_frame')
    use_model_velocity = LaunchConfiguration('use_model_velocity')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'imu_topic', default_value='/wamv/sensors/imu/imu/data'),
        DeclareLaunchArgument(
            'gps_topic', default_value='/wamv/sensors/gps/gps/fix'),
        DeclareLaunchArgument(
            'base_link_frame', default_value='wamv/base_link'),
        DeclareLaunchArgument(
            'use_model_velocity', default_value='true',
            description=(
                'Terbitkan /odometry/model dari cmd_vel sebagai pseudo-'
                'measurement kecepatan. Matikan hanya kalau sumber kecepatan '
                'lain sudah ada, misalnya kalau asv_hardware sudah '
                'menerbitkannya sendiri.')),
    ]

    # ----------------------------------------------------------- pra-proses
    gps_cov = Node(
        package='asv_localization',
        executable='gps_covariance',
        name='gps_covariance',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': gps_topic,
            'output_topic': '/gps/fix',
            # Harus sama dengan blok <noise> di asv.urdf.xacro.
            'horizontal_stddev': 2.12,
            'vertical_stddev': 3.0,
        }],
    )

    model_vel = Node(
        package='asv_localization',
        executable='model_velocity',
        name='model_velocity',
        output='screen',
        condition=IfCondition(use_model_velocity),
        parameters=[{
            'use_sim_time': use_sim_time,
            'cmd_vel_topic': '/cmd_vel_mux',
            'output_topic': '/odometry/model',
            'odom_frame': 'odom',
            'base_link_frame': base_frame,
        }],
    )

    # ------------------------------------------------------------- dua EKF
    ekf_odom = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        parameters=[
            os.path.join(cfg, 'ekf_local.yaml'),
            {'use_sim_time': use_sim_time, 'base_link_frame': base_frame},
        ],
        remappings=[
            ('odometry/filtered', 'odometry/local'),
            ('/imu/data', imu_topic),
        ],
    )

    ekf_map = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        parameters=[
            os.path.join(cfg, 'ekf_global.yaml'),
            {'use_sim_time': use_sim_time, 'base_link_frame': base_frame},
        ],
        remappings=[
            ('odometry/filtered', 'odometry/global'),
            ('/imu/data', imu_topic),
        ],
    )

    # -------------------------------------------------------- navsat bridge
    #  Nama topic di bawah adalah nama BAWAAN node, sudah diverifikasi dari
    #  navsat_transform.cpp cabang humble-devel. Yang dipetakan ke
    #  'odometry/filtered' HARUS keluaran EKF GLOBAL, bukan lokal.
    navsat = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[
            os.path.join(cfg, 'navsat_transform.yaml'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('imu', imu_topic),
            ('gps/fix', '/gps/fix'),
            ('odometry/filtered', '/odometry/global'),
            ('odometry/gps', '/odometry/gps'),
            ('gps/filtered', '/gps/filtered'),
        ],
    )

    return LaunchDescription(args + [gps_cov, model_vel,
                                     ekf_odom, ekf_map, navsat])
