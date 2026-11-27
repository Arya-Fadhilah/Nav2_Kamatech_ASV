# =============================================================================
#  mapviz.launch.py  --  peta satelit untuk menyusun waypoint
# =============================================================================
#
#  Struktur launch ini mengikuti mapviz.launch.py milik
#  nav2_gps_waypoint_follower_demo, dengan tiga node yang sama:
#
#    mapviz                 jendela petanya
#    initialize_origin.py   menyediakan frame wgs84 dari fix GPS pertama
#    static_transform       map -> origin, supaya origin berimpit dengan map
#
#  KAPAN DIPAKAI, DAN KAPAN TIDAK
#  Pakai ini HANYA untuk menyusun daftar waypoint. Jangan dijalankan saat
#  merekam data. Ini jendela OpenGL kedua di atas llvmpipe, sama seperti GUI
#  Gazebo, dan RTF-mu yang sekitar 8% akan turun. Alurnya: susun waypoint
#  dengan mapviz, simpan YAML-nya, tutup mapviz, restart simulasi bersih,
#  lalu jalankan misi dari berkas itu.
#
#  Ukur dulu sebelum dan sesudah, jangan dikira-kira. Tetapkan ambang RTF
#  yang masih kamu terima sebelum melihat angkanya.
# =============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('asv_localization')
    default_cfg = os.path.join(pkg, 'config', 'asv_mapviz.mvc')

    use_sim_time = LaunchConfiguration('use_sim_time')
    mapviz_config = LaunchConfiguration('mapviz_config')
    gps_topic = LaunchConfiguration('gps_topic')

    args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mapviz_config', default_value=default_cfg),
        # Topic yang sudah terisi kovarians dari gps_covariance.
        DeclareLaunchArgument('gps_topic', default_value='/gps/fix'),
    ]

    mapviz = Node(
        package='mapviz',
        executable='mapviz',
        name='mapviz',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'config': mapviz_config}],
    )

    # Menerbitkan local_xy_origin dan frame wgs84 dari fix GPS pertama.
    # Tanpa node ini, mapviz tidak punya acuan untuk menaruh peta.
    initialize_origin = Node(
        package='swri_transform_util',
        executable='initialize_origin.py',
        name='initialize_origin',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        remappings=[('fix', gps_topic)],
    )

    # origin berimpit dengan map.
    swri_transform = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='swri_transform',
        output='screen',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'map', '--child-frame-id', 'origin'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription(args + [mapviz, initialize_origin, swri_transform])