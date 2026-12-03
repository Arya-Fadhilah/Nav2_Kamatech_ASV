# 1  VRX
ros2 launch vrx_gz competition.launch.py \
  world:=$HOME/vrx_ws/src/asv_description/worlds/lake \
  urdf:=$(ros2 pkg prefix --share asv_description)/urdf/asv.urdf.xacro \
  headless:=True

# 2a  simulator aktuator  (effort -> PWM -> newton -> Gazebo)
ros2 launch asv_hardware asv_control.launch.py \
  backend:=gz_topic use_sim_time:=true

# 2b  sisi kapal  (cmd_vel -> dinamika balik -> alokasi -> effort)   <-- BARU
ros2 run asv_control thrust_allocator --ros-args \
  --params-file $(ros2 pkg prefix --share asv_control)/config/asv_control.yaml \
  -p use_sim_time:=true

# 3  ground truth, TANPA TF
ros2 run asv_control odom_from_sim --ros-args \
  -p publish_tf:=false \
  -r __ns:=/ \
  -r odom:=/odom_ground_truth \
  -p use_sim_time:=true

# 4  lokalisasi
ros2 launch asv_localization localization.launch.py use_sim_time:=true

# 5  Nav2
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true params_file:=<params Nav2-mu>

# 6  RViz
ros2 run rviz2 rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz \
  --ros-args -p use_sim_time:=true

# 7  mapviz (hanya saat menyusun waypoint, matikan saat merekam)
ros2 launch asv_localization mapviz.launch.py use_sim_time:=true mapviz_config:=/home/arya_fadhilah/asv_ws/src/asv_localization/config/asv_mapviz.mvc

# 7b pasangan langkah 7: penerjemah klik -> lat/lon. Tanpa node ini, klik di
#    mapviz terbit ke /clicked_point dan tidak ada yang mendengarkan --
#    kapal diam, tidak ada yang tercatat, tidak ada pesan error.
#    Hapus dulu output_file kalau mau daftar bersih; node ini melanjutkan
#    berkas lama, bukan menimpanya.
ros2 run asv_control gps_waypoint_interactive --ros-args \
  -p use_sim_time:=true \
  -p send_on_click:=false \
  -p output_file:=$HOME/vrx_ws/gps_waypoints_logged.yaml

# 7c ALTERNATIF langkah 7b, bukan tambahan. Misi multi-waypoint dari dalam
#    jendela mapviz: klik titik di display draw_marker, tekan Publish sekali
#    untuk merencanakan dan melihat jalurnya (kapal diam), tekan Publish lagi
#    untuk berangkat, Clear lalu Publish untuk batal.
#    Butuh perbaikan robot_base_frame di atas; tanpa itu kapal diam total.
ros2 run asv_control mapviz_mission --ros-args -p use_sim_time:=true

# 8  misi waypoint
ros2 run asv_control gps_waypoint_follower --ros-args \
  -p use_sim_time:=true \
  -p waypoint_file:=$(ros2 pkg prefix --share asv_control)/config/gps_waypoints.yaml