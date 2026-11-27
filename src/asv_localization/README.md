# asv_localization

Lokalisasi **Option A** untuk ASV: dual-EKF `robot_localization` yang
memadukan IMU dan GPS, mengisi `map -> odom` dan `odom -> wamv/base_link`.

ORB-SLAM3 **tidak** terlibat di sini. Dia percobaan kedua, perannya
deteksi rintangan lewat awan titik, bukan lokalisasi.

## Isi

| Berkas | Peran |
|---|---|
| `config/ekf_local.yaml` | EKF lokal, `odom -> base_link`, halus dan kontinu |
| `config/ekf_global.yaml` | EKF global, `map -> odom`, boleh melompat |
| `config/navsat_transform.yaml` | lat/lon -> ENU lokal, plus service `/fromLL` |
| `asv_localization/gps_covariance.py` | mengisi kovarians yang tidak diberi Gazebo |
| `asv_localization/model_velocity.py` | pseudo-measurement kecepatan dari `/cmd_vel` |
| `asv_localization/localization_check.py` | uji go/no-go sebelum merekam |
| `docs/patch_gps_noise.md` | perbaikan blok derau GPS di xacro |

## Pasang

```bash
sudo apt update
sudo apt install ros-humble-robot-localization

cp -r asv_localization ~/vrx_ws/src/
cd ~/vrx_ws
colcon build --packages-select asv_localization --symlink-install
source install/setup.bash
```

Lalu terapkan `docs/patch_gps_noise.md` ke `asv.urdf.xacro` dan build ulang
`asv_description`. Tanpa itu GPS-nya sempurna, dan EKF yang memadukan GPS
sempurna akan menghasilkan pose yang praktis sama dengan ground truth,
sehingga setengah dari yang ingin kamu ukur menyumbang nol.

## Urutan jalan

```bash
# 1  VRX
ros2 launch asv_description competition.launch.py          # sesuaikan

# 2  ros2_control
ros2 launch asv_hardware asv_hardware.launch.py            # sesuaikan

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
```

Langkah 3 bukan saran gaya. Di Option A, `odom -> wamv/base_link` dimiliki
`ekf_filter_node_odom`. Kalau `odom_from_sim` masih menerbitkan TF, ada dua
penerbit untuk satu panah dan **tidak ada pesan error** — RViz cuma
menggambar sumbu berkedip dan lokalisasi kelihatan ngaco tanpa sebab.

Langkah 4 harus sebelum langkah 5: Nav2 gagal aktivasi kalau `map -> odom`
belum ada.

## Verifikasi, berurutan

```bash
# satu penerbit per panah, rantainya map -> odom -> wamv/base_link
ros2 run tf2_tools view_frames

# GPS sudah 1 Hz dan kovariansnya terisi
ros2 topic hz /gps/fix
ros2 topic echo /gps/fix --field position_covariance --once

# konverter hidup
ros2 topic hz /odometry/gps          # ~1 Hz, bukan 0

# dua EKF hidup
ros2 topic hz /odometry/local        # ~30 Hz
ros2 topic hz /odometry/global       # ~30 Hz

# peringatan filter
ros2 topic echo /diagnostics --once
```

Kalau `/odometry/gps` tidak pernah terbit, periksa dulu langganan
`navsat_transform` yang sebenarnya, bukan tebak-tebakan konfigurasi:

```bash
ros2 node info /navsat_transform
```

## Go/no-go sebelum merekam

Kapal **diam**, lalu:

```bash
ros2 run asv_localization localization_check --ros-args \
  -p use_sim_time:=true -p duration:=60.0 -p threshold:=3.0
```

Ambang 3 m ditetapkan **sebelum** pengukuran. Gagal berarti datum, frame,
atau konfigurasi masih salah, bukan "EKF-nya memang begitu".

## Rekaman per run

```bash
ros2 bag record -o run_01 \
  /clock /tf /tf_static \
  /odometry/local /odometry/global /odometry/gps \
  /odom_ground_truth \
  /gps/fix /wamv/sensors/imu/imu/data \
  /plan /cmd_vel /odometry/model \
  /navigate_through_poses/_action/status \
  /navigate_through_poses/_action/feedback
```

Plus satu berkas teks di samping bag-nya: daftar waypoint, parameter Nav2
dan EKF saat itu, `max_speed`, `max_yaw_rate`, `xy_goal_tolerance`, dan
commit hash.

## Yang harus ditulis sebagai batasan, bukan disembunyikan

1. `/odometry/model` adalah pseudo-measurement dari perintah, bukan
   pengukuran. Slip, arus, dan thruster yang tidak mengikuti perintah tidak
   termodelkan, jadi estimasi kecepatan optimistis.
2. `two_d_mode: true` di kedua EKF mengasumsikan gerak bidang. Sah selama
   kondisi uji air tenang; tidak sah kalau gelombang dinyalakan.
3. Elips galat GPS tidak bundar, karena SDF hanya menyediakan satu nilai
   derau horizontal dalam derajat untuk lintang dan bujur sekaligus.
4. `magnetic_declination_radians: 0.0` benar untuk simulasi dan **salah**
   untuk kapal asli bermagnetometer.
