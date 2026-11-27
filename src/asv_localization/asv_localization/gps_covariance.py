#!/usr/bin/env python3
"""Mengisi position_covariance pada NavSatFix dari Gazebo.

KENAPA NODE INI HARUS ADA
-------------------------
Pesan Gazebo `gz.msgs.NavSat` tidak punya medan kovarians sama sekali.
Sudah diverifikasi di gz-sensors/src/NavSatSensor.cc: `Update()` hanya
mengisi lat, lon, alt, dan tiga komponen kecepatan. Akibatnya jembatan
ros_gz menerbitkan NavSatFix dengan `position_covariance` nol semua dan
`position_covariance_type: 0` (UNKNOWN).

Bagi robot_localization, kovarians itulah bobotnya. Nol berarti
"tidak diketahui", dan perilakunya tidak terdefinisi dengan baik: GPS bisa
diperlakukan seperti pengukuran sempurna, dan EKF akan menguncinya terlalu
kuat. Node ini mengisi nilai yang konsisten dengan blok derau yang kamu
pasang di xacro, sehingga filter menimbang GPS sesuai derau yang memang
disuntikkan ke dalamnya.

Nilai default diambil dari derau xacro: sigma horizontal 2,1 m dan
vertikal 4,0 m. KALAU KAMU MENGUBAH DERAU DI XACRO, UBAH JUGA DI SINI.
Dua angka ini harus selalu sama; tidak ada yang memeriksanya otomatis.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import NavSatFix, NavSatStatus


class GpsCovariance(Node):

    def __init__(self):
        super().__init__('gps_covariance')

        self.declare_parameter('input_topic', '/wamv/sensors/gps/gps/fix')
        self.declare_parameter('output_topic', '/gps/fix')
        self.declare_parameter('horizontal_stddev', 2.1)
        self.declare_parameter('vertical_stddev', 4.0)
        self.declare_parameter('drop_bad_status', True)

        in_topic = self.get_parameter('input_topic').value
        out_topic = self.get_parameter('output_topic').value
        self.sigma_h = float(self.get_parameter('horizontal_stddev').value)
        self.sigma_v = float(self.get_parameter('vertical_stddev').value)
        self.drop_bad = bool(self.get_parameter('drop_bad_status').value)

        # QoS KELUARAN HARUS RELIABLE.
        # navsat_transform_node berlangganan dengan QoS bawaan rclcpp, yaitu
        # RELIABLE. Publisher BEST_EFFORT + subscriber RELIABLE itu tidak
        # kompatibel: DDS tidak pernah menyambungkan keduanya, dan tidak ada
        # satu pun pesan error. Gejalanya cuma "topic tidak terbit".
        # `ros2 topic hz` juga berlangganan reliable, jadi dia ikut buta.
        qos_out = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # Masukan ikut reliable juga: jembatan ros_gz menerbitkan dengan QoS
        # bawaan (reliable), dan subscriber reliable cocok dengan itu.
        qos_in = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub = self.create_publisher(NavSatFix, out_topic, qos_out)
        self.sub = self.create_subscription(NavSatFix, in_topic, self.cb, qos_in)

        self.n_in = 0
        self.n_out = 0
        self.create_timer(10.0, self.report)

        self.get_logger().info(
            f'{in_topic} -> {out_topic}, sigma_h={self.sigma_h} m, '
            f'sigma_v={self.sigma_v} m')

    def cb(self, msg: NavSatFix):
        self.n_in += 1

        if self.drop_bad and msg.status.status == NavSatStatus.STATUS_NO_FIX:
            return

        # Penjaga kewarasan. Kalau derau di xacro keliru ditulis dalam meter
        # padahal Gazebo menerapkannya pada nilai DERAJAT, lat/lon akan
        # melayang jauh dan gejalanya muncul jauh di hilir sebagai galat
        # ratusan kilometer di EKF. Lebih baik berisik di sini.
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            self.get_logger().warn('fix berisi NaN/inf, dibuang')
            return
        if abs(msg.latitude) > 90.0 or abs(msg.longitude) > 180.0:
            self.get_logger().error(
                f'fix di luar rentang sah: lat={msg.latitude}, '
                f'lon={msg.longitude}. Periksa blok <noise> GPS di xacro: '
                'derau horizontal navsat diterapkan dalam DERAJAT, bukan meter.')
            return

        out = NavSatFix()
        out.header = msg.header
        out.status = msg.status
        out.latitude = msg.latitude
        out.longitude = msg.longitude
        out.altitude = msg.altitude

        vh = self.sigma_h ** 2
        vv = self.sigma_v ** 2
        out.position_covariance = [vh, 0.0, 0.0,
                                   0.0, vh, 0.0,
                                   0.0, 0.0, vv]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self.pub.publish(out)
        self.n_out += 1

    def report(self):
        if self.n_in == 0:
            self.get_logger().warn(
                'belum ada satu pun fix GPS masuk. Periksa nama topic dan '
                'apakah sensor navsat benar-benar ada di model yang spawn.')
        else:
            self.get_logger().info(f'fix masuk={self.n_in}, diteruskan={self.n_out}')


def main(args=None):
    rclpy.init(args=args)
    node = GpsCovariance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()