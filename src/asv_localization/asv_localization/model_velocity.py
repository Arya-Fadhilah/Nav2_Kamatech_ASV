#!/usr/bin/env python3
"""Pseudo-measurement kecepatan untuk EKF, diturunkan dari /cmd_vel.

KENAPA INI ADA
--------------
Kapal ini tidak punya enkoder. Tanpa satu pun sumber kecepatan, EKF lokal
cuma punya akselerometer; posisi lahir dari integrasi ganda dan hanyut
tumbuh kuadratik. Di sesi sebelumnya terukur sekitar 0,06 m/s hanyut saat
kapal diam. Itu bukan EKF yang jelek, itu EKF yang kekurangan informasi.

APA YANG DIKLAIM NODE INI, DAN APA YANG TIDAK
---------------------------------------------
Diklaim : "perintah kecepatan, dilewatkan model lag orde satu, adalah
          tebakan kasar kecepatan sebenarnya, dengan ketidakpastian besar."
TIDAK diklaim : bahwa ini pengukuran.

Ini sah dipakai karena /cmd_vel juga ada di kapal asli, jadi arsitekturnya
tidak berubah saat pindah ke perangkat keras. Yang TIDAK sah adalah
memasukkan /odom_ground_truth ke estimator; itu kebocoran ground truth dan
tidak bisa dipertahankan di sidang.

HARGA YANG HARUS KAMU TULIS SEBAGAI BATASAN
-------------------------------------------
Slip, arus, angin, dan thruster yang tidak mengikuti perintah tidak
termodelkan. Jadi estimasi kecepatan cenderung optimistis, dan galat
lokalisasi yang kamu ukur akan sedikit lebih baik daripada sistem yang
benar-benar buta kecepatan. Kovarians besar di bawah adalah cara jujur
menyatakan ketidakpastian itu ke filter; dia bukan hiasan, jangan dikecilkan
supaya hasilnya kelihatan bagus.

Catatan penempatan: idealnya nilai ini diterbitkan dari dalam
asv_system_hardware, memakai kecepatan SETELAH pembatas kecepatan dan
percepatan, bukan perintah mentah. Node terpisah ini dipilih supaya
hardware interface tidak perlu diubah dulu. Kalau nanti dipindah ke sana,
matikan node ini supaya tidak ada dua penerbit untuk /odometry/model.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class ModelVelocity(Node):

    def __init__(self):
        super().__init__('model_velocity')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/odometry/model')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_link_frame', 'wamv/base_link')
        self.declare_parameter('rate', 30.0)

        # Konstanta waktu respons kapal. Nilai awal ini TEBAKAN dan ditandai
        # begitu. Cara mengukurnya: beri cmd_vel langkah, rekam /odom, lihat
        # berapa detik sampai 63% nilai akhir. Lakukan itu di run kalibrasi
        # yang sama dengan pengukuran max_speed dan max_yaw_rate.
        self.declare_parameter('tau_surge', 1.5)
        self.declare_parameter('tau_yaw', 0.8)

        # Akar kovarians. Longgar, dan memang harus longgar.
        self.declare_parameter('stddev_vx', 0.20)
        self.declare_parameter('stddev_vy', 0.30)
        self.declare_parameter('stddev_vyaw', 0.20)

        # Kalau tidak ada perintah selama ini, anggap perintahnya nol.
        self.declare_parameter('cmd_timeout', 0.5)

        # Batasi kecepatan lateral jadi nol. Untuk katamaran dengan dorongan
        # diferensial ini pendekatan yang wajar, tapi TIDAK persis benar saat
        # menikung cepat. stddev_vy yang besar itu kompensasinya.
        self.declare_parameter('constrain_lateral', True)

        # Batas perintah. HARUS sama dengan thrust_allocator, karena dua node
        # ini membaca topic perintah yang sama. Kalau berbeda, EKF diberi tahu
        # kapal berjalan lebih cepat daripada yang benar-benar dikirim ke
        # thruster, dan odom melantur sejauh selisihnya dikali lama perintah.
        # Catatan: batas PERCEPATAN allocator (max_linear_accel,
        # max_angular_accel) sengaja TIDAK ditiru di sini; lag orde satu
        # tau_surge/tau_yaw di bawah adalah padanannya yang lebih kasar.
        self.declare_parameter('max_linear_vel', 0.6)
        self.declare_parameter('min_linear_vel', -0.3)
        self.declare_parameter('max_angular_vel', 0.8)

        self.out_topic = self.get_parameter('output_topic').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_link_frame').value
        self.max_vx = float(self.get_parameter('max_linear_vel').value)
        self.min_vx = float(self.get_parameter('min_linear_vel').value)
        self.max_wz = float(self.get_parameter('max_angular_vel').value)
        self.tau_surge = float(self.get_parameter('tau_surge').value)
        self.tau_yaw = float(self.get_parameter('tau_yaw').value)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.constrain_lateral = bool(self.get_parameter('constrain_lateral').value)
        rate = float(self.get_parameter('rate').value)

        self.cov_vx = float(self.get_parameter('stddev_vx').value) ** 2
        self.cov_vy = float(self.get_parameter('stddev_vy').value) ** 2
        self.cov_vyaw = float(self.get_parameter('stddev_vyaw').value) ** 2

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.pub = self.create_publisher(Odometry, self.out_topic, qos)
        self.sub = self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self.on_cmd, qos)

        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.est_vx = 0.0
        self.est_wz = 0.0
        self.last_cmd_time = None
        self.last_tick = None

        self.dt_nominal = 1.0 / rate
        self.create_timer(self.dt_nominal, self.tick)

        self.get_logger().info(
            f'menerbitkan {self.out_topic} pada {rate:.0f} Hz, '
            f'tau_surge={self.tau_surge}, tau_yaw={self.tau_yaw}')

    def on_cmd(self, msg: Twist):
        # Dipotong di sini, bukan di tick(), supaya nilai yang disimpan sudah
        # nilai yang mungkin dijalankan kapal.
        self.cmd_vx = min(self.max_vx, max(self.min_vx, msg.linear.x))
        self.cmd_wz = min(self.max_wz, max(-self.max_wz, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()

        # dt nyata, bukan nominal. Di RTF rendah jam simulasi melangkah
        # tidak rata, dan lag orde satu yang memakai dt nominal akan salah.
        if self.last_tick is None:
            dt = self.dt_nominal
        else:
            dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt <= 0.0 or dt > 1.0:
            dt = self.dt_nominal

        target_vx, target_wz = self.cmd_vx, self.cmd_wz
        if self.last_cmd_time is not None:
            age = (now - self.last_cmd_time).nanoseconds * 1e-9
            if age > self.cmd_timeout:
                target_vx, target_wz = 0.0, 0.0
        else:
            target_vx, target_wz = 0.0, 0.0

        # Lag orde satu: v += (cmd - v) * dt / tau
        self.est_vx += (target_vx - self.est_vx) * min(1.0, dt / max(self.tau_surge, 1e-3))
        self.est_wz += (target_wz - self.est_wz) * min(1.0, dt / max(self.tau_yaw, 1e-3))

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame

        msg.twist.twist.linear.x = self.est_vx
        msg.twist.twist.linear.y = 0.0
        msg.twist.twist.angular.z = self.est_wz

        cov = [0.0] * 36
        cov[0] = self.cov_vx                       # vx
        cov[7] = self.cov_vy if self.constrain_lateral else 1e6   # vy
        cov[14] = 1e6                              # vz, tidak dipakai
        cov[21] = 1e6                              # vroll
        cov[28] = 1e6                              # vpitch
        cov[35] = self.cov_vyaw                    # vyaw
        msg.twist.covariance = cov

        # Pose tidak pernah dipakai dari pesan ini; kovarians besar supaya
        # tidak ada yang tergoda memakainya.
        pose_cov = [0.0] * 36
        for i in range(0, 36, 7):
            pose_cov[i] = 1e9
        msg.pose.covariance = pose_cov

        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ModelVelocity()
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