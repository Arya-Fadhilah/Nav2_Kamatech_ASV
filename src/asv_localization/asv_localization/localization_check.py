#!/usr/bin/env python3
"""Uji go/no-go lokalisasi sebelum merekam data.

Membandingkan /odometry/global terhadap /odom_ground_truth dan melaporkan
galat maksimum serta RMS selama jendela waktu tertentu.

Pakai node ini SEBELUM run pengambilan data, bukan sesudah. Ambangnya
ditetapkan dulu, hasilnya dibaca kemudian. Urutan terbalik itu rasionalisasi
post-hoc, dan itu masalah metodologi, bukan masalah teknis.

Ambang bawaan: dengan kapal DIAM, selisih posisi harus tetap di bawah 3 m
selama 60 detik. Gagal di sini artinya datum, frame, atau konfigurasi EKF
masih salah; bukan "EKF-nya memang begitu".

CATATAN: /odom_ground_truth dipakai DI SINI sebagai alat verifikasi dan
pengukuran, dan itu sah. Yang tidak sah adalah memasukkannya sebagai
masukan estimator.
"""

import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


class LocalizationCheck(Node):

    def __init__(self):
        super().__init__('localization_check')

        self.declare_parameter('estimate_topic', '/odometry/global')
        self.declare_parameter('truth_topic', '/odom_ground_truth')
        self.declare_parameter('duration', 60.0)
        self.declare_parameter('threshold', 3.0)
        self.declare_parameter('report_every', 5.0)

        self.duration = float(self.get_parameter('duration').value)
        self.threshold = float(self.get_parameter('threshold').value)

        self.est = None
        self.truth = None
        self.max_err = 0.0
        self.sum_sq = 0.0
        self.n = 0
        self.t0 = None

        self.create_subscription(
            Odometry, self.get_parameter('estimate_topic').value,
            self.on_est, 10)
        self.create_subscription(
            Odometry, self.get_parameter('truth_topic').value,
            self.on_truth, 10)

        self.create_timer(float(self.get_parameter('report_every').value),
                          self.report)

        self.get_logger().info(
            f'ambang {self.threshold:.2f} m selama {self.duration:.0f} s. '
            'Biarkan kapal diam.')

    def on_truth(self, msg: Odometry):
        self.truth = msg

    def on_est(self, msg: Odometry):
        self.est = msg
        if self.truth is None:
            return

        if self.t0 is None:
            self.t0 = self.get_clock().now()

        dx = msg.pose.pose.position.x - self.truth.pose.pose.position.x
        dy = msg.pose.pose.position.y - self.truth.pose.pose.position.y
        err = math.hypot(dx, dy)

        self.max_err = max(self.max_err, err)
        self.sum_sq += err * err
        self.n += 1

    def report(self):
        if self.n == 0:
            missing = []
            if self.est is None:
                missing.append('estimate')
            if self.truth is None:
                missing.append('ground truth')
            self.get_logger().warn(
                'belum ada sampel; yang belum terbit: ' + ', '.join(missing))
            return

        rms = math.sqrt(self.sum_sq / self.n)
        elapsed = (self.get_clock().now() - self.t0).nanoseconds * 1e-9

        self.get_logger().info(
            f't={elapsed:5.1f}s  n={self.n:5d}  '
            f'maks={self.max_err:.3f} m  rms={rms:.3f} m')

        if elapsed >= self.duration:
            verdict = 'LULUS' if self.max_err <= self.threshold else 'GAGAL'
            self.get_logger().info(
                f'=== {verdict} === maks={self.max_err:.3f} m terhadap '
                f'ambang {self.threshold:.2f} m')
            if verdict == 'GAGAL':
                self.get_logger().info(
                    'Periksa urut: (1) view_frames, pastikan tiap panah TF '
                    'punya satu penerbit saja; (2) /odometry/gps terbit dan '
                    'nilainya wajar; (3) yaw_offset benar.')
            raise SystemExit(0 if verdict == 'LULUS' else 1)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationCheck()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
