#!/usr/bin/env python3
import serial
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import TwistWithCovarianceStamped

from asv_sensors.nmea_parser import GnssState

QUAL_TO_STATUS = {
    0: NavSatStatus.STATUS_NO_FIX,
    1: NavSatStatus.STATUS_FIX,
    2: NavSatStatus.STATUS_SBAS_FIX,
    4: NavSatStatus.STATUS_GBAS_FIX,
    5: NavSatStatus.STATUS_GBAS_FIX,
}


class NeoM8nNode(Node):
    def __init__(self):
        super().__init__('neo_m8n_driver')

        self.declare_parameter('port', '/dev/ttyTHS1')
        self.declare_parameter('baud', 38400)
        self.declare_parameter('frame_id', 'gps_link')
        self.declare_parameter('hdop_scale', 2.5)
        self.declare_parameter('min_speed_for_cog', 0.5)
        self.declare_parameter('publish_without_fix', False)

        self.frame_id = self.get_parameter('frame_id').value
        self.hdop_scale = self.get_parameter('hdop_scale').value
        self.min_speed = self.get_parameter('min_speed_for_cog').value
        self.publish_nofix = self.get_parameter('publish_without_fix').value

        port = self.get_parameter('port').value
        baud = self.get_parameter('baud').value

        self.pub_fix = self.create_publisher(NavSatFix, 'fix', 10)
        self.pub_vel = self.create_publisher(
            TwistWithCovarianceStamped, 'fix_velocity', 10)

        self.state = GnssState()
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.get_logger().info(f'serial terbuka: {port} @ {baud}')

        # 50 Hz, jauh di atas 5 Hz GPS — buffer tidak pernah menumpuk
        self.create_timer(0.02, self.poll)

    def poll(self):
        while self.ser.in_waiting:
            raw = self.ser.readline().decode('ascii', errors='replace')
            if self.state.feed(raw) == 'gga':
                self.publish()

    def publish(self):
        if not self.state.has_fix() and not self.publish_nofix:
            return

        now = self.get_clock().now().to_msg()

        fix = NavSatFix()
        fix.header.stamp = now
        fix.header.frame_id = self.frame_id
        fix.status.status = QUAL_TO_STATUS.get(
            self.state.quality, NavSatStatus.STATUS_NO_FIX)
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.latitude = self.state.lat
        fix.longitude = self.state.lon
        fix.altitude = self.state.alt or 0.0

        # Covariance dari HDOP — proksi kasar untuk hAcc yang tidak tersedia
        # di jalur NMEA. hdop_scale = galat 1-sigma horizontal per unit HDOP
        # dalam meter. Nilai awal 2.5 m sesuai akurasi 2.0 m CEP di datasheet;
        # WAJIB diganti hasil ukur (bagian 10) sebelum masuk Bab 3.
        hdop = self.state.hdop if self.state.hdop else 99.0
        sigma_h = self.hdop_scale * hdop
        sigma_v = 2.0 * sigma_h
        fix.position_covariance = [
            sigma_h ** 2, 0.0, 0.0,
            0.0, sigma_h ** 2, 0.0,
            0.0, 0.0, sigma_v ** 2,
        ]
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_APPROXIMATED
        self.pub_fix.publish(fix)

        vel_enu = self.state.velocity_enu(self.min_speed)
        if vel_enu is not None:
            east, north = vel_enu
            tw = TwistWithCovarianceStamped()
            tw.header.stamp = now
            tw.header.frame_id = self.frame_id
            tw.twist.twist.linear.x = east
            tw.twist.twist.linear.y = north
            var = 0.1 ** 2
            tw.twist.covariance[0] = var
            tw.twist.covariance[7] = var
            tw.twist.covariance[14] = 1e6
            tw.twist.covariance[21] = 1e6
            tw.twist.covariance[28] = 1e6
            tw.twist.covariance[35] = 1e6
            self.pub_vel.publish(tw)


def main():
    rclpy.init()
    node = NeoM8nNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.ser.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()