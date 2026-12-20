#!/usr/bin/env python3
# -----------------------------------------------------------------------------
#  foxglove_waypoints.py  --  klik waypoint di panel 3D Foxglove -> mapviz_mission
#
#  Pengganti draw_marker milik mapviz. Node ini TIDAK bicara ke Nav2. Dia hanya
#  menyusun daftar titik dari klik, lalu menerbitkannya sebagai Marker ke
#  /mapviz_waypoints, persis pesan yang dulu dikirim draw_marker. Seluruh logika
#  misi (dua tahap rencana/berangkat, /toLL, NavigateThroughPoses, pencatatan
#  lat/lon ke YAML) tetap di mapviz_mission_node dan tidak diubah sama sekali.
#
#  ALUR DI FOXGLOVE
#  ----------------
#    Panel 3D, tool Publish "2D point", topic /clicked_point  : klik = tambah titik
#    Publish panel std_msgs/msg/Empty -> /waypoint_draft/undo  : hapus titik terakhir
#    Publish panel std_msgs/msg/Empty -> /waypoint_draft/clear : kosongkan draf
#    Publish panel std_msgs/msg/Empty -> /waypoint_draft/send  : kirim draf
#
#    Kirim sekali              -> mapviz_mission merencanakan, kapal DIAM
#    Kirim lagi (titik sama)   -> kapal BERANGKAT
#    Clear, lalu Kirim         -> draf kosong terkirim -> misi DIBATALKAN
#  Sama persis dengan Publish / Publish / Clear+Publish di mapviz.
#
#  Clear saja TIDAK membatalkan misi yang sedang jalan. Dia cuma mengosongkan
#  draf di node ini. Pembatalan baru terjadi saat draf kosong itu dikirim.
#
#  FRAME
#  -----
#  Dokumentasi Foxglove tidak menyebut di frame mana titik hasil klik
#  diterbitkan (kemungkinan display frame panel 3D). Maka setiap titik
#  ditransformasikan ke `goal_frame` (default map) lewat TF saat diklik, dan
#  frame asalnya dicetak di log. Apa pun display frame panelnya, titik yang
#  disimpan selalu di frame map.
#
#  Transformasinya dihitung sendiri dari TransformStamped (translasi + rotasi
#  quaternion), supaya tidak menambah ketergantungan tf2_geometry_msgs.
#
#  QOS
#  ---
#  Masukan dari Foxglove disubscribe BEST_EFFORT: subscriber BEST_EFFORT
#  menerima dari publisher RELIABLE maupun BEST_EFFORT, dan QoS publisher yang
#  dibuat foxglove_bridge untuk topic klien tidak didokumentasikan.
#
#  Keluaran ke /mapviz_waypoints memakai RELIABLE + VOLATILE, sama dengan
#  profil FRESH di mapviz_mission_node. VOLATILE disengaja: node yang baru
#  restart tidak boleh memungut draf basi lalu memberangkatkan kapal.
# -----------------------------------------------------------------------------

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import Point, PointStamped
from std_msgs.msg import Empty
from visualization_msgs.msg import Marker, MarkerArray

import tf2_ros


ANY_IN = QoSProfile(
    depth=10,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

FRESH = QoSProfile(
    depth=10,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)

# Pratinjau draf di-latch supaya Foxglove yang baru tersambung langsung
# melihat draf yang sedang disusun.
LATCHED = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def transform_point(tf, p):
    """Terapkan TransformStamped ke titik: p' = R(q) p + t."""
    q = tf.transform.rotation
    t = tf.transform.translation
    # Rotasi vektor dengan quaternion: v' = v + 2w(u x v) + 2(u x (u x v)),
    # u = (qx, qy, qz), w = qw.
    ux, uy, uz, w = q.x, q.y, q.z, q.w
    vx, vy, vz = p.x, p.y, p.z
    cx = uy * vz - uz * vy
    cy = uz * vx - ux * vz
    cz = ux * vy - uy * vx
    ccx = uy * cz - uz * cy
    ccy = uz * cx - ux * cz
    ccz = ux * cy - uy * cx
    return Point(
        x=vx + 2.0 * w * cx + 2.0 * ccx + t.x,
        y=vy + 2.0 * w * cy + 2.0 * ccy + t.y,
        z=vz + 2.0 * w * cz + 2.0 * ccz + t.z,
    )


class FoxgloveWaypoints(Node):

    def __init__(self):
        super().__init__('foxglove_waypoints')

        self.declare_parameter('click_topic', '/clicked_point')
        self.declare_parameter('mission_topic', '/mapviz_waypoints')
        self.declare_parameter('draft_topic', '/waypoint_draft/markers')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('marker_scale', 0.5)

        def g(name):
            return self.get_parameter(name).value

        self.goal_frame = g('goal_frame')
        self.scale = float(g('marker_scale'))
        self.points = []        # list of Point, sudah di goal_frame

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.pub_mission = self.create_publisher(Marker, g('mission_topic'), FRESH)
        self.pub_draft = self.create_publisher(MarkerArray, g('draft_topic'), LATCHED)

        self.create_subscription(PointStamped, g('click_topic'), self._on_click, ANY_IN)
        self.create_subscription(Empty, '/waypoint_draft/undo', self._on_undo, ANY_IN)
        self.create_subscription(Empty, '/waypoint_draft/clear', self._on_clear, ANY_IN)
        self.create_subscription(Empty, '/waypoint_draft/send', self._on_send, ANY_IN)

        self._publish_draft()
        self.get_logger().info(
            f'foxglove_waypoints siap. Klik -> {g("click_topic")}, '
            f'kirim -> {g("mission_topic")} (frame {self.goal_frame}).')

    # ---------------------------------------------------------------- masukan

    def _on_click(self, msg: PointStamped):
        src = msg.header.frame_id
        if not src:
            self.get_logger().error('Titik klik tanpa frame_id -- diabaikan.')
            return

        if src == self.goal_frame:
            p = msg.point
        else:
            # Time() = transform terbaru yang ada di buffer. Tanpa timeout:
            # menunggu di dalam callback executor single-thread akan macet
            # karena TF tidak bisa masuk selama callback ini berjalan.
            try:
                tf = self.tf_buffer.lookup_transform(self.goal_frame, src, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().error(
                    f'Tidak bisa transform {src} -> {self.goal_frame}: {e}. '
                    'Titik diabaikan.')
                return
            p = transform_point(tf, msg.point)

        self.points.append(Point(x=float(p.x), y=float(p.y), z=0.0))
        self.get_logger().info(
            f'Titik {len(self.points)}: x={p.x:.2f} y={p.y:.2f} '
            f'({self.goal_frame}) -- klik datang di frame "{src}"')
        self._publish_draft()

    def _on_undo(self, _msg):
        if self.points:
            self.points.pop()
            self.get_logger().info(f'Titik terakhir dihapus, sisa {len(self.points)}.')
        self._publish_draft()

    def _on_clear(self, _msg):
        self.points = []
        self.get_logger().info(
            'Draf dikosongkan. Misi yang sedang jalan TIDAK dibatalkan '
            'sampai draf kosong ini dikirim.')
        self._publish_draft()

    def _on_send(self, _msg):
        m = Marker()
        m.header.frame_id = self.goal_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'foxglove_waypoints'
        m.type = Marker.POINTS
        m.action = Marker.ADD
        m.points = list(self.points)
        self.pub_mission.publish(m)

        if self.points:
            self.get_logger().info(
                f'Draf {len(self.points)} titik dikirim. Kirim sekali = rencana, '
                'kirim lagi dengan titik sama = berangkat.')
        else:
            self.get_logger().info('Draf kosong dikirim -- mapviz_mission membatalkan misi.')

    # ---------------------------------------------------------------- tampilan

    def _publish_draft(self):
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        clear = Marker()
        clear.header.frame_id = self.goal_frame
        clear.header.stamp = stamp
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        if self.points:
            dots = Marker()
            dots.header.frame_id = self.goal_frame
            dots.header.stamp = stamp
            dots.ns = 'draft'
            dots.id = 0
            dots.type = Marker.SPHERE_LIST
            dots.action = Marker.ADD
            dots.pose.orientation.w = 1.0
            dots.scale.x = dots.scale.y = dots.scale.z = self.scale
            dots.color.r, dots.color.g, dots.color.b, dots.color.a = 1.0, 0.6, 0.0, 1.0
            dots.points = list(self.points)
            arr.markers.append(dots)

        if len(self.points) >= 2:
            line = Marker()
            line.header.frame_id = self.goal_frame
            line.header.stamp = stamp
            line.ns = 'draft'
            line.id = 1
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = self.scale * 0.2
            line.color.r, line.color.g, line.color.b, line.color.a = 1.0, 0.6, 0.0, 0.8
            line.points = list(self.points)
            arr.markers.append(line)

        for i, p in enumerate(self.points):
            txt = Marker()
            txt.header.frame_id = self.goal_frame
            txt.header.stamp = stamp
            txt.ns = 'draft_label'
            txt.id = 100 + i
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = p.x
            txt.pose.position.y = p.y
            txt.pose.position.z = self.scale * 2.0
            txt.pose.orientation.w = 1.0
            txt.scale.z = self.scale * 2.0
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = str(i + 1)
            arr.markers.append(txt)

        self.pub_draft.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = FoxgloveWaypoints()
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