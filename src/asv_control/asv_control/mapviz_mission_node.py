#!/usr/bin/env python3
# -----------------------------------------------------------------------------
#  mapviz_mission_node.py  --  misi multi-waypoint dari mapviz ke Nav2
#
#  Pelengkap gps_waypoint_interactive.py, bukan pengganti. Node itu menangani
#  SATU klik -> SATU goal. Node ini menangani SEKUMPULAN waypoint yang
#  direncanakan dulu, dilihat dulu, baru dijalankan.
#
#  ALUR PAKAI (semuanya di dalam jendela mapviz)
#  ---------------------------------------------
#    1. Centang plugin `draw_polygon`, lalu klik titik-titik waypoint:
#         klik kiri        : tambah titik
#         klik-tahan-geser : pindahkan titik
#         klik kanan       : hapus titik
#    2. Tekan **Publish** -> jalur dihitung lewat ComputePathThroughPoses,
#       digambar, ikon bernomor muncul. Kapal TIDAK bergerak.
#    3. Tekan **Publish** lagi (titik tidak diubah) -> kapal berangkat.
#    4. Batal: tekan **Clear** lalu **Publish**. Polygon kosong diartikan
#       sebagai perintah batal.
#    Kalau titik diubah lalu Publish, itu rencana baru dan navigasi yang
#    sedang jalan dibatalkan.
#
#  KENAPA TIDAK MENYIMPAN x,y FRAME map
#  ------------------------------------
#  Alasan yang sama persis dengan yang ada di header
#  gps_waypoint_interactive.py: dengan navsat_transform dan
#  wait_for_datum: false, origin frame `map` adalah fix GPS pertama tiap run.
#  Dia bergeser beberapa meter antar run.
#
#  Jadi kalau misi disimpan sebagai x,y, run berikutnya akan berlayar ke
#  titik dunia yang berbeda -- tanpa error, tanpa tanda apa pun. Padahal
#  mengulang misi yang identik adalah syarat supaya beberapa run bisa
#  dibandingkan.
#
#  Maka: Nav2 tetap diberi x,y frame map (itu yang dia mengerti), tapi yang
#  DISIMPAN ke berkas selalu lat/lon, dan konversinya dilakukan just-in-time
#  lewat /toLL dan /fromLL milik navsat_transform -- bukan dihitung sendiri.
#
#  DUA FRAME MASUKAN DARI draw_polygon
#  -----------------------------------
#  Kolom `frame` di panel plugin draw_polygon menentukan isi pesannya:
#
#    frame = map    -> polygon berisi x,y meter  -> /toLL   untuk dapat lat/lon
#    frame = wgs84  -> polygon berisi bujur,lintang -> /fromLL untuk dapat x,y
#
#  Keduanya didukung, dikenali dari header.frame_id, sama seperti di
#  gps_waypoint_interactive.py. Konvensi swri: point.x = bujur,
#  point.y = lintang. Ada penjaga di bawah kalau ternyata tertukar.
#
#  Catatan: frame = wgs84 menuntut swri_transform_util dengan origin yang
#  sudah diinisialisasi (initialize_origin.py). frame = map tidak.
#
#  WAJIB: jalankan dengan use_sim_time:=true. Alasannya sama dengan node
#  satunya -- tanpa itu goal berstempel jam dinding sementara pohon TF di
#  jam simulasi, dan Nav2 membuang goal dengan Extrapolation Error.
#
#  KONFIGURASI PLUGIN DI MAPVIZ
#  ----------------------------
#    draw_polygon : topic /mapviz_waypoints , frame map
#    marker       : topic /mission_markers           (ikon bernomor)
#    path         : topic /mission_plan              (rencana, beku)
#    path         : topic /plan                      (replan Nav2, hidup)
# -----------------------------------------------------------------------------

import math
import os

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

from nav2_msgs.action import ComputePathThroughPoses, NavigateThroughPoses
from robot_localization.srv import FromLL, ToLL


def yaw_to_quaternion(yaw: float) -> Quaternion:
    """Quaternion untuk rotasi yaw saja (kendaraan planar)."""
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw * 0.5), w=math.cos(yaw * 0.5))


# draw_polygon menerbitkan dengan durability TRANSIENT_LOCAL. Subscriber
# dengan QoS default (VOLATILE) tidak akan menerima apa pun, dan tidak ada
# error yang muncul -- cuma diam. QoS ini harus cocok.
LATCHED = QoSProfile(
    depth=1,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

FRESH = QoSProfile(
    depth=10,
    history=HistoryPolicy.KEEP_LAST,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)


class MapvizMission(Node):

    def __init__(self):
        super().__init__('mapviz_mission')

        self.declare_parameter('waypoint_topic', '/mapviz_waypoints')
        self.declare_parameter('preview_topic', '/mission_plan')
        self.declare_parameter('marker_topic', '/mission_markers')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('geo_frame', 'wgs84')
        self.declare_parameter('output_file', '')
        # Dua set titik dianggap sama kalau tiap titik bergeser kurang dari
        # ini (meter). Perlu toleransi karena float dari klik mouse tidak
        # dijamin identik bit-per-bit antar pesan.
        self.declare_parameter('match_tolerance', 0.30)
        self.declare_parameter('marker_scale', 0.5)

        self.goal_frame = self.get_parameter('goal_frame').value
        self.geo_frame = self.get_parameter('geo_frame').value
        self.tol = float(self.get_parameter('match_tolerance').value)
        self.mscale = float(self.get_parameter('marker_scale').value)
        self.output_file = self.get_parameter('output_file').value or \
            os.path.expanduser('~/vrx_ws/mapviz_mission_logged.yaml')

        # Rencana yang sedang dipegang.
        #   _planned : list of dict(x, y, lat, lon)
        self._planned = None
        self._nav_handle = None
        self._busy = False        # ada konversi/perencanaan sedang jalan

        self.cli_to = self.create_client(ToLL, '/toLL')
        self.cli_from = self.create_client(FromLL, '/fromLL')

        self.create_subscription(
            Marker,
            self.get_parameter('waypoint_topic').value,
            self._on_waypoints,
            FRESH)
        self.pub_path = self.create_publisher(
            Path, self.get_parameter('preview_topic').value, LATCHED)
        self.pub_markers = self.create_publisher(
            MarkerArray, self.get_parameter('marker_topic').value, LATCHED)

        self.ac_compute = ActionClient(
            self, ComputePathThroughPoses, 'compute_path_through_poses')
        self.ac_navigate = ActionClient(
            self, NavigateThroughPoses, 'navigate_through_poses')

        self.get_logger().info(
            'mapviz_mission siap. Di mapviz: centang draw_marker, klik '
            'waypoint, tekan Publish untuk merencanakan, Publish lagi untuk '
            'berangkat, Clear+Publish untuk batal.')
        self.get_logger().info(f'Misi dicatat ke: {self.output_file}')

    # ------------------------------------------------------------------ utils

    def _services_ready(self) -> bool:
        return self.cli_to.service_is_ready() and self.cli_from.service_is_ready()

    def _same(self, a, b) -> bool:
        """Bandingkan dua rencana lewat x,y-nya."""
        if a is None or b is None or len(a) != len(b):
            return False
        return all(
            math.hypot(p['x'] - q['x'], p['y'] - q['y']) < self.tol
            for p, q in zip(a, b))

    def _to_poses(self, wps):
        """dict(x,y) -> PoseStamped, yaw menghadap waypoint berikutnya."""
        poses = []
        n = len(wps)
        for i, wp in enumerate(wps):
            if i + 1 < n:
                yaw = math.atan2(wps[i + 1]['y'] - wp['y'],
                                 wps[i + 1]['x'] - wp['x'])
            elif i > 0:
                # Waypoint terakhir: pertahankan arah leg sebelumnya.
                yaw = math.atan2(wp['y'] - wps[i - 1]['y'],
                                 wp['x'] - wps[i - 1]['x'])
            else:
                # Satu waypoint saja: arah tidak bisa disimpulkan.
                yaw = 0.0

            p = PoseStamped()
            p.header.frame_id = self.goal_frame
            # Jam node ini. Dengan use_sim_time:=true ini jam simulasi, sama
            # dengan pohon TF. Tanpa itu Nav2 membuang goal-nya.
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x = float(wp['x'])
            p.pose.position.y = float(wp['y'])
            p.pose.orientation = yaw_to_quaternion(yaw)
            poses.append(p)
        return poses

    # -------------------------------------------------------------- konversi

    def _resolve(self, raw, frame, done):
        """Lengkapi tiap titik jadi dict(x, y, lat, lon), lalu panggil done().

        raw   : list of (a, b) mentah dari polygon
        frame : frame_id pesan, menentukan arti (a, b)
        """
        n = len(raw)
        out = [None] * n
        remaining = {'n': n}

        def finish():
            remaining['n'] -= 1
            if remaining['n'] > 0:
                return
            if any(w is None for w in out):
                self.get_logger().error(
                    'Sebagian titik gagal dikonversi. Misi dibatalkan supaya '
                    'tidak berlayar dengan daftar waypoint yang bolong.')
                self._busy = False
                return
            done(out)

        geo = (frame == self.geo_frame)

        for i, (a, b) in enumerate(raw):
            if geo:
                # Konvensi swri_transform_util: x = bujur, y = lintang.
                lon, lat = a, b
                if abs(lat) > 90.0 or abs(lon) > 180.0:
                    self.get_logger().error(
                        f'Titik #{i+1} tidak masuk akal sebagai wgs84: '
                        f'lat={lat}, lon={lon}. Kemungkinan urutan x/y '
                        'terbalik di versi mapviz-mu.')
                    finish()
                    continue
                req = FromLL.Request()
                req.ll_point.latitude = float(lat)
                req.ll_point.longitude = float(lon)
                req.ll_point.altitude = 0.0
                self.cli_from.call_async(req).add_done_callback(
                    lambda f, i=i, la=lat, lo=lon: self._got_from(f, i, la, lo,
                                                                  out, finish))
            else:
                x, y = a, b
                if not self._services_ready():
                    # Degradasi lunak: tetap bisa berlayar run ini, tapi
                    # misinya tidak akan bisa diulang persis nanti.
                    self.get_logger().warn(
                        '/toLL belum siap -- waypoint tidak dicatat sebagai '
                        'lat/lon. Misi ini TIDAK akan bisa diulang persis di '
                        'run berikutnya.')
                    out[i] = {'x': float(x), 'y': float(y),
                              'lat': None, 'lon': None}
                    finish()
                    continue
                req = ToLL.Request()
                req.map_point.x = float(x)
                req.map_point.y = float(y)
                req.map_point.z = 0.0
                self.cli_to.call_async(req).add_done_callback(
                    lambda f, i=i, x=x, y=y: self._got_to(f, i, x, y,
                                                          out, finish))

    def _got_from(self, fut, i, lat, lon, out, finish):
        try:
            p = fut.result().map_point
        except Exception as e:
            self.get_logger().error(f'/fromLL gagal untuk titik #{i+1}: {e}')
            finish()
            return
        out[i] = {'x': p.x, 'y': p.y, 'lat': lat, 'lon': lon}
        finish()

    def _got_to(self, fut, i, x, y, out, finish):
        try:
            ll = fut.result().ll_point
        except Exception as e:
            self.get_logger().error(
                f'/toLL gagal untuk titik #{i+1}: {e}. Kalau navsat_transform '
                'mati, periksa use_local_cartesian (harus false).')
            finish()
            return
        out[i] = {'x': float(x), 'y': float(y),
                  'lat': ll.latitude, 'lon': ll.longitude}
        finish()

    # ----------------------------------------------------------------- berkas

    def _write_log(self, wps):
        if any(w['lat'] is None for w in wps):
            self.get_logger().warn(
                'Ada waypoint tanpa lat/lon -- berkas misi tidak ditulis.')
            return
        data = {'waypoints': [{'latitude': w['lat'], 'longitude': w['lon']}
                              for w in wps]}
        tmp = self.output_file + '.tmp'
        try:
            with open(tmp, 'w') as f:
                yaml.safe_dump(data, f, sort_keys=False, default_flow_style=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.output_file)
            self.get_logger().info(
                f'{len(wps)} waypoint dicatat sebagai lat/lon ke '
                f'{self.output_file}')
        except Exception as e:
            self.get_logger().error(f'Gagal menulis {self.output_file}: {e}')

    # ----------------------------------------------------------------- visual

    def _publish_markers(self, wps):
        arr = MarkerArray()
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        arr.markers.append(wipe)

        now = self.get_clock().now().to_msg()
        s = self.mscale
        for i, wp in enumerate(wps):
            dot = Marker()
            dot.header.frame_id = self.goal_frame
            dot.header.stamp = now
            dot.ns = 'mission_wp'
            dot.id = i
            dot.type = Marker.SPHERE
            dot.action = Marker.ADD
            dot.pose.position.x = float(wp['x'])
            dot.pose.position.y = float(wp['y'])
            dot.pose.orientation.w = 1.0
            dot.scale.x = dot.scale.y = dot.scale.z = s
            dot.color.r, dot.color.g, dot.color.b, dot.color.a = \
                0.1, 0.8, 1.0, 0.95
            arr.markers.append(dot)

            label = Marker()
            label.header.frame_id = self.goal_frame
            label.header.stamp = now
            label.ns = 'mission_wp_label'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD
            label.pose.position.x = float(wp['x'])
            label.pose.position.y = float(wp['y']) + 1.8 * s
            label.pose.orientation.w = 1.0
            label.scale.z = 2.0 * s
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = str(i + 1)
            arr.markers.append(label)

        self.pub_markers.publish(arr)

    def _clear_visuals(self):
        empty = Path()
        empty.header.frame_id = self.goal_frame
        empty.header.stamp = self.get_clock().now().to_msg()
        self.pub_path.publish(empty)

        arr = MarkerArray()
        wipe = Marker()
        wipe.action = Marker.DELETEALL
        arr.markers.append(wipe)
        self.pub_markers.publish(arr)

    # -------------------------------------------------------------- callback

    def _on_waypoints(self, msg: Marker):
        raw = [(p.x, p.y) for p in msg.points]
        frame = msg.header.frame_id

        # Kalau marker_type diset "Closed Polygon", plugin mengulang titik
        # pertama di akhir. Buang duplikatnya supaya tidak jadi waypoint hantu
        # yang menyuruh kapal kembali ke titik awal.
        if len(raw) > 2 and raw[0] == raw[-1]:
            raw = raw[:-1]

        # draw_marker menerbitkan action=DELETE tanpa titik waktu kamu tekan
        # Clear lalu Publish. Itu gerakan membatalkan kita.
        if msg.action == Marker.DELETE or not raw:
            self.get_logger().info('Perintah batal diterima.')
            self._cancel()
            self._planned = None
            self._busy = False
            self._clear_visuals()
            return

        if self._busy:
            self.get_logger().warn('Masih memproses rencana sebelumnya, '
                                   'tekan diabaikan.')
            return

        if frame not in (self.goal_frame, self.geo_frame, ''):
            self.get_logger().error(
                f'Polygon datang di frame "{frame}", bukan "{self.goal_frame}" '
                f'maupun "{self.geo_frame}". Perbaiki kolom frame di panel '
                'draw_polygon. Misi diabaikan.')
            return

        if frame == self.geo_frame and not self._services_ready():
            self.get_logger().error(
                'Polygon dalam wgs84 tapi /fromLL belum siap. Pastikan '
                'asv_localization sudah jalan. Misi diabaikan.')
            return

        self._busy = True
        self._resolve(raw, frame, self._after_resolve)

    def _after_resolve(self, wps):
        # Titik sama dengan rencana yang dipegang -> tekan kedua -> berangkat.
        if self._same(wps, self._planned):
            self._busy = False
            if self._nav_handle is not None:
                self.get_logger().info(
                    'Sudah berlayar pada rencana ini -- tekan diabaikan.')
                return
            self._navigate()
            return

        # Rencana baru.
        if self._nav_handle is not None:
            self.get_logger().info('Waypoint berubah -- navigasi lama dibatalkan.')
            self._cancel()
        self._plan(wps)

    # ------------------------------------------------------------ perencanaan

    def _plan(self, wps):
        if not self.ac_compute.wait_for_server(timeout_sec=3.0):
            self.get_logger().error(
                'Action compute_path_through_poses tidak tersedia. Nav2 jalan?')
            self._busy = False
            return

        self._publish_markers(wps)

        goal = ComputePathThroughPoses.Goal()
        goal.goals = self._to_poses(wps)
        goal.use_start = False      # pakai posisi kapal sekarang sebagai awal

        self.get_logger().info(f'Merencanakan jalur lewat {len(wps)} waypoint...')
        self.ac_compute.send_goal_async(goal).add_done_callback(
            lambda f: self._plan_accepted(f, wps))

    def _plan_accepted(self, fut, wps):
        h = fut.result()
        if not h.accepted:
            self.get_logger().error('Permintaan perencanaan ditolak planner.')
            self._busy = False
            return
        h.get_result_async().add_done_callback(
            lambda f: self._plan_done(f, wps))

    def _plan_done(self, fut, wps):
        self._busy = False
        try:
            path = fut.result().result.path
        except Exception as e:
            self.get_logger().error(f'Perencanaan gagal: {e}')
            return

        if not path.poses:
            self.get_logger().error(
                'Planner mengembalikan jalur kosong. Waypoint mungkin di '
                'daratan, di luar costmap, atau tidak terjangkau.')
            return

        self.pub_path.publish(path)
        self._planned = wps
        self._write_log(wps)
        self.get_logger().info(
            f'Rencana siap ({len(path.poses)} titik jalur). '
            'Tekan Publish sekali lagi untuk berangkat.')

    # -------------------------------------------------------------- navigasi

    def _navigate(self):
        if not self.ac_navigate.wait_for_server(timeout_sec=3.0):
            self.get_logger().error(
                'Action navigate_through_poses tidak tersedia. Nav2 jalan?')
            return
        goal = NavigateThroughPoses.Goal()
        goal.poses = self._to_poses(self._planned)
        self.get_logger().info('Berangkat.')
        self.ac_navigate.send_goal_async(goal).add_done_callback(
            self._nav_accepted)

    def _nav_accepted(self, fut):
        h = fut.result()
        if not h.accepted:
            self.get_logger().error('Goal navigasi ditolak Nav2.')
            return
        self._nav_handle = h
        h.get_result_async().add_done_callback(self._nav_done)

    def _nav_done(self, fut):
        self._nav_handle = None
        self.get_logger().info('Navigasi selesai.')

    def _cancel(self):
        if self._nav_handle is not None:
            self._nav_handle.cancel_goal_async()
            self._nav_handle = None


def main(args=None):
    rclpy.init(args=args)
    node = MapvizMission()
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