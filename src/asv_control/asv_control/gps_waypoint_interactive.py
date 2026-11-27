#!/usr/bin/env python3
# -----------------------------------------------------------------------------
#  gps_waypoint_interactive.py   --  versi Option A
#
#  Klik titik di RViz, kapal menuju ke sana, dan titiknya dicatat sebagai
#  lat/lon ke file YAML supaya misi yang sama bisa diulang persis.
#
#  APA YANG BERUBAH DARI VERSI VRX 1, DAN KENAPA
#  ---------------------------------------------
#  Versi lama menghitung sendiri konversi x,y <-> lat/lon memakai bidang
#  singgung lokal dengan datum yang di-hardcode dari lake.sdf
#  (-33.724223, 150.679736).
#
#  Di Option A itu SALAH, dan salahnya tidak kelihatan.
#
#  Sejak navsat_transform masuk, origin frame `map` bukan lagi datum dunia.
#  Dengan wait_for_datum: false, origin map adalah FIX GPS PERTAMA tiap run,
#  yaitu posisi kapal saat start -- sekitar 550 m dari datum dunia, dan
#  bergeser beberapa meter tiap kali simulasi dijalankan ulang.
#
#  Akibatnya kalau konversi dihitung sendiri: navigasinya tetap jalan,
#  karena goal dikirim dalam x,y frame map. Tapi lat/lon yang dicatat
#  meleset ratusan meter. Kesalahannya baru ketahuan saat kamu memakai
#  berkas itu untuk mengulang run -- yaitu saat paling mahal.
#
#  Jadi node ini TIDAK menghitung apa pun sendiri. Dia memakai dua service
#  milik navsat_transform:
#
#      /toLL    map (x,y,z)  ->  lat/lon      (saat mencatat klik)
#      /fromLL  lat/lon      ->  map (x,y,z)  (saat menggambar marker)
#
#  Keduanya selalu memakai datum yang sedang aktif, jadi tidak mungkin
#  berselisih dengan EKF. Dan inilah yang membuat pola "simpan dalam
#  lat/lon, konversi just-in-time" benar-benar berfungsi: origin map yang
#  bergeser antar run tidak jadi masalah, karena konversinya ikut bergeser.
#  Waypoint mendarat di titik dunia yang sama di tiap run, dan itu syarat
#  supaya beberapa run bisa dibandingkan.
#
#  CATATAN: /toLL hanya aman kalau navsat_transform berjalan dengan
#  use_local_cartesian: false. Dengan true, jalur itu memanggil UTMtoLL
#  dengan zona UTM kosong dan node-nya mati dengan "MGRS string too short".
#  Konfigurasi asv_localization sudah false.
#
#  WAJIB: jalankan dengan use_sim_time:=true. Kalau tidak, goal berstempel
#  jam dinding sementara pohon TF di jam simulasi, dan Nav2 membuang goal
#  dengan Extrapolation Error tanpa kapal bergerak sedikit pun.
#
#  DUA SUMBER KLIK, DUA ARAH KONVERSI
#  ----------------------------------
#  RViz, tool "Publish Point", Fixed Frame = map
#      -> /clicked_point berisi x,y frame map
#      -> node memanggil /toLL untuk mendapat lat/lon
#
#  mapviz, display point_click_publisher dengan output_frame = wgs84
#      -> /clicked_point berisi LAT/LON, bukan x,y
#      -> node memanggil /fromLL untuk mendapat x,y goal
#
#  Node mengenali keduanya dari header.frame_id, jadi kamu bisa berganti
#  alat tanpa mengubah apa pun. Konvensi swri: point.x = bujur,
#  point.y = lintang. Ada penjaga di bawah yang menolak kalau tertukar.
# -----------------------------------------------------------------------------

import os
import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import PointStamped, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from nav2_msgs.action import NavigateToPose
from robot_localization.srv import FromLL, ToLL


class GpsWaypointInteractive(Node):

    def __init__(self):
        super().__init__('gps_waypoint_interactive')

        self.declare_parameter('output_file', '')
        self.declare_parameter('goal_frame', 'map')
        self.declare_parameter('click_topic', '/clicked_point')
        # false = hanya mencatat, kapal tidak bergerak. Berguna saat menyusun
        # daftar waypoint dulu tanpa menjalankan misi.
        self.declare_parameter('send_on_click', True)
        self.declare_parameter('geo_frame', 'wgs84')
        self.declare_parameter('service_timeout', 10.0)

        self.goal_frame = self.get_parameter('goal_frame').value
        self.send_on_click = bool(self.get_parameter('send_on_click').value)
        self.geo_frame = self.get_parameter('geo_frame').value
        self.service_timeout = float(self.get_parameter('service_timeout').value)
        self.output_file = self.get_parameter('output_file').value or \
            os.path.expanduser('~/vrx_ws/gps_waypoints_logged.yaml')

        # tiap entri: dict(lat, lon, x, y). x,y cuma untuk marker, dan bisa
        # None sampai /fromLL menjawab.
        self.logged = []
        self.datum = None          # lat/lon origin map run ini, informatif

        self.cli_to = self.create_client(ToLL, '/toLL')
        self.cli_from = self.create_client(FromLL, '/fromLL')

        self.sub = self.create_subscription(
            PointStamped, self.get_parameter('click_topic').value,
            self.on_click, 10)
        self.pub_markers = self.create_publisher(MarkerArray, '~/clicked', 1)
        self.ac = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self._load_existing_log()

        # Tunggu navsat_transform, lalu tanyakan datum run ini.
        self.ready = False
        self.create_timer(1.0, self._check_services)

        self.get_logger().info(
            'Di RViz: Fixed Frame = map, tool "Publish Point", lalu klik.')
        if not self.send_on_click:
            self.get_logger().info(
                'send_on_click=false: klik hanya dicatat, kapal tidak bergerak.')
        self.get_logger().info(f'Catatan ditulis ke: {self.output_file}')

    # -------------------------------------------------------------- kesiapan
    def _check_services(self):
        if self.ready:
            return
        if not (self.cli_to.service_is_ready() and
                self.cli_from.service_is_ready()):
            self.get_logger().warn(
                'Menunggu service /toLL dan /fromLL dari navsat_transform. '
                'Pastikan asv_localization sudah jalan.',
                throttle_duration_sec=10.0)
            return

        self.ready = True
        self.get_logger().info('/toLL dan /fromLL siap.')

        # Datum run ini = lat/lon dari titik (0,0) frame map.
        req = ToLL.Request()
        req.map_point.x = 0.0
        req.map_point.y = 0.0
        req.map_point.z = 0.0
        self.cli_to.call_async(req).add_done_callback(self._on_datum)

        # Marker untuk waypoint yang dibaca dari berkas lama.
        for i, wp in enumerate(self.logged):
            if wp['x'] is None:
                self._resolve_map_xy(i)

    def _on_datum(self, fut):
        try:
            ll = fut.result().ll_point
        except Exception as e:
            self.get_logger().warn(f'Gagal menanyakan datum: {e}')
            return
        self.datum = (ll.latitude, ll.longitude)
        self.get_logger().info(
            f'Origin map run ini: lat={ll.latitude:.8f} lon={ll.longitude:.8f}. '
            'Nilai ini berbeda tiap run dan hanya dicatat sebagai keterangan; '
            'waypoint disimpan dalam lat/lon absolut.')

    # ------------------------------------------------------------------ berkas
    def _load_existing_log(self):
        if not os.path.exists(self.output_file):
            return
        try:
            with open(self.output_file, 'r') as f:
                data = yaml.safe_load(f) or {}
            for wp in data.get('waypoints', []):
                self.logged.append({'lat': float(wp['latitude']),
                                    'lon': float(wp['longitude']),
                                    'x': None, 'y': None})
            if self.logged:
                self.get_logger().info(
                    f'Melanjutkan catatan lama: {len(self.logged)} waypoint.')
        except Exception as e:
            self.get_logger().warn(f'Gagal membaca {self.output_file}: {e}')

    def _write_log(self):
        data = {
            'waypoints': [{'latitude': wp['lat'], 'longitude': wp['lon']}
                          for wp in self.logged],
        }
        if self.datum:
            # Keterangan saja. Waypoint di atas sudah lat/lon absolut dan
            # tidak bergantung pada nilai ini. JANGAN dipakai sebagai datum
            # untuk konversi manual -- pakai /fromLL.
            data['origin_map_saat_dicatat'] = {
                'latitude': float(self.datum[0]),
                'longitude': float(self.datum[1]),
                'catatan': 'informatif, berbeda tiap run, bukan untuk konversi',
            }
        tmp = self.output_file + '.tmp'
        try:
            with open(tmp, 'w') as f:
                yaml.safe_dump(data, f, sort_keys=False, default_flow_style=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.output_file)
        except Exception as e:
            self.get_logger().error(f'Gagal menulis {self.output_file}: {e}')

    # -------------------------------------------------------------------- klik
    def on_click(self, msg: PointStamped):
        frame = msg.header.frame_id

        if not self.ready:
            self.get_logger().error(
                'Service /toLL dan /fromLL belum siap, klik diabaikan. Titik '
                'ini TIDAK tercatat -- klik ulang setelah navsat_transform '
                'hidup.')
            return

        if frame == self.geo_frame:
            self._click_from_geo(msg)
        elif not frame or frame == self.goal_frame:
            self._click_from_map(msg)
        else:
            self.get_logger().warn(
                f'Klik datang di frame "{frame}", yang bukan '
                f'"{self.goal_frame}" (RViz) maupun "{self.geo_frame}" '
                '(mapviz). Di RViz ubah Fixed Frame jadi map; di mapviz ubah '
                'output_frame plugin point_click_publisher jadi wgs84.')

    # ------------------------------------------------- klik dari RViz (map)
    def _click_from_map(self, msg: PointStamped):
        x, y = msg.point.x, msg.point.y
        req = ToLL.Request()
        req.map_point.x = float(x)
        req.map_point.y = float(y)
        req.map_point.z = 0.0
        self.cli_to.call_async(req).add_done_callback(
            lambda fut, x=x, y=y: self._on_toll(fut, x, y))

    # ---------------------------------------------- klik dari mapviz (wgs84)
    def _click_from_geo(self, msg: PointStamped):
        # Konvensi swri_transform_util: x = bujur, y = lintang.
        lon, lat = msg.point.x, msg.point.y

        # Penjaga kalau konvensinya ternyata terbalik di versi yang kamu
        # pakai. Lintang di luar [-90, 90] itu mustahil, jadi kalau ini
        # menyala, tukar pembacaannya di dua baris di atas.
        if abs(lat) > 90.0 or abs(lon) > 180.0:
            self.get_logger().error(
                f'Klik wgs84 tidak masuk akal: lat={lat}, lon={lon}. '
                'Kemungkinan urutan x/y terbalik di versi mapviz-mu. '
                'Titik tidak dicatat.')
            return

        req = FromLL.Request()
        req.ll_point.latitude = float(lat)
        req.ll_point.longitude = float(lon)
        req.ll_point.altitude = 0.0
        self.cli_from.call_async(req).add_done_callback(
            lambda fut, la=lat, lo=lon: self._on_geo_click(fut, la, lo))

    def _on_geo_click(self, fut, lat, lon):
        try:
            p = fut.result().map_point
        except Exception as e:
            self.get_logger().error(f'/fromLL gagal: {e}. Titik tidak dicatat.')
            return

        self.logged.append({'lat': lat, 'lon': lon, 'x': p.x, 'y': p.y})
        self.get_logger().info(
            f'#{len(self.logged)-1}  lat={lat:.8f} lon={lon:.8f}  ->  '
            f'x={p.x:7.2f} y={p.y:7.2f}')

        self._write_log()
        self._publish_markers()

        if self.send_on_click:
            self._send(p.x, p.y)

    def _on_toll(self, fut, x, y):
        try:
            ll = fut.result().ll_point
        except Exception as e:
            self.get_logger().error(
                f'/toLL gagal: {e}. Titik tidak dicatat. Kalau node '
                'navsat_transform mati, periksa use_local_cartesian '
                '(harus false).')
            return

        self.logged.append({'lat': ll.latitude, 'lon': ll.longitude,
                            'x': float(x), 'y': float(y)})
        self.get_logger().info(
            f'#{len(self.logged)-1}  x={x:7.2f} y={y:7.2f}  ->  '
            f'lat={ll.latitude:.8f} lon={ll.longitude:.8f}')

        self._write_log()
        self._publish_markers()

        if self.send_on_click:
            self._send(x, y)

    # --------------------------------------------------------- lat/lon -> map
    def _resolve_map_xy(self, index):
        wp = self.logged[index]
        req = FromLL.Request()
        req.ll_point.latitude = wp['lat']
        req.ll_point.longitude = wp['lon']
        req.ll_point.altitude = 0.0
        self.cli_from.call_async(req).add_done_callback(
            lambda fut, i=index: self._on_fromll(fut, i))

    def _on_fromll(self, fut, index):
        try:
            p = fut.result().map_point
        except Exception as e:
            self.get_logger().warn(f'/fromLL gagal untuk #{index}: {e}')
            return
        self.logged[index]['x'] = p.x
        self.logged[index]['y'] = p.y
        self._publish_markers()

    # ----------------------------------------------------------------- action
    def _send(self, x, y):
        if not self.ac.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                'navigate_to_pose tidak tersedia. Nav2 sudah jalan?')
            return
        goal = NavigateToPose.Goal()
        p = PoseStamped()
        p.header.frame_id = self.goal_frame
        # Jam node ini. Dengan use_sim_time:=true ini jam simulasi, yang
        # sama dengan pohon TF. Tanpa itu, Nav2 membuang goal-nya.
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.w = 1.0
        goal.pose = p
        self.get_logger().info(f'Mengirim goal ke x={x:.2f} y={y:.2f}')
        self.ac.send_goal_async(goal).add_done_callback(self._on_response)

    def _on_response(self, fut):
        h = fut.result()
        if not h.accepted:
            self.get_logger().error('Goal ditolak Nav2.')
            return
        h.get_result_async().add_done_callback(
            lambda f: self.get_logger().info('Goal selesai.'))

    # ---------------------------------------------------------------- marker
    def _publish_markers(self):
        arr = MarkerArray()
        for i, wp in enumerate(self.logged):
            if wp['x'] is None:
                continue
            m = Marker()
            m.header.frame_id = self.goal_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'clicked_gps'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = wp['x']
            m.pose.position.y = wp['y']
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.6
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.6, 0.1, 0.9
            arr.markers.append(m)
        self.pub_markers.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = GpsWaypointInteractive()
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