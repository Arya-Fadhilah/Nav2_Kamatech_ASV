#!/usr/bin/env python3
"""
jembatan_hil.py — menyeberangkan beberapa topic ROS 2 antara dua mesin lewat
SATU koneksi TCP.

Kenapa begini, bukan DDS biasa:
    WSL2 di Windows 10 berada di balik NAT. Laptop bisa menghubungi keluar,
    tapi Jetson tidak bisa menghubungi masuk, dan discovery multicast DDS tidak
    menyeberangi batas itu. Jadi arah koneksinya dibalik:

        Jetson = server (listen)
        Laptop = client (connect)

    Begitu koneksi terbentuk, data mengalir dua arah di socket yang sama.
    Tidak perlu portproxy, discovery server, atau ubahan di sisi Windows.

Pesan diserialisasi dengan serializer bawaan ROS (rclpy.serialization), jadi
tidak ada pemetaan field manual dan tidak ada presisi yang hilang — isi pesan
yang keluar identik dengan yang masuk.

Pemakaian:

    # di Jetson, di dalam container (sudah --network host)
    python3 jembatan_hil.py --mode server --port 5600

    # di laptop (WSL2), ganti IP-nya dengan IP LAN Jetson
    python3 jembatan_hil.py --mode client --host 192.168.1.50 --port 5600

Topic yang diseberangkan diatur di TABEL_TOPIC di bawah. Kolom arah menentukan
sisi mana yang menerbitkan dan sisi mana yang berlangganan, jadi satu berkas ini
dipakai di dua mesin tanpa diubah.

Catatan waktu simulasi: jembatan ini sengaja memakai jam dinding (use_sim_time
false) supaya dia tidak ikut berhenti kalau /clock macet. Node lain di Jetson
yang perlu jam simulasi dijalankan dengan use_sim_time:=true seperti biasa.
"""

import argparse
import socket
import struct
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message

# ---------------------------------------------------------------------------
# Topic yang diseberangkan.
#
#   (nama topic, tipe pesan, arah)
#
# Arah "laptop->jetson" berarti: laptop berlangganan topic itu dari simulasi
# dan mengirimnya; Jetson menerbitkannya kembali secara lokal.
#
# SESUAIKAN tipe /thrust/effort dengan tipe yang betul dipakai
# cmd_vel_to_effort nanti.
# ---------------------------------------------------------------------------
TABEL_TOPIC = [
    ("/clock",         "rosgraph_msgs/msg/Clock",       "laptop->jetson"),
    ("/gps/fix",       "sensor_msgs/msg/NavSatFix",     "laptop->jetson"),
    ("/imu/data",      "sensor_msgs/msg/Imu",           "laptop->jetson"),
    ("/thrust/effort", "std_msgs/msg/Float32MultiArray", "jetson->laptop"),
]

# indeks topic (1 byte) + panjang payload (4 byte, big endian)
HEADER = struct.Struct("!BI")
BATAS_PAYLOAD = 4 * 1024 * 1024  # penjaga kalau stream rusak


class Tautan:
    """Pembungkus socket yang aman dipakai dari beberapa thread."""

    def __init__(self):
        self._sock = None
        self._lock_ganti = threading.Lock()
        self.lock_kirim = threading.Lock()

    def pasang(self, sock):
        with self._lock_ganti:
            self._sock = sock

    def ambil(self):
        with self._lock_ganti:
            return self._sock

    def putus(self):
        with self._lock_ganti:
            s, self._sock = self._sock, None
        if s is not None:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                s.close()
            except OSError:
                pass


class JembatanHil(Node):
    def __init__(self, sisi: str, tautan: Tautan):
        super().__init__("jembatan_hil")
        self.sisi = sisi
        self.tautan = tautan
        self.kelas_pesan = []
        self.penerbit = {}
        self.jml_kirim = 0
        self.jml_terima = 0

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )

        for idx, (topic, tipe_str, arah) in enumerate(TABEL_TOPIC):
            kelas = get_message(tipe_str)
            self.kelas_pesan.append(kelas)
            pengirim = arah.split("->")[0]

            if pengirim == self.sisi:
                self.create_subscription(
                    kelas, topic,
                    lambda msg, i=idx: self._kirim(i, msg),
                    qos,
                )
                self.get_logger().info(f"kirim   {topic}  ({tipe_str})")
            else:
                self.penerbit[idx] = self.create_publisher(kelas, topic, qos)
                self.get_logger().info(f"terima  {topic}  ({tipe_str})")

        self.create_timer(5.0, self._lapor)

    def _lapor(self):
        status = "tersambung" if self.tautan.ambil() else "menunggu tautan"
        self.get_logger().info(
            f"{status} | terkirim {self.jml_kirim} | diterima {self.jml_terima}"
        )

    def _kirim(self, idx: int, msg):
        sock = self.tautan.ambil()
        if sock is None:
            return
        data = serialize_message(msg)
        paket = HEADER.pack(idx, len(data)) + data
        try:
            with self.tautan.lock_kirim:
                sock.sendall(paket)
            self.jml_kirim += 1
        except OSError as e:
            self.get_logger().warn(f"gagal mengirim, tautan ditutup: {e}")
            self.tautan.putus()

    def terbitkan(self, idx: int, data: bytes):
        penerbit = self.penerbit.get(idx)
        if penerbit is None:
            return  # topic ini bukan tanggung jawab sisi ini
        try:
            penerbit.publish(deserialize_message(data, self.kelas_pesan[idx]))
            self.jml_terima += 1
        except Exception as e:  # pesan rusak jangan menjatuhkan node
            self.get_logger().warn(f"gagal membongkar pesan: {e}")


def baca_pas(sock, n: int) -> bytes:
    """Baca tepat n byte, atau kembalikan b'' kalau tautan tertutup."""
    potongan = bytearray()
    while len(potongan) < n:
        bagian = sock.recv(n - len(potongan))
        if not bagian:
            return b""
        potongan.extend(bagian)
    return bytes(potongan)


def layani(sock, node: JembatanHil):
    """Baca paket dari socket sampai tautan tertutup."""
    while True:
        kepala = baca_pas(sock, HEADER.size)
        if not kepala:
            return
        idx, panjang = HEADER.unpack(kepala)
        if panjang > BATAS_PAYLOAD or idx >= len(TABEL_TOPIC):
            node.get_logger().error("stream tidak sinkron, tautan diputus")
            return
        data = baca_pas(sock, panjang)
        if not data and panjang:
            return
        node.terbitkan(idx, data)


def jalan_server(node: JembatanHil, tautan: Tautan, port: int):
    pendengar = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    pendengar.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    pendengar.bind(("0.0.0.0", port))
    pendengar.listen(1)
    node.get_logger().info(f"menunggu sambungan di port {port}")

    while rclpy.ok():
        try:
            sock, alamat = pendengar.accept()
        except OSError:
            return
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        node.get_logger().info(f"tersambung dari {alamat[0]}")
        tautan.pasang(sock)
        try:
            layani(sock, node)
        finally:
            tautan.putus()
            node.get_logger().warn("tautan terputus, menunggu sambungan baru")


def jalan_client(node: JembatanHil, tautan: Tautan, host: str, port: int):
    while rclpy.ok():
        try:
            sock = socket.create_connection((host, port), timeout=5.0)
        except OSError as e:
            node.get_logger().warn(f"gagal menyambung ke {host}:{port} ({e})")
            time.sleep(2.0)
            continue
        sock.settimeout(None)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        node.get_logger().info(f"tersambung ke {host}:{port}")
        tautan.pasang(sock)
        try:
            layani(sock, node)
        finally:
            tautan.putus()
            node.get_logger().warn("tautan terputus, mencoba lagi")
            time.sleep(2.0)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=["server", "client"], required=True,
                   help="server di Jetson, client di laptop")
    p.add_argument("--host", default="127.0.0.1",
                   help="IP Jetson, hanya untuk --mode client")
    p.add_argument("--port", type=int, default=5600)
    argumen, sisa = p.parse_known_args()

    rclpy.init(args=sisa)
    sisi = "jetson" if argumen.mode == "server" else "laptop"
    tautan = Tautan()
    node = JembatanHil(sisi, tautan)

    if argumen.mode == "server":
        sasaran = jalan_server
        args = (node, tautan, argumen.port)
    else:
        sasaran = jalan_client
        args = (node, tautan, argumen.host, argumen.port)

    thread = threading.Thread(target=sasaran, args=args, daemon=True)
    thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        tautan.putus()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()