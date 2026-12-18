#!/usr/bin/env python3
"""
thrust_allocator -- sisi KAPAL dari rantai aktuasi.

    /cmd_vel (Twist)
      -> batas kecepatan -> batas percepatan
      -> TAHAP 1  dinamika balik   (u, r) -> (X, N)
      -> TAHAP 2  alokasi          (X, N) -> (T_kiri, T_kanan)
      -> TAHAP 3  inversi propeler (T)    -> effort [-1, 1]
      -> /asv/thrusters/{left,right}/effort   (Float64)
      -> [opsional] UDP atau serial ke pengendali bawah

BATASNYA EFFORT, dan itu disengaja: effort adalah antarmuka FISIK yang
sungguhan menyeberang ke Raspi. Jadi node ini mengerjakan hal yang persis
sama di simulasi maupun di kapal asli, dan yang berbeda cuma siapa yang
menerima effort-nya:

  simulasi  -> asv_hardware, yang MENSIMULASIKAN ESC, motor, propeler,
               dan air  (effort -> PWM -> newton -> Gazebo)
  hardware  -> pengendali bawah, tempat benda-benda itu betulan ada:
               Arduino lewat serial, atau Raspi lewat UDP

Sekalian ini memenuhi keputusan arsitektur nomor 8: effort terbit sebagai
topic ROS (masuk bag .mcap, bisa diplot) sekaligus dikirim lewat tautan
ke pengendali bawah.

PILIHAN TAUTAN ada di parameter `link`, dan formatnya SAMA untuk keduanya:
"L+0.500R-0.250\n". Jadi berganti dari Raspi ke Arduino tidak mengubah
satu pun pengurai, baik di sini, di firmware, maupun di backend serial
asv_hardware.

AKIBAT YANG DISENGAJA: kurva aktuator sekarang ada di DUA tempat -- di
sini untuk inversinya, dan di asv_hardware untuk simulasinya. Kalau
keduanya disetel sama, simulasi bersikap seolah model aktuatornya
sempurna. Kalau sengaja dibedakan (misal di sini 2.0 yang kamu percayai,
di sana 1.2 dari datasheet), kamu bisa MENGUKUR seberapa besar pengaruh
kesalahan model aktuator terhadap XTE. Itu pertanyaan yang tidak bisa
ditanyakan kalau keduanya satu fungsi. Tapi perbedaan yang TIDAK disengaja
adalah bug -- catat nilainya di berkas kondisi tiap run.

NODE INI WAJIB HIDUP. Tanpa dia asv_hardware tidak menerima perintah apa
pun, watchdog-nya menyala, dan thrust jatuh ke netral.

JANGAN menerbitkan ke /wamv/thrusters/*/thrust. Topic itu KELUARAN
asv_hardware di mode gz_topic.

-------------------------------------------------------------------------
MODEL (Fossen, manuver 3-DOF, bentuk keadaan tunak)

  TAHAP 1.  tau = D(nu)*nu

      X = xU*u + xUU*u|u|        gaya surge   (N)
      N = nR*r + nRR*r|r|        momen yaw    (N.m)

  Bentuk kuadratik PENUH, bukan dilinearkan. Versi lama memakai
  F = k_surge*u dengan k_surge = 8.0, yaitu tali busur lewat titik asal
  yang dipasang di u = 1 m/s; di kecepatan kerja 0,6 m/s itu meleset
  sekitar 40% ke atas. 8.0 juga BUKAN turunan hidrodinamik -- jangan
  menyebutnya koefisien drag di naskah.

  TAHAP 2.  Matriks konfigurasi dua thruster sejajar, jarak B:

      [ X ]   [  1      1   ] [ T_kiri  ]
      [ N ] = [ -B/2  +B/2  ] [ T_kanan ]

  Bujur sangkar, jadi dibalik langsung:

      T_kiri  = X/2 - N/B        T_kanan = X/2 + N/B

  PRIORITAS SATURASI: kalau permintaan melebihi kemampuan thruster, yang
  dikorbankan SURGE, bukan momen. Gagal berbelok menggeser lintasan;
  melaju lebih pelan cuma memperpanjang durasi.

  TAHAP 3.  T -> effort, inversi kurva propeler:

      e = sign(T) * (|T| / T_maks)^(1/thrust_exponent)

  Maju dan mundur punya batas sendiri karena propeler kurang efisien saat
  mundur (datasheet U1: 2,70 kg maju lawan 2,00 kg mundur pada 24 V).

-------------------------------------------------------------------------
YANG SENGAJA TIDAK DIMODELKAN
  - M*nu_dot (percepatan, termasuk massa tambah). Di kapal ini besarnya
    SEBANDING dengan suku drag pada kecepatan kerja, jadi terasa setiap
    kali kapal mulai bergerak atau mulai berbelok.
  - C(nu)*nu (Coriolis), muncul saat berbelok sambil maju.
  - Sway. ASV ini underactuated: perintah vy diabaikan, memang tidak bisa.

KEEMPAT KOEFISIEN REDAMAN MASIH PLACEHOLDER. Belum satu pun diukur dari
KAMATECH. Jangan menebak penggantinya -- dapatkan dari uji coast-down
(matikan thrust, rekam kurva perlambatan, fit dua parameternya).

PERINGATAN MEMBACA HASIL SIMULASI: koefisien di sini sama persis dengan
yang dipakai plugin SimpleHydrodynamics yang menggerakkan kapal. Jadi di
simulasi inversinya eksak secara aljabar dan kecepatan tunak akan cocok
dengan perintah hampir sempurna. Itu artefak model yang membalik dirinya
sendiri, BUKAN bukti pendekatannya bekerja di air.
"""
import socket
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64


def rate_limit(current, target, max_rate, dt):
    if max_rate <= 0.0 or dt <= 0.0:
        return target
    step = max_rate * dt
    delta = target - current
    if delta > step:
        return current + step
    if delta < -step:
        return current - step
    return target


class ThrustAllocator(Node):
    def __init__(self):
        super().__init__('thrust_allocator')

        # --- mode ---
        # "inverse_dynamics" (default): rantai Fossen di atas.
        # "normalized": jalur lama (e = v/max_speed, lalu T = Tmaks*|e|^n),
        #   dinyatakan ulang sebagai gaya supaya antarmukanya tetap sama.
        #   Disediakan untuk pembanding, bukan untuk dipakai diam-diam.
        self.declare_parameter('allocation_mode', 'inverse_dynamics')

        # --- koefisien redaman, notasi SNAME/Fossen ---
        # HARUS sama dengan plugin SimpleHydrodynamics di asv.urdf.xacro.
        self.declare_parameter('xU', 2.0)     # N per (m/s)
        self.declare_parameter('xUU', 6.0)    # N per (m/s)^2
        self.declare_parameter('nR', 2.0)     # N.m per (rad/s)
        self.declare_parameter('nRR', 3.0)    # N.m per (rad/s)^2

        # --- geometri ---
        self.declare_parameter('beam', 0.35)  # jarak antar lambung, dari CAD

        # --- batas manuver KAPAL (pindah ke sini dari asv_hardware) ---
        self.declare_parameter('max_linear_vel', 0.6)
        self.declare_parameter('min_linear_vel', -0.3)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('max_linear_accel', 0.5)
        self.declare_parameter('max_angular_accel', 1.0)

        # --- batas thrust: dipakai untuk PRIORITAS SATURASI ---
        # Harus sama dengan max_thrust/min_thrust di asv_ros2_control.xacro
        # dan max_thrust_cmd/min_thrust_cmd di asv.urdf.xacro. Tiga tempat,
        # satu nilai. Ini harga dari pemisahan kapal dan aktuator, dan
        # sengaja dibiarkan terlihat daripada disembunyikan.
        self.declare_parameter('max_thrust', 11.8)
        self.declare_parameter('min_thrust', -7.8)

        # Hanya dipakai kalau allocation_mode = "normalized".
        self.declare_parameter('max_speed', 2.72)
        self.declare_parameter('max_yaw_rate', 1.285)
        self.declare_parameter('thrust_exponent', 1.2)

        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('rate', 50.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')

        # Keluaran utama: effort ternormalisasi.
        self.declare_parameter('left_effort_topic',  '/asv/thrusters/left/effort')
        self.declare_parameter('right_effort_topic', '/asv/thrusters/right/effort')

        # Keluaran diagnostik: gaya yang DIMINTA, sebelum inversi propeler.
        # Bukan jalur perintah; berguna untuk bag dan untuk memisahkan
        # "allocator minta berapa" dari "aktuator mengeluarkan berapa".
        self.declare_parameter('publish_thrust', True)
        self.declare_parameter('left_thrust_topic',  '/asv/thrust_cmd/left')
        self.declare_parameter('right_thrust_topic', '/asv/thrust_cmd/right')

        # Pengantaran ke pengendali bawah. 'none' secara default: mengirim
        # ke penerima yang tidak ada cuma menambah paket hilang tanpa gejala.
        #
        #   none    simulasi. asv_hardware yang mengonsumsi topic effort.
        #   serial  Arduino lewat USB. Satu kabel, tanpa jaringan.
        #   udp     Raspi lewat jaringan kapal. UDP, bukan TCP: effort itu
        #           aliran di mana hanya yang terbaru berarti, dan paket
        #           hilang aman karena watchdog di driver.
        self.declare_parameter('link', 'serial')
        self.declare_parameter('udp_host', '192.168.1.10')
        self.declare_parameter('udp_port', 9000)
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('serial_baud', 115200)

        # Membuka port serial me-reset papan Arduino lewat jalur DTR, jadi
        # papan masuk bootloader lalu arming 3 detik, dan paket di rentang
        # itu hilang. Jeda ini menunggunya. Nol untuk papan tanpa auto-reset
        # (STM32) atau kalau firmware sudah jalan sebelum node ini start.
        self.declare_parameter('serial_settle', 5.0)

        # Kompatibilitas berkas konfigurasi lama.
        self.declare_parameter('udp_enabled', False)

        g = lambda n: self.get_parameter(n).value
        self.mode = g('allocation_mode')
        if self.mode not in ('inverse_dynamics', 'normalized'):
            raise ValueError(
                f"allocation_mode '{self.mode}' tidak dikenal. "
                "Pakai 'inverse_dynamics' atau 'normalized'.")

        self.xU, self.xUU = g('xU'), g('xUU')
        self.nR, self.nRR = g('nR'), g('nRR')
        self.beam = g('beam')
        self.v_hi, self.v_lo = g('max_linear_vel'), g('min_linear_vel')
        self.w_lim = g('max_angular_vel')
        self.a_lin, self.a_ang = g('max_linear_accel'), g('max_angular_accel')
        self.T_hi, self.T_lo = g('max_thrust'), g('min_thrust')
        self.max_speed, self.max_yaw_rate = g('max_speed'), g('max_yaw_rate')
        self.n_exp = g('thrust_exponent')
        self.timeout = g('cmd_timeout')
        self.dt_nom = 1.0 / g('rate')

        if self.beam <= 0.0:
            raise ValueError('beam harus > 0')
        if self.T_hi <= 0.0 or self.T_lo >= 0.0:
            raise ValueError('max_thrust harus > 0 dan min_thrust harus < 0')
        if self.mode == 'normalized' and (
                self.max_speed <= 0.0 or self.max_yaw_rate <= 0.0
                or self.n_exp <= 0.0):
            raise ValueError(
                'mode normalized butuh max_speed, max_yaw_rate dan '
                'thrust_exponent yang positif')

        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.applied_vx = 0.0
        self.applied_wz = 0.0
        self.last_cmd = None
        self.warned_vy = False

        self.pub_l = self.create_publisher(Float64, g('left_effort_topic'), 10)
        self.pub_r = self.create_publisher(Float64, g('right_effort_topic'), 10)

        self.publish_thrust = g('publish_thrust')
        self.pub_tl = self.pub_tr = None
        if self.publish_thrust:
            self.pub_tl = self.create_publisher(Float64, g('left_thrust_topic'), 10)
            self.pub_tr = self.create_publisher(Float64, g('right_thrust_topic'), 10)

        self.sock = None
        self.udp_addr = None
        self.ser = None
        self.link = g('link')

        if g('udp_enabled') and self.link == 'none':
            self.link = 'udp'
            self.get_logger().warn(
                "udp_enabled sudah diganti parameter link. Untuk sekarang "
                "dibaca sebagai link='udp'; perbarui berkas konfigurasimu.")

        if self.link not in ('none', 'udp', 'serial'):
            raise ValueError(
                f"link '{self.link}' tidak dikenal. "
                "Pakai 'none', 'udp' atau 'serial'.")

        if self.link == 'udp':
            self.udp_addr = (g('udp_host'), int(g('udp_port')))
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            self.get_logger().info(
                f"Mengirim effort ke {self.udp_addr[0]}:{self.udp_addr[1]} (UDP)")

        elif self.link == 'serial':
            # Diimpor di sini, bukan di puncak berkas, supaya jalur simulasi
            # tetap jalan di mesin yang tidak punya pyserial terpasang.
            import serial
            dev, baud = g('serial_port'), int(g('serial_baud'))
            # write_timeout=0 membuat write tidak pernah memblokir. Timer ini
            # 50 Hz, dan satu write yang menggantung menelat seluruh siklus.
            # Pada 14 byte per paket, 50 Hz cuma memakai 6% dari 115200 baud,
            # jadi buffer penuh seharusnya tidak pernah terjadi -- penanganan
            # di send_link() itu jaring pengaman, bukan jalur normal.
            self.ser = serial.Serial(dev, baud, timeout=0.2, write_timeout=0)
            settle = float(g('serial_settle'))
            if settle > 0.0:
                self.get_logger().info(
                    f"{dev} terbuka, menunggu {settle:.1f} s papan selesai arming")
                time.sleep(settle)
            self.get_logger().info(
                f"Mengirim effort ke {dev} @ {baud} 8-N-1 (serial)")
            self.get_logger().warn(
                "Watchdog di sisi ini TIDAK menggantikan watchdog firmware. "
                "Skenario bahayanya node ini berhenti bicara, dan saat itu "
                "hanya firmware yang bisa menetralkan thruster.")

        self.create_subscription(Twist, g('cmd_vel_topic'), self.on_cmd, 10)
        self.create_timer(self.dt_nom, self.tick)

        self.get_logger().info(
            f"thrust_allocator aktif | mode={self.mode} | "
            f"xU={self.xU} xUU={self.xUU} nR={self.nR} nRR={self.nRR} | "
            f"beam={self.beam} m | thrust [{self.T_lo}, {self.T_hi}] N")
        self.get_logger().info(
            f"  {g('cmd_vel_topic')} -> {g('left_effort_topic')} , "
            f"{g('right_effort_topic')} (effort [-1, 1])")
        if self.mode == 'inverse_dynamics':
            self.get_logger().warn(
                'Koefisien redaman masih PLACEHOLDER, belum diukur dari '
                'KAMATECH. Kecepatan yang diperintahkan belum tentu tercapai '
                'di kapal sungguhan.')

    # ------------------------------------------------------------------
    def on_cmd(self, msg: Twist):
        self.cmd_vx = msg.linear.x
        self.cmd_wz = msg.angular.z
        self.last_cmd = self.get_clock().now()
        if abs(msg.linear.y) > 1e-6 and not self.warned_vy:
            self.get_logger().warn(
                'cmd_vel memuat linear.y dan diabaikan. ASV dua thruster '
                'tidak bisa bergerak menyamping (underactuated). Pastikan '
                'controller Nav2 dikonfigurasi differential, bukan omni.')
            self.warned_vy = True

    def inverse_dynamics(self, u, r):
        """TAHAP 1: (u, r) -> (X, N), keadaan tunak."""
        X = self.xU * u + self.xUU * u * abs(u)
        N = self.nR * r + self.nRR * r * abs(r)
        return X, N

    def normalized_to_effort(self, u, r):
        """Jalur LAMA: mixing langsung di ruang effort. Untuk pembanding."""
        e_surge = u / self.max_speed
        e_yaw = r / self.max_yaw_rate
        out = []
        for e in (e_surge - e_yaw, e_surge + e_yaw):
            e = max(-1.0, min(1.0, e))
            out.append(e)
        return out[0], out[1]

    def thrust_to_effort(self, T):
        """TAHAP 3: gaya (N) -> effort [-1, 1]. Inversi kurva propeler."""
        if T == 0.0:
            return 0.0
        if T > 0.0:
            return min(1.0, T / self.T_hi) ** (1.0 / self.n_exp)
        return -(min(1.0, -T / abs(self.T_lo)) ** (1.0 / self.n_exp))

    def allocate(self, X, N):
        """TAHAP 2: (X, N) -> (T_kiri, T_kanan), momen diprioritaskan."""
        n_max = (self.T_hi - self.T_lo) * self.beam / 2.0
        N = max(-n_max, min(n_max, N))
        # Setelah N diklem, selalu ada jendela X yang menjaga kedua sisi
        # di dalam batas thrust.
        nb = abs(N) / self.beam
        X = max(2.0 * (self.T_lo + nb), min(2.0 * (self.T_hi - nb), X))
        return X / 2.0 - N / self.beam, X / 2.0 + N / self.beam

    # ------------------------------------------------------------------
    def tick(self):
        stale = (self.last_cmd is None or
                 (self.get_clock().now() - self.last_cmd).nanoseconds * 1e-9
                 > self.timeout)

        if stale:
            # Failsafe: perintah hilang -> thrust dinolkan dalam SATU siklus,
            # bukan diturunkan lewat rate_limit seperti jalur normal.
            self.applied_vx = 0.0
            self.applied_wz = 0.0
        else:
            # Batas kecepatan lalu batas percepatan. Keduanya batas KAPAL.
            tgt_vx = max(self.v_lo, min(self.v_hi, self.cmd_vx))
            tgt_wz = max(-self.w_lim, min(self.w_lim, self.cmd_wz))
            self.applied_vx = rate_limit(self.applied_vx, tgt_vx, self.a_lin, self.dt_nom)
            self.applied_wz = rate_limit(self.applied_wz, tgt_wz, self.a_ang, self.dt_nom)

        if self.mode == 'normalized':
            TL = TR = 0.0
            eL, eR = self.normalized_to_effort(self.applied_vx, self.applied_wz)
        else:
            X, N = self.inverse_dynamics(self.applied_vx, self.applied_wz)
            TL, TR = self.allocate(X, N)
            eL, eR = self.thrust_to_effort(TL), self.thrust_to_effort(TR)

        self.pub_l.publish(Float64(data=eL))
        self.pub_r.publish(Float64(data=eR))

        if self.publish_thrust:
            # Diagnostik, bukan jalur perintah. Di mode normalized gaya tidak
            # pernah dihitung, jadi yang terbit nol -- jangan dibaca sebagai
            # "gayanya nol".
            self.pub_tl.publish(Float64(data=TL))
            self.pub_tr.publish(Float64(data=TR))

        self.send_link(eL, eR)

    def send_link(self, eL, eR):
        """Kirim effort ke pengendali bawah. Format sama untuk kedua tautan,
        dan sama dengan backend serial asv_hardware, supaya firmware bisa
        memakai satu pengurai untuk semua jalur."""
        if self.link == 'none':
            return

        paket = f"L{eL:+.3f}R{eR:+.3f}\n".encode()

        if self.link == 'udp':
            try:
                self.sock.sendto(paket, self.udp_addr)
            except BlockingIOError:
                # Buffer penuh. Frame ini dibuang dengan sengaja: perintah
                # berikutnya datang sebentar lagi dan lebih baru.
                pass
            except OSError as e:
                self.get_logger().warn(
                    f'Gagal mengirim UDP: {e}', throttle_duration_sec=2.0)
            return

        try:
            self.ser.write(paket)
        except Exception as e:
            # Sama alasannya dengan UDP di atas: frame dibuang, tidak ditunggu.
            # Dibuat lebar karena pyserial memunculkan beberapa jenis galat
            # dan tidak ada satu pun yang boleh menjatuhkan node kontrol.
            self.get_logger().warn(
                f'Gagal mengirim serial: {e}', throttle_duration_sec=2.0)

    def close_link(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None
        if self.ser is not None:
            self.ser.close()
            self.ser = None


def main():
    rclpy.init()
    n = ThrustAllocator()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        # Nol beberapa kali: satu frame bisa hilang, dan kehilangan frame
        # nol jauh lebih mahal daripada frame biasa.
        for _ in range(5):
            n.pub_l.publish(Float64(data=0.0))
            n.pub_r.publish(Float64(data=0.0))
            n.send_link(0.0, 0.0)
        n.close_link()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()