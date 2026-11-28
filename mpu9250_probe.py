#!/usr/bin/env python3
"""
mpu9250_probe.py — diagnostik MPU9250 di Jetson Nano.

Tanpa dependency eksternal (hanya stdlib). Jalankan SEBELUM node ROS2.

Tujuan:
  1. Verifikasi identitas chip (deteksi clone / relabel MPU6500)
  2. Verifikasi konfigurasi DLPF & ODR benar-benar tertulis ke register
  3. Ukur jitter timestamp polling -> data untuk justifikasi metodologi

Usage:
    sudo python3 mpu9250_probe.py --bus 1 --addr 0x68
    sudo python3 mpu9250_probe.py --bus 1 --addr 0x68 --duration 20 --rate 200
"""

import argparse
import fcntl
import os
import statistics
import struct
import sys
import time

I2C_SLAVE = 0x0703

# ---------------------------------------------------------------- registers
REG_SMPLRT_DIV   = 0x19
REG_CONFIG       = 0x1A
REG_GYRO_CONFIG  = 0x1B
REG_ACCEL_CONFIG = 0x1C
REG_ACCEL_CFG2   = 0x1D
REG_INT_PIN_CFG  = 0x37
REG_INT_ENABLE   = 0x38
REG_INT_STATUS   = 0x3A
REG_ACCEL_XOUT_H = 0x3B
REG_USER_CTRL    = 0x6A
REG_PWR_MGMT_1   = 0x6B
REG_PWR_MGMT_2   = 0x6C
REG_WHO_AM_I     = 0x75

AK8963_ADDR      = 0x0C
AK8963_WIA       = 0x00
AK8963_WIA_VALUE = 0x48

WHOAMI_TABLE = {
    0x71: ("MPU9250", "asli / sesuai datasheet InvenSense"),
    0x73: ("MPU9255", "varian sah, TAPI datasheet berbeda - cek ulang noise density"),
    0x70: ("MPU6500", "TIDAK ada magnetometer. Modul di-relabel sebagai 9250"),
    0x68: ("MPU6050/6000", "generasi lama, di-relabel. Spesifikasi jauh berbeda"),
    0x75: ("MPU9250 clone?", "beberapa clone melaporkan nilai ini"),
}

# group delay (ms) dari datasheet MPU9250 Rev 1.6
GYRO_DLPF = {  # DLPF_CFG -> (bandwidth Hz, delay ms, internal Fs kHz)
    0: (250.0, 0.97, 8),
    1: (184.0, 2.90, 1),
    2: (92.0,  3.90, 1),
    3: (41.0,  5.90, 1),
    4: (20.0,  9.90, 1),
    5: (10.0, 17.85, 1),
    6: (5.0,  33.48, 1),
}
ACCEL_DLPF = {  # A_DLPFCFG -> (bandwidth Hz, delay ms)
    0: (218.1, 1.88),
    1: (218.1, 1.88),
    2: (99.0,  2.88),
    3: (44.8,  4.88),
    4: (21.2,  8.87),
    5: (10.2, 16.83),
    6: (5.05, 32.48),
    7: (420.0, 1.38),
}


class I2CDev:
    """Akses I2C mentah lewat ioctl. Tidak butuh smbus2."""

    def __init__(self, bus: int, addr: int):
        self.path = f"/dev/i2c-{bus}"
        if not os.path.exists(self.path):
            raise SystemExit(
                f"[FATAL] {self.path} tidak ada.\n"
                f"        Cek: ls /dev/i2c-*  dan pastikan container dijalankan "
                f"dengan -v /dev:/dev"
            )
        self.fd = os.open(self.path, os.O_RDWR)
        fcntl.ioctl(self.fd, I2C_SLAVE, addr)
        self.addr = addr

    def write_reg(self, reg: int, val: int) -> None:
        os.write(self.fd, bytes([reg, val]))

    def read_reg(self, reg: int) -> int:
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, 1)[0]

    def read_burst(self, reg: int, n: int) -> bytes:
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)

    def close(self) -> None:
        os.close(self.fd)


def hr(title: str) -> None:
    print("\n" + "=" * 68)
    print(title)
    print("=" * 68)


def check_identity(dev: I2CDev, repeats: int = 20) -> int:
    hr("1. IDENTITAS CHIP")
    try:
        # dibaca berulang: 0x71 dan 0x70 hanya beda satu bit, jadi satu
        # glitch di SDA bisa memalsukan hasil. Konsistensi itu bukti.
        reads = []
        for _ in range(repeats):
            reads.append(dev.read_reg(REG_WHO_AM_I))
            time.sleep(0.005)
        who = max(set(reads), key=reads.count)
        uniq = sorted(set(reads))
        if len(uniq) > 1:
            print(f"  [PERINGATAN] WHO_AM_I TIDAK KONSISTEN dalam {repeats} "
                  f"pembacaan: {[hex(v) for v in uniq]}")
            print("  Bus I2C tidak reliabel. Perbaiki ini dulu - hasil apa pun")
            print("  di bawah tidak bisa dipercaya.")
        else:
            print(f"  ({repeats} pembacaan berturut-turut, semuanya sama)")
    except OSError as e:
        raise SystemExit(
            f"[FATAL] Gagal baca WHO_AM_I: {e}\n"
            f"        Kemungkinan: alamat salah (coba 0x69), kabel SDA/SCL "
            f"tertukar, atau pull-up tidak ada."
        )

    print(f"  WHO_AM_I (0x75) = 0x{who:02X}")
    if who in WHOAMI_TABLE:
        name, note = WHOAMI_TABLE[who]
        print(f"  -> {name}")
        print(f"     {note}")
    else:
        print("  -> TIDAK DIKENAL. Ini kemungkinan besar silicon clone.")
        print("     JANGAN pakai nilai noise density dari datasheet MPU9250")
        print("     untuk parameter ORB-SLAM3. Karakterisasi sendiri via Allan")
        print("     variance (imu_utils / kalibr_allan).")

    if who != 0x71:
        print("\n  [PERINGATAN] Bukan 0x71. Catat temuan ini di BAB 3 skripsi.")
    return who


def configure(dev: I2CDev, rate_hz: int, gyro_dlpf: int, accel_dlpf: int,
              gyro_fs: int, accel_fs: int) -> None:
    hr("2. KONFIGURASI")

    # reset
    dev.write_reg(REG_PWR_MGMT_1, 0x80)
    time.sleep(0.12)
    # clock source = PLL dengan referensi gyro X (lebih stabil dari internal osc)
    dev.write_reg(REG_PWR_MGMT_1, 0x01)
    time.sleep(0.01)
    dev.write_reg(REG_PWR_MGMT_2, 0x00)  # semua axis aktif

    # gyro DLPF: FIFO_MODE=0, EXT_SYNC=0, DLPF_CFG
    dev.write_reg(REG_CONFIG, gyro_dlpf & 0x07)
    # gyro full-scale; Fchoice_b = 00 supaya DLPF aktif
    dev.write_reg(REG_GYRO_CONFIG, (gyro_fs & 0x03) << 3)
    # accel full-scale
    dev.write_reg(REG_ACCEL_CONFIG, (accel_fs & 0x03) << 3)
    # accel DLPF: accel_fchoice_b=0 (bit3=0) supaya DLPF aktif
    dev.write_reg(REG_ACCEL_CFG2, accel_dlpf & 0x07)

    # ODR: internal 1 kHz / (1 + SMPLRT_DIV)
    div = max(0, min(255, int(round(1000.0 / rate_hz)) - 1))
    dev.write_reg(REG_SMPLRT_DIV, div)
    actual = 1000.0 / (1 + div)

    # data-ready interrupt (aktif supaya INT_STATUS bisa dipolling)
    dev.write_reg(REG_INT_PIN_CFG, 0x10)  # clear on any read
    dev.write_reg(REG_INT_ENABLE, 0x01)   # RAW_RDY_EN
    time.sleep(0.05)

    # ---- readback: pastikan benar-benar tertulis
    rb = {
        "CONFIG":       dev.read_reg(REG_CONFIG),
        "GYRO_CONFIG":  dev.read_reg(REG_GYRO_CONFIG),
        "ACCEL_CONFIG": dev.read_reg(REG_ACCEL_CONFIG),
        "ACCEL_CFG2":   dev.read_reg(REG_ACCEL_CFG2),
        "SMPLRT_DIV":   dev.read_reg(REG_SMPLRT_DIV),
    }
    print("  Register readback:")
    for k, v in rb.items():
        print(f"    {k:<14} = 0x{v:02X}")

    g_bw, g_delay, g_fs_khz = GYRO_DLPF[gyro_dlpf]
    a_bw, a_delay = ACCEL_DLPF[accel_dlpf]

    print(f"\n  ODR target      : {rate_hz} Hz")
    print(f"  ODR aktual      : {actual:.2f} Hz  (SMPLRT_DIV={div})")
    print(f"  Gyro  DLPF_CFG={gyro_dlpf}  BW={g_bw:6.1f} Hz  delay={g_delay:5.2f} ms")
    print(f"  Accel A_DLPFCFG={accel_dlpf}  BW={a_bw:6.1f} Hz  delay={a_delay:5.2f} ms")
    print(f"  Selisih delay gyro-accel : {abs(g_delay - a_delay):.2f} ms")

    if abs(g_delay - a_delay) > 0.5:
        print("\n  [PERINGATAN] Selisih group delay > 0.5 ms.")
        print("  Kalibr timeshift_cam_imu hanya satu skalar untuk seluruh IMU,")
        print("  jadi mismatch gyro-accel TIDAK terserap kalibrasi temporal.")
        print("  Pasangan dengan delay paling cocok: gyro_dlpf=1 + accel_dlpf=2")
        print("  (2.90 ms vs 2.88 ms).")

    if a_bw > rate_hz / 2:
        print(f"\n  [PERINGATAN] Bandwidth accel ({a_bw:.1f} Hz) > Nyquist "
              f"({rate_hz/2:.1f} Hz).")
        print("  Getaran thruster akan ter-alias ke pita rendah dan mencemari")
        print("  preintegrasi. Pertimbangkan accel_dlpf lebih tinggi.")

    print(f"\n  CATAT ini di BAB 3 dan JANGAN diubah setelah kalibrasi Kalibr.")


def read_sample(dev: I2CDev, gyro_scale: float, accel_scale: float):
    """Burst read 14 byte: accel(6) + temp(2) + gyro(6) dalam satu transaksi."""
    raw = dev.read_burst(REG_ACCEL_XOUT_H, 14)
    ax, ay, az, temp, gx, gy, gz = struct.unpack(">7h", raw)
    return (
        (ax * accel_scale, ay * accel_scale, az * accel_scale),
        (gx * gyro_scale, gy * gyro_scale, gz * gyro_scale),
        temp / 333.87 + 21.0,
    )


def sanity(dev: I2CDev, gyro_scale: float, accel_scale: float) -> None:
    hr("3. SANITY CHECK (diamkan sensor di permukaan datar)")
    accs, gyrs = [], []
    for _ in range(200):
        a, g, t = read_sample(dev, gyro_scale, accel_scale)
        accs.append(a)
        gyrs.append(g)
        time.sleep(0.005)

    ax = statistics.mean(v[0] for v in accs)
    ay = statistics.mean(v[1] for v in accs)
    az = statistics.mean(v[2] for v in accs)
    norm = (ax ** 2 + ay ** 2 + az ** 2) ** 0.5

    gx = statistics.mean(v[0] for v in gyrs)
    gy = statistics.mean(v[1] for v in gyrs)
    gz = statistics.mean(v[2] for v in gyrs)

    print(f"  accel mean [m/s^2] : {ax:+8.4f} {ay:+8.4f} {az:+8.4f}")
    print(f"  |accel|            : {norm:.4f}  (harusnya ~9.81)")
    print(f"  gyro  mean [rad/s] : {gx:+8.5f} {gy:+8.5f} {gz:+8.5f}  <- bias statis")
    print(f"  suhu               : {t:.1f} C")

    dev_mg = (norm - 9.80665) / 9.80665 * 1000.0
    print(f"  simpangan |accel|  : {dev_mg:+.1f} mg dari 1g")
    if abs(dev_mg) > 150:
        print("\n  [PERINGATAN] Simpangan > 150 mg, jauh di luar toleransi")
        print("  zero-g offset MPU6500/9250 (+-60 mg). Kemungkinan full-scale")
        print("  range tidak sesuai yang ditulis, atau silicon bermasalah.")
    elif abs(dev_mg) > 60:
        print("\n  [CATATAN] Simpangan sedikit di atas toleransi zero-g offset")
        print("  (+-60 mg). Belum tentu masalah: bias dan scale error tidak")
        print("  bisa dipisahkan dari satu posisi. Jalankan --two-position.")
    else:
        print("\n  Simpangan dalam toleransi zero-g offset pabrik. Ini bias,")
        print("  bukan scale error - ORB-SLAM3 akan mengestimasinya sendiri.")
    if max(abs(gx), abs(gy), abs(gz)) > 0.1:
        print("\n  [PERINGATAN] Bias gyro > 0.1 rad/s saat diam. Sangat tinggi.")
        print("  Indikasi clone berkualitas rendah.")
    else:
        print("\n  Bias gyro dalam rentang wajar. JANGAN dikurangkan manual -")
        print("  ORB-SLAM3 mengestimasi bias gyro saat inisialisasi inertial.")


def jitter(dev: I2CDev, rate_hz: int, duration: float,
           gyro_scale: float, accel_scale: float) -> None:
    hr(f"4. JITTER TIMESTAMP ({duration:.0f} s @ {rate_hz} Hz, Python)")
    period = 1.0 / rate_hz
    deadline = time.perf_counter()
    stamps, drops = [], 0
    t_end = time.perf_counter() + duration

    while time.perf_counter() < t_end:
        deadline += period
        sleep = deadline - time.perf_counter()
        if sleep > 0:
            time.sleep(sleep)
        else:
            drops += 1
        try:
            dev.read_burst(REG_ACCEL_XOUT_H, 14)
        except OSError:
            drops += 1
            continue
        stamps.append(time.perf_counter())

    dts = [(b - a) * 1000.0 for a, b in zip(stamps, stamps[1:])]
    if not dts:
        print("  Tidak ada sampel terbaca.")
        return

    mean = statistics.mean(dts)
    sd = statistics.pstdev(dts)
    print(f"  sampel terbaca : {len(stamps)}  (target {int(rate_hz*duration)})")
    print(f"  deadline miss  : {drops}")
    print(f"  dt mean        : {mean:.3f} ms  (target {period*1000:.3f} ms)")
    print(f"  dt std-dev     : {sd:.3f} ms")
    print(f"  dt min / max   : {min(dts):.3f} / {max(dts):.3f} ms")

    print()
    if sd > 1.0 or max(dts) > period * 1000 * 3:
        print("  [PENTING] Jitter besar. Ini Python + GIL + GC di Jetson Nano.")
        print("  Preintegrasi ORB-SLAM3 memakai dt dari timestamp pesan, jadi")
        print("  jitter -> error integrasi yang berkorelasi -> reset map.")
        print("  Gunakan node C++ (terlampir), bukan skrip Python ini, untuk")
        print("  akuisisi sebenarnya.")
    else:
        print("  Jitter masih wajar, tapi node C++ tetap lebih aman untuk 200 Hz.")



def check_magnetometer(bus_num: int, dev: I2CDev) -> None:
    """Uji definitif keberadaan AK8963 lewat I2C bypass.

    WHO_AM_I saja tidak cukup: sebagian clone melaporkan nilai keliru.
    AK8963 hanya terlihat di bus setelah BYPASS_EN diaktifkan.

    PENTING: chip harus DIBANGUNKAN lebih dulu. Setelah power-on
    PWR_MGMT_1 = 0x40 (SLEEP aktif), dan jalur I2C auxiliary tidak aktif
    dalam kondisi itu, sehingga AK8963 tidak akan menjawab meskipun ada.
    Ini penyebab false negative yang sering dilaporkan pada modul GY-91.
    """
    hr("1b. UJI DEFINITIF MAGNETOMETER (AK8963)")

    pm1 = dev.read_reg(REG_PWR_MGMT_1)
    print(f"  PWR_MGMT_1 sebelum = 0x{pm1:02X}"
          f"  (SLEEP={'aktif' if pm1 & 0x40 else 'nonaktif'})")

    # 1. bangunkan chip, pakai PLL gyro sebagai clock
    dev.write_reg(REG_PWR_MGMT_1, 0x00)
    time.sleep(0.1)
    dev.write_reg(REG_PWR_MGMT_1, 0x01)
    time.sleep(0.05)
    dev.write_reg(REG_PWR_MGMT_2, 0x00)
    time.sleep(0.05)
    print(f"  PWR_MGMT_1 sesudah = 0x{dev.read_reg(REG_PWR_MGMT_1):02X}")

    # 2. matikan I2C master, aktifkan bypass supaya AK8963 tampil di bus utama
    dev.write_reg(REG_USER_CTRL, 0x00)
    time.sleep(0.02)
    dev.write_reg(REG_INT_PIN_CFG, 0x02)   # BYPASS_EN = 1
    time.sleep(0.1)
    print(f"  USER_CTRL   = 0x{dev.read_reg(REG_USER_CTRL):02X}"
          f"   INT_PIN_CFG = 0x{dev.read_reg(REG_INT_PIN_CFG):02X}"
          f"  (BYPASS_EN harus 1)")

    found = False
    try:
        mag = I2CDev(bus_num, AK8963_ADDR)
    except OSError as e:
        print(f"\n  Tidak bisa membuka handle 0x0C: {e}")
        dev.write_reg(REG_INT_PIN_CFG, 0x10)
        _mag_verdict(False)
        return

    try:
        # beberapa percobaan: bus bisa perlu waktu setelah bypass aktif
        wia = None
        for attempt in range(5):
            try:
                wia = mag.read_reg(AK8963_WIA)
                break
            except OSError:
                time.sleep(0.05)
        if wia is None:
            print("\n  Tidak ada respons dari 0x0C setelah 5 percobaan.")
        else:
            print(f"\n  AK8963 WIA (0x00) = 0x{wia:02X}  "
                  f"(nilai sah = 0x{AK8963_WIA_VALUE:02X})")
            found = (wia == AK8963_WIA_VALUE)
            if wia != AK8963_WIA_VALUE:
                print("  Ada device di 0x0C tapi WIA tidak sesuai.")
    finally:
        mag.close()
        dev.write_reg(REG_INT_PIN_CFG, 0x10)

    _mag_verdict(found)


def _mag_verdict(found: bool) -> None:
    print()
    if found:
        print("  -> AK8963 ADA dan merespons. Modul benar-benar 9-axis,")
        print("     meskipun WHO_AM_I melaporkan 0x70.")
        print()
        print("  Untuk BAB 3: laporkan keduanya apa adanya - marking MP92,")
        print("  WHO_AM_I 0x70, AK8963 hadir. Ketidaksesuaian WHO_AM_I")
        print("  dicatat sebagai temuan, bukan disembunyikan.")
    else:
        print("  -> AK8963 TIDAK menjawab. Konsisten dengan WHO_AM_I 0x70,")
        print("     yaitu die MPU6500 tanpa magnetometer.")
        print()
        print("  Sebelum menyimpulkan, pastikan dua hal:")
        print("    1. Pembacaan WHO_AM_I konsisten 0x70 pada banyak percobaan")
        print("       (bit error I2C bisa mengubah 0x71 menjadi 0x70)")
        print("    2. Uji ini dijalankan pada chip yang sudah bangun - lihat")
        print("       baris PWR_MGMT_1 sesudah di atas, harus 0x01")
    print()
    print("  Catatan: apa pun hasilnya, ORB-SLAM3 mono-inertial hanya")
    print("  memakai giroskop dan akselerometer. Magnetometer tidak")
    print("  pernah dibaca. Temuan ini administratif, bukan fungsional.")


def two_position_test(dev: I2CDev, gyro_scale: float, accel_scale: float) -> None:
    """Memisahkan bias accelerometer dari scale factor error.

    Magnitudo |a| bersifat invarian terhadap orientasi, jadi satu posisi
    diam tidak bisa membedakan keduanya. Dua posisi berlawanan bisa:
        bias  = (a_atas + a_bawah) / 2
        skala = (a_atas - a_bawah) / 2
    """
    hr("3b. UJI DUA POSISI (memisahkan bias vs scale factor)")
    print("  Bias accel diestimasi ORB-SLAM3 -> tidak masalah.")
    print("  Scale factor error TIDAK diestimasi -> mencemari skala metrik")
    print("  monokuler. Keduanya harus dipisahkan.\n")

    def measure(label: str) -> tuple:
        input(f"  {label}, tahan diam, lalu tekan ENTER...")
        vals = []
        for _ in range(300):
            a, _, _ = read_sample(dev, gyro_scale, accel_scale)
            vals.append(a)
            time.sleep(0.004)
        m = tuple(statistics.mean(v[i] for v in vals) for i in range(3))
        print(f"    -> {m[0]:+8.4f} {m[1]:+8.4f} {m[2]:+8.4f}  "
              f"|a|={sum(x*x for x in m)**0.5:.4f}")
        return m

    up = measure("Letakkan sensor DATAR, sumbu Z menghadap ATAS")
    print()
    down = measure("Sekarang BALIK 180 derajat, sumbu Z menghadap BAWAH")

    bias_z = (up[2] + down[2]) / 2.0
    scale_z = (up[2] - down[2]) / 2.0
    err_pct = (scale_z / 9.80665 - 1.0) * 100.0

    print()
    print(f"  bias  Z : {bias_z:+.4f} m/s^2  ({bias_z/9.80665*1000:+.1f} mg)")
    print(f"  skala Z : {scale_z:.4f} m/s^2  (harusnya 9.8066)")
    print(f"  error skala : {err_pct:+.2f} %")
    print()

    if abs(err_pct) < 1.0:
        print("  Scale factor sehat. Simpangan tadi murni bias -> aman,")
        print("  ORB-SLAM3 akan mengestimasinya sendiri.")
    elif abs(err_pct) < 3.0:
        print("  Scale error kecil tapi nyata. Masih dalam toleransi pabrik")
        print("  (+-3%). Dokumentasikan sebagai keterbatasan yang diketahui.")
    else:
        print("  [PENTING] Scale error > 3%, di luar toleransi datasheet.")
        print("  ORB-SLAM3 mengasumsikan skala accel = 1. Error sebesar ini")
        print("  akan langsung menggeser estimasi skala metrik monokuler -")
        print("  padahal justru itu alasan utama IMU dipasang.")
        print("  Perlu koreksi scale factor eksplisit di preprocessing.")


def _fmt_clock(t: float) -> str:
    lt = time.localtime(t)
    return time.strftime("%H:%M:%S", lt) + ".%03d" % int((t % 1.0) * 1000)


def live_view(dev: I2CDev, rate_hz: int, gyro_scale: float, accel_scale: float,
              mode: str = "log", display_hz: float = 20.0,
              duration: float = 0.0, csv_path: str = None,
              summary_every_s: float = 5.0) -> None:
    """Tampilan data IMU secara langsung.

    mode="log"    -> log bergulir, satu baris per sampel yang ditampilkan
    mode="stream" -> satu baris yang terus ditimpa (dashboard ringkas)

    Akuisisi selalu berjalan pada rate_hz penuh; display_hz hanya mengatur
    seberapa sering baris dicetak. Ini disengaja: mencetak 200 baris per
    detik akan mendominasi waktu loop dan merusak timing akuisisi.
    """
    title = "LOG DATA IMU" if mode == "log" else "LIVE DASHBOARD"
    hr(f"{title}  |  akuisisi {rate_hz} Hz, tampil {display_hz:g} Hz"
       f"  |  Ctrl-C untuk berhenti")

    csv_file = None
    if csv_path:
        csv_file = open(csv_path, "w")
        csv_file.write("timestamp,gx,gy,gz,ax,ay,az,temp\n")
        print(f"  Merekam ke: {csv_path}")

    hdr = (f"  {'waktu':<12} {'#':>7} {'dt':>6} | "
           f"{'ax':>8} {'ay':>8} {'az':>8} | "
           f"{'gx':>8} {'gy':>8} {'gz':>8} | {'|a|':>7} {'T':>5}")
    units = (f"  {'':<12} {'':>7} {'[ms]':>6} | "
             f"{'[m/s^2]':>8} {'':>8} {'':>8} | "
             f"{'[rad/s]':>8} {'':>8} {'':>8} | {'':>7} {'[C]':>5}")
    print(hdr)
    print(units)
    print("  " + "-" * 96)

    period = 1.0 / rate_hz
    display_every = max(1, int(round(rate_hz / display_hz)))
    deadline = time.perf_counter()
    t_end = deadline + duration if duration > 0 else float("inf")

    n = 0
    prev_perf = None
    dts = []
    win_a, win_g = [], []
    last_summary = time.perf_counter()
    t0 = time.time()

    try:
        while time.perf_counter() < t_end:
            deadline += period
            sl = deadline - time.perf_counter()
            if sl > 0:
                time.sleep(sl)

            try:
                a, g, temp = read_sample(dev, gyro_scale, accel_scale)
            except OSError:
                continue

            now_perf = time.perf_counter()
            now_wall = time.time()
            n += 1

            dt_ms = (now_perf - prev_perf) * 1000.0 if prev_perf else period * 1000
            prev_perf = now_perf
            dts.append(dt_ms)
            win_a.append(a)
            win_g.append(g)

            if csv_file:
                csv_file.write("%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.2f\n"
                               % (now_wall, g[0], g[1], g[2],
                                  a[0], a[1], a[2], temp))

            if n % display_every == 0:
                norm = (a[0]**2 + a[1]**2 + a[2]**2) ** 0.5
                line = (f"  {_fmt_clock(now_wall):<12} {n:>7} {dt_ms:>6.2f} | "
                        f"{a[0]:>+8.3f} {a[1]:>+8.3f} {a[2]:>+8.3f} | "
                        f"{g[0]:>+8.4f} {g[1]:>+8.4f} {g[2]:>+8.4f} | "
                        f"{norm:>7.3f} {temp:>5.1f}")
                if mode == "log":
                    print(line)
                else:
                    print("\r" + line, end="", flush=True)

            if summary_every_s > 0 and \
                    now_perf - last_summary >= summary_every_s:
                _print_summary(win_a, win_g, dts, n, now_wall - t0,
                               inline=(mode == "stream"))
                win_a, win_g, dts = [], [], []
                last_summary = now_perf

    except KeyboardInterrupt:
        pass
    finally:
        if csv_file:
            csv_file.close()
        elapsed = time.time() - t0
        print("\n")
        hr("RINGKASAN SESI")
        print(f"  durasi         : {elapsed:.1f} s")
        print(f"  sampel terbaca : {n}")
        print(f"  rate efektif   : {n/elapsed if elapsed > 0 else 0:.2f} Hz")
        if csv_path:
            print(f"  file CSV       : {csv_path}")
            print("  Kolom kompatibel dengan imu_utils / kalibr_allan.")
        print()


def _print_summary(win_a, win_g, dts, n_total, elapsed, inline=False) -> None:
    """Statistik jendela: mean/sd tiap sumbu + kesehatan timing."""
    if len(win_a) < 2:
        return

    def ms(vals, i):
        col = [v[i] for v in vals]
        m = statistics.mean(col)
        return m, statistics.pstdev(col)

    ax, axs = ms(win_a, 0)
    ay, ays = ms(win_a, 1)
    az, azs = ms(win_a, 2)
    gx, gxs = ms(win_g, 0)
    gy, gys = ms(win_g, 1)
    gz, gzs = ms(win_g, 2)

    dt_m = statistics.mean(dts)
    dt_sd = statistics.pstdev(dts)
    dt_max = max(dts)

    prefix = "\n" if inline else ""
    print(prefix + "  " + "." * 96)
    print(f"  [{elapsed:6.1f}s] n={n_total}  jendela={len(win_a)} sampel")
    print(f"      accel mean {ax:+8.4f} {ay:+8.4f} {az:+8.4f}   "
          f"sd {axs:.4f} {ays:.4f} {azs:.4f}")
    print(f"      gyro  mean {gx:+8.5f} {gy:+8.5f} {gz:+8.5f}   "
          f"sd {gxs:.5f} {gys:.5f} {gzs:.5f}")
    print(f"      timing     dt {dt_m:.3f} +- {dt_sd:.3f} ms   max {dt_max:.3f} ms",
          end="")
    if dt_max > dt_m * 2.5:
        print(f"   <- stall {dt_max/dt_m:.1f}x periode")
    else:
        print()
    print("  " + "." * 96)


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--bus", type=int, default=1, help="bus 0 = pin 27/28, bus 1 = pin 3/5")
    p.add_argument("--addr", type=lambda x: int(x, 0), default=0x68)
    p.add_argument("--rate", type=int, default=200)
    p.add_argument("--gyro-dlpf", type=int, default=1, choices=range(7))
    p.add_argument("--accel-dlpf", type=int, default=2, choices=range(8))
    p.add_argument("--gyro-fs", type=int, default=1, choices=range(4),
                   help="0=250 1=500 2=1000 3=2000 dps")
    p.add_argument("--accel-fs", type=int, default=1, choices=range(4),
                   help="0=2 1=4 2=8 3=16 g")
    p.add_argument("--duration", type=float, default=10.0)
    p.add_argument("--skip-jitter", action="store_true")
    p.add_argument("--check-mag", action="store_true",
                   help="uji definitif AK8963 lewat I2C bypass")
    p.add_argument("--two-position", action="store_true",
                   help="pisahkan bias accel dari scale factor error")
    p.add_argument("--log", action="store_true",
                   help="log bergulir data IMU (satu baris per sampel)")
    p.add_argument("--stream", action="store_true",
                   help="dashboard satu baris yang terus diperbarui")
    p.add_argument("--display-hz", type=float, default=20.0,
                   help="frekuensi tampil baris (akuisisi tetap penuh)")
    p.add_argument("--summary-every", type=float, default=5.0,
                   help="interval detik untuk blok statistik; 0 = matikan")
    p.add_argument("--log-csv", type=str, default=None,
                   help="rekam ke file CSV (bisa digabung dengan --log)")
    args = p.parse_args()

    gyro_scale = (250.0 * (2 ** args.gyro_fs) / 32768.0) * (3.14159265358979 / 180.0)
    accel_scale = (2.0 * (2 ** args.accel_fs) / 32768.0) * 9.80665

    print(f"MPU9250 probe -> /dev/i2c-{args.bus} @ 0x{args.addr:02X}")

    dev = I2CDev(args.bus, args.addr)
    try:
        if args.log or args.stream or args.log_csv:
            check_identity(dev)
            configure(dev, args.rate, args.gyro_dlpf, args.accel_dlpf,
                      args.gyro_fs, args.accel_fs)
            live_view(dev, args.rate, gyro_scale, accel_scale,
                      mode="stream" if args.stream else "log",
                      display_hz=args.display_hz,
                      duration=(args.duration if (args.log_csv and
                                not (args.log or args.stream)) else 0.0),
                      csv_path=args.log_csv,
                      summary_every_s=args.summary_every)
            return

        check_identity(dev)
        if args.check_mag:
            check_magnetometer(args.bus, dev)
        configure(dev, args.rate, args.gyro_dlpf, args.accel_dlpf,
                  args.gyro_fs, args.accel_fs)
        sanity(dev, gyro_scale, accel_scale)
        if args.two_position:
            two_position_test(dev, gyro_scale, accel_scale)
        if not args.skip_jitter:
            jitter(dev, args.rate, args.duration, gyro_scale, accel_scale)
    finally:
        dev.close()

    print("\nSelesai.\n")


if __name__ == "__main__":
    sys.exit(main())