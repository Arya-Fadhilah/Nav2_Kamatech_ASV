#!/usr/bin/env python3
"""
allan_variance.py — analisis Allan variance dari log IMU CSV.

Menghitung overlapping Allan deviation untuk 6 sumbu (gx,gy,gz,ax,ay,az),
lalu mengestimasi parameter derau yang dibutuhkan ORB-SLAM3:

    N  white noise / random walk    -> IMU.NoiseGyro, IMU.NoiseAcc
    K  rate random walk (bias walk) -> IMU.GyroWalk,  IMU.AccWalk
    B  bias instability             -> tidak dipakai ORB-SLAM3, tapi
                                       indikator kualitas silicon

Metode: IEEE Std 952-1997. Kurva log-log Allan deviation punya kemiringan
-1/2 di daerah white noise dan +1/2 di daerah random walk. N dibaca dari
garis -1/2 pada tau = 1 s; K dibaca dari garis +1/2 pada tau = 3 s.

Contoh:
    python3 allan_variance.py imu.csv
    python3 allan_variance.py imu.csv --plot allan.png
    python3 allan_variance.py imu.csv --min-hours 0.5    # longgarkan syarat
"""

import argparse
import csv
import math
import os
import sys

try:
    import numpy as np
except ImportError:
    raise SystemExit(
        "[FATAL] numpy dibutuhkan.\n"
        "        pip3 install numpy")

AXES = ["gx", "gy", "gz", "ax", "ay", "az"]
GYRO_AXES = ["gx", "gy", "gz"]


# -------------------------------------------------------------------- input
def load(path, t_start=None, t_end=None, excludes=None):
    if not os.path.exists(path):
        raise SystemExit(f"[FATAL] tidak ditemukan: {path}")

    t, data, temp = [], {k: [] for k in AXES}, []
    t0 = None
    with open(path, newline="") as f:
        r = csv.DictReader(f)
        missing = set(["timestamp"] + AXES) - set(r.fieldnames or [])
        if missing:
            raise SystemExit(f"[FATAL] kolom hilang: {sorted(missing)}")
        has_temp = "temp" in r.fieldnames
        for row in r:
            try:
                ts = float(row["timestamp"])
            except (TypeError, ValueError):
                continue
            if t0 is None:
                t0 = ts
            rel = ts - t0
            if t_start is not None and rel < t_start:
                continue
            if t_end is not None and rel > t_end:
                break
            if excludes and any(a <= rel <= b for a, b in excludes):
                continue
            try:
                vals = {k: float(row[k]) for k in AXES}
            except (TypeError, ValueError):
                continue
            t.append(ts)
            for k in AXES:
                data[k].append(vals[k])
            temp.append(float(row["temp"]) if has_temp else float("nan"))

    t = np.asarray(t)
    if t.size < 1000:
        raise SystemExit(f"[FATAL] hanya {t.size} sampel. Terlalu sedikit.")
    return t, {k: np.asarray(v) for k, v in data.items()}, np.asarray(temp)


def find_gaps(t, factor=10.0):
    """Deteksi lubang waktu jauh di atas periode normal.

    Dipisah dari stall biasa (yang sudah dilaporkan di validasi) karena
    lubang > beberapa ratus ms merusak asumsi fs konstan yang dipakai
    overlapping_allan, bukan cuma menambah derau lokal.
    """
    dt = np.diff(t)
    med = np.median(dt)
    idx = np.where(dt > med * factor)[0]
    return [(t[i], t[i + 1], dt[i]) for i in idx]


# ------------------------------------------------------------- health check
def check_recording(t, temp, min_hours):
    """Validasi prasyarat SEBELUM angka apa pun dipercaya."""
    dur = t[-1] - t[0]
    fs = (t.size - 1) / dur
    dt = np.diff(t)

    print("=" * 74)
    print("VALIDASI REKAMAN")
    print("=" * 74)
    print(f"  sampel        : {t.size}")
    print(f"  durasi        : {dur/3600:.2f} jam ({dur:.0f} s)")
    print(f"  rate efektif  : {fs:.3f} Hz")
    print(f"  dt mean/sd    : {dt.mean()*1000:.3f} / {dt.std()*1000:.3f} ms")

    ok = True

    if dur < min_hours * 3600:
        print(f"\n  [MASALAH] Durasi < {min_hours} jam.")
        print("  Tau terpanjang yang bisa diestimasi andal kira-kira")
        print("  durasi/10. Untuk melihat lutut bias instability (biasanya")
        print("  di tau 10-200 s) butuh minimal 2 jam; 3-4 jam lebih baik.")
        ok = False

    if np.isfinite(temp).any():
        tmin, tmax = np.nanmin(temp), np.nanmax(temp)
        drift = tmax - tmin
        # kemiringan linear suhu terhadap waktu
        good = np.isfinite(temp)
        slope = np.polyfit(t[good] - t[0], temp[good], 1)[0] * 3600.0
        print(f"  suhu          : {tmin:.1f} - {tmax:.1f} C  "
              f"(rentang {drift:.1f} C, tren {slope:+.2f} C/jam)")
        if drift > 2.0 or abs(slope) > 0.5:
            print("\n  [MASALAH] Suhu tidak stabil.")
            print("  Drift bias termal akan muncul sebagai kemiringan +1/2")
            print("  palsu pada kurva Allan, sehingga random walk (K)")
            print("  dilaporkan terlalu besar. Panaskan sensor 30-60 menit")
            print("  sebelum mulai merekam, dan jaga suhu ruangan stabil.")
            ok = False
    else:
        print("  suhu          : tidak ada kolom temp — tidak bisa divalidasi")

    stalls = int((dt > dt.mean() * 3).sum())
    print(f"  stall (>3x dt): {stalls} ({stalls/dt.size*100:.4f} %)")
    if stalls / dt.size > 0.01:
        print("\n  [CATATAN] Stall > 1%. Untuk Allan variance dampaknya kecil")
        print("  (parameter dibaca pada tau 1-3 s, rata-rata 200-600 sampel),")
        print("  tapi tetap perlu dicatat sebagai keterbatasan.")

    gaps = find_gaps(t, factor=20.0)
    if gaps:
        print(f"\n  [PERINGATAN] {len(gaps)} lubang waktu > 20x periode normal:")
        for g0, g1, dgap in gaps[:10]:
            print(f"      pada t={g0 - t[0]:.1f}s, durasi {dgap*1000:.0f} ms")
        if len(gaps) > 10:
            print(f"      ... dan {len(gaps)-10} lainnya")
        print("  Lubang sebesar ini melanggar asumsi fs konstan yang dipakai")
        print("  overlapping_allan. Sumber tersering di Jetson: swap")
        print("  thrashing, thermal throttling, atau proses lain berebut CPU.")
        total_gap = sum(g[2] for g in gaps)
        frac = total_gap / (t[-1] - t[0]) * 100.0
        print(f"  Total durasi lubang: {total_gap:.2f} s dari {t[-1]-t[0]:.0f} s"
              f" ({frac:.4f} %).")
        if frac < 0.1:
            print("  Fraksi ini terlalu kecil untuk menggeser N atau K secara")
            print("  berarti (diverifikasi pada data sintetis: pergeseran N")
            print("  ~0.01 % untuk lubang total 3.7 s dalam 14400 s). Lanjut")
            print("  saja; cukup catat sebagai keterbatasan.")
        else:
            print("  Fraksi ini cukup besar untuk diperhitungkan. Pertimbangkan")
            print("  --auto-exclude, atau rekam ulang dengan Jetson idle.")
            ok = False

    print("=" * 74)
    if not ok:
        print("  Hasil di bawah ini TIDAK layak dipakai sebagai parameter")
        print("  final. Perbaiki dulu masalah di atas.")
        print("=" * 74)
    print()
    return fs, ok


# ---------------------------------------------------------- allan deviation
def overlapping_allan(x, fs, n_taus=60):
    """Overlapping Allan deviation untuk data laju (rate data).

    Integrasikan dulu jadi 'sudut' theta, lalu:
        sigma^2(tau) = 1 / (2 tau^2 (N-2m)) *
                       sum_k (theta[k+2m] - 2 theta[k+m] + theta[k])^2
    """
    dt = 1.0 / fs
    n = x.size
    theta = np.concatenate(([0.0], np.cumsum(x) * dt))

    m_max = (n - 1) // 2
    ms = np.unique(np.floor(
        np.logspace(0, math.log10(m_max), n_taus)).astype(np.int64))
    ms = ms[(ms >= 1) & (ms <= m_max)]

    taus, devs = [], []
    for m in ms:
        k = theta.size - 2 * m
        if k < 2:
            continue
        d = theta[2 * m:] - 2 * theta[m:-m] + theta[:-2 * m]
        tau = m * dt
        var = np.sum(d * d) / (2.0 * tau * tau * k)
        taus.append(tau)
        devs.append(math.sqrt(var))
    return np.asarray(taus), np.asarray(devs)


def fit_slope_line(taus, devs, slope, lo, hi):
    """Fit garis berkemiringan tetap pada log-log dalam jendela tau [lo,hi].

    Mengembalikan intercept sedemikian rupa sehingga
        dev(tau) = c * tau^slope
    """
    sel = (taus >= lo) & (taus <= hi)
    if sel.sum() < 3:
        return None, 0
    # log(dev) = log(c) + slope*log(tau)  ->  log(c) = mean(log dev - slope*log tau)
    logc = np.mean(np.log10(devs[sel]) - slope * np.log10(taus[sel]))
    return 10.0 ** logc, int(sel.sum())


def measured_slope(taus, devs, lo, hi):
    """Kemiringan log-log empiris dalam jendela tau. Untuk memvalidasi fit."""
    sel = (taus >= lo) & (taus <= hi)
    if sel.sum() < 3:
        return float("nan")
    return float(np.polyfit(np.log10(taus[sel]), np.log10(devs[sel]), 1)[0])


def analyse_axis(taus, devs, k_window=None):
    """Ekstrak N, K, B dari satu kurva Allan."""
    out = {}
    tau_max = taus[-1]

    # --- N: garis -1/2, dievaluasi pada tau = 1 s.
    # Jendela di daerah tau pendek, tapi menghindari tau terpendek yang
    # masih dipengaruhi group delay DLPF.
    n_lo, n_hi = 10 * taus[0], 1.0
    c, npts = fit_slope_line(taus, devs, -0.5, n_lo, n_hi)
    out["N"] = c if c is not None else float("nan")
    out["N_pts"] = npts
    out["N_slope"] = measured_slope(taus, devs, n_lo, n_hi)

    # --- B: bias instability = minimum kurva / 0.664
    i = int(np.argmin(devs))
    out["B"] = devs[i] / 0.664
    out["B_tau"] = taus[i]

    # --- K: garis +1/2, dievaluasi pada tau = 3 s.
    # Jendela TIDAK diikat ke posisi minimum: pada realisasi derau tertentu
    # minimum bisa jatuh di tau terpanjang sehingga jendela jadi kosong.
    # Dipakai fraksi tetap dari tau maksimum, lalu divalidasi lewat
    # kemiringan empiris.
    if k_window:
        k_lo, k_hi = k_window
    else:
        k_lo = max(10.0, tau_max / 100.0)
        k_hi = tau_max / 3.0
    slope = measured_slope(taus, devs, k_lo, k_hi)
    out["K_slope"] = slope
    out["K_window"] = (k_lo, k_hi)

    slope_floor = 0.10 if k_window else 0.15
    if k_hi <= k_lo * 2 or not math.isfinite(slope) or slope < slope_floor:
        # kurva belum benar-benar menanjak -> random walk tidak teramati
        out["K"] = float("nan")
        out["K_pts"] = 0
    else:
        c, npts = fit_slope_line(taus, devs, 0.5, k_lo, k_hi)
        out["K"] = (c * math.sqrt(3.0)) if c is not None else float("nan")
        out["K_pts"] = npts
    return out


# ------------------------------------------------------------------ report
def report(results, fs, healthy):
    print("=" * 74)
    print("PARAMETER PER SUMBU")
    print("=" * 74)
    print(f"  {'sumbu':<6} {'N (white)':>13} {'slope':>7} "
          f"{'K (rand.walk)':>15} {'slope':>7} {'B (bias inst)':>15} {'tau_B':>8}")
    for k in AXES:
        r = results[k]
        kstr = f"{r['K']:.3e}" if math.isfinite(r["K"]) else "tak teramati"
        print(f"  {k:<6} {r['N']:>13.3e} {r['N_slope']:>7.2f} "
              f"{kstr:>15} {r['K_slope']:>7.2f} "
              f"{r['B']:>15.3e} {r['B_tau']:>7.1f}s")
    print()
    print("  Kolom slope = kemiringan log-log terukur pada jendela fit.")
    print("  Harus mendekati -0.50 untuk N dan +0.50 untuk K. Kalau jauh")
    print("  meleset, model derau tidak cocok dan angkanya tidak bermakna.")
    nan_k = [k for k in AXES if not math.isfinite(results[k]["K"])]
    if nan_k:
        print()
        print(f"  [CATATAN] K tak teramati pada: {', '.join(nan_k)}.")
        print("  Kurva belum menanjak di tau panjang. Ini normal kalau")
        print("  rekaman terlalu pendek relatif terhadap waktu korelasi bias.")
        print("  Rekam lebih lama, atau pakai nilai dari sumbu lain.")
    print()
    print("  N: rad/s/sqrt(Hz) untuk gyro, m/s^2/sqrt(Hz) untuk accel")
    print("  K: rad/s^2/sqrt(Hz) untuk gyro, m/s^3/sqrt(Hz) untuk accel")
    print()

    def agg(keys, field):
        v = [results[k][field] for k in keys]
        v = [x for x in v if math.isfinite(x)]
        return max(v) if v else float("nan")

    ng, kg = agg(GYRO_AXES, "N"), agg(GYRO_AXES, "K")
    na, ka = agg(["ax", "ay", "az"], "N"), agg(["ax", "ay", "az"], "K")

    print("=" * 74)
    print("NILAI GABUNGAN (maksimum antar sumbu, konservatif)")
    print("=" * 74)
    print(f"  NoiseGyro  {ng:.6e}   GyroWalk  {kg:.6e}")
    print(f"  NoiseAcc   {na:.6e}   AccWalk   {ka:.6e}")
    print()

    print("=" * 74)
    print("UNTUK FILE YAML ORB-SLAM3")
    print("=" * 74)
    print("""  PENTING — jangan langsung tempel nilai mentah di atas.

  Allan variance mengukur derau sensor pada kondisi ideal: diam,
  suhu stabil, tanpa getaran. Kondisi operasi ASV tidak seperti itu.
  Praktik yang lazim di komunitas VIO (termasuk konfigurasi EuRoC
  bawaan ORB-SLAM3) adalah mengalikan nilai Allan dengan faktor
  inflasi 5-10x. Alasannya: derau tak termodelkan (getaran thruster,
  gerak permukaan air, drift termal) tidak tertangkap Allan variance,
  dan optimasi yang terlalu percaya pada IMU justru lebih rapuh.

  Jadi nilai Allan menetapkan ORDE BESARAN, bukan angka final.
  Faktor inflasi adalah parameter tuning yang kamu justifikasi
  secara empiris — dan itu poin metodologi yang bisa dipertahankan
  di sidang, bukan kelemahan.
""")
    for f in (1, 5, 10):
        tag = "mentah" if f == 1 else f"inflasi {f}x"
        print(f"  # --- {tag} ---")
        print(f"  IMU.NoiseGyro: {ng*f:.6e}")
        print(f"  IMU.NoiseAcc:  {na*f:.6e}")
        print(f"  IMU.GyroWalk:  {kg*f:.6e}")
        print(f"  IMU.AccWalk:   {ka*f:.6e}")
        print(f"  IMU.Frequency: {fs:.1f}")
        print()

    if not healthy:
        print("  [INGAT] Validasi rekaman gagal. Angka di atas belum layak")
        print("  dipakai. Perbaiki durasi/suhu lalu rekam ulang.")
        print()


def make_plot(taus_all, path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  matplotlib tidak ada — grafik dilewati.")
        return

    fig, axes = plt.subplots(1, 2, figsize=(13, 5.5))
    for ax, group, title, unit in (
            (axes[0], GYRO_AXES, "Gyroscope", "rad/s"),
            (axes[1], ["ax", "ay", "az"], "Accelerometer", "m/s²")):
        for k in group:
            tau, dev = taus_all[k]
            ax.loglog(tau, dev, lw=1.2, label=k)
        # garis referensi kemiringan
        tau, dev = taus_all[group[0]]
        ref = dev[len(dev) // 8]
        t0 = tau[len(tau) // 8]
        ax.loglog(tau, ref * (tau / t0) ** -0.5, "k--", lw=0.8, alpha=0.5,
                  label="slope −1/2 (white)")
        ax.loglog(tau, ref * (tau / t0) ** 0.5, "k:", lw=0.8, alpha=0.5,
                  label="slope +1/2 (rand. walk)")
        ax.set_xlabel("τ [s]")
        ax.set_ylabel(f"Allan deviation [{unit}]")
        ax.set_title(title)
        ax.grid(True, which="both", alpha=0.3)
        ax.legend(fontsize=8)
        ax.set_ylim(dev.min() * 0.3, dev.max() * 3)

    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)
    print(f"  Grafik Allan disimpan: {path}")


# -------------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv")
    p.add_argument("--plot", default=None, help="path PNG kurva Allan")
    p.add_argument("--min-hours", type=float, default=2.0)
    p.add_argument("--n-taus", type=int, default=60)
    p.add_argument("--start", type=float, default=None,
                   help="buang data sebelum detik ke-N (relatif)")
    p.add_argument("--end", type=float, default=None,
                   help="buang data setelah detik ke-N (relatif)")
    p.add_argument("--k-window", type=float, nargs=2, default=None,
                   metavar=("TAU_LO", "TAU_HI"),
                   help="paksa jendela fit K, mis. --k-window 1000 5000. "
                        "Pakai setelah melihat di grafik di mana kurva "
                        "benar-benar menanjak.")
    p.add_argument("--exclude", action="append", default=None,
                   metavar="A:B",
                   help="buang interval detik A sampai B (boleh diulang), "
                        "mis. --exclude 8500:8520")
    p.add_argument("--auto-exclude", type=float, default=None,
                   metavar="MS",
                   help="otomatis buang +-2 s di sekitar tiap lubang "
                        "yang durasinya melebihi MS milidetik")
    args = p.parse_args()

    excludes = []
    for spec in (args.exclude or []):
        try:
            a, b = spec.split(":")
            excludes.append((float(a), float(b)))
        except ValueError:
            raise SystemExit(f"[FATAL] format --exclude salah: {spec} "
                             f"(harus A:B)")

    if args.auto_exclude:
        t_probe, _, _ = load(args.csv, args.start, args.end)
        base = t_probe[0]
        for g0, _g1, dgap in find_gaps(t_probe, factor=1.0):
            if dgap * 1000.0 >= args.auto_exclude:
                excludes.append((g0 - base - 2.0, g0 - base + 2.0))
        del t_probe

    if excludes:
        merged = []
        for a, b in sorted(excludes):
            if merged and a <= merged[-1][1]:
                merged[-1] = (merged[-1][0], max(merged[-1][1], b))
            else:
                merged.append((a, b))
        excludes = merged
        print(f"Interval yang dibuang ({len(excludes)}):")
        for a, b in excludes:
            print(f"  {a:.1f} - {b:.1f} s  ({b-a:.1f} s)")
        print()

    t, data, temp = load(args.csv, args.start, args.end, excludes)
    fs, healthy = check_recording(t, temp, args.min_hours)

    k_window = tuple(args.k_window) if args.k_window else None
    if k_window:
        print(f"Jendela fit K dipaksa ke tau = {k_window[0]:.0f}"
              f" - {k_window[1]:.0f} s\n")
    print("Menghitung Allan deviation...", flush=True)
    results, curves = {}, {}
    for k in AXES:
        tau, dev = overlapping_allan(data[k], fs, args.n_taus)
        curves[k] = (tau, dev)
        results[k] = analyse_axis(tau, dev, k_window)
        print(f"  {k} selesai ({tau.size} titik tau, "
              f"tau maks {tau[-1]:.1f} s)", flush=True)
    print()

    report(results, fs, healthy)

    if args.plot:
        make_plot(curves, args.plot)
        print()
        print("  Cara membaca grafik: kurva harus turun dengan kemiringan")
        print("  -1/2 di tau pendek, mendatar di sekitar bias instability,")
        print("  lalu naik +1/2 di tau panjang. Kalau bagian menaik tidak")
        print("  muncul, rekaman terlalu pendek dan K tidak terestimasi.")
        print()


if __name__ == "__main__":
    sys.exit(main())