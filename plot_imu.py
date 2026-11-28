#!/usr/bin/env python3
"""
plot_imu_csv.py — visualisasi log IMU dari mpu9250_probe.py --log-csv

Membaca CSV berkolom: timestamp,gx,gy,gz,ax,ay,az[,temp]

Dua mode:
  matplotlib  -> grafik PNG (default; --show untuk jendela interaktif)
  ascii       -> grafik teks di terminal, hanya stdlib (fallback otomatis
                 kalau matplotlib tidak ada, atau paksa dengan --ascii)

Contoh:
    python3 plot_imu_csv.py imu.csv
    python3 plot_imu_csv.py imu.csv --out hasil.png
    python3 plot_imu_csv.py imu.csv --ascii
    python3 plot_imu_csv.py imu.csv --start 10 --end 40
"""

import argparse
import csv
import math
import os
import statistics
import sys

GRAVITY = 9.80665


# ------------------------------------------------------------------- loading
def load_csv(path, t_start=None, t_end=None):
    if not os.path.exists(path):
        raise SystemExit(f"[FATAL] File tidak ditemukan: {path}")

    cols = {k: [] for k in ("t", "gx", "gy", "gz", "ax", "ay", "az", "temp")}
    has_temp = False

    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        needed = {"timestamp", "gx", "gy", "gz", "ax", "ay", "az"}
        missing = needed - set(reader.fieldnames or [])
        if missing:
            raise SystemExit(
                f"[FATAL] Kolom hilang: {sorted(missing)}\n"
                f"        Kolom ditemukan: {reader.fieldnames}")
        has_temp = "temp" in reader.fieldnames

        t0 = None
        for row in reader:
            try:
                t = float(row["timestamp"])
            except (TypeError, ValueError):
                continue
            if t0 is None:
                t0 = t
            rel = t - t0
            if t_start is not None and rel < t_start:
                continue
            if t_end is not None and rel > t_end:
                break
            cols["t"].append(rel)
            for k in ("gx", "gy", "gz", "ax", "ay", "az"):
                cols[k].append(float(row[k]))
            cols["temp"].append(float(row["temp"]) if has_temp else float("nan"))

    if not cols["t"]:
        raise SystemExit("[FATAL] Tidak ada baris data yang terbaca.")

    cols["norm"] = [math.sqrt(x * x + y * y + z * z)
                    for x, y, z in zip(cols["ax"], cols["ay"], cols["az"])]
    # dt dalam ms; elemen pertama diduplikasi supaya panjangnya sama dengan t
    dts = [(b - a) * 1000.0 for a, b in zip(cols["t"], cols["t"][1:])]
    cols["dt"] = ([dts[0]] + dts) if dts else [0.0]
    cols["has_temp"] = has_temp
    return cols


# --------------------------------------------------------------- statistics
def print_stats(d):
    t = d["t"]
    dur = t[-1] - t[0] if len(t) > 1 else 0.0
    n = len(t)

    print("=" * 72)
    print("RINGKASAN")
    print("=" * 72)
    print(f"  sampel        : {n}")
    print(f"  durasi        : {dur:.2f} s")
    print(f"  rate efektif  : {n / dur if dur > 0 else 0:.2f} Hz")
    print()

    def line(label, vals, unit, prec=5):
        m = statistics.mean(vals)
        sd = statistics.pstdev(vals)
        print(f"  {label:<10} mean {m:+10.{prec}f}  sd {sd:9.{prec}f}  "
              f"min {min(vals):+10.{prec}f}  max {max(vals):+10.{prec}f}  {unit}")

    for k in ("ax", "ay", "az"):
        line(k, d[k], "m/s^2", 4)
    line("|a|", d["norm"], "m/s^2", 4)
    print()
    for k in ("gx", "gy", "gz"):
        line(k, d[k], "rad/s", 5)
    print()

    dt = d["dt"][1:] if len(d["dt"]) > 1 else d["dt"]
    dt_m = statistics.mean(dt)
    dt_sd = statistics.pstdev(dt)
    print(f"  {'dt':<10} mean {dt_m:10.3f}  sd {dt_sd:9.3f}  "
          f"min {min(dt):10.3f}  max {max(dt):10.3f}  ms")

    stalls = [x for x in dt if x > dt_m * 2.0]
    print(f"  {'stall':<10} {len(stalls)} sampel dengan dt > 2x periode "
          f"({len(stalls) / len(dt) * 100:.3f} %)")
    print()

    norm_mean = statistics.mean(d["norm"])
    dev_mg = (norm_mean - GRAVITY) / GRAVITY * 1000.0
    print(f"  |a| rata-rata menyimpang {dev_mg:+.1f} mg dari 1g.")
    print("  Dari satu orientasi, bias dan scale factor tidak terpisahkan.")
    print("  Jalankan mpu9250_probe.py --two-position untuk memisahkannya.")
    print("=" * 72)
    print()


# ----------------------------------------------------------------- ascii mode
def ascii_plot(series, t, title, unit, height=12, width=76, agg="mean"):
    """Grafik teks sederhana.

    agg="mean" -> tiap kolom = rata-rata chunk (bagus untuk sinyal)
    agg="max"  -> tiap kolom = nilai maksimum chunk (bagus untuk dt: sebuah
                  stall 14 ms akan hilang kalau dirata-rata dengan tetangganya)
    """
    marks = "*+ox"
    all_vals = [v for _, vals in series for v in vals]
    lo, hi = min(all_vals), max(all_vals)
    if hi - lo < 1e-9:
        hi, lo = hi + 1e-6, lo - 1e-6
    pad = (hi - lo) * 0.05
    lo, hi = lo - pad, hi + pad

    grid = [[" "] * width for _ in range(height)]
    n = len(t)
    for si, (name, vals) in enumerate(series):
        ch = marks[si % len(marks)]
        for col in range(width):
            i0 = int(col * n / width)
            i1 = max(i0 + 1, int((col + 1) * n / width))
            chunk = vals[i0:i1]
            if not chunk:
                continue
            v = max(chunk) if agg == "max" else sum(chunk) / len(chunk)
            row = int((hi - v) / (hi - lo) * (height - 1))
            row = max(0, min(height - 1, row))
            grid[row][col] = ch

    legend = "  ".join(f"{marks[i % len(marks)]}={nm}"
                       for i, (nm, _) in enumerate(series))
    note = "  (tiap kolom = maks)" if agg == "max" else ""
    print(f"\n  {title}   [{unit}]   {legend}{note}")
    for r, rowchars in enumerate(grid):
        val = hi - (hi - lo) * r / (height - 1)
        print(f"  {val:>9.4f} |{''.join(rowchars)}")
    print(f"  {'':>9} +{'-' * width}")
    print(f"  {'':>9}  {t[0]:<.1f}s{' ' * (width - 14)}{t[-1]:>.1f}s")


def _plot_axes_group(d, keys, t, title, unit):
    """Plot 3 sumbu bersama kalau skalanya sebanding, terpisah kalau tidak.

    Pada accelerometer diam, az ~ 10 sedangkan ax/ay ~ 0.4. Meng-overlay
    keduanya pada satu sumbu-y membuat variasi yang ingin dilihat (orde 0.05)
    tercetak sebagai garis datar. Kasus itu dipisah otomatis.
    """
    spans = [max(d[k]) - min(d[k]) for k in keys]
    total_span = max(max(d[k]) for k in keys) - min(min(d[k]) for k in keys)
    max_detail = max(spans) if spans else 0.0

    if max_detail > 0 and total_span / max_detail > 5.0:
        print(f"\n  {title}: rentang antar-sumbu terlalu jauh "
              f"({total_span:.2f} vs {max_detail:.3f}) — dipisah per sumbu.")
        for k in keys:
            ascii_plot([(k, d[k])], t, f"{title} :: {k}", unit, height=8)
    else:
        ascii_plot([(k[-1], d[k]) for k in keys], t, title, unit)


def render_ascii(d):
    t = d["t"]
    _plot_axes_group(d, ["ax", "ay", "az"], t, "ACCELEROMETER", "m/s^2")
    _plot_axes_group(d, ["gx", "gy", "gz"], t, "GYROSCOPE", "rad/s")
    ascii_plot([("|a|", d["norm"])], t, "MAGNITUDO ACCEL", "m/s^2", height=8)
    ascii_plot([("dt", d["dt"][1:])], t[1:], "TIMING dt", "ms",
               height=8, agg="max")
    print()


# ------------------------------------------------------------ matplotlib mode
def render_matplotlib(d, out_path, show):
    import matplotlib
    if not show:
        matplotlib.use("Agg")   # headless: wajib sebelum import pyplot
    import matplotlib.pyplot as plt

    t = d["t"]
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True)

    ax = axes[0]
    ax.plot(t, d["ax"], lw=0.7, label="ax")
    ax.plot(t, d["ay"], lw=0.7, label="ay")
    ax.plot(t, d["az"], lw=0.7, label="az")
    ax.set_ylabel("accel [m/s²]")
    ax.set_title("Log IMU — MPU9250/MPU6500")
    ax.legend(loc="upper right", ncol=3, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[1]
    ax.plot(t, d["gx"], lw=0.7, label="gx")
    ax.plot(t, d["gy"], lw=0.7, label="gy")
    ax.plot(t, d["gz"], lw=0.7, label="gz")
    ax.set_ylabel("gyro [rad/s]")
    ax.legend(loc="upper right", ncol=3, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[2]
    ax.plot(t, d["norm"], lw=0.7, color="tab:purple", label="|a|")
    ax.axhline(GRAVITY, ls="--", lw=1.0, color="k", label="1 g = 9.80665")
    ax.set_ylabel("|a| [m/s²]")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[3]
    dt = d["dt"]
    dt_m = statistics.mean(dt[1:]) if len(dt) > 1 else 0.0
    ax.plot(t, dt, lw=0.6, color="tab:red", label="dt")
    ax.axhline(dt_m, ls="--", lw=1.0, color="k",
               label=f"mean = {dt_m:.3f} ms")
    ax.axhline(dt_m * 2, ls=":", lw=1.0, color="tab:orange",
               label="ambang stall (2×)")
    ax.set_ylabel("dt [ms]")
    ax.set_xlabel("waktu [s]")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(alpha=0.3)

    fig.tight_layout()

    if show:
        plt.show()
    else:
        fig.savefig(out_path, dpi=130)
        print(f"  Grafik disimpan: {out_path}")
    plt.close(fig)


# ------------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser()
    p.add_argument("csv", help="file CSV dari --log-csv")
    p.add_argument("--out", default=None, help="path PNG keluaran")
    p.add_argument("--show", action="store_true",
                   help="buka jendela interaktif (butuh display)")
    p.add_argument("--ascii", action="store_true",
                   help="paksa grafik teks, tanpa matplotlib")
    p.add_argument("--start", type=float, default=None,
                   help="potong data mulai detik ke-N")
    p.add_argument("--end", type=float, default=None,
                   help="potong data sampai detik ke-N")
    p.add_argument("--no-stats", action="store_true")
    args = p.parse_args()

    d = load_csv(args.csv, args.start, args.end)

    if not args.no_stats:
        print_stats(d)

    if args.ascii:
        render_ascii(d)
        return

    try:
        out = args.out or os.path.splitext(args.csv)[0] + ".png"
        render_matplotlib(d, out, args.show)
    except ImportError:
        print("  matplotlib tidak tersedia — beralih ke grafik teks.")
        print("  Untuk grafik PNG: pip3 install matplotlib")
        render_ascii(d)


if __name__ == "__main__":
    sys.exit(main())