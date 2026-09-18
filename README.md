## Prosedur Git (Commit, Push, Pull)

Workspace ini berisi submodule yang punya repo sendiri:

| Path | Repo |
|---|---|
| `src/orbslam3_ros2` | `Arya-Fadhilah/ORB_SLAM3_ROS2` |
| `src/ORB_SLAM3` | `Arya-Fadhilah/ORB_SLAM3` |
| selain itu  | repo parent |

Commit di parent **hanya menyimpan pointer** ke commit submodule, bukan isi
filenya. Dua konsekuensinya:

- Mengedit file di dalam submodule lalu commit di parent saja **tidak**
  menyimpan kode tersebut ke GitHub.
- `git pull` di parent **tidak** menarik isi submodule, hanya memperbarui
  pointer-nya. Folder submodule tetap di commit lama sampai
  `git submodule update` dijalankan.

Karena itu urutan push dan pull **berlawanan**: push dari dalam ke luar,
pull dari luar ke dalam.

---

### A. Menyimpan perubahan (commit & push)

#### Edit di dalam submodule

```bash
# 1. submodule dulu
cd ~/asv_ws/src/orbslam3_ros2
git status --short
git add -A
git commit -m "<pesan yang menjelaskan perubahan>"
git push
git log --oneline -1          # harus muncul origin/main

# 2. baru parent, untuk menyimpan pointer baru
cd ~/asv_ws
git add -A
git commit -m "Update pointer submodule orbslam3_ros2"
git push
git log --oneline -1          # harus muncul origin/main
```

Jangan dibalik: kalau parent di-push duluan, pointer-nya menunjuk ke commit
yang belum ada di GitHub dan clone di mesin lain akan gagal.

#### Edit di parent saja

```bash
cd ~/asv_ws
git status --short
git add -A
git commit -m "<pesan>"
git push
git log --oneline -1
```

---

### B. Mengambil perubahan (pull)

Di mesin lain, misalnya Jetson Nano:

```bash
cd ~/asv_ws
git pull
git submodule update --init --recursive
```

Atau ringkasnya:

```bash
git pull --recurse-submodules
```

#### Kalau akan mengedit di mesin tersebut

Setelah `submodule update`, submodule berada dalam kondisi **detached HEAD**
(tidak berada di branch mana pun). Commit yang dibuat dalam kondisi ini tidak
menempel ke branch dan mudah hilang. Masuk ke branch dulu:

```bash
cd ~/asv_ws/src/orbslam3_ros2
git checkout main
git pull
```

Setelah itu prosedur bagian A berlaku seperti biasa.

#### Kalau pull ditolak karena perubahan lokal

Pesan `local changes would be overwritten` berarti ada file yang berbeda dari
versi GitHub. Jangan langsung `git checkout .` — itu menghapus penyesuaian
yang mungkin dibutuhkan. Periksa dulu:

```bash
git status --short
git diff
```

Kalau perubahannya perlu, commit dulu, baru pull. Kalau tidak, baru dibuang.

Pencegahan: simpan konfigurasi spesifik per-mesin di file terpisah
(`nav2_params_jetson.yaml`, `calib_imx219.yaml`) dan pilih lewat argumen saat
menjalankan node, sehingga dua mesin tidak pernah memperebutkan file yang sama.

---

### C. Aturan

1. **Cek prompt sebelum `git push`.** Git bekerja pada repo tempat kita
   berdiri. Push dari direktori yang salah menghasilkan
   `Everything up-to-date` tanpa error, padahal tidak ada yang terkirim.
2. **`git log --oneline -1` setelah setiap push.** Kalau nama remote
   (`origin/main` / `origin/master`) muncul sebaris dengan HEAD, commit
   benar-benar sudah sampai GitHub. Pesan sukses di UI VS Code bukan
   konfirmasi yang cukup.
3. **Jangan `git add -A` sebelum melihat `git status --short`.** Ini yang
   dulu membuat `build/` ikut ter-track dan commit menggantung lama.
4. **Commit per perubahan bermakna**, bukan per hari. Riwayat commit menjadi
   catatan kronologis yang bisa dirujuk saat menulis bab metodologi.

---

### D. Cek status semua repo sekaligus

```bash
cd ~/asv_ws && for d in . src/orbslam3_ros2 src/ORB_SLAM3; do
  echo "=== $d"
  git -C $d status --short | head -5
  git -C $d log --oneline -1
done
```

Aman jika ketiganya menampilkan nama remote dan `status` kosong. Perintah yang
sama dipakai untuk memastikan hash di dua mesin sudah identik setelah pull.

---

### E. Yang tidak di-track

`build/`, `install/`, `log/`, `logs/`, `bags/`, serta output SLAM
(`*.ply`, `*.pgm`, `CameraTrajectory.txt`, `KeyFrameTrajectory.txt`).
Lihat `.gitignore`.

Catatan: `build/` sempat ter-commit sebelum dikeluarkan dari tracking, jadi
file-file tersebut masih ada di history dan ukuran `git clone` tetap besar.
Membersihkannya memerlukan penulisan ulang history (`git filter-repo`) dan
tidak dilakukan karena risikonya tidak sepadan.

### F. Setelah clone di mesin baru

`Vocabulary/ORBvoc.txt` di-gitignore, jadi harus diekstrak manual:

```bash
cd ~/asv_ws/src/ORB_SLAM3/Vocabulary
tar -xzf ORBvoc.txt.tar.gz
```

Kalau dilewati, ORB-SLAM3 akan `exit(-1)` saat membaca settings tanpa
menyebutkan vokabulari dalam pesan errornya.