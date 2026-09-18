## Prosedur Commit & Push

Workspace ini berisi dua submodule yang punya repo sendiri:

| Path | Repo |
|---|---|
| `src/orbslam3_ros2` | `Arya-Fadhilah/ORB_SLAM3_ROS2` |
| `src/ORB_SLAM3` | `Arya-Fadhilah/ORB_SLAM3` |
| selain itu (`nav2_test/`, akar `asv_ws`) | repo parent |

Commit di parent **hanya menyimpan pointer** ke commit submodule, bukan isi
filenya. Jadi mengedit file di dalam submodule lalu commit di parent saja
**tidak** menyimpan kode tersebut ke GitHub.

### Edit di dalam submodule

Urutannya dari dalam ke luar. Jangan dibalik: kalau parent di-push duluan,
pointer-nya menunjuk ke commit yang belum ada di GitHub dan clone akan gagal.

```bash
# 1. submodule
cd ~/asv_ws/src/orbslam3_ros2
git status --short
git add -A
git commit -m "<pesan yang menjelaskan perubahan>"
git push
git log --oneline -1          # harus muncul origin/main

# 2. parent, untuk menyimpan pointer baru
cd ~/asv_ws
git add -A
git commit -m "Update pointer submodule orbslam3_ros2"
git push
git log --oneline -1          # harus muncul origin/main
```

### Edit di parent saja

```bash
cd ~/asv_ws
git status --short
git add -A
git commit -m "<pesan>"
git push
git log --oneline -1
```

### Aturan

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

### Cek status semua repo sekaligus

```bash
cd ~/asv_ws && for d in . src/orbslam3_ros2 src/ORB_SLAM3; do
  echo "=== $d"
  git -C $d status --short | head -5
  git -C $d log --oneline -1
done
```

Aman jika ketiganya menampilkan nama remote dan `status` kosong.

### Yang tidak di-track

`build/`, `install/`, `log/`, `logs/`, `bags/`, serta output SLAM
(`*.ply`, `*.pgm`, `CameraTrajectory.txt`, `KeyFrameTrajectory.txt`).
Lihat `.gitignore`.

Catatan: `build/` sempat ter-commit sebelum dikeluarkan dari tracking, jadi
file-file tersebut masih ada di history dan ukuran `git clone` tetap besar.
Membersihkannya memerlukan penulisan ulang history (`git filter-repo`) dan
tidak dilakukan karena risikonya tidak sepadan.