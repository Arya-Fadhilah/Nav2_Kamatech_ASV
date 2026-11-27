# Perbaikan blok derau GPS di `asv.urdf.xacro`

## Temuan yang mendasarinya

Dari `gz-sensors/src/NavSatSensor.cc` cabang `gz-sensors7` (yang dipakai
Gazebo Garden), di dalam `Update()`:

```cpp
this->SetLatitude(GZ_DTOR(iter->second->Apply(this->Latitude().Degree())));
this->SetLongitude(GZ_DTOR(iter->second->Apply(this->Longitude().Degree())));
...
this->SetAltitude(iter->second->Apply(this->Altitude()));
```

Derau horizontal diterapkan pada nilai dalam **derajat**. Derau vertikal
diterapkan pada `Altitude()`, yang memang dalam **meter**.

Jadi `<stddev>2.1</stddev>` pada `horizontal` berarti **2,1 derajat**,
sekitar 233 km. Itu penjelasan tunggal untuk galat 2,4 juta meter,
crash zona UTM di `navsat_transform_node`, dan semua gejala turunannya.

Satu akibat lain dari file yang sama: `gz.msgs.NavSat` tidak punya medan
kovarians sama sekali, jadi `position_covariance` nol pada `NavSatFix`
**tidak bisa** diperbaiki dari xacro. Itu tugas node `gps_covariance`.

## Konversi

Di lintang -33,724223 (WGS84):

| | meter per derajat |
|---|---|
| lintang (meridian) | 110 917,4 |
| bujur (paralel) | 92 682,3 |

SDF cuma menyediakan **satu** nilai `horizontal` untuk lintang dan bujur
sekaligus, padahal satu derajat bujur lebih pendek dari satu derajat
lintang. Jadi elips galat tidak bisa dibuat bundar; ini batasan Gazebo,
bukan pilihan desain, dan layak ditulis satu kalimat di bab metodologi.

Nilai yang dipakai adalah rata-rata geometrik kedua skala, supaya besar
galat 2D secara keseluruhan tetap benar:

- `2.07e-5` derajat → 2,30 m arah utara, 1,92 m arah timur
- `1.48e-5` derajat untuk bias dinamis → 1,64 m / 1,37 m

## Blok pengganti

Ganti blok sensor navsat di `asv.urdf.xacro` dengan ini:

```xml
<sensor name="navsat" type="navsat">
  <always_on>1</always_on>
  <update_rate>1.0</update_rate>
  <gz_frame_id>wamv/gps_link</gz_frame_id>
  <gps>
    <position_sensing>
      <horizontal>
        <noise type="gaussian">
          <mean>0.0</mean>
          <!-- DERAJAT, bukan meter. 2.07e-5 deg ~ 2,1 m di lintang ini. -->
          <stddev>2.07e-5</stddev>
          <!-- Galat GNSS berkorelasi waktu, bukan derau putih. Tanpa
               dynamic_bias, EKF bisa merata-ratakannya sampai hilang dan
               GPS jadi jauh lebih baik dari kenyataan. Jangan dibuang. -->
          <dynamic_bias_stddev>1.48e-5</dynamic_bias_stddev>
          <dynamic_bias_correlation_time>300.0</dynamic_bias_correlation_time>
        </noise>
      </horizontal>
      <vertical>
        <noise type="gaussian">
          <mean>0.0</mean>
          <!-- METER di sini, karena altitude memang meter. -->
          <stddev>4.0</stddev>
        </noise>
      </vertical>
    </position_sensing>
  </gps>
</sensor>
```

`update_rate` diturunkan dari 20 Hz ke 1 Hz. GNSS genggam kelas
GPSMAP 65S memang 1 Hz, dan EKF yang menerima 20 fix per detik jauh lebih
baik dari sistem yang kamu bangun sebenarnya.

## Verifikasi setelah build ulang

```bash
ros2 topic hz /wamv/sensors/gps/gps/fix     # harus ~1, bukan 20
ros2 topic echo /wamv/sensors/gps/gps/fix --once
```

Lintang dan bujur harus tetap di sekitar nilai `<spherical_coordinates>`
dunia yang berjalan, bergeser beberapa satuan di digit desimal ke-5.
Kalau bergeser di digit pertama atau kedua, konversi derajatnya masih salah.
