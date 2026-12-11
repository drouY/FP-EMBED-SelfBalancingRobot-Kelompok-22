# Pengujian — Self-Balancing Robot Kelompok 22

> **Disclaimer:** Pada pengerjaan proyek, kelompok kami **tidak melakukan pengujian parameter PWM motor maupun IMU offset**, sehingga folder `test` sebelumnya hanya berisi README kosong. Isi folder ini (README, `test_pwm_motor/`, dan `test_imu_offset/`) disusun **setelah pengerjaan sebagai referensi pengujian yang seharusnya dilakukan**, bukan sebagai bukti bahwa pengujian tersebut sudah dijalankan. Kolom **Hasil** dan **Status** pada tabel uji hardware sengaja dikosongkan karena belum ada data pengukuran. Sebagai catatan, tidak ada hasil uji pada folder ini yang dapat dijadikan data eksperimen proyek; data eksperimen yang ada hanya yang tercantum pada bagian 6 README utama.

Folder ini berisi dua parameter uji untuk `src/main.cpp`:

| Parameter uji | Folder unit test | Perintah di robot |
| ------------- | ---------------- | ----------------- |
| **PWM motor** | `test_pwm_motor/` | `ml`, `mr`, `invl`, `invr`, `dbl`, `dbr`, `max`, `lift` |
| **IMU offset** | `test_imu_offset/` | `gyro`, `up`, `fwd`, `zero` |

Setiap parameter diuji dua kali: **unit test native** (di laptop, tanpa ESP32) dan **uji hardware** (di robot, tabel di bawah).

## Menjalankan unit test

Tambahkan ke `platformio.ini`:

```ini
[env:native]
platform = native
test_framework = unity
```

```
pio test -e native -f test_pwm_motor
pio test -e native -f test_imu_offset
```

Fungsi di dalam test adalah **salinan** logika `main.cpp` (karena `main.cpp` memakai `Arduino.h`, tidak bisa di-compile di PC). Jika rumus di `main.cpp` diubah, ubah juga salinannya. Di Windows, environment `native` membutuhkan compiler `gcc` (MinGW).

---

## Parameter 1 — PWM motor

**Tujuan:** memastikan kedua motor TT berputar ke arah yang benar, mengetahui PWM minimum agar roda mulai berputar (deadband), dan memastikan batas `maxPwm` bekerja.

**Unit test (`test_pwm_motor`):** deadband ditambahkan ke keluaran PID, tanda arah, pembatas `maxPwm`, deadband berbeda per motor, pin IN dan duty `motor()`, inversi `invL/invR`, laju ramp +20 PWM/detik, dan pengurangan 4 PWM (waktu reaksi) pada hasil `dbl/dbr`.

**Uji hardware** (kolom Hasil dan Status diisi saat pengujian):

| ID | Pengujian | Prosedur | Kriteria lulus | Hasil | Status |
| -- | --------- | -------- | -------------- | ----- | ------ |
| P1 | Arah motor kiri | Roda di udara, kirim `ml` (pulsa PWM 200, 0,8 detik) | Roda kiri berputar maju; jika mundur kirim `invl` | | |
| P2 | Arah motor kanan | Kirim `mr` | Roda kanan berputar maju; jika mundur kirim `invr` | | |
| P3 | Deadband kiri | Kirim `dbl`, kirim `moved` saat roda mulai berputar | Nilai `dbL` tersimpan (catat) | | |
| P4 | Deadband kanan | Kirim `dbr`, kirim `moved` saat roda mulai berputar | Nilai `dbR` tersimpan (catat) | | |
| P5 | Batas PWM | Kirim `max 80`, `max 230`, `max 300` lalu `show` | Nilai dibatasi ke rentang 80–230 | | |
| P6 | Respons ke kemiringan | Roda di udara, kirim `lift`, miringkan robot | Miring depan → roda maju, miring belakang → mundur; berhenti otomatis ≤ 15 detik | | |
| P7 | Selisih kiri-kanan | Bandingkan P3 dan P4 | Selisih `dbL` dan `dbR` dicatat; jika besar, periksa kabel/motor | | |

---

## Parameter 2 — IMU offset

**Tujuan:** mengukur offset (bias) giroskop MPU-6050, memastikan kalibrasi sumbu benar, dan menentukan titik seimbang `sp` sehingga sudut terbaca 0 pada posisi seimbang robot.

**Unit test (`test_imu_offset`):** bias giroskop = rata-rata sampel, rate setelah bias dikurangi, penolakan kalibrasi saat robot bergerak (noise > 1,0 °/s), drift tanpa dan dengan koreksi bias, penerimaan/penolakan `zero` (sudut dalam ±15°, getaran ≤ 6), serta perilaku complementary filter (α ≈ 0,99, konvergen ke akselerometer, mengabaikan akselerometer saat |a| di luar 0,8–1,2 g).

**Uji hardware:**

| ID | Pengujian | Prosedur | Kriteria lulus | Hasil | Status |
| -- | --------- | -------- | -------------- | ----- | ------ |
| I1 | Sensor terbaca | Nyalakan robot, buka serial monitor 115200 | Muncul `MPU found, WHO_AM_I 0x..` | | |
| I2 | Bias giroskop | Robot diam, kirim `gyro` | `OK gyro bias x y z`, noise < 1,0 °/s; catat bias x, y, z | | |
| I3 | Pengulangan bias | Ulangi `gyro` 3 kali | Nilai bias konsisten antar pengulangan (catat) | | |
| I4 | Deteksi sumbu | Kirim `up`, miringkan ±30° ke depan, kirim `fwd` | `OK axes found`, tilt 15–60° | | |
| I5 | Titik seimbang | Tahan robot di posisi seimbang, kirim `zero` | `OK balance point`, sudut dalam ±15°; catat `sp` | | |
| I6 | Drift sudut | Robot diam 60 detik, amati `angle` di status | Sudut tidak bergeser menjauh dari `sp` (catat selisih awal dan akhir) | | |
| I7 | Tanda sudut | Miringkan robot ke depan lalu ke belakang | Sudut naik saat miring ke depan, turun saat ke belakang | | |

Parameter saat pengujian (isi dari `show` atau `/report`): `Kp = ___  Ki = ___  Kd = ___  sp = ___  maxPwm = ___  dbL/dbR = ___/___`
