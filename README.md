# FP-Embed-SelfBalancingRobot-Kelompok-22

## 1. Judul dan Identitas Kelompok

**Judul Proyek:** Self-Balancing Robot Beroda Dua Berbasis ESP32-S3 dengan Kontrol PID dan Complementary Filter

**Kelompok:** 22

**Mata Kuliah:** Sistem Tertanam

| No | Nama | NRP |
|---|---|---|
| 1 | Jordi | 5024241029 |
| 2 | Danendra Nusi Putra Rahanda | 5024241052 |
| 3 | Muhammad Syaiful Kalam | 5024241093 |

---

## 2. Latar Belakang dan Tujuan

### 2.1 Latar Belakang
Robot beroda dua berperilaku seperti **pendulum terbalik** (*inverted pendulum*) yang memiliki arti sistemnya tidak stabil secara alami, sehingga sedikit kemiringan saja membuat badan robot terus jatuh ke arah miringnya. Supaya tetap tegak, robot harus mengukur sudut kemiringannya secara berulang kali, lalu menggerakkan roda ke arah jatuhnya badan sehingga titik tumpu kembali berada di bawah pusat massa. Proses ini harus dilakukan cepat dan berulang, sehingga membutuhkan pembacaan sensor yang bersih dari *noise* dan kontroler umpan balik yang tepat.

### 2.2 Tujuan
- Merancang robot beroda dua yang dapat menyeimbangkan dirinya tanpa jatuh.
- Menerapkan penggabungan data IMU (*complementary filter*) untuk meredam *noise* dan *drift*.
- Menerapkan kontrol PID dan melakukan *tuning* parameter.
- Menguji robot berjalan maju pada lintasan tanpa jatuh.

### 2.3 Target Performa

| Parameter | Target |
|---|---|
| Waktu seimbang di tempat | ≥ 15 detik |
| Jarak tempuh maju tanpa jatuh | ≈ 10 meter |
| Kecepatan berjalan maju | ≈ 5-10 m/s |

---

## 3. Spesifikasi Hardware dan Bill of Materials (BOM)

| No | Komponen | Spesifikasi | Jumlah | Harga Satuan | Subtotal |
|---|---|---|---|---|---|
| 1 | Mikrokontroler | ESP32-S3 | 1 | Rp140.000 | Rp140.000 |
| 2 | Sensor IMU | Modul GY-521 (MPU-6050, akselerometer + giroskop, I2C, 3V3) | 1 | Rp35.000 | Rp35.000 |
| 3 | Motor driver | L298N dual H-bridge (jumper ENA/ENB dilepas) | 1 | Rp20.000 | Rp20.000 |
| 4 | Motor DC | TT gearbox motor + roda (kiri dan kanan) | 2 | Rp25.000 | Rp50.000 |
| 5 | Baterai | 3S 18650 (± 11,1 V) + *holder* | 3 | Rp15.000 | Rp45.000 |
| 6 | Regulator | Step-down LM2596 (diset 5,00 V) | 1 | Rp10.000 | Rp10.000 |
| 7 | Saklar | KCD1 | 1 | Rp7.500 | Rp7.500 |
| 8 | Material sasis | 3D Print | 1 set | Rp18.000 | Rp18.000 |
| 9 | PCB | PCB lubang 9 x 13 cm | 1 | Rp15.000 | Rp15.000 |
| 10 | Kabel | Kabel jumper dan kabel daya AWG single wire | 1 set | Rp20.000 | Rp20.000 |
| 11 | Baut dan mur | M3 x 3 mm | 1 set | Rp15.000 | Rp15.000 |
| | | | | **Total** | **Rp375.500** |

---

## 4. Arsitektur Sistem dan Wiring

### 4.1 Blok Diagram Sistem

![Blok diagram sistem](assets/blok_diagram.png)

Robot mendapat daya dari baterai 3S 18650 (11,1–12,6 V) yang dinyalakan dan dimatikan melalui switch KCD1. Dari switch, daya dibagi menjadi dua jalur, yaitu langsung ke driver L298N untuk menggerakkan motor, dan ke LM2596 untuk diturunkan menjadi 5 V sebagai catu ESP32-S3.

Sensor MPU-6050 mendapat suplai 3,3 V dari ESP32-S3 dan mengirimkan data gerak melalui komunikasi I2C. ESP32-S3 mengolah data tersebut menjadi sudut kemiringan, menghitung koreksi dengan PID, lalu mengirim sinyal kontrol ke L298N. Driver kemudian menggerakkan motor TT kiri dan kanan agar robot tetap seimbang. Perubahan kemiringan dibaca kembali oleh sensor, sehingga proses ini berulang terus.

### 4.2 Skematik Rangkaian

![Skematik rangkaian](assets/skematik.png)

### 4.3 Tabel Pinout

| Komponen | Pin ESP32-S3 | Keterangan |
|---|---|---|
| MPU-6050 SDA | GPIO 8 | I2C (400 kHz) |
| MPU-6050 SCL | GPIO 9 | I2C |
| MPU-6050 VCC / GND | 3V3 / GND | Alamat I2C `0x68` |
| L298N ENA | GPIO 4 | PWM motor kiri (jumper ENA dilepas) |
| L298N IN1 / IN2 | GPIO 5 / GPIO 6 | Arah motor kiri |
| L298N ENB | GPIO 7 | PWM motor kanan (jumper ENB dilepas) |
| L298N IN3 / IN4 | GPIO 15 / GPIO 16 | Arah motor kanan |
| GND enclosure baterai | - | Langsung ke LM2596 IN− |
| LM2596 IN+ | - | Ditarik ke terminal +12V L298N (setelah switch) |
| LM2596 IN− | - | Ditarik ke terminal GND L298N |
| LM2596 OUT+ | 5V | Catu daya ESP32-S3 |
| LM2596 OUT− | GND | GND ESP32-S3 |

### 4.4 Power Management (Daya Logika dan Daya Motor)

| Jalur | Sumber | Tegangan | Beban |
|---|---|---|---|
| Daya motor | Baterai 3S → saklar KCD1 → terminal +12V L298N | ± 11,1 V (9–12,6 V) | Motor TT melalui L298N |
| Daya logika ESP32-S3 | Terminal +12V L298N → LM2596 → pin 5V ESP32-S3 | 5,00 V (diset dengan multimeter *sebelum* dihubungkan) | ESP32-S3 |
| Daya sensor | Regulator 3V3 ESP32-S3 | 3,3 V | MPU-6050 |
| Logika L298N | Regulator 5 V bawaan L298N (*jumper* tetap terpasang) | 5 V | Rangkaian logika driver |

![Skema power management](assets/power_management.png)

### 4.5 Desain Mekanik

![Foto robot](assets/foto_robot.jpeg)

Sasis robot dicetak dengan 3D print dan terdiri atas tiga tingkat yang dijepit oleh dua panel samping. Tingkat atas berisi baterai dan saklar, sedangkan modul step-down LM2596 dipasang menggantung di bawah tingkat ini. Tingkat tengah berisi ESP32-S3 dan sensor IMU MPU-6050. Tingkat bawah berisi driver L298N, dengan motor dan roda di sisi kiri dan kanannya.

Baterai diletakkan paling atas karena komponen ini paling berat. Massa yang tinggi membuat robot jatuh lebih lambat, sehingga pengendali punya lebih banyak waktu untuk mengoreksi dan robot lebih mudah diseimbangkan.

IMU dipasang di tingkat tengah, dekat bagian tengah robot, agar sudut kemiringan terbaca dengan baik. Roda berdiameter [66 mm] sehingga cukup besar untuk menjaga kontak yang stabil dengan lantai.

---

## 5. Implementasi Metode (Inti Teknis)

Program utama berada di `src/main.cpp`, ditambah `math3d.h` (perhitungan orientasi), `tuner.h` (*auto-tuner*), dan `web_page.h` (halaman kontrol web). Siklus kontrol berjalan sebagai *task* FreeRTOS pada core 1 dengan periode **5 ms (200 Hz)** memakai `vTaskDelayUntil()`, sedangkan *web server* dan perintah serial berjalan di `loop()`. Perintah dikirim ke *task* kontrol lewat *queue*, dan log dilindungi *mutex*.

### 5.1 Akuisisi Data dan Filtering

**Konfigurasi MPU-6050**

| Parameter | Nilai |
|---|---|
| Akselerometer | ±2 g (16384 LSB/g) |
| Giroskop | ±500 °/s (65,5 LSB/(°/s)) |
| *Low-pass filter* internal (DLPF) | 42 Hz |
| Frekuensi baca | 200 Hz |

**Deteksi sumbu otomatis.** IMU boleh dipasang dengan orientasi apa saja. Pada kalibrasi, robot ditegakkan (`up`) lalu dimiringkan ke depan ±30° (`fwd`), dan program (`math3d.h`) menghitung arah sumbu "atas", "depan", dan "kiri" robot dalam koordinat sensor. Sudut dari akselerometer dihitung dengan:

```
accAngle = atan2( -(acc · fwd), (acc · up) )
```

dan laju sudut dari giroskop adalah `rate = (gyro − gyroBias) · left`.

**Complementary filter.** Akselerometer akurat dalam jangka panjang tetapi berisik oleh getaran motor, sedangkan giroskop halus tetapi mengalami *drift*. Keduanya digabungkan:

```
α     = τ / (τ + dt)               (τ = 0,5 s, dt = 5 ms, sehingga α ≈ 0,99)
angle = α × (angle + rate × dt) + (1 − α) × accAngle
```

Giroskop mendominasi untuk perubahan cepat, sedangkan akselerometer perlahan mengoreksi *drift*. Koreksi akselerometer hanya dipakai saat besar vektor percepatan antara 0,8 g dan 1,2 g, sehingga pembacaan saat robot tersentak (percepatan non-gravitasi) diabaikan. *Bias* giroskop didapat dari rata-rata 600 sampel saat robot diam (`gyro`).

Kami memilih complementary filter dibanding Kalman karena filter ini jauh lebih ringan secara komputasi, sehingga cocok dijalankan pada mikrokontroler dengan sumber daya terbatas dan loop yang cepat. Filter ini juga hanya memiliki satu parameter, yaitu konstanta waktu τ, sehingga proses tuning-nya sederhana tanpa perlu menyetel matriks kovarians atau memodelkan noise secara akurat seperti pada Kalman. Dengan menggabungkan giroskop yang responsif namun drift dan akselerometer yang stabil dalam jangka panjang namun berisik, filter ini sudah memberikan estimasi sudut yang memadai untuk kebutuhan kami.

### 5.2 Sistem Kontrol

**Algoritma PID** (dihitung tiap 5 ms):

```
error  = angle − sp
I      = clamp( I + Ki × error × dt , −80, +80 )     // anti-windup
u      = Kp × error + I + Kd × rate
```

Suku turunan memakai laju sudut `rate` langsung dari giroskop (turunan atas pengukuran), sehingga lebih halus dibanding menurunkan *error* secara numerik. Robot condong ke depan (`error > 0`) → roda maju, dan sebaliknya.

**Pembentukan keluaran PWM** (`shape()`):
- Jika `|u| < 0,5` keluaran 0.
- Jika tidak, `PWM = |u| + deadband`, dengan *deadband* masing-masing motor (`dbL`, `dbR`) hasil kalibrasi untuk mengatasi *deadzone* motor TT.
- PWM dibatasi `maxPwm` (default 220 dari 255) untuk melindungi motor yang tegangan nominalnya jauh di bawah tegangan baterai.
- Frekuensi PWM 1 kHz (lebih besar torsinya pada kombinasi L298N dan motor TT).

**Pengaman.** Jika `|angle − sp|` lebih dari 35°, robot dianggap jatuh dan motor dimatikan otomatis. Bila sensor I2C gagal 10 kali beruntun, proses dihentikan dan bus I2C di-*reset*.

**Setpoint kesetimbangan (`sp`).** Titik seimbang robot tidak selalu tepat 0° karena pusat massa tidak simetris. Nilainya didapat dari perintah `zero` (robot ditahan di posisi terasa tanpa bobot) dan disimpan di memori.

**Proses tuning.** Langkah yang dipakai:
1. Atur `sp` sampai robot tidak terus menyetir ke satu arah.
2. Naikkan `Kp` sampai robot mulai berosilasi.
3. Naikkan `Kd` sampai osilasi tenang.
4. Tambahkan `Ki` sedikit untuk mengurangi kemiringan yang menetap.

Setelah setiap percobaan, program mencetak ringkasan (durasi, *error* rata-rata, RMS, frekuensi ayunan, tingkat saturasi PWM) beserta satu saran perubahan parameter (`apply`). Program juga punya fitur **AUTO-TUNE** yang mengubah satu parameter (`sp`, `Kp`, `Kd`, `Ki`) per percobaan dan hanya mempertahankannya bila skor membaik (`skor = durasi − 0,05 × RMS − |rata-rata keluaran|`), sampai robot bertahan 20 detik.

**Parameter akhir:**

| Parameter | Nilai awal (default) | Nilai akhir |
|---|---|---|
| `Kp` | 18 | 24 |
| `Ki` | 0 | 0 |
| `Kd` | 0,6 | 0,85 |
| `sp` (setpoint sudut) | hasil `zero` | 13,3° |
| `maxPwm` | 220 | 210 |
| `dbL` / `dbR` (*deadband*) | 70 / 70 | 70 / 70 |

Berdasarkan hasil tuning, angka atau value ini yang menurut kami cocok dengan bobot robot dan paling mulus transisi dari kick start motor hingga saat menyeimbangkan robotnya.

---

## 6. Hasil Pengujian dan Data Eksperimen

### 6.1 Grafik Serial Plotter

**a. Perbandingan sudut *raw* (akselerometer) vs *filtered* (complementary filter)**

![Sudut raw vs filtered](assets/plot_raw_vs_filtered.png)

**b. Respons osilasi sudut saat menjaga keseimbangan**

![Respons sudut saat seimbang](assets/plot_respons_seimbang.png)

Disclaimer untuk kedua grafik ini diambil menggunakan hasil dari print lastrun.csv karena kami tidak sempat melakukan pengecekan menggunakan serial plotter, sehingga grafik ditampilkan menggunakan hasil otomatis bersumber dari lastrun.csv yang dibuat di excel

### 6.2 Tabel Pengujian Performa

Pengujian pada tahap ini bertujuan untuk melihat hasil uji pada kemampuan dasar robot, yaitu apakah robot sudah mampu berdiri dan bergerak dengan stabil.

| Percobaan | Skenario | Hasil | Status |
|---|---|---|---|
| 1 | Menyeimbangkan diri di tempat | Robot berdiri selama kurang lebih 10-15 detik dengan simpangan sudut sekitar ±2,5° dan sempat pulih dari gangguan kecil, lalu jatuh | Berdiri |
| 2 | Berjalan maju dengan `sp` digeser | Robot sempat bergerak maju | Belum stabil |

robot sudah mampu berdiri dan sempat bergerak maju, tetapi belum dapat menjaga keseimbangan dan bergerak secara stabil dan konsisten dalam waktu lama. Asumsi kami untu kendala utamanya satt sedang melakukan pengujian adalah komponen yang rusak atau korsleting serta kesalahan pemasangan, sehingga waktu penyetelan parameter kendali menjadi terbatas.

---

## 7. Analisis Kendala dan Evaluasi

| No | Kendala | Penyebab | Solusi yang Diterapkan |
|---|---|---|---|
| 1 | Motor tidak bergerak pada PWM kecil | *Deadzone* motor TT pada L298N | Kalibrasi *deadband* tiap motor (`dbl`, `dbr`) dan menambahkannya pada keluaran PID |
| 2 | Sudut berisik / robot bergetar | Getaran motor dan mekanik terbaca IMU | IMU dipasang kaku, DLPF 42 Hz, *complementary filter*, dan penurunan `Kd` saat bergetar cepat |
| 3 | Robot cepat jatuh / tidak sempat dikoreksi | Pusat massa terlalu rendah dan kemiringan terlalu cepat | Baterai dipindah ke tingkat atas (pusat massa lebih tinggi sehingga jatuh lebih lambat) |
| 4 | Performa turun atau robot *reset* saat baterai melemah | Tegangan baterai turun / *brownout* | Baterai diisi penuh sebelum uji, *brownout* dicatat di `events.txt`, dan `maxPwm` dibatasi |
| 5 | Goyangan kecil walau sudah dituning | *Backlash* pada gearbox TT | Diterima sebagai batas perangkat keras |

### Evaluasi
Secara keseluruhan, robot berhasil menyeimbangkan diri dan sempat dapat berjalan, sehingga estimasi sudut dengan complementary filter dan pengendalian motor terbukti berfungsi. Namun, hasilnya belum sepenuhnya sesuai target. Robot belum bisa menjaga keseimbangan secara konsisten dalam waktu lama, dan kemampuan berjalannya masih belum stabil. Selama proses pembuatan, waktu banyak tersita oleh troubleshooting karena beberapa komponen rusak atau mengalami korsleting sehingga harus diganti berulang kali. Sebagian masalah ini disebabkan oleh human error, yaitu rangkaian tidak diuji terlebih dahulu di papan percobaan dan langsung dipasang pada badan robot, baru kemudian diuji. Akibatnya, kesalahan pada kabel atau komponen baru ketahuan setelah semuanya terpasang, dan waktu untuk menyetel parameter kendali menjadi terbatas. Untuk perbaikan ke depan, rangkaian akan diuji lebih dulu per bagian (sensor, driver, dan motor) sebelum dipasang ke robot, sambungan kabel jumper akan diganti dengan sambungan solder dan jalur daya diberi isolasi agar tidak mudah korslet, lalu parameter pengendali dan nilai τ akan disetel ulang secara bertahap agar robot lebih stabil dan dapat berjalan dengan lebih baik.

---

## 8. Kesimpulan dan Video Demonstrasi

### 8.1 Kesimpulan
Kesimpulan yang dapat kami ambil dari apa yang telah kami rangkai, robot yang dirancang sudah menjawab tujuan proyek, karena robot mampu menyeimbangkan diri dan sempat dapat berjalan dengan memanfaatkan ESP32-S3, sensor MPU-6050, complementary filter, dan kontrol PID. Walaupun memang kestabilan dan kemampuan berjalannya belum optimal dan belum seluruhnya sesuai target. Proses pembuatan banyak terhambat oleh komponen yang rusak atau korsleting serta kesalahan pemasangan akibat rangkaian tidak diuji lebih dulu sebelum dipasang ke robot, sehingga troubleshooting dan penggantian komponen berulang kali menyita waktu penyetelan. Dengan pengujian rangkaian per bagian dan penyetelan ulang parameter kendali, robot diharapkan dapat bekerja lebih stabil kedepannya.

### 8.2 Video Demonstrasi
[Klik untuk melihat demonstraasi robot](https://drive.google.com/file/d/1rcnjQZ57ve4WYzL5ugcE16TPIUAmjxVH/view?usp=drive_link)

---

## Referensi

1. InvenSense, *MPU-6000 and MPU-6050 Product Specification and Register Map*.
2. Espressif Systems, *ESP32-S3 Technical Reference Manual* dan dokumentasi Arduino-ESP32, https://docs.espressif.com/
3. K. Ogata, *Modern Control Engineering*, Pearson.
4. PlatformIO Documentation, https://docs.platformio.org/
