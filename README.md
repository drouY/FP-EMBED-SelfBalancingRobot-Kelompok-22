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
Robot beroda dua berperilaku seperti **pendulum terbalik** (*inverted pendulum*): sistemnya tidak stabil secara alami, sehingga sedikit kemiringan saja membuat badan robot terus jatuh ke arah miringnya. Agar tetap tegak, robot harus mengukur sudut kemiringannya secara terus-menerus, lalu menggerakkan roda ke arah jatuhnya badan sehingga titik tumpu kembali berada di bawah pusat massa. Proses ini harus dilakukan cepat dan berulang (pada proyek ini 200 kali per detik), sehingga membutuhkan pembacaan sensor yang bersih dari *noise* dan kontroler umpan balik yang tepat.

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
| 1 | Mikrokontroler | ESP32-S3 DevKitC-1 [varian: ...] | 1 | Rp[...] | Rp[...] |
| 2 | Sensor IMU | MPU-6050 (akselerometer + giroskop, I2C) | 1 | Rp[...] | Rp[...] |
| 3 | Motor driver | L298N | 1 | Rp[...] | Rp[...] |
| 4 | Motor DC | TT gearbox motor + roda | 2 | Rp[...] | Rp[...] |
| 5 | Baterai | 3S 18650 (± 11,1 V) + *holder* | 3 | Rp[...] | Rp[...] |
| 6 | BMS dan *fuse* | BMS 3S [dan *fuse* [...] A] | 1 | Rp[...] | Rp[...] |
| 7 | Regulator | Step-down LM2596 (diset 5,00 V) | 1 | Rp[...] | Rp[...] |
| 8 | Saklar | KCD1 | 1 | Rp[...] | Rp[...] |
| 9 | Material sasis | [Akrilik / PCB / lainnya], [... tingkat] | 1 set | Rp[...] | Rp[...] |
| 10 | Kabel, baut, *standoff*, dll. | - | - | Rp[...] | Rp[...] |
| | | | | **Total** | **Rp[...]** |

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

![Foto robot](assets/foto_robot.jpg)

TODO: jelaskan susunan tingkat sasis, posisi baterai (massa di tingkat atas membuat robot jatuh lebih lambat sehingga lebih mudah diseimbangkan), posisi IMU, dan ukuran roda.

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

### 5.3 Pencatatan Data

| Data | Lokasi | Keterangan |
|---|---|---|
| Pengaturan dan kalibrasi | Memori `Preferences` | Tetap tersimpan saat daya mati |
| `history.csv` | LittleFS | Satu baris per percobaan (parameter dan hasil) |
| `lastrun.csv` | LittleFS | Sudut, laju sudut, dan keluaran 20 detik terakhir |
| *Report* lengkap | Halaman web `/report` atau perintah serial `report` | Kalibrasi, riwayat, dan kejadian *reset* |

---

## 6. Hasil Pengujian dan Data Eksperimen

### 6.1 Grafik Serial Plotter

**a. Perbandingan sudut *raw* (akselerometer) vs *filtered* (complementary filter)**

![Sudut raw vs filtered](assets/plot_raw_vs_filtered.png)

**b. Respons osilasi sudut saat menjaga keseimbangan**

![Respons sudut saat seimbang](assets/plot_respons_seimbang.png)

Disclaimer untuk kedua grafik ini diambil menggunakan hasil dari print lastrun.csv karena kami tidak sempat melakukan pengecekan menggunakan serial plotter, sehingga grafik ditampilkan menggunakan hasil otomatis bersumber dari lastrun.csv yang dibuat di excel

**c. Perbandingan sebelum dan sesudah tuning**

| Kondisi | Kp | Ki | Kd | Grafik |
|---|---|---|---|---|
| Sebelum tuning | [...] | [...] | [...] | `assets/sebelum_tuning.png` |
| Sesudah tuning | [...] | [...] | [...] | `assets/sesudah_tuning.png` |

### 6.2 Tabel Pengujian Performa di Lintasan

Panjang lintasan: [...] m. Jarak diukur dengan [meteran] dan waktu dengan [*stopwatch*], karena robot tidak memakai *encoder*.

| Percobaan | Jarak Tempuh (m) | Waktu Tempuh (s) | Kecepatan (m/s) | Status |
|---|---|---|---|---|
| 1 | [...] | [...] | [...] | [Berhasil / Jatuh] |
| 2 | [...] | [...] | [...] | [Berhasil / Jatuh] |
| 3 | [...] | [...] | [...] | [Berhasil / Jatuh] |
| ... | | | | |
| n | [...] | [...] | [...] | [Berhasil / Jatuh] |

Ringkasan: dari [n] percobaan, [...] berhasil ([...] %), jarak rata-rata [...] m, dan kecepatan rata-rata [...] m/s.

TODO: jelaskan cara robot dibuat berjalan maju pada lintasan (misalnya `sp` digeser sedikit ke depan sehingga robot condong dan maju) dan nilai yang dipakai.

---

## 7. Analisis Kendala dan Evaluasi

> Tabel berikut berisi contoh kendala yang umum pada robot jenis ini dan sesuai dengan fitur di kode. Ubah sesuai kendala yang benar-benar kalian alami, lengkap dengan data atau pengamatan.

| No | Kendala | Penyebab | Solusi yang Diterapkan |
|---|---|---|---|
| 1 | Motor tidak bergerak pada PWM kecil | *Deadzone* motor TT pada L298N | Kalibrasi *deadband* tiap motor (`dbl`, `dbr`) dan menambahkannya pada keluaran PID |
| 2 | Sudut berisik / robot bergetar | Getaran motor dan mekanik terbaca IMU | IMU dipasang kaku, DLPF 42 Hz, *complementary filter*, dan penurunan `Kd` saat bergetar cepat |
| 3 | Robot terus menyetir ke satu arah | Titik berat tidak simetris sehingga `sp` tidak 0° | Kalibrasi `zero` dan penyetelan `sp` |
| 4 | Robot cepat jatuh / tidak sempat dikoreksi | Pusat massa terlalu rendah dan kemiringan terlalu cepat | Baterai dipindah ke tingkat atas (pusat massa lebih tinggi sehingga jatuh lebih lambat) |
| 5 | Performa turun atau robot *reset* saat baterai melemah | Tegangan baterai turun / *brownout* | Baterai diisi penuh sebelum uji, *brownout* dicatat di `events.txt`, dan `maxPwm` dibatasi |
| 6 | Goyangan kecil walau sudah dituning | *Backlash* pada gearbox TT | Diterima sebagai batas perangkat keras |
| 7 | Robot perlahan bergeser | Tidak ada *encoder* (tidak ada kontrol posisi/kecepatan) | Diterima; solusi lanjutan: menambah *encoder* dan kontrol kecepatan |
| 8 | [Kendala lain] | [...] | [...] |

### Evaluasi
TODO: bahas apa yang berjalan baik, apa yang belum sesuai target (bandingkan dengan bagian 2.3), dan rencana perbaikan.

---

## 8. Kesimpulan dan Video Demonstrasi

### 8.1 Kesimpulan
TODO: ringkas pencapaian terhadap target performa. Contoh poin yang bisa diisi data kalian:
- *Complementary filter* ([τ = 0,5 s]) berhasil meredam *noise* sudut akselerometer tanpa *drift* giroskop.
- Kontrol PID dengan parameter akhir `Kp = [...]`, `Ki = [...]`, `Kd = [...]` membuat robot seimbang selama [...] detik.
- Robot menempuh lintasan [...] m dalam [...] detik dengan tingkat keberhasilan [...] %.
- Keterbatasan: [tanpa *encoder*, *backlash*, dst.].

### 8.2 Video Demonstrasi
[Tonton video demo robot berjalan saat uji coba](https://[tautan-video])

---

## Lampiran A. Cara Menjalankan

**Prasyarat:** VSCode dengan PlatformIO, board ESP32-S3 (kabel USB ke port **UART**).

`platformio.ini`:
```ini
[env:esp32s3]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
monitor_filters = send_on_enter
monitor_echo = yes
board_build.filesystem = littlefs
; Untuk port "USB", aktifkan:
; build_flags = -DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1
```

```bash
pio run -t upload
pio device monitor
```

**Kontrol lewat WiFi:** sambungkan ke WiFi `BalanceBot` (password `balance123`), lalu buka http://192.168.4.1. Perintah yang sama dapat diketik di Serial Monitor, dan `stop` selalu berfungsi. Untuk memakai *hotspot* HP (2,4 GHz), isi `HOTSPOT_SSID` dan `HOTSPOT_PASS` di `src/main.cpp`, lalu ketik `ip` di Serial Monitor untuk mengetahui alamatnya.

## Lampiran B. Prosedur Kalibrasi

Kalibrasi tersimpan di memori dan tidak hilang saat daya mati.

| # | Langkah | Perintah | Berhasil jika |
|---|---|---|---|
| 1 | Letakkan robot diam, jangan disentuh | `gyro` | `OK gyro bias`, *noise* < 1,0 |
| 2 | Tahan robot tegak | `up` | Tertangkap |
| 3 | Miringkan ±30° ke sisi yang disebut "depan", tahan | `fwd` | `OK axes found` |
| 4 | Roda di udara, tiap roda harus berputar maju | `ml`, `mr` (`invl`, `invr` bila terbalik) | Kedua roda maju |
| 5 | Tahan robot di posisi terasa tanpa bobot | `zero` | `OK balance point` |
| 6 | Roda di lantai, robot ditahan ringan; kirim `moved` saat roda mulai berputar | `dbl`, `dbr` | *Deadband* tersimpan |
| 7 | Roda di udara, miringkan robot | `lift` | Roda mengikuti kemiringan |
| 8 | Di lantai, tegakkan robot lalu lepas pelan | `run` | Robot seimbang |

Perintah manual: `kp 22`, `kd 0.8`, `ki 40`, `sp -1.5`, `max 200`, `dbl 55`, `dbr 50`, `show`, `reset`, `best`, `apply`, `auto`.

## Lampiran C. Struktur Repository

```
FP-Embed-SelfBalancingRobot-Kelompok[Nomor]/
├── src/
│   ├── main.cpp          # Program utama (kontrol, filter, web, kalibrasi)
│   ├── math3d.h          # Perhitungan orientasi / sumbu IMU
│   ├── tuner.h           # Auto-tuner
│   └── web_page.h        # Halaman web kontrol
├── test/                 # Kode kalibrasi dan pengujian terpisah (offset IMU, tes PWM motor)
├── assets/               # Skematik, blok diagram, foto robot, grafik Serial Plotter
├── platformio.ini
└── README.md
```

## Lampiran D. Referensi

1. InvenSense, *MPU-6000 and MPU-6050 Product Specification and Register Map*.
2. Espressif Systems, *ESP32-S3 Technical Reference Manual* dan dokumentasi Arduino-ESP32, https://docs.espressif.com/
3. K. Ogata, *Modern Control Engineering*, Pearson.
4. PlatformIO Documentation, https://docs.platformio.org/
5. [Referensi *self-balancing robot* / *complementary filter* yang dipakai]
