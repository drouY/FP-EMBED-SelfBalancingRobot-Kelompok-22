# FP-Embed-SelfBalancingRobot-Kelompok-22

**Praktikum:** Sistem Tertanam
**Tanggal:** 11 December 2026

## Anggota Kelompok

| No | Nama | NRP | Peran |
|---|---|---|---|
| 1 | Jordi | 5024241029 | [mis. Perangkat lunak / kontrol] |
| 2 | Danendra Nusi Putra Rahanda | 5024241052 | [mis. Rangkaian elektronik] |
| 3 | Muhammad Syaiful kalam | 5024241093 | [mis. Mekanik dan pengujian] |

## Daftar Isi

1. [Pendahuluan](#1-pendahuluan)
2. [Alat dan Bahan](#2-alat-dan-bahan)
3. [Dasar Teori](#3-dasar-teori)
4. [Perancangan Sistem](#4-perancangan-sistem)
5. [Perancangan Perangkat Lunak](#5-perancangan-perangkat-lunak)
6. [Kalibrasi dan Pengujian Komponen](#6-kalibrasi-dan-pengujian-komponen)
7. [Tuning PID](#7-tuning-pid)
8. [Hasil dan Analisis](#8-hasil-dan-analisis)
9. [Kesimpulan dan Saran](#9-kesimpulan-dan-saran)
10. [Cara Menjalankan](#10-cara-menjalankan)
11. [Struktur Repository](#11-struktur-repository)
12. [Dokumentasi dan Referensi](#12-dokumentasi-dan-referensi)

---

## 1. Pendahuluan

### 1.1 Latar Belakang
TODO: jelaskan secara singkat apa itu *self-balancing robot* dan mengapa proyek ini relevan dengan mata kuliah (sistem embedded, sensor, dan kontrol).

### 1.2 Tujuan
- Merancang robot beroda dua yang mampu menyeimbangkan dirinya secara mandiri.
- Menerapkan pembacaan IMU, *filtering*, dan kontrol PID pada ESP32-S3.
- [Tambahkan tujuan lain, mis. menerapkan FreeRTOS atau *timer interrupt*.]

### 1.3 Ruang Lingkup dan Batasan
TODO: mis. robot hanya diuji pada permukaan datar, tanpa kendali jarak jauh, dan sebagainya.

---

## 2. Alat dan Bahan

| No | Komponen | Jumlah | Keterangan |
|---|---|---|---|
| 1 | ESP32-S3 DevKit | 1 | [Varian, mis. N16R8] |
| 2 | IMU MPU6500 | 1 | Komunikasi I2C |
| 3 | Driver motor [L298N / TB6612FNG] | 1 | [Sesuaikan] |
| 4 | Motor DC + roda | 2 | [Tipe, mis. JGA25-370] |
| 5 | Baterai [Li-ion / LiPo] | 1 | [Tegangan dan kapasitas] |
| 6 | Modul step-down / regulator | 1 | [Jika ada] |
| 7 | Rangka robot | 1 | [Bahan dan ukuran] |
| 8 | Kabel jumper, breadboard/PCB | - | |

---

## 3. Dasar Teori

### 3.1 Prinsip Self-Balancing (Pendulum Terbalik)
Robot beroda dua menyerupai pendulum terbalik yang secara alami tidak stabil. Agar tetap tegak, robot harus menggerakkan roda ke arah miringnya badan sehingga titik tumpu berada di bawah pusat massa. Sudut kemiringan diukur oleh IMU, lalu diolah kontroler untuk menentukan kecepatan dan arah motor.

### 3.2 Estimasi Sudut dengan IMU
- Akselerometer memberi sudut dari arah gravitasi, tetapi sensitif terhadap *noise* dan getaran.
- Giroskop memberi laju sudut yang halus, tetapi mengalami *drift* seiring waktu.
- Keduanya digabungkan dengan [*complementary filter* / *Kalman filter*]:

```
angle = α × (angle + gyroRate × dt) + (1 − α) × accelAngle
```
TODO: sesuaikan dengan filter yang kalian pakai dan nilai parameternya.

### 3.3 Kontrol PID
Kontroler PID menghitung sinyal kendali dari *error* sudut (`error = setpoint − angle`):

```
output = Kp × error + Ki × ∫error dt + Kd × d(error)/dt
```

- **P**: koreksi sebanding dengan besar *error*.
- **I**: menghilangkan *steady-state error*, dibatasi dengan *anti-windup*.
- **D**: meredam *overshoot* dan osilasi.

### 3.4 Pengendalian Motor dengan PWM
Kecepatan motor diatur dengan PWM pada pin *enable* driver, dan arah putar ditentukan pin IN1/IN2. Motor DC memiliki *deadzone*, sehingga PWM di bawah nilai tertentu tidak membuatnya berputar.

---

## 4. Perancangan Sistem

### 4.1 Blok Diagram
![Blok diagram sistem](assets/blok_diagram.png)

TODO: jelaskan alur: IMU → ESP32-S3 (filter + PID) → driver motor → motor → perubahan sudut → kembali ke IMU.

### 4.2 Skematik Rangkaian
![Skematik rangkaian](assets/skematik.png)

### 4.3 Pemetaan Pin

> Pin di bawah hanya contoh untuk ESP32-S3. Sesuaikan dengan rangkaian kalian dan hindari GPIO 26-37 (flash/PSRAM), 19-20 (USB), 43-44 (UART0), serta *strapping pin* (0, 3, 45, 46).

| Komponen | Pin ESP32-S3 | Keterangan |
|---|---|---|
| MPU6500 SDA | GPIO 8 | I2C |
| MPU6500 SCL | GPIO 9 | I2C |
| MPU6500 AD0 | GND | Alamat `0x68` |
| MPU6500 CS/NCS | 3,3 V | Mode I2C |
| Motor kiri ENA | GPIO 4 | PWM |
| Motor kiri IN1 / IN2 | GPIO 5 / 6 | Arah |
| Motor kanan ENB | GPIO 7 | PWM |
| Motor kanan IN3 / IN4 | GPIO 15 / 16 | Arah |
| [Komponen lain] | [GPIO] | [Keterangan] |

### 4.4 Desain Mekanik
![Foto robot](assets/foto_robot.jpg)

TODO: jelaskan susunan robot (posisi baterai, IMU, dan driver), ketinggian pusat massa, ukuran roda, dan alasan pemilihannya.

---

## 5. Perancangan Perangkat Lunak

### 5.1 Alur Program
![Flowchart program](assets/flowchart.png)

TODO: jelaskan alur `setup()` dan `loop()` (atau *task* bila memakai FreeRTOS), misalnya:
1. Inisialisasi I2C, IMU, PWM, dan Serial.
2. Muat offset hasil kalibrasi.
3. Tiap siklus [mis. 5 ms]: baca IMU → hitung sudut (filter) → hitung PID → keluarkan PWM ke motor.
4. Jika sudut melebihi batas aman (mis. ±[45]°), matikan motor.

### 5.2 Struktur Kode `src/main.cpp`

| Bagian | Fungsi |
|---|---|
| `readIMU()` | Membaca data akselerometer dan giroskop |
| `updateAngle()` | Menghitung sudut dengan filter |
| `computePID()` | Menghitung keluaran PID |
| `driveMotors()` | Mengatur arah dan PWM kedua motor |
| `setup()` / `loop()` | Inisialisasi dan siklus kontrol utama |

TODO: sesuaikan dengan fungsi yang benar-benar ada di kode kalian.

### 5.3 Parameter Utama

| Parameter | Nilai | Keterangan |
|---|---|---|
| Periode kontrol | [... ms] | |
| Parameter filter | [α / Q, R] | |
| `Kp`, `Ki`, `Kd` | [...] | Hasil tuning (lihat bagian 7) |
| `PWM_MIN_RUN` | [...] | Hasil tes PWM (lihat bagian 6) |
| Batas sudut aman | [± ...°] | |

---

## 6. Kalibrasi dan Pengujian Komponen

Kode kalibrasi dan pengujian dipisahkan dari program utama di folder [`test/`](test/) dan dijalankan lewat *environment* PlatformIO tersendiri.

### 6.1 Kalibrasi Offset IMU (`test/test_imu_offset.cpp`)
**Tujuan:** menentukan offset giroskop dan akselerometer agar pembacaan saat robot diam mendekati nol.

**Prosedur:** robot diletakkan diam dan tegak, lalu program merata-ratakan 500 sampel.

**Hasil:**

| Parameter | Nilai |
|---|---|
| `GYRO_X_OFFSET` | [...] |
| `GYRO_Y_OFFSET` | [...] |
| `GYRO_Z_OFFSET` | [...] |
| `ACCEL_X_OFFSET` | [...] |
| `ACCEL_Y_OFFSET` | [...] |
| `ACCEL_Z_OFFSET` | [...] |

![Hasil kalibrasi IMU](assets/serial_kalibrasi_imu.png)

**Analisis:** TODO, mis. apakah gyro mendekati 0 setelah offset dipakai.

### 6.2 Tes PWM dan Arah Motor (`test/test_pwm_motor.cpp`)
**Tujuan:** memastikan arah putar kedua motor benar dan mencari PWM minimum agar motor mulai berputar (*deadzone*).

**Hasil:**

| Motor | Arah maju sesuai? | PWM mulai berputar |
|---|---|---|
| Kiri | [Ya/Tidak] | [...] |
| Kanan | [Ya/Tidak] | [...] |

![Hasil tes PWM](assets/serial_tes_pwm.png)

**Analisis:** TODO, mis. perbedaan karakteristik motor kiri dan kanan dan cara mengatasinya di program utama.

---

## 7. Tuning PID

### 7.1 Metode Tuning
TODO: jelaskan metode, mis. mulai dari `Ki = Kd = 0`, naikkan `Kp` sampai robot mulai berosilasi, tambahkan `Kd` untuk meredam, lalu tambahkan `Ki` secukupnya.

### 7.2 Catatan Percobaan

| No | Kp | Ki | Kd | Perilaku robot | Grafik |
|---|---|---|---|---|---|
| 1 | [...] | [...] | [...] | [mis. langsung jatuh] | [`assets/pid_1.png`](assets/pid_1.png) |
| 2 | [...] | [...] | [...] | [mis. berosilasi besar] | [`assets/pid_2.png`](assets/pid_2.png) |
| 3 | [...] | [...] | [...] | [mis. mulai stabil] | [`assets/pid_3.png`](assets/pid_3.png) |
| Akhir | [...] | [...] | [...] | [stabil] | [`assets/pid_akhir.png`](assets/pid_akhir.png) |

### 7.3 Nilai Akhir
`Kp = [...]`, `Ki = [...]`, `Kd = [...]`

![Grafik Serial Plotter setelah tuning](assets/pid_akhir.png)

**Analisis:** TODO, jelaskan mengapa nilai tersebut dipilih dan bagaimana pengaruh tiap parameter pada respons robot.

---

## 8. Hasil dan Analisis

### 8.1 Hasil Pengujian

| No | Skenario | Hasil yang teramati |
|---|---|---|
| 1 | Robot dilepas dalam posisi tegak | [mis. seimbang selama ... detik] |
| 2 | Robot didorong ringan | [mis. kembali tegak dalam ... detik] |
| 3 | Robot miring melebihi batas aman | [mis. motor mati otomatis] |
| 4 | [Skenario lain] | [...] |

### 8.2 Analisis
TODO: bahas hal berikut.
- Seberapa stabil robot dan berapa lama bisa seimbang.
- Pengaruh *noise* IMU dan filter yang dipakai terhadap respons.
- Pengaruh *deadzone* motor dan perbedaan karakteristik motor kiri dan kanan.
- Pengaruh kondisi baterai terhadap performa.
- Kendala yang muncul beserta solusinya.

---

## 9. Kesimpulan dan Saran

### 9.1 Kesimpulan
TODO: ringkas hal-hal yang berhasil dicapai terhadap tujuan di bagian 1.2.

### 9.2 Saran Pengembangan
TODO: mis. menambah encoder untuk kontrol posisi, memakai *cascade* PID, kontrol jarak jauh, atau mekanik yang lebih kaku.

---

## 10. Cara Menjalankan

### 10.1 Prasyarat
- [Visual Studio Code](https://code.visualstudio.com/) dengan ekstensi **PlatformIO IDE**
- Board ESP32-S3 yang terhubung lewat USB

### 10.2 Konfigurasi `platformio.ini`

```ini
[env:robot]
platform = espressif32@6.5.0
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1

[env:test_imu]
platform = espressif32@6.5.0
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
build_src_filter = -<*> +<../test/test_imu_offset.cpp>

[env:test_pwm]
platform = espressif32@6.5.0
board = esp32-s3-devkitc-1
framework = arduino
monitor_speed = 115200
build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
build_src_filter = -<*> +<../test/test_pwm_motor.cpp>
```

> Jika memakai port **UART** (bukan port "USB") pada board, hapus kedua baris `build_flags`.

### 10.3 Langkah Menjalankan

```bash
# 1. Clone repository
git clone https://github.com/[username]/FP-Embed-SelfBalancingRobot-Kelompok[Nomor].git
cd FP-Embed-SelfBalancingRobot-Kelompok[Nomor]

# 2. Kalibrasi IMU (robot diam dan tegak), lalu salin offset ke src/main.cpp
pio run -e test_imu -t upload
pio device monitor

# 3. Tes PWM dan arah motor (roda diangkat dari lantai)
pio run -e test_pwm -t upload
pio device monitor

# 4. Upload program utama
pio run -e robot -t upload
```

Untuk melihat grafik, gunakan ekstensi **Serial Plotter** (VSCode) dengan *baud rate* 115200. Data dikirim dalam format `>nama:nilai,nama2:nilai2`.

---

## 11. Struktur Repository

```
FP-Embed-SelfBalancingRobot-Kelompok[Nomor]/
├── src/
│   └── main.cpp              # Program utama robot
├── test/
│   ├── test_imu_offset.cpp   # Kalibrasi offset IMU
│   └── test_pwm_motor.cpp    # Tes PWM dan arah motor
├── assets/                   # Skematik, blok diagram, foto robot, grafik Serial Plotter
├── platformio.ini            # Konfigurasi PlatformIO
└── README.md                 # Laporan proyek
```

---

## 12. Dokumentasi dan Referensi

### 12.1 Dokumentasi Kegiatan
![Dokumentasi kegiatan](assets/dokumentasi.jpg)

**Video demo:** [tautan video, jika ada]

### 12.2 Referensi
1. Espressif Systems, *ESP32-S3 Technical Reference Manual*, https://docs.espressif.com/
2. PlatformIO Documentation, https://docs.platformio.org/
3. InvenSense, *MPU-6500 Product Specification*.
4. K. Ogata, *Modern Control Engineering*, Pearson.
5. [Referensi tambahan, mis. artikel atau tutorial *self-balancing robot* yang dipakai]
