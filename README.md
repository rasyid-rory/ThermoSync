# ThermoSync — Closed-Loop Split-Range PID Thermal Control System

Sistem kendali suhu ruang tertutup (*thermal chamber*) berbasis **ESP32** yang mengintegrasikan algoritma **Split-Range PID**, redundansi sensor, filter digital, serta pemantauan dan kendali dua arah waktu nyata (*real-time*) melalui protokol **MQTT**.

---

## 1. Judul Proyek
**ThermoSync**: Sistem Pengatur Suhu Ruangan Berbasis Rentang (*Closed-Loop Split-Range PID Thermal Control System*) Berbasis ESP32 dan MQTT.

## 2. Deskripsi Singkat Proyek
ThermoSync dirancang untuk menjaga kestabilan suhu pada ruang tertutup (*chamber* / *enclosure* elektronik) pada rentang operasional **28°C – 32°C** di atas suhu ruang. Berbeda dengan kendali konvensional *On/Off* yang memicu lonjakan suhu (*overshoot*) dan osilasi, sistem ini menggunakan algoritma **Split-Range PID** untuk mengatur elemen pemanas PTC 12V dan kipas pendingin DC 12V secara proporsional melalui modulasi PWM. Sistem juga dilengkapi redundansi sensor otomatis (**SHT31** dan **DHT11**), filter *Exponential Moving Average* (EMA), pengaman batas atas (`> 32°C`), serta integrasi IoT ke *Web Dashboard* **CPS Chamber Monitor**.

## 3. Arsitektur Sistem & Struktur Repositori

### Arsitektur Cyber-Physical System (CPS)
1. **Lapisan Fisik:** Ruang *chamber*, sensor utama SHT31, sensor cadangan DHT11, pemanas PTC 12V, kipas DC 12V, modul *driver* L298N, dan adaptor 12V 5A.
2. **Lapisan Komputasi (ESP32):** Penjadwalan *non-blocking* (`millis()`), pembacaan sensor redundan, penyaringan EMA ($\alpha = 0,5$), komputasi Split-Range PID ($K_p=100, K_i=5, K_d=5$), modulasi PWM, *kickstart/ramping* kipas, dan proteksi *failsafe*.
3. **Lapisan Siber (IoT):** Komunikasi dua arah melalui broker MQTT (`broker.emqx.io`) menggunakan topik `cps/chamber/lab_01/telemetry` (ESP32 → Web setiap 500 ms) dan `cps/chamber/lab_01/cmd` (Web → ESP32).

### Struktur Direktori Repositori
```text
ThermoSync/
├── 3D CAD/                         # Desain 3D mekanik chamber, mounting plate, & assembly (Inventor / STEP / 3MF)
│   ├── Assembly8.iam               # Assembly utama chamber ThermoSync
│   ├── AssemblyPlate.iam           # Assembly dudukan elektronik
│   ├── PCB CPS.step                # Model 3D papan PCB
│   └── Plate.stp / Part*.ipt       # Komponen part mekanik & file cetak 3D (.3mf)
├── Blok Diagram/                   # Diagram kendali closed-loop sistem
│   ├── Blok Diagram Sistem.drawio
│   └── Blok Diagram Sistem.drawio.png
├── Kode PID_Chamber_CPS/           # Firmware utama mikrokontroler ESP32
│   └── PID_Chamber_CPS.ino
├── PCB CPS/                        # Desain skematik dan layout PCB (KiCad)
│   ├── PCB CPS.kicad_pro           # File proyek KiCad
│   ├── PCB CPS.kicad_sch           # Skematik rangkaian elektronik
│   ├── PCB CPS.kicad_pcb           # Desain layout PCB
│   └── PCB CPS-B_Cu.pdf            # Layout layer tembaga bawah siap cetak
├── Telemetry/                      # Antarmuka pemantauan & kendali IoT
│   └── dashboard.html              # Web Dashboard CPS Chamber Monitor
└── README.md                       # Dokumentasi utama proyek
```

## 4. Daftar Hardware dan Software

### Perangkat Keras (*Hardware*)
* **Mikrokontroler:** ESP32-DevKit-V1
* **Sensor Utama:** SHT31 (antarmuka I2C: SDA `D21`, SCL `D22`, kecepatan 100 kHz, *timeout* 50 ms)
* **Sensor Cadangan:** DHT11 (pin digital `D4`, interval pembacaan 2500 ms)
* **Driver Aktuator:** Modul Dual H-Bridge L298N
  * Kanal A (Kipas DC 12V): `ENA = D25`, `IN1 = D26`, `IN2 = D27`
  * Kanal B (Pemanas PTC 12V): `ENB = D33`, `IN3 = D14`, `IN4 = D13`
* **Aktuator:** Elemen Pemanas PTC 12V & Kipas Pendingin DC 12V
* **Catu Daya:** Adaptor DC 12V 5A

### Perangkat Lunak & Pustaka (*Software & Libraries*)
* **Firmware:** Arduino IDE dengan *Board Package* `esp32 by Espressif Systems`
* **Pustaka Arduino:**
  * `Adafruit SHT31 Library` & `Adafruit BusIO`
  * `DHT sensor library` & `Adafruit Unified Sensor`
  * `PID` (`PID_v1`)
  * `PubSubClient`
  * `ArduinoJson`
* **Web Dashboard:** HTML5 / JavaScript (`Telemetry/dashboard.html`) dengan pustaka `MQTT.js` dan `Chart.js`
* **Desain Elektronik & Mekanik:** KiCad (`PCB CPS/`), Autodesk Inventor (`3D CAD/`), dan Draw.io (`Blok Diagram/`)

## 5. Cara Instalasi
1. **Perakitan Hardware & PCB:** Rakit rangkaian ESP32, konektor sensor SHT31/DHT11, serta *driver* L298N mengacu pada berkas skematik `PCB CPS/PCB CPS.kicad_sch` dan layout `PCB CPS/PCB CPS-B_Cu.pdf`, lalu hubungkan adaptor 12V 5A.
2. **Konfigurasi Firmware:**
   * Buka berkas `Kode PID_Chamber_CPS/PID_Chamber_CPS.ino` menggunakan Arduino IDE.
   * Instal seluruh pustaka yang tercantum melalui menu **Sketch → Include Library → Manage Libraries...**.
   * Sesuaikan nama jaringan Wi-Fi dan konfigurasi broker MQTT pada bagian atas kode:
     ```cpp
     const char* ssid = "NAMA_WIFI_ANDA";
     const char* password = "PASSWORD_WIFI_ANDA";
     const char* mqtt_server = "broker.emqx.io";
     const int mqtt_port = 1883;
     ```
3. **Upload Program:** Pilih *board* **DOIT ESP32 DEVKIT V1**, pilih *port* COM yang sesuai, lalu klik **Upload**.

## 6. Cara Menjalankan Sistem
1. Nyalakan adaptor 12V 5A dan pastikan ESP32 berhasil terhubung ke jaringan Wi-Fi serta broker MQTT (dapat diverifikasi melalui Serial Monitor pada *baud rate* `115200 bps`).
2. Buka berkas `Telemetry/dashboard.html` langsung menggunakan peramban web modern (Chrome/Edge/Firefox).
3. Pastikan kolom Broker URL terisi `wss://broker.emqx.io:8084/mqtt` dan *Topic Prefix* terisi `cps/chamber/lab_01`, lalu pastikan indikator status di pojok kanan atas berubah menjadi **Connected**.
4. Atur nilai *Setpoint* pada rentang `28` – `32` °C dan pastikan sistem berada pada **Mode AUTO (PID)**.

## 7. Cara Melakukan Pengujian
1. **Uji Kendali Tertutup (Mode AUTO):** Atur *setpoint* ke `32` °C dari suhu ruang, lalu amati respons kenaikan suhu dan pelandaian nilai PWM pemanas PTC pada grafik *real-time* saat suhu mendekati target.
2. **Uji Pendinginan & Ramping Kipas:** Turunkan *setpoint* di bawah suhu aktual *chamber* atau gunakan **Mode MANUAL** pada panel kontrol untuk mengamati dorongan awal (*kickstart*) 250 ms dan kenaikan kecepatan kipas secara bertahap.
3. **Uji Redundansi Sensor:** Lepas sementara jalur data sensor SHT31 saat sistem beroperasi dan pastikan sumber pembacaan otomatis beralih ke `DHT11` tanpa memutus siklus kendali.

## 8. Hasil Utama Proyek
* **Stabilitas Kendali:** Suhu berhasil dikendalikan stabil pada rentang operasional **28°C – 32°C** dengan galat tunak (*steady-state error*) sebesar **±0,5°C**.
* **Peredaman *Overshoot*:** Nilai PWM pemanas PTC otomatis melandai (contoh: dari `~150` turun ke `98`) saat mendekati target `32°C`.
* **Konsistensi Sensor & Telemetri:** Pembacaan SHT31 (`29,88°C`) dan DHT11 (`29,7°C`) selaras dengan pembaruan data MQTT tiap `500 ms` secara *non-blocking*.

## 9. Tautan Video Demonstrasi
* **Video Demonstrasi Proyek (Maks. 5 Menit):** [Tempel tautan YouTube / Google Drive video demonstrasi kelompok di sini]

## 10. Anggota Kelompok dan Kontribusinya
Program Studi S1 Elektronika dan Instrumentasi, FMIPA Universitas Gadjah Mada (2026) — Mata Kuliah Proyek Sistem Siber Fisis [PAEI262511]:

| Nama Anggota | NIM | Kontribusi |
| :--- | :--- | :--- |
| **M. Shiradjuddin Rasyid A.** | 24/535165/PA/22700 |  |Perancangan model 3D mekanik *chamber* (`3D CAD/`), dokumentasi teknis, analisis evaluasi, dan pembuatan video demonstrasi.
| **Samuel Marcel J. P** | 24/541509/PA/22977 | Perancangan skematik dan layout PCB KiCad (`PCB CPS/`), serta perakitan rangkaian elektronik L298N, sensor, dan aktuator. |
| **Zahira Nur Chamila** | 24/543941/PA/23114 | Pengembangan *Web Dashboard* (`Telemetry/dashboard.html`), pengujian performa sistem, dan pengambilan data. |
| **Arrindra Alivia Rachma** | 24/542123/PA/23011 | Perancangan algoritma *Split-Range PID*, pengembangan *firmware* ESP32 (`PID_Chamber_CPS.ino`), dan integrasi protokol MQTT. |
