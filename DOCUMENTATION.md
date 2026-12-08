# DOCUMENTATION — SALL Slave Firmware (ESP32)

Technical reference for the SALLL / SIGAP-LALIN slave controller firmware.

---

## 1. Arsitektur Hardware & Pemetaan Output Lampu

### 1.1 Rangkaian 3x 74HC595 + ULN2803

Tiga register shift 74HC595 disusun cascade melalui SPI untuk mengendalikan 24 kanal lampu (8 stream × 3 warna). Pemetaan register:

| Register | Urutan transfer SPI | Fungsi | Bit | Lampu |
|----------|---------------------|--------|-----|-------|
| Register 1 (terjauh) | Pertama dikirim (`green_mapped`) | Green | bit 0-7 | Stream 0-7 Green |
| Register 2 (tengah) | Kedua dikirim (`yellow_mapped`) | Yellow | bit 0-7 | Stream 0-7 Yellow |
| Register 3 (terdekat) | Ketiga dikirim (`red_mapped`) | Red | bit 0-7 | Stream 0-7 Red |

ULN2803 berfungsi sebagai driver/sink: output dari 74HC595 berlevel HIGH menyalakan transistor ULN2803 yang menghubungkan lampu ke ground (lampu menyala). Dari sudut pandang ESP32, **bit = 1 berarti lampu ON** (Active-HIGH).

### 1.2 Pin Mapping (ESP32)

| GPIO | Fungsi | Keterangan |
|------|--------|------------|
| GPIO 18 | SPI SCK | Clock ke 74HC595 |
| GPIO 23 | SPI MOSI | Data ke 74HC595 |
| GPIO 5 | LATCH | Strobe output register |
| GPIO 4 | OE | Output Enable (aktif saat LOW) |
| GPIO 25 | Motor ENA | LEDC PWM 1000 Hz 8-bit |
| GPIO 26 | Motor IN1 | Driver A |
| GPIO 27 | Motor IN2 | Driver B |
| GPIO 32 | Encoder A | ISR RISING |
| GPIO 33 | Encoder B | Dibaca di ISR |
| GPIO 14 | Limit Switch | Aktif LOW, debounce 10 ms |
| UART RX/TX | Serial ke Master | Protokol biner custom |

### 1.3 Inisialisasi Pin & Pencegahan Flicker

Pada `setup()` (`src/main.cpp:268`):

1. `pinMode(PIN_LATCH, OUTPUT)` dan `pinMode(PIN_OE, OUTPUT)`.
2. `digitalWrite(PIN_OE, HIGH)` — Output disabled (high-Z) selama inisialisasi, mencegah lampu menyala sesat saat power-on.
3. `SPI.begin()` + `SPI.beginTransaction(1MHz, MSBFIRST, MODE0)`.
4. `update_shift_registers(0x00, 0x00, 0x00)` — Semua register dikosongkan (semua lampu mati).
5. `digitalWrite(PIN_OE, LOW)` — Output diaktifkan setelah semua register bernilai 0, sehingga semua lampu mati saat mulai beroperasi.

### 1.4 Rekomendasi UART

Koneksi UART GPIO langsung dari Master ke ESP32 (RX/TX). Hindari pemakaian pin dengan auto-reset DTR/RTS (misalnya melalui USB-to-UART tanpa pengelolaan DTR) agar ESP32 tidak reset terus-menerus saat Master mengirim data.

---

## 2. Arsitektur Firmware FreeRTOS

### 2.1 Pembagian Task

| Task | Prioritas | Interval | Fungsi |
|------|-----------|----------|--------|
| `Task_UART_Coordinator` | 2 | 5 ms | Parsing frame UART dan pemrosesan perintah (`processing_command`) |
| `Task_FSM_Hardware` | 3 | 10 ms | Menjalankan Micro-FSM per stream, agregasi output, pengemudi shift register, watchdog, fallback scheduler |
| `Task_Motor_Ctrl` | 1 | 5 ms | FSM motor kamera 8-posisi (homing, goto, anti-backlash) |

Keduanya dibuat dalam `setup()` (`src/main.cpp:319-320`). `loop()` kosong; semua kerja dilakukan di dalam task FreeRTOS.

### 2.2 Komunikasi Antar-Task

Tidak ada antrean pesan eksplikis antar task. Komunikasi dilakukan melalui variabel global shared yang ditandai `volatile`:

- `sysState` — state sistem (`FALLBACK_CYCLE`, `BOOT_CONFIG`, `RUNNING`)
- `microFsms[8]` — state per stream
- `slaveConfig` — konfigurasi (y_sec, r_sec, matrix, fallbackData, fallbackLen)
- `activeMask` — bitmask stream yang aktif (non-DISABLED_RED)
- `watchdogLastMs` — timestamp heartbeat terakhir
- `hasSavedConfig` — apakah ada konfigurasi valid di NVS
- `resyncPending` — flag pending transisi ke BOOT_CONFIG setelah clearance kuning

Semua variabel ini dideklarasi `volatile` di `src/main.h` untuk mencegah optimasi compiler yang dapat menyebabkan race condition saat diakses lintas task.
- `serialMutex` (FreeRTOS mutex) melindungi semua `Serial.write` (ACK lampu + ACK kamera).
- `cmdQueue` (FreeRTOS queue, depth 4) membawa `CMD_CAM_HOME`/`CMD_CAM_GOTO` dari UART task ke motor task.

### 2.3 Perlindungan Variabel Bersama

Karena ESP32 menjalankan FreeRTOS dengan preemption, variabel shared dapat diakses secara bersamaan oleh kedua task. Pencegahan race condition dilakukan melalui:

1. **`volatile` qualifier** pada semua global shared — mencegah compiler cached-read/write yang usang.
2. **Transisi state terpusat** — `sysState` hanya ditulis di `processing_command` (UART task) dan `Task_FSM_Hardware` (FSM task), dengan aturan transisi yang eksplisit dan saling eksklusif per state.
3. **Timer non-blocking** — semua waktu menggunakan `millis()` tanpa `delay()`, sehingga task tidak selang selama proses.

---

## 3. Hierarki Finite State Machine (FSM)

### 3.1 System-Level FSM

Tiga state sistem:

```
      +---------------+
      | FALLBACK_CYCLE|<------------------+
      +---------------+                   |
            |  CMD_INIT                   |
            |  (recovery / fresh boot)    |
            v                             |
      +---------------+                   |
      |  BOOT_CONFIG  |                   |
      +---------------+                   |
            |  CMD_INIT (sukses)          |
            v                             |
      +---------------+                   |
      |    RUNNING    |                   |
      +---------------+                   |
            |  Watchdog timeout (5s)      |
            v                             |
      +---------------+                   |
      | FALLBACK_CYCLE|                   |
      +---------------+                   |
            ^                             |
            |  CMD_RESYNC                 |
            |  (drain GREEN → YELLOW      |
            |   → RED → DISABLED_RED,     |
            |   then BOOT_CONFIG)         |
            +-----------------------------+
```

#### 3.1.1 State `FALLBACK_CYCLE` (State awal saat boot)

- ESP32 langsung memulai di `FALLBACK_CYCLE` tanpa menunggu boot timeout.
- Jika `hasSavedConfig == true`: menjalankan siklus lampu cadangan dari data NVS (fallbackData) sejak milidetik pertama menyala.
- Jika `hasSavedConfig == false` (ESP32 baru/kosong): semua stream dipegang pada `DISABLED_RED` — lampu pada posisi RED, aman, tidak gelap total dan tidak menyala acak.
- Phase index dan timer fase dimulai dari 0.

#### 3.1.2 State `BOOT_CONFIG`

- Hanya dimasuki melalui `CMD_RESYNC (0x50)`.
- Saat `CMD_RESYNC` diterima:
  - Jika ada stream yang `GREEN`: transisi stream tersebut ke `CLEARANCE_YELLOW` selama `y_sec`, kemudian semua stream dikunci ke `DISABLED_RED` dan `sysState = BOOT_CONFIG`. Flag `resyncPending` ditetapkan, dan `Task_FSM_Hardware` menunggu semua stream mencapai `DISABLED_RED` sebelum benar-benar pindah ke `BOOT_CONFIG`.
  - Jika tidak ada stream yang `GREEN`: langsung set semua stream ke `DISABLED_RED` dan `sysState = BOOT_CONFIG`.

#### 3.1.3 State `RUNNING`

- Diharapkan setelah `CMD_INIT (0x10)` berhasil diterima di `BOOT_CONFIG` atau `FALLBACK_CYCLE`.
- `CMD_HEARTBEAT (0x40)` mereset watchdog (5000 ms).
- Jika watchdog melebihi 5 detik: `sysState = FALLBACK_CYCLE` dengan `fallbackEntryMode = FB_ENTRY_DRAINING_FROM_RUN` (stream GREEN yang aktif akan melalui clearance kuning/merah sebelum fallback cycle berjalan).
- `CMD_SET_STREAM (0x30)` diterima untuk mengontrol stream individu dengan pengecekan conflict matrix.

#### 3.1.4 Transisi `CMD_RESYNC` (Semua State)

```
CMD_RESYNC diterima
      |
      v
Apakah ada stream GREEN?
  | Ya                          | Tidak
  v                             v
Set GREEN → CLEARANCE_YELLOW    Semua stream → DISABLED_RED
resyncPending = true            sysState = BOOT_CONFIG (instant)
      |
      v
Task_FSM_Hardware menunggu semua
stream mencapai DISABLED_RED
      |
      v
resyncPending = false
sysState = BOOT_CONFIG
```

### 3.2 Orthogonal Micro-FSM (Per Stream)

Setiap stream (0-7) memiliki FSM independen dengan 4 state:

```
DISABLED_RED ──(CMD_SET_STREAM i,1 / fallback mask)──> GREEN
      ▲                                                      │
      │                                                      │ (tgt=0 / waktu habis)
      │                                  CLEARANCE_RED <─────┤
      ▲                                                      │ (r_sec habis)
      │                                                      ▼
      └─────────────────────── CLEARANCE_YELLOW ─────────────┘
                             (y_sec habis)
```

| State | Arti | Lampu |
|-------|------|-------|
| `DISABLED_RED` (0) | Red menyala, tidak ada permintaan aktif | Red ON |
| `GREEN` (1) | Green aktif | Green ON |
| `CLEARANCE_YELLOW` (2) | Periode peringatan sebelum merah | Yellow ON |
| `CLEARANCE_RED` (3) | Periode pengamanan merah sebelum mati | Red ON |

Transisi timer dijalankan secara non-blocking di `Task_FSM_Hardware`:
- `CLEARANCE_YELLOW` → `CLEARANCE_RED` setelah `y_sec` detik.
- `CLEARANCE_RED` → `DISABLED_RED` setelah `r_sec` detik.

#### 3.2.1 Mekanisme Penguncian Konflik (Conflict Matrix)

`slaveConfig.matrix[8]` adalah matriks konflik 8x8. Bit `j` dalam `matrix[i]` berarti stream `j` konflik dengan stream `i`.

Matriks ditegakkan di dua tempat:

1. **`CMD_SET_STREAM (0x30)`** (`src/processing.cpp:92`): Sebelum mengatur stream `i` ke `GREEN`, dihitung `conflict = activeMask & slaveConfig.matrix[i]`. Jika `conflict != 0`, perintah ditolak (`ACK_REJECTED`).

2. **Fallback scheduler** (`src/main.cpp:start_fallback_phase`): Saat membangun green mask dari fallback data, stream yang konflik dengan stream yang sudah diterima sebagai GREEN dalam phase yang sama dilewati (diset ke `DISABLED_RED`). Ini memastikan tidak pernah dua stream yang konflik menyala GREEN secara bersamaan.

---

## 4. Spesifikasi Protokol Komunikasi UART Biner

### 4.1 Struktur Frame

Setiap frame mengikuti format ketat:

```
[0xAB] [0xCD] [0xFF] [LEN] [CMD] [DATA...]
```

| Byte | Nilai | Keterangan |
|------|-------|------------|
| 0 | `0xAB` | Header 1 |
| 1 | `0xCD` | Header 2 |
| 2 | `0xFF` | Header 3 |
| 3 | `LEN` | Jumlah byte payload (CMD + DATA), 1-64. `LEN == 0` atau `LEN > 64` ditolak |
| 4..N | Payload | `CMD` diikuti DATA |

Parser (`src/comm.cpp:serial_recv`) menggunakan state machine `WANT_AB → WANT_CD → WANT_FF → WANT_LEN → WANT_PAYLOAD`. Buffer parser statis berukuran `MAX_SERIAL_PAYLOAD (64)` byte, aman dari overflow karena `LEN` divalidasi sebelum payload diisi.

### 4.2 Command Master → Slave (RX)

| CMD | Nama | Payload | Keterangan |
|-----|------|---------|------------|
| `0x10` | `CMD_INIT` | `[Y_SEC][R_SEC][Matrix[0..7]][FallbackData...]` | Inisialisasi konfigurasi. `len >= 11`. `fallbackLen = len - 11` (tidak di-clamp, bounded oleh MAX_SERIAL_PAYLOAD == 64). Diterima di `BOOT_CONFIG` atau `FALLBACK_CYCLE`. |
| `0x30` | `CMD_SET_STREAM` | `[StreamID][Target]` | Target=1 → minta GREEN; Target=0 → minta transisi ke RED. Hanya di `RUNNING`. |
| `0x40` | `CMD_HEARTBEAT` | (kosong) | Reset watchdog 5s. Hanya di `RUNNING`. |
| `0x50` | `CMD_RESYNC` | (kosong) | Masuk ke `BOOT_CONFIG` dengan clearance kuning untuk stream GREEN. Diterima di semua state. |
| `0x60` | `CMD_MANUAL_SET` | `[StreamID][Color]` | Paksa warna stream (0=RED,1=YELLOW,2=GREEN,3=OFF); 0xFF=semua stream. Masuk `MANUAL_OVERRIDE`. |
| `0x70` | `CMD_CAM_HOME` | (kosong) | Homing motor kamera (ke posisi 0). Global, diterima di semua state. |
| `0x71` | `CMD_CAM_GOTO` | `[TargetPos 0..7]` | Pindah kamera ke posisi 0..7. Global, diterima di semua state. |

### 4.3 Format Payload `CMD_INIT (0x10)`

| Offset | Field | Ukuran | Keterangan |
|--------|-------|--------|------------|
| 0 | `CMD` | 1 | `0x10` |
| 1 | `y_sec` | 1 | Durasi kuning (detik) |
| 2 | `r_sec` | 1 | Durasi merah clearance (detik) |
| 3..10 | `matrix[0..7]` | 8 | Conflict matrix, 1 byte per stream |
| 11..N | `fallbackData` | `len - 11` | Pasangan `[mask, durS]` berulang untuk fallback cycle |

### 4.4 Balasan Slave → Master (ACK)

Semua ACK adalah frame 5 byte: `AB CD FF 01 <ACK_CMD>`

| ACK_CMD | Nama | Keterangan |
|---------|------|------------|
| `0x11` | `ACK_INIT_OK` | Konfigurasi diterima, sistem masuk `RUNNING` |
| `0x31` | `ACK_TRANSITION` | Perintah diterima dan transisi dieksekusi |
| `0x32` | `ACK_CLEARED` | Stream selesai CLEARANCE_RED → DISABLED_RED |
| `0xFF` | `ACK_REJECTED` | Perintah ditolak (conflict / invalid state / invalid len) |

ACK kamera (6 byte): `AB CD FF 02 <ACK_CMD> <VAL>`
- `0x72` `ACK_CAM_DONE` — VAL = posisi akhir (0..7)
- `0x73` `ACK_CAM_ERROR` — VAL = error code: 0x01 NOT_HOMED, 0x02 BUSY, 0x03 BAD_TARGET, 0x04 TIMEOUT, 0x05 STALL, 0x06 WRONG_WAY, 0x07 LIMIT_MISS.

### 4.5 Penyimpanan NVS & Compare-Before-Write

Pada `CMD_INIT`, payload baru dibandingkan dengan konfigurasi yang tersimpan di `slaveConfig` (mirror NVS) menggunakan `memcmp`:

- `y_sec`, `r_sec` dibandingkan byte per byte.
- `matrix[8]` dibandingkan dengan `memcmp`.
- `fallbackLen` dibandingkan.
- `fallbackData` dibandingkan dengan `memcmp` (hanya jika `fallbackLen > 0`).

Jika tidak ada perubahan (`changed == false`), penulisan ke NVS dihindari untuk menjaga umur flash. Jika ada perubahan, data ditulis ke namespace `"sigap_cfg"` dengan kunci:
- `"valid"` (bool) = `true`
- `"y_sec"` (uint8_t)
- `"r_sec"` (uint8_t)
- `"matrix"` (8 byte)
- `"fbd"` (fallbackData, `fallbackLen` byte)

Saat boot, `setup()` membaca NVS dengan validasi:
- Memeriksa kunci `"valid"` bernilai `true`.
- `matrix` harus memiliki panjang ≥ 8 byte.
- `fallbackData` (kunci `"fbd"`) dibatasi maximal `sizeof(fallbackData) == 64` byte.

Jika NVS kosong atau tidak valid: `hasSavedConfig = false`, dan `FALLBACK_CYCLE` memegang semua lampu pada RED.

---

## 5. Panduan Pengujian & Troubleshooting Hardware

### 5.1 Verifikasi Tanpa Master (Standalone NVS Fallback)

1. Flash firmware ke ESP32 yang belum memiliki konfigurasi NVS.
2. Nyalakan. Serial monitor harus menampilkan `INIT-SALLL ESP32` dan `[STATE] FALLBACK_CYCLE | R:FF Y:00 G:00`.
3. Semua 8 lampu RED harus menyala (konfirmasi visual atau dengan multimeter).
4. Jika ada konfigurasi tersimpan di NVS, fallback cycle akan berjalan sesuai data `fallbackData` (stream menyala GREEN menurut mask, kemudian clearance).

### 5.2 Pengujian Watchdog (Putus Kabel)

1. Biarkan sistem di `RUNNING` (setelah `CMD_INIT` dari Master).
2. Hentikan pengiriman `CMD_HEARTBEAT (0x40)` dari Master (simulasi putus kabel).
3. Setelah 5 detik, serial monitor menampilkan transisi ke `FALLBACK_CYCLE` dan stream GREEN yang aktif akan melalui `CLEARANCE_YELLOW` → `CLEARANCE_RED` → `DISABLED_RED` sebelum fallback cycle dimulai.

### 5.3 Pengujian CMD_RESYNC

1. Dari state `RUNNING` dengan beberapa stream `GREEN`, kirim `CMD_RESYNC (0x50)`.
2. Stream GREEN harus berubah ke `CLEARANCE_YELLOW` selama `y_sec`, kemudian `CLEARANCE_RED`, kemudian `DISABLED_RED`.
3. Setelah semua stream `DISABLED_RED`, sistem masuk `BOOT_CONFIG`.
4. Kirim `CMD_INIT` untuk kembali ke `RUNNING`.

### 5.4 Pembacaan Log Serial Monitor

```bash
pio device monitor
```

Baud rate: 115200. Format log debug (tiap 1 detik):

```
[STATE] <STATE> | R:XX Y:XX G:XX | activeMask:0xXX | Y:<detik> R:<detik> | HB:<ms>ms ago
```

Contoh:
- `[STATE] FALLBACK_CYCLE | R:FF Y:00 G:00 | activeMask:0x00 | Y:3s R:2s | HB:0ms ago` — semua RED, fallback idle.
- `[STATE] RUNNING | R:00 Y:00 G:01 | activeMask:0x01 | Y:3s R:2s | HB:120ms ago` — stream 0 GREEN, heartbeat sehat.

### 5.5 Troubleshooting Umum

| Gejala | Kemungkinan Penyeksi | Solusi |
|--------|---------------------|--------|
| Lampu menyala sesaat saat power-on | OE tidak di-HIGH sebelum register dikosongkan | Pastikan urutan `setup()` benar (OE HIGH → clear register → OE LOW) |
| Dua stream konflik menyala GREEN bersamaan | Conflict matrix tidak ditetapkan atau fallback mask memiliki stream konflik | Pastikan `matrix` di CMD_INIT benar; fallback scheduler sekarang filter konflik otomatis |
| Sistem tidak keluar FALLBACK_CYCLE | CMD_INIT tidak dikirim oleh Master | Kirim `CMD_INIT (0x10)` dengan payload lengkap |
| Watchdog tetap timeout meski Master hidup | Baud rate salah atau kabel UART longgar | Periksa 115200 baud dan koneksi RX/TX |
| Flash write berlebihan saat CMD_INIT berulang | Tidak ada pengecekan perubahan | Sudah diimplementasikan compare-before-write via `memcmp` |

---

## 6. Ringkasan Perubahan Terkini (Audit)

1. **State awal berubah menjadi `FALLBACK_CYCLE`** (dari `BOOT_CONFIG`), tanpa mekanisme `BOOT_CONFIG_TIMEOUT_MS`.
2. **`CMD_RESYNC (0x50)`** diterima di semua state; stream GREEN melewati `CLEARANCE_YELLOW` sebelum masuk `BOOT_CONFIG` via flag `resyncPending`.
3. **`CMD_INIT (0x10)`** diterima di `BOOT_CONFIG` dan `FALLBACK_CYCLE`; NVS ditulis hanya saat data berubah (`memcmp`); tidak ada clamp pada `fallbackLen`.
4. **`volatile`** ditambahkan pada semua variabel global yang diakses lintas task.
5. **Conflict matrix** sekarang ditegakkan dalam fallback scheduler (bukan hanya CMD_SET_STREAM).
6. **Dead code** dihapus: deklarasi `set_light()`, variabel `inited`, baris redundan `activeMask = green | yellow | red`.
7. **Build bersih** via `pio run`, tanpa error maupun peringatan compiler.
