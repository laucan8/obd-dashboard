# OBD-II Live Dashboard — Nissan X-Trail T32 2015

Dashboard realtime di browser untuk data mobil lewat adapter ELM327 Bluetooth:
gauge RPM / kecepatan / coolant / aki, kode error (DTC) + freeze frame, readiness monitor,
trip computer konsumsi BBM, grafik semua sensor (riwayat 1 jam) dan export CSV.

## Menjalankan

```
Start-OBD-Dashboard.bat            # double-click (auto-detect COM port)
python obd_server.py --port COM4   # manual
python obd_server.py --demo        # simulasi tanpa mobil (untuk kerja desain)
```

Buka http://localhost:8765. Hanya satu program yang boleh memakai COM port: tutup aplikasi OBD lain.

| File | Fungsi |
|---|---|
| `obd_server.py` | Bridge ELM327 ⇄ HTTP: polling PID, DTC, trip computer, riwayat, API |
| `index.html` | Seluruh dashboard (HTML/CSS/JS murni, tanpa library, jalan offline) |
| `dtc_codes.py` | Database deskripsi DTC generik SAE + tingkat keparahan |
| `scan_modules.py` | Pemindai modul CAN read-only (UDS 0x19 / KWP 0x18) |
| `config.json` | Dibuat otomatis: mesin, harga BBM, kalibrasi (diubah dari dashboard) |
| `trip.json` | Dibuat otomatis: data trip computer (bertahan saat restart) |
| `esp32/obd_esp32/` | Starter firmware ESP32 (lihat bawah) |

## Arsitektur & kontrak API

```
ELM327 (BT SPP / COM4) ──► obd_server.py ──HTTP──► index.html (browser / HP)
                          (atau ESP32)
```

Frontend hanya bergantung pada API berikut, jadi backend boleh diganti (Python, ESP32, Raspberry Pi):

| Endpoint | Isi |
|---|---|
| `GET /api/state` | Snapshot JSON lengkap (`connection`, `live`, `dtc`, `monitors`, `vehicle`, `trip`, `config`, `stats`, `supported`) |
| `GET /api/stream` | Server-Sent Events, `/api/state` dikirim tiap 250 ms (opsional; frontend fallback ke polling) |
| `GET /api/history` | `{meta:{key:{label,unit,group}}, series:{key:[[epoch, value], ...]}}` — 1 Hz, 1 jam |
| `GET /api/history.csv` | Log yang sama dalam CSV (bisa dibuka Excel) |
| `POST /api/dtc/refresh` | Baca ulang DTC |
| `POST /api/dtc/clear` | `{"confirm":true}` → Mode 04 hapus DTC |
| `POST /api/trip/reset` | Reset trip computer |
| `POST /api/config` | Simpan pengaturan (`displacement_l`, `fuel_price`, `calibration`, ...) |

Item di `live` berbentuk `{pid,label,unit,group,value,ts,min,max,seen_min,seen_max,text}`.
Kanal hasil hitungan: `VBAT, FUEL_LH, KML, KML_AVG, L100_AVG, TRIP_KM, TRIP_L, TRIP_COST, AVG_SPD`.

## Temuan pada X-Trail T32 ini (ELM327 v2.1 clone, 14-11-2026)

- Protokol ISO 15765-4 CAN 11-bit 500 kbps. Standar: JOBD + EOBD + OBD-II.
- **Semua data live datang dari ECU 7E9** (`TCM-TransmisCtrl`, CVT): RPM, kecepatan, coolant,
  beban mesin, throttle (3 jenis), tegangan ECU, runtime, jarak dengan MIL. ECU 7E8 menjawab
  tetapi tidak melaporkan PID Mode 01 apa pun (juga saat mesin hidup).
- **Tidak ada MAF / MAP / IAT / fuel rate** → konsumsi BBM = *estimasi* dari beban × RPM × kapasitas
  mesin. Kalibrasi dengan metode isi full-to-full (lihat panel pengaturan).
- Kedua ECU menerima sesi diagnostik Nissan (`10 C0` → `50 C0`), tetapi menolak baca DTC UDS/KWP
  (`7F 19 11`, `7F 18 11`, `7F 17 11`).
- **Modul body tidak terjangkau**: alamat 0x700–0x7F7 (termasuk BCM/ABS/airbag/meter/IPDM 0x740–0x75F
  dengan sesi Nissan), gateway 0x750 extended addressing, dan K-line semuanya tidak menjawab.
  Pemindaian CAN 29-bit belum valid karena adapter kembali ke 11-bit. Adapter clone ini juga sering
  macet saat menerima respons negatif beruntun.
- Kesimpulan: membaca BCM / Intelligent Key / wiper / headlight butuh alat dengan software Nissan
  (lihat bawah).

## Alat di pasaran untuk membaca modul body Nissan

| Kategori | Contoh | Catatan |
|---|---|---|
| Adapter OBD berkualitas + app HP | OBDLink MX+, vLinker MC+/FS + app *NissanDataScan* (Android) | Termurah. Cek dulu daftar model yang didukung app untuk T32 sebelum membeli. Adapter jauh lebih stabil daripada ELM327 clone. |
| Scanner semua-modul | Autel MaxiCOM MK808 / MaxiSys MS906, Launch X431 PRO / CRP909, Topdon ArtiDiag, Foxwell NT510 Elite (software Nissan) | Baca/hapus DTC BCM, Intelligent Key, ABS, airbag, IPDM, live data body, beberapa fungsi servis. |
| Dealer / resmi | Nissan Consult III+ + interface VI2/VI3 (berlangganan resmi) | Paling lengkap (programming kunci, konfigurasi BCM). Hindari paket clone/bajakan: ilegal dan berisiko merusak modul saat programming. |
| Jasa | Bengkel spesialis Nissan | Paling praktis untuk sekali diagnosa. |

Gejala "headlight error + kunci tidak terdeteksi + wiper" yang muncul bersamaan sering bersumber dari
**tegangan rendah** (aki terbaca 12.1 V saat mesin mati; aki sehat ≈12.6 V), baterai remote kunci
(CR2032) yang lemah, atau masalah ground/sekring body. Cek dulu hal-hal ini.

## Roadmap ESP32 / tanpa laptop

1. **ESP32 + ELM327 Bluetooth** (`esp32/obd_esp32/obd_esp32.ino`, *prototype, belum diuji di mobil*):
   ESP32 klasik (WROOM / "CYD" ESP32-2432S028 dengan layar 2.8") konek ke ELM327 via Bluetooth SPP,
   membuat WiFi `OBD-Dashboard` dan melayani `index.html` yang sama dari LittleFS → buka di HP.
   ESP32-S3/C3/C6 **tidak** punya Bluetooth Classic.
2. **ESP32 + transceiver CAN** (SN65HVD230 ke pin OBD 6/14, driver TWAI): tanpa ELM327, jauh lebih cepat
   (puluhan Hz) dan stabil. Kirim request 0x7DF / 0x7E1, terima di 0x7E8/0x7E9. Hanya gunakan request
   diagnostik (read-only); jangan pernah mengirim frame lain ke bus CAN mobil.
3. **Layar terpasang**: ESP32 dengan layar TFT/AMOLED (LVGL) untuk gauge langsung di dashboard mobil,
   atau Raspberry Pi Zero 2 W + layar yang menjalankan `obd_server.py` ini tanpa perubahan.
4. Ide berikutnya: logging ke SD card, alarm suhu coolant / tegangan, perhitungan efisiensi per trip
   harian, integrasi GPS untuk jarak yang lebih akurat.
