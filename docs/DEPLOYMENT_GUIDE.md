# Panduan Deployment Dashboard & Monitoring Aterkia ASV

Dokumen ini menjelaskan cara menjalankan dashboard monitoring Aterkia ASV untuk pengujian lokal maupun penilaian TSI.

## 1. Akses Dashboard Lokal / LAN

Dashboard Aterkia ASV bersifat **monitor-only statis murni** (tanpa CDN, tanpa dependency eksternal, tanpa font pihak ketiga) dan bekerja sepenuhnya offline di jaringan lokal.

1. **Dari NUC**:
   Buka browser di NUC: `http://localhost:8080`
2. **Dari Laptop / Tablet Tim / Juri**:
   Sambungkan perangkat ke Wi-Fi / LAN kapal yang sama dengan NUC, lalu buka:
   `http://<IP-NUC>:8080`

Dashboard akan otomatis tersambung ke WebSocket `ws://<IP-NUC>:8765/` (fallback `:8766`).

## 2. Fitur Control Station (Dark Theme)

- **Top Bar**: Single Arm/Disarm badge, FAULT indicator (muncul saat darurat), Flight Mode, indikator Baterai (V & %), dan Heartbeat latency.
- **Dual Viewport Kamera**:
  - `CAM 1`: Kamera utama depan
  - `CAM 2 · SIDE`: Kamera samping / bawah
  - Indikator FPS real-time (max 30 FPS client EMA) dan nav-status. Frame tidak patah (gambar disembunyikan sampai payload base64 valid dimuat penuh).
- **Instrumen Grafis**:
  - Kompas SVG (orientasi needle yaw real-time)
  - Artificial Horizon SVG (roll & pitch plane)
  - Canvas Radar: Lintasan jalur kapal (lat/lon ENU) dengan ring lingkaran dan sumbu N/S/E/W yang selalu tergambar meskipun kapal belum bergerak.

## 3. Cara Menjalankan Sistem

```bash
# 1. Jalankan program navigasi utama
./run.sh

# 2. Buka dashboard di browser
http://<IP-NUC>:8080
```

`run.sh` akan secara otomatis mengaktifkan virtualenv `.venv`, memuat `.env` jika ada, memeriksa status geofence (dengan warning keras jika belum dikonfigurasi), dan menjalankan `main.py`.
