# Panduan Deployment Dashboard & Monitoring Aterkia ASV

Dokumen ini menjelaskan cara menjalankan dashboard monitoring Aterkia ASV untuk pengujian lokal maupun penilaian TSI.

## 1. Akses Dashboard Lokal / LAN

Dashboard Aterkia ASV berjalan di Linux (CachyOS/Arch) dan Windows 10/11 NUC, bersifat **monitor-only statis murni** (tanpa CDN, tanpa dependency eksternal, tanpa font pihak ketiga) dan bekerja sepenuhnya offline di jaringan lokal.

1. **Dari NUC**:
   Buka browser di NUC: `http://localhost:8080`
2. **Dari Laptop / Tablet Tim / Juri**:
   Sambungkan perangkat ke Wi-Fi / LAN kapal yang sama dengan NUC, lalu buka:
   `http://<IP-NUC>:8080`

Dashboard akan otomatis tersambung ke WebSocket `ws://<IP-NUC>:8765/` (fallback `:8766`).

## 2. Fitur Control Station (Neo-Brutalist Light)

- **Top Bar**: Single Arm/Disarm badge, FAULT indicator (muncul saat darurat), Flight Mode, indikator Baterai (V & %), dan Heartbeat latency.
- **Dual Viewport Kamera**:
  - `CAM 1`: Kamera utama depan
  - `CAM 2`: Kamera samping / bawah
  - Indikator FPS real-time (max 30 FPS client EMA) dan nav-status. Frame tidak patah (gambar disembunyikan sampai payload base64 valid dimuat penuh).
- **Instrumen Grafis**:
  - Kompas SVG (orientasi needle yaw real-time)
  - Artificial Horizon SVG (roll & pitch plane)
  - Canvas Radar: Lintasan jalur kapal (lat/lon ENU) dengan ring lingkaran dan sumbu N/S/E/W yang selalu tergambar meskipun kapal belum bergerak.

## 3. Cara Menjalankan Sistem

```bash
# 1. Jalankan program navigasi utama (Linux)
./setup.sh      # sekali saja
./run.sh

# 2. Buka dashboard di browser
http://<IP-NUC>:8080
```

`run.sh` akan memakai virtualenv `.venv` di root repo, memeriksa lib
Rust `modules/rust/libaterkia_rust.so`, memeriksa status geofence (warning keras bila
belum dikonfigurasi), lalu menjalankan `main.py`.

### Windows 10/11 NUC

```bat
setup.bat      :: sekali saja: .venv + dependency + aterkia_rust.dll
run.bat
```

`run.bat` langsung menjalankan `main.py` tanpa env flag. Ngrok dijalankan terpisah
ke `http://127.0.0.1:8765` bila dashboard publik dibutuhkan (lihat bagian 4).

## 4. Akses Internet via ngrok Static Domain (Opsional)

1. Sekali saja di NUC: `ngrok config add-authtoken <TOKEN>` (dari terminal, tidak disimpan di repo).
2. Isi `STATIC_TUNNEL_WS_URL = "wss://gracelyn-inbound-uncontagiously.ngrok-free.dev"` di bagian atas `<script>` `web/index.html`.
3. Jalankan ngrok terpisah: `ngrok http --url=https://gracelyn-inbound-uncontagiously.ngrok-free.dev 8765`,
   lalu `./run.sh` (Linux) atau `run.bat` (Windows).

### Vercel

Bila dashboard publik di-deploy dari repo ini, set **Root Directory** = `web`
(isi `web/`: `index.html` + `profile.webp`).

Catatan paket gratis ngrok: halaman interstitial browser dapat mengganggu WebSocket upgrade dari
host publik (Vercel). Uji lebih dulu; bila gagal atau tanpa internet, pakai akses LAN
`http://<IP-NUC>:8080`.
