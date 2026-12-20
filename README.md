# ASV Backend

Komputasi kendali (nav math, fuzzy P-gain, PID, mixer, geometri gate/box) dijalankan **Rust** (`rust/src/lib.rs`).
Python hanya menjembatani kamera, MAVLink, dan web.

## Struktur

```
main.py                  entry point headless (navigator + web)
cek.py                   diagnosa kamera / PX4 / deteksi ONNX
modules/
  navigator_backend.py   logika misi (state machine)
  config.py              semua parameter (tuning_params.json untuk nilai runtime)
  camera.py              cari & buka kamera eksternal lintas platform
  mavlink.py             deteksi port/baud Pixhawk + heartbeat
  vision.py              deteksi ONNX via cv2.dnn
  rust_core.py           ctypes -> libaterkia_rust.so
  hub.py                 bus in-process untuk dashboard
  web.py                 WebSocket :8765 + server statis :8080
  tuning_params.json
web/index.html           dashboard statis
rust/                    core Rust + libaterkia_rust.so
models/                  best5.onnx, box_hijau.onnx, blue_box.onnx, red_box.onnx
```

## Pasang & Jalankan (Linux — CachyOS / Arch / Ubuntu)

```bash
./setup.sh     # venv + dependency + build Rust native (target-cpu=native)
./run.sh       # jalankan ASV
```

Repo ini murni Linux (CachyOS / Arch / Ubuntu).

- `.venv` wajib (menghindari PEP 668 pada Python sistem Arch/CachyOS).
- Pustaka Rust dibangun dengan `RUSTFLAGS="-C target-cpu=native"` (khusus mesin
  target; `libaterkia_rust.so` di-gitignore dan dibangun ulang di tiap mesin).
- Grup akses perangkat: `sudo usermod -aG uucp,video $USER` (Arch/CachyOS) atau
  `dialout,video` (Ubuntu/Debian), lalu login ulang.
- Dashboard: `http://<IP-NUC>:8080` (atau `http://localhost:8080`).

Override tanpa mengubah kode:
- `ASV_CAMERA=2` pilih index kamera (`/dev/video2` atau `/dev/cam_front`)
- `ASV_MAVLINK=/dev/ttyACM0` pilih port Pixhawk (auto-detect `/dev/serial/by-id/*`, `/dev/ttyACM*`, `/dev/ttyUSB*`)
- `ASV_BAUD=115200` paksa baud (default auto, urutan coba: 115200 → 57600 → 921600 → 460800)
- `ASV_ALLOW_NO_TELEM=1` mode uji laptop tanpa Pixhawk (thruster tetap DISARMED/thrust 0)
- `ASV_CV_THREADS=2`, `OMP_NUM_THREADS=2`, `OPENBLAS_NUM_THREADS=1` batas thread CPU
- `CAMERA_LOCK_EXPOSURE` / `CAMERA_LOCK_WB` (di `tuning_params.json`, default `false`)
  mengunci exposure/white balance lewat `v4l2-ctl` bila `v4l-utils` terpasang

## QGroundControl bareng Python (tanpa MAVProxy)

Python satu-satunya yang memegang serial Pixhawk. Packet serial diteruskan dua arah lewat UDP:
serial → QGC (`GCS_IP:GCS_PORT`) dan QGC → serial.

```bash
GCS_FORWARD=1 GCS_IP=127.0.0.1 GCS_PORT=14550 ./run.sh
```

Di QGC tambahkan link UDP yang listen di port `14550`. Python akan mengirim telemetri ke port itu;
QGC membalas dari alamatnya sendiri, lalu Python meneruskan balasan (Arm/Disarm, ganti mode,
GPS virtual) langsung ke Pixhawk. Tidak perlu MAVProxy, tidak ada `Device or resource busy`.
Saat program berhenti (`q` / Ctrl+C), thruster dikirim netral `0` sebelum socket dan serial ditutup.

## Cek cepat

```bash
python3 cek.py kamera   # port kamera + snapshot captures/
python3 cek.py px4      # port/baud + ATTITUDE/GPS/baterai
python3 cek.py model    # deteksi + gambar kotak & titik tengah
```

## Dashboard (Lokal / LAN)

Dashboard adalah antarmuka web statis mandiri (tanpa CDN, tanpa dependency luar).

- Buka di browser: `http://localhost:8080` (dari NUC) atau `http://<IP-NUC>:8080` (dari laptop/HP di Wi-Fi yang sama).
- Host lokal/LAN otomatis memakai `ws://<hostname>:8765/` (fallback `:8766` bila 8765 sibuk), auto-reconnect tiap 2 detik, watchdog socket basi 10 detik.
- Tampilan 1 layar penuh: top bar (koneksi, arm, FAULT, mode, baterai, heartbeat), dual kamera `CAM 1` + `CAM 2 · SIDE`, kompas SVG, artificial horizon SVG, 9 tile telemetri, bar thrust, dan radar lintasan.

## Akses dari Internet (ngrok Static Domain)

Opsional, untuk membuka dashboard publik (mis. Vercel) tanpa input manual.

1. **Sekali saja di NUC** — daftarkan authtoken ngrok dari terminal (jangan pernah ditulis ke file repo):
   ```bash
   ngrok config add-authtoken <TOKEN>
   ```
2. **Pilih domain statis** di dashboard ngrok, mis. `aterkia-asv.ngrok-free.app`.
3. **Isi `STATIC_TUNNEL_WS_URL`** di bagian atas `<script>` `web/index.html`:
   ```js
   const STATIC_TUNNEL_WS_URL = "wss://aterkia-asv.ngrok-free.app";
   ```
4. **Set `TUNNEL_DOMAIN`** saat menjalankan program:
   ```bash
   TUNNEL_DOMAIN=aterkia-asv.ngrok-free.app ./run.sh
   ```
   `run.sh` menyalakan `ngrok http` ke port WebSocket lokal (`ASV_WS_PORT`, default 8765), log ke `/tmp/aterkia_ngrok.log`, dan mematikan ngrok setelah Python selesai. Bila `TUNNEL_DOMAIN` kosong atau `ngrok` belum ada, program tetap jalan dan hanya mencetak `[WARN]`.

> **Peringatan:** pada paket gratis ngrok, browser bisa menampilkan halaman interstitial/peringatan
> sebelum WebSocket upgrade dari Vercel. Uji dulu koneksi `wss://` dari halaman publik sebelum
> pertandingan. Bila gagal atau venue tanpa internet, gunakan akses LAN langsung `http://<IP-NUC>:8080`.

## Tuning

`modules/tuning_params.json` (dibaca saat start):
`YOLO_FRAME_SKIP` (0 = deteksi tiap frame), `YOLO_INFERENCE_SIZE`, `VISION_P_GAIN`,
`FOCAL_LENGTH_PX`, `MIN_BUOY_AREA_PX`, ambang jarak gate/box, dan parameter misi lain.
`modules/config.py` menyimpan resolusi kamera (`FRAME_WIDTH/HEIGHT/VIDEO_HZ`) dan nama model.

## Aturan Git — WAJIB

- **DILARANG** commit atau push ke branch `main` pada repositori `aterkia/asv_backend` (`https://github.com/Roboboat-Aterkia/asv_backend.git`). Branch `main` harus tetap di commit `ae5876b`.
- Repo Tim (`origin`): HANYA ke `dev/ibnu`. Jangan pernah push ke `main` repo tim.
- Repo Pribadi (`public`): boleh langsung ke `main`.
- Perintah push:
  ```bash
  git push origin dev/ibnu               # ke repo tim
  git push public dev/ibnu:main          # ke repo pribadi
  ```
