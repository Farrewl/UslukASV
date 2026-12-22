# ASV Backend

Komputasi kendali (nav math, fuzzy P-gain/PID, mixer, geometri gate/box,
SafetyCore, MissionCore/FSM, tracker, geofence, staleness) dijalankan **Rust**
(`modules/rust/src/lib.rs`). Python hanya menjembatani kamera, ONNX mentah,
MAVLink, dan web.

## Struktur

```
main.py                    entry point headless (navigator + web)
requirements.txt
setup.sh / run.sh          launcher Linux
setup.bat / run.bat        launcher Windows
web/                       index.html + profile.webp
modules/
  scripts/                 cek.py (diagnosa)
  navigator_backend.py     I/O kamera/MAVLink + glue state machine
  config.py                semua parameter (tuning_params.json untuk nilai runtime)
  camera.py                kamera: V4L2 (Linux) / DirectShow-MSMF (Windows)
  mavlink.py               deteksi port/baud Pixhawk + heartbeat (tty / COM*)
  vision.py                deteksi ONNX via onnxruntime / cv2.dnn
  rust_core.py             ctypes -> SafetyCore/MissionCore/Tracker/GeofenceCore
  hub.py                   bus in-process untuk dashboard
  web.py                   WebSocket :8765 + server statis :8080
  tuning_params.json
  models/                  best5.onnx, box_hijau.onnx, blue_box.onnx, red_box.onnx
  rust/                    core Rust (src/lib.rs) + libaterkia_rust.so / aterkia_rust.dll
  deploy/                  asv.service + 99-aterkia-usb.rules
  docs/                    README.md + DEPLOYMENT_GUIDE.md
  tests/                   pytest + test_ws_url.mjs
```

## Pasang & Jalankan (Linux — CachyOS / Arch / Ubuntu)

```bash
./setup.sh     # venv + dependency + build Rust native (target-cpu=native)
./run.sh       # jalankan ASV
```

Satu codebase untuk Linux (CachyOS / Arch / Ubuntu) dan Windows 10/11 NUC.

- `.venv` wajib (menghindari PEP 668 pada Python sistem Arch/CachyOS).
- Pustaka Rust dibangun dengan `RUSTFLAGS="-C target-cpu=native"` (khusus mesin
  target; `libaterkia_rust.so` di-gitignore dan dibangun ulang di tiap mesin).
- Grup akses perangkat: `sudo usermod -aG uucp,video $USER` (Arch/CachyOS) atau
  `dialout,video` (Ubuntu/Debian), lalu login ulang.
- Dashboard: `http://<IP-NUC>:8080` (atau `http://localhost:8080`).

## Pasang & Jalankan (Windows 10/11 NUC x64)

Prasyarat: Python 3.11/3.12 64-bit (centang *Add python.exe to PATH*), **Visual Studio
Build Tools** dengan workload *Desktop development with C++*, dan Rustup
(`x86_64-pc-windows-msvc`).

```bat
setup.bat     :: sekali saja: .venv + dependency + build aterkia_rust.dll
run.bat       :: jalankan ASV (Ctrl+C = thrust 0 + disarm)
```

- `setup.bat` menyalin hasil build `aterkia_rust.dll` (atau `libaterkia_rust.dll`
  untuk toolchain GNU) ke `modules\rust\aterkia_rust.dll`. DLL di-gitignore,
  selalu dibangun ulang di tiap mesin.
- Port serial: `COM*` Pixhawk/PX4/FMU/USB-serial dideteksi otomatis; `ASV_MAVLINK=COM3`
  bila perlu dipaksa. Tutup QGroundControl / Mission Planner sebelum menjalankan `run.bat`.
- Izin kamera: Settings > Privacy & security > Camera > izinkan desktop apps.
  Firewall: izinkan Python untuk *Private networks* agar dashboard LAN bisa diakses.
- `run.bat` langsung menjalankan `main.py` tanpa env flag. Ngrok dijalankan terpisah
  bila dashboard publik dibutuhkan.

Override tanpa mengubah kode:
- `ASV_CAMERA=2` pilih index kamera (`/dev/video2` atau `/dev/cam_front`)
- `ASV_MAVLINK=/dev/ttyACM0` pilih port Pixhawk (auto-detect `/dev/serial/by-id/*`, `/dev/ttyACM*`, `/dev/ttyUSB*`)
- `ASV_BAUD=115200` paksa baud (default auto, urutan coba: 115200 → 57600 → 921600 → 460800)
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
2. **Pilih domain statis** di dashboard ngrok. Domain yang dipakai proyek ini:
   `gracelyn-inbound-uncontagiously.ngrok-free.dev`.
3. **Isi `STATIC_TUNNEL_WS_URL`** di bagian atas `<script>` `web/index.html`:
   ```js
   const STATIC_TUNNEL_WS_URL = "wss://gracelyn-inbound-uncontagiously.ngrok-free.dev";
   ```
4. **Jalankan ngrok terpisah** ke port WebSocket lokal 8765:
   ```bash
   ngrok http --url=https://gracelyn-inbound-uncontagiously.ngrok-free.dev 8765
   ```
   Lalu jalankan `./run.sh` (Linux) atau `run.bat` (Windows).
5. **Vercel**: bila dashboard publik di-host dari repo ini, set *Root Directory* = `web`.

> **Peringatan:** pada paket gratis ngrok, browser bisa menampilkan halaman interstitial/peringatan
> sebelum WebSocket upgrade dari Vercel. Uji dulu koneksi `wss://` dari halaman publik sebelum
> pertandingan. Bila gagal atau venue tanpa internet, gunakan akses LAN langsung `http://<IP-NUC>:8080`.

## Tuning

`modules/tuning_params.json` (dibaca saat start):
`YOLO_FRAME_SKIP` (0 = deteksi tiap frame), `YOLO_INFERENCE_SIZE`, `VISION_P_GAIN`,
`FOCAL_LENGTH_PX`, `MIN_BUOY_AREA_PX`, ambang jarak gate/box, dan parameter misi lain.
`modules/config.py` menyimpan resolusi kamera (`FRAME_WIDTH/HEIGHT/VIDEO_HZ`) dan nama model.

Diagnosa cepat:

```bash
.venv/bin/python modules/scripts/cek.py rust
.venv/bin/python modules/scripts/cek.py camera
.venv/bin/python modules/scripts/cek.py serial
```

## Aturan Git — WAJIB

- Repo tim `Roboboat-Aterkia/asv_backend` (`origin`): HANYA branch `dev/ibnu`. Branch `main` harus tetap di commit `ae5876b`; jangan pernah push ke `main`.
- Repo pribadi `Farrewl/UslukASV` (`public`): boleh langsung ke `main`.
- Perintah push:
  ```bash
  git push origin dev/ibnu               # ke repo tim
  git push public dev/ibnu:main          # ke repo pribadi
  ```
