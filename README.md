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

## Pasang & Jalankan

### Linux (NUC/Jetson)
```bash
./setup.sh     # setup venv + build Rust
./run.sh       # jalankan ASV
```

### Windows (NUC)
Buka `Command Prompt` (CMD) di folder proyek:
```bat
setup.bat      # setup venv + build Rust
run.bat        # jalankan ASV
```

Dashboard dapat diakses di `http://<IP-NUC>:8080`.

Override tanpa mengubah kode:
- `ASV_CAMERA=2` pilih index kamera
- `ASV_MAVLINK=/dev/ttyACM0` atau `COM8` pilih port Pixhawk (auto-detect `/dev/ttyACM*` / `COM*`)
- `ASV_BAUD=115200` paksa baud (default auto, urutan coba: 115200 → 57600 → 921600 → 460800)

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

## Dashboard (Lokal / LAN Langsung)

Dashboard adalah antarmuka web statis mandiri untuk TSI dan monitoring misi, **langsung tersambung tanpa internet / tanpa cloudflared / tanpa Gist**.

- Buka di browser: `http://localhost:8080` (dari NUC) atau `http://<IP-NUC>:8080` (dari laptop/HP yang satu jaringan Wi-Fi/router kapal).
- Dashboard otomatis membuka WebSocket ke `ws://<hostname>:8765/` (rotasi fallback ke port `8766` jika 8765 sibuk, auto-reconnect tiap 2 detik, watchdog 10 detik).
- Tampilan langsung aktif penuh (tanpa standby blocker): dual kamera (CAM 1 & CAM 2 · SIDE), kompas SVG, artificial horizon, bar THRUST/SPEED, telemetri misi, dan canvas radar.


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
