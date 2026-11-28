# ASV Backend

Komputasi kendali (nav math, fuzzy P-gain, PID, mixer, geometri gate/box) dijalankan **Rust** (`rust/src/lib.rs`).
Python hanya menjembatani kamera, MAVLink, dan web.

## Struktur

```
main.py                  entry point headless (waypoint + navigator + web)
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
  plan.csv, tuning_params.json
web/index.html           dashboard statis (siap deploy Vercel)
rust/                    core Rust + libaterkia_rust.so
models/                  best5.onnx, box_hijau.onnx, blue_box.onnx, red_box.onnx
```

## Pasang

```bash
./setup.sh     # venv + dependency + build Rust
./run.sh       # jalankan
```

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

## Dashboard

- Lokal: `http://<ip>:8080` (halaman `web/index.html`).
- Produksi: deploy `web/` ke Vercel. Saat belum tersambung hanya muncul **Not connected…**.
  Isi alamat WebSocket kapal (mis. `wss://tunnel-anda/ws`) atau buka `https://…/?ws=wss://…`.
  Alamat disimpan di `localStorage`, jadi kunjungan berikutnya langsung tersambung.

## Tuning

`modules/tuning_params.json` (dibaca saat start):
`YOLO_FRAME_SKIP` (0 = deteksi tiap frame), `YOLO_INFERENCE_SIZE`, `VISION_P_GAIN`,
`FOCAL_LENGTH_PX`, `MIN_BUOY_AREA_PX`, ambang jarak gate/box, dan parameter misi lain.
`modules/config.py` menyimpan resolusi kamera (`FRAME_WIDTH/HEIGHT/VIDEO_HZ`) dan nama model.
