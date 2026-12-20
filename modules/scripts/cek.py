"""cek.py — diagnosa cepat kamera / Pixhawk / ONNX / ABI Rust.

Semua logika diambil dari modules/ agar tidak ada duplikasi pembuka
kamera, pemindai port serial, atau parser model.
Dijalankan dari direktori kerja mana pun:
    .venv/bin/python modules/scripts/cek.py rust            (Linux)
    .venv\\Scripts\\python.exe modules\\scripts\\cek.py rust   (Windows)
"""
import sys
from pathlib import Path

# Root repo = dua level di atas modules/scripts/ agar `import modules...` jalan
# walau dipanggil langsung dari direktori kerja lain.
_ROOT = Path(__file__).resolve().parents[2]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

import time

from modules import rust_core as rc
from modules import camera as cam_mod
from modules import mavlink as mav_mod
from modules import config as cfg

_IS_WIN = sys.platform == "win32"
_SETUP = "modules\\scripts\\setup.bat" if _IS_WIN else "./modules/scripts/setup.sh"
_LIB = "aterkia_rust.dll" if _IS_WIN else "libaterkia_rust.so"

def _bench(label, fn, repeat=20000):
    # pemanasan agar cache/JIT ctypes stabil sebelum diukur
    for _ in range(200):
        fn()
    t0 = time.perf_counter()
    for _ in range(repeat):
        fn()
    dt = time.perf_counter() - t0
    per_us = dt / repeat * 1e6
    print(f"    {label:<22} {per_us:7.3f} us/op  ({repeat} iter)")
    return per_us

def cmd_rust():
    if not rc.AVAILABLE:
        print(f"FAIL: pustaka Rust ({_LIB}) tidak ditemukan di modules/rust/. Jalankan {_SETUP}")
        return 1
    try:
        ang = rc.normalize_angle(3.141592653589793)
        gain = rc.gate_p_gain(2.0, 100.0)
        pid = rc.PID(kp=1.0, ki=0.0, kd=0.05, output_limit=0.8)
        ekf = rc.EKF(init_heading=0.0)
        ekf.predict(0.1, 0.033)
    except Exception as e:
        print(f"FAIL: ABI Rust tidak cocok: {e}")
        return 1
    print(f"OK: {rc.LIB_PATH}")
    print(f"    normalize_angle(pi)={ang:.6f}  gate_p_gain(2,100)={gain:.6f}")
    print(f"    latensi per panggilan FFI (target < 1 us pada core i5+/Ryzen 5+):")
    _bench("cf_pid_update", lambda: pid.update(0.1, 0.033))
    _bench("cf_ekf_predict", lambda: ekf.predict(0.1, 0.033))
    _bench("fuzzy_gate_p_gain", lambda: rc.gate_p_gain(2.0, 100.0))
    _bench("gv_yaw_correction", lambda: rc.yaw_correction(100.0, 320.0, 3.0, 350.0))
    return 0

def cmd_kamera():
    print(f"Backend kamera: {cam_mod.backend_name()}")
    cap, index = cam_mod.open_camera(cfg.Config().CAMERA_INDEX)
    if not cap:
        print("FAIL: tidak ada kamera yang mengirim frame")
        if _IS_WIN:
            print("HINT: izinkan Python di Settings > Privacy > Camera, atau set ASV_CAMERA=0/1")
        else:
            print("HINT: cek izin grup video dan set ASV_CAMERA=0/1 atau /dev/cam_front")
        return 1
    print(f"OK: kamera index {index}")
    cap.release()
    return 0

def cmd_px4():
    try:
        devs = mav_mod.list_candidates()
    except Exception as e:
        print(f"FAIL: {e}")
        return 1
    if not devs:
        if _IS_WIN:
            print("FAIL: tidak ada port COM* Pixhawk terdeteksi (cek kabel USB & driver)")
        else:
            print("FAIL: tidak ada port Pixhawk terdeteksi (/dev/serial/by-id atau /dev/ttyACM*)")
        return 1
    for dev in devs:
        print(f"OK: {dev}")
    return 0

def cmd_model(extra=()):
    from modules.vision import OnnxYOLO

    c = cfg.Config()
    try:
        m = OnnxYOLO(c.MODEL_PATH, clahe=getattr(c, 'VISION_CLAHE', True))
    except Exception as e:
        print(f"FAIL: {e}")
        return 1
    print(f"OK: {c.MODEL_PATH} (runtime={m.runtime}, clahe={m.clahe_enabled})")
    if "--compare-clahe" in tuple(extra):
        import numpy as np
        frame = np.full((360, 640, 3), 96, np.uint8)
        for flag in (False, True):
            mm = OnnxYOLO(c.MODEL_PATH, clahe=flag)
            t0 = time.perf_counter()
            res = mm(frame, imgsz=c.YOLO_INFERENCE_SIZE, conf=c.YOLO_CONF)
            dt_ms = (time.perf_counter() - t0) * 1000.0
            n = sum(len(r.boxes) for r in res)
            print(f"    clahe={flag}: raw_shape={mm.last_raw_shape} "
                  f"raw_max_conf={mm.last_raw_max_conf:.4f} det_lolos={n} ({dt_ms:.1f} ms)")
    return 0

CMDS = {"rust": cmd_rust, "kamera": cmd_kamera, "px4": cmd_px4, "model": cmd_model}

if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    fn = CMDS.get(cmd)
    if not fn:
        print("Pakai: python modules/scripts/cek.py [rust|kamera|px4|model] [--compare-clahe]")
        sys.exit(2)
    sys.exit(fn(sys.argv[2:]) if cmd == "model" else fn())
