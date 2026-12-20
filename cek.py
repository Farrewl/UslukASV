"""cek.py — diagnosa cepat kamera / Pixhawk / ONNX / ABI Rust.

Semua logika diambil dari modules/ agar tidak ada duplikasi pembuka
kamera, pemindai port serial, atau parser model.
"""
import sys
import time

from modules import rust_core as rc
from modules import camera as cam_mod
from modules import mavlink as mav_mod
from modules import config as cfg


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
        print("FAIL: pustaka Rust tidak ditemukan di rust/. Jalankan ./setup.sh")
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
    cap, index = cam_mod.open_camera(cfg.Config().CAMERA_INDEX)
    if not cap:
        print("FAIL: tidak ada kamera yang mengirim frame")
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
        print("FAIL: tidak ada port Pixhawk terdeteksi")
        return 1
    for dev in devs:
        print(f"OK: {dev}")
    return 0


def cmd_model():
    from modules.vision import OnnxYOLO

    c = cfg.Config()
    try:
        OnnxYOLO(c.MODEL_PATH)
    except Exception as e:
        print(f"FAIL: {e}")
        return 1
    print(f"OK: {c.MODEL_PATH}")
    return 0


CMDS = {"rust": cmd_rust, "kamera": cmd_kamera, "px4": cmd_px4, "model": cmd_model}

if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    fn = CMDS.get(cmd)
    if not fn:
        print("Pakai: python cek.py [rust|kamera|px4|model]")
        sys.exit(2)
    sys.exit(fn())
