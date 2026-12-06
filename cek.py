"""cek.py — diagnosa cepat kamera / Pixhawk / ONNX / ABI Rust.

Semua logika diambil dari modules/ agar tidak ada duplikasi pembuka
kamera, pemindai port serial, atau parser model.
"""
import sys

from modules import rust_core as rc
from modules import camera as cam_mod
from modules import mavlink as mav_mod
from modules import config as cfg


def cmd_rust():
    if not rc.AVAILABLE:
        print("FAIL: pustaka Rust tidak ditemukan di rust/. Jalankan ./setup.sh")
        return 1
    try:
        ang = rc.normalize_angle(3.141592653589793)
        gain = rc.gate_p_gain(2.0, 100.0)
    except Exception as e:
        print(f"FAIL: ABI Rust tidak cocok: {e}")
        return 1
    print(f"OK: {rc.LIB_PATH}")
    print(f"    normalize_angle(pi)={ang:.6f}  gate_p_gain(2,100)={gain:.6f}")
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
