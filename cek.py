"""cek.py — diagnosa kamera, PX4, dan deteksi ONNX (tanpa menjalankan misi).

Pakai:  python3 cek.py            (semua)
        python3 cek.py kamera     (cari port kamera)
        python3 cek.py px4        (cari port & baud Pixhawk)
        python3 cek.py model      (uji deteksi + simpan hasil ke captures/)
"""
import os
import sys
import time

import cv2

from modules import camera as cam_mod
from modules import config as cfg
from modules import mavlink as mav_mod
from modules import vision

CFG = cfg.Config()

MODELS = {
    "gate": CFG.MODEL_PATH,
    "box_hijau": CFG.BOX_MODEL_PATH,
    "blue_box": CFG.BLUE_BOX_MODEL_PATH,
    "red_box": CFG.RED_DOCK_MODEL_PATH,
}


def cek_kamera():
    print("== KAMERA ==")
    for dev in sorted(os.listdir("/dev")):
        if dev.startswith("video"):
            print(f"  /dev/{dev}")
    cap, idx = cam_mod.open_camera(0, 1280, 720)
    if cap is None:
        print("  TIDAK ADA kamera yang mengirim frame.")
        return None
    ok, frame = cap.read()
    print(f"  index {idx} OK  shape={frame.shape}")
    path = "captures/cek_kamera.jpg"
    os.makedirs("captures", exist_ok=True)
    cv2.imwrite(path, frame)
    print(f"  snapshot -> {path}")
    cap.release()
    return frame


def cek_px4():
    print("== PX4 / MAVLink ==")
    print(f"  kandidat: {mav_mod.list_candidates(CFG.SERIAL_PORT)}")
    master, label = mav_mod.connect(CFG.SERIAL_PORT, CFG.BAUD_RATE)
    if master is None:
        print(f"  GAGAL: {label}")
        return
    print(f"  TERHUBUNG: {label} sysid={master.target_system}")
    mav_mod.request_streams(master)
    seen = {}
    t0 = time.time()
    while time.time() - t0 < 6.0:
        msg = master.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        t = msg.get_type()
        if t not in seen:
            seen[t] = 0
        seen[t] += 1
        if t == "ATTITUDE":
            print(f"  ATTITUDE yaw={msg.yaw * 57.2958:.1f} deg")
        elif t == "GLOBAL_POSITION_INT":
            print(f"  GPS lat={msg.lat / 1e7:.6f} lon={msg.lon / 1e7:.6f} fix_type={msg.lat and 3 or 0}")
        elif t == "SYS_STATUS":
            print(f"  BATERAI {msg.voltage_battery / 1000.0:.2f} V  sisa={msg.battery_remaining}%")
    print(f"  pesan diterima: {seen}")
    master.close()


def cek_model(frame=None):
    print("== DETEKSI ONNX ==")
    if frame is None:
        cap, idx = cam_mod.open_camera(0, 1280, 720)
        if cap is None:
            print("  tidak ada kamera.")
            return
        _, frame = cap.read()
        cap.release()
    h, w = frame.shape[:2]
    for name, path in MODELS.items():
        if not os.path.exists(path):
            print(f"  {name}: file tidak ada ({path})")
            continue
        t0 = time.time()
        model = vision.OnnxYOLO(path)
        res = model(frame, imgsz=CFG.YOLO_INFERENCE_SIZE, conf=0.25)
        cols = set()
        for r in res:
            for b in r.boxes:
                x1, y1, x2, y2 = map(int, b.xyxy[0])
                cols.add(int(b.cls[0]))
                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)
                cv2.drawMarker(frame, ((x1 + x2) // 2, (y1 + y2) // 2), (0, 0, 255), cv2.MARKER_CROSS, 14, 2)
                cv2.putText(frame, f"{name}#{int(b.cls[0])} {b.conf[0]:.2f}", (x1, max(12, y1 - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
        n = sum(len(r.boxes) for r in res) if res else 0
        print(f"  {name}: {n} deteksi ({(time.time() - t0) * 1000:.0f} ms)")
    os.makedirs("captures", exist_ok=True)
    out = "captures/cek_model.jpg"
    cv2.imwrite(out, cv2.resize(frame, (w * 640 // h, 640)))
    print(f"  hasil -> {out}")


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "semua"
    frame = cek_kamera() if what in ("semua", "kamera") else None
    if what in ("semua", "px4"):
        cek_px4()
    if what in ("semua", "model"):
        cek_model(frame)
