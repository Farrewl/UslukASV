"""camera.py — buka kamera eksternal (USB/HDMI capture) lintas platform."""
import glob
import os
import platform

import cv2


def _backends():
    if platform.system() == "Windows":
        return (cv2.CAP_DSHOW, cv2.CAP_MSMF, 0)
    return (cv2.CAP_V4L2, 0)


def _candidate_indexes(preferred, exclude=None):
    indexes = []
    if isinstance(preferred, str) and preferred.isdigit():
        preferred = int(preferred)
    if isinstance(preferred, int):
        indexes.append(preferred)
    if platform.system() != "Windows":
        for dev in sorted(glob.glob("/dev/video*")):
            try:
                idx = int(dev.replace("/dev/video", ""))
            except ValueError:
                continue
            if idx not in indexes:
                indexes.append(idx)
    for idx in range(0, 8):
        if idx not in indexes:
            indexes.append(idx)
    if exclude is not None:
        indexes = [i for i in indexes if i != int(exclude)]
    return indexes


def open_camera(preferred=0, width=None, height=None, fps=None, exclude=None):
    """Return (cap, index) kamera yang benar-benar mengirim frame, else (None, None)."""
    env = os.environ.get("ASV_CAMERA")
    if env is not None and env.strip() != "":
        preferred = int(env) if env.strip().isdigit() else env.strip()

    for idx in _candidate_indexes(preferred, exclude):
        for backend in _backends():
            cap = cv2.VideoCapture(int(idx), backend)
            if not cap.isOpened():
                cap.release()
                continue
            try:
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            except Exception:
                pass
            if width and height:
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
            if fps:
                cap.set(cv2.CAP_PROP_FPS, float(fps))
            try:
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            except Exception:
                pass
            for _ in range(5):
                ok, frame = cap.read()
                if ok and frame is not None:
                    print(f"Kamera eksternal terbuka: index {idx} "
                          f"(backend {backend}, {frame.shape[1]}x{frame.shape[0]})")
                    return cap, idx
            cap.release()
    print("PERINGATAN: tidak ada kamera yang mengirim frame.")
    return None, None
