"""camera.py — buka kamera latensi rendah (V4L2 di Linux, DirectShow/MSMF di Windows).

Di Linux semua pembukaan kamera memakai backend `cv2.CAP_V4L2` eksplisit.
Di Windows diprioritaskan `cv2.CAP_DSHOW`, fallback `cv2.CAP_MSMF`, lalu
backend default OpenCV. Buffer diset 1 supaya frame yang dibaca selalu frame
terbaru, bukan antrean basi.
"""
import glob
import os
import shutil
import subprocess
import sys
import time

import cv2

BUFFER_SIZE = 1
WARMUP_TIMEOUT_S = 1.8
_IS_WIN = sys.platform == "win32"


def _backends():
    """Urutan backend OpenCV sesuai OS."""
    if _IS_WIN:
        return (cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY)
    return (cv2.CAP_V4L2,)


def backend_name():
    if _IS_WIN:
        return "CAP_DSHOW (fallback CAP_MSMF)"
    return "CAP_V4L2"


def _v4l2_ctl(cap, *args):
    """Kunci exposure/white balance lewat v4l2-ctl bila tersedia.

    Diam-diam dilewati di Windows atau bila `v4l2-utils` tidak terpasang
    (umum di CachyOS minimal).
    """
    if _IS_WIN or shutil.which("v4l2-ctl") is None:
        return
    try:
        if isinstance(cap, str) and cap.startswith("/dev/"):
            dev = cap
        elif isinstance(cap, int):
            dev = f"/dev/video{cap}"
        else:
            return
        subprocess.run(
            ["v4l2-ctl", "-d", dev, *args],
            check=False, timeout=1.0,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    except Exception:
        pass


def _apply_v4l2_locks(cap, device, lock_exposure=False, lock_wb=False):
    if _IS_WIN or not (lock_exposure or lock_wb):
        return
    if lock_exposure:
        # mode 1 = manual, nilai absolut 0..~2000 tergantung sensor
        _v4l2_ctl(device, "-c", "auto_exposure=1")
    if lock_wb:
        _v4l2_ctl(device, "-c", "white_balance_automatic=0")


def _candidate_indexes(preferred, exclude=None):
    indexes = []
    if isinstance(preferred, str) and preferred.isdigit():
        preferred = int(preferred)
    if isinstance(preferred, int):
        indexes.append(preferred)
    if not _IS_WIN:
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


def _configure(cap):
    """Latensi rendah: buffer 1 lebih dulu, baru format res/FPS.

    Sebagian driver (mis. DirectShow/MSMF) menolak CAP_PROP_BUFFERSIZE;
    kegagalan diabaikan agar kamera tetap terbuka.
    """
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, BUFFER_SIZE)
    except Exception:
        pass


def _try_warmup(cap, fourcc=None):
    if fourcc:
        try:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        except Exception:
            pass
    start = time.monotonic()
    while time.monotonic() - start < WARMUP_TIMEOUT_S:
        try:
            ok, frame = cap.read()
        except Exception:
            ok, frame = False, None
        if ok and frame is not None:
            return True, frame
        time.sleep(0.05)
    return False, None


def _configure_and_warmup(cap, width, height, fps):
    _configure(cap)
    if width and height:
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, int(width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, int(height))
        except Exception:
            pass
    if fps:
        try:
            cap.set(cv2.CAP_PROP_FPS, float(fps))
        except Exception:
            pass

    # MJPG dulu (bandwidth USB lebih kecil), fallback aman ke format asli/YUYV.
    ok, frame = _try_warmup(cap, "MJPG")
    if ok:
        return True, frame
    return _try_warmup(cap, None)


def _open_device(device, width, height, fps):
    """Buka satu kamera dengan backend sesuai OS dan pastikan mengirim frame."""
    for backend in _backends():
        cap = None
        try:
            cap = cv2.VideoCapture(device, backend)
        except Exception:
            cap = None
        if cap is None or not cap.isOpened():
            if cap is not None:
                cap.release()
            continue
        ok, frame = _configure_and_warmup(cap, width, height, fps)
        if ok:
            return cap, frame
        cap.release()
    return None, None


def _open_path(path, width, height, fps):
    """Buka node kamera lewat path symlink udev (mis. /dev/cam_front)."""
    cap, frame = _open_device(path, width, height, fps)
    if cap is None:
        return None, None
    print(f"Kamera eksternal terbuka: {path} ({frame.shape[1]}x{frame.shape[0]})")
    return cap, path


def open_camera(preferred=0, width=None, height=None, fps=None, exclude=None,
                lock_exposure=False, lock_wb=False):
    """Return (cap, index) kamera yang benar-benar mengirim frame, else (None, None)."""
    env = os.environ.get("ASV_CAMERA")
    if env is not None and env.strip() != "":
        preferred = int(env) if env.strip().isdigit() else env.strip()

    # path symlink udev (/dev/cam_front, /dev/asv_cam0, ...) dicoba langsung (Linux)
    if isinstance(preferred, str) and not preferred.isdigit():
        if _IS_WIN:
            print(f"PERINGATAN: path kamera {preferred} diabaikan di Windows; pakai indeks numerik.")
        else:
            cap, dev = _open_path(preferred, width, height, fps)
            if cap is not None:
                _apply_v4l2_locks(cap, dev, lock_exposure, lock_wb)
                return cap, dev
            print(f"PERINGATAN: path kamera {preferred} gagal, cari index numerik.")

    for idx in _candidate_indexes(preferred, exclude):
        cap, frame = _open_device(int(idx), width, height, fps)
        if cap is None:
            continue
        _apply_v4l2_locks(cap, int(idx), lock_exposure, lock_wb)
        print(f"Kamera eksternal terbuka: index {idx} ({frame.shape[1]}x{frame.shape[0]})")
        return cap, idx

    print("PERINGATAN: tidak ada kamera yang mengirim frame.")
    return None, None
