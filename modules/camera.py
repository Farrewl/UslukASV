"""camera.py — buka kamera USB (V4L2 di Linux, DirectShow/MSMF di Windows)."""
import glob
import os
import re
import shutil
import subprocess
import sys
import threading
import time

import cv2

BUFFER_SIZE = 1
WARMUP_TIMEOUT_S = 1.8
_IS_WIN = sys.platform == "win32"


def _backends():
    if _IS_WIN:
        return (cv2.CAP_DSHOW, cv2.CAP_MSMF, cv2.CAP_ANY)
    return (cv2.CAP_V4L2,)


def backend_name():
    if _IS_WIN:
        return "CAP_DSHOW (fallback CAP_MSMF)"
    return "CAP_V4L2"


def _v4l2_ctl(cap, *args):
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
    # v4l2-ctl bersifat opsional: perangkat virtual bisa menolak perintah ini.
    try:
        if lock_exposure:
            _v4l2_ctl(device, "-c", "auto_exposure=1")
        if lock_wb:
            _v4l2_ctl(device, "-c", "white_balance_automatic=0")
    except Exception:
        pass


def _realpath(path):
    try:
        return os.path.realpath(str(path))
    except Exception:
        return None


def list_devices():
    """Daftar node kamera Linux dan symlink /dev/v4l/by-id (diagnosa)."""
    if _IS_WIN:
        return []
    by_id = {}
    try:
        for name in sorted(os.listdir("/dev/v4l/by-id")):
            p = os.path.join("/dev/v4l/by-id", name)
            rp = _realpath(p)
            if rp:
                by_id[rp] = p
    except OSError:
        pass
    out = []
    for dev in sorted(glob.glob("/dev/video*")):
        out.append((dev, by_id.get(_realpath(dev))))
    return out


_logged_devices = False


def _log_devices_once():
    global _logged_devices
    if _logged_devices:
        return
    _logged_devices = True
    if _IS_WIN:
        return
    devs = list_devices()
    if not devs:
        print("[kamera] tidak ada /dev/video* terdeteksi")
        return
    print("[kamera] device terdeteksi: " + ", ".join(
        d + (f" -> {b}" if b else "") for d, b in devs))


def _configure(cap):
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
        if ok and frame is not None and getattr(frame, "size", 1) > 0:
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
    # MJPG/YUY2 hanya percepatan; perangkat virtual boleh menolak dan tetap
    # dibaca dengan format default perangkat.
    for fourcc in ("MJPG", "YUY2", None):
        ok, frame = _try_warmup(cap, fourcc)
        if ok:
            return True, frame
    return False, None


def _device_exists(device):
    if _IS_WIN:
        return True
    if isinstance(device, int):
        return os.path.exists(f"/dev/video{device}")
    if isinstance(device, str) and device.startswith("/dev/"):
        return os.path.exists(device)
    return True


def _open_device(device, width, height, fps):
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


def _same_target(a, b):
    if a is None or b is None:
        return False
    if isinstance(a, str) and a.isdigit():
        a = int(a)
    if isinstance(b, str) and b.isdigit():
        b = int(b)
    if isinstance(a, int) and isinstance(b, int):
        return a == b
    return _realpath(a) == _realpath(b)


def _device_path(value):
    if isinstance(value, int):
        return f"/dev/video{value}"
    text = str(value)
    if text.isdigit():
        return f"/dev/video{int(text)}"
    return text


def is_metadata_companion(target, primary):
    """True bila target adalah node metadata dari kamera fisik yang sama."""
    if _IS_WIN or target is None or primary is None:
        return False
    by_id = {}
    try:
        for name in os.listdir("/dev/v4l/by-id"):
            rp = _realpath(os.path.join("/dev/v4l/by-id", name))
            if rp:
                by_id[rp] = name
    except OSError:
        return False
    t_name = by_id.get(_realpath(_device_path(target)))
    p_name = by_id.get(_realpath(_device_path(primary)))
    if not t_name or not p_name or t_name == p_name:
        return False
    group = lambda n: re.sub(r"-video-index\d+$", "", n)
    return group(t_name) == group(p_name)


class CameraGrabber:
    """Pembaca frame latar belakang yang aman dihentikan sebelum release()."""

    def __init__(self, cap, frame_timeout_s=0.25):
        self.cap = cap
        self._frame_timeout_s = float(frame_timeout_s)
        self._stop_ev = threading.Event()
        self._cond = threading.Condition()
        self._frame = None
        self._seq = 0
        self._started = False
        self._released = False
        self._thread = threading.Thread(
            target=self._loop, daemon=True, name="CameraGrabber")

    def start(self):
        if not self._started:
            self._started = True
            self._thread.start()
        return self

    def _loop(self):
        while not self._stop_ev.is_set():
            cap = self.cap
            if cap is None:
                break
            try:
                ok, frame = cap.read()
            except Exception:
                ok, frame = False, None
            if self._stop_ev.is_set():
                break
            if ok and frame is not None and getattr(frame, "size", 1) > 0:
                with self._cond:
                    self._frame = frame
                    self._seq += 1
                    self._cond.notify_all()
            else:
                self._stop_ev.wait(0.02)

    def read(self):
        with self._cond:
            seq = self._seq
            if not self._cond.wait_for(
                    lambda: self._seq != seq or self._stop_ev.is_set(),
                    self._frame_timeout_s):
                return False, None
            if self._stop_ev.is_set():
                return False, None
            return True, self._frame

    def stop(self):
        if self._released:
            return
        self._released = True
        self._stop_ev.set()
        with self._cond:
            self._cond.notify_all()
        try:
            if self._thread.is_alive() and self._thread is not threading.current_thread():
                self._thread.join(timeout=1.5)
        finally:
            try:
                cap = self.cap
                self.cap = None
                if cap is not None:
                    cap.release()
            except Exception:
                pass

    def release(self):
        self.stop()


def open_camera(preferred, width=None, height=None, fps=None, exclude=None,
                lock_exposure=False, lock_wb=False, label="Kamera", quiet=False):
    """Buka target kamera yang dikonfigurasi; gagal = return (None, None)."""
    _log_devices_once()
    if isinstance(preferred, str) and preferred.isdigit():
        preferred = int(preferred)
    if not isinstance(preferred, (int, str)):
        if not quiet:
            print(f"ERROR: {label} target tidak valid: {preferred!r}")
        return None, None
    if _IS_WIN and isinstance(preferred, str):
        if not quiet:
            print(f"ERROR: {label} memakai path {preferred}; Windows butuh index numerik.")
        return None, None
    if _same_target(preferred, exclude):
        if not quiet:
            print(f"ERROR: {label} memakai device yang sama dengan kamera utama.")
        return None, None
    if is_metadata_companion(preferred, exclude):
        if not quiet:
            print(f"INFO: {label} dilewati (node metadata kamera utama).")
        return None, None
    if quiet and not _device_exists(preferred):
        return None, None

    cap, frame = _open_device(preferred, width, height, fps)
    if cap is None:
        if not quiet:
            print(f"ERROR: {label} tidak terdeteksi (target {preferred}).")
            if _IS_WIN:
                print("  Periksa kabel USB, Device Manager, dan izin kamera Windows.")
            else:
                print("  Periksa /dev/video*, kabel USB, dan izin grup video.")
        return None, None
    _apply_v4l2_locks(cap, preferred, lock_exposure, lock_wb)
    print(f"{label} terbuka: {preferred} ({frame.shape[1]}x{frame.shape[0]})")
    return cap, preferred
