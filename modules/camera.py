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


def _realpath(path):
    try:
        return os.path.realpath(str(path))
    except Exception:
        return None


def _exclude_sets(exclude):
    """Target yang harus dilewati: set index numerik + set realpath (V4L2 symlink)."""
    idxs, paths = set(), set()
    if exclude is None:
        return idxs, paths
    if isinstance(exclude, str) and exclude.isdigit():
        exclude = int(exclude)
    if isinstance(exclude, int):
        idxs.add(exclude)
        if not _IS_WIN:
            rp = _realpath(f"/dev/video{exclude}")
            if rp:
                paths.add(rp)
    else:
        rp = _realpath(exclude)
        if rp:
            paths.add(rp)
    return idxs, paths


def list_devices():
    """Daftar node kamera Linux + symlink /dev/v4l/by-id (untuk log/diagnosa)."""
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
    txt = ", ".join(
        d + (f" -> {b}" if b else "")
        + (" [bawaan laptop, dilewati]" if _is_builtin(os.path.basename(d)[5:]) else "")
        for d, b in devs)
    print(f"[kamera] device terdeteksi: {txt}")


def _strict_mode(strict, preferred):
    """Mode ketat: jangan fallback diam-diam ke index 0."""
    if strict is not None:
        return bool(strict)
    if os.environ.get("ASV_CAMERA_STRICT", "0").lower() in ("1", "true", "yes"):
        return True
    if isinstance(preferred, str) and not preferred.isdigit():
        return True
    return bool((os.environ.get("ASV_CAMERA") or "").strip())


# Kamera bawaan laptop ditandai lewat nama sysfs (Linux). Windows tidak
# menyediakan nama device lewat OpenCV; atur index/path manual di config.
_BUILTIN_HINTS = ("integrated camera", "internal camera", "laptop")


def _device_name(index):
    if _IS_WIN:
        return ""
    try:
        with open(f"/sys/class/video4linux/video{int(index)}/name") as f:
            return f.read().strip()
    except (OSError, ValueError):
        return ""


def _is_builtin(index):
    name = _device_name(index).lower()
    return any(h in name for h in _BUILTIN_HINTS)


def _allow_builtin():
    return os.environ.get("ASV_ALLOW_BUILTIN_CAM", "0").strip().lower() in ("1", "true", "yes")


def _path_index(path):
    """Index /dev/videoN dari path atau symlink udev; None bila bukan video node."""
    rp = _realpath(path) or str(path)
    base = os.path.basename(rp)
    if base.startswith("video") and base[5:].isdigit():
        return int(base[5:])
    return None


def _candidate_indexes(preferred, exclude=None):
    indexes = []
    excl_idx, excl_paths = _exclude_sets(exclude)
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
    indexes = [i for i in indexes if i not in excl_idx]
    if not _IS_WIN and excl_paths:
        indexes = [i for i in indexes
                   if _realpath(f"/dev/video{i}") not in excl_paths]
    if not _allow_builtin():
        indexes = [i for i in indexes if not _is_builtin(i)]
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
    return cap, path


def open_camera(preferred=0, width=None, height=None, fps=None, exclude=None,
                lock_exposure=False, lock_wb=False, strict=None, label="Kamera",
                env_override=True):
    """Return (cap, index|path) kamera yang benar-benar mengirim frame.

    Mode ketat (strict/asv_camera_strict/path/ASV_CAMERA) tidak pernah
    fallback diam-diam ke index lain; target yang disetel dicoba ulang oleh
    pemanggil (backoff) sampai perangkat tersedia.
    """
    env = os.environ.get("ASV_CAMERA") if env_override else None
    if env is not None and env.strip() != "":
        preferred = int(env) if env.strip().isdigit() else env.strip()

    strict = _strict_mode(strict, preferred)
    _log_devices_once()
    excl_idx, excl_paths = _exclude_sets(exclude)

    # path permanen udev (/dev/v4l/by-id/..., /dev/cam_front, ...)
    if isinstance(preferred, str) and not preferred.isdigit():
        if _IS_WIN:
            print(f"PERINGATAN: path kamera {preferred} diabaikan di Windows; pakai indeks numerik.")
        elif not _allow_builtin() and _is_builtin(_path_index(preferred)):
            print(f"PERINGATAN: {label} {preferred} adalah kamera bawaan laptop "
                  f"({_device_name(_path_index(preferred))}); dilewati. "
                  f"Set ASV_ALLOW_BUILTIN_CAM=1 bila memang ingin memakainya.")
            return None, None
        elif _realpath(preferred) in excl_paths:
            print(f"PERINGATAN: {label} {preferred} sama dengan kamera yang sudah dipakai.")
            return None, None
        else:
            cap, dev = _open_path(preferred, width, height, fps)
            if cap is not None:
                _apply_v4l2_locks(cap, dev, lock_exposure, lock_wb)
                print(f"{label} terbuka: {dev}")
                return cap, dev
            print(f"ERROR: {label} path {preferred} gagal dibuka/dibaca "
                  f"({'mode ketat: tidak fallback ke index lain' if strict else 'coba index numerik'}).")
        if strict:
            return None, None

    if strict and isinstance(preferred, int):
        if not _allow_builtin() and _is_builtin(preferred):
            print(f"PERINGATAN: {label} index {preferred} adalah kamera bawaan laptop "
                  f"({_device_name(preferred)}); dilewati.")
            return None, None
        if preferred in excl_idx:
            print(f"PERINGATAN: {label} index {preferred} sama dengan kamera yang sudah dipakai.")
            return None, None
        if not _IS_WIN and _realpath(f"/dev/video{preferred}") in excl_paths:
            print(f"PERINGATAN: {label} index {preferred} menunjuk device yang sama (realpath).")
            return None, None
        candidates = [preferred]
    else:
        candidates = _candidate_indexes(preferred, exclude)

    for idx in candidates:
        if int(idx) in excl_idx:
            continue
        if not _IS_WIN and _realpath(f"/dev/video{idx}") in excl_paths:
            continue
        cap, frame = _open_device(int(idx), width, height, fps)
        if cap is None:
            continue
        _apply_v4l2_locks(cap, int(idx), lock_exposure, lock_wb)
        print(f"{label} terbuka: index {idx} ({frame.shape[1]}x{frame.shape[0]})")
        return cap, idx

    print(f"PERINGATAN: {label} tidak menemukan kamera yang mengirim frame"
          + (" (target eksplisit gagal; tidak fallback)." if strict else "."))
    return None, None
