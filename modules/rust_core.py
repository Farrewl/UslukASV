"""rust_core.py — satu-satunya lapisan hitung. Semua matematika ada di rust/.

Python tidak menduplikasi rumus apa pun: nav, fuzzy P-gain, PID, mixer,
dan geometri gate/box semuanya dieksekusi fungsi Rust di dalam
rust/libaterkia_rust.so (lihat rust/src/lib.rs).

Build: ./setup.sh  (atau: cargo build --release --manifest-path rust/Cargo.toml)
"""
import ctypes
import math
import os

_HERE = os.path.dirname(os.path.abspath(__file__))
_CANDIDATES = (
    ("aterkia_rust.dll", "aterkia_core.dll") if os.name == "nt"
    else ("libaterkia_rust.so", "libaterkia_core.so")
)
_SEARCH_DIRS = (os.path.join(os.path.dirname(_HERE), "rust"), _HERE)

_D = ctypes.c_double
_I = ctypes.c_int

lib = None
LIB_PATH = None
_last_err = None
for _name in _CANDIDATES:
    for _dir in _SEARCH_DIRS:
        _path = os.path.join(_dir, _name)
        if not os.path.exists(_path):
            continue
        try:
            lib = ctypes.CDLL(_path)
            LIB_PATH = _path
            break
        except Exception as e:
            _last_err = e
    if lib is not None:
        break

AVAILABLE = lib is not None
_BUILD_HINT = (
    "core Rust belum di-build. Jalankan: ./setup.sh\n"
    "atau: cargo build --release --manifest-path rust/Cargo.toml"
    " && cp rust/target/release/libaterkia_rust.so rust/"
)


def _need():
    if lib is None:
        raise RuntimeError(_BUILD_HINT + (f"\n({_last_err})" if _last_err else ""))


def _sig(name, argtypes, restype):
    _need()
    fn = getattr(lib, name)
    fn.argtypes = argtypes
    fn.restype = restype
    return fn


# ---------------------------------------------------------------- nav math
def normalize_angle(angle_rad):
    return float(_sig("nav_normalize_angle", [_D], _D)(float(angle_rad)))


def distance_bearing(lat1, lon1, lat2, lon2):
    bearing = ctypes.c_double(0.0)
    fn = _sig("nav_distance_bearing",
              [_D, _D, _D, _D, ctypes.POINTER(ctypes.c_double)], _D)
    dist = fn(float(lat1), float(lon1), float(lat2), float(lon2), ctypes.pointer(bearing))
    return float(dist), float(bearing.value)


def destination(lat, lon, distance_m, bearing_rad):
    lat_out = ctypes.c_double(0.0)
    lon_out = ctypes.c_double(0.0)
    fn = _sig("nav_destination",
              [_D, _D, _D, _D, ctypes.POINTER(ctypes.c_double),
               ctypes.POINTER(ctypes.c_double)], None)
    fn(float(lat), float(lon), float(distance_m), float(bearing_rad),
       ctypes.pointer(lat_out), ctypes.pointer(lon_out))
    return float(lat_out.value), float(lon_out.value)


def cross_track_distance(lat_p, lon_p, lat1, lon1, lat2, lon2):
    fn = _sig("nav_cross_track_distance", [_D] * 6, _D)
    return float(fn(float(lat_p), float(lon_p), float(lat1), float(lon1),
                    float(lat2), float(lon2)))


# ------------------------------------------------------------- fuzzy gain
def gate_p_gain(distance_m, error_px):
    return float(_sig("fuzzy_gate_p_gain", [_D, _D], _D)(float(distance_m), float(error_px)))


def docking_p_gain(distance_m, error_px):
    return float(_sig("fuzzy_docking_p_gain", [_D, _D], _D)(float(distance_m), float(error_px)))


# ------------------------------------------------------- gate/box geometry
def estimate_distance(pixel_width, object_width_m, focal_length_px):
    fn = _sig("gv_estimate_distance", [_D, _D, _D], _D)
    return float(fn(float(pixel_width), float(object_width_m), float(focal_length_px)))


def yaw_correction(target_x_px, image_center_x, distance_m, focal_length_px):
    fn = _sig("gv_yaw_correction", [_D, _D, _D, _D], _D)
    return float(fn(float(target_x_px), float(image_center_x),
                    float(distance_m), float(focal_length_px)))


# -------------------------------------------------------------- mixer/pid
def clamp(value, lo, hi):
    return float(_sig("mixer_clamp", [_D, _D, _D], _D)(float(value), float(lo), float(hi)))


def diff_drive(surge, yaw):
    left = ctypes.c_int(1500)
    right = ctypes.c_int(1500)
    fn = _sig("mixer_diff_drive", [_D, _D, ctypes.POINTER(ctypes.c_int),
                                   ctypes.POINTER(ctypes.c_int)], None)
    fn(float(surge), float(yaw), ctypes.pointer(left), ctypes.pointer(right))
    return left.value, right.value


class _PidC(ctypes.Structure):
    _fields_ = [
        ("kp", _D), ("ki", _D), ("kd", _D),
        ("deadband", _D), ("output_limit", _D), ("integral_limit", _D),
        ("integral", _D), ("last_error", _D),
    ]


class PID:
    """PID dari Rust (cf_pid_update). Struktur tetap di memori C."""

    def __init__(self, kp=1.0, ki=0.0, kd=0.0, deadband=0.0,
                 output_limit=1.0, integral_limit=0.5):
        self._pid = _PidC(kp, ki, kd, deadband, output_limit, integral_limit, 0.0, 0.0)
        self._update = _sig("cf_pid_update", [ctypes.POINTER(_PidC), _D, _D], _D)
        self._reset = _sig("cf_pid_reset", [ctypes.POINTER(_PidC)], None)

    @property
    def kp(self):
        return self._pid.kp

    @kp.setter
    def kp(self, value):
        self._pid.kp = float(value)

    def reset(self):
        self._reset(ctypes.pointer(self._pid))

    def update(self, error, dt):
        if dt <= 0.0 or dt != dt:
            dt = 0.01
        return float(self._update(ctypes.pointer(self._pid), float(error), float(dt)))
