"""rust_core.py — satu-satunya lapisan hitung. Semua matematika ada di modules/rust/.

Python tidak menduplikasi rumus apa pun: nav, fuzzy P-gain, PID, EKF, mixer,
dan geometri gate/box semuanya dieksekusi fungsi Rust di dalam
modules/rust/libaterkia_rust.so (Linux) atau modules/rust/aterkia_rust.dll
(Windows). Lihat modules/rust/src/lib.rs.

Build Linux  : ./modules/scripts/setup.sh
Build Windows: modules\\scripts\\setup.bat
"""
import ctypes
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
# Nama pustaka per platform, dicari di modules/rust/ lalu target/release/.
if sys.platform == "win32":
    _CANDIDATES = ("aterkia_rust.dll",)
else:
    _CANDIDATES = ("libaterkia_rust.so",)
_SEARCH_DIRS = (
    os.path.join(_HERE, "rust"),
    os.path.join(_HERE, "rust", "target", "release"),
    _HERE,
)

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
if sys.platform == "win32":
    _BUILD_HINT = (
        "core Rust belum di-build. Jalankan modules\\scripts\\setup.bat\n"
        "atau manual: set \"RUSTFLAGS=-C target-cpu=native\" && "
        "cargo build --release --manifest-path modules\\rust\\Cargo.toml && "
        "copy /y modules\\rust\\target\\release\\aterkia_rust.dll modules\\rust\\"
    )
else:
    _BUILD_HINT = (
        "core Rust belum di-build. Jalankan ./modules/scripts/setup.sh\n"
        "atau manual: RUSTFLAGS=\"-C target-cpu=native\" cargo build --release "
        "--manifest-path modules/rust/Cargo.toml && "
        "cp modules/rust/target/release/libaterkia_rust.so modules/rust/"
    )

def _need():
    if lib is None:
        raise RuntimeError(_BUILD_HINT + (f"\n({_last_err})" if _last_err else ""))

_FN_CACHE = {}
def _sig(name, argtypes, restype):
    _need()
    fn = _FN_CACHE.get(name)
    if fn is None:
        fn = getattr(lib, name)
        fn.argtypes = argtypes
        fn.restype = restype
        _FN_CACHE[name] = fn
    return fn


class NonFiniteInput(ValueError):
    """Input non-finite (NaN/inf) ke jalur kontrol. Fail cepat, bukan fail-silent."""


def _finite(name, *values):
    for v in values:
        f = float(v)
        if not (f == f and f not in (float('inf'), float('-inf'))):
            raise NonFiniteInput(f"{name}: input non-finite: {v!r}")

# ---------------------------------------------------------------- nav math
def normalize_angle(angle_rad):
    _finite('normalize_angle', angle_rad)
    return float(_sig("nav_normalize_angle", [_D], _D)(float(angle_rad)))

def distance_bearing(lat1, lon1, lat2, lon2):
    _finite('distance_bearing', lat1, lon1, lat2, lon2)
    bearing = ctypes.c_double(0.0)
    fn = _sig("nav_distance_bearing",
              [_D, _D, _D, _D, ctypes.POINTER(ctypes.c_double)], _D)
    dist = fn(float(lat1), float(lon1), float(lat2), float(lon2), ctypes.pointer(bearing))
    return float(dist), float(bearing.value)

def destination(lat, lon, distance_m, bearing_rad):
    _finite('destination', lat, lon, distance_m, bearing_rad)
    lat_out = ctypes.c_double(0.0)
    lon_out = ctypes.c_double(0.0)
    fn = _sig("nav_destination",
              [_D, _D, _D, _D, ctypes.POINTER(ctypes.c_double),
               ctypes.POINTER(ctypes.c_double)], None)
    fn(float(lat), float(lon), float(distance_m), float(bearing_rad),
       ctypes.pointer(lat_out), ctypes.pointer(lon_out))
    return float(lat_out.value), float(lon_out.value)

def cross_track_distance(lat_p, lon_p, lat1, lon1, lat2, lon2):
    _finite('cross_track_distance', lat_p, lon_p, lat1, lon1, lat2, lon2)
    fn = _sig("nav_cross_track_distance", [_D] * 6, _D)
    return float(fn(float(lat_p), float(lon_p), float(lat1), float(lon1),
                    float(lat2), float(lon2)))

# ------------------------------------------------------------- fuzzy gain
def gate_p_gain(distance_m, error_px):
    _finite('gate_p_gain', distance_m, error_px)
    return float(_sig("fuzzy_gate_p_gain", [_D, _D], _D)(float(distance_m), float(error_px)))

def docking_p_gain(distance_m, error_px):
    _finite('docking_p_gain', distance_m, error_px)
    return float(_sig("fuzzy_docking_p_gain", [_D, _D], _D)(float(distance_m), float(error_px)))

# ------------------------------------------------------- gate/box geometry
def estimate_distance(pixel_width, object_width_m, focal_length_px):
    # output inf (pix_w<=5 / focal<=0) adalah kondisi domain, bukan input non-finite
    _finite('estimate_distance', pixel_width, object_width_m, focal_length_px)
    fn = _sig("gv_estimate_distance", [_D, _D, _D], _D)
    return float(fn(float(pixel_width), float(object_width_m), float(focal_length_px)))

def yaw_correction(target_x_px, image_center_x, distance_m, focal_length_px):
    _finite('yaw_correction', target_x_px, image_center_x, distance_m, focal_length_px)
    fn = _sig("gv_yaw_correction", [_D, _D, _D, _D], _D)
    return float(fn(float(target_x_px), float(image_center_x),
                    float(distance_m), float(focal_length_px)))

# -------------------------------------------------------------- mixer/pid
def clamp(value, lo, hi):
    _finite('clamp', value, lo, hi)
    return float(_sig("mixer_clamp", [_D, _D, _D], _D)(float(value), float(lo), float(hi)))

def diff_drive(surge, yaw):
    _finite('diff_drive', surge, yaw)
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
        _finite('PID.update', error, dt)
        if dt <= 0.0:
            dt = 0.01
        return float(self._update(ctypes.pointer(self._pid), float(error), float(dt)))

# ---------------------------------------------------------- EKF (heading)
class _EkfC(ctypes.Structure):
    _fields_ = [
        ("q_heading", _D), ("q_bias", _D), ("r_meas", _D),
        ("heading", _D), ("bias", _D),
        ("p00", _D), ("p01", _D), ("p11", _D),
    ]

class EKF:
    """EKF heading 2-state (heading + gyro bias) dari Rust.

    Menolak input NaN (gyro/measured) dan melakukan auto-reset jika input
    terus-menerus non-finite (MAX_CONSECUTIVE_REJECTS).
    """
    MAX_CONSECUTIVE_REJECTS = 10

    def __init__(self, process_noise=1e-3, meas_noise=0.05, init_heading=0.0):
        self._e = _EkfC()
        self._init = _sig("cf_ekf_init", [ctypes.POINTER(_EkfC), _D, _D, _D], None)
        self._predict = _sig("cf_ekf_predict", [ctypes.POINTER(_EkfC), _D, _D], _D)
        self._update = _sig("cf_ekf_update", [ctypes.POINTER(_EkfC), _D], _D)
        self._heading = _sig("cf_ekf_heading", [ctypes.POINTER(_EkfC)], _D)
        self._args = (float(process_noise), float(meas_noise), float(init_heading))
        self._rejects = 0
        self._init(ctypes.pointer(self._e), *self._args)

    def _reset(self):
        self._init(ctypes.pointer(self._e), *self._args)
        self._rejects = 0

    def predict(self, gyro_rate, dt):
        try:
            _finite('EKF.predict', gyro_rate, dt)
        except NonFiniteInput:
            self._rejects += 1
            if self._rejects >= self.MAX_CONSECUTIVE_REJECTS:
                self._reset()
            return self.heading()
        self._rejects = 0
        return float(self._predict(ctypes.pointer(self._e), float(gyro_rate), float(dt)))

    def update(self, measured_heading):
        try:
            _finite('EKF.update', measured_heading)
        except NonFiniteInput:
            self._rejects += 1
            if self._rejects >= self.MAX_CONSECUTIVE_REJECTS:
                self._reset()
            return self.heading()
        self._rejects = 0
        return float(self._update(ctypes.pointer(self._e), float(measured_heading)))

    def heading(self):
        return float(self._heading(ctypes.pointer(self._e)))

def pair_gate_advanced(red_list, green_list, max_vert_tol=110.0):
    """Pasangkan buoy merah & hijau menggunakan algoritma Rust (adaptive vertical tolerance)."""
    _finite('pair_gate_advanced', max_vert_tol)
    if not red_list or not green_list:
        return None, 0.0
    r_arr = (_D * (len(red_list) * 5))()
    for i, r in enumerate(red_list):
        b = r.get('box', (0,0,0,0))
        w, h = b[2] - b[0], b[3] - b[1]
        vals = [float(r['cx']), float(r['cy']), float(w), float(h), float(r.get('area', w*h))]
        _finite('red_buoy', *vals)
        r_arr[i*5:i*5+5] = vals

    g_arr = (_D * (len(green_list) * 5))()
    for j, g in enumerate(green_list):
        b = g.get('box', (0,0,0,0))
        w, h = b[2] - b[0], b[3] - b[1]
        vals = [float(g['cx']), float(g['cy']), float(w), float(h), float(g.get('area', w*h))]
        _finite('green_buoy', *vals)
        g_arr[j*5:j*5+5] = vals

    out_r = ctypes.c_int(-1)
    out_g = ctypes.c_int(-1)
    out_w = ctypes.c_double(0.0)

    fn = _sig("gv_pair_gate_advanced",
              [ctypes.POINTER(_D), _I, ctypes.POINTER(_D), _I, _D,
               ctypes.POINTER(_I), ctypes.POINTER(_I), ctypes.POINTER(_D)], _I)
    res = fn(r_arr, len(red_list), g_arr, len(green_list), float(max_vert_tol),
             ctypes.pointer(out_r), ctypes.pointer(out_g), ctypes.pointer(out_w))
    if res == 1 and out_r.value >= 0 and out_g.value >= 0:
        return (red_list[out_r.value], green_list[out_g.value]), float(out_w.value)
    return None, 0.0
