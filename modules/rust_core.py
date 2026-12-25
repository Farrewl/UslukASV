"""rust_core.py — satu-satunya lapisan hitung. Semua matematika ada di modules/rust/.

Python tidak menduplikasi rumus apa pun: nav, fuzzy P-gain, PID, EKF, mixer,
dan geometri gate/box semuanya dieksekusi fungsi Rust di dalam
modules/rust/libaterkia_rust.so (Linux) atau aterkia_rust.dll (Windows).
Lihat modules/rust/src/lib.rs.

Build Linux  : ./setup.sh
Build Windows: setup.bat
"""
import ctypes
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
if sys.platform == "win32":
    _CANDIDATES = ("aterkia_rust.dll",)
else:
    _CANDIDATES = ("libaterkia_rust.so",)
_SEARCH_DIRS = (os.path.join(_HERE, "rust"),)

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
        "core Rust belum di-build. Jalankan setup.bat\n"
        "atau manual: set \"RUSTFLAGS=-C target-cpu=native\" && "
        "cargo build --release --manifest-path modules\\rust\\Cargo.toml && "
        "copy /y modules\\rust\\target\\release\\aterkia_rust.dll modules\\rust\\"
    )
else:
    _BUILD_HINT = (
        "core Rust belum di-build. Jalankan ./setup.sh\n"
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

# ------------------------------------------------- SafetyCore / MissionCore
class _SafetyC(ctypes.Structure):
    _fields_ = [
        ("link_age_s", _D), ("frame_age_s", _D), ("cmd_age_s", _D),
        ("link_timeout_s", _D), ("frame_timeout_s", _D), ("cmd_ttl_s", _D),
        ("battery_cells", _I), ("battery_min_cell_v", _D), ("battery_min_pct", _D),
        ("battery_hyst_v", _D), ("battery_hold_s", _D), ("battery_low_since", _D),
        ("battery_fault", _I), ("gps_fix", _I), ("gps_sats", _I),
        ("gps_eph", _D), ("gps_ok", _I), ("poly_count", _I),
        ("poly", ((_D * 2) * 32)),
        ("geofence_inside", _I), ("geofence_outside", _I), ("geofence_status", _I),
        ("outside_since", _D), ("last_in_dist", _D), ("origin_lat", _D),
        ("origin_lon", _D), ("have_origin", _I),
        ("fault_mask", ctypes.c_uint32), ("thrust_gate", _I),
        ("supervisor", _I), ("running", _I),
    ]

class _StalenessC(ctypes.Structure):
    _fields_ = [("last_frame_t", _D), ("frame_ttl_s", _D), ("fault", _I)]

class _GeofenceC(ctypes.Structure):
    _fields_ = [
        ("poly_count", _I), ("poly", ((_D * 2) * 32)),
        ("gps_ok", _I), ("gps_fix_type", _I), ("gps_sats", _I),
        ("gps_eph_m", _D), ("inside", _I), ("outside", _I),
        ("status", _I), ("last_in_dist", _D),
    ]

class GeofenceCore:
    """Geofence ENU Rust: gating GPS + point-in-polygon + hysteresis."""
    def __init__(self, poly):
        self._c = _GeofenceC()
        pts = list(poly or [])
        flat = (_D * (max(1, len(pts)) * 2))()
        for i, p in enumerate(pts):
            flat[i * 2], flat[i * 2 + 1] = float(p[0]), float(p[1])
        self._init = _sig("geofence_init", [ctypes.POINTER(_GeofenceC), ctypes.POINTER(_D), _I], None)
        self._set_gps = _sig("geofence_set_gps", [ctypes.POINTER(_GeofenceC), _I, _I, _D], None)
        self._eval = _sig("geofence_eval", [ctypes.POINTER(_GeofenceC), _D, _D], _I)
        self._init(ctypes.pointer(self._c), flat, len(pts))

    def set_gps(self, fix_type, sats, eph_m=None):
        self._set_gps(ctypes.pointer(self._c), int(fix_type or 0), int(sats or 0),
                      float('nan') if eph_m is None else float(eph_m))

    def evaluate(self, x, y):
        st = int(self._eval(ctypes.pointer(self._c), float(x), float(y)))
        return ("UNKNOWN", "OK", "GEOFENCE")[max(0, min(2, st))]

    @property
    def gps_ok(self): return bool(self._c.gps_ok)
    @property
    def inside(self): return bool(self._c.inside)
    @property
    def outside(self): return bool(self._c.outside)
    @property
    def status(self): return ("UNKNOWN", "OK", "GEOFENCE")[max(0, min(2, int(self._c.status)))]

class _TrackerC(ctypes.Structure):
    _fields_ = [
        ("count", _I), ("next_id", _I), ("frame", ctypes.c_int64),
        ("ids", _I * 32), ("cx", _D * 32), ("cy", _D * 32),
        ("w", _D * 32), ("h", _D * 32), ("conf", _D * 32),
        ("cls", _I * 32), ("age", _I * 32), ("missed", _I * 32),
    ]

class _MissionCfgC(ctypes.Structure):
    _fields_ = [
        ("mission_enabled", _I),
        ("thrust_value", _D), ("search_thrust", _D), ("align_thrust", _D),
        ("retreat_thrust", _D), ("retreat_duration_s", _D),
        ("gate_width_m", _D), ("fuzzy_ref_gate_width_m", _D),
        ("focal_px", _D), ("processing_height", _D),
        ("gate_vertical_tol_px", _D), ("gate_pass_px", _D),
        ("gate_pass_cooldown_s", _D), ("min_buoy_area_px", _D),
        ("box_width_m", _D), ("box_approach_distance_m", _D),
        ("blue_box_width_m", _D), ("blue_approach_distance_m", _D),
        ("blue_lateral_offset_m", _D), ("blue_align_thrust", _D),
        ("blue_search_thrust", _D), ("red_box_width_m", _D),
        ("red_dock_distance_m", _D), ("dock_align_thrust", _D),
        ("dock_hold_duration_s", _D), ("search_yaw_rate_rad_s", _D),
        ("gate_green_left", _I), ("vision_p_gain", _D),
        ("gate_min_area_ratio", _D), ("gate_max_sep_h_ratio", _D),
        ("recover_buoy_enabled", _I), ("recover_box_enabled", _I),
        ("recover_thrust", _D), ("recover_duration_s", _D),
        ("recover_debounce_frames", _I), ("recover_cooldown_s", _D),
        ("recover_max_count", _I), ("mission_gate_min_passed", _I),
    ]

class _MissionC(ctypes.Structure):
    _fields_ = [
        ("state", _I), ("status", _I), ("photo", _I),
        ("gate_passed", _I), ("gates_passed", _I),
        ("last_gate_pass_t", _D),
        ("single_cx", _D), ("single_cy", _D), ("single_area", _D),
        ("single_count", _I), ("task_timer", _D), ("state_started", _D),
        ("yaw_pid", _PidC),
        ("recover_count", _I), ("recover_frames", _I),
        ("recover_start_t", _D), ("recover_cooldown_until", _D),
        ("recover_return_state", _I),
        ("last_near_dist", _D), ("last_box_dist", _D), ("last_red_dist", _D),
        ("mission_start_request", _I),
    ]

class _AlosCfgC(ctypes.Structure):
    _fields_ = [
        ("enabled", _I), ("mode", _I), ("track_sign", _I),
        ("delta_min", _D), ("delta_max", _D), ("mu_error", _D),
        ("gamma_beta", _D), ("ki_integral", _D), ("beta_limit_rad", _D),
        ("corridor_m", _D), ("wp_accept_r_m", _D), ("corner_lost_s", _D),
        ("heading_cone_deg", _D), ("pivot_thrust", _D), ("cruise_thrust", _D),
        ("slow_angle_deg", _D), ("gps_stale_s", _D), ("fallback_timeout_s", _D),
    ]

class _AlosC(ctypes.Structure):
    _fields_ = [
        ("active", _I), ("mode", _I), ("fallback", _I),
        ("s", _D), ("d", _D), ("target_s", _D), ("target_d", _D),
        ("beta", _D), ("integral", _D), ("last_t", _D),
        ("fallback_since", _D), ("target_lost_since", _D),
        ("yaw_cmd", _D), ("thrust_cmd", _D),
    ]

class SafetyCore:
    """SafetyCore Rust: link/frame/cmd age, baterai, geofence, fault, gate."""
    def __init__(self, cells=4, min_cell_v=3.3, min_pct=20.0, hyst_v=0.3,
                 hold_s=3.0, link_timeout_s=2.0, frame_timeout_s=0.5, cmd_ttl_s=0.4):
        self._c = _SafetyC()
        self._init = _sig("safety_init", [ctypes.POINTER(_SafetyC), _I, _D, _D, _D, _D, _D, _D, _D], None)
        self._update = _sig("safety_update", [ctypes.POINTER(_SafetyC)] + [_D] * 4 + [_D, _D, _D, _D, _I, _I, _D], ctypes.c_uint32)
        self._set_poly = _sig("safety_set_polygon", [ctypes.POINTER(_SafetyC), ctypes.POINTER(_D), _I], _I)
        self._set_origin = _sig("safety_set_origin", [ctypes.POINTER(_SafetyC), _D, _D], None)
        self._set_running = _sig("safety_set_running", [ctypes.POINTER(_SafetyC), _I], None)
        self._set_fault = _sig("safety_set_fault", [ctypes.POINTER(_SafetyC), ctypes.c_uint32], None)
        self._init(ctypes.pointer(self._c), int(cells), float(min_cell_v), float(min_pct),
                   float(hyst_v), float(hold_s), float(link_timeout_s),
                   float(frame_timeout_s), float(cmd_ttl_s))
        self._update_fn = self._update

    @classmethod
    def from_config(cls, config):
        c = cls(
            cells=getattr(config, 'BATT_CELLS', 4),
            min_cell_v=getattr(config, 'BATT_MIN_CELL_V', 3.3),
            min_pct=getattr(config, 'BATTERY_MIN_PCT', 20.0),
            hyst_v=getattr(config, 'BATT_HYST_V', 0.3),
            hold_s=getattr(config, 'BATTERY_HOLD_S', 3.0),
            link_timeout_s=2.0,
            frame_timeout_s=float(getattr(config, 'CAM_STALE_S', 0.5)),
            cmd_ttl_s=float(getattr(config, 'CMD_TTL_S', 0.4)),
        )
        poly = getattr(config, 'GEOFENCE_POLYGON_ENU', []) or []
        if poly:
            flat = (_D * (len(poly) * 2))()
            for i, p in enumerate(poly):
                flat[i * 2], flat[i * 2 + 1] = float(p[0]), float(p[1])
            c._set_poly(ctypes.pointer(c._c), flat, len(poly))
        return c

    def set_polygon(self, poly):
        if not poly:
            c = _D()
            self._set_poly(ctypes.pointer(self._c), ctypes.pointer(c), 0)
            return
        flat = (_D * (len(poly) * 2))()
        for i, p in enumerate(poly):
            flat[i * 2], flat[i * 2 + 1] = float(p[0]), float(p[1])
        self._set_poly(ctypes.pointer(self._c), flat, len(poly))

    def set_origin(self, lat, lon):
        self._set_origin(ctypes.pointer(self._c), float(lat), float(lon))

    def set_running(self, running):
        self._set_running(ctypes.pointer(self._c), 1 if running else 0)

    def set_rust_fault(self, active=True):
        self._set_fault(ctypes.pointer(self._c), 32 if active else 0)

    def update(self, now, last_link, last_frame, last_cmd, voltage=None,
               pct=None, lat=None, lon=None, fix_type=0, sats=0, eph=-1.0):
        def _f(v):
            return float(v) if v is not None else float('nan')
        return int(self._update(ctypes.pointer(self._c), float(now), float(last_link),
                                float(last_frame), float(last_cmd),
                                _f(voltage), _f(pct), _f(lat), _f(lon),
                                int(fix_type or 0), int(sats or 0), _f(eph)))

    @property
    def fault_mask(self): return int(self._c.fault_mask)
    @property
    def thrust_gate(self): return bool(self._c.thrust_gate)
    @property
    def supervisor(self): return int(self._c.supervisor)
    @property
    def link_age_s(self): return float(self._c.link_age_s)
    @property
    def frame_age_s(self): return float(self._c.frame_age_s)
    @property
    def cmd_age_s(self): return float(self._c.cmd_age_s)
    @property
    def status(self):
        return ("DISARMED", "READY", "RUNNING", "FAULT")[max(0, min(3, int(self._c.supervisor)))]
    @property
    def geofence_status(self):
        return ("UNKNOWN", "OK", "GEOFENCE")[max(0, min(2, int(self._c.geofence_status)))]
    @property
    def battery_fault(self): return bool(self._c.battery_fault)
    @property
    def gps_ok(self): return bool(self._c.gps_ok)
    @property
    def geofence_inside(self): return bool(self._c.geofence_inside)
    @property
    def geofence_outside(self): return bool(self._c.geofence_outside)

class StalenessCore:
    def __init__(self, frame_ttl_s=0.5, now=0.0):
        self._c = _StalenessC()
        self._init = _sig("staleness_init", [ctypes.POINTER(_StalenessC), _D, _D], None)
        self._mark = _sig("staleness_mark", [ctypes.POINTER(_StalenessC), _D, _I], _I)
        self._fresh = _sig("staleness_fresh", [ctypes.POINTER(_StalenessC), _D], _I)
        self._init(ctypes.pointer(self._c), float(now), float(frame_ttl_s))

    def mark(self, now, valid):
        return bool(self._mark(ctypes.pointer(self._c), float(now), 1 if valid else 0))

    def is_fresh(self, now):
        return bool(self._fresh(ctypes.pointer(self._c), float(now)))

    @property
    def fault(self): return bool(self._c.fault)
    @property
    def last_frame_t(self): return float(self._c.last_frame_t)

class MissionCore:
    def __init__(self):
        self._c = _MissionC()
        self._cfg = _MissionCfgC()
        self._init = _sig("mission_init", [ctypes.POINTER(_MissionC)], None)
        self._init(ctypes.pointer(self._c))

    def configure(self, config):
        c = self._cfg
        c.mission_enabled = 1 if getattr(config, 'MISSION_ENABLED', False) else 0
        c.thrust_value = float(getattr(config, 'THRUST_VALUE', 0.8))
        c.search_thrust = float(getattr(config, 'SEARCH_THRUST', 0.5))
        c.align_thrust = float(getattr(config, 'ALIGN_THRUST', 0.3))
        c.retreat_thrust = float(getattr(config, 'RETREAT_THRUST', -0.7))
        c.retreat_duration_s = float(getattr(config, 'RETREAT_DURATION_S', 0.5))
        c.gate_width_m = float(getattr(config, 'GATE_WIDTH_METERS', 2.0))
        c.fuzzy_ref_gate_width_m = float(getattr(config, 'FUZZY_REF_GATE_WIDTH_M', 1.0))
        c.focal_px = float(getattr(config, 'FOCAL_LENGTH_PX', 350.0))
        c.processing_height = float(getattr(config, 'PROCESSING_HEIGHT', 360.0))
        c.gate_vertical_tol_px = float(getattr(config, 'GATE_VERTICAL_TOL_PX', 110.0))
        c.gate_pass_px = float(getattr(config, 'GATE_PASS_PIXEL_W', 500.0))
        c.gate_pass_cooldown_s = float(getattr(config, 'GATE_PASS_COOLDOWN_S', 3.0))
        c.min_buoy_area_px = float(getattr(config, 'MIN_BUOY_AREA_PX', 40.0))
        c.box_width_m = float(getattr(config, 'BOX_WIDTH_METERS', 0.4))
        c.box_approach_distance_m = float(getattr(config, 'BOX_APPROACH_DISTANCE_M', 2.0))
        c.blue_box_width_m = float(getattr(config, 'BLUE_BOX_WIDTH_METERS', 0.6))
        c.blue_approach_distance_m = float(getattr(config, 'BLUE_BOX_APPROACH_DISTANCE_M', 1.5))
        c.blue_lateral_offset_m = float(getattr(config, 'BLUE_BOX_LATERAL_OFFSET_M', -1.0))
        c.blue_align_thrust = float(getattr(config, 'BLUE_BOX_ALIGN_THRUST', 0.3))
        c.blue_search_thrust = float(getattr(config, 'BLUE_BOX_SEARCH_THRUST', 0.2))
        c.red_box_width_m = float(getattr(config, 'RED_BOX_WIDTH_METERS', 0.6))
        c.red_dock_distance_m = float(getattr(config, 'RED_BOX_DOCK_DISTANCE_M', 1.0))
        c.dock_align_thrust = float(getattr(config, 'DOCK_ALIGN_THRUST', 0.4))
        c.dock_hold_duration_s = float(getattr(config, 'DOCK_HOLD_DURATION_S', 5.0))
        c.search_yaw_rate_rad_s = float(getattr(config, 'SEARCH_YAW_RATE_RAD_S', 0.349066))
        track = str(getattr(config, 'TRACK', 'B')).strip().upper()
        c.gate_green_left = 1 if track == 'B' else 0
        c.vision_p_gain = float(getattr(config, 'VISION_P_GAIN', 1.2))
        c.gate_min_area_ratio = float(getattr(config, 'GATE_MIN_AREA_RATIO', 0.35))
        c.gate_max_sep_h_ratio = float(getattr(config, 'GATE_MAX_SEP_H_RATIO', 10.0))
        c.recover_buoy_enabled = 1 if getattr(config, 'RECOVER_BUOY_ENABLED', False) else 0
        c.recover_box_enabled = 1 if getattr(config, 'RECOVER_BOX_ENABLED', True) else 0
        c.recover_thrust = float(getattr(config, 'RECOVER_THRUST', -0.30))
        c.recover_duration_s = float(getattr(config, 'RECOVER_DURATION_S', 0.7))
        c.recover_debounce_frames = int(getattr(config, 'RECOVER_DEBOUNCE_FRAMES', 3))
        c.recover_cooldown_s = float(getattr(config, 'RECOVER_COOLDOWN_S', 2.0))
        c.recover_max_count = int(getattr(config, 'RECOVER_MAX_COUNT', 2))
        c.mission_gate_min_passed = int(getattr(config, 'MISSION_GATE_MIN_PASSED', 8))
        return self

    @property
    def cfg_ptr(self): return ctypes.pointer(self._cfg)

    def set_state(self, state, now=0.0):
        fn = _sig("mission_set_state", [ctypes.POINTER(_MissionC), _I, _D], None)
        fn(ctypes.pointer(self._c), int(state), float(now))

    def gate_select(self, reds, greens, now):
        def arr(lst):
            a = (_D * (max(1, len(lst)) * 5))()
            for i, b in enumerate(lst):
                box = b.get('box', (0, 0, 0, 0))
                w, h = box[2] - box[0], box[3] - box[1]
                vals = [float(b['cx']), float(b['cy']), float(w), float(h),
                        float(b.get('area', w * h))]
                for k, v in enumerate(vals):
                    a[i * 5 + k] = v
            return a
        ra = arr(reds); ga = arr(greens)
        out_r = ctypes.c_int(-1); out_g = ctypes.c_int(-1)
        out_s = ctypes.c_int(0); out_d = ctypes.c_double(float('inf'))
        fn = _sig("mission_select_gate", [ctypes.POINTER(_MissionC), ctypes.POINTER(_MissionCfgC),
            ctypes.POINTER(_D), _I, ctypes.POINTER(_D), _I, _D,
            ctypes.POINTER(_I), ctypes.POINTER(_I), ctypes.POINTER(_I), ctypes.POINTER(_D)], _I)
        ok = fn(ctypes.pointer(self._c), ctypes.pointer(self._cfg),
                ra, len(reds), ga, len(greens), float(now),
                ctypes.pointer(out_r), ctypes.pointer(out_g),
                ctypes.pointer(out_s), ctypes.pointer(out_d))
        return bool(ok), int(out_r.value), int(out_g.value), bool(out_s.value), float(out_d.value)

    def step(self, gate_dist, gate_err, gate_single, box_dist, box_offset,
             red_dist, now, dt, current_yaw):
        out_t = ctypes.c_double(0.0); out_y = ctypes.c_double(0.0)
        out_s = ctypes.c_int(0)
        fn = _sig("mission_step", [ctypes.POINTER(_MissionC), ctypes.POINTER(_MissionCfgC),
            _D, _D, _I, _D, _D, _D, _D, _D, _D,
            ctypes.POINTER(_D), ctypes.POINTER(_D), ctypes.POINTER(_I)], _I)
        st = fn(ctypes.pointer(self._c), ctypes.pointer(self._cfg),
                float(gate_dist), float(gate_err), 1 if gate_single else 0,
                float(box_dist), float(box_offset), float(red_dist),
                float(now), float(dt), float(current_yaw),
                ctypes.pointer(out_t), ctypes.pointer(out_y), ctypes.pointer(out_s))
        return int(st), float(out_t.value), float(out_y.value), int(out_s.value), int(self._c.photo)

    def sync_gate_state(self, gate_passed, last_t, gates_passed):
        self._c.gate_passed = 1 if gate_passed else 0
        self._c.last_gate_pass_t = float(last_t)
        self._c.gates_passed = int(gates_passed)

    def request_box(self, request=True):
        fn = _sig("mission_request_box", [ctypes.POINTER(_MissionC), _I], None)
        val = int(request) if isinstance(request, int) and not isinstance(request, bool) else (1 if request else 0)
        fn(ctypes.pointer(self._c), val)

    @property
    def recover_count(self): return int(self._c.recover_count)

    @property
    def gate_passed(self): return bool(self._c.gate_passed)
    @property
    def gates_passed(self): return int(self._c.gates_passed)
    @property
    def last_gate_pass_t(self): return float(self._c.last_gate_pass_t)
    @property
    def single_count(self): return int(self._c.single_count)
    @property
    def photo(self): return int(self._c.photo)

class ALOSCore:
    """ALOS/ILOS ringan 2a; binding tipis ke cf_alos_* Rust."""
    def __init__(self, config=None, track_sign=1):
        self._c = _AlosC()
        self._cfg = _AlosCfgC()
        self._init = _sig("alos_init", [ctypes.POINTER(_AlosC), _D, _D, _D], None)
        self._reset = _sig("alos_reset", [ctypes.POINTER(_AlosC), _D, _D, _D], None)
        self._step = _sig("alos_step", [ctypes.POINTER(_AlosC), ctypes.POINTER(_AlosCfgC),
            _D, _D, _D, _D, _D, _D, _D, _I, _D, _D, _D,
            ctypes.POINTER(_D), ctypes.POINTER(_D), ctypes.POINTER(_I)], _I)
        self._cone = _sig("alos_heading_cone_ok", [_D, _D, _D], _I)
        self.configure(config, track_sign)
        self.reset(0.0, 0.0, 0.0)

    def configure(self, config, track_sign=None, cfg_dict=None):
        d = dict(getattr(config, 'CORNER_2A', {}) or {}) if config is not None else {}
        if cfg_dict:
            d.update(cfg_dict)
        sign = track_sign
        if sign is None:
            sign = int(d.get('track_sign', 1))
        c = self._cfg
        c.enabled = 1 if bool(d.get('enabled', True)) else 0
        mode = str(d.get('mode', 'alos')).strip().lower()
        c.mode = 1 if mode in ('alos', 'ilos', '1', 'true') else 0
        c.track_sign = 1 if int(sign) >= 0 else -1
        c.delta_min = float(d.get('delta_min', 1.2))
        c.delta_max = float(d.get('delta_max', 3.0))
        c.mu_error = float(d.get('mu_error', 0.8))
        c.gamma_beta = float(d.get('gamma_beta', 0.02))
        c.ki_integral = float(d.get('ki_integral', 0.05))
        c.beta_limit_rad = float(d.get('beta_limit_rad', 0.35))
        c.corridor_m = float(d.get('corridor_m', 3.0))
        c.wp_accept_r_m = float(d.get('wp_accept_r_m', 1.2))
        c.corner_lost_s = float(d.get('corner_lost_s', 0.35))
        c.heading_cone_deg = float(d.get('heading_cone_deg', 45.0))
        c.pivot_thrust = float(d.get('pivot_thrust', 0.15))
        c.cruise_thrust = float(d.get('cruise_thrust', 0.70))
        c.slow_angle_deg = float(d.get('slow_angle_deg', 60.0))
        c.gps_stale_s = float(d.get('gps_stale_s', 1.0))
        c.fallback_timeout_s = float(d.get('fallback_timeout_s', 4.5))
        return self

    def reset(self, s0=0.0, d0=0.0, now=0.0):
        self._reset(ctypes.pointer(self._c), float(s0), float(d0), float(now))

    def step(self, s, d, current_yaw, target_s, target_d, psi_leg, dt,
             pos_valid, gps_age_s, target_lost_s, now):
        thr = ctypes.c_double(0.0); yaw = ctypes.c_double(0.0); mode = ctypes.c_int(0)
        r = int(self._step(ctypes.pointer(self._c), ctypes.pointer(self._cfg),
                           float(s), float(d), float(current_yaw),
                           float(target_s), float(target_d), float(psi_leg),
                           float(dt), 1 if pos_valid else 0, float(gps_age_s),
                           float(target_lost_s), float(now),
                           ctypes.pointer(thr), ctypes.pointer(yaw), ctypes.pointer(mode)))
        return {"code": r, "thrust": float(thr.value), "yaw": float(yaw.value),
                "mode": int(mode.value)}

    def heading_cone_ok(self, current_yaw, target_yaw, cone_deg=None):
        if cone_deg is None:
            cone_deg = self._cfg.heading_cone_deg
        return bool(self._cone(float(current_yaw), float(target_yaw), float(cone_deg)))

    @property
    def cfg(self): return self._cfg
    @property
    def state(self): return self._c
    @property
    def beta(self): return float(self._c.beta)
    @property
    def integral(self): return float(self._c.integral)

class Tracker:
    def __init__(self, confirm_frames=2, max_missed=8):
        self._c = _TrackerC()
        self._init = _sig("tracker_init", [ctypes.POINTER(_TrackerC)], None)
        self._update = _sig("tracker_update", [ctypes.POINTER(_TrackerC), ctypes.POINTER(_D), _I, _I, _I, ctypes.POINTER(_D), _I], _I)
        self._init(ctypes.pointer(self._c))
        self.confirm_frames = int(confirm_frames)
        self.max_missed = int(max_missed)

    def update(self, boxes):
        """boxes: list (cx, cy, w, h, conf, cls); return confirmed tracks."""
        flat = (_D * (max(1, len(boxes)) * 6))()
        for i, b in enumerate(boxes):
            for k in range(6):
                flat[i * 6 + k] = float(b[k])
        out = (_D * (32 * 7))()
        n = self._update(ctypes.pointer(self._c), flat, len(boxes),
                         self.confirm_frames, self.max_missed, out, 32)
        result = []
        for i in range(int(n)):
            o = i * 7
            result.append({
                'cx': out[o], 'cy': out[o + 1], 'w': out[o + 2], 'h': out[o + 3],
                'conf': out[o + 4], 'cls': int(out[o + 5]), 'id': int(out[o + 6]),
            })
        return result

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

# ------------------------------------------------- ikat semua simbol sekali
# Tujuan: kesalahan nama/signature ABI ketahuan saat import, bukan saat misi.
_IMPORT_BINDINGS = [
    ("nav_normalize_angle", [_D], _D),
    ("nav_distance_bearing", [_D, _D, _D, _D, ctypes.POINTER(_D)], _D),
    ("nav_destination", [_D, _D, _D, _D, ctypes.POINTER(_D), ctypes.POINTER(_D)], None),
    ("nav_cross_track_distance", [_D, _D, _D, _D, _D, _D], _D),
    ("cf_pid_reset", [ctypes.POINTER(_PidC)], None),
    ("cf_pid_update", [ctypes.POINTER(_PidC), _D, _D], _D),
    ("cf_ekf_init", [ctypes.POINTER(_EkfC), _D, _D, _D], None),
    ("cf_ekf_predict", [ctypes.POINTER(_EkfC), _D, _D], _D),
    ("cf_ekf_update", [ctypes.POINTER(_EkfC), _D], _D),
    ("cf_ekf_heading", [ctypes.POINTER(_EkfC)], _D),
    ("gv_estimate_distance", [_D, _D, _D], _D),
    ("gv_yaw_correction", [_D, _D, _D, _D], _D),
    ("gv_pair_gate_advanced", [ctypes.POINTER(_D), _I, ctypes.POINTER(_D), _I, _D,
                               ctypes.POINTER(_I), ctypes.POINTER(_I), ctypes.POINTER(_D)], _I),
    ("fuzzy_gate_p_gain", [_D, _D], _D),
    ("fuzzy_docking_p_gain", [_D, _D], _D),
    ("mixer_clamp", [_D, _D, _D], _D),
    ("mixer_diff_drive", [_D, _D, ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int)], None),
    ("safety_init", [ctypes.POINTER(_SafetyC), _I, _D, _D, _D, _D, _D, _D, _D], None),
    ("safety_set_polygon", [ctypes.POINTER(_SafetyC), ctypes.POINTER(_D), _I], _I),
    ("safety_set_origin", [ctypes.POINTER(_SafetyC), _D, _D], None),
    ("safety_clear_origin", [ctypes.POINTER(_SafetyC)], None),
    ("safety_set_running", [ctypes.POINTER(_SafetyC), _I], None),
    ("safety_set_fault", [ctypes.POINTER(_SafetyC), ctypes.c_uint32], None),
    ("safety_update", [ctypes.POINTER(_SafetyC), _D, _D, _D, _D, _D, _D, _D, _D,
                       _I, _I, _D], ctypes.c_uint32),
    ("safety_fault_mask", [ctypes.POINTER(_SafetyC)], ctypes.c_uint32),
    ("safety_thrust_gate", [ctypes.POINTER(_SafetyC)], _I),
    ("safety_supervisor", [ctypes.POINTER(_SafetyC)], _I),
    ("staleness_init", [ctypes.POINTER(_StalenessC), _D, _D], None),
    ("staleness_mark", [ctypes.POINTER(_StalenessC), _D, _I], _I),
    ("staleness_fresh", [ctypes.POINTER(_StalenessC), _D], _I),
    ("geofence_init", [ctypes.POINTER(_GeofenceC), ctypes.POINTER(_D), _I], None),
    ("geofence_set_gps", [ctypes.POINTER(_GeofenceC), _I, _I, _D], None),
    ("geofence_eval", [ctypes.POINTER(_GeofenceC), _D, _D], _I),
    ("nav_abi_version", [], ctypes.c_uint32),
    ("safety_struct_size", [], ctypes.c_size_t),
    ("staleness_struct_size", [], ctypes.c_size_t),
    ("geofence_struct_size", [], ctypes.c_size_t),
    ("tracker_struct_size", [], ctypes.c_size_t),
    ("mission_cfg_size", [], ctypes.c_size_t),
    ("mission_struct_size", [], ctypes.c_size_t),
    ("alos_cfg_size", [], ctypes.c_size_t),
    ("alos_struct_size", [], ctypes.c_size_t),
    ("alos_init", [ctypes.POINTER(_AlosC), _D, _D, _D], None),
    ("alos_reset", [ctypes.POINTER(_AlosC), _D, _D, _D], None),
    ("alos_step", [ctypes.POINTER(_AlosC), ctypes.POINTER(_AlosCfgC),
                   _D, _D, _D, _D, _D, _D, _D, _I, _D, _D, _D,
                   ctypes.POINTER(_D), ctypes.POINTER(_D), ctypes.POINTER(_I)], _I),
    ("alos_heading_cone_ok", [_D, _D, _D], _I),
    ("mission_request_box", [ctypes.POINTER(_MissionC), _I], None),
    ("tracker_init", [ctypes.POINTER(_TrackerC)], None),
    ("tracker_update", [ctypes.POINTER(_TrackerC), ctypes.POINTER(_D), _I, _I, _I,
                        ctypes.POINTER(_D), _I], _I),
    ("mission_init", [ctypes.POINTER(_MissionC)], None),
    ("mission_set_state", [ctypes.POINTER(_MissionC), _I, _D], None),
    ("mission_request_box", [ctypes.POINTER(_MissionC), _I], None),
    ("mission_select_gate", [ctypes.POINTER(_MissionC), ctypes.POINTER(_MissionCfgC),
                             ctypes.POINTER(_D), _I, ctypes.POINTER(_D), _I, _D,
                             ctypes.POINTER(_I), ctypes.POINTER(_I), ctypes.POINTER(_I),
                             ctypes.POINTER(_D)], _I),
    ("mission_step", [ctypes.POINTER(_MissionC), ctypes.POINTER(_MissionCfgC),
                      _D, _D, _I, _D, _D, _D, _D, _D, _D,
                      ctypes.POINTER(_D), ctypes.POINTER(_D), ctypes.POINTER(_I)], _I),
]

def _bind_all():
    if not AVAILABLE or lib is None:
        return
    for name, argtypes, restype in _IMPORT_BINDINGS:
        if hasattr(lib, name):
            _sig(name, argtypes, restype)

def _check_abi_layout():
    if not AVAILABLE or lib is None:
        return
    expected = {
        "safety_struct_size": _SafetyC,
        "staleness_struct_size": _StalenessC,
        "geofence_struct_size": _GeofenceC,
        "tracker_struct_size": _TrackerC,
        "mission_cfg_size": _MissionCfgC,
        "mission_struct_size": _MissionC,
        "alos_cfg_size": _AlosCfgC,
        "alos_struct_size": _AlosC,
    }
    for name, cls in expected.items():
        if not hasattr(lib, name):
            continue
        if int(getattr(lib, name)()) != ctypes.sizeof(cls):
            raise RuntimeError(f"layout C-ABI {name} tidak cocok dengan ctypes")

_bind_all()
_check_abi_layout()
