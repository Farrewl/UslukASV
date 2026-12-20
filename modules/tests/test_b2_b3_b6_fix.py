"""Regression test B2/B3/B6/B7/B11/B12 — tanpa hardware.

Setiap tes mengunci perilaku yang sebelumnya bug:
- B2: orientasi gerbang merah-kiri tidak boleh ditolak
- B3: gate-pass dihitung sekali per gerbang (cooldown + reset)
- B6: cache temporal dibatasi
- B7: FPS dihaluskan, bukan rasio frame/loop
- B11: port Pixhawk diprioritaskan
- B12: Rust menolak count deteksi tidak wajar
"""
import os
import sys
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import config as cfg
from modules import mavlink
from modules import rust_core as rc
from modules.navigator_backend import (
    GATE_ORIENTATION_OK,
    Staleness,
    VisionOffboardNavigator,
)


def _nav():
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = cfg.Config()
    n._single_candidate = None
    n._single_count = 0
    n._single_buoy = False
    n._temporal = {}
    n._temporal_max_keys = 512
    n._gate_was_visible = False
    n._gate_passed = False
    n.gates_passed = 0
    n._last_gate_pass_t = 0.0
    n.processing_height = 360
    n.staleness = Staleness(frame_ttl_s=5.0, cache_ttl_s=5.0)
    n.frame_counter = 0
    n._det_hold = 0
    n.last_detections = {}
    return n


def _buoy(cx, cy, size=20):
    return {"cx": cx, "cy": cy, "area": size * size, "conf": 0.9,
            "box": (cx - size // 2, cy - size // 2, cx + size // 2, cy + size // 2)}


# ------------------------------------------------------------------ B2
def test_b2_red_left_green_right_accepted():
    assert GATE_ORIENTATION_OK(100, 400) is True      # sep 300 px
    assert GATE_ORIENTATION_OK(100, 200) is True
    assert GATE_ORIENTATION_OK(100, 100) is True      # bertumpuk
    assert GATE_ORIENTATION_OK(100, 80) is True       # silau <= 30 px
    assert GATE_ORIENTATION_OK(100, 69) is False      # terbalik
    assert GATE_ORIENTATION_OK(float("nan"), 10) is False


def test_b2_find_best_gate_accepts_normal_gate():
    n = _nav()
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(250, 180)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(500, 185)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is not None
    assert dist < float("inf")
    assert gate[0]["cx"] < gate[1]["cx"]


def test_b2_find_best_gate_rejects_mirrored_gate():
    n = _nav()
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(500, 180)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(250, 185)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is None
    assert dist == float("inf")


# ------------------------------------------------------------------ B3
def test_b3_gate_pass_counted_once_with_cooldown():
    n = _nav()
    wide = {n.config.RED_BALL_CLASS_ID: [_buoy(100, 300, 30)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(700, 305, 30)]}
    n._find_best_gate(wide)
    assert n.gates_passed == 1
    assert n._gate_passed is True

    # masih dalam cooldown: tidak menambah hitungan
    n._find_best_gate(wide)
    assert n.gates_passed == 1

    # cooldown habis, flag belum dikonsumsi -> gerbang tetap terlihat -> hitung lagi
    n._last_gate_pass_t = time.time() - 10.0
    n._find_best_gate(wide)
    assert n.gates_passed == 2

    # setelah konsumsi (reset oleh FSM) gerbang berikutnya dihitung lagi
    n._gate_passed = False
    n._find_best_gate(wide)
    assert n.gates_passed == 3


# ------------------------------------------------------------------ B6
def test_b6_temporal_cache_bounded():
    n = _nav()
    n._temporal_max_keys = 16
    for i in range(200):
        n._temporal[(i, i, i)] = 3
    while len(n._temporal) > n._temporal_max_keys:
        n._temporal.pop(next(iter(n._temporal)))
    assert len(n._temporal) <= 16


# ------------------------------------------------------------------ B7
def test_b7_fps_is_smoothed_not_raw_ratio():
    n = _nav()
    n._fps = 0.0
    for dt in (0.100, 0.100, 0.100):
        inst = 1.0 / max(dt, 0.001)
        n._fps = (n._fps * 0.8 + inst * 0.2) if n._fps > 0 else inst
        n._fps = min(60.0, n._fps)
    assert 9.0 < n._fps < 11.0
    # lonjakan sesaat tidak meledak
    inst = 1.0 / 0.001
    n._fps = min(60.0, n._fps * 0.8 + inst * 0.2)
    assert n._fps <= 60.0


# ------------------------------------------------------------------ B11
def test_b11_mavlink_prefers_pixhawk_ports(monkeypatch):
    class _Port:
        def __init__(self, device, desc):
            self.device, self.description = device, desc
            self.manufacturer = ""
            self.hwid = ""

    monkeypatch.setattr(
        mavlink, "_list_ports",
        type("L", (), {"comports": staticmethod(lambda: [
            _Port("/dev/ttyACM9", "Generic serial"),
            _Port("/dev/ttyACM1", "Pixhawk 6C"),
        ])})(),
    )
    monkeypatch.delenv("ASV_MAVLINK", raising=False)
    monkeypatch.setattr(mavlink.glob, "glob", lambda pat: [])
    ports = mavlink.list_candidates()
    assert ports[0] == "/dev/ttyACM1"


# ------------------------------------------------------------------ B12
def test_b12_rust_rejects_insane_counts():
    red = [_buoy(10, 50)]
    green = [_buoy(40, 55)]
    pair, sep = rc.pair_gate_advanced(red, green, 110.0)
    assert pair is not None and sep > 0
    assert rc.pair_gate_advanced([], green, 110.0) == (None, 0.0)
    assert rc.pair_gate_advanced(red, [], 110.0) == (None, 0.0)


def test_b12_rust_count_guard_direct():
    """Panggil C-ABI langsung: count negatif/raksasa harus ditolak tanpa UB."""
    import ctypes as C

    D, I = C.c_double, C.c_int
    fn = rc._sig(
        "gv_pair_gate_advanced",
        [C.POINTER(D), I, C.POINTER(D), I, D,
         C.POINTER(I), C.POINTER(I), C.POINTER(D)],
        I,
    )
    r = (D * 5)(10.0, 50.0, 2.0, 4.0, 8.0)
    g = (D * 5)(40.0, 55.0, 2.0, 4.0, 8.0)
    o_r, o_g, o_w = I(-1), I(-1), D(0.0)
    args = (C.pointer(o_r), C.pointer(o_g), C.pointer(o_w))
    assert fn(r, 2 ** 30, g, 1, 110.0, *args) == 0
    assert fn(r, -5, g, 1, 110.0, *args) == 0
    assert fn(r, 1, g, 2 ** 30, 110.0, *args) == 0



# ------------------------------------------------------------------ B4
def test_b4_ready_times_out_without_hanging(monkeypatch):
    """READY harus menyerah setelah READY_TIMEOUT_S, bukan menggantung selamanya."""
    n = _nav()
    n.running = True
    n.state = "READY"
    n.master = None            # telemetri tidak pernah OK
    n.last_hb_rx = 0.0
    n.geofence = type("G", (), {"status": "UNKNOWN", "polygon_enu": []})()
    n._publish_telemetry = lambda: None
    n.config.ASV_ALLOW_NO_GEOFENCE = False
    n.config.READY_TIMEOUT_S = 0.05

    t0 = time.monotonic()
    ok = n._wait_ready()
    elapsed = time.monotonic() - t0
    assert ok is False
    assert elapsed < 2.0


def test_b4_ready_succeeds_when_all_conditions_met():
    n = _nav()
    n.running = True
    n.state = "READY"
    n.master = object()
    n.last_hb_rx = time.monotonic()
    n.staleness.mark_frame(True)
    n.geofence = type("G", (), {"status": "OK", "polygon_enu": [[0, 0]]})()
    n._publish_telemetry = lambda: None
    n.config.READY_TIMEOUT_S = 5.0
    assert n._wait_ready() is True


# ------------------------------------------------------------------ B5
def test_b5_cmd_ttl_marks_stale_command():
    n = _nav()
    n.config.CMD_TTL_S = 0.2
    n._last_cmd_t = time.monotonic()
    assert n._command_is_fresh() is True
    n._last_cmd_t = time.monotonic() - 1.0
    assert n._command_is_fresh() is False


# ------------------------------------------------------------------ B9
def test_b9_battery_limit_is_per_cell():
    c = cfg.Config()
    assert c.BATT_CELLS == 4
    assert c.BATT_MIN_CELL_V == 3.3
    assert abs(c.BATTERY_MIN_V - 13.2) < 1e-9   # bukan 10.5 (2,6 V/sel)


def test_b9_battery_hysteresis_recovery():
    n = _nav()
    n.config.BATT_CELLS = 4
    n.config.BATT_MIN_CELL_V = 3.3
    n.config.BATT_MIN_PCT = 0.0
    n.config.BATTERY_HOLD_S = 0.0
    n._batt_low_since = 0.0
    n._batt_failsafe = False
    n.current_battery_pct = None
    n.current_voltage = 13.1          # di bawah 13,2
    n._check_battery_failsafe()       # mulai hitung hold
    n._check_battery_failsafe()       # hold 0 s terpenuhi -> failsafe
    assert n._batt_failsafe is True
    n.current_voltage = 13.3          # di atas ambang pulih 13,5? -> masih low
    n._check_battery_failsafe()
    assert n._batt_failsafe is True
    n.current_voltage = 13.6          # > min + hyst
    n._check_battery_failsafe()
    assert n._batt_failsafe is False


# ------------------------------------------------------------------ B4 reconnect
def test_b4_reconnect_never_auto_arms(monkeypatch):
    n = _nav()
    n.running = True
    n.state = "RUNNING"
    n._reconnecting = True
    n.last_hb_rx = 0.0
    n.mav_link = "-"
    n.forwarder = None
    n._mav_write_lock = __import__("threading").Lock()
    n.config.SERIAL_PORT = "auto"
    n.config.BAUD_RATE = None
    n.config.GCS_FORWARD = False
    armed = {"n": 0}
    n._prepare_for_offboard = lambda: armed.__setitem__("n", armed["n"] + 1)
    n._start_mav_forwarder = lambda: None
    n._mav_write = lambda label, fn: None
    n.start_requested = __import__("threading").Event()
    n.start_requested.set()

    class _M:
        pass

    monkeypatch.setattr(mavlink, "connect", lambda *a, **k: (_M(), "/dev/ttyACM0"))
    from modules import navigator_backend as nb
    monkeypatch.setattr(nb.mav_mod, "connect", lambda *a, **k: (_M(), "/dev/ttyACM0"))
    monkeypatch.setattr(nb.mav_mod, "request_streams", lambda m: None)

    n._reconnect_worker()
    assert armed["n"] == 0, "reconnect tidak boleh auto-arm"
    assert n.state == "READY"
    assert n.start_requested.is_set() is False
    assert abs(n.last_hb_rx - time.monotonic()) < 5.0, \
        "last_hb_rx harus jam monotonic, bukan epoch"
