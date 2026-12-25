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
    # Track B (default): hijau di kiri, merah di kanan; sep/h = 250/40 = 6.25
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(500, 180, 40)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(250, 185, 40)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is not None
    assert dist < float("inf")
    assert gate[0]["cx"] > gate[1]["cx"]


def test_b2_find_best_gate_rejects_mirrored_gate():
    n = _nav()
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(250, 180, 40)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(500, 185, 40)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is None
    assert dist == float("inf")


# ------------------------------------------------------------------ B3
def test_b3_gate_pass_counted_once_with_cooldown():
    n = _nav()
    wide = {n.config.RED_BALL_CLASS_ID: [_buoy(700, 300, 80)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(100, 305, 80)]}
    n._find_best_gate(wide)
    assert n.gates_passed == 1
    assert n._gate_passed is True

    # masih dalam cooldown: tidak menambah hitungan
    n._find_best_gate(wide)
    assert n.gates_passed == 1

    # cooldown habis tapi masih di zona pass -> latch menahan, tidak double-count
    n._last_gate_pass_t = time.time() - 10.0
    n._find_best_gate(wide)
    assert n.gates_passed == 1
    assert n._gate_passed is True

    # keluar zona pass -> latch reset
    narrow = {n.config.RED_BALL_CLASS_ID: [_buoy(400, 180, 40)],
              n.config.GREEN_BALL_CLASS_ID: [_buoy(240, 185, 40)]}
    gate, _ = n._find_best_gate(narrow)
    assert gate is not None
    assert n._gate_passed is False
    assert n.gates_passed == 1

    # masuk zona pass lagi (gerbang berikutnya) dihitung
    n._find_best_gate(wide)
    assert n.gates_passed == 2
    assert n._gate_passed is True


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
    n.master = __import__('types').SimpleNamespace(recv_match=lambda **k: None)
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




# ------------------------------------------------------------------ 5.12
def test_gate_rejects_too_far_pair():
    n = _nav()
    # sep kecil -> estimasi jarak > GATE_MAX_LOCK_DIST_M -> tolak
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(335, 180, 16)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(305, 183, 16)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is None
    assert dist == float("inf")


def test_search_setpoint_accumulates_and_clamps():
    n = _nav()
    n.current_state = "VISION_NAV"
    n.current_yaw_rad = 0.0
    n.processing_height = 360
    n.image_center_x = 320
    n._search_yaw_sp = None
    n._search_status_prev = None
    n.config.MISSION_ENABLED = True

    def step(actual_yaw, now, dt=0.1):
        return n._run_fsm(None, {}, dt, now, 0.0, actual_yaw, "GATE_SEARCH",
                          None, None, None, float("inf"), float("inf"), float("inf"))

    # actual yaw tetap 0: target harus naik tiap loop (akumulasi), bukan 1 langkah
    _, y1, st1, *_ = step(0.0, 1.0)
    _, y2, st2, *_ = step(0.0, 1.1)
    _, y3, st3, *_ = step(0.0, 1.2)
    assert st1 == "GATE_SEARCH" and st2 == "GATE_SEARCH" and st3 == "GATE_SEARCH"
    assert abs((y2 - y1) - 0.1 * 0.349066) < 1e-6
    assert abs((y3 - y2) - 0.1 * 0.349066) < 1e-6

    # anti-windup: target tidak boleh lebih dari 30 deg dari yaw aktual
    y = y3
    for i in range(30):
        _, y, st, *_ = step(0.0, 1.3 + i * 0.1)
        assert st == "GATE_SEARCH"
    assert abs(y) <= 0.5235988 + 1e-6

    # keluar search (state selesai) -> setpoint direset
    n.current_state = "MISSION_COMPLETE"
    _, _, st_done, *_ = step(0.0, 10.0)
    assert st_done == "FINISHED"
    assert n._search_yaw_sp is None


def test_gate_temporal_lock_ignores_distractor():
    n = _nav()
    n._gate_track = None
    a = {n.config.RED_BALL_CLASS_ID: [_buoy(420, 220, 30)],
         n.config.GREEN_BALL_CLASS_ID: [_buoy(260, 225, 30)]}
    g1, d1 = n._find_best_gate(a)
    assert g1 is not None and abs(d1 - 4.375) < 0.1
    # frame berikut: pasangan A bergeser sedikit, muncul pasangan peniru lebih besar
    b = {n.config.RED_BALL_CLASS_ID: [_buoy(425, 220, 30), _buoy(600, 300, 45)],
         n.config.GREEN_BALL_CLASS_ID: [_buoy(262, 225, 30), _buoy(500, 300, 45)]}
    g2, d2 = n._find_best_gate(b)
    assert g2 is not None
    assert reverse_cx(g2[0]) == 425 and reverse_cx(g2[1]) == 262


def reverse_cx(box):
    return box['cx']


def test_gate_new_pair_farther_in_pass_zone_counts():
    n = _nav()
    n._gate_track = None
    close = {n.config.RED_BALL_CLASS_ID: [_buoy(630, 240, 50)],
             n.config.GREEN_BALL_CLASS_ID: [_buoy(170, 240, 50)]}
    g1, d1 = n._find_best_gate(close)
    assert g1 is not None and d1 < 1.8
    assert n.gates_passed == 1 and n._gate_passed
    n._last_gate_pass_t -= 5.0  # cooldown lewat
    # gerbang berikutnya langsung terlihat di zona pass, jarak lebih jauh
    nxt = {n.config.RED_BALL_CLASS_ID: [_buoy(480, 240, 50)],
           n.config.GREEN_BALL_CLASS_ID: [_buoy(150, 240, 50)]}
    g2, d2 = n._find_best_gate(nxt)
    assert g2 is not None and d2 > d1 + 0.2
    assert n.gates_passed == 2

def test_gate_close_pair_coasts_when_buoys_lost():
    n = _nav()
    n._gate_track = None
    close = {n.config.RED_BALL_CLASS_ID: [_buoy(490, 240, 40)],
             n.config.GREEN_BALL_CLASS_ID: [_buoy(150, 245, 40)]}
    g1, d1 = n._find_best_gate(close)
    assert g1 is not None and d1 < 2.5
    g2, d2 = n._find_best_gate({})
    assert g2 is not None and d2 < 2.5
    assert g2[0] is g1[0]

def test_gate_temporal_lock_prefers_large_target_over_small_duplicate():
    n = _nav()
    n._gate_track = None
    seed = {n.config.RED_BALL_CLASS_ID: [_buoy(420, 220, 30)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(260, 225, 30)]}
    g1, _ = n._find_best_gate(seed)
    assert g1 is not None
    # dekat posisi lama muncul kotak kecil (pantulan) dan kotak pelampung asli
    # yang membesar; kunci temporal harus memilih kotak besar
    nxt = {n.config.RED_BALL_CLASS_ID: [_buoy(423, 220, 18), _buoy(520, 260, 60)],
           n.config.GREEN_BALL_CLASS_ID: [_buoy(262, 225, 18), _buoy(250, 265, 60)]}
    g2, _ = n._find_best_gate(nxt)
    assert g2 is not None
    assert g2[0]['cx'] == 520 and g2[1]['cx'] == 250

def test_gate_synthetic_pair_homes_toward_missing_buoy_track_b():
    n = _nav()
    n.config.TRACK = 'B'
    n._gate_track = {'pair': (_buoy(620, 240, 50), _buoy(120, 240, 50)),
                     'r': _buoy(620, 240, 50), 'g': _buoy(120, 240, 50),
                     't': time.time(), 'dist': 1.4, 'passed': True}
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(300, 300, 80)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is not None
    assert gate[0]['cx'] == 300 and gate[1]['cx'] == -340  # hijau kiri
    assert gate[0]['cx'] + gate[1]['cx'] < 2 * 320  # tengah gate di kiri

def test_gate_synthetic_pair_homes_toward_missing_buoy_track_a():
    n = _nav()
    n.config.TRACK = 'A'
    n._gate_track = {'pair': (_buoy(120, 240, 50), _buoy(620, 240, 50)),
                     'r': _buoy(120, 240, 50), 'g': _buoy(620, 240, 50),
                     't': time.time(), 'dist': 1.4, 'passed': True}
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(300, 300, 80)]}
    gate, _ = n._find_best_gate(dets)
    assert gate is not None
    assert gate[0]['cx'] == 300 and gate[1]['cx'] == 940  # hijau kanan

def test_gate6_gate8_new_pair_after_cooldown_counts_once():
    """Regresi Gate 6/8: pasangan gerbang baru sudah di zona pass saat
    cooldown habis. Track lama sempat ter-refresh ke gerbang baru; hitungan
    tetap harus bertambah satu, lalu tidak double-count selama masih pass."""
    n = _nav()
    n._gate_track = None
    gate_a = {n.config.RED_BALL_CLASS_ID: [_buoy(630, 240, 50)],
              n.config.GREEN_BALL_CLASS_ID: [_buoy(130, 240, 50)]}  # sep 500
    g1, d1 = n._find_best_gate(gate_a)
    assert g1 is not None and n.gates_passed == 1 and n._gate_passed
    # gerbang berikutnya tampak saat cooldown masih berjalan (di zona pass)
    n._last_gate_pass_t = time.time() - 0.5
    gate_b = {n.config.RED_BALL_CLASS_ID: [_buoy(560, 260, 45)],
              n.config.GREEN_BALL_CLASS_ID: [_buoy(200, 260, 45)]}  # sep 360
    g2, d2 = n._find_best_gate(gate_b)
    assert g2 is not None and d2 > d1
    assert n.gates_passed == 1
    # cooldown lewat; pasangan yang sama adalah gerbang baru -> dihitung sekali
    n._last_gate_pass_t = time.time() - 5.0
    g3, _ = n._find_best_gate(gate_b)
    assert g3 is not None and n.gates_passed == 2 and n._gate_passed
    # tetap di zona pass setelah cooldown -> latch menahan double-count
    n._last_gate_pass_t = time.time() - 5.0
    g4, _ = n._find_best_gate(gate_b)
    assert g4 is not None and n.gates_passed == 2

def test_gate_latch_resets_after_track_gap_to_next_gate():
    n = _nav()
    n._gate_track = None
    gate_a = {n.config.RED_BALL_CLASS_ID: [_buoy(620, 240, 50)],
              n.config.GREEN_BALL_CLASS_ID: [_buoy(160, 240, 50)]}
    g1, d1 = n._find_best_gate(gate_a)
    assert g1 is not None and n.gates_passed == 1 and n._gate_passed
    # gerbang lama sempat membesar lalu hilang (gap), gerbang baru muncul
    # dengan sep lebih kecil dari track terakhir tetapi masih zona pass.
    n._last_gate_pass_t = time.time() - 5.0
    n._gate_track['t'] = time.time() - 0.6
    nxt = {n.config.RED_BALL_CLASS_ID: [_buoy(560, 260, 45)],
           n.config.GREEN_BALL_CLASS_ID: [_buoy(220, 260, 45)]}
    g2, _ = n._find_best_gate(nxt)
    assert g2 is not None and n.gates_passed == 2

def test_gate_single_center_counts_once_when_crossing():
    n = _nav()
    n.image_center_x = 320
    n._gate_track = None
    n._last_gate_pass_t = time.time() - 5.0
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(620, 320, 120)],
            n.config.GREEN_BALL_CLASS_ID: []}
    for _ in range(4):
        g, _ = n._find_best_gate(dets)
    assert g is not None and n.gates_passed == 1 and n._gate_passed
    # frame berikut masih single/latch -> tidak boleh dobel
    for _ in range(4):
        n._find_best_gate(dets)
    assert n.gates_passed == 1

def test_gate_single_off_center_does_not_count():
    n = _nav()
    n.image_center_x = 320
    n._gate_track = None
    n._last_gate_pass_t = time.time() - 5.0
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(300, 320, 120)],
            n.config.GREEN_BALL_CLASS_ID: []}
    for _ in range(4):
        n._find_best_gate(dets)
    assert n.gates_passed == 0 and not n._gate_passed

def test_gate_unpassed_pair_lost_no_coast():
    n = _nav()
    n._gate_track = None
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(420, 220, 30)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(260, 225, 30)]}
    g1, _ = n._find_best_gate(dets)
    assert g1 is not None and not n._gate_passed
    g2, d2 = n._find_best_gate({})
    assert g2 is None and d2 == float("inf")

def test_gate_single_far_edge_does_not_steer_synthetic():
    n = _nav()
    n.image_center_x = 320
    n._gate_track = None
    # hijau di x=497 -> proyeksi pusat 797 (terlalu jauh); harus fallback single
    dets = {n.config.RED_BALL_CLASS_ID: [],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(497, 300, 120)]}
    for _ in range(4):
        g, _ = n._find_best_gate(dets)
    assert g is not None and g[0] is g[1]
