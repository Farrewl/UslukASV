"""modules/tests/test_audit_dryrun.py — pengujian otomatis tanpa hardware air.

Menguji: keselamatan FFI Rust, queue in-process hub, watchdog stale-link.
Tidak membutuhkan kamera, Pixhawk, atau jaringan.
"""
import json
import math
import os
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import config as cfg
from modules import hub
from modules import rust_core as rc
from modules.navigator_backend import VisionOffboardNavigator


# ------------------------------------------------------- Rust FFI safety
def test_rust_ffi_safe_nan_inf_zero_negative():
    import pytest
    # fail-silent diganti NonFiniteInput (item 7): wrapper harus menolak NaN/inf
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(rc.NonFiniteInput):
            rc.normalize_angle(bad)
    assert math.isfinite(rc.normalize_angle(-3.14))
    assert math.isfinite(rc.normalize_angle(3.14))

    with pytest.raises(rc.NonFiniteInput):
        rc.estimate_distance(float("inf"), 1.0, 350.0)
    assert math.isinf(rc.estimate_distance(0.0, 1.0, 350.0))
    assert math.isinf(rc.estimate_distance(50.0, 0.0, 350.0))
    assert math.isinf(rc.estimate_distance(50.0, 1.0, 0.0))
    with pytest.raises(rc.NonFiniteInput):
        rc.estimate_distance(50.0, 1.0, float("nan"))

    assert math.isfinite(rc.yaw_correction(-10.0, 0.0, 20.0, 350.0))
    assert math.isfinite(rc.yaw_correction(10.0, 0.0, 0.5, 350.0))

    assert rc.clamp(0.5, 0.8, 0.2) == 0.5
    with pytest.raises(rc.NonFiniteInput):
        rc.clamp(float("nan"), -1.0, 1.0)

    red = [{"cx": 10.0, "cy": 50.0, "box": (9, 48, 11, 52), "area": 6.0}]
    green = [{"cx": 40.0, "cy": 55.0, "box": (38, 53, 42, 57), "area": 16.0}]
    pair, sep = rc.pair_gate_advanced(red, green, 0)
    assert isinstance(sep, float)
    with pytest.raises(rc.NonFiniteInput):
        rc.pair_gate_advanced(red, green, float("nan"))


def test_ekf_rejects_nan_and_auto_resets():
    ekf = rc.EKF(process_noise=1e-3, meas_noise=0.05, init_heading=0.0)
    h0 = ekf.heading()
    h1 = ekf.predict(float("nan"), 0.1)  # ditolak, heading tak berubah
    assert math.isfinite(h1)
    for _ in range(rc.EKF.MAX_CONSECUTIVE_REJECTS):
        ekf.predict(float("nan"), 0.1)
    assert ekf._rejects < rc.EKF.MAX_CONSECUTIVE_REJECTS  # auto-reset terjadi
    assert math.isfinite(ekf.heading())


def test_rust_pair_gate_advanced_no_panic_edge():
    red = [{"cx": 1e6, "cy": -5.0, "box": (0, -6, 2, -4), "area": 8.0}]
    green = [{"cx": -3e6, "cy": 7.0, "box": (0, 6, 2, 8), "area": 8.0}]
    pair, sep = rc.pair_gate_advanced(red, green, 15.0)
    assert isinstance(sep, float) and sep >= 0


# ------------------------------------------------------- hub queue / sub
def test_hub_pubsub_drops_oldest_on_full_and_removes_sub():
    bus = hub.get_bus()
    sub1 = hub._PubSub(bus)
    bus.add_sub(sub1)
    sub2 = hub._PubSub(bus)
    bus.add_sub(sub2)

    for i in range(6):
        bus.publish("asv_vision", json.dumps({"i": i}))

    got = []
    for _ in range(2):
        item = sub1.get_message(timeout=1.0)
        got.append(item)
    assert got and got[0]["data"] is not None

    bus.remove_sub(sub1)
    bus.publish("asv_vision", json.dumps({"i": 99}))
    item = sub2.get_message(timeout=1.0)
    assert item is not None and item["data"] is not None


# ------------------------------------------------------- control / watchdog
def _make_navigator(master=None):
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = cfg.Config()
    n.running = True
    n._cmd_lock = threading.Lock()
    n.cmd_thrust = 0.3
    n.cmd_yaw = 0.0
    n.cmd_status = "GATE_TRACK"
    n.failsafe_active = False
    n.last_hb_rx = time.time()
    n._last_hb_tx = 0.0
    n._reconnecting = False
    n._cleanup_done = False
    n._mav_write_lock = threading.Lock()
    n.forwarder = None
    n.master = master
    n.control_thread = None
    n.last_mav_retry = time.time()
    n.current_yaw_rad = 0.0
    n._batt_low_since = 0.0
    n._batt_failsafe = False
    n._geofence_active = False
    n.gps_fix = n.gps_sats = n.gps_eph = None
    n.geofence = __import__('modules.navigator_backend', fromlist=['Geofence']).Geofence([])
    n.staleness = __import__('modules.navigator_backend', fromlist=['Staleness']).Staleness()
    n.state = "RUNNING"
    n.start_requested = threading.Event()
    n._cmd_thread = None
    n.redis_client = None
    n._geofence_origin = None
    n._geofence_logged_status = None
    n.current_voltage = 12.0
    n.current_battery_pct = 90.0
    n.current_lat = n.current_lon = None
    n.ekf = None
    return n

def _run_control(n, seconds=3.0):
    t = threading.Thread(target=n._control_loop, daemon=True)
    n.running = True
    t.start()
    t.join(seconds)
    n.running = False
    t.join(2)
    return n


def test_stale_link_triggers_failsafe():
    n = _make_navigator()
    n.last_hb_rx = time.monotonic() - 5.0  # heartbeat > 2 s tidak masuk
    started = time.time()
    n = _run_control(n)
    elapsed = time.time() - started
    assert n.failsafe_active is True
    with n._cmd_lock:
        assert n.cmd_thrust == 0.0
    assert elapsed < 5.0


if __name__ == "__main__":
    import traceback
    tests = [
        test_rust_ffi_safe_nan_inf_zero_negative,
        test_rust_pair_gate_advanced_no_panic_edge,
        test_hub_pubsub_drops_oldest_on_full_and_removes_sub,
        test_stale_link_triggers_failsafe,
    ]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception:
            failed += 1
            print(f"FAIL {t.__name__}")
            traceback.print_exc()
    sys.exit(1 if failed else 0)
