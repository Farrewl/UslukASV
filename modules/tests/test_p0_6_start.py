"""modules/tests/test_p0_6_start.py — state machine start/fault, tanpa auto-arm."""
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import pytest

from modules import config as cfg
from modules.navigator_backend import VisionOffboardNavigator, Geofence, Staleness


@pytest.fixture(autouse=True)
def _no_real_serial(monkeypatch):
    """Tes tidak boleh membuka serial Pixhawk asli (auto-reconnect bisa nyangkut hardware)."""
    from modules import navigator_backend as nb
    monkeypatch.setattr(nb.mav_mod, "connect", lambda *a, **k: (None, "mock: tidak ada serial"))


class _FakeMav:
    def heartbeat_send(self, *a, **k): pass
    def set_attitude_target_send(self, *a, **k): pass
    def manual_control_send(self, *a, **k): pass
    def command_long_send(self, *a, **k): pass


class _FakeMaster:
    def __init__(self):
        self.mav = _FakeMav()
        self.target_system = 1
        self.target_component = 1
        self.armed = False


def _nav(master=None):
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = cfg.Config()
    n.vision_ok = True
    n.running = False
    n.master = master
    n.state = "DISARMED"
    n.start_requested = threading.Event()
    n._cmd_thread = None
    n.redis_client = None
    n._cmd_lock = threading.Lock()
    n._mav_write_lock = threading.Lock()
    n.cmd_thrust = 0.3
    n.cmd_yaw = 0.0
    n.cmd_status = "GATE_TRACK"
    n.failsafe_active = False
    n.last_hb_rx = time.monotonic()
    n._last_hb_tx = 0.0
    n.current_state = "VISION_NAV"
    n.state_started_at = time.monotonic()
    n.current_yaw_rad = 0.0
    n.last_attitude_msg = None
    n.current_voltage = None
    n.current_battery_pct = None
    n.current_groundspeed = None
    n.current_lat = n.current_lon = None
    n.gps_fix = n.gps_sats = n.gps_eph = None
    n.mav_link = '-'
    n.armed = False
    n.flight_mode = None
    n.current_nuc_signal_ms = 0
    n._batt_low_since = 0.0
    n._batt_failsafe = False
    n._geofence_active = False
    n.geofence = Geofence([])
    n._geofence_origin = None
    n._geofence_logged_status = None
    n.staleness = Staleness(frame_ttl_s=5.0, cache_ttl_s=5.0)
    n._temporal = {}
    n._det_hold = 0
    n.frame_counter = 0
    n.last_detections = {}
    n._single_candidate = None
    n._single_count = 0
    n._single_buoy = False
    n._gate_passed = False
    n.yaw_pid = None
    n.ekf = None
    n.ui_info = {}
    n._last_telem_t = 0.0
    n._last_stream_t = 0.0
    n._fps = 0.0
    n.processing_width, n.processing_height = 640, 360
    n.image_center_x = 320.0
    n.roi_top_y_cutoff = 0
    n.cap = None
    n.cap2 = None
    n._cap2_retry = time.time()
    n.flip_camera = False
    n.gate_model = n.box_model = n.red_dock_model = n.blue_box_model = None
    n._main_read_fail = 0
    n._cleanup_done = False
    n.forwarder = None
    n.control_thread = None
    n.last_mav_retry = 0.0
    n._reconnecting = False
    return n


def _run_short(n, seconds=0.5):
    t = threading.Thread(target=n.run, daemon=True)
    t.start()
    time.sleep(seconds)
    n.running = False
    t.join(3)
    return n


def test_no_start_no_arm(monkeypatch):
    monkeypatch.delenv('ASV_AUTOSTART', raising=False)
    monkeypatch.setenv('ASV_ALLOW_NO_GEOFENCE', '1')
    n = _nav(master=_FakeMaster())
    calls = []
    monkeypatch.setattr(n, '_prepare_for_offboard', lambda: calls.append(1) or True)
    _run_short(n)
    assert calls == [], "arm tidak boleh terjadi tanpa command start"
    assert n.state == "FAULT"


def test_autostart_arms(monkeypatch):
    monkeypatch.setenv('ASV_AUTOSTART', '1')
    monkeypatch.setenv('ASV_ALLOW_NO_GEOFENCE', '1')
    n = _nav(master=_FakeMaster())
    calls = []
    monkeypatch.setattr(n, '_prepare_for_offboard', lambda: calls.append(1) or True)
    _run_short(n, seconds=0.6)
    assert calls == [1], "ASV_AUTOSTART=1 harus memanggil arm"
    assert n.state in ("RUNNING", "FAULT")


def test_fault_on_heartbeat_loss_no_auto_rearm(monkeypatch):
    monkeypatch.setenv('ASV_ALLOW_NO_GEOFENCE', '1')
    n = _nav(master=_FakeMaster())
    n.last_hb_rx = time.monotonic() - 5.0
    t = threading.Thread(target=n._control_loop, daemon=True)
    n.running = True
    t.start()
    t.join(1.5)
    assert n.state == "FAULT"
    assert n.running is False
    assert n.armed is False
    with n._cmd_lock:
        assert n.cmd_thrust == 0.0


def test_service_file_no_home_expansion():
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    with open(os.path.join(root, 'modules', 'deploy', 'asv.service')) as f:
        content = f.read()
    assert '%h' not in content
    assert 'Restart=on-failure' in content
    assert 'Restart=always' not in content


if __name__ == "__main__":
    import traceback
    tests = [v for k, v in sorted(globals().items())
             if k.startswith("test_") and callable(v)]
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
