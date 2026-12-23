"""Uji retry OFFBOARD non-blocking tanpa Pixhawk/kamera nyata."""
import os
import sys
import threading
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import mavlink as mav_mod
from modules.navigator_backend import Staleness, VisionOffboardNavigator


class _FakeMav:
    def __init__(self, calls):
        self.calls = calls

    def set_attitude_target_send(self, *_args):
        self.calls.append(("attitude", float(_args[-1])))

    def heartbeat_send(self, *_args):
        self.calls.append(("heartbeat",))

    def command_long_send(self, *_args):
        self.calls.append(("command_long",))


class _FakeMaster:
    def __init__(self, calls):
        self.calls = calls
        self.mav = _FakeMav(calls)
        self.target_system = 1
        self.target_component = 1

    def set_mode(self, mode):
        self.calls.append(("set_mode", mode))

    def arducopter_arm(self):
        self.calls.append(("arm",))

    def close(self):
        self.calls.append(("close",))


class _Core:
    def __init__(self):
        self.link_age_s = 0.0
        self.fault_mask = 0
        self.supervisor = 1
        self.thrust_gate = True


def _make_nav(calls):
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = types.SimpleNamespace(GCS_FORWARD=False)
    n.running = True
    n.master = _FakeMaster(calls)
    n.cap = object()
    n.state = "READY"
    n._cmd_lock = threading.Lock()
    n.cmd_thrust = 0.5
    n.cmd_yaw = 0.0
    n.current_yaw_rad = 0.0
    n._mav_write_lock = threading.Lock()
    n.armed = False
    n.flight_mode = "MANUAL"
    n._last_hb_tx = 0.0
    n.offboard_ready = False
    n._offboard_prestream_since = None
    n._offboard_next_retry = 0.0
    n._offboard_attempts = 0
    n._offboard_pending = False
    n._manual_disarm_latched = False
    n._estop_active = False
    n._cam_ok = True
    n._cap_lock = threading.Lock()
    n._cam_status_lock = threading.Lock()
    n.staleness = Staleness(frame_ttl_s=30.0, cache_ttl_s=30.0)
    n.staleness.mark_frame(True)
    n.last_attitude_msg = None
    n.current_groundspeed = None
    n.current_voltage = None
    n.current_battery_pct = None
    n.gps_fix = n.gps_sats = n.gps_eph = None
    n.current_lat = n.current_lon = None
    n.forwarder = None
    n._start_mav_forwarder = lambda: None
    return n


def _commands(calls):
    return [c for c in calls if c[0] in ("set_mode", "arm")]


def test_offboard_retry_after_late_sitl_starts_with_prestream():
    calls = []
    n = _make_nav(calls)
    core = _Core()

    assert n._offboard_step(0.0, core) is False
    assert _commands(calls) == []
    assert any(c[0] == "attitude" for c in calls)

    assert n._offboard_step(1.1, core) is False
    assert _commands(calls) == []

    # pre-stream >= 1.2 s: percobaan pertama mengirim OFFBOARD lalu arm.
    assert n._offboard_step(1.2, core) is False
    assert len(_commands(calls)) == 2
    assert _commands(calls)[0] == ("set_mode", "OFFBOARD")
    assert _commands(calls)[1] == ("arm",)
    assert n._offboard_attempts == 1

    # masih cooldown: tidak ada perintah baru.
    n._offboard_step(3.0, core)
    assert n._offboard_attempts == 1
    assert len(_commands(calls)) == 2

    # percobaan kedua setelah cooldown, lalu SITL menerima arm/mode.
    n._offboard_step(5.2, core)
    assert n._offboard_attempts == 2
    n.armed = True
    n.flight_mode = "OFFBOARD"
    assert n._offboard_step(5.3, core) is True
    assert n.offboard_ready is True
    assert n.state == "RUNNING"


def test_reconnect_resets_manual_disarm_and_prestream(monkeypatch):
    calls = []
    n = _make_nav(calls)
    core = _Core()
    n.offboard_ready = True
    n.armed = True
    n.flight_mode = "OFFBOARD"
    n.state = "RUNNING"
    n._manual_disarm_latched = True
    n._offboard_prestream_since = 99.0

    n._detach_master()
    assert n.offboard_ready is False
    assert n._offboard_prestream_since is None

    monkeypatch.setattr(mav_mod, "request_streams", lambda master: None)
    n.master = _FakeMaster(calls)
    n._attach_master(n.master, "udp")
    assert n.offboard_ready is False
    assert n._offboard_prestream_since is None
    assert n._manual_disarm_latched is False

    assert n._offboard_step(10.0, core) is False
    assert _commands(calls) == []
    assert n._offboard_step(11.3, core) is False
    assert _commands(calls)[0] == ("set_mode", "OFFBOARD")
    assert _commands(calls)[1] == ("arm",)

    n.armed = True
    n.flight_mode = "OFFBOARD"
    assert n._offboard_step(11.4, core) is True
    assert n.offboard_ready is True


def test_estop_fault_and_critical_safety_block_offboard_commands():
    calls = []
    n = _make_nav(calls)
    core = _Core()

    n._estop_active = True
    assert n._offboard_step(0.0, core) is False
    assert n._offboard_step(10.0, core) is False
    assert _commands(calls) == []

    n._estop_active = False
    n.state = "FAULT"
    assert n._offboard_step(20.0, core) is False
    assert _commands(calls) == []

    n.state = "READY"
    core.fault_mask = 1 << 3  # battery fault = fault kritis
    assert n._offboard_step(30.0, core) is False
    assert _commands(calls) == []

    core.fault_mask = 0
    core.supervisor = 3  # SafetyCore FAULT
    assert n._offboard_step(40.0, core) is False
    assert _commands(calls) == []
