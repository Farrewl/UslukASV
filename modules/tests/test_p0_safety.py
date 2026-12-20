"""modules/tests/test_p0_safety.py — pengujian P0 keselamatan & kebenaran."""
import math
import sys
import os
import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules.navigator_backend import VisionOffboardNavigator
from modules import config as cfg


class _FakeMavCapture:
    def __init__(self):
        self.last_attitude_target = None

    def set_attitude_target_send(self, time_boot_ms, target_system, target_component, type_mask, q, body_roll_rate, body_pitch_rate, body_yaw_rate, thrust):
        self.last_attitude_target = {"q": q, "thrust": thrust}

    def heartbeat_send(self, *a, **k): pass
    def manual_control_send(self, *a, **k): pass
    def command_long_send(self, *a, **k): pass


class _FakeMasterCapture:
    def __init__(self):
        self.mav = _FakeMavCapture()
        self.target_system = 1
        self.target_component = 1
        self.armed = True


def test_p0_1_quaternion_order_and_roundtrip():
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = cfg.Config()
    fake_master = _FakeMasterCapture()
    n.master = fake_master
    n._mav_write_lock = __import__("threading").Lock()

    # 1. yaw = 0 -> [1, 0, 0, 0] (w, x, y, z)
    q0 = n._yaw_to_quaternion(0.0)
    assert len(q0) == 4
    assert math.isclose(q0[0], 1.0, abs_tol=1e-6)
    assert math.isclose(q0[1], 0.0, abs_tol=1e-6)
    assert math.isclose(q0[2], 0.0, abs_tol=1e-6)
    assert math.isclose(q0[3], 0.0, abs_tol=1e-6)

    # 2. yaw = pi/2 -> w = cos(pi/4), z = sin(pi/4)
    q_pi2 = n._yaw_to_quaternion(math.pi / 2.0)
    expected_val = math.cos(math.pi / 4.0)
    assert math.isclose(q_pi2[0], expected_val, abs_tol=1e-6)
    assert math.isclose(q_pi2[3], expected_val, abs_tol=1e-6)

    # 3. Norm = 1 for various psi
    for psi in [-2.5, -1.0, 0.0, 0.5, 1.2, 3.1]:
        q = n._yaw_to_quaternion(psi)
        norm = math.sqrt(sum(v*v for v in q))
        assert math.isclose(norm, 1.0, abs_tol=1e-6)

        # Round-trip yaw: atan2(2(wz + xy), 1 - 2(y^2 + z^2)) for rotation around Z
        w, x, y, z = q
        recovered_psi = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        # normalize angle
        diff = math.atan2(math.sin(recovered_psi - psi), math.cos(recovered_psi - psi))
        assert abs(diff) < 1e-5

    # 4. Test _set_attitude_target with fake master capturing q
    n._set_attitude_target(0.5, 1.0)
    captured_q = fake_master.mav.last_attitude_target["q"]
    assert captured_q[0] > 0.0  # w component is first for MAVLink quaternion
