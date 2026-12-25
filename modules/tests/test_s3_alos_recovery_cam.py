"""Regression Sesi 3 — ALOS 2a, waypoint, MRECOVER_REVERSE, CAM2/capture."""
import os
import sys
import time
import types
import glob
import math

import pytest
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import config as cfg
from modules import rust_core as rc
from modules.waypoint_guide import WaypointGuide, POST_GATE10_WPS
from modules.navigator_backend import Staleness, VisionOffboardNavigator


def _alos_cfg(**kw):
    d = dict(enabled=True, mode='alos', delta_min=1.2, delta_max=3.0,
             mu_error=0.8, gamma_beta=0.02, ki_integral=0.05, beta_limit_rad=0.35,
             corridor_m=3.0, wp_accept_r_m=1.2, corner_lost_s=0.35,
             heading_cone_deg=45.0, pivot_thrust=0.15, cruise_thrust=0.70,
             slow_angle_deg=60.0, gps_stale_s=1.0, fallback_timeout_s=4.5,
             track_sign=1)
    d.update(kw)
    return types.SimpleNamespace(CORNER_2A=d, TRACK='A' if d['track_sign'] < 0 else 'B')


def _mission_cfg(**kw):
    c = cfg.Config()
    c.MISSION_ENABLED = True
    c.RECOVER_BOX_ENABLED = True
    c.RECOVER_BUOY_ENABLED = False
    c.RECOVER_DEBOUNCE_FRAMES = 3
    c.RECOVER_MAX_COUNT = 2
    c.RECOVER_DURATION_S = 0.7
    c.RECOVER_THRUST = -0.30
    c.RECOVER_COOLDOWN_S = 2.0
    c.MISSION_GATE_MIN_PASSED = 8
    for k, v in kw.items():
        setattr(c, k, v)
    return c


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
    n.image_center_x = 320.0
    n.staleness = Staleness(frame_ttl_s=5.0, cache_ttl_s=5.0)
    n.frame_counter = 0
    n._det_hold = 0
    n.last_detections = {}
    return n


def _buoy(cx, cy, size=20):
    return {"cx": cx, "cy": cy, "area": size * size, "conf": 0.9,
            "box": (cx - size // 2, cy - size // 2, cx + size // 2, cy + size // 2)}


# ---------------------------------------------------------------- ALOS 2a
def test_alos_rust_binding_converges_and_antiwindup():
    a = rc.ALOSCore(_alos_cfg(), track_sign=1)
    s = d = yaw = 0.0
    d = 2.0
    t = 0.0
    for _ in range(100):
        r = a.step(s, d, yaw, 10.0, 0.0, 0.0, 0.1, 1, 0.05, 0.0, t)
        assert r['code'] == 1
        yaw = r['yaw']
        s += math.cos(yaw) * 0.07
        d += math.sin(yaw) * 0.07
        t += 0.1
    assert abs(d) < 0.9
    b = rc.ALOSCore(_alos_cfg(), track_sign=1)
    # e = -8 m di luar koridor -> integral beku
    r = b.step(0.0, 0.0, 0.0, 10.0, 8.0, 0.0, 0.1, 1, 0.0, 0.0, 0.0)
    assert r['code'] == 1 and b.integral == 0.0
    assert abs(b.beta) <= 0.35 + 1e-9


def test_alos_mirror_and_heading_cone():
    cb = rc.ALOSCore(_alos_cfg(track_sign=1), track_sign=1)
    ca = rc.ALOSCore(_alos_cfg(track_sign=-1), track_sign=-1)
    rb = cb.step(0, 0, 0, 10, 3.5, 0, 0.1, 1, 0, 0, 0.1)
    ra = ca.step(0, 0, 0, 10, 3.5, 0, 0.1, 1, 0, 0, 0.1)
    assert abs(rb['yaw'] + ra['yaw']) < 1e-6
    assert cb.heading_cone_ok(0.0, 0.5, 45.0) is True
    assert cb.heading_cone_ok(0.0, 1.2, 45.0) is False


def test_alos_gps_stale_fallback_then_timeout():
    a = rc.ALOSCore(_alos_cfg(), track_sign=1)
    r = a.step(0, 0, 0, 10, 0, 0.25, 0.1, 0, 2.0, 0, 1.0)
    assert r['code'] == 2 and abs(r['yaw'] - 0.25) < 1e-9
    r2 = a.step(0, 0, 0, 10, 0, 0.25, 0.1, 0, 2.0, 0, 6.0)
    assert r2['code'] == 3


def test_waypoint_guide_corners_post_gate10_and_track_a():
    g = WaypointGuide(_alos_cfg())
    g.set_local(13.0, 0.0)
    g.maybe_trigger_corners(0.5)
    assert g.corner_done[0] and g.corner_queue
    assert g.corner_queue[0] == (17.5, 0.0)
    # Track A target d harus dicerminkan oleh Rust
    ga = WaypointGuide(_alos_cfg(track_sign=-1))
    ga.set_local(0.0, 0.0)
    res_b = g.step(0.0, 0.1, 0.0, 0.5)
    res_a = ga.step(0.0, 0.1, 0.0, 0.5)
    assert res_b is not None and res_a is not None
    assert res_b['yaw'] * res_a['yaw'] <= 0.0
    # urutan waypoint pasca-Gate10 dari arena kki_arena_b
    gp = WaypointGuide(_alos_cfg())
    gp.set_local(5.5, 19.0)
    assert gp.near_gate10()
    gp.enter_post_gate10()
    assert POST_GATE10_WPS[0] == (5.5, 19.0)
    # target pertama sudah tercapai -> maju ke kotak hijau
    tgt = gp.step(0.0, 0.1, 0.0, 0.0)
    assert tgt is not None and tgt['target'] == POST_GATE10_WPS[1]


def test_waypoint_guide_heading_cone_and_fallback():
    g = WaypointGuide(_alos_cfg())
    g.set_anchor(0.0, 0.0, 47.0, 8.0)
    g.set_local(0.0, 0.0)
    assert g.heading_cone_ok(0.0) is True
    assert g.heading_cone_ok(1.2) is False
    g.update_position(47.0, 8.0, 2.0)  # gps_age > stale
    assert g.pos_valid is False
    r = g.step(0.0, 0.1, 1.0, 0.0)
    assert r['code'] == 2
    r2 = g.step(0.0, 0.1, 6.0, 0.0)
    assert r2['code'] == 3


def test_gate_cone_rejects_crosslock_before_count():
    n = _nav()
    n.guide = types.SimpleNamespace(
        enabled=True, anchor_lat=47.0, anchor_lon=8.0,
        cfg={'gate_guide_enabled': True, 'heading_cone_enabled': True}, corner_queue=[],
        heading_cone_ok=lambda *a, **k: False,
        leg_heading_for=lambda: 0.0)
    dets = {n.config.RED_BALL_CLASS_ID: [_buoy(500, 180, 40)],
            n.config.GREEN_BALL_CLASS_ID: [_buoy(250, 185, 40)]}
    gate, dist = n._find_best_gate(dets)
    assert gate is None and math.isinf(dist) and n.gates_passed == 0


# ---------------------------------------------------------------- recovery
def test_recovery_box_python_toggle_and_state11():
    c = _mission_cfg()
    core = rc.MissionCore().configure(c)
    core._c.state = 3  # APPROACH_BOX_ALIGN
    core.step(float('inf'), 0, False, 2.5, 10.0, float('inf'), 0.0, 0.1, 0.0)
    for i in range(3):
        st, thr, yaw, code, photo = core.step(
            float('inf'), 0, False, float('inf'), 0.0, float('inf'), 0.1 + i * 0.1, 0.1, 0.0)
        if st == 11:
            break
    assert st == 11 and -0.35 <= thr <= -0.25
    st2, thr2, yaw2, code2, photo2 = core.step(
        float('inf'), 0, False, float('inf'), 0.0, float('inf'), 1.0, 0.1, 0.0)
    assert st2 == 2 and core.recover_count == 1
    # toggle off -> tidak reverse
    c2 = _mission_cfg(RECOVER_BOX_ENABLED=False)
    core2 = rc.MissionCore().configure(c2)
    core2._c.state = 3
    core2.step(float('inf'), 0, False, 2.5, 10.0, float('inf'), 0.0, 0.1, 0.0)
    st3, *_ = core2.step(float('inf'), 0, False, float('inf'), 0.0, float('inf'),
                         0.2, 0.1, 0.0)
    assert st3 == 2 and core2.recover_count == 0
    assert VisionOffboardNavigator.FSM_STATE_IDS['MRECOVER_REVERSE'] == 11


def test_recovery_buoy_toggle_and_state_publish():
    c = _mission_cfg(RECOVER_BUOY_ENABLED=True, RECOVER_DEBOUNCE_FRAMES=1)
    core = rc.MissionCore().configure(c)
    core.step(1.5, 0.0, False, float('inf'), 0.0, float('inf'), 0.0, 0.1, 0.0)
    st, thr, *_ = core.step(float('inf'), 0.0, False, float('inf'), 0.0,
                            float('inf'), 0.1, 0.1, 0.0)
    assert st == 11 and thr <= -0.25
    c2 = _mission_cfg(RECOVER_BUOY_ENABLED=False)
    core2 = rc.MissionCore().configure(c2)
    core2.step(1.5, 0.0, False, float('inf'), 0.0, float('inf'), 0.0, 0.1, 0.0)
    st2, *_ = core2.step(float('inf'), 0.0, False, float('inf'), 0.0,
                         float('inf'), 0.1, 0.1, 0.0)
    assert st2 == 0 and core2.recover_count == 0


def test_mission_transition_after_gate10_counts_8_9():
    c = _mission_cfg()
    core = rc.MissionCore().configure(c)
    core.sync_gate_state(False, 0.0, 1)
    core.request_box(True)
    st, *_ = core.step(3.0, 0.0, False, float('inf'), 0.0, float('inf'),
                       0.0, 0.1, 0.0)
    assert st == 0
    for count in (8, 9):
        core = rc.MissionCore().configure(c)
        core.sync_gate_state(False, 0.0, count)
        core.request_box(True)
        st, *_ = core.step(3.0, 0.0, False, float('inf'), 0.0, float('inf'),
                           0.0, 0.1, 0.0)
        assert st == 2


# ---------------------------------------------------------------- CAM2
def test_camera2_env_priority_and_no_camera1_hijack(monkeypatch):
    monkeypatch.setenv('ASV_CAMERA2', '/dev/video11')
    monkeypatch.setenv('ASV_CAMERA', '/dev/video10')
    c = cfg.Config()
    assert c.SECONDARY_CAMERA_INDEX == '/dev/video11'
    assert c.CAMERA_INDEX == '/dev/video10'
    monkeypatch.setenv('ASV_CAMERA2', 'off')
    assert cfg.Config().SECONDARY_CAMERA_INDEX is None
    monkeypatch.delenv('ASV_CAMERA2')
    monkeypatch.delenv('ASV_CAMERA')
    assert cfg.Config().SECONDARY_CAMERA_INDEX == 1


def test_capture_dual_cam1_cam2_and_no_cam2(monkeypatch, tmp_path):
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = types.SimpleNamespace(CAPTURES_DIR=str(tmp_path) + os.sep)
    n.current_lat, n.current_lon = -6.9, 107.6
    n.current_yaw_rad = 1.0
    n.current_groundspeed = 0.7
    n.secondary_ts = time.monotonic()
    n.capture_payload = {}
    img1 = np.zeros((120, 160, 3), dtype=np.uint8)
    img1[:] = (40, 180, 40)
    img2 = np.zeros((90, 120, 3), dtype=np.uint8)
    img2[:] = (200, 80, 20)
    meta = {'timestamp': 1712345678.123, 'ts_utc': 'x', 'lat': -6.9, 'lon': 107.6,
            'hdg': 57.3, 'sog': 0.7, 'box_conf': 0.83}
    n._photo_worker(img1, img2, meta, 'green')
    files = sorted(os.path.basename(x) for x in glob.glob(str(tmp_path / '*.jpg')))
    assert any(f.startswith('surface_cam1_') for f in files)
    assert any(f.startswith('surface_cam2_') for f in files)
    assert all(os.path.getsize(tmp_path / f) > 0 for f in files)
    assert 'surface_capture' in n.capture_payload
    assert 'surface_capture_cam2' in n.capture_payload
    meta2 = n.capture_payload['surface_capture_cam2_meta']
    assert meta2['cam_source'] == 'cam2' and meta2['box_conf'] == 0.83
    assert meta2['lat'] == -6.9 and meta2['hdg'] == 57.3 and meta2['sog'] == 0.7
    # CAM2 stale/hilang -> tetap simpan CAM1 tanpa crash
    n2 = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n2.config = types.SimpleNamespace(CAPTURES_DIR=str(tmp_path) + os.sep)
    n2.current_lat, n2.current_lon, n2.current_yaw_rad, n2.current_groundspeed = None, None, None, None
    n2.secondary_ts = 0.0
    n2.capture_payload = {}
    n2._photo_worker(img1, None, meta, 'blue')
    files2 = sorted(os.path.basename(x) for x in glob.glob(str(tmp_path / '*.jpg')))
    assert any(f.startswith('underwater_cam1_') for f in files2)
    assert not any(f.startswith('underwater_cam2_') for f in files2)
    assert 'underwater_capture' in n2.capture_payload


def test_dock_hsv_blue_balls_detector():
    n = VisionOffboardNavigator.__new__(VisionOffboardNavigator)
    n.config = cfg.Config()
    n.config.DOCK_MODE = 'balls'
    n.config.FOCAL_LENGTH_PX = 350
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    import cv2
    for cx in (250, 300, 350):
        cv2.circle(frame, (cx, 260), 16, (255, 0, 0), -1)  # BGR biru
    d = n._detect_dock_blue(frame)
    assert d is not None and d['n_balls'] >= 2
    assert math.isfinite(d['distance']) and d['distance'] > 0
    assert d['box'][2] > d['box'][0]
