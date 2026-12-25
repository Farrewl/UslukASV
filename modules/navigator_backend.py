"""navigator_backend.py — state machine otonom visual (Aterkia-Gacor).
Logika navigasi 100% berbasis vision (Gate -> Green -> Blue -> Red -> End).
Rust PID & EKF; kontrol MAVLink 30 Hz di thread terpisah; visi async.
"""
from . import config as cfg
from . import hub
from . import rust_core as rc
from . import camera as cam_mod
from . import mavlink as mav_mod
from .vision import OnnxYOLO as YOLO
from .waypoint_guide import WaypointGuide
from pymavlink import mavutil
import time, math, cv2, base64, threading, json, datetime
import numpy as np
import os

GATE_ORIENT_LUMINANCE_TOL_PX = 30.0

# Persiapan OFFBOARD non-blocking: streaming setpoint dulu, lalu mode+arm.
OFFBOARD_PRESTREAM_S = 1.2
OFFBOARD_RETRY_S = 4.0
OFFBOARD_HEARTBEAT_S = 0.4
OFFBOARD_CRITICAL_MASK = (1 << 3) | (1 << 4) | (1 << 5)  # battery/geofence/Rust

def _actuation_mode():
    """'attitude' (default) atau 'manual' (MANUAL_CONTROL untuk rover differential)."""
    return (os.environ.get('ASV_ACTUATION_MODE', 'attitude') or 'attitude').strip().lower()

def _manual_k_steer():
    try:
        return float(os.environ.get('ASV_MANUAL_K_STEER', '1.5'))
    except ValueError:
        return 1.5

def GATE_ORIENTATION_OK(red_cx, green_cx, tol=GATE_ORIENT_LUMINANCE_TOL_PX):
    """Merah harus di kiri hijau. `red_cx - green_cx` negatif bila benar.

    Toleransi `tol` px mengakomodasi silau yang menggeser centroid merah ke kanan.
    Regresi B2: versi lama mewajibkan `-30 <= r-g <= 0` sehingga pasangan normal
    (r-g = -sep, dengan sep > 30 px) selalu ditolak.
    """
    d = float(red_cx) - float(green_cx)
    if not (d == d) or d in (float('inf'), float('-inf')):
        return False
    return d <= tol

class Geofence:
    """Poligon arena ENU lokal (meter), evaluasi di Rust (GeofenceCore)."""
    GPS_MIN_FIX_TYPE = 3
    GPS_MIN_SATS = 6
    GPS_MAX_EPH_M = 2.0
    OUTSIDE_HYSTERESIS_M = 0.5

    def __init__(self, polygon_enu):
        self.polygon_enu = [(float(p[0]), float(p[1])) for p in (polygon_enu or [])]
        self._core = rc.GeofenceCore(self.polygon_enu)
        self.gps_ok = False
        self.gps_fix_type = 0
        self.gps_sats = 0
        self.gps_eph_m = None
        self.inside = False
        self.outside = False
        self.status = "UNKNOWN"
        self._outside_since = None
        self._last_in_dist = 0.0

    def set_gps(self, fix_type, sats, eph_m=None):
        self.gps_fix_type = fix_type
        self.gps_sats = sats
        self.gps_eph_m = eph_m
        self._core.set_gps(fix_type, sats, eph_m)
        self.gps_ok = self._core.gps_ok

    def evaluate(self, enu_x, enu_y):
        self.status = self._core.evaluate(enu_x, enu_y)
        self.inside = self._core.inside
        self.outside = self._core.outside
        if self.outside and self._outside_since is None:
            self._outside_since = time.monotonic()
        if self.inside:
            self._outside_since = None
            self._last_in_dist = math.hypot(float(enu_x), float(enu_y))
        return self.status

class Staleness:
    """Umur frame kamera (Rust StalenessCore); cache deteksi tetap tipis di Python."""
    def __init__(self, frame_ttl_s=0.5, cache_ttl_s=0.4):
        self.frame_ttl_s = frame_ttl_s
        self.cache_ttl_s = cache_ttl_s
        self._core = rc.StalenessCore(frame_ttl_s, time.monotonic())
        self._logged_fault = False
        self._cache = {}
        self._cache_ts = 0.0

    @property
    def fault(self):
        return self._core.fault

    @property
    def _last_frame_t(self):
        return self._core.last_frame_t

    @property
    def last_frame_t(self):
        return self._core.last_frame_t

    def mark_frame(self, valid):
        now = time.monotonic()
        ok = self._core.mark(now, valid)
        if valid and not self.fault:
            if self._logged_fault:
                self._logged_fault = False
                print("Kamera pulih: keluar CAM_FAULT")
        elif self.fault and not self._logged_fault:
            self._logged_fault = True
            print("WARN: kamera mati (CAM_FAULT): thrust=0")
        return bool(ok)

    @property
    def is_fresh(self):
        return self._core.is_fresh(time.monotonic())

    def set_cache(self, detections):
        self._cache = detections
        self._cache_ts = time.monotonic()

    def get_cache(self):
        if time.monotonic() - self._cache_ts > self.cache_ttl_s:
            return {}
        return self._cache

    def clear_cache(self):
        self._cache = {}
        self._cache_ts = 0.0

class VisionOffboardNavigator:
    def __init__(self, config, camera_override=None, mavlink_override=None):
        self.config = config
        self.camera_target = config.CAMERA_INDEX if camera_override is None else camera_override
        self.mavlink_target = config.SERIAL_PORT if mavlink_override is None else mavlink_override
        if isinstance(self.camera_target, str):
            self.camera_target = self.camera_target.strip()
            if not self.camera_target:
                raise RuntimeError("--cam kosong")
            if self.camera_target.isdigit():
                self.camera_target = int(self.camera_target)
        if isinstance(self.mavlink_target, str):
            self.mavlink_target = self.mavlink_target.strip()
            if not self.mavlink_target:
                raise RuntimeError("--mavlink kosong")
        self.gate_model = self.box_model = self.red_dock_model = self.blue_box_model = None

        self.cap = None
        self.flip_camera = getattr(config, 'CAMERA_MIRROR', False)
        print(f"CAMERA_MIRROR efektif: {self.flip_camera}")
        self.master = None
        self.current_state = "VISION_NAV"
        self.task_timer = time.time()
        self.state_started_at = time.monotonic()

        # --- safety / concurrency ---
        self.running = False
        self.state = "DISARMED"
        self._cmd_thread = None
        self._cmd_lock = threading.Lock()
        self.cmd_thrust = 0.0
        self.cmd_yaw = 0.0
        self.cmd_status = "INIT"
        self._last_cmd_t = time.monotonic()
        self.failsafe_active = False
        self.last_hb_rx = time.monotonic()
        self._last_hb_tx = 0.0
        self._cleanup_done = False
        self._mav_write_lock = threading.Lock()
        self.control_thread = None
        self.photo_thread = None
        self.vision_ok = True
        self.offboard_ready = False
        self._offboard_prestream_since = None
        self._offboard_next_retry = 0.0
        self._offboard_attempts = 0
        self._manual_disarm_latched = False
        self._estop_active = False
        self._retry_stop = threading.Event()
        self._retry_thread = None

        # --- camera recovery ---
        self._main_read_fail = 0
        self.cap2 = None
        self.secondary_frame = None
        self.secondary_frame_full = None
        self.secondary_ts = 0.0
        self.secondary_index = None
        self.camera_index = None
        self.gps_last_t = None
        self.guide = None
        self._guide_timeout = False
        self._gate_last_seen_t = None
        self.capture_payload = {}
        self._last_box_conf = None
        self._cam_missing_logged = False
        self._mav_missing_logged = False
        # cap dipakai main loop dan thread retry -> wajib dikunci
        self._cap_lock = threading.Lock()
        self._cam_status_lock = threading.Lock()
        self._cam_ok = False

        # --- telemetry ---
        self.last_attitude_msg = None
        self.current_groundspeed = None
        self.current_voltage = None
        self.current_battery_pct = None
        self.gps_fix = self.gps_sats = None
        self.mav_link = '-'
        self.armed = False
        self.flight_mode = None
        self.current_lat, self.current_lon, self.current_yaw_rad = None, None, None
        self._batt_low_since = 0.0
        self._batt_failsafe = False
        self._geofence_active = False
        self.gps_eph = None
        self.geofence = Geofence(getattr(self.config, 'GEOFENCE_POLYGON_ENU', []))
        self._geofence_origin = None
        self._geofence_logged_status = None
        self.current_nuc_signal_ms = 0

        # --- vision ---
        self._single_candidate = None
        self._single_count = 0
        self._single_buoy = False
        self._gate_was_visible = False
        self._gate_passed = False
        self.gates_passed = 0
        self._last_gate_pass_t = 0.0
        self._gate_track = None
        self.frame_counter = 0
        self.last_detections = {}
        self.staleness = Staleness(frame_ttl_s=getattr(self.config, 'CAM_STALE_S', 0.5),
                                   cache_ttl_s=getattr(self.config, 'CAM_DETECT_CACHE_S', 0.4))
        self._det_hold = 0
        self.last_stream_time = 0
        self._last_stream_t = 0.0
        self._fps = 0.0

        # --- control ---
        self.yaw_pid = rc.PID(kp=1.0, ki=0.0, kd=0.05, output_limit=0.8)
        self.ekf = rc.EKF(init_heading=0.0)
        self._safety = rc.SafetyCore.from_config(self.config)
        self._mission = rc.MissionCore().configure(self.config)
        self._tracker_core = None
        self.last_ekf_t = time.monotonic()
        self.forwarder = None
        self.ui_info = {}
        self._last_telem_t = 0.0
        self.retreat_step = "IDLE"
        self.video_writer = None

        if not rc.AVAILABLE:
            raise RuntimeError(rc._BUILD_HINT)
        print(f"Core Rust aktif: {rc.LIB_PATH}")
        try:
            self.guide = WaypointGuide(self.config)
        except Exception as e:
            self.guide = None
            print(f"WARN: WaypointGuide gagal dimuat: {e}")
        self.redis_client = hub.get_bus()

        try:
            print(f"Memuat model: {self.config.MODEL_PATH}")
            clahe = getattr(self.config, 'VISION_CLAHE', True)
            self.gate_model = YOLO(self.config.MODEL_PATH, clahe=clahe).to(self.config.YOLO_DEVICE)
            self.box_model = YOLO(self.config.BOX_MODEL_PATH, clahe=clahe).to(self.config.YOLO_DEVICE)
            self.red_dock_model = YOLO(self.config.RED_DOCK_MODEL_PATH, clahe=clahe).to(self.config.YOLO_DEVICE)
            self.blue_box_model = YOLO(self.config.BLUE_BOX_MODEL_PATH, clahe=clahe).to(self.config.YOLO_DEVICE)
        except Exception as e:
            self.vision_ok = False
            print(f"ERROR memuat model: {e}")

        self.cap, self.camera_index = cam_mod.open_camera(
            self.camera_target, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS,
            lock_exposure=getattr(self.config, 'CAMERA_LOCK_EXPOSURE', False),
            lock_wb=getattr(self.config, 'CAMERA_LOCK_WB', False),
            label="CAM 1", quiet=True)
        self.cap = self._camera_grabber(self.cap)
        if self.cap is None:
            self._cam_missing_logged = True
            print("INFO: CAM 1 belum terdeteksi; lanjut tanpa feed kamera.")
        else:
            ok, frame = self._read_main()
            if not ok:
                try: self.cap.release()
                except Exception: pass
                self.cap, self.camera_index = None, None
                self._cam_missing_logged = True
                print("INFO: CAM 1 belum terdeteksi; lanjut tanpa feed kamera.")
            else:
                print(f"Warm-up kamera OK, frame {frame.shape[1]}x{frame.shape[0]}")
        self._open_secondary()

        self.processing_width, self.processing_height = 640, 480
        self.image_center_x = self.processing_width / 2.0
        self.roi_top_y_cutoff = int(self.processing_height * self.config.ROI_TOP_CUTOFF_PERCENT)

        mav_baud = None if mav_mod.is_connection_uri(self.mavlink_target) else self.config.BAUD_RATE
        self.master, mav_label = mav_mod.connect(
            self.mavlink_target, mav_baud,
            source_system=int(getattr(self.config, 'MAV_SOURCE_SYSTEM', 241)),
            quiet=True)
        if self.master is None:
            self._mav_missing_logged = True
            print("INFO: Pixhawk belum terdeteksi; lanjut tanpa kendali motor.")
        else:
            self.mav_link = mav_label
            self.last_hb_rx = time.monotonic()
            self._mav_write("request_streams", lambda: mav_mod.request_streams(self.master))
            self._start_mav_forwarder()

    # ============================================================ koneksi ulang
    def _start_retry(self):
        if self._retry_thread and self._retry_thread.is_alive():
            return
        self._retry_stop.clear()
        self._retry_thread = threading.Thread(
            target=self._retry_loop, daemon=True, name="device-retry")
        self._retry_thread.start()

    def _retry_loop(self):
        """Cari Pixhawk/CAM 1 yang belum ada, tanpa memblokir loop visi."""
        while self.running and not self._retry_stop.is_set():
            if self.master is None:
                baud = None if mav_mod.is_connection_uri(self.mavlink_target) else self.config.BAUD_RATE
                master, label = mav_mod.connect(
                    self.mavlink_target, baud, timeout_s=1.0,
                    source_system=int(getattr(self.config, 'MAV_SOURCE_SYSTEM', 241)),
                    quiet=True)
                if master is not None:
                    self._attach_master(master, label)
            if self.cap is None:
                cap, idx = cam_mod.open_camera(
                    self.camera_target, self.config.FRAME_WIDTH,
                    self.config.FRAME_HEIGHT, self.config.CAMERA_FPS,
                    lock_exposure=getattr(self.config, 'CAMERA_LOCK_EXPOSURE', False),
                    lock_wb=getattr(self.config, 'CAMERA_LOCK_WB', False),
                    label="CAM 1", quiet=True)
                if cap is not None:
                    self._attach_camera(cap, idx)
            if self.cap2 is None and getattr(self.config, 'SECONDARY_CAMERA_INDEX', None) is not None:
                self._open_secondary()
            self._retry_stop.wait(4.0)

    def _attach_master(self, master, label):
        if getattr(self, "_cleanup_done", False):
            try: master.close()
            except Exception: pass
            return
        self.master = master
        self.mav_link = label
        self.last_hb_rx = time.monotonic()
        self.failsafe_active = False
        self.offboard_ready = False
        self._reset_offboard_prep()
        self._manual_disarm_latched = False
        self._offboard_attempts = 0
        if self.cap is not None:
            self.state = "READY"
        elif getattr(self, "state", "") == "DISCONNECTED":
            self.state = "WAITING"
        self._mav_write("request_streams", lambda: mav_mod.request_streams(self.master))
        self._start_mav_forwarder()

    def _clear_telemetry(self):
        self.last_attitude_msg = None
        self.current_groundspeed = None
        self.current_voltage = None
        self.current_battery_pct = None
        self.gps_fix = self.gps_sats = self.gps_eph = None
        self.current_lat = self.current_lon = None
        self.current_yaw_rad = None
        self.armed = False
        self.flight_mode = None

    def _detach_master(self):
        master = self.master
        self.master = None
        self.offboard_ready = False
        self._reset_offboard_prep()
        self.mav_link = None
        if getattr(self, 'forwarder', None):
            try: self.forwarder.stop()
            except Exception: pass
            self.forwarder = None
        if master is not None:
            try: master.close()
            except Exception: pass
        self._clear_telemetry()
        self.state = "DISCONNECTED"

    def _attach_camera(self, cap, index):
        if getattr(self, "_cleanup_done", False):
            try: cap.release()
            except Exception: pass
            return
        cap = self._camera_grabber(cap)
        with self._cam_lock():
            self.cap = cap
            self.camera_index = index
        self._main_read_fail = 0
        self._set_cam_ok(True)
        if self.master is not None and getattr(self, "state", "") in ("WAITING", "DISCONNECTED"):
            self.state = "READY"
        self._cam_missing_logged = False
        print(f"INFO: CAM 1 terhubung: {index}")
        self._open_secondary()

    def _camera_grabber(self, cap):
        if cap is None or isinstance(cap, cam_mod.CameraGrabber):
            return cap
        return cam_mod.CameraGrabber(cap).start()

    def _release_camera(self, cap):
        if cap is None:
            return
        try:
            stop = getattr(cap, "stop", None)
            if callable(stop):
                stop()
            else:
                cap.release()
        except Exception:
            pass

    def _cam_lock(self):
        return self._cam_state()

    def _drop_main_camera(self):
        lock = self._cam_state()
        with lock:
            cap = self.cap
            self.cap = None
            self.camera_index = None
        self._release_camera(cap)

    # ============================================================ MAVLink helpers
    def _mav_write(self, label, fn):
        with self._mav_write_lock:
            try:
                return fn()
            except Exception as e:
                print(f"MAVLink write gagal ({label}): {e}")
                return None

    def _send_heartbeat(self):
        if not self.master:
            return
        self._mav_write("heartbeat", lambda: self.master.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0))

    def _set_attitude_target(self, thrust, yaw, lat_thrust=0.0):
        if not self.master:
            return
        q = self._yaw_to_quaternion(yaw)
        mask = 0b00000111
        self._mav_write("attitude", lambda: self.master.mav.set_attitude_target_send(
            0, self.master.target_system, self.master.target_component,
            mask, q, 0.0, 0.0, 0.0, float(thrust)))

    def _set_manual_control(self, surge, steer):
        if not self.master:
            return
        clamp = lambda v, lo, hi: max(lo, min(hi, int(round(v))))
        s = max(-1.0, min(1.0, float(surge)))
        # PX4 rover differential: throttle dibaca dari field z (0..1000 -> -1..+1),
        # steering dari y (roll); x/r tidak dipakai RoverDifferential.
        self._mav_write("manual", lambda: self.master.mav.manual_control_send(
            self.master.target_system, clamp(s * 1000, -1000, 1000),
            clamp(float(steer) * 1000, -1000, 1000),
            clamp((s + 1.0) * 500, 0, 1000), 0, 0))

    def _disarm(self):
        if not self.master:
            return
        self._mav_write("disarm", lambda: self.master.mav.command_long_send(
            self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            0, 0, 0, 0, 0, 0, 0))
        self.armed = False
        print("Disarm dikirim ke Pixhawk")

    def _yaw_to_quaternion(self, yaw):
        # MAVLink SET_ATTITUDE_TARGET.q adalah (w, x, y, z).
        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        return [cy, 0.0, 0.0, sy]

    def _reset_offboard_prep(self):
        self.offboard_ready = False
        self._offboard_prestream_since = None
        self._offboard_next_retry = 0.0

    @staticmethod
    def _offboard_critical_fault(core):
        if core is None:
            return True
        if getattr(core, 'supervisor', 0) == 3:
            return True
        return bool(int(getattr(core, 'fault_mask', 0) or 0) & OFFBOARD_CRITICAL_MASK)

    def _offboard_preconditions(self, core):
        if not getattr(self, 'running', False):
            return False
        if getattr(self, 'master', None) is None or getattr(self, 'cap', None) is None:
            return False
        if getattr(self, '_estop_active', False):
            return False
        if getattr(self, 'state', '') == 'FAULT':
            return False
        if getattr(self, '_manual_disarm_latched', False):
            return False
        if core is None or self._offboard_critical_fault(core):
            return False
        if getattr(core, 'link_age_s', 0.0) > 2.0:
            return False
        st = getattr(self, 'staleness', None)
        if st is None or not st.is_fresh:
            return False
        cam_ok = getattr(self, 'cam_ok', None)
        if not callable(cam_ok) or not cam_ok():
            return False
        return True

    def _offboard_stream(self, now):
        if _actuation_mode() == 'manual':
            self._set_manual_control(0.0, 0.0)
        else:
            self._set_attitude_target(0.0, getattr(self, 'current_yaw_rad', 0.0) or 0.0)
        last_hb = getattr(self, '_last_hb_tx', 0.0)
        if last_hb <= 0.0 or now - last_hb >= OFFBOARD_HEARTBEAT_S:
            self._send_heartbeat()
            self._last_hb_tx = now

    def _request_offboard(self, now):
        self._offboard_attempts = int(getattr(self, '_offboard_attempts', 0)) + 1
        self._offboard_next_retry = now + OFFBOARD_RETRY_S
        self._offboard_prestream_since = now
        mode = 'MANUAL' if _actuation_mode() == 'manual' else 'OFFBOARD'
        self._mav_write("set_mode", lambda: self.master.set_mode(mode))
        self._mav_write("arm", lambda: self.master.arducopter_arm())
        print(f"INFO: coba {mode}+arm #{self._offboard_attempts} "
              f"(armed={getattr(self, 'armed', False)}, "
              f"mode={getattr(self, 'flight_mode', None)})")

    def _offboard_step(self, now, core):
        """Satu langkah non-blocking dari control loop 30 Hz.

        Pre-stream setpoint + HEARTBEAT minimal 1.2 s, lalu minta mode+arm
        (OFFBOARD untuk attitude, MANUAL untuk rover differential).
        Gagal = coba lagi setelah cooldown; tidak ada sleep panjang.
        """
        want_mode = 'MANUAL' if _actuation_mode() == 'manual' else 'OFFBOARD'
        if getattr(self, 'offboard_ready', False):
            mode = (getattr(self, 'flight_mode', '') or '').upper()
            if (getattr(self, 'armed', False) and mode == want_mode
                    and not self._offboard_critical_fault(core)
                    and not getattr(self, '_estop_active', False)
                    and getattr(self, 'state', '') != 'FAULT'):
                return True
            self._reset_offboard_prep()
            print(f"WARN: {want_mode}/armed tidak valid; reset persiapan.")
            return False
        if not self._offboard_preconditions(core):
            self._reset_offboard_prep()
            return False
        if getattr(self, '_offboard_prestream_since', None) is None:
            self._offboard_prestream_since = now
        self._offboard_stream(now)
        if (now - self._offboard_prestream_since >= OFFBOARD_PRESTREAM_S
                and now >= getattr(self, '_offboard_next_retry', 0.0)):
            self._request_offboard(now)
        if (getattr(self, 'armed', False)
                and (getattr(self, 'flight_mode', '') or '').upper() == want_mode):
            self.offboard_ready = True
            if getattr(self, 'state', '') not in ('FAULT', 'DISCONNECTED'):
                self.state = "RUNNING"
            print(f"{want_mode} + ARMED OK (percobaan #{getattr(self, '_offboard_attempts', 0)})")
            return True
        return False

    def _control_loop(self):
        while self.running:
            t0 = time.monotonic()
            if self.master is None:
                self.failsafe_active = True
                self._reset_offboard_prep()
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                time.sleep(0.1)
                continue
            self._update_telemetry()
            if self.master is None:
                self._reset_offboard_prep()
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                time.sleep(0.05)
                continue

            try:
                core = self._update_safety()
            except Exception as e:
                print(f"ERROR: SafetyCore gagal: {e}; thrust=0")
                self.failsafe_active = True
                self._reset_offboard_prep()
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                time.sleep(0.1)
                continue
            link_age = core.link_age_s
            if math.isfinite(link_age) and link_age > 2.0:
                if not self.failsafe_active:
                    self.failsafe_active = True
                    print("WARN: telemetri Pixhawk terputus > 2 s; kendali motor dinonaktifkan.")
                    with self._cmd_lock:
                        self.cmd_thrust = 0.0
                    if _actuation_mode() == 'manual':
                        self._set_manual_control(0.0, 0.0)
                    self._disarm()
                    self._detach_master()
                time.sleep(0.1)
                continue
            elif self.failsafe_active:
                print("Telemetri pulih, failsafe dilepas")
                self.failsafe_active = False

            if getattr(self, '_estop_active', False) or getattr(self, 'state', '') == 'FAULT':
                self._reset_offboard_prep()
                if _actuation_mode() == 'manual':
                    self._set_manual_control(0.0, 0.0)
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                time.sleep(0.05)
                continue

            if not getattr(self, 'offboard_ready', False):
                try:
                    ready = self._offboard_step(t0, core)
                except Exception as e:
                    print(f"ERROR: OFFBOARD step gagal: {e}; thrust=0")
                    self._reset_offboard_prep()
                    ready = False
                if not ready:
                    if _actuation_mode() == 'manual':
                        self._set_manual_control(0.0, 0.0)
                    with self._cmd_lock:
                        self.cmd_thrust = 0.0
                    time.sleep(0.05)
                    continue

            # SafetyCore tetap jalan walau visi lambat/macet.
            core.set_running(True)
            core = self._update_safety()

            # battery hysteresis & geofence tetap memakai helper untuk log,
            # keputusan akhirnya dari SafetyCore.
            self._check_battery_failsafe()
            self._check_geofence()
            core = self._update_safety()

            with self._cmd_lock:
                thrust, yaw = self.cmd_thrust, self.cmd_yaw
                if (self.failsafe_active or self._batt_failsafe
                        or self._geofence_active or core.battery_fault
                        or core.geofence_outside or (core.fault_mask & 2)):
                    thrust = 0.0
            # B5: command basi / frame tua / fault -> gate Rust menutup thrust.
            if not core.thrust_gate:
                thrust = 0.0
            if _actuation_mode() == 'manual':
                cur_yaw = getattr(self, 'current_yaw_rad', 0.0) or 0.0
                err = self._normalize_angle(yaw - cur_yaw)
                steer = max(-1.0, min(1.0, _manual_k_steer() * err))
                self._set_manual_control(thrust, steer)
            elif thrust < -0.05:
                self._set_attitude_target(0.0, yaw)
                self._set_manual_control(thrust, 0.0)
            else:
                self._set_attitude_target(thrust, yaw)
            if t0 - self._last_hb_tx >= 1.0:
                self._send_heartbeat()
                self._last_hb_tx = t0
            time.sleep(max(0.0, 1.0 / 30.0 - (time.monotonic() - t0)))

    def _safety_core(self):
        core = getattr(self, '_safety', None)
        if core is None:
            core = rc.SafetyCore.from_config(self.config)
            self._safety = core
        return core

    def _mission_core(self):
        core = getattr(self, '_mission', None)
        if core is None:
            core = rc.MissionCore().configure(self.config)
            self._mission = core
        return core

    def _safety_inputs(self):
        st = getattr(self, 'staleness', None)
        last_frame = st.last_frame_t if st is not None else 0.0
        last_link = getattr(self, 'last_hb_rx', 0.0) if getattr(self, 'master', None) is not None else 0.0
        return (time.monotonic(), last_link, last_frame,
                getattr(self, '_last_cmd_t', 0.0))

    def _update_safety(self):
        core = self._safety_core()
        now, last_link, last_frame, last_cmd = self._safety_inputs()
        core.update(now, last_link, last_frame, last_cmd,
                    voltage=getattr(self, 'current_voltage', None),
                    pct=getattr(self, 'current_battery_pct', None),
                    lat=getattr(self, 'current_lat', None),
                    lon=getattr(self, 'current_lon', None),
                    fix_type=getattr(self, 'gps_fix', 0) or 0,
                    sats=getattr(self, 'gps_sats', 0) or 0,
                    eph=getattr(self, 'gps_eph', -1.0))
        return core

    def _command_is_fresh(self):
        """True bila command misi terakhir masih dalam TTL (Rust SafetyCore)."""
        core = self._safety_core()
        now, last_link, last_frame, last_cmd = self._safety_inputs()
        core.update(now, last_link, last_frame, last_cmd,
                    voltage=getattr(self, 'current_voltage', None),
                    pct=getattr(self, 'current_battery_pct', None))
        return not bool(core.fault_mask & 4)

    def _check_battery_failsafe(self):
        v, pct = self.current_voltage, self.current_battery_pct
        if v is None and pct is None:
            return
        core = self._safety_core()
        now, last_link, last_frame, last_cmd = self._safety_inputs()
        core.update(now, last_link, last_frame, last_cmd,
                    voltage=v, pct=pct,
                    lat=getattr(self, 'current_lat', None),
                    lon=getattr(self, 'current_lon', None),
                    fix_type=getattr(self, 'gps_fix', 0) or 0,
                    sats=getattr(self, 'gps_sats', 0) or 0,
                    eph=getattr(self, 'gps_eph', -1.0))
        if core.battery_fault and not self._batt_failsafe:
            self._batt_failsafe = True
            print("FAILSAFE BATERAI: thrust=0 (hold 3 s terpenuhi)")
        elif not core.battery_fault:
            self._batt_failsafe = False
            self._batt_low_since = 0.0

    def _check_geofence(self):
        g = self.geofence
        g.set_gps(self.gps_fix or 0, self.gps_sats or 0, self.gps_eph)
        if self.current_lat is None or self.current_lon is None:
            self._geofence_active = False
            self._log_geofence_status("UNKNOWN")
            return
        if not g.gps_ok:
            self._geofence_active = False
            self._log_geofence_status("UNKNOWN")
            return
        if self._geofence_origin is None:
            self._geofence_origin = (self.current_lat, self.current_lon)
            g.evaluate(0.0, 0.0)
            self._geofence_active = g.outside
            self._log_geofence_status(g.status)
            return
        ref_lat, ref_lon = self._geofence_origin
        dist, bearing = rc.distance_bearing(ref_lat, ref_lon, self.current_lat, self.current_lon)
        # ENU: x = east, y = north (bearing diukur dari utara ke timur)
        g.evaluate(dist * math.sin(bearing), dist * math.cos(bearing))
        self._geofence_active = g.outside
        self._log_geofence_status(g.status, dist)

    def _log_geofence_status(self, status, dist=None):
        if status == self._geofence_logged_status:
            return
        self._geofence_logged_status = status
        if status == "GEOFENCE":
            extra = f" ({dist:.1f} m dari origin)" if dist is not None else ""
            print(f"WARN GEOFENCE: di luar poligon arena{extra}; thrust=0")
        elif status == "UNKNOWN":
            print("WARN GEOFENCE: GPS tidak lolos gating; status UNKNOWN (nav vision tetap jalan)")
        elif status == "OK":
            print("GEOFENCE: di dalam arena")

    # ============================================================ telemetry
    def _update_telemetry(self):
        if not self.master:
            return
        try:
            msg = self.master.recv_match(blocking=False)
        except Exception:
            self._detach_master()
            return
        while msg:
            if self.forwarder:
                self.forwarder.downlink(msg)
            t = msg.get_type()
            if t == 'ATTITUDE':
                self.last_attitude_msg = msg
                if self.ekf:
                    dt = min(0.2, max(0.001, time.monotonic() - self.last_ekf_t))
                    self.last_ekf_t = time.monotonic()
                    self.ekf.predict(msg.yawspeed, dt)
                    self.ekf.update(msg.yaw)
                    self.current_yaw_rad = self.ekf.heading()
            elif t == 'GLOBAL_POSITION_INT':
                self.current_lat, self.current_lon = msg.lat / 1e7, msg.lon / 1e7
                self.gps_last_t = time.monotonic()
            elif t == 'HEARTBEAT':
                was_armed = getattr(self, 'armed', False)
                self.last_hb_rx = time.monotonic()
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if was_armed and not self.armed:
                    # Disarm dari RC/operator tidak boleh dilawan dengan auto-rearm.
                    # Disarm internal (estop/failsafe/cleanup) sudah men-set armed=False
                    # sebelum heartbeat berikutnya, jadi tidak masuk transisi ini.
                    if not getattr(self, '_manual_disarm_latched', False):
                        self._manual_disarm_latched = True
                        self._reset_offboard_prep()
                        print("WARN: disarm manual terdeteksi; OFFBOARD/arm tidak di-retry "
                              "sampai link putus-sambung ulang.")
                try: self.flight_mode = mavutil.mode_string_v10(msg)
                except Exception: self.flight_mode = str(msg.custom_mode)
            elif t == 'SYS_STATUS':
                # 65535 = UINT16_MAX / sentinel PX4 "tidak diketahui":
                # jangan dibaca 65.535 V. battery_remaining -1 juga sentinel.
                v_raw = getattr(msg, 'voltage_battery', 65535)
                if 0 < v_raw < 65535:
                    self.current_voltage = v_raw / 1000.0
                    self._volt_src = 'sys'
                elif getattr(self, '_volt_src', None) != 'bat':
                    self.current_voltage = None
                b = getattr(msg, 'battery_remaining', -1)
                if getattr(self, '_pct_src', None) != 'bat':
                    self.current_battery_pct = float(b) if 0 <= b <= 100 else None
            elif t == 'BATTERY_STATUS':
                cells = [c for c in (getattr(msg, 'voltages', None) or []) if 0 < c < 65535]
                if cells:
                    self.current_voltage = sum(cells) / 1000.0
                    self._volt_src = 'bat'
                elif getattr(self, '_volt_src', None) != 'sys':
                    self.current_voltage = None
                b = getattr(msg, 'battery_remaining', -1)
                if 0 <= b <= 100:
                    self.current_battery_pct = float(b)
                    self._pct_src = 'bat'
                elif getattr(self, '_pct_src', None) != 'sys':
                    self.current_battery_pct = None
            elif t == 'VFR_HUD':
                self.current_groundspeed = float(msg.groundspeed)
            elif t == 'COMMAND_ACK':
                self.last_ack = (int(msg.command), int(msg.result))
                acks = getattr(self, '_prep_acks', None)
                if acks is not None:
                    acks.append(self.last_ack)
            elif t == 'STATUSTEXT':
                text = str(getattr(msg, 'text', ''))
                self.last_statustext = text
                if text and text != getattr(self, '_last_statustext_logged', None):
                    self._last_statustext_logged = text
                    print(f"PX4 STATUSTEXT [{getattr(msg, 'severity', 0)}]: {text}")
                texts = getattr(self, '_prep_texts', None)
                if texts is not None and text:
                    texts.append(text)
                    del texts[:-10]
            elif t == 'GPS_RAW_INT':
                self.gps_fix, self.gps_sats = msg.fix_type, msg.satellites_visible
                eph_cm = getattr(msg, 'eph', 0)
                self.gps_eph = (eph_cm / 100.0) if eph_cm and eph_cm > 0 else None
            try:
                msg = self.master.recv_match(blocking=False)
            except Exception:
                self._detach_master()
                break

    def _publish_telemetry(self):
        now = time.monotonic()
        if now - self._last_telem_t < 0.2:
            return
        self._last_telem_t = now
        att = self.last_attitude_msg
        connected = self.master is not None
        self.current_nuc_signal_ms = (int((now - self.last_hb_rx) * 1000)
                                      if connected else None)
        data = {
            "state": self.current_state if connected else "DISCONNECTED",
            "yaw": None if self.current_yaw_rad is None else math.degrees(self.current_yaw_rad),
            "roll": None if att is None else math.degrees(att.roll),
            "pitch": None if att is None else math.degrees(att.pitch),
            "lat": self.current_lat, "lon": self.current_lon,
            "voltage": self.current_voltage, "battery_pct": self.current_battery_pct,
            "groundspeed": self.current_groundspeed,
            "gps_fix": self.gps_fix, "gps_sats": self.gps_sats,
            "geofence": self.geofence.status if self.geofence else "UNKNOWN",
            "gates_passed": int(getattr(self, 'gates_passed', 0)),
            "fsm_state": getattr(self, 'state', 'UNKNOWN') if connected else "DISCONNECTED",
            "mavlink": self.mav_link if connected else None,
            "armed": bool(self.armed) if connected else False,
            "mode": self.flight_mode if connected else None,
            "signal_ms": self.current_nuc_signal_ms,
        }
        if self.redis_client:
            self.redis_client.publish(self.config.TELEMETRY_CHANNEL,
                                      json.dumps({"type": "telemetry", "data": data}))

    # ============================================================ kamera
    def _cam_state(self):
        """Inisialisasi malas atribut kamera (objek uji bisa lewat __new__)."""
        if not hasattr(self, '_cap_lock'):
            self._cap_lock = threading.Lock()
        if not hasattr(self, '_cam_status_lock'):
            self._cam_status_lock = threading.Lock()
        if not hasattr(self, '_cam_ok'):
            self._cam_ok = False
        return self._cap_lock

    def _set_cam_ok(self, ok):
        """Status kamera thread-safe: dibaca _wait_ready, ditulis grabber/reopen."""
        self._cam_state()
        with self._cam_status_lock:
            self._cam_ok = bool(ok)
        if ok:
            self.staleness.mark_frame(True)

    def cam_ok(self):
        self._cam_state()
        with self._cam_status_lock:
            ok = self._cam_ok
        if not ok:
            st = getattr(self, 'staleness', None)
            if st is not None and st.is_fresh:
                return True
        return ok

    def _read_main(self):
        """Baca frame utama dengan lock singkat agar aman dari thread reopen."""
        lock = self._cam_state()
        with lock:
            cap = getattr(self, 'cap', None)
            if cap is None:
                return False, None
            try:
                ok, frame = cap.read()
            except Exception:
                ok, frame = False, None
        return ok, frame

    def _update_guide(self, now):
        """Perbarui frame lokal ALOS dari GPS + anchor start."""
        g = getattr(self, 'guide', None)
        if g is None:
            return
        lat, lon = getattr(self, 'current_lat', None), getattr(self, 'current_lon', None)
        yaw = getattr(self, 'current_yaw_rad', None)
        if lat is not None and lon is not None and yaw is not None:
            g.set_anchor(now, yaw, lat, lon)
        age = (time.monotonic() - self.gps_last_t) if getattr(self, 'gps_last_t', None) else 1e9
        g.update_position(lat, lon, age)
        g.advance_progress()

    # ============================================================ main run
    def _wait_ready(self):
        """Tunggu telemetri + kamera valid, dibatasi READY_TIMEOUT_S."""
        timeout = float(getattr(self.config, 'READY_TIMEOUT_S', 30.0))
        deadline = time.monotonic() + timeout
        while self.running and self.state == "READY":
            if self.master is not None:
                self._update_telemetry()
            self._publish_telemetry()
            if getattr(self, 'cap2', None) is not None:
                self._update_secondary()
            ret, frame_h = self._read_main()
            if ret:
                self.staleness.mark_frame(True)
                f = cv2.resize(frame_h, (self.processing_width, self.processing_height))
                self._set_cam_ok(True)
                dets = self._detect_objects(f, self.gate_model)
                counts = self._visualize(f, dets, None, None, None)
                self._stream_frame(f, "READY_WAIT", counts)
            else:
                self._set_cam_ok(False)
            telem_ok = self.master is not None and (time.monotonic() - self.last_hb_rx) <= 2.0
            cam_ok = self.cam_ok() and self.staleness is not None and self.staleness.is_fresh
            gf_ok = (not self.geofence.polygon_enu) or self.geofence.status == "OK"
            if telem_ok and cam_ok and gf_ok:
                return True
            if time.monotonic() > deadline:
                print(f"INFO: READY timeout {timeout:.0f} s "
                      f"(telem={telem_ok} cam={cam_ok} gf={gf_ok}); lanjut monitor.")
                return False
            time.sleep(0.05)
        return False

    def run(self):
        if not getattr(self, "vision_ok", True):
            print("FATAL: model visi gagal dimuat; menolak start navigasi.")
            self._cleanup()
            return
        self.running = True
        self._start_retry()
        if self.redis_client:
            self._cmd_thread = threading.Thread(target=self._ws_command_loop, daemon=True)
            self._cmd_thread.start()

        if self.master is not None and self.cap is not None:
            self.state = "READY"
            print("INFO: Pixhawk & kamera tersedia; persiapan OFFBOARD non-blocking.")
        else:
            self.state = "WAITING" if self.master is None else "READY"

        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()
        self.last_loop_t = time.time()
        try:
            while self.running:
                now = time.time()
                dt = max(0.001, now - self.last_loop_t)
                self.last_loop_t = now
                self._publish_telemetry()
                self._update_secondary()
                self._update_guide(now)
                inst_fps = 1.0 / max(dt, 0.001)
                self._fps = (self._fps * 0.8 + inst_fps * 0.2) if self._fps > 0 else inst_fps
                self._fps = min(60.0, self._fps)

                if self.cap is None:
                    self._set_cam_ok(False)
                    time.sleep(0.1)
                    continue
                ret, frame_high_res = self._read_main()
                self.staleness.mark_frame(ret)
                if not ret:
                    self._set_cam_ok(False)
                    self._main_read_fail += 1
                    if self._main_read_fail >= 30:
                        print("INFO: CAM 1 terputus; menunggu kamera.")
                        self._drop_main_camera()
                        self._main_read_fail = 0
                    time.sleep(0.1)
                    continue
                self._set_cam_ok(True)
                self._main_read_fail = 0
                if self.flip_camera:
                    frame_high_res = cv2.flip(frame_high_res, 1)
                frame = cv2.resize(frame_high_res, (self.processing_width, self.processing_height))

                if self.roi_top_y_cutoff > 0:
                    cv2.rectangle(frame, (0, 0), (self.processing_width, self.roi_top_y_cutoff), (0, 0, 0), -1)

                if not getattr(self.config, 'MISSION_ENABLED', False) and self.current_state != "VISION_NAV":
                    self._set_state_and_publish("VISION_NAV")

                thrust, lateral_thrust = 0.0, 0.0
                target_yaw = self.current_yaw_rad or 0.0
                print_status = self.current_state
                detections = {}
                best_gate = best_box = best_red_box = None
                gate_dist = box_dist = red_dist = float('inf')

                model = self.gate_model
                if "BOX" in self.current_state: model = self.box_model
                if "RED" in self.current_state: model = self.red_dock_model
                if "BLUE" in self.current_state: model = self.blue_box_model
                if ("RED" in self.current_state
                        and str(getattr(self.config, 'DOCK_DETECTOR', 'yolo')).lower() == 'hsv_blue'):
                    model = None
                detections = self._detect_objects(frame, model)

                # ---- state timeout / camera fault ----
                search_states = {"GATE_SEARCH", "APPROACH_BOX_SEARCH", "APPROACH_BLUE_BOX_SEARCH", "APPROACH_RED_BOX_SEARCH"}
                if getattr(self, 'staleness', None) is not None and self.staleness.fault:
                    thrust = 0.0
                    print_status = "CAM_FAULT"
                    self.staleness.clear_cache()
                    self.last_detections = {}
                elif (self.current_state in search_states and
                      time.time() - self.state_started_at >
                      getattr(self.config, 'SEARCH_TIMEOUT_S', 30.0)):
                    print(f"TIMEOUT state {self.current_state} → netral")
                    thrust = 0.0
                    print_status = "TIMEOUT"
                else:
                    (thrust, target_yaw, print_status, best_gate, best_box,
                     best_red_box, gate_dist, box_dist, red_dist) = self._run_fsm(
                        frame, detections, dt, now,
                        thrust, target_yaw, print_status,
                        best_gate, best_box, best_red_box,
                        gate_dist, box_dist, red_dist)

                if self.master is None:
                    thrust = 0.0
                    print_status = "WAITING"
                with self._cmd_lock:
                    self.cmd_thrust = thrust
                    self.cmd_yaw = target_yaw
                    self.cmd_status = print_status
                    self._last_cmd_t = time.monotonic()

                buoy_counts = self._visualize(frame, detections, best_gate, best_box, best_red_box)
                gate_err = None
                if best_gate and best_gate[0] is not best_gate[1]:
                    gate_err = int((best_gate[0]['cx'] + best_gate[1]['cx']) / 2.0 - self.image_center_x)
                self.ui_info = {
                    "state": self.current_state, "nav_status": print_status,
                    "gate_error": gate_err,
                    "gate_dist": None if gate_dist == float('inf') else round(gate_dist, 2),
                    "box_dist": None if box_dist == float('inf') else round(box_dist, 2),
                    "dock_dist": None if red_dist == float('inf') else round(red_dist, 2),
                    "blue_offset": None if not best_box else int(best_box['cx'] - self.image_center_x),
                    "yaw_deg": round(math.degrees(target_yaw), 1),
                    "thrust": round(thrust, 2), "fps": self._fps,
                }
                self._stream_frame(frame, print_status, buoy_counts)
                time.sleep(max(0.01, 1.0 / self.config.OFFBOARD_STREAM_RATE_HZ - (time.time() - now)))
        finally:
            self._cleanup()

    def _set_state_and_publish(self, state):
        if state != self.current_state:
            self.current_state = state
            self.state_started_at = time.time()
            now_t = time.time()
            g = getattr(self, 'guide', None)
            x = getattr(g, 'd', None) if g is not None else None
            y = getattr(g, 's', None) if g is not None else None
            yaw = getattr(self, 'current_yaw_rad', None)
            yaw_s = None if yaw is None else round(math.degrees(yaw), 1)
            extra = (f" t={now_t:.3f} x={None if x is None else round(x, 2)} "
                     f"y={None if y is None else round(y, 2)} yaw={yaw_s}")
            print(f"STATE -> {state}{extra}", flush=True)
            print(f"FSM_TRANS t={now_t:.3f} x={None if x is None else round(x, 2)} "
                  f"y={None if y is None else round(y, 2)} yaw={yaw_s} state={state}", flush=True)
            if self.redis_client:
                self.redis_client.publish(self.config.MISSION_CHANNEL,
                                          json.dumps({"type": "mission_update", "state_name": state}))

    FSM_STATE_IDS = {
        "VISION_NAV": 0, "GATE_SEARCH": 1, "APPROACH_BOX_SEARCH": 2,
        "APPROACH_BOX_ALIGN": 3, "RETREAT": 4, "APPROACH_BLUE_BOX_SEARCH": 5,
        "APPROACH_BLUE_BOX_ALIGN": 6, "APPROACH_RED_BOX_SEARCH": 7,
        "APPROACH_RED_BOX_ALIGN": 8, "RED_BOX_DOCKED": 9, "MISSION_COMPLETE": 10,
        "MRECOVER_REVERSE": 11,
    }
    FSM_ID_STATES = {v: k for k, v in FSM_STATE_IDS.items()}
    FSM_STATUS = {0: "VISION_NAV", 1: "GATE_SEARCH", 2: "GATE_TRACK",
                  3: "BUOY_TRACK", 4: "TIMEOUT", 5: "FINISHED"}

    def _run_fsm(self, frame, dets, dt, now, thrust, target_yaw, status,
                 gate, box, red_box, gate_dist, box_dist, red_dist):
        state_id = self.FSM_STATE_IDS.get(self.current_state, 0)
        core = self._mission_core()
        core._cfg.processing_height = float(getattr(self, 'processing_height', 360))
        core._c.state = state_id
        gate_single = False
        gate_err = 0.0
        box_offset = 0.0
        box_present = False
        box_conf = None
        guide = getattr(self, 'guide', None)

        if state_id == 0:
            gate, gate_dist = self._find_best_gate(dets)
            core.sync_gate_state(self._gate_passed, self._last_gate_pass_t,
                                 getattr(self, 'gates_passed', 0))
            if gate:
                self._gate_last_seen_t = now
                self._guide_timeout = False
                if gate[0] is gate[1]:
                    gate_single = True
                else:
                    gate_err = ((gate[0]['cx'] + gate[1]['cx']) / 2.0
                                - self.image_center_x)
            # Pasca-Gate10: minta transisi misi hanya dari posisi lokal dekat area misi;
            # count 8/9 diterima, count kecil tidak.
            if (getattr(self.config, 'MISSION_ENABLED', False) and guide is not None
                    and getattr(guide, 'enabled', False)
                    and not getattr(guide, 'post_gate10_entered', False)
                    and guide.near_gate10()):
                min_g = int(getattr(self.config, 'MISSION_GATE_MIN_PASSED', 8))
                req = 1 if getattr(self, 'gates_passed', 0) >= min_g else 2
                guide.enter_post_gate10()
                if hasattr(core, 'request_box'):
                    core.request_box(req)
        elif state_id in (2, 3):
            box = self._find_best_box(dets, self.config.GREEN_BOX_CLASS_ID)
            if box and not self._box_color_ok(frame, box, 'green'):
                box = None
            if box is None:
                box = self._detect_color_box(frame, 'green')
            if box:
                box_present = True
                box_conf = box.get('conf')
                box_dist = self._get_distance_to_box(
                    box, self.config.BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                box_offset = box['cx'] - self.image_center_x
        elif state_id in (5, 6):
            blue = dets if dets else self._detect_objects(frame, self.blue_box_model)
            box = self._find_best_box(blue, self.config.BLUE_BOX_CLASS_ID, True)
            if box and not self._box_color_ok(frame, box, 'blue'):
                box = None
            if box is None:
                box = self._detect_color_box(frame, 'blue')
            if box:
                box_present = True
                box_conf = box.get('conf')
                box_dist = self._get_distance_to_box(
                    box, self.config.BLUE_BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                box_offset = box['cx'] - self.image_center_x
        elif state_id in (7, 8):
            if guide is not None and getattr(guide, 'mission_route', False):
                guide.skip_to_dock()
            if str(getattr(self.config, 'DOCK_DETECTOR', 'yolo')).lower() == 'hsv_blue':
                red_box = self._detect_dock_blue(frame)
                if red_box:
                    box_present = True
                    box_conf = red_box.get('conf')
                    red_dist = float(red_box.get('distance', float('inf')))
                    box_offset = red_box['cx'] - self.image_center_x
            else:
                red_box = self._find_best_box(dets, self.config.RED_BOX_CLASS_ID, True)
                if red_box:
                    box_present = True
                    box_conf = red_box.get('conf')
                    red_dist = self._get_distance_to_box(
                        red_box, self.config.RED_BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                    box_offset = red_box['cx'] - self.image_center_x
        self._last_box_conf = box_conf

        # FSM box search hanya butuh ada/tidak; jarak inf tetap dianggap ada.
        box_in = box_dist
        if box_present and not (box_dist == box_dist) or (box_present and math.isinf(box_dist)):
            box_in = 1e6
        red_in = red_dist
        if red_box and (math.isinf(red_in) or red_in != red_in):
            red_in = 1e6
        # Rust hanya menambah satu dt ke current_yaw; kalau base-nya yaw aktual
        # tiap loop, setpoint search cuma berputar ~1 deg/frame. Pakai setpoint
        # sebelumnya selama masih search, clamp anti-windup +-30 deg dari yaw aktual.
        search_statuses = ("GATE_SEARCH", "BUOY_TRACK", "APPROACH_BOX_SEARCH",
                           "APPROACH_BLUE_BOX_SEARCH", "APPROACH_RED_BOX_SEARCH")
        actual_yaw = target_yaw
        base_yaw = actual_yaw
        max_off = float(getattr(self.config, 'SEARCH_WINDUP_MAX_RAD', 0.5235988))
        if (getattr(self, '_search_status_prev', None) in search_statuses
                and getattr(self, '_search_yaw_sp', None) is not None):
            base_yaw = self._search_yaw_sp
            off = self._normalize_angle(base_yaw - actual_yaw)
            if off > max_off:
                base_yaw = self._normalize_angle(actual_yaw + max_off)
            elif off < -max_off:
                base_yaw = self._normalize_angle(actual_yaw - max_off)
        try:
            st, thrust, target_yaw, st_code, photo = core.step(
                gate_dist if gate else float('inf'), gate_err, gate_single,
                box_in if box_present else float('inf'), box_offset,
                red_in if red_box else float('inf'), now, dt, base_yaw)
        except Exception as e:
            print(f"ERROR: MissionCore gagal: {e}; thrust=0")
            return 0.0, 0.0, "RUST_FAULT", gate, box, red_box, gate_dist, box_dist, red_dist
        if not (math.isfinite(thrust) and math.isfinite(target_yaw)):
            print("ERROR: MissionCore output non-finite; thrust=0")
            return 0.0, 0.0, "RUST_FAULT", gate, box, red_box, gate_dist, box_dist, red_dist
        self._gate_passed = core.gate_passed
        self._last_gate_pass_t = core.last_gate_pass_t
        self.gates_passed = core.gates_passed
        new_state = self.FSM_ID_STATES.get(st, self.current_state)
        if new_state != self.current_state:
            self._set_state_and_publish(new_state)
        if photo == 1:
            self._request_photo(frame, "green", box_conf)
        elif photo == 2:
            self._request_photo(frame, "blue", box_conf)
        if st == 10:
            status = "FINISHED"
        elif st == 0:
            status = self.FSM_STATUS.get(st_code, "VISION_NAV")
        else:
            status = new_state

        # Opsi 2a: ALOS memandu saat target visual tidak ada (bukan saat handover).
        # Code 3 = fallback timeout -> biarkan GATE_SEARCH Rust (SEARCH_THRUST=0.1).
        guide_override = None
        buoys_visible = bool(dets.get(self.config.RED_BALL_CLASS_ID))
        buoys_visible = buoys_visible or bool(dets.get(self.config.GREEN_BALL_CLASS_ID))
        if guide is not None and getattr(guide, 'enabled', False) and not getattr(self, '_guide_timeout', False):
            gcfg = getattr(guide, 'cfg', {}) or {}
            if (state_id == 0 and not gate and st == 0 and not buoys_visible
                    and gcfg.get('gate_guide_enabled', False)):
                last_seen = getattr(self, '_gate_last_seen_t', None)
                lost_s = 0.0 if last_seen is None else max(0.0, now - last_seen)
                res = guide.step(actual_yaw, dt, now, lost_s)
                if res is not None:
                    if res.get('code') == 3:
                        self._guide_timeout = True
                    elif res.get('code') in (1, 2, 4):
                        guide_override = res
                        status = ("GUIDE_LOCAL" if res.get('code') == 1 else
                                  "GUIDE_FALLBACK" if res.get('code') == 2 else "GUIDE_DONE")
                        self._dbg_gate(f"guide code={res.get('code')} tag={res.get('tag')} "
                                       f"tgt={res.get('target')} s={guide.s:.2f} d={guide.d:.2f} "
                                       f"yaw={math.degrees(actual_yaw):.1f} cmd={math.degrees(res.get('yaw', 0.0)):.1f}")
            elif state_id in (2, 5, 7) and not box_present and ((state_id != 7) or not red_box):
                if not getattr(guide, 'mission_route', False):
                    guide.enter_post_gate10()
                res = guide.step(actual_yaw, dt, now, 0.0)
                if res is not None:
                    if res.get('code') == 3:
                        self._guide_timeout = True
                    elif res.get('code') in (1, 2, 4):
                        guide_override = res
                        status = ("GUIDE_LOCAL" if res.get('code') == 1 else
                                  "GUIDE_FALLBACK" if res.get('code') == 2 else "GUIDE_DONE")
                        self._dbg_gate(f"guide mission code={res.get('code')} tag={res.get('tag')} "
                                       f"tgt={res.get('target')} s={guide.s:.2f} d={guide.d:.2f} "
                                       f"yaw={math.degrees(actual_yaw):.1f} cmd={math.degrees(res.get('yaw', 0.0)):.1f}")
        if guide_override is not None:
            thrust = float(guide_override.get('thrust', thrust))
            target_yaw = float(guide_override.get('yaw', target_yaw))
            if not (math.isfinite(thrust) and math.isfinite(target_yaw)):
                thrust, target_yaw = 0.0, actual_yaw
                status = "RUST_FAULT"
        if status in search_statuses:
            # clamp akhir ke +-30 deg dari yaw aktual (anti-windup)
            off = self._normalize_angle(target_yaw - actual_yaw)
            if off > max_off:
                target_yaw = self._normalize_angle(actual_yaw + max_off)
            elif off < -max_off:
                target_yaw = self._normalize_angle(actual_yaw - max_off)
            self._search_yaw_sp = target_yaw
        else:
            self._search_yaw_sp = None
        self._search_status_prev = status
        return thrust, target_yaw, status, gate, box, red_box, gate_dist, box_dist, red_dist

    # ============================================================ vision
    def _request_photo(self, frame, kind, box_conf=None):
        if getattr(self, 'photo_thread', None) and self.photo_thread.is_alive():
            return
        if frame is None:
            return
        f = frame.copy()
        sec = getattr(self, 'secondary_frame_full', None)
        if sec is not None:
            try:
                sec = sec.copy()
            except Exception:
                sec = None
        now_ts = time.time()
        ts_iso = datetime.datetime.utcnow().isoformat() + "Z"
        meta = {"timestamp": now_ts, "ts_utc": ts_iso,
                "lat": self.current_lat, "lon": self.current_lon,
                "hdg": None if self.current_yaw_rad is None else math.degrees(self.current_yaw_rad),
                "sog": getattr(self, 'current_groundspeed', None),
                "box_conf": None if box_conf is None else float(box_conf),
                "kind": kind}
        self.photo_thread = threading.Thread(
            target=self._photo_worker, args=(f, sec, meta, kind), daemon=True)
        self.photo_thread.start()

    def _save_capture_file(self, frame, prefix, cam_source, meta, ts_tag):
        os.makedirs(self.config.CAPTURES_DIR, exist_ok=True)
        row = dict(meta)
        row.update({"cam_source": cam_source, "timestamp": meta.get("timestamp"),
                    "lat": meta.get("lat"), "lon": meta.get("lon"),
                    "hdg": meta.get("hdg"), "sog": meta.get("sog"),
                    "box_conf": meta.get("box_conf")})
        name = os.path.join(self.config.CAPTURES_DIR, f"{prefix}_{cam_source}_{ts_tag}.jpg")
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if not ok:
            return None, None, None
        with open(name, 'wb') as fp:
            fp.write(buf.tobytes())
        with open(name.replace('.jpg', '.json'), 'w') as fp:
            json.dump(row, fp)
        return name, base64.b64encode(buf.tobytes()).decode(), row

    def _photo_worker(self, frame, secondary, meta, kind):
        if frame is None:
            return
        try:
            ts_tag = int(meta.get('timestamp', time.time()) * 1000)
            prefix = 'surface' if kind == 'green' else 'underwater'
            name1, b64_1, row1 = self._save_capture_file(frame, prefix, 'cam1', meta, ts_tag)
            if name1:
                print(f"Foto tersimpan: {name1}")
            cap = getattr(self, 'capture_payload', None)
            if cap is None:
                cap = self.capture_payload = {}
            if b64_1:
                cap[f"{prefix}_capture"] = b64_1
                cap[f"{prefix}_capture_meta"] = row1
            if secondary is not None:
                ts_sec = getattr(self, 'secondary_ts', 0.0) or 0.0
                fresh = (ts_sec > 0.0 and (time.monotonic() - ts_sec) <= 1.0)
                if fresh:
                    name2, b64_2, row2 = self._save_capture_file(
                        secondary, prefix, 'cam2', meta, ts_tag)
                    if name2:
                        print(f"Foto tersimpan: {name2}")
                        cap[f"{prefix}_capture_cam2"] = b64_2
                        cap[f"{prefix}_capture_cam2_meta"] = row2
        except Exception as e:
            print(f"Gagal simpan foto: {e}")

    def _box_color_ok(self, frame, box, kind):
        try:
            x1, y1, x2, y2 = box['box']
            x1 = max(0, min(frame.shape[1] - 1, int(x1)))
            x2 = max(0, min(frame.shape[1] - 1, int(x2)))
            y1 = max(0, min(frame.shape[0] - 1, int(y1)))
            y2 = max(0, min(frame.shape[0] - 1, int(y2)))
            if x2 - x1 < 3 or y2 - y1 < 3:
                return False
            hsv = cv2.cvtColor(frame[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
            h = float(np.median(hsv[:, :, 0]))
            s = float(np.median(hsv[:, :, 1]))
            return (40.0 <= h <= 90.0 and s > 50.0) if kind == 'green' else (90.0 <= h <= 140.0 and s > 50.0)
        except Exception:
            return False

    def _detect_color_box(self, frame, kind):
        """Fallback domain-sim: deteksi kotak hijau/biru dengan HSV."""
        try:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            if kind == 'green':
                mask = cv2.inRange(hsv, (40, 70, 25), (90, 255, 255))
            else:
                mask = cv2.inRange(hsv, (90, 150, 30), (140, 255, 190))
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            best = None
            for c in contours:
                area = cv2.contourArea(c)
                if area < 180:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if w < 8 or h < 6:
                    continue
                if y + h >= frame.shape[0] - 2:
                    continue
                rect_area = max(1.0, float(w * h))
                if area / rect_area < 0.35:
                    continue
                if best is None or area > best[0]:
                    best = (area, x, y, w, h)
            if best is None:
                return None
            area, x, y, w, h = best
            return {'cx': int(x + w / 2), 'cy': int(y + h / 2),
                    'box': (int(x), int(y), int(x + w), int(y + h)),
                    'area': int(area), 'conf': None}
        except Exception:
            return None

    def _detect_dock_blue(self, frame):
        """Fallback docking HSV untuk 3 bola biru (sementara, bukan YOLO lomba)."""
        try:
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            mask = cv2.inRange(hsv, (100, 150, 190), (130, 255, 255))
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            blobs = []
            for c in contours:
                area = cv2.contourArea(c)
                if area < 20:
                    continue
                x, y, w, h = cv2.boundingRect(c)
                if w < 3 or h < 3:
                    continue
                blobs.append({'cx': int(x + w / 2), 'cy': int(y + h / 2),
                              'box': (int(x), int(y), int(x + w), int(y + h)),
                              'area': int(area), 'w': int(w), 'h': int(h),
                              'conf': 1.0})
            if not blobs:
                return None
            mode = str(getattr(self.config, 'DOCK_MODE', 'box')).lower()
            if mode == 'balls':
                # pilih maksimal 3 blob terbesar yang berdekatan (deretan 3 bola)
                # Bola bisa sangat besar saat kontak; kotak biru umumnya satu blob
                # persegi panjang, jadi syarat utama = minimal 2 blob bulat.
                blobs = [b for b in blobs
                         if 0.45 <= (b['w'] / max(1.0, float(b['h']))) <= 2.2]
                if len(blobs) < 2:
                    return None
                blobs.sort(key=lambda b: b['area'], reverse=True)
                anchors = blobs[:3]
                xs1 = min(b['box'][0] for b in anchors)
                ys1 = min(b['box'][1] for b in anchors)
                xs2 = max(b['box'][2] for b in anchors)
                ys2 = max(b['box'][3] for b in anchors)
                w = max(1, xs2 - xs1); h = max(1, ys2 - ys1)
                diam_px = max(1.0, sum((b['w'] + b['h']) / 2.0 for b in anchors) / len(anchors))
                dist = rc.estimate_distance(diam_px, float(getattr(
                    self.config, 'DOCK_BALL_DIAMETER_M', 0.2)), self.config.FOCAL_LENGTH_PX)
                return {'cx': int((xs1 + xs2) / 2), 'cy': int((ys1 + ys2) / 2),
                        'box': (int(xs1), int(ys1), int(xs2), int(ys2)),
                        'area': int(w * h), 'conf': 1.0, 'distance': dist,
                        'n_balls': len(anchors)}
            b = max(blobs, key=lambda z: z['area'])
            dist = rc.estimate_distance(float(b['w']), float(getattr(
                self.config, 'DOCK_BALL_DIAMETER_M', 0.2)), self.config.FOCAL_LENGTH_PX)
            return {'cx': b['cx'], 'cy': b['cy'], 'box': b['box'], 'area': b['area'],
                    'conf': 1.0, 'distance': dist}
        except Exception:
            return None

    def _detect_objects(self, frame, model):
        self.frame_counter += 1
        if self.frame_counter % (self.config.YOLO_FRAME_SKIP + 1) != 0:
            return self.staleness.get_cache()
        if not model:
            return {}
        results = model(frame, imgsz=self.config.YOLO_INFERENCE_SIZE, conf=self.config.YOLO_CONF)
        raw = []
        for r in results:
            for b in r.boxes:
                cls = int(b.cls[0])
                x1, y1, x2, y2 = map(int, b.xyxy[0])
                w, h = x2 - x1, y2 - y1
                if w < 2 or h < 2 or not (self.config.BOX_ASPECT_MIN <= w / h <= self.config.BOX_ASPECT_MAX):
                    continue
                raw.append(((x1 + x2) / 2.0, (y1 + y2) / 2.0, float(w), float(h),
                            float(b.conf[0]), cls))
        tracker = getattr(self, '_tracker_core', None)
        if tracker is None:
            tracker = rc.Tracker(
                confirm_frames=int(getattr(self.config, 'DETECTION_CONFIRM_FRAMES', 2)),
                max_missed=int(getattr(self.config, 'DETECTION_HOLD_FRAMES', 3)))
            self._tracker_core = tracker
        detections = {}
        for t in tracker.update(raw):
            x1 = int(t['cx'] - t['w'] / 2.0); y1 = int(t['cy'] - t['h'] / 2.0)
            x2 = int(t['cx'] + t['w'] / 2.0); y2 = int(t['cy'] + t['h'] / 2.0)
            detections.setdefault(t['cls'], []).append(
                {'cx': int(t['cx']), 'cy': int(t['cy']),
                 'box': (x1, y1, x2, y2), 'area': int(t['w'] * t['h']),
                 'conf': t['conf']})
        if not detections and self._det_hold < self.config.DETECTION_HOLD_FRAMES:
            self._det_hold += 1
            return self.staleness.get_cache()
        self._det_hold = 0
        self.last_detections = detections
        self.staleness.set_cache(detections)
        return detections

    def _dbg_gate(self, msg):
        if getattr(self, '_gate_dbg', None) is None:
            self._gate_dbg = bool(os.environ.get('ASV_DEBUG_GATE'))
        if self._gate_dbg:
            print(f"DBG t={time.time():.3f} {msg}", flush=True)

    @staticmethod
    def _nearest_box(boxes, ref, max_d):
        # Kotak duplikat kecil (pantulan) sering muncul di dekat posisi lama;
        # ambil kandidat terbesar dalam radius supaya pelampung dekat gate
        # yang membesar cepat tetap terlacak.
        best, best_key = None, None
        if not ref:
            return None
        for b in boxes:
            d = math.hypot(b['cx'] - ref['cx'], b['cy'] - ref['cy'])
            if d <= max_d:
                key = (b['area'], -d)
                if best is None or key > best_key:
                    best, best_key = b, key
        return best

    def _synthetic_gate_pair(self, reds, greens, track, sep_est):
        """Pasangan sintetis dari satu pelampung dominan baru.

        Pelampung sisi lain diproyeksikan pada sisi polaritas Track A/B
        dengan sep terakhir, sehingga kemudi tetap mengarah ke tengah gate
        saat salah satu pelampung terpotong/terhalau haluan.
        """
        old_boxes = (track.get('r'), track.get('g'))
        cand = [(b, 'r') for b in reds] + [(b, 'g') for b in greens]
        qualified = []
        for b, color in cand:
            ref = track.get('r') if color == 'r' else track.get('g')
            ref_area = ref.get('area', 0) if isinstance(ref, dict) else 0
            near = any(ob is not None and
                       math.hypot(b['cx'] - ob['cx'], b['cy'] - ob['cy']) <= 120.0
                       for ob in old_boxes)
            min_area = max(400.0, (1.5 if near else 0.5) * ref_area)
            if b['area'] >= min_area:
                qualified.append((b, color))
        if not qualified:
            return None
        b, color = max(qualified, key=lambda c: c[0]['area'])
        h = max(1.0, b['box'][3] - b['box'][1])
        sep_est = max(80.0, min(800.0, 8.0 * h))
        synth = self._synthetic_pair(b, color, sep_est)
        if synth is None:
            return None
        spair, sdist = synth
        return spair, sdist, sep_est, b, color

    def _synthetic_pair(self, b, color, sep_est):
        green_left = str(getattr(self.config, 'TRACK', 'B')).strip().upper() != 'A'
        if color == 'r':
            gcx = b['cx'] - sep_est if green_left else b['cx'] + sep_est
            gb = dict(b); gb['cx'] = int(round(gcx))
            pair = (b, gb)
        else:
            rcx = b['cx'] + sep_est if green_left else b['cx'] - sep_est
            rb = dict(b); rb['cx'] = int(round(rcx))
            pair = (rb, b)
        try:
            sdist = rc.estimate_distance(
                sep_est, self.config.GATE_WIDTH_METERS,
                self.config.FOCAL_LENGTH_PX)
        except Exception:
            return None
        if not math.isfinite(sdist) or sdist <= 0.0:
            return None
        return pair, sdist

    def _find_best_gate(self, dets):
        reds = [b for b in dets.get(self.config.RED_BALL_CLASS_ID, [])
                if b['area'] >= self.config.MIN_BUOY_AREA_PX]
        greens = [b for b in dets.get(self.config.GREEN_BALL_CLASS_ID, [])
                  if b['area'] >= self.config.MIN_BUOY_AREA_PX]
        core = self._mission_core()
        core._cfg.processing_height = float(getattr(self, 'processing_height', 360))
        core.sync_gate_state(getattr(self, '_gate_passed', False),
                             getattr(self, '_last_gate_pass_t', 0.0),
                             getattr(self, 'gates_passed', 0))
        now = time.time()
        guide = getattr(self, 'guide', None)
        if (guide is not None and getattr(guide, 'enabled', False)
                and getattr(guide, 'anchor_lat', None) is not None):
            yaw_now = getattr(self, 'current_yaw_rad', None)
            if yaw_now is None:
                yaw_now = 0.0
            # Jangan tolak gate dekat saat sedang menikung: heading segmen
            # corner memang masih jauh dari haluan kapal. Anti cross-lock tetap
            # aktif di leg lurus (queue kosong).
            gcfg = getattr(guide, 'cfg', {}) or {}
            if (gcfg.get('gate_guide_enabled', False)
                    and gcfg.get('heading_cone_enabled', False)
                    and not getattr(guide, 'corner_queue', None)
                    and not guide.heading_cone_ok(yaw_now, guide.leg_heading_for())):
                self._dbg_gate(f"cone reject gate psi={math.degrees(guide.leg_heading_for()):.1f} "
                               f"yaw={math.degrees(yaw_now):.1f} s={getattr(guide, 's', 0.0):.2f} "
                               f"d={getattr(guide, 'd', 0.0):.2f}")
                return None, float('inf')
        track = getattr(self, '_gate_track', None)
        if (track is not None and not track.get('passed')
                and now - track['t'] < 0.8
                and track['dist'] < 8.0):
            # kunci temporal: hanya pasangan di sekitar gate yang sedang dilacak
            rsel = self._nearest_box(reds, track['r'], 160.0)
            gsel = self._nearest_box(greens, track['g'], 160.0)
            if rsel is not None and gsel is not None:
                reds_feed, greens_feed = [rsel], [gsel]
            else:
                reds_feed, greens_feed = reds, greens
        else:
            reds_feed, greens_feed = reds, greens
        ok, ri, gi, single, dist = core.gate_select(reds_feed, greens_feed, now)
        # Gerbang berikutnya bisa langsung terlihat di zona pass setelah coast
        # gerbang lama (jarak antar gerbang 2.7-3.5 m). Kalau jarak pasangan baru
        # lebih jauh dari track lama dan cooldown lewat, itu gerbang baru: buka
        # latch lalu evaluasi ulang supaya tetap dihitung.
        cool_s = float(getattr(self.config, 'GATE_PASS_COOLDOWN_S', 1.2))
        old_tr = getattr(self, '_gate_track', None)
        if (ok and not single and self._gate_passed and old_tr is not None
                and now - self._last_gate_pass_t >= cool_s):
            new_sep = abs(reds_feed[ri]['cx'] - greens_feed[gi]['cx'])
            pass_sep = float(getattr(self, '_last_pass_sep', 0.0) or 0.0)
            pass_dist = float(getattr(self, '_last_pass_dist', 0.0) or 0.0)
            old_sep = abs(old_tr['pair'][0]['cx'] - old_tr['pair'][1]['cx'])
            gap = (now - old_tr['t']) > 0.3
            new_gate = (dist > pass_dist + 0.2 or
                        (pass_sep > 0.0 and new_sep < pass_sep - 20.0) or
                        (gap and old_sep > 0.0 and new_sep < old_sep - 40.0) or
                        bool(old_tr.get('synthetic')))
            if new_gate:
                self._gate_passed = False
                core.sync_gate_state(False, self._last_gate_pass_t, self.gates_passed)
                ok, ri, gi, single, dist = core.gate_select(reds_feed, greens_feed, now)
        prev_gates = self.gates_passed
        self._gate_passed = core.gate_passed
        self._last_gate_pass_t = core.last_gate_pass_t
        self.gates_passed = core.gates_passed
        if self.gates_passed != prev_gates:
            if ok and not single:
                self._last_pass_sep = abs(reds_feed[ri]['cx'] - greens_feed[gi]['cx'])
                self._last_pass_dist = dist
            print(f"GATE PASS #{self.gates_passed}", flush=True)
        self._single_count = core.single_count
        self._single_buoy = bool(single)
        # Coast: palang gerbang dekat sering tersisa satu pelampung; jangan
        # langsung spin BUOY_TRACK sebelum haluan melewati garis gerbang.
        if not ok or single:
            age = (now - track['t']) if track is not None else 1e9
            if (track is not None
                    and ((track.get('passed') and track['dist'] < 2.5 and age < 3.0)
                         or (not track.get('passed') and track['dist'] < 8.0 and age < 0.8))):
                sep_est = abs(track['pair'][0]['cx'] - track['pair'][1]['cx'])
                synth = self._synthetic_gate_pair(reds, greens, track, sep_est)
                if synth is not None:
                    spair, sdist, s_sep, sb, scol = synth
                    self._dbg_gate(f"synth c=({(spair[0]['cx']+spair[1]['cx'])//2}) sep={s_sep:.0f} dist={sdist:.1f} n={self.gates_passed} passed={int(self._gate_passed)}")
                    return spair, sdist
            if (track is not None and track.get('passed')
                    and track['dist'] < 2.5
                    and now - track['t'] < 1.6):
                self._dbg_gate(f"coast td={track['dist']:.2f} ok={int(ok)} single={int(single)} r={len(reds)} g={len(greens)} n={self.gates_passed} passed={int(self._gate_passed)}")
                return track['pair'], track['dist']
            if not single:
                self._single_candidate = None
                self._single_buoy = False
                if not reds and not greens:
                    self._single_count = 0
            if not ok:
                self._dbg_gate(f"none r={len(reds)} g={len(greens)} single={int(single)} n={self.gates_passed} passed={int(self._gate_passed)}")
                return None, float('inf')
            # Satu pelampung stabil: arahkan ke tengah gate dengan
            # memproyeksikan pasangan sisi polaritas, bukan spin buta.
            if reds and not greens:
                b, color = reds[0], 'r'
            elif greens and not reds:
                b, color = greens[0], 'g'
            else:
                b = reds_feed[0] if reds_feed else greens_feed[0]
                color = 'r' if reds_feed else 'g'
            self._single_candidate = (b['cx'] // 20, b['cy'] // 20, b['area'] // 100)
            h = max(1.0, b['box'][3] - b['box'][1])
            sep_est = max(80.0, min(600.0, 8.0 * h))
            synth = self._synthetic_pair(b, color, sep_est)
            if synth is not None:
                spair, sdist = synth
                ctr_cx = (spair[0]['cx'] + spair[1]['cx']) / 2.0
                img_cx = float(getattr(self, 'image_center_x', 320.0))
                # Jangan ikuti proyeksi yang ekstrem ke tepi: buoy tunggal bisa
                # salah warna/gerbang jauh dan menarik kapal berputar menjauh.
                if abs(ctr_cx - img_cx) <= 180.0:
                    # Satu pelampung di tepi + proyeksi pasangan tepat di tengah
                    # = kapal sedang melewati mulut gate; hitung sekali saja.
                    spd = getattr(self, 'current_groundspeed', None)
                    if (not self._gate_passed and sdist <= 1.2
                            and abs(ctr_cx - img_cx) <= 60.0
                            and (spd is None or spd >= 0.3)
                            and now - self._last_gate_pass_t >= cool_s):
                        self._gate_passed = True
                        self._last_gate_pass_t = now
                        self.gates_passed = int(getattr(self, 'gates_passed', 0)) + 1
                        self._last_pass_sep = float(sep_est)
                        self._last_pass_dist = float(sdist)
                        core.sync_gate_state(True, now, self.gates_passed)
                        print(f"GATE PASS #{self.gates_passed}", flush=True)
                    self._gate_track = {'pair': spair, 'r': spair[0], 'g': spair[1],
                                        't': now, 'dist': sdist, 'synthetic': True,
                                        'passed': bool(self._gate_passed)}
                    self._dbg_gate(f"single->synth {color} c=({(spair[0]['cx']+spair[1]['cx'])//2}) sep={sep_est:.0f} d={sdist:.2f} n={self.gates_passed} passed={int(self._gate_passed)}")
                    return spair, sdist
            self._dbg_gate(f"single cx={b['cx']} cy={b['cy']} size={b['box'][2]-b['box'][0]}x{b['box'][3]-b['box'][1]} n={self.gates_passed} passed={int(self._gate_passed)}")
            return (b, b), dist
        pair = (reds_feed[ri], greens_feed[gi])
        max_dist = getattr(self.config, 'GATE_MAX_LOCK_DIST_M', 9.5)
        if dist > max_dist:
            self._dbg_gate(f"toofar dist={dist:.2f} sep={abs(pair[0]['cx']-pair[1]['cx'])} n={self.gates_passed}")
            return None, float('inf')
        self._gate_track = {'pair': pair, 'r': pair[0], 'g': pair[1],
                            't': now, 'dist': dist,
                            'passed': bool(self._gate_passed)}
        sep=abs(pair[0]['cx']-pair[1]['cx'])
        self._dbg_gate(f"pair r=({pair[0]['cx']},{pair[0]['cy']},{pair[0]['box'][2]-pair[0]['box'][0]}x{pair[0]['box'][3]-pair[0]['box'][1]}) g=({pair[1]['cx']},{pair[1]['cy']},{pair[1]['box'][2]-pair[1]['box'][0]}x{pair[1]['box'][3]-pair[1]['box'][1]}) sep={sep} dist={dist:.2f} trk={int(bool(track))} n={self.gates_passed} passed={int(self._gate_passed)}")
        return pair, dist

    def _calculate_yaw_error(self, best_obj, distance_m, lateral_offset_m=0.0):
        if not best_obj or distance_m < 0.1:
            return 0.0
        if isinstance(best_obj, (list, tuple)) and best_obj[0] is best_obj[1]:
            target_x = best_obj[0]['cx']
            distance_m = 10.0
        elif isinstance(best_obj, (list, tuple)):
            target_x = (best_obj[0]['cx'] + best_obj[1]['cx']) / 2.0
        else:
            target_x = best_obj['cx']
        if lateral_offset_m:
            target_x += (lateral_offset_m * self.config.FOCAL_LENGTH_PX) / distance_m
        try:
            return rc.yaw_correction(target_x, self.image_center_x, distance_m,
                                     self.config.FOCAL_LENGTH_PX)
        except rc.NonFiniteInput:
            print("WARN: yaw_correction input non-finite; error=0")
            return 0.0

    def _find_best_box(self, dets, cls, use_roi=False):
        boxes = [b for b in dets.get(cls, []) if (not use_roi or b['cy'] >= self.roi_top_y_cutoff)]
        return max(boxes, key=lambda b: b['area']) if boxes else None

    def _get_distance_to_box(self, box, w, f):
        try:
            return rc.estimate_distance(box['box'][2] - box['box'][0], w, f)
        except rc.NonFiniteInput:
            return float('inf')

    def _normalize_angle(self, a):
        try:
            return rc.normalize_angle(a)
        except rc.NonFiniteInput:
            print("WARN: normalize_angle input non-finite; pakai 0.0")
            return 0.0

    def _visualize(self, frame, dets, gate, box, red):
        for cls, items in dets.items():
            color = (0, 0, 255) if cls == self.config.RED_BALL_CLASS_ID else \
                    (0, 255, 0) if cls == self.config.GREEN_BALL_CLASS_ID else (0, 200, 200)
            for item in items:
                x1, y1, x2, y2 = item['box']
                cv2.rectangle(frame, (x1, y1), (x2, y2), color, 1)
        if gate and gate[0] is not gate[1]:
            r, g = gate
            cv2.line(frame, (r['cx'], r['cy']), (g['cx'], g['cy']), (255, 255, 0), 2)
            cv2.circle(frame, ((r['cx'] + g['cx']) // 2, (r['cy'] + g['cy']) // 2), 4, (255, 255, 0), -1)
        return {"red": len(dets.get(self.config.RED_BALL_CLASS_ID, [])),
                "green": len(dets.get(self.config.GREEN_BALL_CLASS_ID, []))}

    def _stream_frame(self, frame, status, counts=None):
        """Encoding JPEG hanya saat ada subscriber, maksimal ~15 FPS.

        Tanpa subscriber, tidak ada encode sama sekali -> CPU loop visi aman
        untuk thread kontrol 30 Hz.
        """
        if not self.redis_client:
            return
        if not self.redis_client.subs:
            self._last_stream_t = 0.0
            return
        hz = min(15.0, float(getattr(self.config, 'VIDEO_HZ', 15)))
        now = time.monotonic()
        if self._last_stream_t and (now - self._last_stream_t) < (1.0 / hz):
            return
        self._last_stream_t = now
        info = {"state": self.current_state, "nav_status": status}
        if self.ui_info:
            info.update(self.ui_info)
        quality = int(getattr(self.config, 'STREAM_JPEG_QUALITY', 45))
        _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
        secondary_b64 = None
        if self.secondary_frame is not None:
            _, sbuf = cv2.imencode('.jpg', self.secondary_frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
            secondary_b64 = base64.b64encode(sbuf).decode()
        payload = {
            "type": "vision_update",
            "frame_base64": base64.b64encode(buf).decode(),
            "secondary_base64": secondary_b64,
            "buoy_counts": counts, "info": info,
        }
        for k, v in (getattr(self, 'capture_payload', {}) or {}).items():
            payload[k] = v
        self.redis_client.publish(self.config.VISION_CHANNEL, json.dumps(payload))

    def _start_mav_forwarder(self):
        if self.forwarder:
            try: self.forwarder.stop()
            except Exception: pass
            self.forwarder = None
        if self.master and self.config.GCS_FORWARD:
            self.forwarder = mav_mod.MavlinkForwarder(
                self.master, self.config.GCS_IP, self.config.GCS_PORT,
                self._mav_write_lock, allowed_ip=self.config.GCS_IP)
            self.forwarder.start()
            print(f"MAVLink Forwarder UDP -> {self.config.GCS_IP}:{self.config.GCS_PORT}")

    def _ws_command_loop(self):
        """Konsumsi command ber-token dari bus (web.py sudah memvalidasi token)."""
        sub = self.redis_client.pubsub() if self.redis_client else None
        if sub is None:
            return
        while self.running:
            msg = sub.get_message(0.25)
            if not msg:
                continue
            try:
                payload = json.loads(msg.get("data", "") or "{}")
            except Exception:
                continue
            if not isinstance(payload, dict):
                continue
            cmd = payload.get("cmd")
            if cmd == "set_origin":
                lat, lon = payload.get("lat"), payload.get("lon")
                if lat is not None and lon is not None and self.geofence.gps_ok:
                    self._geofence_origin = (float(lat), float(lon))
                    self.geofence.evaluate(0.0, 0.0)
                    print(f"Origin geofence di-set operator: {lat}, {lon}")
            elif cmd == "estop":
                print("E-STOP via WS (token valid): thrust 0 + disarm.")
                self._estop_active = True
                self._reset_offboard_prep()
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                self._disarm()
                self.state = "FAULT"
                self.running = False

    def _open_secondary(self):
        if getattr(self, 'cap2', None) is not None:
            return
        target = getattr(self.config, 'SECONDARY_CAMERA_INDEX', None)
        if target is None or getattr(self, 'camera_index', None) is None:
            self.secondary_index = None
            return
        if cam_mod.is_metadata_companion(target, self.camera_index):
            self.secondary_index = None
            return
        cap2, idx2 = cam_mod.open_camera(
            target, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, min(15, int(getattr(self.config, 'CAMERA_FPS', 10))),
            exclude=self.camera_index, label="CAM 2", quiet=True)
        if cap2 is not None:
            cap2 = self._camera_grabber(cap2)
        self.cap2, self.secondary_index = cap2, idx2
        if self.cap2 is None:
            print("INFO: CAM 2 belum terdeteksi; lanjut kamera utama.")
        else:
            self.secondary_ts = 0.0
            print(f"INFO: CAM 2 terhubung: {idx2}")

    def _update_secondary(self):
        if getattr(self, 'cap2', None) is None:
            return
        try:
            ok, frame = self.cap2.read()
        except Exception:
            ok, frame = False, None
        if not ok or frame is None:
            self._release_camera(self.cap2)
            self.cap2 = None
            self.secondary_frame = None
            self.secondary_frame_full = None
            self.secondary_ts = 0.0
            print("INFO: kamera kedua terputus.")
            return
        if self.flip_camera:
            frame = cv2.flip(frame, 1)
        self.secondary_frame_full = frame
        self.secondary_frame = cv2.resize(frame, (320, 180))
        self.secondary_ts = time.monotonic()

    def stop(self):
        print("Navigator menerima stop...")
        self.running = False

    def _cleanup(self):
        if self._cleanup_done:
            return
        self._cleanup_done = True
        self.running = False
        self._reset_offboard_prep()
        retry_stop = getattr(self, "_retry_stop", None)
        if retry_stop is not None:
            retry_stop.set()

        # Hentikan thread yang bisa memakai kamera sebelum release.
        for attr, grace in (("control_thread", 2.0), ("_cmd_thread", 1.0),
                            ("_retry_thread", 2.0)):
            th = getattr(self, attr, None)
            if th is not None and th.is_alive() and th is not threading.current_thread():
                th.join(timeout=grace)

        if self.master:
            if _actuation_mode() == 'manual':
                print("INFO: shutdown MANUAL_CONTROL netral 5x x=0 y=0 z=500")
            for _ in range(5):
                if _actuation_mode() == 'manual':
                    self._set_manual_control(0.0, 0.0)
                else:
                    self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
                time.sleep(0.02)
            self._disarm()

        self._release_camera(getattr(self, 'cap', None))
        self.cap = None
        self._release_camera(getattr(self, 'cap2', None))
        self.cap2 = None
        self.secondary_frame = None
        self.secondary_frame_full = None

        if getattr(self, 'forwarder', None):
            try: self.forwarder.stop()
            except Exception: pass
            self.forwarder = None
        if self.master:
            try: self.master.close()
            except Exception: pass
            self.master = None
        print("Cleanup selesai (thrust=0, disarm, kamera/serial ditutup)")


class NavigatorThread(threading.Thread):
    def __init__(self, camera_override=None, mavlink_override=None):
        super().__init__(daemon=True, name="navigator")
        self.config = cfg.Config()
        self.navigator = VisionOffboardNavigator(
            self.config, camera_override=camera_override, mavlink_override=mavlink_override)
    def run(self):
        try:
            self.navigator.run()
        except Exception as e:
            print(f"FATAL: navigator error: {e}")
            try:
                self.navigator._cleanup()
            except Exception:
                pass
    def stop(self):
        self.navigator.stop()
