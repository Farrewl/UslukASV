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
from pymavlink import mavutil
import numpy as np
import time, math, cv2, base64, threading, json, datetime
import os

GATE_ORIENT_LUMINANCE_TOL_PX = 30.0

# Kamera ke-2 (opsional) tidak boleh membanjiri log saat laptop hanya
# punya 1 webcam: backoff eksponensial, maksimal 5 menit sekali coba.
SECONDARY_BACKOFF_S = 30.0
SECONDARY_BACKOFF_MAX_S = 300.0
CAM_REOPEN_BACKOFF_S = 1.0
CAM_REOPEN_BACKOFF_MAX_S = 8.0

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
    """Poligon arena ENU lokal (meter), pur dan dapat diuji tanpa GPS/Pixhawk.

    Origin = fix GPS pertama yang lolos gating; posisi dinyatakan sebagai
    perpindahan ENU (x=east, y=north) dari origin. Tanpa latch permanen.
    """

    GPS_MIN_FIX_TYPE = 3
    GPS_MIN_SATS = 6
    GPS_MAX_EPH_M = 2.0
    OUTSIDE_HYSTERESIS_M = 0.5

    def __init__(self, polygon_enu):
        self.polygon_enu = [(float(p[0]), float(p[1])) for p in (polygon_enu or [])]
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
        self.gps_ok = bool(
            fix_type >= self.GPS_MIN_FIX_TYPE
            and sats >= self.GPS_MIN_SATS
            and (eph_m is None or eph_m <= self.GPS_MAX_EPH_M)
        )

    def _point_in_polygon(self, x, y):
        poly = self.polygon_enu
        n = len(poly)
        if n < 3:
            return False
        inside_flag = False
        j = n - 1
        for i in range(n):
            xi, yi = poly[i]
            xj, yj = poly[j]
            if ((yi > y) != (yj > y)) and (
                x < (xj - xi) * (y - yi) / (yj - yi + 1e-12) + xi
            ):
                inside_flag = not inside_flag
            j = i
        return inside_flag

    def evaluate(self, enu_x, enu_y):
        """enu_x/enu_y: posisi ENU (meter) dari origin arena (pertama kali valid)."""
        if not self.gps_ok or len(self.polygon_enu) < 3:
            self.status = "UNKNOWN"
            self.inside = False
            self.outside = False
            return self.status
        in_arena = self._point_in_polygon(float(enu_x), float(enu_y))
        dist = math.hypot(float(enu_x), float(enu_y))
        if in_arena:
            self.inside = True
            self.outside = False
            self._outside_since = None
            self.status = "OK"
            self._last_in_dist = dist
        else:
            if self.inside and dist > self._last_in_dist + self.OUTSIDE_HYSTERESIS_M:
                self.inside = False
                self.outside = True
                self._outside_since = time.monotonic()
                self.status = "GEOFENCE"
            elif not self.inside:
                self.outside = True
                if self._outside_since is None:
                    self._outside_since = time.monotonic()
                self.status = "GEOFENCE"
        return self.status


class Staleness:
    """Deteksi frame kamera tua berdasarkan waktu monotonic.

    Dipakai untuk mencegah kapal maju buta saat kamera putus: frame segar
    di-`mark_frame(True)`, frame gagal memakai umur frame terakhir.
    """
    def __init__(self, frame_ttl_s=0.5, cache_ttl_s=0.4):
        self.frame_ttl_s = frame_ttl_s
        self.cache_ttl_s = cache_ttl_s
        self._last_frame_t = time.monotonic()
        self.fault = False
        self._logged_fault = False
        self._cache = {}
        self._cache_ts = 0.0

    def mark_frame(self, valid):
        now = time.monotonic()
        if valid:
            self._last_frame_t = now
            if self.fault:
                self.fault = False
                self._logged_fault = False
                print("Kamera pulih: keluar CAM_FAULT")
        if now - self._last_frame_t > self.frame_ttl_s:
            self.fault = True
            if not self._logged_fault:
                self._logged_fault = True
                print("WARN: kamera mati (CAM_FAULT): thrust=0")
            return False
        return True

    @property
    def is_fresh(self):
        return (time.monotonic() - self._last_frame_t) <= self.frame_ttl_s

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
    def __init__(self, config):
        self.config = config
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
        self.start_requested = threading.Event()
        self._cmd_thread = None
        self._cmd_lock = threading.Lock()
        self.cmd_thrust = 0.0
        self.cmd_yaw = 0.0
        self.cmd_status = "INIT"
        self._last_cmd_t = time.monotonic()
        self.failsafe_active = False
        self.last_hb_rx = time.monotonic()
        self._last_hb_tx = 0.0
        self._reconnecting = False
        self._cleanup_done = False
        self._mav_write_lock = threading.Lock()
        self.control_thread = None
        self.photo_thread = None
        self.vision_ok = True

        # --- camera recovery ---
        self._main_read_fail = 0
        self._cap2_read_fail = 0
        self._cap2_retry = 0.0
        self.cap2 = None
        self.secondary_frame = None
        self.secondary_index = None
        # cap dipakai main loop dan thread reopen -> wajib dikunci
        self._cap_lock = threading.Lock()
        self._cam_status_lock = threading.Lock()
        self._cam_ok = False
        self._cam_reopen_thread = None
        self._cap2_backoff = SECONDARY_BACKOFF_S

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
        self._temporal = {}
        self._temporal_max_keys = 512
        self._gate_was_visible = False
        self._gate_passed = False
        self.gates_passed = 0
        self._last_gate_pass_t = 0.0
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
        self.last_ekf_t = time.monotonic()
        self.last_mav_retry = 0.0
        self.forwarder = None
        self.ui_info = {}
        self._last_telem_t = 0.0
        self.retreat_step = "IDLE"
        self.video_writer = None

        if not rc.AVAILABLE:
            raise RuntimeError(rc._BUILD_HINT)
        print(f"Core Rust aktif: {rc.LIB_PATH}")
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
            self.config.CAMERA_INDEX, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS,
            lock_exposure=getattr(self.config, 'CAMERA_LOCK_EXPOSURE', False),
            lock_wb=getattr(self.config, 'CAMERA_LOCK_WB', False),
            strict=getattr(self.config, 'CAMERA_STRICT', None),
            label="CAM 1")
        # Warm-up: baca frame pertama agar staleness timer dimulai dari sekarang
        if self.cap is not None:
            ok, frame = self._read_main()
            if ok:
                print(f"Warm-up kamera OK, frame {frame.shape[1]}x{frame.shape[0]}")
            else:
                print("Warm-up kamera: frame kosong")
        self._open_secondary()

        self.processing_width, self.processing_height = 640, 360
        self.image_center_x = self.processing_width / 2.0
        self.roi_top_y_cutoff = int(self.processing_height * self.config.ROI_TOP_CUTOFF_PERCENT)

        self.master, mav_label = mav_mod.connect(
            self.config.SERIAL_PORT, self.config.BAUD_RATE,
            source_system=int(getattr(self.config, 'MAV_SOURCE_SYSTEM', 241)))
        if self.master:
            self.mav_link = mav_label
            self._mav_write("request_streams", lambda: mav_mod.request_streams(self.master))
            self._start_mav_forwarder()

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

    def _set_manual_control(self, surge, yaw):
        if not self.master:
            return
        val = lambda v: max(-1000, min(1000, int(v * 1000)))
        self._mav_write("manual", lambda: self.master.mav.manual_control_send(
            self.master.target_system, val(surge), 0, 0, val(yaw), 0))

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

    def _prepare_for_offboard(self):
        if not self.master:
            print("FATAL: Pixhawk tidak terhubung")
            return False
        # 45 iterasi @30 Hz = 1.5 d.stream sebelum pindah mode
        for _ in range(45):
            self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
            self._send_heartbeat()
            time.sleep(1.0 / 30.0)
        self._prep_acks = []
        self._prep_texts = []
        mode_req = None
        for _ in range(30):
            mode_req = self._mav_write("set_mode", lambda: self.master.set_mode('OFFBOARD'))
            self._update_telemetry()
            self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
            time.sleep(0.1)
        arm_req = self._mav_write("arm", lambda: self.master.arducopter_arm())
        for _ in range(40):
            self._update_telemetry()
            if self.armed and (self.flight_mode or '').upper() == 'OFFBOARD':
                print("OFFBOARD + ARMED OK")
                return True
            time.sleep(0.05)
        # Diagnosa penolakan pre-arm/OFFBOARD: COMMAND_ACK + STATUSTEXT PX4.
        self._update_telemetry()
        print(f"FATAL: arm/OFFBOARD gagal "
              f"(armed={self.armed}, mode={self.flight_mode}, "
              f"set_mode_ok={mode_req}, arm_ok={arm_req})")
        ack_names = {getattr(mavutil.mavlink, n): n for n in dir(mavutil.mavlink)
                     if n.startswith('MAV_RESULT_')}
        for cmd, res in (getattr(self, '_prep_acks', None) or [])[-6:]:
            print(f"  COMMAND_ACK cmd={cmd} result={res} ({ack_names.get(res, '?')})")
        for text in (getattr(self, '_prep_texts', None) or [])[-5:]:
            print(f"  STATUSTEXT: {text}")
        self._prep_acks = None
        self._prep_texts = None
        return False

    def _control_loop(self):
        while self.running:
            t0 = time.monotonic()
            self._update_telemetry()

            # stale-link watchdog 2 s
            if time.monotonic() - self.last_hb_rx > 2.0 and not self.failsafe_active:
                self.failsafe_active = True
                print("FAILSAFE: telemetri Pixhawk terputus > 2 s")
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                self._disarm()
                # FAULT permanen: tidak ada re-arm otomatis, tunggu command operator.
                self.state = "FAULT"
                self.running = False
                break
            elif time.monotonic() - self.last_hb_rx <= 2.0 and self.failsafe_active:
                print("Telemetri pulih, failsafe dilepas")
                self.failsafe_active = False

            # battery hysteresis
            self._check_battery_failsafe()

            # geofence
            self._check_geofence()

            with self._cmd_lock:
                thrust, yaw = self.cmd_thrust, self.cmd_yaw
                if self.failsafe_active or self._batt_failsafe or self._geofence_active:
                    thrust = 0.0
            # B5: command basi tidak boleh terus menggerakkan thruster.
            if not self._command_is_fresh():
                thrust = 0.0
            if self.master:
                if thrust < -0.05:
                    self._set_attitude_target(0.0, yaw)
                    self._set_manual_control(thrust, yaw)
                else:
                    self._set_attitude_target(thrust, yaw)
                if t0 - self._last_hb_tx >= 1.0:
                    self._send_heartbeat()
                    self._last_hb_tx = t0
            time.sleep(max(0.0, 1.0 / 30.0 - (time.monotonic() - t0)))

    def _command_is_fresh(self):
        """True bila command misi terakhir masih dalam TTL (detik).

        Loop visi bisa macet (reopen kamera, inferensi lambat). Tanpa TTL,
        thread kontrol 30 Hz akan terus mengirim thrust terakhir. Basi -> 0.
        """
        ttl = float(getattr(self.config, 'CMD_TTL_S', 0.4))
        return (time.monotonic() - getattr(self, '_last_cmd_t', 0.0)) <= ttl

    def _check_battery_failsafe(self):
        v, pct = self.current_voltage, self.current_battery_pct
        if v is None and pct is None:
            return
        cells = int(getattr(self.config, 'BATT_CELLS', 4))
        min_cell_v = float(getattr(self.config, 'BATT_MIN_CELL_V', 3.3))
        min_v = cells * min_cell_v
        hyst_v = float(getattr(self.config, 'BATT_HYST_V', 0.3))
        low = (v is not None and v < (min_v if not self._batt_failsafe else min_v + hyst_v)) or \
              (pct is not None and pct < float(getattr(self.config, 'BATT_MIN_PCT', 20.0)))
        if low and not self._batt_low_since:
            self._batt_low_since = time.monotonic()
        elif not low:
            self._batt_low_since = 0.0
            self._batt_failsafe = False
        elif low and self._batt_low_since and \
                time.monotonic() - self._batt_low_since >= getattr(self.config, 'BATTERY_HOLD_S', 3.0):
            if not self._batt_failsafe:
                self._batt_failsafe = True
                print("FAILSAFE BATERAI: thrust=0 (hold 3 s terpenuhi)")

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
            self._mav_reconnect()
            return
        if not hasattr(self.master, 'recv_match'):
            return  # master tiruan di unit test
        try:
            msg = self.master.recv_match(blocking=False)
        except Exception:
            try: self.master.close()
            except Exception: pass
            self.master = None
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
            elif t == 'HEARTBEAT':
                self.last_hb_rx = time.monotonic()
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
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
                try: self.master.close()
                except Exception: pass
                self.master = None
                break

    def _publish_telemetry(self):
        now = time.monotonic()
        if now - self._last_telem_t < 0.2:
            return
        self._last_telem_t = now
        att = self.last_attitude_msg
        self.current_nuc_signal_ms = int((now - self.last_hb_rx) * 1000)
        data = {
            "state": self.current_state,
            "yaw": None if self.current_yaw_rad is None else math.degrees(self.current_yaw_rad),
            "roll": None if att is None else math.degrees(att.roll),
            "pitch": None if att is None else math.degrees(att.pitch),
            "lat": self.current_lat, "lon": self.current_lon,
            "voltage": self.current_voltage, "battery_pct": self.current_battery_pct,
            "groundspeed": self.current_groundspeed,
            "gps_fix": self.gps_fix, "gps_sats": self.gps_sats,
            "geofence": self.geofence.status if self.geofence else "UNKNOWN",
            "fsm_state": getattr(self, 'state', 'UNKNOWN'),
            "mavlink": self.mav_link, "armed": self.armed, "mode": self.flight_mode,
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
        if not hasattr(self, '_cam_reopen_thread'):
            self._cam_reopen_thread = None
        if not hasattr(self, '_cap2_backoff'):
            self._cap2_backoff = SECONDARY_BACKOFF_S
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

    def _schedule_cam_reopen(self):
        """Buka ulang kamera USB di thread terpisah agar loop 30 Hz tidak blokir."""
        self._cam_state()
        th = self._cam_reopen_thread
        if th is not None and th.is_alive():
            return
        self._cam_reopen_thread = threading.Thread(
            target=self._cam_reopen_worker, daemon=True, name="cam-reopen")
        self._cam_reopen_thread.start()

    def _cam_reopen_worker(self):
        lock = self._cam_state()
        backoff = CAM_REOPEN_BACKOFF_S
        while self.running:
            with lock:
                old, self.cap = self.cap, None
            if old is not None:
                try: old.release()
                except Exception: pass
            cap, idx = cam_mod.open_camera(
                self.config.CAMERA_INDEX, self.config.FRAME_WIDTH,
                self.config.FRAME_HEIGHT, self.config.CAMERA_FPS,
                lock_exposure=getattr(self.config, 'CAMERA_LOCK_EXPOSURE', False),
                lock_wb=getattr(self.config, 'CAMERA_LOCK_WB', False))
            if cap is not None:
                with lock:
                    self.cap, self.camera_index = cap, idx
                self._set_cam_ok(True)
                self._main_read_fail = 0
                print("Kamera utama pulih (reopen sukses).")
                return
            time.sleep(backoff)
            backoff = min(CAM_REOPEN_BACKOFF_MAX_S, backoff * 2.0)

    # ============================================================ main run
    def _wait_ready(self):
        """Tunggu telemetri + kamera + geofence valid, dibatasi READY_TIMEOUT_S.

        B4: pakai jam monotonic, bukan `time.time`, supaya perubahan jam sistem
        (NTP/NUC) tidak membuat fase READY menggantung tanpa batas. Gagal
        timeout = FAULT, tanpa arm ulang otomatis.
        """
        timeout = float(getattr(self.config, 'READY_TIMEOUT_S', 30.0))
        allow_no_telem = os.environ.get('ASV_ALLOW_NO_TELEM', '0').lower() in ('1', 'true', 'yes')
        deadline = time.monotonic() + timeout
        while self.running and self.state == "READY":
            if getattr(self, 'master', None) is not None:
                self._update_telemetry()
            self._publish_telemetry()
            if getattr(self, 'cap2', None) is not None:
                self._update_secondary()
            # Baca & stream agar dashboard tidak NO FEED saat READY
            ret, frame_h = self._read_main()
            if ret:
                f = cv2.resize(frame_h, (self.processing_width, self.processing_height))
                self._set_cam_ok(True)
                dets = self._detect_objects(f, self.gate_model)
                counts = self._visualize(f, dets, None, None, None)
                self._stream_frame(f, "READY_WAIT", counts)
            telem_ok = (self.master is not None and (time.monotonic() - self.last_hb_rx) <= 2.0) or allow_no_telem
            cam_ok = self.cam_ok() and getattr(self, 'staleness', None) is not None and self.staleness.is_fresh
            gf_ok = (self.geofence.status == "OK") or \
                (getattr(self.config, 'ASV_ALLOW_NO_GEOFENCE', False)
                 and self.geofence.status in ("OK", "UNKNOWN"))
            if telem_ok and cam_ok and gf_ok:
                return True
            if time.monotonic() > deadline:
                print(f"FATAL: READY timeout {timeout:.0f} s "
                      f"(telem={telem_ok} cam={cam_ok} gf={gf_ok} allow_no_telem={allow_no_telem})")
                return False
            time.sleep(0.05)
        return False

    def run(self):
        if not getattr(self, "vision_ok", True):
            print("FATAL: model visi gagal dimuat; menolak start navigasi.")
            self._cleanup()
            return
        if not getattr(self.config, 'ASV_ALLOW_NO_GEOFENCE', False) and \
                len(getattr(self, 'geofence', Geofence([])).polygon_enu) < 3:
            print("FATAL: poligon geofence belum dikonfigurasi (config GEOFENCE_POLYGON_ENU). Arm ditolak.")
            print("  Isi poligon arena (list [x, y] ENU meter) atau set ASV_ALLOW_NO_GEOFENCE=1 dengan sadar.")
            self._cleanup()
            return
        print("Menunggu command start (token) atau ASV_AUTOSTART=1 ...")
        self.running = True
        self.last_hb_rx = time.monotonic()
        self.state = "DISARMED"
        if self.redis_client:
            self._cmd_thread = threading.Thread(target=self._ws_command_loop, daemon=True)
            self._cmd_thread.start()
        autostart = os.environ.get('ASV_AUTOSTART', '0').lower() in ('1', 'true', 'yes')
        stream_period = 1.0 / min(15.0, float(getattr(self.config, 'VIDEO_HZ', 15)))
        while self.running and self.state == "DISARMED":
            self._publish_telemetry()
            if getattr(self, 'cap2', None) is not None:
                self._update_secondary()
            # Dashboard harus tetap menerima frame walau belum START/READY:
            # tanpa ini klien hanya melihat telemetri dan terus "NO FEED".
            self._update_telemetry()
            ret, frame_h = self._read_main()
            if ret:
                self._set_cam_ok(True)
                frame = cv2.resize(frame_h, (self.processing_width, self.processing_height))
                if self.roi_top_y_cutoff > 0:
                    cv2.rectangle(frame, (0, 0),
                                  (self.processing_width, self.roi_top_y_cutoff), (0, 0, 0), -1)
                # Bbox mentah tetap tampil sebelum start (dashboard monitor-only).
                dets = self._detect_objects(frame, self.gate_model)
                counts = self._visualize(frame, dets, None, None, None)
                self._stream_frame(frame, "DISARMED", counts)
            else:
                self._set_cam_ok(False)
            if autostart or self.start_requested.is_set():
                break
            time.sleep(stream_period)
        if not self.running:
            self.state = "FAULT"
            print("FATAL: tidak ada command start; cleanup tanpa arm.")
            self._cleanup()
            return

        # READY: telemetri + kamera + geofence harus valid sebelum arm
        self.state = "READY"
        if not self._wait_ready():
            self.state = "FAULT"
            print("FATAL: READY gagal (telemetri/kamera/geofence belum valid).")
            self._cleanup()
            return

        self.state = "RUNNING"
        allow_no_telem = os.environ.get('ASV_ALLOW_NO_TELEM', '0').lower() in ('1', 'true', 'yes')
        if allow_no_telem and self.master is None:
            print("MODE BENCH (ASV_ALLOW_NO_TELEM=1 tanpa Pixhawk): melewati Offboard & Arm, menjalankan loop visi & dashboard saja.")
        else:
            print("Mempersiapkan mode Offboard...")
            if not self._prepare_for_offboard():
                print("FATAL: gagal masuk OFFBOARD/ARM; menolak start.")
                self.state = "FAULT"
                self._cleanup()
                return

            self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
            self.control_thread.start()

        wait_start = time.time()
        while self.running and self.current_yaw_rad is None and (time.time() - wait_start) < (2.0 if allow_no_telem else 10.0):
            self._publish_telemetry(); self._update_secondary()
            ret, frame_h = self.cap.read() if self.cap else (False, None)
            f = cv2.resize(frame_h, (self.processing_width, self.processing_height)) if ret else np.zeros((360, 640, 3), np.uint8)
            self._stream_frame(f, "WAITING_TELEM")
            time.sleep(0.05)

        self.last_loop_t = time.time()
        try:
            while self.running:
                now = time.time()
                dt = max(0.001, now - self.last_loop_t)
                self.last_loop_t = now
                self._publish_telemetry(); self._update_secondary()
                inst_fps = 1.0 / max(dt, 0.001)
                self._fps = (self._fps * 0.8 + inst_fps * 0.2) if self._fps > 0 else inst_fps
                self._fps = min(60.0, self._fps)

                ret, frame_high_res = self._read_main()
                fresh = self.staleness.mark_frame(ret)
                if not ret:
                    self._set_cam_ok(False)
                    self._main_read_fail += 1
                    if self._main_read_fail >= 30:
                        print("Kamera utama putus, reopen di thread grabber...")
                        self._schedule_cam_reopen()
                        self._main_read_fail = 0
                    frame = np.zeros((self.processing_height, self.processing_width, 3), np.uint8)
                    time.sleep(0.1)
                else:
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
                detections = self._detect_objects(frame, model)

                # ---- state timeout / camera fault ----
                search_states = {"GATE_SEARCH", "APPROACH_BOX_SEARCH", "APPROACH_BLUE_BOX_SEARCH", "APPROACH_RED_BOX_SEARCH"}
                if getattr(self, 'staleness', None) is not None and self.staleness.fault:
                    thrust = 0.0
                    print_status = "CAM_FAULT"
                    self.staleness.clear_cache()
                    self.last_detections = {}
                elif self.current_state in search_states and \
                        time.time() - self.state_started_at > getattr(self.config, 'SEARCH_TIMEOUT_S', 30.0):
                    print(f"TIMEOUT state {self.current_state} → netral")
                    thrust = 0.0
                    print_status = "TIMEOUT"
                else:
                    thrust, target_yaw, print_status, best_gate, best_box, best_red_box, gate_dist, box_dist, red_dist = \
                        self._run_fsm(frame, detections, dt, now,
                                      thrust, target_yaw, print_status,
                                      best_gate, best_box, best_red_box,
                                      gate_dist, box_dist, red_dist)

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
            print(f"STATE -> {state}")
            if self.redis_client:
                self.redis_client.publish(self.config.MISSION_CHANNEL,
                                          json.dumps({"type": "mission_update", "state_name": state}))

    def _run_fsm(self, frame, dets, dt, now, thrust, target_yaw, status,
                 gate, box, red_box, gate_dist, box_dist, red_dist):
        if self.current_state == "VISION_NAV":
            gate, gate_dist = self._find_best_gate(dets)
            if gate:
                if gate[0] is gate[1]:  # single buoy
                    thrust = self.config.THRUST_VALUE * 0.5
                    status = "BUOY_TRACK"
                else:
                    err = self._calculate_yaw_error(gate, gate_dist)
                    corr = self.yaw_pid.update(err, dt)
                    # addendum C: gain fuzzy memakai lebar referensi lama agar
                    # penjadwalan gain tidak bergeser setelah GATE_WIDTH_METERS=2.0
                    fuzzy_dist = gate_dist * (
                        self.config.FUZZY_REF_GATE_WIDTH_M / self.config.GATE_WIDTH_METERS)
                    gain = rc.gate_p_gain(fuzzy_dist, abs(err * self.config.FOCAL_LENGTH_PX))
                    target_yaw = self._normalize_angle(target_yaw + corr * gain)
                    thrust = self.config.THRUST_VALUE
                    status = "GATE_TRACK"
                    if gate_dist < 2.0 and getattr(self.config, 'MISSION_ENABLED', False) and self._gate_passed:
                        self._gate_passed = False  # B3: satu gerbang -> satu hitungan
                        self._set_state_and_publish("APPROACH_BOX_SEARCH")
            else:
                target_yaw = self._normalize_angle(target_yaw + math.radians(20) * dt)
                thrust = self.config.SEARCH_THRUST
                status = "GATE_SEARCH"

        elif self.current_state == "APPROACH_BOX_SEARCH":
            box = self._find_best_box(dets, self.config.GREEN_BOX_CLASS_ID)
            if box: self._set_state_and_publish("APPROACH_BOX_ALIGN")
            else:
                target_yaw = self._normalize_angle(target_yaw - math.radians(20) * dt)
                thrust = self.config.SEARCH_THRUST

        elif self.current_state == "APPROACH_BOX_ALIGN":
            box = self._find_best_box(dets, self.config.GREEN_BOX_CLASS_ID)
            if box:
                box_dist = self._get_distance_to_box(box, self.config.BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                err = self._calculate_yaw_error(box, box_dist)
                corr = self.yaw_pid.update(err, dt)
                target_yaw = self._normalize_angle(target_yaw + corr)
                thrust = self.config.ALIGN_THRUST
                if box_dist < self.config.BOX_APPROACH_DISTANCE_M:
                    self._request_photo(frame, "green")
                    self._set_state_and_publish("RETREAT")
                    self.task_timer = time.time()
            else: self._set_state_and_publish("APPROACH_BOX_SEARCH")

        elif self.current_state == "RETREAT":
            thrust = self.config.RETREAT_THRUST
            if time.time() - self.task_timer > self.config.RETREAT_DURATION_S:
                self._set_state_and_publish("APPROACH_BLUE_BOX_SEARCH")

        elif self.current_state == "APPROACH_BLUE_BOX_SEARCH":
            blue = self._detect_objects(frame, self.blue_box_model)
            box = self._find_best_box(blue, self.config.BLUE_BOX_CLASS_ID, True)
            if box: self._set_state_and_publish("APPROACH_BLUE_BOX_ALIGN")
            else:
                target_yaw = self._normalize_angle(target_yaw + math.radians(20) * dt)
                thrust = self.config.BLUE_BOX_SEARCH_THRUST

        elif self.current_state == "APPROACH_BLUE_BOX_ALIGN":
            blue = self._detect_objects(frame, self.blue_box_model)
            box = self._find_best_box(blue, self.config.BLUE_BOX_CLASS_ID, True)
            if box:
                box_dist = self._get_distance_to_box(box, self.config.BLUE_BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                err = self._calculate_yaw_error(box, box_dist, self.config.BLUE_BOX_LATERAL_OFFSET_M)
                corr = self.yaw_pid.update(err, dt)
                target_yaw = self._normalize_angle(target_yaw + corr)
                thrust = self.config.BLUE_BOX_ALIGN_THRUST
                if box_dist < self.config.BLUE_BOX_APPROACH_DISTANCE_M:
                    self._request_photo(frame, "blue")
                    self._set_state_and_publish("APPROACH_RED_BOX_SEARCH")
            else: self._set_state_and_publish("APPROACH_BLUE_BOX_SEARCH")

        elif self.current_state == "APPROACH_RED_BOX_SEARCH":
            red_box = self._find_best_box(dets, self.config.RED_BOX_CLASS_ID, True)
            if red_box: self._set_state_and_publish("APPROACH_RED_BOX_ALIGN")
            else:
                target_yaw = self._normalize_angle(target_yaw - math.radians(20) * dt)
                thrust = self.config.SEARCH_THRUST

        elif self.current_state == "APPROACH_RED_BOX_ALIGN":
            red_box = self._find_best_box(dets, self.config.RED_BOX_CLASS_ID, True)
            if red_box:
                red_dist = self._get_distance_to_box(red_box, self.config.RED_BOX_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
                err = self._calculate_yaw_error(red_box, red_dist)
                corr = self.yaw_pid.update(err, dt)
                target_yaw = self._normalize_angle(target_yaw + corr)
                thrust = min(self.config.DOCK_ALIGN_THRUST, 0.25)  # pendekatan akhir pelan
                if red_dist < self.config.RED_BOX_DOCK_DISTANCE_M:
                    self._set_state_and_publish("RED_BOX_DOCKED")
                    self.task_timer = time.time()
            else: self._set_state_and_publish("APPROACH_RED_BOX_SEARCH")

        elif self.current_state == "RED_BOX_DOCKED":
            thrust = 0.05  # stabilisasi kontak lembut
            if time.time() - self.task_timer > self.config.DOCK_HOLD_DURATION_S:
                thrust = -0.2  # mundur halus setelah kontak
                if time.time() - self.task_timer > self.config.DOCK_HOLD_DURATION_S + 1.0:
                    self._set_state_and_publish("MISSION_COMPLETE")

        elif self.current_state == "MISSION_COMPLETE":
            thrust = 0.0; status = "FINISHED"
        return thrust, target_yaw, status, gate, box, red_box, gate_dist, box_dist, red_dist

    # ============================================================ vision
    def _request_photo(self, frame, kind):
        if getattr(self, 'photo_thread', None) and self.photo_thread.is_alive():
            return
        f = frame.copy()
        meta = {"ts_utc": datetime.datetime.utcnow().isoformat() + "Z",
                "lat": self.current_lat, "lon": self.current_lon,
                "yaw_deg": None if self.current_yaw_rad is None else math.degrees(self.current_yaw_rad),
                "kind": kind}
        self.photo_thread = threading.Thread(
            target=self._photo_worker, args=(f, meta, kind), daemon=True)
        self.photo_thread.start()

    def _photo_worker(self, frame, meta, kind):
        if frame is None:
            return
        try:
            os.makedirs(self.config.CAPTURES_DIR, exist_ok=True)
            name = os.path.join(self.config.CAPTURES_DIR, f"{kind}_{int(time.time())}.jpg")
            cv2.imwrite(name, frame)
            with open(name.replace(".jpg", ".json"), "w") as fp:
                json.dump(meta, fp)
            print(f"Foto tersimpan: {name}")
        except Exception as e:
            print(f"Gagal simpan foto: {e}")

    def _detect_objects(self, frame, model):
        self.frame_counter += 1
        if self.frame_counter % (self.config.YOLO_FRAME_SKIP + 1) != 0:
            return self.staleness.get_cache()
        if not model:
            return {}
        results = model(frame, imgsz=self.config.YOLO_INFERENCE_SIZE, conf=self.config.YOLO_CONF)
        detections = {}
        for r in results:
            for b in r.boxes:
                cls = int(b.cls[0])
                x1, y1, x2, y2 = map(int, b.xyxy[0])
                w, h = x2 - x1, y2 - y1
                if w < 2 or h < 2 or not (self.config.BOX_ASPECT_MIN <= w / h <= self.config.BOX_ASPECT_MAX):
                    continue
                conf = float(b.conf[0])
                key = (cls, x1 // 20, y1 // 20)
                n = self._temporal.get(key, 0) + 1
                self._temporal[key] = n
                if n < getattr(self.config, 'DETECTION_CONFIRM_FRAMES', 2):
                    continue
                detections.setdefault(cls, []).append(
                    {'cx': (x1 + x2) // 2, 'cy': (y1 + y2) // 2,
                     'box': (x1, y1, x2, y2), 'area': w * h, 'conf': conf})
        # B6: batasi cache konfirmasi temporal agar tidak tumbuh sepanjang misi
        limit = getattr(self, '_temporal_max_keys', 512)
        while len(self._temporal) > limit:
            self._temporal.pop(next(iter(self._temporal)))
        if not detections and self._det_hold < self.config.DETECTION_HOLD_FRAMES:
            self._det_hold += 1
            return self.staleness.get_cache()
        self._det_hold = 0
        self.last_detections = detections
        self.staleness.set_cache(detections)
        return detections

    def _find_best_gate(self, dets):
        reds = [b for b in dets.get(self.config.RED_BALL_CLASS_ID, [])
                if b['area'] >= self.config.MIN_BUOY_AREA_PX]
        greens = [b for b in dets.get(self.config.GREEN_BALL_CLASS_ID, [])
                  if b['area'] >= self.config.MIN_BUOY_AREA_PX]

        single = reds if len(reds) == 1 and not greens else (greens if len(greens) == 1 and not reds else None)
        if single:
            b = single[0]
            key = (b['cx'] // 20, b['cy'] // 20, b['area'] // 100)
            self._single_count = self._single_count + 1 if self._single_candidate == key else 1
            self._single_candidate = key
            if self._single_count >= 3:
                self._single_buoy = True
                return (b, b), 10.0
            return None, float('inf')
        self._single_candidate = None
        self._single_count = 0
        self._single_buoy = False
        if not reds or not greens:
            return None, float('inf')

        pair, sep = rc.pair_gate_advanced(reds, greens, self.config.GATE_VERTICAL_TOL_PX)
        if not pair:
            return None, float('inf')
        r, g = pair
        # B2: gerbang valid bila merah di kiri hijau, toleransi silau 30 px
        # (r.cx - g.cx) bernilai negatif normal, positif kecil hanya untuk silau.
        if not GATE_ORIENTATION_OK(r['cx'], g['cx']):
            return None, float('inf')
        # B3: gate-pass detection dengan hitungan + cooldown
        if sep > getattr(self.config, 'GATE_PASS_PIXEL_W', 500) or \
                max(r['cy'], g['cy']) > self.processing_height - 30:
            now_t = time.time()
            cooling = (now_t - self._last_gate_pass_t) < \
                float(getattr(self.config, 'GATE_PASS_COOLDOWN_S', 3.0))
            if not (self._gate_passed and cooling):
                self._gate_passed = True
                self._last_gate_pass_t = now_t
                self.gates_passed = getattr(self, 'gates_passed', 0) + 1
        dist = rc.estimate_distance(sep, self.config.GATE_WIDTH_METERS, self.config.FOCAL_LENGTH_PX)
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
        self.redis_client.publish(self.config.VISION_CHANNEL, json.dumps({
            "type": "vision_update",
            "frame_base64": base64.b64encode(buf).decode(),
            "secondary_base64": secondary_b64,
            "buoy_counts": counts, "info": info,
        }))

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

    def _mav_reconnect(self):
        if getattr(self, '_reconnecting', False) or \
                time.time() - getattr(self, 'last_mav_retry', 0.0) < 5.0:
            return
        self.last_mav_retry = time.time()
        self._reconnecting = True
        threading.Thread(target=self._reconnect_worker, daemon=True).start()

    def _reconnect_worker(self):
        try:
            m, label = mav_mod.connect(
                self.config.SERIAL_PORT, self.config.BAUD_RATE,
                source_system=int(getattr(self.config, 'MAV_SOURCE_SYSTEM', 241)))
            if m:
                with self._mav_write_lock:
                    self.master = m
                self.mav_link = label
                self._mav_write("request_streams", lambda: mav_mod.request_streams(m))
                self._start_mav_forwarder()
                self.last_hb_rx = time.monotonic()  # B4: watchdog memakai monotonic
                print(f"Serial reconnected: {label} (tidak auto-arm)")
                if self.running and self.state == "RUNNING":
                    # B4/P0-6: jangan arm otomatis; operator harus kirim start lagi.
                    self.start_requested.clear()
                    self.state = "READY"
        finally:
            self._reconnecting = False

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
            if cmd == "start":
                print("Command START diterima (token valid).")
                self.start_requested.set()
            elif cmd == "set_origin":
                lat, lon = payload.get("lat"), payload.get("lon")
                if lat is not None and lon is not None and self.geofence.gps_ok:
                    self._geofence_origin = (float(lat), float(lon))
                    self.geofence.evaluate(0.0, 0.0)
                    print(f"Origin geofence di-set operator: {lat}, {lon}")
            elif cmd == "estop":
                print("E-STOP via WS (token valid): thrust 0 + disarm.")
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                self._disarm()
                self.state = "FAULT"
                self.running = False

    def _open_secondary(self):
        self._cam_state()
        self._cap2_retry = time.time()
        if self.cap2 is not None:
            try: self.cap2.release()
            except Exception: pass
            self.cap2 = None
        if getattr(self.config, 'SECONDARY_CAMERA_INDEX', None) is None:
            self.secondary_index = None
            return  # kamera kedua dimatikan lewat config
        self.cap2, self.secondary_index = cam_mod.open_camera(
            self.config.SECONDARY_CAMERA_INDEX, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS, exclude=self.camera_index,
            strict=getattr(self.config, 'CAMERA_STRICT', None),
            label="CAM 2", env_override=False)
        if self.cap2 is None:
            # laptop dengan 1 webcam: cukup sekali peringatan, lalu backoff
            if not getattr(self, '_cap2_warned', False):
                self._cap2_warned = True
                print("INFO: kamera ke-2 tidak tersedia; lanjut dengan kamera utama saja.")
            self._cap2_backoff = min(SECONDARY_BACKOFF_MAX_S,
                                     max(SECONDARY_BACKOFF_S, self._cap2_backoff * 2.0))
        else:
            self._cap2_backoff = SECONDARY_BACKOFF_S

    def _update_secondary(self):
        if getattr(self.config, 'SECONDARY_CAMERA_INDEX', None) is None:
            return
        if self.cap2 is None:
            if time.time() - self._cap2_retry > self._cap2_backoff:
                self._open_secondary()
            return
        ok, frame = self.cap2.read()
        if not ok or frame is None:
            self._cap2_read_fail += 1
            if self._cap2_read_fail >= 30:
                print("Kamera ke-2 putus, reopen...")
                self._open_secondary()
            return
        self._cap2_read_fail = 0
        if self.flip_camera:
            frame = cv2.flip(frame, 1)
        self.secondary_frame = cv2.resize(frame, (320, 180))

    def stop(self):
        print("Navigator menerima stop...")
        self.running = False

    def _cleanup(self):
        if self._cleanup_done:
            return
        self._cleanup_done = True
        self.running = False
        if self.master:
            for _ in range(5):
                self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
                time.sleep(0.02)
            self._disarm()
        if getattr(self, 'forwarder', None):
            try: self.forwarder.stop()
            except Exception: pass
            self.forwarder = None
        if self.master:
            try: self.master.close()
            except Exception: pass
        if self.cap:
            try: self.cap.release()
            except Exception: pass
        if self.cap2 is not None:
            try: self.cap2.release()
            except Exception: pass
            self.cap2 = None
        print("Cleanup selesai (thrust=0, disarm, serial ditutup)")


class NavigatorThread(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True, name="navigator")
        self.config = cfg.Config()
        self.navigator = VisionOffboardNavigator(self.config)
    def run(self):
        self.navigator.run()
    def stop(self):
        self.navigator.stop()
