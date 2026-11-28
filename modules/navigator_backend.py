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

try:
    from PyQt5.QtCore import QThread, pyqtSignal
except ImportError:
    class QThread(threading.Thread):
        def __init__(self, parent=None):
            super().__init__(daemon=True)
        def isRunning(self): return self.is_alive()
        def wait(self, ms=None): self.join(None if ms is None else ms / 1000.0)
        def terminate(self): pass
    class pyqtSignal:
        def __init__(self, *_types): self._slots = []
        def connect(self, fn): self._slots.append(fn)
        def disconnect(self, fn=None):
            if fn is None: self._slots.clear()
            elif fn in self._slots: self._slots.remove(fn)
        def emit(self, payload):
            for fn in list(self._slots):
                try: fn(payload)
                except Exception as e: print(f"signal err: {e}")

WAYPOINTS = []
TUNING_FILE = cfg.TUNING_FILE


class VisionOffboardNavigator:
    def __init__(self, config):
        self.config = config
        self.waypoints = WAYPOINTS
        self.current_waypoint_index = 0
        self.gate_model = self.box_model = self.red_dock_model = self.blue_box_model = None

        self.cap = None
        self.flip_camera = getattr(config, 'CAMERA_MIRROR', False)
        self.master = None
        self.current_state = "VISION_NAV"
        self.task_timer = time.time()
        self.state_started_at = time.time()

        # --- safety / concurrency ---
        self.running = False
        self.estop = threading.Event()
        self._estop_sent = False
        self._cmd_lock = threading.Lock()
        self.cmd_thrust = 0.0
        self.cmd_yaw = 0.0
        self.cmd_status = "INIT"
        self.failsafe_active = False
        self.last_hb_rx = time.time()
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
        self._geofence_ref = (None, None)
        self._watchdog_kill = False
        self.current_nuc_signal_ms = 0

        # --- vision ---
        self._single_candidate = None
        self._single_count = 0
        self._single_buoy = False
        self._temporal = {}
        self._gate_was_visible = False
        self._gate_passed = False
        self.frame_counter = 0
        self.last_detections = {}
        self._det_hold = 0
        self.last_stream_time = 0
        self._last_stream_t = 0.0
        self._fps = 0.0

        # --- control ---
        self.yaw_pid = rc.PID(kp=1.0, ki=0.0, kd=0.05, output_limit=0.8)
        self.ekf = rc.EKF(init_heading=0.0)
        self.last_ekf_t = time.time()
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
            self.gate_model = YOLO(self.config.MODEL_PATH).to(self.config.YOLO_DEVICE)
            self.box_model = YOLO(self.config.BOX_MODEL_PATH).to(self.config.YOLO_DEVICE)
            self.red_dock_model = YOLO(self.config.RED_DOCK_MODEL_PATH).to(self.config.YOLO_DEVICE)
            self.blue_box_model = YOLO(self.config.BLUE_BOX_MODEL_PATH).to(self.config.YOLO_DEVICE)
        except Exception as e:
            self.vision_ok = False
            print(f"ERROR memuat model: {e}")

        self.cap, self.camera_index = cam_mod.open_camera(
            self.config.CAMERA_INDEX, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS)
        self._open_secondary()

        self.processing_width, self.processing_height = 640, 360
        self.image_center_x = self.processing_width / 2.0
        self.roi_top_y_cutoff = int(self.processing_height * self.config.ROI_TOP_CUTOFF_PERCENT)

        self.master, mav_label = mav_mod.connect(self.config.SERIAL_PORT, self.config.BAUD_RATE)
        if self.master:
            self.mav_link = mav_label
            self._mav_write("request_streams", lambda: mav_mod.request_streams(self.master))
            self._start_mav_forwarder()

        self.command_thread = threading.Thread(target=self._redis_command_listener, daemon=True)
        self.signal_thread = threading.Thread(target=self._signal_monitor_loop, daemon=True)
        self.redis_publish_thread = threading.Thread(target=self._redis_publish_loop, daemon=True)
        self.redis_stop_event = threading.Event()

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

    def _estop_now(self):
        if self._estop_sent:
            return
        self._estop_sent = True
        with self._cmd_lock:
            self.cmd_thrust = 0.0
        for _ in range(5):
            self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
            time.sleep(0.02)
        self._disarm()
        print("E-STOP AKTIF: thrust=0, Pixhawk DISARM")

    def _yaw_to_quaternion(self, yaw):
        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        return [0.0, 0.0, sy, cy]

    def _prepare_for_offboard(self):
        if not self.master:
            print("FATAL: Pixhawk tidak terhubung")
            return False
        # 45 iterasi @30 Hz = 1.5 d.stream sebelum pindah mode
        for _ in range(45):
            self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
            self._send_heartbeat()
            time.sleep(1.0 / 30.0)
        for _ in range(30):
            self._mav_write("set_mode", lambda: self.master.set_mode('OFFBOARD'))
            self._set_attitude_target(0.0, self.current_yaw_rad or 0.0)
            time.sleep(0.1)
        self._mav_write("arm", lambda: self.master.arducopter_arm())
        for _ in range(40):
            self._update_telemetry()
            if self.armed and (self.flight_mode or '').upper() == 'OFFBOARD':
                print("OFFBOARD + ARMED OK")
                return True
            time.sleep(0.05)
        print("FATAL: arm/OFFBOARD gagal")
        return False

    def _control_loop(self):
        while self.running:
            t0 = time.time()
            self._update_telemetry()
            if self.estop.is_set() or self._watchdog_kill:
                self._estop_now()
                self.running = False
                break

            # stale-link watchdog 2 s
            if time.time() - self.last_hb_rx > 2.0 and not self.failsafe_active:
                self.failsafe_active = True
                print("FAILSAFE: telemetri Pixhawk terputus > 2 s")
                with self._cmd_lock:
                    self.cmd_thrust = 0.0
                self._disarm()
            elif time.time() - self.last_hb_rx <= 2.0 and self.failsafe_active:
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
            if self.master:
                if thrust < -0.05:
                    self._set_attitude_target(0.0, yaw)
                    self._set_manual_control(thrust, yaw)
                else:
                    self._set_attitude_target(thrust, yaw)
                if t0 - self._last_hb_tx >= 1.0:
                    self._send_heartbeat()
                    self._last_hb_tx = t0
            time.sleep(max(0.0, 1.0 / 30.0 - (time.time() - t0)))

    def _check_battery_failsafe(self):
        v, pct = self.current_voltage, self.current_battery_pct
        if v is None and pct is None:
            return
        low = (v is not None and v < getattr(self.config, 'BATTERY_MIN_V', 10.5)) or \
              (pct is not None and pct < getattr(self.config, 'BATTERY_MIN_PCT', 20.0))
        if low and not self._batt_low_since:
            self._batt_low_since = time.time()
        elif not low:
            self._batt_low_since = 0.0
            self._batt_failsafe = False
        elif low and self._batt_low_since and \
                time.time() - self._batt_low_since >= getattr(self.config, 'BATTERY_HOLD_S', 3.0):
            if not self._batt_failsafe:
                self._batt_failsafe = True
                print("FAILSAFE BATERAI: thrust=0 (hold 3 s terpenuhi)")

    def _check_geofence(self):
        if self.current_lat is None or self.current_lon is None:
            return
        ref_lat, ref_lon = getattr(self, '_geofence_ref', (None, None))
        if ref_lat is None:
            self._geofence_ref = (self.current_lat, self.current_lon)
            return
        limit_m = getattr(self.config, 'GEOFENCE_WIDTH_METERS', 2.0)
        dist, _ = rc.distance_bearing(ref_lat, ref_lon, self.current_lat, self.current_lon)
        self._geofence_active = dist > limit_m
        if self._geofence_active:
            print(f"GEOFENCE: keluar koridor {dist:.1f}m > {limit_m:.1f}m")

    # ============================================================ telemetry
    def _update_telemetry(self):
        if not self.master:
            self._mav_reconnect()
            return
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
                    dt = min(0.2, max(0.001, time.time() - self.last_ekf_t))
                    self.last_ekf_t = time.time()
                    self.ekf.predict(msg.yawspeed, dt)
                    self.ekf.update(msg.yaw)
                    self.current_yaw_rad = self.ekf.heading()
            elif t == 'GLOBAL_POSITION_INT':
                self.current_lat, self.current_lon = msg.lat / 1e7, msg.lon / 1e7
            elif t == 'HEARTBEAT':
                self.last_hb_rx = time.time()
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                try: self.flight_mode = mavutil.mode_string_v10(msg)
                except Exception: self.flight_mode = str(msg.custom_mode)
            elif t == 'SYS_STATUS':
                v = msg.voltage_battery / 1000.0
                self.current_voltage = v if v > 1.0 else None
                b = msg.battery_remaining
                self.current_battery_pct = float(b) if 0 < b <= 100 else None
            elif t == 'BATTERY_STATUS':
                cells = [c for c in (msg.voltages or []) if 0 < c < 65535]
                if cells:
                    self.current_voltage = sum(cells) / 1000.0
                b = msg.battery_remaining
                if 0 < b <= 100:
                    self.current_battery_pct = float(b)
            elif t == 'VFR_HUD':
                self.current_groundspeed = float(msg.groundspeed)
            elif t == 'GPS_RAW_INT':
                self.gps_fix, self.gps_sats = msg.fix_type, msg.satellites_visible
            elif t == 'RC_CHANNELS':
                ch = getattr(self.config, 'ESTOP_RC_CHANNEL', 0)
                if ch and hasattr(msg, f'chan{ch}_raw'):
                    if getattr(msg, f'chan{ch}_raw') > getattr(self.config, 'ESTOP_RC_THRESHOLD', 1500):
                        self.estop.set()
            try:
                msg = self.master.recv_match(blocking=False)
            except Exception:
                try: self.master.close()
                except Exception: pass
                self.master = None
                break

    def _publish_telemetry(self):
        now = time.time()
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
            "mavlink": self.mav_link, "armed": self.armed, "mode": self.flight_mode,
            "signal_ms": self.current_nuc_signal_ms,
        }
        if self.redis_client:
            self.redis_client.publish(self.config.TELEMETRY_CHANNEL,
                                      json.dumps({"type": "telemetry", "data": data}))

    # ============================================================ main run
    def run(self, data_signal):
        if not getattr(self, "vision_ok", True):
            print("FATAL: model visi gagal dimuat; menolak start navigasi.")
            self._cleanup()
            return
        print("Mempersiapkan mode Offboard...")
        if not self._prepare_for_offboard():
            print("FATAL: gagal masuk OFFBOARD/ARM; menolak start.")
            self._cleanup()
            return

        self.running = True
        self.last_hb_rx = time.time()
        for th in (self.redis_publish_thread, self.signal_thread, self.command_thread):
            if not th.is_alive():
                th.start()
        self.control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self.control_thread.start()

        wait_start = time.time()
        while self.running and self.current_yaw_rad is None and (time.time() - wait_start) < 10.0:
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
                self._fps = 30.0 / max(dt, 0.0001)

                ret, frame_high_res = self.cap.read() if self.cap else (False, None)
                if not ret:
                    self._main_read_fail += 1
                    if self._main_read_fail >= 30:
                        print("Kamera utama putus, reopen...")
                        try: self.cap.release()
                        except Exception: pass
                        self.cap, self.camera_index = cam_mod.open_camera(
                            self.config.CAMERA_INDEX, self.config.FRAME_WIDTH,
                            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS)
                        self._main_read_fail = 0
                    frame = np.zeros((self.processing_height, self.processing_width, 3), np.uint8)
                    time.sleep(0.1)
                else:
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

                # ---- state timeout ----
                search_states = {"GATE_SEARCH", "APPROACH_BOX_SEARCH", "APPROACH_BLUE_BOX_SEARCH", "APPROACH_RED_BOX_SEARCH"}
                if self.current_state in search_states and \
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
                data_signal.emit({"lat": self.current_lat or 0.0, "lon": self.current_lon or 0.0,
                                  "yaw_deg": math.degrees(target_yaw), "state": self.current_state})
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
                    gain = rc.gate_p_gain(gate_dist, abs(err * self.config.FOCAL_LENGTH_PX))
                    target_yaw = self._normalize_angle(target_yaw + corr * gain)
                    thrust = self.config.THRUST_VALUE
                    status = "GATE_TRACK"
                    if gate_dist < 2.0 and getattr(self.config, 'MISSION_ENABLED', False) and self._gate_passed:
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
            os.makedirs("captures", exist_ok=True)
            name = f"captures/{kind}_{int(time.time())}.jpg"
            cv2.imwrite(name, frame)
            with open(name.replace(".jpg", ".json"), "w") as fp:
                json.dump(meta, fp)
            print(f"Foto tersimpan: {name}")
        except Exception as e:
            print(f"Gagal simpan foto: {e}")

    def _detect_objects(self, frame, model):
        self.frame_counter += 1
        if self.frame_counter % (self.config.YOLO_FRAME_SKIP + 1) != 0:
            return self.last_detections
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
        if not detections and self._det_hold < self.config.DETECTION_HOLD_FRAMES:
            self._det_hold += 1
            return self.last_detections
        self._det_hold = 0
        self.last_detections = detections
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
        # validasi orientasi gerbang: merah di kiri, hijau di kanan (toleransi silau 30 px)
        if not (-30 <= (r['cx'] - g['cx']) <= 0):
            return None, float('inf')
        # gate-pass detection
        if sep > getattr(self.config, 'GATE_PASS_PIXEL_W', 500) or \
                max(r['cy'], g['cy']) > self.processing_height - 30:
            self._gate_passed = True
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
        return rc.yaw_correction(target_x, self.image_center_x, distance_m, self.config.FOCAL_LENGTH_PX)

    def _find_best_box(self, dets, cls, use_roi=False):
        boxes = [b for b in dets.get(cls, []) if (not use_roi or b['cy'] >= self.roi_top_y_cutoff)]
        return max(boxes, key=lambda b: b['area']) if boxes else None

    def _get_distance_to_box(self, box, w, f):
        return rc.estimate_distance(box['box'][2] - box['box'][0], w, f)

    def _normalize_angle(self, a):
        return rc.normalize_angle(a)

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
        if not self.redis_client or time.time() - self._last_stream_t < 1.0 / self.config.VIDEO_HZ:
            return
        self._last_stream_t = time.time()
        if not self.redis_client.subs:
            return
        info = {"state": self.current_state, "nav_status": status}
        if self.ui_info:
            info.update(self.ui_info)
        _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 45])
        secondary_b64 = None
        if self.secondary_frame is not None:
            _, sbuf = cv2.imencode('.jpg', self.secondary_frame, [cv2.IMWRITE_JPEG_QUALITY, 45])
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
        if self._reconnecting or time.time() - self.last_mav_retry < 5.0:
            return
        self.last_mav_retry = time.time()
        self._reconnecting = True
        threading.Thread(target=self._reconnect_worker, daemon=True).start()

    def _reconnect_worker(self):
        try:
            m, label = mav_mod.connect(self.config.SERIAL_PORT, self.config.BAUD_RATE)
            if m:
                with self._mav_write_lock:
                    self.master = m
                self.mav_link = label
                self._mav_write("request_streams", lambda: mav_mod.request_streams(m))
                self._start_mav_forwarder()
                self.last_hb_rx = time.time()
                print(f"Serial reconnected: {label}")
                if self.running:
                    self._prepare_for_offboard()
        finally:
            self._reconnecting = False

    def _redis_command_listener(self):
        while self.running and not self.redis_stop_event.is_set():
            try:
                cmd = self.redis_client.get_command(0.2)
                if cmd:
                    payload = cmd.get("data", cmd) if isinstance(cmd, dict) else cmd
                    if isinstance(payload, str):
                        payload = json.loads(payload)
                    if isinstance(payload, dict) and \
                            (payload.get("cmd") == "estop" or payload.get("estop")):
                        print("E-STOP via WebSocket diterima")
                        self.estop.set()
            except Exception:
                pass

    def _signal_monitor_loop(self):
        while self.running and not self.redis_stop_event.is_set():
            time.sleep(1.0)

    def _redis_publish_loop(self):
        while self.running and not self.redis_stop_event.is_set():
            time.sleep(0.2)

    def _open_secondary(self):
        self._cap2_retry = time.time()
        if self.cap2 is not None:
            try: self.cap2.release()
            except Exception: pass
            self.cap2 = None
        self.cap2, self.secondary_index = cam_mod.open_camera(
            self.config.SECONDARY_CAMERA_INDEX, self.config.FRAME_WIDTH,
            self.config.FRAME_HEIGHT, self.config.CAMERA_FPS, exclude=self.camera_index)
        if self.cap2 is None:
            print("PERINGATAN: kamera ke-2 (samping) tidak ada.")

    def _update_secondary(self):
        if self.cap2 is None:
            if time.time() - self._cap2_retry > 30.0:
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
        self.estop.set()

    def _cleanup(self):
        if self._cleanup_done:
            return
        self._cleanup_done = True
        self.running = False
        self.redis_stop_event.set()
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


class NavigatorThread(QThread):
    newData = pyqtSignal(dict)
    def __init__(self, waypoints):
        super().__init__()
        self.config = cfg.Config()
        self.navigator = VisionOffboardNavigator(self.config)
    def run(self):
        self.navigator.run(self.newData)
    def stop(self):
        self.navigator.stop()
