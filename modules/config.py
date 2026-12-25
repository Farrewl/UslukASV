from pathlib import Path
import json, os

_MODULE_DIR = Path(__file__).resolve().parent
TUNING_FILE = str(_MODULE_DIR / "tuning_params.json")
MODELS_DIR = str(_MODULE_DIR / "models") + os.sep
CAPTURES_DIR = str(_MODULE_DIR / "captures") + os.sep

class Config:
    def __init__(self):
        saved_params = {}
        if os.path.exists(TUNING_FILE):
            try:
                with open(TUNING_FILE, 'r') as f:
                    saved_params = json.load(f)
                print(f"Berhasil memuat parameter tuning dari {TUNING_FILE}")
            except Exception as e:
                print(f"PERINGATAN: Gagal membaca {TUNING_FILE}. Menggunakan nilai default. Error: {e}")
        
        self.CAPTURES_DIR = os.environ.get('ASV_CAPTURES_DIR', CAPTURES_DIR)
        self.MODEL_PATH = MODELS_DIR + 'best5.onnx'
        # Kamera: index ("1") atau path udev stabil
        # ("/dev/v4l/by-id/usb-...-video-index0").
        # Urutan: env ASV_CAMERA > tuning_params.json key CAMERA_INDEX > 0.
        # Nilai None/-1/"off" untuk SECONDARY mematikan kamera kedua.
        def _cam_target(value):
            if value is None or isinstance(value, bool):
                return None
            text = str(value).strip()
            if text == "" or text.lower() in ("off", "none", "-", "disable", "disabled"):
                return None
            return int(text) if text.isdigit() else text

        _env_cam = os.environ.get('ASV_CAMERA')
        _cam = _cam_target(_env_cam if (_env_cam or '').strip() else
                           saved_params.get('CAMERA_INDEX', 0))
        self.CAMERA_INDEX = 0 if _cam is None else _cam
        self.FRAME_WIDTH = 640
        self.FRAME_HEIGHT = 480
        self.CAMERA_FPS = 30
        self.CAMERA_MIRROR = saved_params.get('CAMERA_MIRROR', False)  # kamera TIDAK di-mirror (flip horizontal)
        # Kunci exposure/white balance lewat v4l2-ctl (opsional, default mati)
        self.CAMERA_LOCK_EXPOSURE = bool(saved_params.get('CAMERA_LOCK_EXPOSURE', False))
        self.CAMERA_LOCK_WB = bool(saved_params.get('CAMERA_LOCK_WB', False))
        # CLAHE kanal L (toggle: vision_filter.clahe di JSON atau ASV_CLAHE=0/1)
        _vf = saved_params.get('vision_filter', {})
        self.VISION_CLAHE = bool(_vf.get('clahe', True)) if isinstance(_vf, dict) else True
        _clahe_env = os.environ.get('ASV_CLAHE')
        if _clahe_env is not None:
            self.VISION_CLAHE = _clahe_env.strip().lower() in ('1', 'true', 'yes')
        # Kualitas JPEG stream dashboard (45 hemat bandwidth/CPU)
        self.STREAM_JPEG_QUALITY = int(saved_params.get('STREAM_JPEG_QUALITY', 45))
        self.MISSION_ENABLED = saved_params.get('MISSION_ENABLED', False)  # False = hanya gate, FSM box/dock dimatikan sementara
        _mission_env = (os.environ.get('ASV_MISSION_ENABLED') or '').strip().lower()
        if _mission_env:
            self.MISSION_ENABLED = _mission_env in ('1', 'true', 'yes', 'on')
        self.GEOFENCE_POLYGON_ENU = saved_params.get('GEOFENCE_POLYGON_ENU', [])  # list [x, y] ENU meter relative to first fix
        self.VIDEO_HZ = 15
        self.SERIAL_PORT = os.environ.get('ASV_MAVLINK', 'auto')
        self.BAUD_RATE = int(os.environ.get('ASV_BAUD', '0')) or None  # None = auto 115200/57600/921600/460800
        # MAVLink UDP Forwarding ke QGroundControl (tanpa MAVProxy)
        self.GCS_FORWARD = os.environ.get('GCS_FORWARD', '0').lower() in ('1', 'true', 'yes')
        self.GCS_IP = os.environ.get('GCS_IP', '127.0.0.1')
        self.GCS_PORT = int(os.environ.get('GCS_PORT', '14550'))
        self.OFFBOARD_STREAM_RATE_HZ = 30
        self.RED_BALL_CLASS_ID = 1
        self.GREEN_BALL_CLASS_ID = 0

        self.BOX_MODEL_PATH = MODELS_DIR + 'box_hijau.onnx' 
        self.GREEN_BOX_CLASS_ID = 0
        self.BLUE_BOX_MODEL_PATH = MODELS_DIR + 'blue_box.onnx'
        self.BLUE_BOX_CLASS_ID = 0
        self.RED_DOCK_MODEL_PATH = MODELS_DIR + 'red_box.onnx'
        self.RED_BOX_CLASS_ID = 0

        self.TELEMETRY_CHANNEL = "asv_telemetry"
        self.VISION_CHANNEL = "asv_vision"
        self.MISSION_CHANNEL = "asv_mission"
        self.YOLO_HALF_PRECISION = False
        self.YOLO_DEVICE = 'cpu'

        # Navigasi Umum
        self.ACCEPTANCE_RADIUS_M = saved_params.get('ACCEPTANCE_RADIUS_M', 2.0)
        self.THRUST_VALUE = saved_params.get('THRUST_VALUE', 0.8)
        self.TRANSITION_DURATION_S = saved_params.get('TRANSITION_DURATION_S', 0.5)
        self.GEOFENCE_WIDTH_METERS = saved_params.get('GEOFENCE_WIDTH_METERS', 1.0)
        self.BATT_CELLS = int(saved_params.get('BATT_CELLS', 4))
        self.BATT_MIN_CELL_V = float(saved_params.get('BATT_MIN_CELL_V', 3.3))
        self.BATTERY_MIN_V = self.BATT_CELLS * self.BATT_MIN_CELL_V
        self.BATT_HYST_V = float(saved_params.get('BATT_HYST_V', 0.3))
        self.BATTERY_MIN_PCT = float(saved_params.get('BATTERY_MIN_PCT', 20.0))
        self.BATTERY_HOLD_S = float(saved_params.get('BATTERY_HOLD_S', 3.0))
        self.SEARCH_TIMEOUT_S = saved_params.get('SEARCH_TIMEOUT_S', 30.0)
        self.READY_TIMEOUT_S = saved_params.get('READY_TIMEOUT_S', 30.0)
        self.CMD_TTL_S = float(saved_params.get('CMD_TTL_S', 0.4))
        self.MAV_SOURCE_SYSTEM = int(os.environ.get('MAV_SOURCE_SYSTEM', '241'))

        # Vision Global
        self.FOCAL_LENGTH_PX = saved_params.get('FOCAL_LENGTH_PX', 350)
        self.VISION_P_GAIN = saved_params.get('VISION_P_GAIN', 1.9)
        self.ROI_TOP_CUTOFF_PERCENT = saved_params.get('ROI_TOP_CUTOFF_PERCENT', 0.20)

        # Misi Gate (Buoy)
        self.GATE_WIDTH_METERS = saved_params.get('GATE_WIDTH_METERS', 2.0)  # addendum C
        self.FUZZY_REF_GATE_WIDTH_M = float(saved_params.get('FUZZY_REF_GATE_WIDTH_M', 1.0))
        self.MIN_BUOY_AREA_PX = saved_params.get('MIN_BUOY_AREA_PX', 100)
        self.GATE_AREA_SIMILARITY_RATIO = saved_params.get('GATE_AREA_SIMILARITY_RATIO', 0.5)
        # Track A = merah kiri/hijau kanan, Track B = hijau kiri/merah kanan.
        # Env ASV_TRACK menimpa JSON supaya ganti lintasan saat lomba tanpa edit file.
        _track_env = (os.environ.get('ASV_TRACK') or '').strip().upper()
        self.TRACK = _track_env or str(saved_params.get('TRACK', 'B')).strip().upper()
        self.TRACK_SIGN = -1 if self.TRACK == 'A' else 1
        _corner = {
            'enabled': True, 'mode': 'alos', 'delta_min': 1.2, 'delta_max': 3.0,
            'mu_error': 0.8, 'gamma_beta': 0.02, 'ki_integral': 0.05,
            'beta_limit_rad': 0.35, 'corridor_m': 3.0, 'wp_accept_r_m': 1.2,
            'corner_lost_s': 0.35, 'heading_cone_deg': 45.0,
            'pivot_thrust': 0.15, 'cruise_thrust': 0.70, 'slow_angle_deg': 60.0,
            'gps_stale_s': 1.0, 'fallback_timeout_s': 4.5,
            'gate_guide_enabled': True,
            'heading_cone_enabled': False,
            'track_sign': self.TRACK_SIGN,
        }
        _saved_corner = saved_params.get('corner_2a', {})
        if isinstance(_saved_corner, dict):
            _corner.update(_saved_corner)
        _corner['track_sign'] = self.TRACK_SIGN
        self.CORNER_2A = _corner
        self.GATE_MIN_AREA_RATIO = float(saved_params.get('GATE_MIN_AREA_RATIO', 0.35))
        self.GATE_MAX_SEP_H_RATIO = float(saved_params.get('GATE_MAX_SEP_H_RATIO', 10.0))
        self.GATE_MAX_LOCK_DIST_M = float(saved_params.get('GATE_MAX_LOCK_DIST_M', 9.5))
        self.SEARCH_WINDUP_MAX_RAD = float(saved_params.get('SEARCH_WINDUP_MAX_RAD', 0.5235988))

        # Misi Box Hijau
        self.SEARCH_THRUST = saved_params.get('SEARCH_THRUST', 0.4)
        self.ALIGN_THRUST = saved_params.get('ALIGN_THRUST', 0.3)
        self.RETREAT_THRUST = saved_params.get('RETREAT_THRUST', -0.7)
        self.RETREAT_DURATION_S = saved_params.get('RETREAT_DURATION_S', 0.5)
        self.BOX_WIDTH_METERS = saved_params.get('BOX_WIDTH_METERS', 0.4)
        self.BOX_APPROACH_DISTANCE_M = saved_params.get('BOX_APPROACH_DISTANCE_M', 2.0)
        self.BOX_SEARCH_LATERAL_THRUST = saved_params.get('BOX_SEARCH_LATERAL_THRUST', -0.2)
        
        # Misi Box Biru
        self.BLUE_BOX_WIDTH_METERS = saved_params.get('BLUE_BOX_WIDTH_METERS', 0.6)
        self.BLUE_BOX_APPROACH_DISTANCE_M = saved_params.get('BLUE_BOX_APPROACH_DISTANCE_M', 1.5)
        self.BLUE_BOX_LATERAL_OFFSET_M = saved_params.get('BLUE_BOX_LATERAL_OFFSET_M', -1.0)
        self.BLUE_BOX_ALIGN_THRUST = saved_params.get('BLUE_BOX_ALIGN_THRUST', 0.3)
        self.BLUE_BOX_SEARCH_THRUST = saved_params.get('BLUE_BOX_SEARCH_THRUST', 0.2)
        
        # Misi Docking (Box Merah)
        self.RED_BOX_WIDTH_METERS = saved_params.get('RED_BOX_WIDTH_METERS', 0.6)
        self.RED_BOX_DOCK_DISTANCE_M = saved_params.get('RED_BOX_DOCK_DISTANCE_M', 1.0)
        self.DOCK_ALIGN_THRUST = saved_params.get('DOCK_ALIGN_THRUST', 0.4)
        self.DOCK_HOLD_DURATION_S = saved_params.get('DOCK_HOLD_DURATION_S', 5.0)
        self.DOCK_DETECTOR = str(os.environ.get('ASV_DOCK_DETECTOR', saved_params.get('DOCK_DETECTOR', 'yolo'))).strip().lower()
        self.DOCK_MODE = str(os.environ.get('ASV_DOCK_MODE', saved_params.get('DOCK_MODE', 'box'))).strip().lower()
        self.DOCK_BALL_DIAMETER_M = float(saved_params.get('DOCK_BALL_DIAMETER_M', 0.2))

        # Reverse recovery (state 11) — toggle terpisah buoy dan box.
        self.RECOVER_BUOY_ENABLED = bool(saved_params.get('RECOVER_BUOY_ENABLED', False))
        self.RECOVER_BOX_ENABLED = bool(saved_params.get('RECOVER_BOX_ENABLED', True))
        self.RECOVER_THRUST = float(saved_params.get('RECOVER_THRUST', -0.30))
        self.RECOVER_DURATION_S = float(saved_params.get('RECOVER_DURATION_S', 0.7))
        self.RECOVER_DEBOUNCE_FRAMES = int(saved_params.get('RECOVER_DEBOUNCE_FRAMES', 3))
        self.RECOVER_COOLDOWN_S = float(saved_params.get('RECOVER_COOLDOWN_S', 2.0))
        self.RECOVER_MAX_COUNT = int(saved_params.get('RECOVER_MAX_COUNT', 2))
        self.MISSION_GATE_MIN_PASSED = int(saved_params.get('MISSION_GATE_MIN_PASSED', 8))

        # YOLO & Video
        self.YOLO_FRAME_SKIP = saved_params.get('YOLO_FRAME_SKIP', 1)
        self.YOLO_INFERENCE_SIZE = saved_params.get('YOLO_INFERENCE_SIZE', 320)
        self.YOLO_CONF = saved_params.get('YOLO_CONF', 0.35)
        # toleransi okulasi: objek tertutup sebagian jangan langsung hilang
        self.DETECTION_HOLD_FRAMES = saved_params.get('DETECTION_HOLD_FRAMES', 2)
        self.DETECTION_CONFIRM_FRAMES = saved_params.get('DETECTION_CONFIRM_FRAMES', 2)
        self.BOX_ASPECT_MIN = saved_params.get('BOX_ASPECT_MIN', 0.35)
        self.BOX_ASPECT_MAX = saved_params.get('BOX_ASPECT_MAX', 2.5)
        self.GATE_VERTICAL_TOL_PX = saved_params.get('GATE_VERTICAL_TOL_PX', 110)
        self.GATE_PASS_PIXEL_W = saved_params.get('GATE_PASS_PIXEL_W', 320)
        self.GATE_PASS_COOLDOWN_S = saved_params.get('GATE_PASS_COOLDOWN_S', 3.0)
        # CAM 2: env ASV_CAMERA2 > JSON SECONDARY_CAMERA_INDEX > None.
        # Jangan pakai ASV_CAMERA untuk kamera kedua (env_override=False).
        _env_cam2 = os.environ.get('ASV_CAMERA2')
        _cam2 = _cam_target(_env_cam2) if (_env_cam2 or '').strip() else _cam_target(
            saved_params.get('SECONDARY_CAMERA_INDEX', None))
        self.SECONDARY_CAMERA_INDEX = _cam2
