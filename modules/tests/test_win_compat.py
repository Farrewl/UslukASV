"""test_win_compat.py — jalur Windows tanpa hardware.

Menguji: pemilihan nama pustaka Rust (dll vs so), prioritas backend kamera
DirectShow, dan skoring port COM* Pixhawk di Windows. Jalur Linux tidak diubah.
"""
import importlib.util
import os
import sys
import types
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from modules import camera, mavlink


def test_rust_core_candidates_windows():
    """Saat platform dipalsukan win32, yang dicari hanya aterkia_rust.dll."""
    path = ROOT / "modules" / "rust_core.py"
    spec = importlib.util.spec_from_file_location("_rc_win_sim", str(path))
    mod = importlib.util.module_from_spec(spec)
    orig = sys.platform
    sys.platform = "win32"
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.platform = orig
    assert mod._CANDIDATES == ("aterkia_rust.dll",)
    assert "setup.bat" in mod._BUILD_HINT
    assert str(ROOT / "modules" / "rust") in mod._SEARCH_DIRS


def test_rust_core_candidates_native():
    from modules import rust_core as rc
    if sys.platform == "win32":
        assert rc._CANDIDATES == ("aterkia_rust.dll",)
    else:
        assert rc._CANDIDATES == ("libaterkia_rust.so",)


def test_camera_windows_backend_priority():
    orig = camera._IS_WIN
    camera._IS_WIN = True
    try:
        backends = camera._backends()
        assert backends[0] == camera.cv2.CAP_DSHOW
        assert backends[1] == camera.cv2.CAP_MSMF
        assert backends[-1] == camera.cv2.CAP_ANY
        assert "CAP_DSHOW" in camera.backend_name()
        # v4l2-ctl tidak boleh dipanggil di Windows (no-op)
        assert camera._v4l2_ctl(0, "-c", "auto_exposure=1") is None
    finally:
        camera._IS_WIN = orig


def test_camera_linux_backend_unchanged():
    if sys.platform == "win32":
        return
    assert camera._backends() == (camera.cv2.CAP_V4L2,)
    assert camera.backend_name() == "CAP_V4L2"


class _Port:
    def __init__(self, dev, desc, mf, hwid, prod=""):
        self.device = dev
        self.description = desc
        self.manufacturer = mf
        self.hwid = hwid
        self.product = prod


def test_mavlink_windows_com_scoring():
    fake = types.SimpleNamespace(comports=lambda: [
        _Port("COM4", "USB-SERIAL CH340", "wch", "USB VID:PID=1A86:7523"),
        _Port("COM3", "PX4 FMU v2.x", "PX4", "USB VID:PID=26AC:0011", "PX4 FMU"),
        _Port("COM1", "Communications Port", "Microsoft", "ACPI"),
    ])
    orig_ports, orig_win = mavlink._list_ports, mavlink._IS_WIN
    mavlink._list_ports, mavlink._IS_WIN = fake, True
    try:
        out = mavlink.list_candidates()
    finally:
        mavlink._list_ports, mavlink._IS_WIN = orig_ports, orig_win
    assert out[0] == "COM3"                     # PX4 didahulukan
    assert set(out) == {"COM3", "COM4", "COM1"}
    assert all(not p.startswith("/dev/") for p in out)


def test_mavlink_windows_skips_dev_paths(monkeypatch):
    fake = types.SimpleNamespace(comports=lambda: [
        _Port("COM3", "PX4 FMU v2.x", "PX4", "USB VID:PID=26AC:0011", "PX4 FMU"),
    ])
    orig_ports, orig_win = mavlink._list_ports, mavlink._IS_WIN
    mavlink._list_ports, mavlink._IS_WIN = fake, True
    monkeypatch.setenv("ASV_MAVLINK", "/dev/ttyACM0")
    try:
        out = mavlink.list_candidates()
    finally:
        mavlink._list_ports, mavlink._IS_WIN = orig_ports, orig_win
    assert out == ["COM3"]
    assert all(not p.startswith("/dev/") for p in out)


def test_mavlink_linux_skips_windows_scan():
    if sys.platform == "win32":
        return
    orig_ports, orig_win = mavlink._list_ports, mavlink._IS_WIN
    mavlink._list_ports, mavlink._IS_WIN = None, False
    try:
        out = mavlink.list_candidates()
    finally:
        mavlink._list_ports, mavlink._IS_WIN = orig_ports, orig_win
    assert all(p.startswith("/dev/") or not p.startswith("COM") for p in out)


def test_paths_point_into_modules():
    from modules import config, web
    assert config.MODELS_DIR.rstrip(os.sep).endswith(os.path.join("modules", "models"))
    assert os.path.isfile(os.path.join(config.MODELS_DIR, "best5.onnx"))
    assert config.TUNING_FILE.endswith(os.path.join("modules", "tuning_params.json"))
    assert web._WEB_DIR == str(ROOT / "web")
    assert os.path.isfile(os.path.join(web._WEB_DIR, "index.html"))


def test_scripts_present_and_bat_crlf():
    for name in ("setup.sh", "run.sh", "setup.bat", "run.bat"):
        assert (ROOT / name).is_file(), name
    assert (ROOT / "modules" / "scripts" / "cek.py").is_file(), "cek.py"
    for name in ("setup.bat", "run.bat"):
        raw = (ROOT / name).read_bytes()
        assert not raw.startswith(b"\xef\xbb\xbf"), name + " BOM"
        assert raw.count(b"\n") == raw.count(b"\r\n"), name + " bukan CRLF murni"
        raw.decode("ascii")


def test_cek_uses_shared_modules():
    src = (ROOT / "modules" / "scripts" / "cek.py").read_text()
    assert "parents[2]" in src
    assert "from modules import rust_core" in src
    assert "from modules import camera" in src
    assert "from modules import mavlink" in src


def test_mavlink_uri_langsung_tanpa_scan_serial(monkeypatch):
    class HB:
        autopilot = 12
        def get_type(self): return "HEARTBEAT"
        def get_srcSystem(self): return 1
        def get_srcComponent(self): return 1

    class Master:
        target_system = 0
        target_component = 0
        def recv_match(self, **k): return HB()
        def close(self): pass

    calls = []
    def fake_conn(*args, **kwargs):
        calls.append((args, kwargs))
        return Master()
    monkeypatch.setattr(mavlink.mavutil, "mavlink_connection", fake_conn)
    monkeypatch.setattr(mavlink, "list_candidates",
                        lambda *a, **k: (_ for _ in ()).throw(AssertionError("scan serial dipanggil")))
    master, label = mavlink.connect("udpin:127.0.0.1:14540")
    assert master is not None and label == "udpin:127.0.0.1:14540"
    assert calls == [(("udpin:127.0.0.1:14540",), {"source_system": 241})]


def test_mavlink_heartbeat_tolak_comp_nol_dan_loopback():
    class HB:
        autopilot = 12
        def get_type(self): return "HEARTBEAT"
        def get_srcSystem(self): return 1
        def get_srcComponent(self): return 1
    class CompZero(HB):
        def get_srcComponent(self): return 0
    class Loop(HB):
        def get_srcSystem(self): return 241
    assert mavlink._is_autopilot_heartbeat(HB(), 241) is True
    assert mavlink._is_autopilot_heartbeat(CompZero(), 241) is False
    assert mavlink._is_autopilot_heartbeat(Loop(), 241) is False
