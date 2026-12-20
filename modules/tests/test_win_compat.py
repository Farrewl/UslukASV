"""test_win_compat.py — jalur Windows tanpa hardware.

Menguji: pemilihan nama pustaka Rust (dll vs so), prioritas backend kamera
DirectShow, dan skoring port COM* Pixhawk di Windows. Jalur Linux tidak diubah.
"""
import importlib.util
import os
import sys
import types

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from modules import camera, mavlink


def test_rust_core_candidates_windows():
    """Saat platform dipalsukan win32, yang dicari hanya aterkia_rust.dll."""
    path = os.path.join(ROOT, "modules", "rust_core.py")
    spec = importlib.util.spec_from_file_location("_rc_win_sim", path)
    mod = importlib.util.module_from_spec(spec)
    orig = sys.platform
    sys.platform = "win32"
    try:
        spec.loader.exec_module(mod)
    finally:
        sys.platform = orig
    assert mod._CANDIDATES == ("aterkia_rust.dll",)
    assert "setup.bat" in mod._BUILD_HINT
    assert os.path.join(ROOT, "modules", "rust") in mod._SEARCH_DIRS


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
        # kandidat index tetap numerik
        assert all(isinstance(i, int) for i in camera._candidate_indexes(0))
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
    assert web._WEB_DIR.endswith(os.path.join("modules", "web"))
    assert os.path.isfile(os.path.join(web._WEB_DIR, "index.html"))


def test_scripts_present_and_bat_crlf():
    scripts = os.path.join(ROOT, "modules", "scripts")
    for name in ("setup.sh", "run.sh", "setup.bat", "run.bat", "cek.py"):
        assert os.path.isfile(os.path.join(scripts, name)), name
    for name in ("setup.bat", "run.bat"):
        raw = open(os.path.join(scripts, name), "rb").read()
        assert not raw.startswith(b"\xef\xbb\xbf"), name + " BOM"
        assert raw.count(b"\n") == raw.count(b"\r\n"), name + " bukan CRLF murni"
        raw.decode("ascii")
