"""test_camera_strict.py — target kamera eksplisit, tanpa fallback."""
import os
import sys
import types

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import camera
from modules import config as cfg


def test_open_camera_membuka_target(monkeypatch):
    seen = []

    def fake_open(dev, *a, **k):
        seen.append(dev)
        return object(), types.SimpleNamespace(shape=(480, 640, 3))

    monkeypatch.setattr(camera, "_open_device", fake_open)
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    monkeypatch.setattr(camera, "_apply_v4l2_locks", lambda *a, **k: None)
    cap, idx = camera.open_camera(2)
    assert cap is not None and idx == 2
    assert seen == [2]


def test_open_camera_gagal_tanpa_fallback(monkeypatch):
    calls = []

    def fake_open(dev, *a, **k):
        calls.append(dev)
        return None, None

    monkeypatch.setattr(camera, "_open_device", fake_open)
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    cap, idx = camera.open_camera(3)
    assert cap is None and idx is None
    assert calls == [3], "tidak boleh mencoba index lain"


def test_open_camera_menolak_device_sama(monkeypatch):
    calls = []
    monkeypatch.setattr(camera, "_open_device", lambda *a, **k: calls.append(a) or (None, None))
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    cap, idx = camera.open_camera(0, exclude=0)
    assert cap is None and idx is None
    assert calls == []


def test_clahe_toggle_from_config(monkeypatch):
    monkeypatch.setenv("ASV_CLAHE", "0")
    assert cfg.Config().VISION_CLAHE is False
    monkeypatch.setenv("ASV_CLAHE", "1")
    assert cfg.Config().VISION_CLAHE is True


def test_open_camera_path_langsung(monkeypatch):
    frame = types.SimpleNamespace(shape=(480, 640, 3), size=640 * 480 * 3)
    seen = []
    monkeypatch.setattr(camera, "_open_device", lambda dev, *a, **k: (seen.append(dev) or object(), frame))
    monkeypatch.setattr(camera, "_apply_v4l2_locks", lambda *a, **k: None)
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    cap, target = camera.open_camera("/dev/video10")
    assert cap is not None and target == "/dev/video10"
    assert seen == ["/dev/video10"]


def test_mjpg_ditolak_lanjut_format_default(monkeypatch):
    frame = types.SimpleNamespace(shape=(480, 640, 3), size=640 * 480 * 3)
    calls = []
    monkeypatch.setattr(camera, "_try_warmup", lambda cap, fourcc=None: (calls.append(fourcc) or (fourcc is None, frame)))
    ok, out = camera._configure_and_warmup(object(), 640, 480, 30)
    assert ok and out is frame
    assert calls == ["MJPG", "YUY2", None]
