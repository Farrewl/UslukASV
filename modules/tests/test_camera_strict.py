"""test_camera_strict.py — index kamera eksplisit tidak boleh fallback diam-diam.

Menjaga:
- path /dev/v4l/by-id (atau device sama) dikecualikan lewat realpath, bukan cuma index
- mode ketat (ASV_CAMERA_STRICT) hanya mencoba target yang disetel
- mode longgar tetap bisa fallback (laptop satu kamera)
- toggle CLAHE dibaca dari config
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import camera
from modules import config as cfg


def test_exclude_by_realpath_skips_same_device(monkeypatch):
    mapping = {"/dev/video0": "/dev/video0",
               "/dev/v4l/by-id/cam1": "/dev/video0",
               "/dev/video2": "/dev/video2"}
    monkeypatch.setattr(camera, "_realpath", lambda p: mapping.get(str(p)))
    idxs = camera._candidate_indexes(0, exclude="/dev/v4l/by-id/cam1")
    assert 0 not in idxs
    assert 2 in idxs


def test_exclude_index_converted(monkeypatch):
    monkeypatch.setattr(camera, "_realpath", lambda p: None)
    assert 1 not in camera._candidate_indexes(0, exclude=1)


def test_strict_mode_only_tries_explicit_target(monkeypatch):
    calls = []

    def fake_open(dev, *a, **k):
        calls.append(dev)
        return None, None

    monkeypatch.setattr(camera, "_open_device", fake_open)
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    monkeypatch.setenv("ASV_CAMERA_STRICT", "1")
    monkeypatch.delenv("ASV_CAMERA", raising=False)
    cap, idx = camera.open_camera(3)
    assert cap is None and idx is None
    assert calls == [3], "mode ketat tidak boleh mencoba index lain"


def test_loose_mode_falls_back(monkeypatch):
    seen = []

    def fake_open(dev, *a, **k):
        seen.append(dev)
        if dev == 5:
            import types
            return object(), types.SimpleNamespace(shape=(480, 640, 3))
        return None, None

    monkeypatch.setattr(camera, "_open_device", fake_open)
    monkeypatch.setattr(camera, "_log_devices_once", lambda: None)
    monkeypatch.delenv("ASV_CAMERA_STRICT", raising=False)
    monkeypatch.delenv("ASV_CAMERA", raising=False)
    cap, idx = camera.open_camera(7)
    assert cap is not None and idx == 5
    assert seen[0] == 7


def test_clahe_toggle_from_config(monkeypatch):
    monkeypatch.setenv("ASV_CLAHE", "0")
    assert cfg.Config().VISION_CLAHE is False
    monkeypatch.setenv("ASV_CLAHE", "1")
    assert cfg.Config().VISION_CLAHE is True
