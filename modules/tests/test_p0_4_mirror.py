"""modules/tests/test_p0_4_mirror.py — CAMERA_MIRROR harus dibaca dari tuning_params."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import config as cfg
from modules import rust_core as rc


def test_camera_mirror_read_from_tuning_params():
    c = cfg.Config()
    # modules/tuning_params.json: "CAMERA_MIRROR": false
    assert c.CAMERA_MIRROR is False


def test_yaw_correction_positive_for_object_right_of_center():
    # Objek di kanan pusat (cx > center) harus menghasilkan koreksi yaw positif.
    assert rc.yaw_correction(400.0, 320.0, 2.0, 350.0) > 0
    # Objek di kiri pusat harus menghasilkan koreksi negatif.
    assert rc.yaw_correction(200.0, 320.0, 2.0, 350.0) < 0
