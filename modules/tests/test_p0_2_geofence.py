"""modules/tests/test_p0_2_geofence.py — geofence poligon ENU, gating GPS, hysteresis."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules.navigator_backend import Geofence
from modules import config as cfg


SQUARE = [(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)]


def _good_gps(g):
    g.set_gps(3, 8, 0.8)


def test_point_in_out_polygon():
    g = Geofence(SQUARE)
    _good_gps(g)
    assert g.evaluate(0.0, 0.0) == "OK"
    assert g.inside is True and g.outside is False
    assert g.evaluate(10.0, 10.0) == "GEOFENCE"
    assert g.outside is True


def test_bad_gps_gives_unknown_without_stop():
    g = Geofence(SQUARE)
    g.set_gps(1, 3, 5.0)  # fix buruk, sats < 6, eph > 2
    assert g.evaluate(0.0, 0.0) == "UNKNOWN"
    assert g.outside is False
    assert g.inside is False


def test_eph_none_treated_ok_when_fix_sats_good():
    g = Geofence(SQUARE)
    g.set_gps(3, 7, None)
    assert g.gps_ok is True
    assert g.evaluate(0.0, 0.0) == "OK"


def test_origin_not_moved_when_gps_fails():
    g = Geofence(SQUARE)
    g.set_gps(3, 8, 0.5)
    g.evaluate(0.0, 0.0)
    assert g.inside is True
    g.set_gps(1, 2, 9.0)
    g.evaluate(0.0, 0.0)
    assert g.status == "UNKNOWN"
    assert g.inside is False


def test_hysteresis_outside_and_reenter():
    g = Geofence(SQUARE)
    _good_gps(g)
    assert g.evaluate(0.0, 0.0) == "OK"
    # sampel terakhir masih di dalam di 4.9 m dari origin
    assert g.evaluate(4.9, 0.0) == "OK"
    assert g.outside is False
    # 5.2 m masih dalam window hysteresis 0.5 m dari 4.9
    assert g.evaluate(5.2, 0.0) == "OK"
    # 5.6 m melewati 4.9 + 0.5 -> keluar arena
    assert g.evaluate(5.6, 0.0) == "GEOFENCE"
    assert g.outside is True
    # masuk kembali langsung jadi OK (tanpa latch)
    assert g.evaluate(0.0, 0.0) == "OK"
    assert g.inside is True and g.outside is False


def test_config_polygon_default_empty():
    c = cfg.Config()
    assert c.GEOFENCE_POLYGON_ENU == []
    assert c.ASV_ALLOW_NO_GEOFENCE is False


if __name__ == "__main__":
    import traceback
    tests = [
        test_point_in_out_polygon,
        test_bad_gps_gives_unknown_without_stop,
        test_eph_none_treated_ok_when_fix_sats_good,
        test_origin_not_moved_when_gps_fails,
        test_hysteresis_outside_and_reenter,
        test_config_polygon_default_empty,
    ]
    failed = 0
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception:
            failed += 1
            print(f"FAIL {t.__name__}")
            traceback.print_exc()
    sys.exit(1 if failed else 0)
