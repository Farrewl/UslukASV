"""modules/tests/test_p0_3_staleness.py — frame kamera tua harus stop thrust."""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules.navigator_backend import Staleness


def test_staleness_fault_and_recover():
    s = Staleness(frame_ttl_s=0.05, cache_ttl_s=0.05)
    assert s.mark_frame(True) is True
    time.sleep(0.01)
    # masih dalam TTL: frame gagal tapi belum fault
    assert s.mark_frame(False) is True
    assert s.fault is False
    time.sleep(0.06)
    # lewat TTL -> fault
    assert s.mark_frame(False) is False
    assert s.fault is True
    # frame segar kembali -> recover
    assert s.mark_frame(True) is True
    assert s.fault is False


def test_cache_ttl_expires():
    s = Staleness(frame_ttl_s=1.0, cache_ttl_s=0.05)
    s.set_cache({"red": [{"cx": 1}]})
    assert s.get_cache() == {"red": [{"cx": 1}]}
    time.sleep(0.06)
    assert s.get_cache() == {}


def test_clear_cache():
    s = Staleness(frame_ttl_s=1.0, cache_ttl_s=1.0)
    s.set_cache({"green": [1]})
    s.clear_cache()
    assert s.get_cache() == {}
