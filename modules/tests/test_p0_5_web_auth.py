"""modules/tests/test_p0_5_web_auth.py — auth & rate-limit command WS."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import web


def _now():
    import time
    return time.monotonic()


def test_command_without_token_rejected():
    payload, ts = web._check_command('{"cmd":"estop"}', "sekret", 0.0, 1.0)
    assert payload is None


def test_command_wrong_token_rejected():
    payload, ts = web._check_command(
        '{"cmd":"estop","token":"salah"}', "sekret", 0.0, 1.0)
    assert payload is None


def test_command_valid_token_accepted():
    payload, ts = web._check_command(
        '{"cmd":"estop","token":"sekret"}', "sekret", 0.0, 1.0)
    assert payload is not None
    assert payload["cmd"] == "estop"


def test_malformed_json_rejected_without_raise():
    payload, ts = web._check_command("tidak-json", "sekret", 0.0, 1.0)
    assert payload is None


def test_oversize_rejected():
    payload, ts = web._check_command("x" * 5000, "sekret", 0.0, 1.0)
    assert payload is None


def test_rate_limit():
    payload, ts = web._check_command(
        '{"cmd":"start","token":"sekret"}', "sekret", 0.0, 1.0)
    assert payload is not None
    payload, ts2 = web._check_command(
        '{"cmd":"start","token":"sekret"}', "sekret", ts, 1.2)
    assert payload is None  # terlalu cepat (< 0.5 s)


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_") and callable(v)]
    failed = 0
    import traceback
    for t in tests:
        try:
            t()
            print(f"PASS {t.__name__}")
        except Exception:
            failed += 1
            print(f"FAIL {t.__name__}")
            traceback.print_exc()
    import sys as _sys
    _sys.exit(1 if failed else 0)
