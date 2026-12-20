"""Repro bug streaming WS: klien tersambung lalu putus / pesan hilang.

Jalankan tanpa hardware:
    python modules/tests/repro_ws_stream.py
Exit 0 = sehat (koneksi bertahan, pesan mengalir). Exit 1 = bug terlihat.
"""
import asyncio
import json
import os
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)

from modules import hub, web  # noqa: E402

PUBLISH_N = 100
PUBLISH_HZ = 20
RECV_WINDOW_S = 3.0
MIN_MSG = 20


def _telemetry(i):
    return json.dumps({"type": "telemetry", "data": {
        "state": "VISION_NAV", "yaw": float(i), "roll": 0.0, "pitch": 0.0,
        "lat": None, "lon": None, "voltage": None, "battery_pct": None,
        "groundspeed": None, "gps_fix": None, "gps_sats": None,
        "geofence": "UNKNOWN", "fsm_state": "RUNNING", "mavlink": "-",
        "armed": False, "mode": None, "signal_ms": 0,
    }})


def _publisher():
    bus = hub.get_bus()
    for i in range(PUBLISH_N):
        bus.publish("asv_telemetry", _telemetry(i))
        time.sleep(1.0 / PUBLISH_HZ)


async def _run():
    import websockets

    server = asyncio.create_task(web.serve())
    await asyncio.sleep(1.0)

    got = 0
    closed_early = False
    try:
        async with websockets.connect("ws://127.0.0.1:8765") as ws:
            threading.Thread(target=_publisher, daemon=True).start()
            deadline = time.monotonic() + RECV_WINDOW_S
            while time.monotonic() < deadline:
                try:
                    raw = await asyncio.wait_for(ws.recv(), timeout=0.5)
                except asyncio.TimeoutError:
                    continue
                except Exception as e:  # close dari server
                    closed_early = True
                    print(f"CLOSED_EARLY: {type(e).__name__}")
                    break
                try:
                    msg = json.loads(raw)
                except Exception:
                    continue
                if msg.get("type") == "telemetry":
                    got += 1
    finally:
        server.cancel()
    ok = got >= MIN_MSG and not closed_early
    print(f"RECEIVED={got} CLOSED_EARLY={closed_early} -> {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(_run()))
