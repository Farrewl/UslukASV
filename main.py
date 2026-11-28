"""main.py — entry point headless ASV.

Logika misi ada di modules/navigator_backend.py (basis asv_backend).
Semua komputasi (nav math, fuzzy P-gain, PID, mixer, geometri gate/box)
dijalankan oleh core Rust di rust/.
"""
import asyncio
import csv
import signal
import sys
import threading

from modules import config as cfg
from modules import web
from modules.navigator_backend import NavigatorThread


def load_waypoints(path):
    waypoints = []
    try:
        with open(path, newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                row = {k.strip(): v for k, v in row.items() if k is not None}
                if not row or not row.get("lat") or not row.get("lon"):
                    continue
                waypoints.append({"lat": float(row["lat"]), "lon": float(row["lon"])})
    except Exception as e:
        print(f"Warning: gagal memuat {path}: {e}")
    return waypoints


def main():
    waypoints = load_waypoints(cfg.PLAN_FILE)
    print(f"Waypoint dimuat: {len(waypoints)}")

    worker = NavigatorThread(waypoints)
    worker.newData.connect(lambda pkt: None)  # telemetri dikirim lewat hub/web

    stop = threading.Event()

    def _shutdown(*_a):
        stop.set()
        try:
            worker.stop()
        except Exception:
            pass

    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(sig, _shutdown)
        except Exception:
            pass

    worker.start()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    task = loop.create_task(web.serve())

    try:
        while not stop.is_set():
            loop.run_until_complete(asyncio.sleep(0.2))
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        task.cancel()
        worker.stop()
        try:
            worker.wait(5000)
        except Exception:
            pass
        if worker.isRunning():
            print("PERINGATAN: worker tidak berhenti dalam 5 s; paksa keluar.")
        print("Runtime berhenti.")


if __name__ == "__main__":
    sys.exit(main())
