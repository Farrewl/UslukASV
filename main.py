"""main.py — entry point headless ASV.

Logika misi ada di modules/navigator_backend.py (basis asv_backend).
Semua komputasi (nav math, fuzzy P-gain, PID, mixer, geometri gate/box)
dijalankan oleh core Rust di rust/.
"""
import asyncio
import signal
import sys
import threading

from modules import web
from modules.navigator_backend import NavigatorThread


def main():
    worker = NavigatorThread()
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
        worker.join(5)
        if worker.is_alive():
            print("PERINGATAN: worker tidak berhenti dalam 5 s; paksa keluar.")
        print("Runtime berhenti.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
