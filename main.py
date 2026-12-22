"""main.py — entry point headless ASV.

Logika misi ada di modules/navigator_backend.py (basis asv_backend).
Semua komputasi (nav math, fuzzy P-gain, PID, mixer, geometri gate/box)
dijalankan oleh core Rust di modules/rust/.
"""
import os

# Batasi thread BLAS/OpenMP/OpenCV sebelum modul berat (numpy/opencv) diimpor,
# supaya thread kontrol 30 Hz tidak kelaparan CPU di NUC/laptop kecil.
os.environ.setdefault("OMP_NUM_THREADS", "2")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("ASV_CV_THREADS", "2")

import argparse
import asyncio
import signal
import sys
import threading


def _parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Aterkia ASV - navigasi otonom visual")
    parser.add_argument(
        "--mavlink", metavar="ALAMAT", default=None,
        help="alamat MAVLink: path serial (/dev/tty* atau COM*) atau URI "
             "udp:/udpin:/udpout:/tcp: (mis. udpin:127.0.0.1:14540); default auto-scan serial USB",
    )
    parser.add_argument(
        "--cam", metavar="PATH_ATAU_INDEX", default=None,
        help="kamera utama: path perangkat (mis. /dev/video10) atau index angka; "
             "default target kamera konfigurasi",
    )
    return parser.parse_args(argv)

def main(argv=None):
    args = _parse_args(argv)
    try:
        from modules import web
        from modules.navigator_backend import NavigatorThread
        worker = NavigatorThread(camera_override=args.cam, mavlink_override=args.mavlink)
    except Exception as e:
        print(f"FATAL: {e}")
        return 1
    stop = threading.Event()

    def _shutdown(*_a):
        stop.set()
        try:
            worker.stop()
        except Exception:
            pass

    for name in ("SIGINT", "SIGTERM"):
        sig = getattr(signal, name, None)
        if sig is None:
            continue
        try:
            signal.signal(sig, _shutdown)
        except (ValueError, OSError, AttributeError):
            pass

    worker.start()
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    task = loop.create_task(web.serve())

    try:
        while not stop.is_set():
            if not worker.is_alive():
                print("FATAL: navigator berhenti.")
                stop.set()
                break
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
