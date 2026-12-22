"""cek.py - diagnosa ringan lintas OS.

Semua logika kamera/serial/Rust dipanggil dari modules/ (tidak diduplikasi).
Pemakaian:
    python modules/scripts/cek.py rust
    python modules/scripts/cek.py camera
    python modules/scripts/cek.py serial
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


def _os_hint():
    if sys.platform == "win32":
        return (
            "Windows: jalankan setup.bat, pastikan "
            "modules\\rust\\aterkia_rust.dll ada, "
            "port pakai COM* (CAP_DSHOW), dan tutup QGC/Mission Planner."
        )
    return (
        "Linux: jalankan ./setup.sh, pastikan "
        "modules/rust/libaterkia_rust.so ada, port /dev/tty* (CAP_V4L2), "
        "dan user ada di grup uucp/dialout/video."
    )


def cmd_rust():
    try:
        from modules import rust_core as rc
    except Exception as e:
        print(f"GAGAL import modules.rust_core: {e}")
        print(_os_hint())
        return 1
    if not rc.AVAILABLE:
        print("GAGAL: pustaka Rust tidak ditemukan.")
        print(rc._BUILD_HINT)
        print(_os_hint())
        return 1
    try:
        pid = rc.PID(kp=1.0, ki=0.0, kd=0.05, output_limit=0.8)
        ekf = rc.EKF(init_heading=0.0)
        pid.update(0.1, 0.033)
        ekf.predict(0.1, 0.033)
    except Exception as e:
        print(f"GAGAL verifikasi ABI Rust: {e}")
        print(_os_hint())
        return 1
    print(f"OK: {rc.LIB_PATH}")
    return 0


def cmd_camera():
    from modules import camera
    print(f"Backend kamera: {camera.backend_name()}")
    if camera._IS_WIN:
        print("Windows: kamera tidak dienumerasi lewat /dev/video*; atur CAMERA_INDEX numerik.")
        print("Pastikan izin kamera desktop aktif di Settings > Privacy > Camera.")
        return 0
    devices = camera.list_devices()
    if not devices:
        print("Tidak ada /dev/video* terdeteksi.")
        return 1
    for dev, by_id in devices:
        print(f"{dev}" + (f" -> {by_id}" if by_id else ""))
    return 0


def cmd_serial():
    from modules import mavlink
    ports = mavlink.list_candidates()
    if not ports:
        print("Tidak ada port serial kandidat.")
        print(_os_hint())
        return 1
    for port in ports:
        print(port)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="Diagnosa Aterkia ASV")
    parser.add_argument("cmd", choices=("rust", "camera", "serial"))
    args = parser.parse_args(argv)
    fn = {"rust": cmd_rust, "camera": cmd_camera, "serial": cmd_serial}[args.cmd]
    return fn()


if __name__ == "__main__":
    sys.exit(main())
