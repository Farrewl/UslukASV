"""mavlink.py — deteksi port & koneksi PX4 Pixhawk (6C) lintas platform."""
import glob
import os
import time

from pymavlink import mavutil

try:
    from serial.tools import list_ports as _list_ports
except ImportError:
    _list_ports = None

HINTS = ("px4", "pixhawk", "auterion", "holybro", "cube", "ardupilot")
SKIP = ("/dev/ttyS", "/dev/ttyAMA", "/dev/pts")
BAUDS = (57600, 115200, 921600, 460800)


def list_candidates(preferred=None):
    """Port serial yang mungkin dipakai flight controller (USB/telemetry)."""
    found = []
    if preferred and preferred != "auto":
        found.append(preferred)
    if _list_ports is not None:
        for p in _list_ports.comports():
            dev = p.device
            if dev.startswith(SKIP) or dev in found:
                continue
            desc = f"{p.description} {p.manufacturer} {p.hwid}".lower()
            score = 1 if any(h in desc for h in HINTS) else 0
            found.append(dev if score else dev)
    if os.name != "nt":
        for dev in sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")):
            if dev not in found:
                found.append(dev)
    env = os.environ.get("ASV_MAVLINK")
    if env and env not in found:
        found.insert(0, env)
    return found


def connect(preferred=None, baud=None, timeout_s=4.0):
    """Coba semua port + baud sampai ada heartbeat. Return (master, label) atau (None, err)."""
    err = "tidak ada port serial"
    for port in list_candidates(preferred):
        for rate in ([baud] if baud else BAUDS):
            try:
                master = mavutil.mavlink_connection(port, baud=rate)
            except Exception as e:
                err = f"{port}@{rate}: {e}"
                continue
            try:
                hb = master.wait_heartbeat(timeout=timeout_s)
            except TypeError:
                hb = None
            except Exception as e:
                err = f"{port}@{rate}: {e}"
                hb = None
            if hb is not None:
                print(f"PX4 terhubung: {port}@{rate} "
                      f"(sysid {master.target_system}, comp {master.target_component})")
                return master, f"{port}@{rate}"
            try:
                master.close()
            except Exception:
                pass
            err = f"{port}@{rate}: tidak ada heartbeat"
    return None, err


def request_streams(master, hz=10):
    """Minta ATTITUDE/POSISI/BATERAI rutin ke PX4."""
    try:
        master.mav.request_data_stream_send(
            master.target_system, master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL, hz, 1)
        for name in ("ATTITUDE", "GLOBAL_POSITION_INT", "SYS_STATUS",
                     "GPS_RAW_INT", "BATTERY_STATUS", "VFR_HUD"):
            mid = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}", None)
            if mid:
                master.mav.command_long_send(
                    master.target_system, master.target_component,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    mid, int(1e6 / hz), 0, 0, 0, 0, 0)
    except Exception as e:
        print(f"PERINGATAN: gagal minta stream MAVLink: {e}")
