"""mavlink.py — deteksi port & koneksi PX4 Pixhawk (6C) di Linux/Windows."""
import glob
import os
import socket
import sys
import threading
import time

from pymavlink import mavutil

try:
    from serial.tools import list_ports as _list_ports
except ImportError:
    _list_ports = None

_IS_WIN = sys.platform == "win32"

HINTS = ("px4", "pixhawk", "auterion", "holybro", "cube", "ardupilot")
# Windows: deskripsi/VID-PID driver USB-serial umum untuk flight controller
WIN_HINTS = HINTS + ("fmuv", "stm", "usb serial", "usb-serial", "ftdi", "cp210", "ch340")
SKIP = ("/dev/ttyS", "/dev/ttyAMA", "/dev/pts")
BAUDS = (115200, 57600, 921600, 460800)


def _windows_candidates(found):
    """Pindai port COM* via pyserial; Pixhawk/FMU/USB-serial diprioritaskan."""
    out = []
    if _list_ports is None:
        return out
    scored = []
    for p in _list_ports.comports():
        dev = getattr(p, "device", "") or ""
        if not dev or dev in found or dev in out:
            continue
        product = getattr(p, "product", "") or ""
        desc = f"{p.description or ''} {p.manufacturer or ''} {p.hwid or ''} {product}".lower()
        score = 0
        if any(h in desc for h in WIN_HINTS):
            score += 2
        if dev.upper().startswith("COM"):
            score += 1
        scored.append((score, dev))
    scored.sort(key=lambda t: (-t[0], t[1]))
    for _, dev in scored:
        out.append(dev)
    return out


def list_candidates(preferred=None):
    """Port serial yang mungkin dipakai flight controller (USB/telemetry).

    Linux  : /dev/serial/by-id/* (stabil antar-reboot), lalu ttyACM*/ttyUSB*,
             lalu hasil enumerasi pyserial sebagai pelengkap.
    Windows: pyserial comports() -> COM* dengan deskripsi Pixhawk/PX4/FMU/
             USB-serial lebih dulu, sisanya menyusul.
    """
    found = []
    if preferred and preferred != "auto":
        found.append(preferred)

    if _IS_WIN:
        for dev in _windows_candidates(found):
            if dev not in found:
                found.append(dev)
    else:
        # 1) by-id: nama stabil, tidak berubah saat kabel dicabut-pasang
        for dev in sorted(glob.glob("/dev/serial/by-id/*")):
            if dev not in found:
                found.append(dev)

        # 2) node CDC-ACM (Pixhawk USB) dan USB-serial (telemetry radio)
        for dev in sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")):
            if dev not in found:
                found.append(dev)

        # 3) pelengkap: deskripsi perangkat dari pyserial, perangkat berbobot dulu
        if _list_ports is not None:
            scored = []
            for p in _list_ports.comports():
                dev = p.device
                if dev.startswith(SKIP) or dev in found:
                    continue
                desc = f"{p.description} {p.manufacturer} {p.hwid}".lower()
                score = 1 if any(h in desc for h in HINTS) else 0
                scored.append((score, dev))
            scored.sort(key=lambda t: t[0], reverse=True)
            for _, dev in scored:
                found.append(dev)

    env = os.environ.get("ASV_MAVLINK")
    if env and env not in found:
        found.insert(0, env)
    if _IS_WIN:
        # Path Unix tidak pernah valid di Windows (mis. env lama dari Linux).
        found = [p for p in found if not str(p).startswith("/dev/")]
    return found


MAVLINK_SOURCE_SYSTEM = 241  # source khusus, tidak bercampur dengan QGC (sysid 255)


URI_PREFIXES = ("udp:", "udpin:", "udpout:", "tcp:")

def is_connection_uri(value):
    return isinstance(value, str) and value.strip().lower().startswith(URI_PREFIXES)

def _is_autopilot_heartbeat(msg, own_system):
    """Heartbeat dari autopilot (PX4), bukan loopback/gcs milik kita sendiri.

    PX4: srcSystem=1, srcComponent=1, autopilot=MAV_AUTOPILOT_PX4 (12).
    QGC/MAVProxy mengirim autopilot=MAV_AUTOPILOT_INVALID (8) -> ditolak.
    Loopback source_system sendiri dan component 0 -> ditolak.
    """
    if msg is None or msg.get_type() != 'HEARTBEAT':
        return False
    if msg.get_srcSystem() == own_system:
        return False
    if getattr(msg, 'get_srcComponent', lambda: 1)() == 0:
        return False
    if msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_INVALID:
        return False
    return True


def _wait_autopilot_heartbeat(master, own_system, timeout_s):
    """Cari heartbeat autopilot yang valid; None bila habis waktu."""
    deadline = time.monotonic() + float(timeout_s)
    while time.monotonic() < deadline:
        try:
            msg = master.recv_match(type='HEARTBEAT', blocking=True, timeout=0.2)
        except Exception:
            return None
        if _is_autopilot_heartbeat(msg, own_system):
            return msg
    return None


def _connect_uri(uri, timeout_s, source_system, quiet=False):
    """Koneksi langsung URI MAVLink (UDP/TCP) tanpa scan serial/baud."""
    try:
        master = mavutil.mavlink_connection(uri, source_system=source_system)
    except Exception as e:
        err = f"{uri}: {e}"
        if not quiet:
            print(f"ERROR: gagal membuka MAVLink {err}")
        return None, err
    hb = _wait_autopilot_heartbeat(master, source_system, timeout_s)
    if hb is None:
        try:
            master.close()
        except Exception:
            pass
        err = f"{uri}: tidak ada heartbeat"
        if not quiet:
            print(f"ERROR: MAVLink tidak terdeteksi ({err})")
        return None, err
    tgt_sys = hb.get_srcSystem()
    tgt_comp = hb.get_srcComponent() or 1
    master.target_system = tgt_sys
    master.target_component = tgt_comp
    print(f"PX4 terhubung: {uri} "
          f"(target sysid {tgt_sys}, comp {tgt_comp}, autopilot {hb.autopilot})")
    return master, uri


def connect(preferred=None, baud=None, timeout_s=4.0, source_system=MAVLINK_SOURCE_SYSTEM,
            quiet=False):
    """Coba semua port + baud sampai ada heartbeat. Return (master, label) atau (None, err)."""
    if is_connection_uri(preferred):
        return _connect_uri(preferred.strip(), timeout_s, source_system, quiet=quiet)
    err = "tidak ada port serial"
    for port in list_candidates(preferred):
        for rate in ([baud] if baud else BAUDS):
            try:
                master = mavutil.mavlink_connection(port, baud=rate, source_system=source_system)
            except PermissionError:
                if _IS_WIN:
                    err = (f"{port}@{rate}: port COM* sedang dipakai aplikasi lain. "
                           f"Tutup QGroundControl / Mission Planner / agen serial lain, lalu coba lagi.")
                else:
                    err = (f"{port}@{rate}: izin ditolak. Tambahkan user ke grup serial Linux: "
                           f"sudo usermod -aG uucp $USER (Arch/CachyOS) atau "
                           f"sudo usermod -aG dialout $USER (Ubuntu/Debian), lalu login ulang.")
                if not quiet:
                    print(f"PERINGATAN: {err}")
                continue
            except Exception as e:
                err = f"{port}@{rate}: {e}"
                continue
            hb = _wait_autopilot_heartbeat(master, source_system, timeout_s)
            if hb is not None:
                # Jangan pakai source_system/source_component lokal (241/0):
                # itu sysid kita sendiri, bukan target Pixhawk.
                tgt_sys = hb.get_srcSystem()
                tgt_comp = hb.get_srcComponent() or 1
                master.target_system = tgt_sys
                master.target_component = tgt_comp
                print(f"PX4 terhubung: {port}@{rate} "
                      f"(target sysid {tgt_sys}, comp {tgt_comp}, autopilot {hb.autopilot})")
                return master, f"{port}@{rate}"
            try:
                master.close()
            except Exception:
                pass
            err = f"{port}@{rate}: tidak ada heartbeat"
    if not quiet:
        print(f"ERROR: Pixhawk tidak terdeteksi ({err}). Periksa kabel USB dan port serial.")
    return None, err


def request_streams(master, hz=10):
    """Minta ATTITUDE/POSISI/BATERAI rutin ke PX4 (target_component=1)."""
    try:
        tgt_sys = master.target_system or 1
        tgt_comp = master.target_component or 1
        master.target_component = tgt_comp
        master.mav.request_data_stream_send(
            tgt_sys, tgt_comp, mavutil.mavlink.MAV_DATA_STREAM_ALL, hz, 1)
        # MAV_CMD_SET_MESSAGE_INTERVAL eksplisit: sebagian build PX4 tidak
        # mengirim GPS/BATTERY bila hanya mengandalkan DATA_STREAM_ALL.
        for name in ("ATTITUDE", "SYS_STATUS", "BATTERY_STATUS",
                     "GPS_RAW_INT", "GLOBAL_POSITION_INT", "VFR_HUD"):
            mid = getattr(mavutil.mavlink, f"MAVLINK_MSG_ID_{name}", None)
            if mid:
                master.mav.command_long_send(
                    tgt_sys, tgt_comp,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                    mid, int(1e6 / hz), 0, 0, 0, 0, 0)
    except Exception as e:
        print(f"PERINGATAN: gagal minta stream MAVLink: {e}")


class MavlinkForwarder:
    """Jembatan serial Pixhawk <-> UDP QGC, tanpa MAVProxy.

    Downlink : setiap msg MAVLink dari serial dikirim ke GCS_IP:GCS_PORT dan
               alamat QGC terakhir yang mengirim paket.
    Uplink   : paket mentah dari QGC ditulis apa adanya ke serial Pixhawk.
    """

    def __init__(self, master, gcs_ip="127.0.0.1", gcs_port=14550, write_lock=None,
                 allowed_ip=None):
        self.master = master
        self.gcs = (gcs_ip, int(gcs_port))
        self.allowed_ip = allowed_ip or gcs_ip
        self.qgc_addr = (self.allowed_ip, int(gcs_port)) if self.allowed_ip not in ('', '0.0.0.0') else None
        self.lock = write_lock or threading.Lock()
        self.running = False
        self.sock = None
        self.thread = None

    def start(self):
        if self.running:
            return
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.setblocking(False)
        self.running = True
        self.thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.thread.start()

    def downlink(self, msg):
        if not self.running or self.sock is None:
            return
        try:
            data = msg.get_msgbuf()
        except Exception:
            return
        if not data:
            return
        targets = [self.gcs]
        if self.qgc_addr and self.qgc_addr not in targets:
            targets.append(self.qgc_addr)
        for addr in targets:
            try:
                self.sock.sendto(data, addr)
            except OSError:
                pass

    def _rx_loop(self):
        while self.running:
            try:
                data, addr = self.sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                time.sleep(0.001)
                continue
            except OSError:
                break
            if not data:
                continue
            # Hanya terima uplink dari IP operator/GCS yang tervalidasi
            if self.allowed_ip and self.allowed_ip not in ('', '0.0.0.0') and addr[0] != self.allowed_ip:
                continue
            self.qgc_addr = addr
            with self.lock:
                try:
                    self.master.write(data)
                except Exception:
                    pass

    def stop(self):
        self.running = False
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None
