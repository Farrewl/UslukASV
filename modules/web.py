"""web.py — WebSocket telemetri + server statis dashboard (web/index.html)."""
import asyncio
import http.server
import os
import socketserver
import threading
import json
import hmac
import secrets
import time

from . import hub

WS_HOST = "0.0.0.0"
WS_PORT = 8765
WEB_PORT = 8080

# --- auth ---
ASV_CONTROL_TOKEN = os.environ.get('ASV_CONTROL_TOKEN')
if not ASV_CONTROL_TOKEN:
    ASV_CONTROL_TOKEN = secrets.token_hex(16)
    print(f"!!! ASV_CONTROL_TOKEN (GENERATED): {ASV_CONTROL_TOKEN} !!!")
else:
    print(f"--- ASV_CONTROL_TOKEN dimuat dari environment ---")

_HERE = os.path.dirname(os.path.abspath(__file__))
_WEB_DIR = os.path.join(os.path.dirname(_HERE), "web")
_PAGE = os.path.join(_WEB_DIR, "index.html")
_FALLBACK = b"<h1>ASV</h1><p>web/index.html tidak ditemukan.</p>"


class _LoopQueue:
    """Bridges bus.publish() (thread visi) ke antrean asyncio milik event loop.

    put_nowait() dipanggil dari thread lain, jadi wajib lewat
    loop.call_soon_threadsafe(). Tidak pernah raise (drop-oldest saat penuh).
    """

    def __init__(self, loop, maxsize=8):
        self._loop = loop
        self.queue = asyncio.Queue(maxsize=maxsize)

    def put_nowait(self, item):
        def _put():
            try:
                self.queue.put_nowait(item)
            except asyncio.QueueFull:
                try: self.queue.get_nowait()
                except asyncio.QueueEmpty: pass
                try: self.queue.put_nowait(item)
                except asyncio.QueueFull: pass
        try:
            self._loop.call_soon_threadsafe(_put)
        except RuntimeError:
            pass  # loop sudah ditutup

    def get_nowait(self):
        return None  # dipanggil bus hanya saat penuh; sudah ditangani di _put


class _WsSub:
    def __init__(self, loop, maxsize=8):
        self.q = _LoopQueue(loop, maxsize)


def _check_command(raw, token, last_cmd_ts, now):
    """Validasi command WS: ukuran, rate-limit, JSON, dan token. Tidak pernah raise.

    Mengembalikan (payload|None, new_last_cmd_ts). Token dibanding dengan
    hmac.compare_digest agar aman terhadap timing side channel.
    """
    if not isinstance(raw, (str, bytes)) or not raw:
        return None, last_cmd_ts
    if len(raw) > 4096:
        return None, last_cmd_ts
    if now - last_cmd_ts < 0.5:
        return None, last_cmd_ts
    try:
        data = json.loads(raw)
    except (json.JSONDecodeError, UnicodeDecodeError, ValueError):
        return None, last_cmd_ts
    if not isinstance(data, dict):
        return None, last_cmd_ts
    if data.get("cmd") not in ("estop", "start", "set_origin"):
        return None, last_cmd_ts
    if not hmac.compare_digest(str(data.get("token", "")), token):
        return None, last_cmd_ts
    return data, now


def _serve_http():
    class H(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=_WEB_DIR, **kwargs)
        def log_message(self, *a): pass

    class S(socketserver.ThreadingTCPServer):
        allow_reuse_address = True
        daemon_threads = True

    try:
        S(("0.0.0.0", WEB_PORT), H).serve_forever()
    except OSError as e:
        print(f"PERINGATAN: dashboard lokal :{WEB_PORT} gagal ({e}).")


async def serve():
    try:
        import websockets
    except ImportError:
        print("PERINGATAN: websockets belum terpasang, dashboard saja yang jalan.")
        threading.Thread(target=_serve_http, daemon=True).start()
        await asyncio.sleep(3600)
        return

    threading.Thread(target=_serve_http, daemon=True).start()
    bus = hub.get_bus()

    async def handler(ws):
        loop = asyncio.get_running_loop()
        sub = _WsSub(loop)
        bus.add_sub(sub)
        ws_remote = ws.remote_address
        last_cmd_ts = 0.0

        async def sender():
            while True:
                item = await sub.q.queue.get()
                if not isinstance(item, dict): continue
                # whitelist channel
                if item.get("channel") not in ("asv_telemetry", "asv_vision", "asv_mission"):
                    continue
                data = item.get("data")
                if data is not None:
                    await ws.send(data)

        async def receiver():
            nonlocal last_cmd_ts
            async for raw in ws:
                payload, last_cmd_ts = _check_command(raw, ASV_CONTROL_TOKEN,
                                                      last_cmd_ts, time.monotonic())
                if payload is not None:
                    # remove secret field
                    if isinstance(payload, dict):
                        payload.pop("token", None)
                    bus.publish("asv_commands", json.dumps(payload))
                elif raw:
                    print(f"WARN: command WS ditolak dari {ws_remote}")

        tasks = {asyncio.create_task(sender()),
                 asyncio.create_task(receiver())}
        try:
            await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for t in tasks:
                t.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            bus.remove_sub(sub)

    for port in (WS_PORT, WS_PORT + 1):
        try:
            async with websockets.serve(handler, WS_HOST, port, max_queue=2):
                print(f"WebSocket  : ws://{WS_HOST}:{port}")
                print(f"Dashboard  : http://{WS_HOST}:{WEB_PORT}  (statis: web/index.html)")
                await asyncio.Future()
            break
        except OSError as e:
            print(f"PERINGATAN: WebSocket port {port} gagal bind ({e}), coba port lain.")
