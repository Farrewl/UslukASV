"""web.py — WebSocket telemetri + server statis dashboard (web/index.html)."""
import asyncio
import http.server
import json
import os
import socketserver
import threading

from . import hub

WS_HOST = "0.0.0.0"
WS_PORT = 8765
WEB_PORT = 8080

_HERE = os.path.dirname(os.path.abspath(__file__))
_PAGE = os.path.join(os.path.dirname(_HERE), "web", "index.html")

_FALLBACK = "<h1>ASV</h1><p>web/index.html tidak ditemukan.</p>"


def _page_bytes():
    try:
        with open(_PAGE, "rb") as f:
            return f.read()
    except OSError:
        return _FALLBACK.encode()


def _serve_http():
    body = _page_bytes()

    class H(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass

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
        sub = bus.pubsub()
        try:
            async def sender():
                while True:
                    msg = await asyncio.to_thread(sub.get_message, 0.25)
                    if msg is not None:
                        await ws.send(msg["data"])

            async def receiver():
                async for raw in ws:
                    try:
                        bus.push_command(json.loads(raw))
                    except Exception:
                        continue

            await asyncio.gather(sender(), receiver())
        except Exception:
            pass
        finally:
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
