"""Pastikan klien WS monitor-only tidak pernah menerima command/token.

Tanpa hardware: server WS dijalankan di loopback dengan bus in-process.
"""
import asyncio
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import hub, web  # noqa: E402


async def _run():
    websockets = pytest.importorskip("websockets")
    bus = hub.get_bus()
    server = asyncio.create_task(web.serve())
    await asyncio.sleep(1.0)
    received = []
    try:
        async with websockets.connect("ws://127.0.0.1:8765") as ws:
            await asyncio.sleep(0.2)
            bus.publish("asv_commands", json.dumps({"cmd": "start", "token": "rahasia"}))
            bus.publish("asv_open_channel", json.dumps({"token": "rahasia"}))
            bus.publish("asv_telemetry", json.dumps({"type": "telemetry", "data": {}}))
            deadline = asyncio.get_running_loop().time() + 1.5
            while asyncio.get_running_loop().time() < deadline:
                try:
                    received.append(await asyncio.wait_for(ws.recv(), timeout=0.3))
                except asyncio.TimeoutError:
                    continue

            # jalur receiver: token wajib dibuang sebelum publish ke bus
            captured = []
            sub = bus.pubsub()
            orig = web._check_command
            web._check_command = lambda raw, tok, ts, now: ({"cmd": "start", "token": "rahasia"}, 0.0)
            try:
                await ws.send('{"cmd":"start","token":"rahasia"}')
                await asyncio.sleep(0.4)
            finally:
                web._check_command = orig
                bus.remove_sub(sub)
            while True:
                msg = sub.get_message(0.05)
                if msg is None:
                    break
                captured.append(msg)
    finally:
        server.cancel()
        try:
            await server
        except asyncio.CancelledError:
            pass

    assert any('"telemetry"' in m for m in received), "telemetry harus tetap terkirim"
    assert not any("asv_commands" in m for m in received), "command bocor ke klien"
    assert not any("token" in m for m in received), "token bocor ke klien"
    assert captured, "receiver tidak mem-publish command"
    for msg in captured:
        payload = json.loads(msg["data"])
        assert "token" not in payload, "token tidak boleh masuk bus"


def test_ws_client_tidak_menerima_command_atau_token():
    asyncio.run(_run())
