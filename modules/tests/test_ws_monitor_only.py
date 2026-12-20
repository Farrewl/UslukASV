"""Pastikan dashboard monitor-only tidak menerima kanal command maupun token.

Tanpa hardware: server WS dipasang di port uji sendiri (8779) dengan bus in-process.
"""
import asyncio
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from modules import hub, web  # noqa: E402

TEST_PORT = 8779


async def _run():
    pytest.importorskip("websockets")
    import websockets

    bus = hub.get_bus()
    server = asyncio.create_task(web.serve())
    await asyncio.sleep(1.0)
    received = []
    try:
        async with websockets.connect(f"ws://127.0.0.1:{TEST_PORT}") as ws:
            await asyncio.sleep(0.2)
            # semua kanal non-whitelist wajib dibuang sender()
            bus.publish("asv_commands", json.dumps({"cmd": "estop", "token": "rahasia"}))
            bus.publish("asv_admin", json.dumps({"token": "rahasia"}))
            bus.publish("asv_mission", json.dumps({"type": "mission_update", "state_name": "RUNNING"}))
            deadline = asyncio.get_running_loop().time() + 1.0
            while asyncio.get_running_loop().time() < deadline:
                try:
                    received.append(await asyncio.wait_for(ws.recv(), timeout=0.25))
                except asyncio.TimeoutError:
                    continue
    finally:
        server.cancel()
        try:
            await server
        except asyncio.CancelledError:
            pass

    assert any("mission_update" in m for m in received), "asv_mission harus tetap diteruskan"
    assert not any("asv_commands" in m for m in received), "kanal command bocor ke klien"
    assert not any("asv_admin" in m for m in received), "kanal tak dikenal bocor ke klien"
    assert not any("token" in m for m in received), "token bocor ke klien"
    assert not any("estop" in m for m in received), "isi command bocor ke klien"


def test_ws_klien_tidak_menerima_kanal_command(monkeypatch):
    monkeypatch.setattr(web, "WS_PORT", TEST_PORT)
    asyncio.run(_run())


def test_whitelist_kanal_tidak_memuat_command():
    assert set(web.ALLOWED_CHANNELS) == {"asv_telemetry", "asv_vision", "asv_mission"}
    assert "asv_commands" not in web.ALLOWED_CHANNELS
