"""Local WebSocket server for the M6 live link (protocol in docs/LIVE_LINK.md).

It binds to the loopback interface only and refuses any other address: the simulation is not exposed to the
network. All clients share one simulation. Each tick advances the simulation by the elapsed wall time
(at most ``max_tick_s`` of simulated time), then sends one frame to every client and waits for the next tick. A late
server does not wait: it sends fewer frames first, and only then runs slower than real time. It says so
(``realtime_factor``) and never skips physics.

Usage: .venv/Scripts/python.exe scripts/biohand.py live [--port 8765]
"""

from __future__ import annotations

import asyncio
import json
import time
from typing import Any

from websockets.asyncio.server import ServerConnection, serve
from websockets.exceptions import ConnectionClosed

from livelink.core import LiveSimulation

LOOPBACK = ("127.0.0.1", "localhost", "::1")
MAX_MESSAGE_BYTES = 64 * 1024


def check_host(host: str) -> None:
    if host not in LOOPBACK:
        raise ValueError(f"the live link binds to the loopback interface only, not {host!r}")


async def serve_live(host: str = "127.0.0.1", port: int = 8765, fps: float = 30.0, max_tick_s: float = 0.1,
                     sim: LiveSimulation | None = None, ready: asyncio.Event | None = None,
                     stop: asyncio.Event | None = None) -> None:
    """Run until ``stop`` is set (forever if None)."""
    check_host(host)
    sim = sim or LiveSimulation()
    clients: set[ServerConnection] = set()
    dt = float(sim.session.model.opt.timestep)
    max_steps = max(1, round(max_tick_s / dt))

    async def handler(ws: ServerConnection) -> None:
        clients.add(ws)
        try:
            await ws.send(json.dumps(sim.hello()))
            async for raw in ws:
                reply: dict[str, Any] = sim.handle_text(raw if isinstance(raw, str) else raw.decode("utf-8", "replace"))
                await ws.send(json.dumps(reply))
        except ConnectionClosed:
            pass
        finally:
            clients.discard(ws)

    async with serve(handler, host, port, max_size=MAX_MESSAGE_BYTES):
        if ready is not None:
            ready.set()
        seq, last = 0, time.perf_counter()
        while stop is None or not stop.is_set():
            pause = last + 1.0 / fps - time.perf_counter()
            if pause > 0:
                await asyncio.sleep(pause)
            else:                        # late: no pause (the shortest one takes 16 ms on Windows), but let commands arrive
                for _ in range(8):
                    await asyncio.sleep(0)
            now = time.perf_counter()
            wall, last = now - last, now
            steps = sim.step(min(max_steps, max(1, round(wall / dt))))
            factor = steps * dt / wall if wall > 0 else 0.0
            if clients:
                seq += 1
                text = json.dumps(sim.frame_message(seq, factor))
                for ws in list(clients):
                    try:
                        await ws.send(text)
                    except ConnectionClosed:
                        clients.discard(ws)


def main(host: str = "127.0.0.1", port: int = 8765) -> None:
    check_host(host)
    print(f"BioHand live link on ws://{host}:{port} (loopback only). Ctrl+C stops it.", flush=True)
    try:
        asyncio.run(serve_live(host, port))
    except KeyboardInterrupt:
        pass
