"""Screenshots of the live workspaces (M6, N1): starts a local live server and renders the viewer against it.

Needs a GPU, Godot (BIOHAND_GODOT, or godot on PATH) and the locally built bone geometry.
Usage: .venv/Scripts/python.exe scripts/m6_live_screenshots.py [Anatomy Muscles Neural Lesion]
Writes reports/M6/live_<tab>.png.
"""

from __future__ import annotations

import asyncio
import socket
import subprocess
import sys
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from test_p7_viewer import GODOT, GODOT_APP

from livelink.core import LiveSimulation
from livelink.server import serve_live

TABS = ("Anatomy", "Muscles", "Neural", "Lesion")


def main(tabs: list[str]) -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    loop = asyncio.new_event_loop()
    ready, stop = asyncio.Event(), asyncio.Event()
    sim = LiveSimulation()

    def run() -> None:
        asyncio.set_event_loop(loop)
        loop.run_until_complete(serve_live(port=port, sim=sim, ready=ready, stop=stop))

    th = threading.Thread(target=run, daemon=True)
    th.start()
    while not ready.is_set():
        threading.Event().wait(0.1)
    failures = 0
    try:
        for tab in tabs:
            sim.reset()
            sim.handle({"type": "set_lesion", "target": "none"})
            out = (ROOT / "reports" / "M6" / f"live_{tab.lower()}.png").resolve()
            r = subprocess.run([str(GODOT), "--path", str(GODOT_APP), "--script", "res://tools/screenshot_live.gd", "--",
                                str(port), tab, str(out)], capture_output=True, text=True, timeout=180, check=False)
            ok = "SCREENSHOT_SAVED" in r.stdout
            failures += not ok
            print(tab, "saved" if ok else "FAILED", out if ok else r.stdout[-500:] + r.stderr[-500:])
    finally:
        loop.call_soon_threadsafe(stop.set)
        th.join(30)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:] or list(TABS)))
