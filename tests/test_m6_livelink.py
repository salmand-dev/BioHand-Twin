"""M6: live link. The core is checked directly; the server over a local socket."""

import asyncio
import json
import re
import socket
import time
from pathlib import Path

import jsonschema
import numpy as np
import pytest

from livelink.server import check_host
from simulation.api import load_schema
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")
COMMAND = load_schema("live_command")

VALID = [
    {"type": "set_excitation", "values": {"FDP2_r": 0.4}},
    {"type": "set_group", "group": "wrist_flexors", "value": 1},
    {"type": "set_mode", "mode": "neural"},
    {"type": "set_neural", "delay_steps": 40, "feedback": False},
    {"type": "reset"},
    {"type": "pause", "paused": True},
]
INVALID = [
    {"type": "set_excitation", "values": {"FDP2_r": 1.5}},
    {"type": "set_excitation", "values": {}},
    {"type": "set_group", "group": "wrist_flexors"},
    {"type": "set_mode", "mode": "ai"},
    {"type": "set_neural"},
    {"type": "set_neural", "delay_steps": 241},
    {"type": "set_neural", "reflex_gain_scale": -1},
    {"type": "reset", "extra": 1},
    {"type": "apply_force", "joint": "flexion_r"},
]


@pytest.mark.parametrize("msg", VALID)
def test_valid_commands_pass_the_schema(msg):
    jsonschema.validate(msg, COMMAND)


@pytest.mark.parametrize("msg", INVALID)
def test_invalid_commands_fail_the_schema(msg):
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate(msg, COMMAND)


def test_server_binds_to_loopback_only():
    for host in ("127.0.0.1", "localhost", "::1"):
        check_host(host)
    for host in ("0.0.0.0", "192.168.1.5", ""):
        with pytest.raises(ValueError):
            check_host(host)


def test_livelink_writes_only_ctrl():
    pattern = re.compile(r"\.data\.(\w+)\s*(\[[^\]]*\])?\s*[+\-*/]?=(?!=)")
    bad = re.compile(r"\b(qfrc_applied|xfrc_applied|actuator_gainprm|actuator_biasprm|act)\s*(\[[^\]]*\])?\s*[+\-*/]?=(?!=)")
    written, forbidden = set(), []
    for p in (ROOT / "livelink").glob("*.py"):
        for i, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
            code = line.split("#")[0]
            written.update(m.group(1) for m in pattern.finditer(code))
            if bad.search(code):
                forbidden.append(f"{p.name}:{i}")
    assert written == {"ctrl"} and forbidden == []


# ---------- core, on the model ----------

@pytest.fixture(scope="module")
def sim():
    from livelink.core import LiveSimulation
    return LiveSimulation()


@needs_model
def test_hello_describes_the_session(sim):
    h = sim.hello()
    assert h["protocol"] == 1 and h["modes"] == ["muscle", "neural"] and len(h["actuators"]) == 45
    assert h["neural"]["gains"] == json.loads((ROOT / "reports/M3/neural_experiments.json").read_text())[
        "gain_selection"]["selected"]
    assert set(h["sources"]) >= {"frame", "neural.controller", "neural.reflex", "neural.motor_units"}
    jsonschema.validate(sim.frame_message(0, 1.0)["frame"], load_schema("telemetry_frame"))


@needs_model
def test_muscle_mode_equals_plain_mujoco(sim):
    import mujoco
    sim.handle({"type": "set_mode", "mode": "muscle"})
    sim.reset()
    assert sim.handle({"type": "set_group", "group": "finger_flexors", "value": 0.6})["type"] == "ack"
    assert sim.handle({"type": "set_excitation", "values": {"EDC2_r": 0.2}})["type"] == "ack"
    sim.step(300)
    m = sim.muscle.model
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    u = sim.excitation.copy()
    for _ in range(300):
        d.ctrl[:] = u
        mujoco.mj_step(m, d)
    assert np.array_equal(sim.muscle.data.qpos, d.qpos) and np.array_equal(sim.muscle.data.act, d.act)


@needs_model
def test_neural_mode_equals_the_m3_loop(sim):
    import mujoco

    from neuromuscular.controllers import PIDStaticOpt
    from neuromuscular.loop import NeuromuscularLoop
    from neuromuscular.sensors import ChannelSpec, SensorSuite
    sim.handle({"type": "set_mode", "mode": "neural"})
    sim.reset()
    assert sim.handle({"type": "set_neural", "delay_steps": 20, "target_flexion_rad": 0.3})["type"] == "ack"
    sim.step(1600)
    m = sim.neural.model
    spec = ChannelSpec(delay_steps=20)
    ctrl = PIDStaticOpt({"flexion_r": 0.3, "deviation_r": 0.0}, sim.gains["kp"], sim.gains["ki"], sim.gains["kd"],
                        braced=sim.braced)
    loop = NeuromuscularLoop(m, ctrl, SensorSuite(m, {"joint_position": spec, "joint_velocity": spec}))
    d = mujoco.MjData(m)
    loop.reset(d)
    for _ in range(1600):
        loop.step(d)
    assert np.array_equal(sim.neural.data.qpos, d.qpos)
    nb = sim.frame_message(1, 1.0)["neural"]
    assert nb["delay_s"] == pytest.approx(0.01) and nb["sensed_flexion_rad"] is not None
    assert nb["target_flexion_rad"] == 0.3 and abs(nb["error_rad"]) < 0.05


@needs_model
def test_rejected_commands_change_nothing(sim):
    sim.handle({"type": "set_mode", "mode": "muscle"})
    sim.reset()
    before = (sim.state(), sim.muscle.data.qpos.copy(), sim.excitation.copy())
    for bad in ({"type": "set_excitation", "values": {"NOPE_r": 0.1}}, {"type": "set_group", "group": "nope", "value": 1},
                {"type": "set_neural", "delay_steps": 3}, {"type": "set_excitation", "values": {"FDP2_r": 2}}):
        r = sim.handle(bad)
        assert r["type"] == "error" and r["message"]
    assert sim.handle_text("{not json")["type"] == "error"
    sim.handle({"type": "set_mode", "mode": "neural"})
    assert sim.handle({"type": "set_neural", "target_flexion_rad": 5.0})["type"] == "error"
    sim.handle({"type": "set_mode", "mode": "muscle"})
    assert sim.state() == before[0] and np.array_equal(sim.muscle.data.qpos, before[1])
    assert np.array_equal(sim.excitation, before[2])


@needs_model
def test_pause_and_pool_telemetry(sim):
    sim.handle({"type": "set_mode", "mode": "neural"})
    sim.reset()
    sim.handle({"type": "pause", "paused": True})
    t = sim.neural.data.time
    assert sim.step(50) == 0 and sim.neural.data.time == t
    sim.handle({"type": "pause", "paused": False})
    sim.handle({"type": "set_neural", "motor_unit_pool": True})
    sim.step(100)
    nb = sim.frame_message(2, 1.0)["neural"]
    assert nb["units_total"] == 120
    assert all(0 <= r["units_recruited"] <= 120 for r in nb["wrist_muscles"].values())
    sim.reset()


# ---------- server over a local socket ----------

def _free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


@needs_model
def test_server_round_trip(sim):
    from websockets.asyncio.client import connect

    from livelink.server import serve_live
    sim.handle({"type": "set_mode", "mode": "muscle"})
    sim.reset()
    port = _free_port()

    async def run():
        ready, stop = asyncio.Event(), asyncio.Event()
        task = asyncio.create_task(serve_live(port=port, sim=sim, ready=ready, stop=stop))
        await asyncio.wait_for(ready.wait(), 30)
        got = {"hello": None, "ack": None, "frames": [], "error": None}
        async with connect(f"ws://127.0.0.1:{port}") as ws:
            got["hello"] = json.loads(await ws.recv())
            await ws.send(json.dumps({"type": "set_group", "group": "wrist_flexors", "value": 0.8}))
            await ws.send("not json")
            while len(got["frames"]) < 3 or got["ack"] is None or got["error"] is None:
                msg = json.loads(await asyncio.wait_for(ws.recv(), 30))
                if msg["type"] == "frame":
                    got["frames"].append(msg)
                else:
                    got[msg["type"]] = msg
        stop.set()
        await asyncio.wait_for(task, 30)
        return got

    got = asyncio.run(run())
    assert got["hello"]["type"] == "hello" and got["ack"]["state"]["excitation"]["FCR_r"] == 0.8
    assert got["error"]["message"].startswith("not JSON")
    seqs = [f["seq"] for f in got["frames"]]
    assert seqs == sorted(seqs) and got["frames"][-1]["realtime_factor"] > 0
    jsonschema.validate(got["frames"][-1]["frame"], load_schema("telemetry_frame"))
    assert got["frames"][-1]["frame"]["muscles"]["FCR_r"]["control"] == pytest.approx(0.8)
    sim.reset()


@needs_model
def test_a_late_server_still_answers_and_says_that_it_is_late(sim, monkeypatch):
    """Every step is made slow, so that the simulation cannot keep up. No tick may cover more than 0.1 s."""
    from websockets.asyncio.client import connect

    from livelink.server import serve_live
    sim.handle({"type": "set_mode", "mode": "muscle"})
    sim.reset()
    dt, ticks, step = float(sim.session.model.opt.timestep), [], sim.step

    def slow_step(n):
        ticks.append(n)
        time.sleep(1.5 * n * dt)
        return step(n)

    monkeypatch.setattr(sim, "step", slow_step)
    port = _free_port()

    async def run():
        ready, stop = asyncio.Event(), asyncio.Event()
        task = asyncio.create_task(serve_live(port=port, sim=sim, ready=ready, stop=stop))
        await asyncio.wait_for(ready.wait(), 30)
        async with connect(f"ws://127.0.0.1:{port}") as ws:
            await ws.recv()
            for _ in range(8):                          # by now the server is late
                frame = json.loads(await asyncio.wait_for(ws.recv(), 30))
            await ws.send(json.dumps({"type": "set_group", "group": "wrist_flexors", "value": 0.7}))
            for waited in range(8):
                msg = json.loads(await asyncio.wait_for(ws.recv(), 30))
                if msg["type"] == "ack":
                    break
        stop.set()
        await asyncio.wait_for(task, 30)
        return frame, waited, msg

    frame, waited, msg = asyncio.run(run())
    assert frame["realtime_factor"] < 0.95 and max(ticks) == round(0.1 / dt)
    assert msg["type"] == "ack" and waited <= 4
    sim.reset()


# ---------- Godot viewer against a real server ----------

def _expected_actuators(nerve: str) -> list:
    """Independent of the GDScript: actuators of the muscles a nerve supplies, from the M1 YAML files."""
    import yaml
    cat = yaml.safe_load((ROOT / "data/anatomy/muscle_catalog.yaml").read_text(encoding="utf-8"))
    inn = yaml.safe_load((ROOT / "data/anatomy/innervation.yaml").read_text(encoding="utf-8"))
    acts = {m["id"]: [a for p in m["parts"] for a in p.get("actuators", [])] for m in cat["muscles"]}
    part_acts = {p["id"]: p.get("actuators", []) for m in cat["muscles"] for p in m["parts"]}
    out = set()
    for link in inn["links"]:
        if link["nerve"] == nerve:
            for mid in link.get("muscles", []):          # muscle-level link: every actuator of the muscle
                out.update(acts[mid])
            for part in link.get("parts", []):           # part-level link: only that part's actuators
                out.update(part_acts[part])
    return sorted(out)


@needs_model
def test_godot_viewer_live_mode():
    import subprocess
    import threading

    from test_p7_viewer import GODOT, GODOT_APP
    if not (GODOT.is_file() and (GODOT_APP / "local_assets" / "myohand_fragment.glb").is_file()):
        pytest.skip("Godot or the local bone geometry is not available")
    from livelink.core import LiveSimulation
    from livelink.server import serve_live
    port = _free_port()
    loop = asyncio.new_event_loop()
    ready, stop = asyncio.Event(), asyncio.Event()
    sim = LiveSimulation()

    def run():
        asyncio.set_event_loop(loop)
        loop.run_until_complete(serve_live(port=port, sim=sim, ready=ready, stop=stop))

    th = threading.Thread(target=run, daemon=True)
    th.start()
    try:
        for _ in range(300):
            if ready.is_set():
                break
            threading.Event().wait(0.1)
        r = subprocess.run([str(GODOT), "--headless", "--path", str(GODOT_APP), "--script", "res://tools/check_live.gd",
                            "--", f"--port={port}"], check=False, capture_output=True, text=True, timeout=240)
    finally:
        loop.call_soon_threadsafe(stop.set)
        th.join(30)
    line = next((x for x in r.stdout.splitlines() if x.startswith("CHECK_JSON ")), None)
    assert line, r.stdout[-3000:] + r.stderr[-3000:]
    out = json.loads(line[len("CHECK_JSON "):])
    assert "SCRIPT ERROR" not in r.stdout + r.stderr, (r.stdout + r.stderr)[-3000:]
    assert out["tabs"] == ["View", "Anatomy", "Muscles", "Neural"]
    assert out["ulnar_highlight"] == _expected_actuators("ulnar") and out["ulnar_info_mentions_schematic"]
    assert out["median_highlight"] == _expected_actuators("median")
    # Gray 1918, p. 465: lumbricals 1-2 median, 3-4 ulnar (part-level links); FDP shared, no split by digit
    assert {"LU_RB2_r", "LU_RB3_r"} <= set(out["median_highlight"]) and not {"LU_RB2_r", "LU_RB3_r"} & set(out["ulnar_highlight"])
    assert {"LU_RB4_r", "LU_RB5_r"} <= set(out["ulnar_highlight"])
    assert {"FDP2_r", "FDP5_r"} <= set(out["ulnar_highlight"]) & set(out["median_highlight"])
    assert out["ulnar_info_mentions_shared"]
    assert "FDP2_r" in out["fdp_highlight"] and out["fdp_info_has_page"]
    assert out["refuses_remote_url"] and out["hello"] and out["frames"] and out["recorded_playback_stopped"]
    assert out["group_reaches_ctrl"] and out["force_plot_points"] > 3
    assert out["neural_mode"] and out["delay_applied"] and out["delay_slider_shows"] == 40
    assert out["readout_has_sources"] and out["rejection_shown"] and out["realtime_factor"] > 0
    assert out["paused_history_constant"] and out["reset_restarts_history"]
    assert out["lesion_targets_listed"] == 8                        # "No lesion" + 7 nerves and branches
    assert out["lesion_applied"] and out["lesion_text_has_extension"] and out["lesion_text_mentions_not_represented"]
    assert out["lesion_removed"] and out["lesion_dropdown_synced"] and out["lesion_text_no_negative_zero"]
    assert out["recorded_again"]


@needs_model
def test_server_messages_follow_their_schema(sim):
    """Every kind of server message validates against schemas/live_message.schema.json."""
    schema = load_schema("live_message")
    sim.handle({"type": "set_mode", "mode": "muscle"})
    sim.reset()
    msgs = [sim.hello(), sim.frame_message(1, 1.0), sim.handle({"type": "pause", "paused": False}),
            sim.handle({"type": "nope"}), sim.handle_text("{bad")]
    sim.handle({"type": "set_mode", "mode": "neural"})
    sim.handle({"type": "set_neural", "motor_unit_pool": True})
    sim.step(20)
    msgs.append(sim.frame_message(2, 1.0))
    for m in msgs:
        jsonschema.validate(json.loads(json.dumps(m)), schema)
    assert [m["type"] for m in msgs] == ["hello", "frame", "ack", "error", "error", "frame"]
    sim.reset()
