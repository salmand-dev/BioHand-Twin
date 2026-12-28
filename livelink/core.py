"""Transport-free live simulation behind the M6 live link (docs/LIVE_LINK.md).

``LiveSimulation`` validates commands, advances the simulation and builds messages. It has no network code,
so it is tested directly; ``livelink.server`` only moves its messages over a local WebSocket.

Muscle mode drives the reference model with excitations set by the user. Neural mode runs the M3 wrist
scenario through ``neuromuscular.loop.NeuromuscularLoop``. In both modes Python writes only ``data.ctrl``;
MuJoCo computes everything else.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import jsonschema
import numpy as np
import yaml

from neuromuscular.controllers import PIDStaticOpt
from neuromuscular.loop import NeuromuscularLoop
from neuromuscular.motor_units import MotorUnitPool
from neuromuscular.reflexes import StretchReflex
from neuromuscular.scenarios import wrist_plant
from neuromuscular.sensors import ChannelSpec, SensorSuite
from simulation.anatomy_catalog import Catalog
from simulation.api import BioHandSession, load_schema
from simulation.lesions import (
    LesionSet,
    capacity_fraction,
    excitation_mask,
    lesion_set,
    lesion_targets,
    torque_capacity,
)

ROOT = Path(__file__).resolve().parents[1]
PROTOCOL = 1
GROUPS_FILE = ROOT / "data" / "experiments" / "muscle_groups.yaml"
M3_EVIDENCE = ROOT / "reports" / "M3" / "neural_experiments.json"
#: Wrist muscles whose motor-unit recruitment is shown in the neural workspace.
WRIST_MUSCLES = ("FCR_r", "FCU_r", "PL_r", "ECRL_r", "ECRB_r", "ECU_r")
#: M3's illustrative stretch-reflex gains (scripts/m3_neural_experiments.py), scaled by reflex_gain_scale.
REFLEX_VELOCITY_GAIN, REFLEX_LENGTH_GAIN = 1.0, 2.0
#: 120 ms at the reference model's step of 0.5 ms; also the maximum in schemas/live_command.schema.json.
MAX_DELAY_STEPS = 240
SOURCES = {
    "frame": "MuJoCo 3.17.0, computed by this server at run time",
    "muscle_groups": "control convenience, data/experiments/muscle_groups.yaml (not an anatomical claim)",
    "neural.controller": "computational abstraction (docs/NEURAL_CONTROL.md); gains chosen by the M3 rule",
    "neural.reflex": "computational abstraction; illustrative gains from M3, not fitted",
    "neural.motor_units": "Potvin & Fuglevand 2017 pool, generic (not hand-specific)",
    "neural.sensed": "delayed joint signal as the controller sees it",
    "lesion": "Gray 1918 nerve links (data/anatomy/innervation.yaml); the motor effect of removing these actuators "
              "in this model only: passive force stays; no atrophy, adaptation or sensory loss",
    "lesion.capacity": "active isometric joint-torque capacity at the current posture, from MuJoCo's moment arms "
                       "and muscle gains (simulation/lesions.py)",
}


class CommandError(ValueError):
    """A command was rejected; nothing was changed."""


def _defaults() -> dict[str, Any]:
    return {"target_flexion_rad": 0.35, "feedback": True, "delay_steps": 0, "stretch_reflex": False,
            "reflex_gain_scale": 1.0, "motor_unit_pool": False}


class LiveSimulation:
    def __init__(self) -> None:
        self.groups: dict[str, list[str]] = yaml.safe_load(GROUPS_FILE.read_text(encoding="utf-8"))
        self.gains = json.loads(M3_EVIDENCE.read_text(encoding="utf-8"))["gain_selection"]["selected"]
        self.muscle = BioHandSession()
        plant, self.braced = wrist_plant()
        self.neural = BioHandSession(model=plant)
        self.pool = MotorUnitPool()
        self.schema = load_schema("live_command")
        self.mode = "muscle"
        self.paused = False
        self.diverged = False
        self.excitation = np.zeros(self.muscle.model.nu)
        self.neural_cfg = _defaults()
        self.catalog = Catalog.load()
        self.lesion_kinds = lesion_targets(self.catalog)
        self.lesion: LesionSet | None = None
        self.mask = np.ones(self.muscle.model.nu)
        fj = plant.joint("flexion_r").id
        self.flexion_range = (float(plant.jnt_range[fj, 0]), float(plant.jnt_range[fj, 1]))
        self._build_loop()

    # ---------------- state ----------------
    @property
    def session(self) -> BioHandSession:
        return self.neural if self.mode == "neural" else self.muscle

    def _build_loop(self) -> None:
        """(Re)build the neural loop from the current posture; integral and sensor buffers restart."""
        m, c = self.neural.model, self.neural_cfg
        spec = ChannelSpec(delay_steps=int(c["delay_steps"]))
        channels = {"joint_position": spec, "joint_velocity": spec}
        reflexes = []
        if c["stretch_reflex"]:
            channels.update({"muscle_length": spec, "muscle_velocity": spec})
            s = float(c["reflex_gain_scale"])
            reflexes.append(StretchReflex(REFLEX_VELOCITY_GAIN * s, REFLEX_LENGTH_GAIN * s))
        ctrl = PIDStaticOpt({"flexion_r": float(c["target_flexion_rad"]), "deviation_r": 0.0},
                            self.gains["kp"], self.gains["ki"], self.gains["kd"], braced=self.braced)
        self.loop = NeuromuscularLoop(m, ctrl, SensorSuite(m, channels), reflexes=reflexes,
                                      pool=self.pool if c["motor_unit_pool"] else None, feedback=bool(c["feedback"]),
                                      excitation_mask=None if self.lesion is None else self.mask)
        self.loop.reset(self.neural.data)

    def hello(self) -> dict[str, Any]:
        return {"type": "hello", "protocol": PROTOCOL, "modes": ["muscle", "neural"], "mode": self.mode,
                "metadata": self.muscle.metadata(), "actuators": list(self.muscle._act_names),
                "groups": self.groups,
                "neural": {"defaults": _defaults(), "target_flexion_range_rad": list(self.flexion_range),
                           "max_delay_steps": MAX_DELAY_STEPS, "timestep_s": float(self.neural.model.opt.timestep),
                           "free_joints": ["flexion_r", "deviation_r"], "gains": self.gains,
                           "wrist_muscles": list(WRIST_MUSCLES)},
                "lesion_targets": self._lesion_target_list(),
                "sources": SOURCES}

    def _lesion_target_list(self) -> list[dict[str, Any]]:
        names = {n["id"]: n["ta2"]["en"] for n in self.catalog.innervation["nerves"]}
        names.update({b["id"]: b["ta2"]["en"] for n in self.catalog.innervation["nerves"] for b in n.get("branches", [])})
        return [{"id": t, "kind": k, "name": names.get(t, t)} for t, k in self.lesion_kinds.items()]

    # ---------------- commands ----------------
    def handle(self, msg: Any) -> dict[str, Any]:
        """Apply one command. Returns an ``ack`` or an ``error``; a rejected command changes nothing."""
        try:
            self._validate(msg)
            return {"type": "ack", "command": msg["type"], "state": self._apply(msg)}
        except CommandError as e:
            return {"type": "error", "message": str(e), "command": msg if isinstance(msg, dict) else None}

    def handle_text(self, text: str) -> dict[str, Any]:
        try:
            msg = json.loads(text)
        except json.JSONDecodeError as e:
            return {"type": "error", "message": f"not JSON: {e.msg}", "command": None}
        return self.handle(msg)

    def _validate(self, msg: Any) -> None:
        try:
            jsonschema.validate(msg, self.schema)
        except jsonschema.ValidationError as e:
            raise CommandError(f"invalid command: {e.message}") from None
        t = msg["type"]
        if t == "set_excitation":
            unknown = sorted(set(msg["values"]) - set(self.muscle._act_names))
            if unknown:
                raise CommandError(f"unknown actuators {unknown}")
        if t == "set_group" and msg["group"] not in self.groups:
            raise CommandError(f"unknown group {msg['group']!r}")
        if t in ("set_excitation", "set_group") and self.mode != "muscle":
            raise CommandError(f"{t} needs muscle mode")
        if t == "set_neural":
            if self.mode != "neural":
                raise CommandError("set_neural needs neural mode")
            tgt = msg.get("target_flexion_rad")
            if tgt is not None and not self.flexion_range[0] <= tgt <= self.flexion_range[1]:
                raise CommandError(f"target {tgt} rad outside the wrist flexion range {self.flexion_range}")
        if t == "set_lesion" and msg["target"] != "none" and msg["target"] not in self.lesion_kinds:
            raise CommandError(f"unknown lesion target {msg['target']!r}")

    def _apply(self, msg: dict[str, Any]) -> dict[str, Any]:
        t = msg["type"]
        if t == "set_excitation":
            for name, v in msg["values"].items():
                self.excitation[self.muscle.model.actuator(name).id] = float(v)
        elif t == "set_group":
            for name in self.groups[msg["group"]]:
                self.excitation[self.muscle.model.actuator(name).id] = float(msg["value"])
        elif t == "set_mode":
            self.mode = msg["mode"]
        elif t == "set_neural":
            self.neural_cfg.update({k: v for k, v in msg.items() if k != "type"})
            self._build_loop()
        elif t == "reset":
            self.reset()
        elif t == "pause":
            self.paused = bool(msg["paused"])
        elif t == "set_lesion":
            if msg["target"] == "none":
                self.lesion, self.mask = None, np.ones(self.muscle.model.nu)
            else:
                self.lesion = lesion_set(self.catalog, msg["target"], msg.get("shared", "keep"))
                self.mask = excitation_mask(self.muscle.model, self.lesion.removed)
            self._build_loop()
        return self.state()

    def reset(self) -> None:
        self.muscle.reset()
        self.excitation[:] = 0.0
        self.neural.reset()
        self.diverged = False
        self._build_loop()

    def state(self) -> dict[str, Any]:
        return {"mode": self.mode, "paused": self.paused, "diverged": self.diverged,
                "neural_config": dict(self.neural_cfg), "lesion": self._lesion_state(),
                "excitation": {n: float(self.excitation[i]) for i, n in enumerate(self.muscle._act_names)
                               if self.excitation[i] > 0}}

    # ---------------- simulation ----------------
    def step(self, n: int) -> int:
        """Advance ``n`` timesteps of the active mode (none while paused or diverged). Returns steps taken."""
        if self.paused or self.diverged or n <= 0:
            return 0
        if self.mode == "muscle":
            self.muscle.data.ctrl[:] = self.excitation * self.mask
            self.muscle.step(n)
            return n
        for k in range(n):
            ok, _ = self.loop.step(self.neural.data)
            if not ok:
                self.diverged = True
                return k + 1
        return n

    def frame_message(self, seq: int, realtime_factor: float) -> dict[str, Any]:
        s = self.session
        msg: dict[str, Any] = {"type": "frame", "protocol": PROTOCOL, "seq": seq, "mode": self.mode,
                               "paused": self.paused, "diverged": self.diverged,
                               "realtime_factor": float(realtime_factor),
                               "frame": s.frame(include_bodies=True, include_paths=True), "neural": None,
                               "sources": SOURCES}
        if self.mode == "neural":
            msg["neural"] = self._neural_block()
        msg["lesion"] = self._lesion_block(s)
        return msg

    def _lesion_state(self) -> dict[str, Any] | None:
        if self.lesion is None:
            return None
        L = self.lesion
        return {"target": L.target, "kind": L.kind, "shared": L.shared, "removed": list(L.removed),
                "shared_parts": list(L.shared_parts)}

    def _lesion_block(self, s: BioHandSession) -> dict[str, Any] | None:
        """Lesion and joint-torque capacity at the current posture (frame() has just run mj_forward)."""
        state = self._lesion_state()
        if state is None:
            return None
        intact = torque_capacity(s.model, s.data)
        lesioned = torque_capacity(s.model, s.data, self.mask)
        state["capacity_fraction"] = capacity_fraction(lesioned, intact)
        state["capacity_Nm"] = lesioned
        return state

    def _neural_block(self) -> dict[str, Any]:
        m, d, c, lp = self.neural.model, self.neural.data, self.neural_cfg, self.loop
        j = m.joint("flexion_r").id
        q = float(d.qpos[m.jnt_qposadr[j]])
        sensed = None if lp.last_sensed is None else float(lp.last_sensed["joint_position"][j])
        drive = lp.last_drive
        wrist = {n: {"drive": float(drive[m.actuator(n).id]), "excitation": float(d.ctrl[m.actuator(n).id])}
                 for n in WRIST_MUSCLES}
        if c["motor_unit_pool"]:
            for row in wrist.values():
                row["units_recruited"] = int(self.pool.n_recruited(row["drive"] * self.pool.E_max))
        return {"config": dict(c), "target_flexion_rad": float(c["target_flexion_rad"]), "true_flexion_rad": q,
                "sensed_flexion_rad": sensed, "error_rad": float(c["target_flexion_rad"]) - q,
                "delay_s": int(c["delay_steps"]) * float(m.opt.timestep),
                "wrist_muscles": wrist, "units_total": int(self.pool.params.n_units),
                "safeguard_events": dict(lp.safeguards.events), "gains": self.gains}


def frame_is_valid(msg: dict[str, Any]) -> None:
    """Validate a frame message's telemetry against schemas/telemetry_frame.schema.json (raises if not)."""
    jsonschema.validate(msg["frame"], load_schema("telemetry_frame"))
