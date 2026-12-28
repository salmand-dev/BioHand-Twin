"""M3 experiments: motor-unit pool checks, open- vs closed-loop control, delay sensitivity, reflexes.

Fixed before the first run:
* Plant: BioHand reference model with every joint braced except wrist flexion and deviation.
* Tracking target: wrist flexion 0.35 rad, deviation 0 rad, from the neutral posture, 2 s.
* PID gains: grid kp {5, 10, 20} x kd {0.4, 1, 2} x ki {0, 10} on the nominal plant without delay.
  Rule: lowest RMS error over 0.5-2 s with overshoot below 10 %.
* Plant mismatch (perturbations on a copy of the plant; the controller keeps the nominal model):
  wrist stiffness x 1.5, and all muscle peak forces x 0.8. Illustrative, not physiological claims.
* Delay sweep: 0, 10, 20, 30, 50, 80, 120 ms on both feedback channels.
* Reflex test: wrist flexors and extensors held at a constant drive of 0.1, initial wrist flexion
  velocity +3 rad/s. Response = perturbed minus unperturbed run under the same condition.
  Reflex gains are illustrative: stretch velocity 1.0, length 2.0; force feedback 0.5.

Perturbations use initial conditions and plant copies only; nothing applies forces.
Delays were counted in steps of 2 ms until 2026-12-26; the lengths in time are the same.
Writes reports/M3/neural_experiments.json.
"""

from __future__ import annotations

import copy
import json
import sys
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from neuromuscular.controllers import OpenLoop, PIDStaticOpt
from neuromuscular.loop import NeuromuscularLoop
from neuromuscular.motor_units import MotorUnitPool
from neuromuscular.reflexes import ForceFeedback, StretchReflex
from neuromuscular.safeguards import Safeguards
from neuromuscular.scenarios import wrist_plant as scenario_wrist_plant
from neuromuscular.sensors import ChannelSpec, SensorSuite
from simulation.api import model_fingerprint_exact as model_fingerprint

OUT = ROOT / "reports" / "M3" / "neural_experiments.json"
TARGET = {"flexion_r": 0.35, "deviation_r": 0.0}
DURATION = 2.0
GRID = {"kp": (5.0, 10.0, 20.0), "kd": (0.4, 1.0, 2.0), "ki": (0.0, 10.0)}
DELAYS_MS = (0, 10, 20, 30, 50, 80, 120)
WRIST_MUSCLES = ("FCR_r", "FCU_r", "PL_r", "ECRL_r", "ECRB_r", "ECU_r")


def rounded(x: Any, digits: int = 6) -> Any:
    """Round floats so the recorded evidence does not change with the last bits of the platform maths."""
    if isinstance(x, dict):
        return {k: rounded(v, digits) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [rounded(v, digits) for v in x]
    if isinstance(x, (float, np.floating)):
        return round(float(x), digits)
    if isinstance(x, (np.integer, np.bool_)):
        return x.item()
    return x


def wrist_plant() -> tuple[mujoco.MjModel, tuple[str, ...]]:
    return scenario_wrist_plant(tuple(TARGET))


def perturbed(nominal: mujoco.MjModel) -> dict[str, mujoco.MjModel]:
    stiff = copy.deepcopy(nominal)
    for jn in TARGET:
        stiff.jnt_stiffness[stiff.joint(jn).id] *= 1.5
    weak = copy.deepcopy(nominal)
    weak.actuator_gainprm[:, 2] *= 0.8
    weak.actuator_biasprm[:, 2] *= 0.8
    return {"nominal": nominal, "wrist_stiffness_x1.5": stiff, "muscle_force_x0.8": weak}


def delayed(model: mujoco.MjModel, delay_ms: float) -> ChannelSpec:
    return ChannelSpec(delay_steps=round(delay_ms / 1000 / model.opt.timestep))


def feedback_sensors(model: mujoco.MjModel, delay_ms: float = 0) -> SensorSuite:
    spec = delayed(model, delay_ms)
    return SensorSuite(model, {"joint_position": spec, "joint_velocity": spec})


def tracking(plant: mujoco.MjModel, nominal: mujoco.MjModel, braced: tuple[str, ...], gains: dict[str, float],
             feedback: bool, delay_ms: float = 0, pool: MotorUnitPool | None = None) -> dict[str, Any]:
    ctrl = PIDStaticOpt(TARGET, gains["kp"], gains["ki"], gains["kd"], braced=braced, internal_model=nominal)
    loop = NeuromuscularLoop(plant, ctrl, feedback_sensors(plant, delay_ms), pool=pool, feedback=feedback)
    log = loop.run(mujoco.MjData(plant), DURATION)
    a = log.arrays()
    j = plant.joint("flexion_r").id
    q, t = a["q_rad"][:, j], a["time_s"]
    late = t >= DURATION - 0.5
    return {
        "rms_error_rad_0p5_to_2s": float(np.sqrt(np.mean((q[t >= 0.5] - TARGET["flexion_r"]) ** 2))),
        "overshoot_fraction": float((q.max() - TARGET["flexion_r"]) / TARGET["flexion_r"]),
        "final_mean_rad_last_0p5s": float(q[late].mean()),
        "final_error_rad": float(abs(q[late].mean() - TARGET["flexion_r"])),
        "late_peak_to_peak_rad": float(np.ptp(q[late])),
        "max_flexion_rad": float(q.max()),
        "deviation_max_abs_rad": float(np.max(np.abs(a["q_rad"][:, plant.joint("deviation_r").id]))),
        "max_excitation": float(a["ctrl"].max()),
        "completed": log.completed, "finite": log.finite, "safeguard_events": dict(loop.safeguards.events),
    }


def pool_checks(pool: MotorUnitPool) -> dict[str, Any]:
    e_last = float(pool.RTE[-1])
    drives = np.round(np.linspace(0.0, 1.0, 11), 2)
    return {
        "max_force_units": float(pool.F_max), "E_max": pool.E_max,
        "force_at_40pct_target_units": 0.4 * float(pool.F_max),
        "RTE_60": float(pool.RTE[59]), "R_60_at_E20_imp_s": float(pool.firing_rates(20.0)[59]),
        "last_recruited_fraction_of_Emax": e_last / pool.E_max, "force_at_E1_units": float(pool.total_force(1.0)),
        "contraction_time_s": {"first": float(pool.CT[0]), "last": float(pool.CT[-1])},
        "max_rate_imp_s": {"first": float(pool.maxR[0]), "last": float(pool.maxR[-1])},
        "drive_to_excitation": [
            {"drive": float(d), "E": float(d * pool.E_max), "excitation": float(pool.excitation_from_drive(d)),
             "n_recruited": int(pool.n_recruited(d * pool.E_max)),
             "mean_rate_of_recruited_imp_s": float(np.mean(r[r > 0])) if (r := pool.firing_rates(d * pool.E_max)).any()
             else 0.0}
            for d in drives],
    }


def reflex_test(plant: mujoco.MjModel, conditions: dict[str, dict[str, Any]] | None = None) -> dict[str, Any]:
    u = np.zeros(plant.nu)
    for n in WRIST_MUSCLES:
        u[plant.actuator(n).id] = 0.1
    j = plant.joint("flexion_r").id
    if conditions is None:
        conditions = {"no_feedback": {"reflexes": (), "delay_ms": 0}}
        for delay in (0, 30, 50):
            conditions[f"stretch_delay_{delay}ms"] = {"reflexes": ("stretch",), "delay_ms": delay}
        conditions["stretch_and_force_delay_30ms"] = {"reflexes": ("stretch", "force"), "delay_ms": 30}
    out = {}
    for name, c in conditions.items():
        traces = []
        scale = c.get("gain_scale", 1.0)
        for v0 in (0.0, 3.0):
            reflexes = [StretchReflex(velocity_gain=1.0 * scale, length_gain=2.0 * scale) if r == "stretch"
                        else ForceFeedback(gain=0.5 * scale) for r in c["reflexes"]]
            spec = delayed(plant, c["delay_ms"])
            sensors = SensorSuite(plant, {"muscle_length": spec, "muscle_velocity": spec, "muscle_force": spec})
            loop = NeuromuscularLoop(plant, OpenLoop(lambda t: u), sensors, reflexes=reflexes,
                                     feedback=bool(reflexes))
            d = mujoco.MjData(plant)
            d.qvel[plant.jnt_dofadr[j]] = v0
            log = loop.run(d, 1.0, record_dt_s=0)
            a = log.arrays()
            traces.append((a, log))
        (a0, _), (a1, log1) = traces
        resp = a1["q_rad"][:, j] - a0["q_rad"][:, j]
        t = a1["time_s"]
        back = np.flatnonzero(np.abs(resp) > 0.02)
        out[name] = {
            "peak_response_rad": float(np.max(np.abs(resp))), "time_of_peak_s": float(t[np.argmax(np.abs(resp))]),
            "response_at_1s_rad": float(resp[-1]),
            "last_time_outside_0p02rad_s": float(t[back[-1]]) if back.size else 0.0,
            "max_reflex_drive": float(a1["reflex_drive"].max()), "completed": log1.completed, "finite": log1.finite,
        }
    return out


def reflex_gain_sweep(plant: mujoco.MjModel) -> dict[str, Any]:
    """Added after the first run, which showed delayed stretch reflexes amplifying the response."""
    conds = {f"gain_x{s}_delay_{dl}ms": {"reflexes": ("stretch",), "delay_ms": dl, "gain_scale": s}
             for s in (0.1, 0.25, 0.5, 1.0) for dl in (0, 10, 30, 50)}
    res = reflex_test(plant, conds)
    return {name: {"gain_scale": c["gain_scale"], "delay_ms": c["delay_ms"],
                   "peak_response_rad": res[name]["peak_response_rad"],
                   "last_time_outside_0p02rad_s": res[name]["last_time_outside_0p02rad_s"],
                   "finite": res[name]["finite"]} for name, c in conds.items()}


def rate_limit_demo(plant: mujoco.MjModel) -> dict[str, Any]:
    """A step of wrist-flexor drive from 0 to 0.5 at t = 0, without and with a 5 /s rate limit."""
    u = np.zeros(plant.nu)
    for n in WRIST_MUSCLES[:3]:
        u[plant.actuator(n).id] = 0.5
    out = {}
    for name, guard in (("unlimited", Safeguards()), ("rate_limit_5_per_s", Safeguards(max_rate_per_s=5.0))):
        loop = NeuromuscularLoop(plant, OpenLoop(lambda t: u), safeguards=guard, feedback=False)
        a = loop.run(mujoco.MjData(plant), 0.5, record_dt_s=0).arrays()
        rate = np.abs(np.diff(a["ctrl"], axis=0)).max() / plant.opt.timestep
        out[name] = {"max_excitation_rate_per_s": float(rate), "events": dict(guard.events),
                     "time_to_reach_0p5_s": float(a["time_s"][np.argmax(a["ctrl"].max(axis=1) >= 0.5 - 1e-9)]),
                     "max_flexion_rad": float(a["q_rad"][:, plant.joint("flexion_r").id].max())}
    return out


def main() -> None:
    t0 = time.time()
    nominal, braced = wrist_plant()
    fp_before = model_fingerprint(nominal)
    pool = MotorUnitPool()

    grid = []
    for kp in GRID["kp"]:
        for kd in GRID["kd"]:
            for ki in GRID["ki"]:
                g = {"kp": kp, "kd": kd, "ki": ki}
                r = tracking(nominal, nominal, braced, g, feedback=True)
                grid.append({**g, "rms_error_rad": r["rms_error_rad_0p5_to_2s"], "overshoot_fraction": r["overshoot_fraction"]})
    eligible = [g for g in grid if g["overshoot_fraction"] < 0.10]
    best = min(eligible, key=lambda g: g["rms_error_rad"])
    gains = {k: best[k] for k in ("kp", "ki", "kd")}
    with_integral = {**gains, "ki": 10.0}

    plants = perturbed(nominal)
    comparison = {name: {"open_loop": tracking(p, nominal, braced, gains, feedback=False),
                         "closed_loop": tracking(p, nominal, braced, gains, feedback=True),
                         "closed_loop_ki10": tracking(p, nominal, braced, with_integral, feedback=True)}
                  for name, p in plants.items()}
    delay = {str(dl): {name: tracking(plants[name], nominal, braced, gains, feedback=True, delay_ms=dl)
                       for name in ("nominal", "wrist_stiffness_x1.5")} for dl in DELAYS_MS}
    pool_in_loop = {"closed_loop_with_pool": tracking(nominal, nominal, braced, gains, feedback=True, pool=pool),
                    "open_loop_with_pool": tracking(nominal, nominal, braced, gains, feedback=False, pool=pool)}
    reflex = reflex_test(nominal)

    result = {
        "description": __doc__.split("\n")[0],
        "fixed_before_running": __doc__.split("Fixed before the first run:")[1].split("Perturbations")[0].strip(),
        "plant": {"free_joints": list(TARGET), "braced": list(braced), "timestep_s": float(nominal.opt.timestep)},
        "motor_unit_pool": pool_checks(pool),
        "gain_selection": {"grid": grid, "rule": "lowest RMS error 0.5-2 s with overshoot < 10 % (nominal, no delay)",
                           "selected": gains, "integral_variant": with_integral},
        "open_vs_closed_loop": comparison,
        "delay_sweep_ms": delay,
        "pool_in_loop": pool_in_loop,
        "reflex_perturbation": reflex,
        "reflex_gain_delay_sweep": {"added_after_first_run": True, "results": reflex_gain_sweep(nominal)},
        "rate_limit": rate_limit_demo(nominal),
        "model_fingerprint_unchanged": model_fingerprint(nominal) == fp_before,
        "labels": {"controllers": "computational abstractions, not models of neural circuits",
                   "gains": "illustrative; PID gains chosen by the rule above, reflex gains not fitted",
                   "plant_mismatch": "illustrative perturbations, not physiological claims"},
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(rounded(result), indent=1) + "\n", encoding="utf-8")
    print(json.dumps({"selected": gains, "pool_max": result["motor_unit_pool"]["max_force_units"],
                      "runtime_s": round(time.time() - t0, 1)}))


if __name__ == "__main__":
    main()
