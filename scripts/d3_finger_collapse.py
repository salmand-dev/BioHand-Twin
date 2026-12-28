"""Why the index finger collapses in pinch (D3): the recorded run, taken apart.

Usage: .venv/Scripts/python.exe scripts/d3_finger_collapse.py [--workers 3]
Writes reports/D3/finger_collapse.json. Exploratory: one run, one part changed at a time. The test on many runs is
scripts/d3_pinch_study.py. Source of the muscle stiffness: data/sources/muscle_short_range_stiffness.yaml.
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from d2_finger_dynamics import BASE, PATCH
from d2_pinch_control import policy
from d3_pinch_study import CONTROLLERS, FIRST_DRAWS, prepared

from simulation.contact import apply_pulp_contact
from simulation.kinematics import qpos_from_angles
from simulation.stability import growth_rates, stiffness_parts, weakest_direction
from simulation.tasks import (
    PoseTracker,
    build_task_model,
    contact_normal_forces,
    load_config_v1,
    run_task,
)
from simulation.uncertainty import STUDY_V1, apply_factors, draws, factors, load_study, parameters

REPORT = ROOT / "reports" / "D3"
STEP = 0.0005
INDEX = ["mcp2_flexion_r", "pm2_flexion_r", "md2_flexion_r"]
CONES = {"pyramidal": int(mujoco.mjtCone.mjCONE_PYRAMIDAL), "elliptic": int(mujoco.mjtCone.mjCONE_ELLIPTIC)}
CONTACTS = [("pyramidal", 1.0), ("pyramidal", 100.0), ("elliptic", 1.0), ("elliptic", 10.0), ("elliptic", 100.0), ("elliptic", 1000.0)]
INTEGRATORS = {"Euler": int(mujoco.mjtIntegrator.mjINT_EULER), "implicitfast": int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)}
STEP_TASKS = ("hand_closing", "hand_opening", "thumb_opposition")
STEPS = (("Euler", 0.001), ("Euler", 0.0005), ("implicitfast", 0.001), ("implicitfast", 0.0005))
FINEST = ("implicitfast", 0.000125)
EFFORT_WEIGHTS = (1e-3, 1e-4)     # the task's lambda, and the one of the fast controller
#: name -> options of press(); one part changed at a time
RUNS: dict[str, dict[str, Any]] = {
    "as in D2": {},
    "torques exact, updated every step": {"exact": True, "control_dt_s": STEP},
    "torques exact, updated every 10 ms": {"exact": True},
    "muscles, updated every 2 ms": {"control_dt_s": 0.002},
    "wanted force 0.5 N": {"pinch_force_N": 0.5},
    "damping of the index finger x10": {"damping": 10.0},
    "friction coefficient 3": {"friction": 3.0},
    **{f"less creep: {c}, impratio {r:g}": {"contact": (c, r)} for c, r in CONTACTS if r != 1.0},
    "less creep: elliptic, impratio 1000, muscles updated every 2 ms": {"contact": ("elliptic", 1000.0), "control_dt_s": 0.002},
    "less creep: elliptic, impratio 1000, fast controller": {"contact": ("elliptic", 1000.0), **CONTROLLERS["_fast"]},
    "fast controller": {**CONTROLLERS["_fast"]},
    "less creep: elliptic, impratio 1000, torques exact every step": {"contact": ("elliptic", 1000.0), "exact": True, "control_dt_s": STEP},
    **{f"muscle stiffness x{f:g}": {"muscle_stiffness": f} for f in (0.5, 1.0, 2.0)},
}
SPHERE = """<mujoco><option timestep="0.0005" gravity="0 0 0" cone="{cone}" impratio="{ratio}"/><worldbody>
<geom name="p" type="plane" size="1 1 1"/><body pos="0 0 .007"><joint type="slide" axis="0 0 1"/><joint type="slide" axis="1 0 0"/>
<geom name="s" type="sphere" size=".007" mass="0.0018"/></body></worldbody><contact><pair geom1="p" geom2="s"/></contact></mujoco>"""


def fibre_lengths() -> dict[str, float]:
    src = yaml.safe_load((ROOT / "data" / "sources" / "muscle_short_range_stiffness.yaml").read_text(encoding="utf-8"))["fibre_length_m"]
    osim = json.loads((ROOT / "data" / "reference_osim_inventory.json").read_text(encoding="utf-8"))["mobl_arms_bimanual"]["muscles"]
    by_name = {m["name"]: m["optimal_fiber_length"] for m in osim}
    thumb = yaml.safe_load((ROOT / "data" / "sources" / "mirakhorlo2016_thumb.yaml").read_text(encoding="utf-8"))["muscles"]
    return {**{a: by_name[n] for a, n in src["mobl_arms"].items()}, **{a: thumb[a]["fibre_mm"] / 1e3 for a in src["mirakhorlo2016"]}}


def add_muscle_stiffness(m: mujoco.MjModel, d: mujoco.MjData, factor: float) -> None:
    """Springs along the tendons, slack at the current length: factor x gamma x force / fibre length."""
    gamma = yaml.safe_load((ROOT / "data" / "sources" / "muscle_short_range_stiffness.yaml").read_text(encoding="utf-8"))["gamma"]
    for name, length in fibre_lengths().items():
        a = m.actuator(name).id
        t = int(m.actuator_trnid[a, 0])
        m.tendon_stiffness[t] = factor * gamma * max(0.0, -float(d.actuator_force[a])) / length
        m.tendon_lengthspring[t] = d.ten_length[t]


def creep(job: tuple[bool, str, float]) -> dict[str, Any]:
    """Sideways speed of a fingertip pressed with 1 N and pushed sideways with 0.3 N; the friction limit is 1 N."""
    pulp, cone, ratio = job
    m = mujoco.MjModel.from_xml_string(SPHERE.format(cone=cone, ratio=ratio))
    if pulp:
        apply_pulp_contact(m)
    d = mujoco.MjData(m)
    d.qfrc_applied[0] = -1.0
    mujoco.mj_step(m, d, 1000)
    d.qfrc_applied[1] = 0.3
    mujoco.mj_step(m, d, 400)
    x = d.qpos[1]
    mujoco.mj_step(m, d, 400)
    return {"contact": "measured pulp" if pulp else "MuJoCo default", "cone": cone, "impratio": ratio,
            "creep_mm_s": round(float((d.qpos[1] - x) / 0.2 * 1e3), 2)}


def press(job: tuple[str, str]) -> dict[str, Any]:
    """The recorded pinch with one part changed. ``variant``: new (D2 values, 0.5 ms) or reference (reference model)."""
    variant, name = job
    o = RUNS[name]
    cfg, prep = prepared("pinch", variant)
    pol = {**policy(), **{k: v for k, v in o.items() if k in ("control_dt_s", "pinch_force_N", "lambda")}}
    m = copy.copy(prep.model)
    dt = float(m.opt.timestep)
    if "contact" in o:
        m.opt.cone, m.opt.impratio = CONES[o["contact"][0]], o["contact"][1]
    if "friction" in o:
        m.pair_friction[:, :2] = o["friction"]
    if "damping" in o:
        for j in (*INDEX, "mcp2_abduction_r"):
            m.dof_damping[int(m.joint(j).dofadr[0])] *= o["damping"]
    d = mujoco.MjData(m)
    d.qpos[:] = qpos_from_angles(m, {})
    mujoco.mj_forward(m, d)
    tracker = PoseTracker(m, pol, {**cfg, "policy": pol})
    wanted: dict[str, np.ndarray] = {}
    solve = tracker._solve

    def remember(model: mujoco.MjModel, data: mujoco.MjData, tau: np.ndarray, **kw: Any) -> Any:
        wanted["tau"] = tau.copy()
        return solve(model, data, tau, **kw)
    tracker._solve = remember
    thumb = {m.geom(p["geom1"]).id for p in cfg["contact_pairs"]}
    q = [int(m.joint(j).qposadr[0]) for j in INDEX]
    goal = np.array([pol["target_angles_rad"][j] for j in INDEX])
    held = tracker.weights > 0
    states, force, error, pip = {}, [], [], []
    for k in range(round(cfg["duration_s"] / dt)):
        if "muscle_stiffness" in o and k == round(0.9 / dt):
            add_muscle_stiffness(m, d, o["muscle_stiffness"])
        u = tracker.control(d)
        if o.get("exact"):
            d.qfrc_applied[held] = wanted["tau"][held]
        else:
            d.ctrl[:] = u
        mujoco.mj_step(m, d)
        now = round((k + 1) * dt, 4)
        if name == "as in D2" and now in (0.7, 0.9, 0.95, 1.0):
            states[f"{now:g} s"] = describe(m, d)
        if (k + 1) % round(0.01 / dt) == 0:
            pip.append(abs(np.degrees(d.qpos[q[1]] - goal[1])))
            if now > 1.5:
                force.append(contact_normal_forces(m, d, thumb)[0])
                error.append(np.abs(np.degrees(d.qpos[q] - goal)))
    late = [i for i, e in enumerate(pip) if i >= 50 and e > 20.0]
    out = {"variant": variant, "run": name, "mean_force_N": round(float(np.mean(force)), 2), "lowest_force_N": round(float(min(force)), 2),
           "largest_error_deg": dict(zip(INDEX, np.max(error, axis=0).round(1).tolist(), strict=True)),
           "pip_first_20deg_off_at_s": round((late[0] + 1) * 0.01, 2) if late else None}
    return {**out, "states": states} if states else out


def beat(job: tuple[str, float]) -> dict[str, Any]:
    """Top speed after 1.5 s under the task's own controller, new values, nothing to touch: D2 measured this at 1 ms only."""
    integrator, step = job
    cfg = copy.deepcopy(load_config_v1("pinch"))
    cfg["contact_pairs"], cfg["patches"] = [], [*BASE, PATCH]
    m, _ = build_task_model(cfg, step)
    m.opt.integrator = INTEGRATORS[integrator]
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    tracker, speed = PoseTracker(m, cfg["policy"], cfg), 0.0
    for _ in range(round(cfg["duration_s"] / step)):
        d.ctrl[:] = tracker.control(d)
        mujoco.mj_step(m, d)
        if d.time >= 1.5:
            speed = max(speed, float(np.abs(d.qvel).max()))
    return {"integrator": integrator, "timestep_s": step, "top_speed_rad_s": round(speed, 1)}


def angles(job: tuple[str, str, float]) -> np.ndarray:
    task, integrator, step = job
    cfg, prep = prepared(task, "new", step)

    def hook(m: mujoco.MjModel) -> None:
        m.opt.integrator = INTEGRATORS[integrator]
    r = run_task(cfg, prepared=prep, model_hook=hook)
    return np.column_stack([r.column(c) for c in r.columns if c.startswith("q_")])


def delivered(draw: int) -> dict[str, Any]:
    """Torque wanted at PIP and DIP and what the optimizer's activations would give, at 0.9 s of one draw of N3.

    Friction without creep (elliptic, impratio 1000). ``effort_weight`` is the optimizer's lambda.
    """
    cfg, prep = prepared("pinch", "less_creep_elliptic_1000")
    study = load_study(STUDY_V1)
    params = parameters(study)
    m = copy.copy(prep.model)
    apply_factors(m, params, factors(params, draws(study, params, draw)))
    d = mujoco.MjData(m)
    d.qpos[:] = qpos_from_angles(m, {})
    mujoco.mj_forward(m, d)
    tracker = PoseTracker(m, cfg["policy"], cfg)
    last: dict[str, Any] = {}
    solve = tracker._solve

    def remember(model: mujoco.MjModel, data: mujoco.MjData, tau: np.ndarray, **kw: Any) -> Any:
        last.update(tau=tau.copy(), kw=kw)
        return solve(model, data, tau, **kw)
    tracker._solve = remember
    for _ in range(round(0.9 / m.opt.timestep)):
        d.ctrl[:] = tracker.control(d)
        mujoco.mj_step(m, d)
    dofs = [int(m.joint(j).dofadr[0]) for j in INDEX[1:]]
    given = {f"{lam:g}": solve(m, d, last["tau"], **{**last["kw"], "lam": lam}).achieved_qfrc[dofs] for lam in EFFORT_WEIGHTS}
    wanted = last["tau"][dofs]
    return {"draw": draw, "wanted_pip_dip_mNm": (wanted * 1e3).round(1).tolist(),
            "given_pip_dip_mNm": {k: (g * 1e3).round(1).tolist() for k, g in given.items()},
            "largest_miss_mNm": {k: round(float(np.abs(g - wanted).max() * 1e3), 1) for k, g in given.items()}}


def describe(m: mujoco.MjModel, d: mujoco.MjData) -> dict[str, Any]:
    fast = growth_rates(m, d, 1)[0]
    parts = stiffness_parts(m, d, INDEX)
    weakest, v = weakest_direction(parts)
    return {"contacts": int(d.ncon), "growth_per_s": round(fast.rate_per_s, 1), "numerical": fast.flips,
            "moves": {j: round(x, 2) for j, x in fast.joints.items()},
            "weakest_stiffness_Nmm_per_rad": round(weakest * 1e3, 1), "direction_mcp_pip_dip": v.round(2).tolist(),
            "parts_Nmm_per_rad": {k: round(float(v @ p @ v) * 1e3, 1) for k, p in parts.items()}}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--workers", type=int, default=3)
    args = ap.parse_args()
    with ProcessPoolExecutor(args.workers) as pool:
        jobs = [(t, i, s) for t in STEP_TASKS for i, s in (*STEPS, FINEST)]
        fine = pool.map(angles, sorted(jobs, key=lambda j: j[2]))     # the longest first
        speeds = pool.map(beat, [("Euler", 0.001), ("Euler", 0.0005), ("Euler", 0.00025), ("implicitfast", 0.0005)])
        torques = pool.map(delivered, range(FIRST_DRAWS))
        runs = list(pool.map(press, [("new", n) for n in RUNS] + [("reference", "as in D2")]))
        q, controller, short = dict(zip(sorted(jobs, key=lambda j: j[2]), fine, strict=True)), list(speeds), list(torques)
    steps = [{"task": t, "integrator": i, "timestep_s": s, "largest_angle_difference_deg":
              round(float(np.degrees(np.abs(q[(t, i, s)] - q[(t, *FINEST)]).max())), 2)} for t in STEP_TASKS for i, s in STEPS]
    report = {"note": "One recorded run, one part changed at a time; exploratory.", "timestep_s": STEP,
              "fibre_length_m": {k: round(v, 4) for k, v in fibre_lengths().items()},
              "step_against_implicitfast_0p125ms": steps, "controller_of_the_task_without_contact": controller,
              "torque_wanted_and_given_at_0p9s": short,
              "creep": [creep((p, c, r)) for p in (False, True) for c, r in CONTACTS], "runs": runs}
    REPORT.mkdir(parents=True, exist_ok=True)
    (REPORT / "finger_collapse.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps(steps), json.dumps(controller))
    for r in runs:
        print(r["variant"], r["run"], r["mean_force_N"], r["lowest_force_N"], list(r["largest_error_deg"].values()), r["pip_first_20deg_off_at_s"])
        for t, s in r.get("states", {}).items():
            print("  ", t, s)


if __name__ == "__main__":
    main()
