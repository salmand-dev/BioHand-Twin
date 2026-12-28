"""Deterministic functional-task runner (P5).

A task = YAML config (data/experiments/tasks/<id>.yaml): initial joint angles (rad), open-loop muscle
activation phases, optional scenario fixtures (contact pairs, a static object), duration (the stopping
condition), recorded telemetry and numerical success criteria. MuJoCo is the only dynamics; this module
sets controls, steps, and measures. Scenario fixtures are task apparatus, not anatomy, and are recorded
in the output metadata.
"""

from __future__ import annotations

import copy
import csv
import hashlib
import io
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from simulation.contact import apply_pulp_contact
from simulation.kinematic_semantics import hand_frame
from simulation.kinematics import FINGERTIP_SITES, qpos_from_angles
from simulation.muscles import muscle_state
from simulation.myosim_source import MYOSIM_PINNED_COMMIT, build_myohand
from simulation.patches import (
    DEFAULT_PATCHES,
    REFERENCE_V1,
    build_biohand_model,
    muscle_validity_envelope,
    outside_muscle_validity,
)

ROOT = Path(__file__).resolve().parents[1]
TASK_DIR = ROOT / "data" / "experiments" / "tasks"
ARCHIVE_DIR = ROOT / "data" / "experiments" / "archive"
CONES = {"pyramidal": mujoco.mjtCone.mjCONE_PYRAMIDAL, "elliptic": mujoco.mjtCone.mjCONE_ELLIPTIC}
GROUPS = ROOT / "data" / "experiments" / "muscle_groups.yaml"
OPS = {"<": np.less, "<=": np.less_equal, ">": np.greater, ">=": np.greater_equal}
FINGER_FLEX = [(f"mcp{d}_flexion_r", f"pm{d}_flexion_r") for d in (2, 3, 4, 5)]


def load_config(task_id: str, folder: Path = TASK_DIR) -> dict[str, Any]:
    cfg = yaml.safe_load((folder / f"{task_id}.yaml").read_text(encoding="utf-8"))
    if cfg["id"] != task_id:
        raise ValueError(f"config id {cfg['id']!r} != file name {task_id!r}")
    return cfg


def config_sha256(cfg: dict[str, Any]) -> str:
    """Identity of a task's settings; the model fingerprint does not cover the controller."""
    return hashlib.sha256(json.dumps(cfg, sort_keys=True, default=str).encode()).hexdigest()


def load_config_d4(task_id: str) -> dict[str, Any]:
    """The task as it was adopted with reference model v2 on 2026-12-26. Only the pinch has changed since (D5)."""
    folder = ARCHIVE_DIR / "d4"
    return load_config(task_id, folder if (folder / f"{task_id}.yaml").is_file() else TASK_DIR)


def load_config_v1(task_id: str) -> dict[str, Any]:
    """The task as it was with reference model v1 (until 2026-12-26), on that model. For the studies made with it."""
    old = (ARCHIVE_DIR / f"{task_id}.yaml").is_file()
    return {**load_config(task_id, ARCHIVE_DIR if old else TASK_DIR), "patches": list(REFERENCE_V1)}


def apply_contact_model(model: mujoco.MjModel, settings: dict[str, Any]) -> None:
    """The task's ``contact_model``: how its contact pairs give way and how strictly friction holds."""
    if settings["pulp"] != "measured":
        raise ValueError(f"unknown pulp model {settings['pulp']!r}")
    apply_pulp_contact(model)
    model.opt.cone, model.opt.impratio = CONES[settings["friction_cone"]], float(settings["impratio"])


def _hand_frame_at_neutral(model: mujoco.MjModel) -> tuple[Any, mujoco.MjData]:
    d = mujoco.MjData(model)
    mujoco.mj_forward(model, d)
    return hand_frame(model, d), d


def build_task_model(cfg: dict[str, Any], timestep: float | None = None) -> tuple[mujoco.MjModel, dict[str, Any]]:
    """BioHand reference model + scenario fixtures declared in the task config."""
    patches = tuple(cfg.get("patches", DEFAULT_PATCHES))
    built = build_biohand_model(patches=patches)
    spec, fixtures, touch = built.spec, [], cfg.get("contact_model")
    params = "MuJoCo defaults (not validated)" if touch is None else (
        f"measured fingertip pulp on both sides (simulation/contact.py); friction cone {touch['friction_cone']}, impratio "
        f"{touch['impratio']:g}: numerical settings without a source")
    for pair in cfg.get("contact_pairs", []):
        p = spec.add_pair()
        p.name, p.geomname1, p.geomname2, p.condim = pair["name"], pair["geom1"], pair["geom2"], 3
        fixtures.append({"type": "contact_pair", **pair, "contact_params": params})
    initial = cfg.get("initial_angles_rad", {})
    for jn in cfg.get("brace_joints", []):
        eq = spec.add_equality()
        eq.name, eq.type, eq.objtype = f"brace_{jn}", mujoco.mjtEq.mjEQ_JOINT, mujoco.mjtObj.mjOBJ_JOINT
        eq.name1 = jn
        eq.data[:5] = [float(initial.get(jn, 0.0)), 0.0, 0.0, 0.0, 0.0]
        # rigid apparatus: same stiffness rule as the joint limits (time constant = 2 x timestep)
        eq.solref = [2.0 * float(built.model.opt.timestep), 1.0]
        fixtures.append({"type": "joint_brace", "joint": jn, "held_at_rad": float(initial.get(jn, 0.0)),
                         "implementation": "MuJoCo joint equality constraint, solref = (2 x timestep, 1)",
                         "status": "experimental apparatus (forearm/wrist brace), not anatomy"})
    obj = cfg.get("object")
    if obj:
        frame, d0 = _hand_frame_at_neutral(built.model)
        bases = [d0.xpos[built.model.body(f"{k}proxph_r").id] for k in (2, 3, 4, 5)]
        centre = np.mean(bases, axis=0) - frame.dorsal * (obj["radius_m"] + obj["palmar_clearance_m"])
        # cylinder axis (local z) along the hand's radial axis
        z = frame.radial
        x = frame.distal - frame.distal.dot(z) * z
        x /= np.linalg.norm(x)
        rot = np.column_stack([x, np.cross(z, x), z])
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, rot.ravel())
        g = spec.worldbody.add_geom()
        g.name, g.type = obj["name"], mujoco.mjtGeom.mjGEOM_CYLINDER
        g.size = [obj["radius_m"], obj["half_length_m"], 0]
        g.pos, g.quat = centre.tolist(), quat.tolist()
        g.contype, g.conaffinity, g.condim = 1, 1, 3
        g.rgba = [0.3, 0.5, 0.9, 0.5]
        fixtures.append({"type": "static_object", **obj, "centre_world_m": centre.round(5).tolist(),
                         "quat_wxyz_world": quat.round(6).tolist(), "geom_axis": "local z (MuJoCo cylinder)",
                         "placement": "palmar to the mean of proximal phalanx II-V origins at qpos0; "
                                      "axis along the hand radial axis",
                         "status": "illustrative task fixture, not anatomy"})
    model = spec.compile()
    if touch is not None:
        apply_contact_model(model, touch)
    if timestep is not None:
        model.opt.timestep = timestep
    return model, {"patches": list(patches), "fixtures": fixtures, "timestep_s": float(model.opt.timestep),
                   "solver": int(model.opt.solver), "integrator": int(model.opt.integrator),
                   "iterations": int(model.opt.iterations), "myosim_commit": MYOSIM_PINNED_COMMIT}


def control_at(t: float, cfg: dict[str, Any], groups: dict[str, list[str]], model: mujoco.MjModel) -> np.ndarray:
    """Open-loop activation command at time t: per muscle, max over active phases (linear ramps)."""
    u = np.zeros(model.nu)
    for ph in cfg.get("phases", []):
        if not ph["start_s"] <= t < ph["end_s"]:
            continue
        ramp = ph.get("ramp_s", 0.0)
        frac = 1.0 if ramp <= 0 else min(1.0, (t - ph["start_s"]) / ramp)
        for grp, level in ph["activations"].items():
            for name in groups.get(grp, [grp]):
                a = model.actuator(name).id
                u[a] = max(u[a], float(level) * frac)
    return np.clip(u, 0.0, 1.0)


def contact_normal_forces(model: mujoco.MjModel, data: mujoco.MjData, geoms: set[int] | None) -> tuple[float, set[int]]:
    """Total contact normal force (N) involving any geom in ``geoms`` (all contacts if None) and hand bodies touched."""
    total, bodies = 0.0, set()
    f6 = np.zeros(6)
    for i in range(data.ncon):
        c = data.contact[i]
        if geoms is not None and c.geom1 not in geoms and c.geom2 not in geoms:
            continue
        mujoco.mj_contactForce(model, data, i, f6)
        total += abs(float(f6[0]))
        for g in (c.geom1, c.geom2):
            if geoms is None or g not in geoms:
                bodies.add(int(model.geom_bodyid[g]))
    return total, bodies


@dataclass
class TaskResult:
    task_id: str
    meta: dict[str, Any]
    columns: list[str]
    rows: np.ndarray
    metrics: dict[str, Any] = field(default_factory=dict)
    success: dict[str, Any] = field(default_factory=dict)

    def column(self, name: str) -> np.ndarray:
        return self.rows[:, self.columns.index(name)]

    def to_csv(self) -> str:
        buf = io.StringIO()
        buf.write(f"# BioHand Twin task {self.task_id}; MyoSim {self.meta['myosim_commit']}; "
                  f"patches {self.meta['patches']}; timestep {self.meta['timestep_s']} s\n"
                  "# units: time s, q rad, act dimensionless, tension N, len m, tip m (MuJoCo world), contact N\n")
        w = csv.writer(buf, lineterminator="\n")
        w.writerow(self.columns)
        for r in self.rows:
            w.writerow([f"{v:.6g}" for v in r])
        return buf.getvalue()


@dataclass(frozen=True)
class PreparedTask:
    """Everything a task needs that does not change between runs. ``run_task`` works on a copy of the model."""

    model: mujoco.MjModel
    meta: dict[str, Any]
    groups: dict[str, list[str]]
    envelope: dict[str, tuple[float, float]]


def prepare_task(cfg: dict[str, Any], timestep: float | None = None) -> PreparedTask:
    groups = yaml.safe_load(GROUPS.read_text(encoding="utf-8"))
    model, meta = build_task_model(cfg, timestep)
    return PreparedTask(model, meta, groups, muscle_validity_envelope(build_myohand("fragment").model, model))


def run_task(cfg: dict[str, Any], timestep: float | None = None, model_hook: Any = None,
             prepared: PreparedTask | None = None) -> TaskResult:
    """Run a task. ``model_hook(model)`` may perturb the compiled model (P8 sensitivity and N3 uncertainty only).

    ``prepared`` (from ``prepare_task``) saves rebuilding the model for every run; ``timestep`` is then already set.
    """
    if prepared is not None and timestep is not None:
        raise ValueError("give the timestep to prepare_task")
    prep = prepared or prepare_task(cfg, timestep)
    groups, meta, envelope = prep.groups, prep.meta, prep.envelope
    model = copy.copy(prep.model)
    if model_hook is not None:
        model_hook(model)
    model.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_ENERGY)
    data = mujoco.MjData(model)
    data.qpos[:] = qpos_from_angles(model, cfg.get("initial_angles_rad", {}))
    mujoco.mj_forward(model, data)
    obj_geoms = {model.geom(cfg["object"]["name"]).id} if cfg.get("object") else None
    if obj_geoms is not None and contact_normal_forces(model, data, obj_geoms)[1]:
        raise ValueError(f"{cfg['id']}: object is in contact with the hand at t=0; increase clearance")
    pair_geoms = None
    if cfg.get("contact_pairs"):
        pair_geoms = {model.geom(p["geom1"]).id for p in cfg["contact_pairs"]}
    joints = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) for j in range(model.njnt)]
    acts = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, a) for a in range(model.nu)]
    tip_ids = {k: model.site(v).id for k, v in FINGERTIP_SITES.items()}
    columns = (["time_s"] + [f"q_{j}_rad" for j in joints] + [f"act_{a}" for a in acts]
               + [f"tension_{a}_N" for a in acts] + [f"len_{a}_m" for a in acts]
               + [f"tip_{k}_{ax}_m" for k in tip_ids for ax in "xyz"] + ["contact_normal_N", "outside_envelope"])
    n_steps = round(cfg["duration_s"] / model.opt.timestep)
    every = max(1, round(cfg.get("record_dt_s", 0.02) / model.opt.timestep))
    rows, finite, viol, ke, outside = [], True, 0.0, 0.0, 0
    contact_bodies: set[int] = set()

    def record() -> None:
        nonlocal outside
        ms = muscle_state(model, data)
        force, bodies = contact_normal_forces(model, data, obj_geoms if obj_geoms is not None else pair_geoms) \
            if (obj_geoms or pair_geoms) else (0.0, set())
        flag = bool(outside_muscle_validity(model, data.qpos, envelope))
        outside += int(flag)
        rows.append([data.time, *data.qpos[model.jnt_qposadr], *ms.activation, *ms.tension_N, *ms.length_m,
                     *[v for k in tip_ids for v in data.site_xpos[tip_ids[k]]], force, float(flag)])
        contact_bodies.update(bodies)

    record()
    policy = cfg.get("policy", {"type": "open_loop"})
    tracker = PoseTracker(model, policy, cfg) if policy["type"] == "pose_tracking_static_opt" else None
    for k in range(n_steps):
        if tracker is not None:
            data.ctrl[:] = tracker.control(data)
        else:
            data.ctrl[:] = control_at(data.time, cfg, groups, model)
        mujoco.mj_step(model, data)
        q = data.qpos[model.jnt_qposadr]
        viol = max(viol, float(np.max(np.maximum(model.jnt_range[:, 0] - q, q - model.jnt_range[:, 1]))))
        ke = max(ke, float(data.energy[1]))
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()):
            finite = False
            break
        if (k + 1) % every == 0:
            record()
    res = TaskResult(cfg["id"], meta, columns, np.array(rows))
    res.metrics = {
        "finite": finite, "max_limit_violation_rad": round(viol, 5), "max_kinetic_energy_J": round(ke, 6),
        "warnings": {mujoco.mjtWarning(i).name: int(data.warning[i].number)
                     for i in range(len(data.warning)) if data.warning[i].number},
        "fraction_samples_outside_muscle_validity_envelope": round(outside / len(rows), 4),
        "final_max_abs_qvel_rad_s": round(float(np.max(np.abs(data.qvel))), 5),
        "hand_bodies_in_contact": sorted(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, b) or str(b)
                                         for b in contact_bodies),
    }
    if tracker is not None:
        res.metrics["static_opt_solves"] = tracker.n_solves
        res.metrics["static_opt_max_residual_Nm"] = round(tracker.max_residual, 5)
        res.metrics["static_opt_median_residual_Nm"] = round(float(np.median(tracker.residuals)), 5)
    res.metrics.update(task_metrics(res, model, cfg))
    res.success = evaluate(res.metrics, cfg.get("success", []))
    return res


def target_share(time_s: float | np.ndarray, reached_at_s: float) -> np.ndarray:
    """Share of the way from the starting posture to the target: minimum angular jerk, equation 12 of Friedman and Flash 2009
    (data/sources/finger_grasp_trajectory.yaml). With ``reached_at_s`` = 0 the target is there at once."""
    x = np.clip(np.asarray(time_s, dtype=float) / reached_at_s, 0.0, 1.0) if reached_at_s > 0 else np.ones(np.shape(time_s))
    return np.asarray(x**3 * (10.0 - 15.0 * x + 6.0 * x**2))


class PoseTracker:
    """Closed-loop muscle control: PD joint torques + gravity/bias compensation -> static optimization.

    Joints in ``target_angles_rad`` track their target (weight 1); other unbraced joints hold their initial
    angle with weight ``hold_weight``; braced joints get weight 0 (held by the brace). A new activation
    vector is solved every ``control_dt_s`` and held in between.

    Optional: ``compensate: spring`` leaves the joint damping uncompensated, and ``pinch_force_N`` adds the joint torques
    of two opposite forces that press the thumb and index fingertips together (data/experiments/pinch_control_v1.yaml).
    ``target_reached_at_s`` moves the target gradually from the starting posture (data/experiments/pinch_start_v1.yaml).
    """

    def __init__(self, model: mujoco.MjModel, policy: dict[str, Any], cfg: dict[str, Any]) -> None:
        from simulation.static_opt import solve_activations
        self._solve = solve_activations
        self.model, self.kp, self.kd = model, float(policy["kp_Nm_per_rad"]), float(policy["kd_Nms_per_rad"])
        self.lam = float(policy.get("lambda", 1e-3))
        self.spring_only = policy.get("compensate", "passive") == "spring"
        self.force = float(policy.get("pinch_force_N", 0.0))
        self.force_from, self.force_ramp = float(policy.get("pinch_force_from_s", 0.0)), float(policy.get("pinch_force_ramp_s", 0.0))
        self.period = max(1, round(policy.get("control_dt_s", 0.01) / model.opt.timestep))
        q_init = qpos_from_angles(model, cfg.get("initial_angles_rad", {}))
        self.q_target = qpos_from_angles(model, policy["target_angles_rad"], base=q_init)
        self.q_start, self.reached_at = q_init, float(policy.get("target_reached_at_s", 0.0))
        self.weights = np.full(model.nv, float(policy.get("hold_weight", 0.2)))
        for jn in policy["target_angles_rad"]:
            self.weights[model.jnt_dofadr[model.joint(jn).id]] = 1.0
        for jn in cfg.get("brace_joints", []):
            self.weights[model.jnt_dofadr[model.joint(jn).id]] = 0.0
        self.step, self.u = 0, np.zeros(model.nu)
        self.n_solves, self.max_residual = 0, 0.0
        self.residuals: list[float] = []

    def _press_together(self, data: mujoco.MjData) -> np.ndarray:
        """Joint torques of a unit force on the index tip towards the thumb tip and the opposite one on the thumb."""
        m = self.model
        thumb, index = (m.site(FINGERTIP_SITES[k]).id for k in ("thumb", "index"))
        line = data.site_xpos[thumb] - data.site_xpos[index]
        jac = np.zeros((2, 3, m.nv))
        for k, site in enumerate((index, thumb)):
            mujoco.mj_jacSite(m, data, jac[k], None, site)
        return (jac[0] - jac[1]).T @ (line / np.linalg.norm(line))

    def control(self, data: mujoco.MjData) -> np.ndarray:
        if self.step % self.period == 0:
            m = self.model
            goal = self.q_target
            if data.time < self.reached_at:
                goal = self.q_start + float(target_share(data.time, self.reached_at)) * (self.q_target - self.q_start)
            err = goal[m.jnt_qposadr] - data.qpos[m.jnt_qposadr]
            passive = data.qfrc_spring if self.spring_only else data.qfrc_passive
            tau = self.kp * err - self.kd * data.qvel + data.qfrc_bias - passive
            if self.force > 0 and data.time >= self.force_from:
                share = min(1.0, (data.time - self.force_from) / self.force_ramp) if self.force_ramp > 0 else 1.0
                tau += share * self.force * self._press_together(data)
            res = self._solve(m, data, tau, dof_weights=self.weights, lam=self.lam)
            self.u = res.activation
            self.n_solves += 1
            self.max_residual = max(self.max_residual, res.residual_norm)
            self.residuals.append(res.residual_norm)
        self.step += 1
        return self.u


def task_metrics(res: TaskResult, model: mujoco.MjModel, cfg: dict[str, Any]) -> dict[str, Any]:
    out: dict[str, Any] = {}
    t = res.column("time_s")
    for spec in cfg.get("metrics", []):
        kind, name = spec["kind"], spec["name"]
        win = (t >= spec.get("from_s", -np.inf)) & (t <= spec.get("to_s", np.inf))
        if kind == "finger_flexion_fraction":
            fr = []
            for mcp, pip in FINGER_FLEX:
                for jn in (mcp, pip):
                    hi = model.jnt_range[model.joint(jn).id][1]
                    fr.append(res.column(f"q_{jn}_rad")[win] / hi)
            out[name] = round(float(np.mean(np.array(fr), axis=0)[-1]), 4)
        elif kind in ("joint_max", "joint_min", "joint_final"):
            q = res.column(f"q_{spec['joint']}_rad")[win]
            out[name] = round(float({"joint_max": q.max(), "joint_min": q.min(), "joint_final": q[-1]}[kind]), 5)
        elif kind == "tip_distance":
            a, b = spec["tips"]
            pa = np.column_stack([res.column(f"tip_{a}_{x}_m") for x in "xyz"])
            pb = np.column_stack([res.column(f"tip_{b}_{x}_m") for x in "xyz"])
            dist = np.linalg.norm(pa - pb, axis=1)
            out[name] = round(float(dist[win].min() if spec.get("reduce") == "min" else dist[win][-1]), 5)
            out[name + "_initial"] = round(float(dist[0]), 5)
            out[name + "_ratio"] = round(out[name] / out[name + "_initial"], 4)
        elif kind == "contact_force_mean":
            out[name] = round(float(res.column("contact_normal_N")[win].mean()), 4)
        elif kind == "contact_force_min":
            out[name] = round(float(res.column("contact_normal_N")[win].min()), 4)
        elif kind == "largest_target_error":
            target = cfg["policy"]["target_angles_rad"]
            out[name] = round(max(float(np.abs(res.column(f"q_{j}_rad")[win] - q).max()) for j, q in target.items()), 5)
        elif kind == "largest_course_error":            # against the moving target
            share = target_share(t, cfg["policy"].get("target_reached_at_s", 0.0))
            columns = {j: res.column(f"q_{j}_rad") for j in cfg["policy"]["target_angles_rad"]}
            out[name] = round(max(float(np.abs(columns[j] - columns[j][0] - share * (q - columns[j][0]))[win].max())
                                  for j, q in cfg["policy"]["target_angles_rad"].items()), 5)
        elif kind == "n_contact_bodies":
            out[name] = len(res.metrics.get("hand_bodies_in_contact", []))
        else:
            raise ValueError(f"unknown metric kind {kind!r}")
    return out


def passed_without_posture(success: dict[str, Any]) -> bool:
    """Verdict without the posture criterion of D3 (2026-12-26). P8, N3, D1, D2 and the fixes counted the other criteria only."""
    return bool(success["numerically_healthy"] and all(c["passed"] for c in success["checks"] if not c.get("posture")))


def evaluate(metrics: dict[str, Any], criteria: list[dict[str, Any]]) -> dict[str, Any]:
    checks = []
    for c in criteria:
        val = metrics[c["metric"]]
        ok = bool(OPS[c["op"]](val, c["value"]))
        checks.append({**c, "observed": val, "passed": ok})
    health = metrics["finite"] and not metrics["warnings"]
    return {"all_passed": health and all(c["passed"] for c in checks), "numerically_healthy": health,
            "checks": checks}
