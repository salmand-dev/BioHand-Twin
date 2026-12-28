"""Uncertainty bands of joint curves (N3): repeat a task with published parameter spreads applied.

The study file (data/experiments/uncertainty_v2.yaml; version 1 belongs to reference model v1) lists what varies, from which source, and what stays fixed.
This module turns it into random factors, applies them to a copy of the task's model and collects the joint angles.

Each varied quantity is multiplied by a factor with mean 1. With relative spread cv (published SD / mean):

    factor = exp(s z - s^2 / 2),  s^2 = ln(1 + cv^2),  z standard normal            (log-normal, mean 1, SD cv)

Forearm muscles share one body-size draw z0, because the source found that muscle sizes scale together:

    ln factor_m = a_m z0 + b_m z_m - (a_m^2 + b_m^2) / 2
    b_m^2 = ln(1 + cv_fraction^2),  a_m^2 = max(0, ln(1 + cv_PCSA^2) - b_m^2)

so each muscle keeps its published PCSA spread, and the spread between muscles is that of the PCSA fractions.

Stiffness and damping of the finger joints (version 2) were measured on the same 23 people, so they keep that pattern:

    z_j = sum over people p of c_jp z_p,  c_jp = standardised logarithm of person p's value (sum of squares 1)

Run i always gets the same draws, whatever the task or the number of runs: it is one virtual person.

The band covers only the listed parameters. It is not a confidence interval of a real hand, and a narrow band does not
mean that a curve is right: errors shared by all runs (geometry, muscle curves, the task's input) are not in it.
"""

from __future__ import annotations

import hashlib
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from simulation.patches import PATCH_DIR
from simulation.tasks import (
    PreparedTask,
    load_config,
    load_config_v1,
    passed_without_posture,
    run_task,
)

ROOT = Path(__file__).resolve().parents[1]
STUDY_V1 = ROOT / "data" / "experiments" / "uncertainty_v1.yaml"    # reference model v1; D1 to D3 use its draws
STUDY = ROOT / "data" / "experiments" / "uncertainty_v2.yaml"
BODY_SIZE = "body_size"
#: Which patch turned a source file's total stiffness into the model's spring.
STIFFNESS_PATCH = {"data/sources/passive_joint_stiffness.yaml": "passive_stiffness_v1",
                   "data/sources/finger_passive_dynamics.yaml": "finger_dynamics_v2"}


@dataclass(frozen=True)
class Parameter:
    """One varied quantity: a joint's total stiffness or damping, or the peak force of a group of actuators."""

    id: str
    kind: str                       # "joint_stiffness", "joint_damping" or "peak_force"
    targets: tuple[str, ...]        # one joint, or the actuators that share the factor
    cv: float                       # published relative spread (SD / mean)
    own_cv: float                   # the part not shared through body size (equal to cv if nothing is shared)
    source_file: str
    published: str                  # the published numbers, as text for reports
    total_stiffness: float = 0.0    # N m/rad, joint stiffness only
    damping: float = 0.0            # N m s/rad, joint damping only
    pattern: tuple[float, ...] = ()  # weight of each measured person's draw (sum of squares 1); empty: a draw of its own


def _read(rel: str) -> dict[str, Any]:
    return yaml.safe_load((ROOT / rel).read_text(encoding="utf-8"))


def load_study(path: Path = STUDY) -> dict[str, Any]:
    study = yaml.safe_load(path.read_text(encoding="utf-8"))
    study["sha256"] = hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    return study


def _stiffness_spread(row: dict[str, Any]) -> tuple[float, float, str]:
    """(mean, SD, text) of a joint's published stiffness. Raises if the source gives no spread for this joint."""
    if row["evidence"] != "measured":
        raise ValueError("only a measured stiffness has a spread")
    values = [float(v) for v in row["values_Nm_per_rad"]]
    if "sd_Nm_per_rad" in row:
        sds = [float(v) for v in row["sd_Nm_per_rad"]]
        text = ", ".join(f"{v} ± {s}" for v, s in zip(values, sds, strict=True)) + " N m/rad (two directions)"
        return float(np.mean(values)), float(np.mean(sds)), text
    if len(values) < 3:
        raise ValueError("no published spread")
    return float(np.mean(values)), float(np.std(values, ddof=1)), f"{values} N m/rad ({len(values)} subjects)"


def _people_pattern(values: np.ndarray) -> tuple[float, ...]:
    """Standardised logarithms of one value per person, sum of squares 1. A gap (nan) counts as the mean, so its weight is 0."""
    x = np.log(values)
    x = np.nan_to_num(x - np.nanmean(x))
    return tuple(float(v) for v in x / np.linalg.norm(x))


def _finger_parameters(block: Mapping[str, Any]) -> list[Parameter]:
    out, rows = [], _read(block["source_file"])["joints"]
    for kind, key, unit in (("joint_stiffness", "values_Nm_per_rad", "N m/rad"), ("joint_damping", "damping_Nms_per_rad", "N m s/rad")):
        for joint in block["joints"]:
            if rows[joint]["evidence"] != "measured":
                raise ValueError("only a measured value has a spread")
            v = np.array([np.nan if x is None else x for x in rows[joint][key]], dtype=float)
            mean, sd, people = float(np.nanmean(v)), float(np.nanstd(v, ddof=1)), int(np.isfinite(v).sum())
            out.append(Parameter(f"{kind.removeprefix('joint_')}_{joint}", kind, (joint,), sd / mean, sd / mean, block["source_file"],
                                 f"{mean:.3g} ± {sd:.2g} {unit} ({people} people)",
                                 total_stiffness=mean if kind == "joint_stiffness" else 0.0,
                                 damping=mean if kind == "joint_damping" else 0.0, pattern=_people_pattern(v)))
    return out


def parameters(study: Mapping[str, Any]) -> list[Parameter]:
    """The varied parameters, with every spread read from its source file."""
    out: list[Parameter] = []
    block = study["parameters"]["joint_stiffness"]
    src = _read(block["source_file"])["joints"]
    for joint in block["joints"]:
        mean, sd, text = _stiffness_spread(src[joint])
        out.append(Parameter(f"stiffness_{joint}", "joint_stiffness", (joint,), sd / mean, sd / mean,
                             block["source_file"], text, mean))
    if "finger_stiffness_and_damping" in study["parameters"]:
        out += _finger_parameters(study["parameters"]["finger_stiffness_and_damping"])
    block = study["parameters"]["forearm_muscle_force"]
    muscles = _read(block["source_file"])["muscles"]
    for key, actuators in block["actuators"].items():
        (mean, sd), (f_mean, f_sd) = muscles[key]["pcsa_cm2"], muscles[key]["pcsa_fraction_percent"]
        out.append(Parameter(f"force_{key}", "peak_force", tuple(actuators), sd / mean, f_sd / f_mean,
                             block["source_file"], f"PCSA {mean} ± {sd} cm2; share {f_mean} ± {f_sd} %"))
    block = study["parameters"]["added_muscle_force"]
    st = _read(block["source_file"])["specific_tension"]
    cv = st["sd_N_per_mm2"] / st["value_N_per_mm2"]
    out.append(Parameter("specific_tension_added_muscles", "peak_force", tuple(block["actuators"]), cv, cv,
                         block["source_file"], f"{st['value_N_per_mm2']} ± {st['sd_N_per_mm2']} N/mm2"))
    return out


def shares_body_size(p: Parameter) -> bool:
    return p.id.startswith("force_")


def loadings(p: Parameter) -> tuple[float, float]:
    """(a, b) of ln factor = a z0 + b z - (a^2 + b^2) / 2."""
    total, own = np.log1p(p.cv ** 2), np.log1p(p.own_cv ** 2)
    if not shares_body_size(p):
        return 0.0, float(np.sqrt(total))
    return float(np.sqrt(max(0.0, total - own))), float(np.sqrt(own))


def draw_names(params: list[Parameter]) -> list[str]:
    """The body size, one draw per parameter without a pattern, then one per measured person of the finger data."""
    people = max((len(p.pattern) for p in params), default=0)
    return [BODY_SIZE, *[p.id for p in params if not p.pattern], *[f"finger_person_{k + 1}" for k in range(people)]]


def draws(study: Mapping[str, Any], params: list[Parameter], run: int) -> dict[str, float]:
    """Standard-normal draws of one run, named as in ``draw_names``."""
    names = draw_names(params)
    z = np.random.default_rng([int(study["seed"]), run]).standard_normal(len(names))
    return dict(zip(names, (float(v) for v in z), strict=True))


def own_draw(p: Parameter, z: Mapping[str, float]) -> float:
    """The standard-normal value behind one parameter's own part."""
    return sum(c * z[f"finger_person_{k + 1}"] for k, c in enumerate(p.pattern)) if p.pattern else z[p.id]


def factors(params: list[Parameter], z: Mapping[str, float], shape: str = "log-normal",
            floor: float = 0.05) -> dict[str, float]:
    """Multiplier of each parameter. ``shape="normal"`` is the shape check: 1 + a z0 + b z, not below ``floor``."""
    out = {}
    for p in params:
        a, b = loadings(p)
        if shape == "log-normal":
            out[p.id] = float(np.exp(a * z[BODY_SIZE] + b * own_draw(p, z) - (a * a + b * b) / 2))
        elif shape == "normal":
            # the same split between shared and own part, scaled to the published relative spread
            scale = p.cv / np.hypot(a, b)
            out[p.id] = float(max(floor, 1 + scale * (a * z[BODY_SIZE] + b * own_draw(p, z))))
        else:
            raise ValueError(f"unknown shape {shape!r}")
    return out


def apply_factors(model: mujoco.MjModel, params: list[Parameter], factor: Mapping[str, float]) -> None:
    """Change ``model`` in place. A factor of one leaves it bit-identical."""
    for p in params:
        f = factor[p.id]
        if f == 1.0:
            continue
        if p.kind == "joint_stiffness":
            # The spring is the total minus the muscles' own passive part, taken at its nominal value (as in the patches).
            j = model.joint(p.targets[0]).id
            spring = float(np.ravel(model.jnt_stiffness[j])[0])
            model.jnt_stiffness[j] = max(0.0, spring + p.total_stiffness * (f - 1.0))
        elif p.kind == "joint_damping":
            model.dof_damping[model.jnt_dofadr[model.joint(p.targets[0]).id]] *= f
        else:
            for name in p.targets:
                a = model.actuator(name).id
                model.actuator_gainprm[a, 2] *= f
                model.actuator_biasprm[a, 2] *= f


def check_targets(model: mujoco.MjModel, params: list[Parameter]) -> None:
    """Every target exists, has a positive nominal value from the parameter's source, and belongs to one parameter only."""
    seen: set[tuple[str, str]] = set()
    patches = {p.source_file: _read(str((PATCH_DIR / f"{STIFFNESS_PATCH[p.source_file]}.yaml").relative_to(ROOT)))["changes"]
               for p in params if p.kind == "joint_stiffness"}
    for p in params:
        for t in p.targets:
            if (p.kind, t) in seen:
                raise ValueError(f"{t} is varied twice")
            seen.add((p.kind, t))
            if p.kind == "peak_force":
                nominal = float(model.actuator_gainprm[model.actuator(t).id, 2])
            elif p.kind == "joint_damping":
                nominal = float(model.dof_damping[model.jnt_dofadr[model.joint(t).id]])
                if not np.isclose(nominal, p.damping, rtol=1e-3):
                    raise ValueError(f"{t}: the model and the source disagree on the damping")
            else:
                nominal = float(np.ravel(model.jnt_stiffness[model.joint(t).id])[0])
                target = next(r["target_total_Nm_per_rad"] for r in patches[p.source_file]
                              if r.get("joint") == t and "target_total_Nm_per_rad" in r)
                if abs(target - p.total_stiffness) > min(5e-5, 2e-3 * p.total_stiffness):
                    raise ValueError(f"{t}: the patch and the source disagree on the total stiffness")
            if not nominal > 0:
                raise ValueError(f"{t} has no positive nominal value to scale")


@dataclass(frozen=True)
class Sample:
    """One run: joint angles (time x joint, rad), and whether it is usable."""

    q: np.ndarray
    ok: bool
    passed: bool                    # the task's own success criteria; study version 1: without the posture criterion of D3
    outside_envelope: float         # share of samples outside the muscle validity envelope


def study_task(study: Mapping[str, Any], task: str) -> dict[str, Any]:
    """The task on the reference model that the study belongs to."""
    return load_config_v1(task) if study["study_id"] == "uncertainty_v1" else load_config(task)


def criteria_met(study: Mapping[str, Any], success: dict[str, Any]) -> bool:
    return bool(success["all_passed"]) if study.get("criteria") == "all" else passed_without_posture(success)


def run_sample(cfg: dict[str, Any], prepared: PreparedTask, params: list[Parameter], factor: Mapping[str, float],
               study: Mapping[str, Any]) -> tuple[np.ndarray, list[str], Sample]:
    """Returns (time, joint names, sample)."""
    res = run_task(cfg, prepared=prepared, model_hook=lambda m: apply_factors(m, params, factor))
    cols = [i for i, c in enumerate(res.columns) if c.startswith("q_")]
    names = [res.columns[i][2:-4] for i in cols]
    ok = bool(res.metrics["finite"] and not res.metrics["warnings"])
    return res.column("time_s"), names, Sample(res.rows[:, cols], ok, criteria_met(study, res.success),
                                               res.metrics["fraction_samples_outside_muscle_validity_envelope"])


def convergence(q: np.ndarray, percentiles: list[float], limit_deg: float, limit_share: float) -> dict[str, np.ndarray]:
    """Outer percentiles of the first half of the runs against all runs, per joint. ``q``: run x time x joint, rad."""
    outer = [min(percentiles), max(percentiles)]
    half, full = np.percentile(q[: len(q) // 2], outer, axis=0), np.percentile(q, outer, axis=0)
    change = np.degrees(np.abs(half - full)).max(axis=(0, 1))
    width = np.degrees(full[1] - full[0]).max(axis=0)
    return {"change_deg": change, "width_deg": width, "ok": change <= np.maximum(limit_deg, limit_share * width)}
