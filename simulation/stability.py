"""Is a posture stable when the muscle activations are held constant?

``growth_rates`` linearises one simulation step (MuJoCo's own finite differences) and returns how fast small deviations grow
or shrink. A positive rate g means that a deviation grows by a factor e every 1/g seconds: a pressed finger that buckles.
``stiffness_parts`` says which torques cause it.
"""

from __future__ import annotations

import copy
from dataclasses import dataclass

import mujoco
import numpy as np

from simulation.static_opt import muscle_affine_terms


@dataclass(frozen=True)
class Mode:
    rate_per_s: float
    flips: bool                      # the sign changes at every step: a numerical instability, not a movement
    joints: dict[str, float]         # share of each joint, largest = 1


def growth_rates(model: mujoco.MjModel, data: mujoco.MjData, count: int = 2, eps: float = 1e-6) -> list[Mode]:
    """The fastest growing deviations of position and speed with activations held. ``data`` is not changed."""
    n, k = 2 * model.nv + model.na, 2 * model.nv
    a = np.zeros((n, n))
    mujoco.mjd_transitionFD(model, copy.copy(data), eps, True, a, None, None, None)
    values, vectors = np.linalg.eig(a[:k, :k])
    rates = np.log(np.maximum(np.abs(values), 1e-300)) / model.opt.timestep
    names = [model.joint(int(j)).name for j in model.dof_jntid]
    out = []
    for i in np.argsort(-rates)[:count]:
        v = vectors[: model.nv, i]
        v = np.real(v / v[np.argmax(np.abs(v))])
        out.append(Mode(float(rates[i]), bool(values[i].real < 0), {names[d]: float(v[d]) for d in np.argsort(-np.abs(v))[:4]}))
    return out


def stiffness_parts(model: mujoco.MjModel, data: mujoco.MjData, joints: list[str], step: float = 1e-4) -> dict[str, np.ndarray]:
    """Restoring stiffness (N m/rad) of some hinge joints, split by cause, with speeds zero and activations held.

    Positive resists a deviation, negative drives it on. ``moment_arms`` is the part of the muscles that comes from tendon
    tension times the change of its moment arm with the angle; ``muscle_length`` comes from the force-length curves.
    """
    dofs = [int(model.joint(j).dofadr[0]) for j in joints]
    base = copy.copy(data)
    base.qvel[:] = 0.0

    def torques(d: mujoco.MjData) -> tuple[dict[str, np.ndarray], np.ndarray]:
        mujoco.mj_forward(model, d)
        return ({"muscles": d.qfrc_actuator[dofs].copy(), "springs": d.qfrc_spring[dofs].copy(),
                 "gravity": -d.qfrc_bias[dofs].copy(), "contact_and_limits": d.qfrc_constraint[dofs].copy()},
                muscle_affine_terms(model, d)[0][:, dofs])

    start = copy.copy(base)
    mujoco.mj_forward(model, start)
    tension = start.actuator_force.copy()
    out: dict[str, np.ndarray] = {}
    for column, joint in enumerate(joints):
        sides = []
        for sign in (1.0, -1.0):
            d = copy.copy(base)
            d.qpos[int(model.joint(joint).qposadr[0])] += sign * step
            sides.append(torques(d))
        for name in sides[0][0]:
            out.setdefault(name, np.zeros((len(joints),) * 2))[:, column] = -(sides[0][0][name] - sides[1][0][name]) / (2 * step)
        out.setdefault("moment_arms", np.zeros((len(joints),) * 2))[:, column] = -(tension @ (sides[0][1] - sides[1][1])) / (2 * step)
    out["muscle_length"] = out["muscles"] - out["moment_arms"]
    return out


def weakest_direction(parts: dict[str, np.ndarray]) -> tuple[float, np.ndarray]:
    """Smallest stiffness (N m/rad) of the summed parts and its direction."""
    total = parts["muscles"] + parts["springs"] + parts["gravity"] + parts["contact_and_limits"]
    values, vectors = np.linalg.eigh((total + total.T) / 2)
    v = vectors[:, 0]
    return float(values[0]), v * np.sign(v[np.argmax(np.abs(v))])
