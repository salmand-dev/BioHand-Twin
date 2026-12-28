"""Nerve lesions as excitation masks, and isometric joint-torque capacity (N1, docs/NEXT_RELEASE_PLAN.md).

A lesion removes the actuators a nerve (or one of its branches) supplies, according to the Gray 1918 links in
data/anatomy/innervation.yaml. It acts only on excitation: lesioned actuators get zero excitation, while MuJoCo
still computes their passive force. Nothing here models atrophy, contracture, adaptation or sensory loss.

Parts supplied by more than one nerve (flexor digitorum profundus: the source gives no split by digit) are handled
by a stated setting: ``shared="keep"`` leaves them active, ``shared="remove"`` removes them. Both are bounds, not an
answer.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import mujoco
import numpy as np

from simulation.anatomy_catalog import Catalog

SHARED_POLICIES = ("keep", "remove")


@dataclass(frozen=True)
class LesionSet:
    target: str                      # nerve or branch id
    kind: str                        # "nerve" or "branch"
    shared: str                      # "keep" or "remove"
    removed: tuple[str, ...]         # actuators whose excitation is held at 0
    shared_parts: tuple[str, ...]    # parts the target supplies together with another nerve
    removed_parts: tuple[str, ...] = field(default=())


def lesion_targets(catalog: Catalog) -> dict[str, str]:
    """Every nerve and branch id that at least one link names, with its kind."""
    out: dict[str, str] = {}
    for link in catalog.innervation["links"]:
        out[link["nerve"]] = "nerve"
        if link.get("branch"):
            out[link["branch"]] = "branch"
    return out


def lesion_set(catalog: Catalog, target: str, shared: str = "keep") -> LesionSet:
    """Actuators removed by a lesion of ``target`` (a nerve id, or a branch id), using the part-level links."""
    if shared not in SHARED_POLICIES:
        raise ValueError(f"shared must be one of {SHARED_POLICIES}")
    targets = lesion_targets(catalog)
    if target not in targets:
        raise ValueError(f"unknown lesion target {target!r}; known: {sorted(targets)}")
    kind = targets[target]

    def hit(nerve: str, branch: str | None) -> bool:
        return nerve == target if kind == "nerve" else branch == target

    lost, shared_parts = [], []
    for pid in catalog.parts:
        links = catalog.nerve_links(pid)
        if not any(hit(link.nerve, link.branch) for link in links):
            continue
        if any(not hit(link.nerve, link.branch) for link in links):     # also supplied by another nerve or branch
            shared_parts.append(pid)
        lost.append(pid)
    removed_parts = [p for p in lost if shared == "remove" or p not in shared_parts]
    removed = sorted({a for p in removed_parts for a in catalog.parts[p].actuators})
    return LesionSet(target, kind, shared, tuple(removed), tuple(sorted(shared_parts)), tuple(sorted(removed_parts)))


def excitation_mask(model: mujoco.MjModel, removed: tuple[str, ...] | list[str]) -> np.ndarray:
    mask = np.ones(model.nu)
    for name in removed:
        mask[model.actuator(name).id] = 0.0
    return mask


def torque_coefficients(model: mujoco.MjModel, data: mujoco.MjData) -> np.ndarray:
    """c[a, j]: generalised force on dof j per unit activation of actuator a, isometric (zero velocity), N·m.

    From MuJoCo's own terms: qfrc = momentᵀ (gain · act + bias), gain = mju_muscleGain at zero velocity.
    Requires mj_forward on ``data``.
    """
    moment = np.zeros((model.nu, model.nv))
    mujoco.mju_sparse2dense(moment, data.actuator_moment, data.moment_rownnz, data.moment_rowadr, data.moment_colind)
    gain = np.array([mujoco.mju_muscleGain(data.actuator_length[a], 0.0, model.actuator_lengthrange[a],
                                           model.actuator_acc0[a], model.actuator_gainprm[a, :9])
                     for a in range(model.nu)])
    return moment * gain[:, None]


def torque_capacity(model: mujoco.MjModel, data: mujoco.MjData, mask: np.ndarray | None = None) -> dict[str, dict[str, float]]:
    """Largest active isometric torque each joint can receive in each direction, at the current posture (N·m).

    Exact for activation in [0, 1]: the torque is linear in activation, so the maximum takes every actuator that
    pushes the joint the right way at full activation. Passive force is excluded (it does not depend on activation).
    """
    c = torque_coefficients(model, data)
    if mask is not None:
        c = c * mask[:, None]
    out = {}
    for j in range(model.njnt):
        name = model.joint(j).name
        col = c[:, model.jnt_dofadr[j]]
        out[name] = {"positive_Nm": float(np.clip(col, 0, None).sum()), "negative_Nm": float(np.clip(col, None, 0).sum())}
    return out


def capacity_fraction(lesioned: dict[str, dict[str, float]], intact: dict[str, dict[str, float]],
                      floor_nm: float = 1e-6) -> dict[str, dict[str, float | None]]:
    """Lesioned capacity as a fraction of the intact one; None where the intact capacity is (near) zero."""
    out: dict[str, dict[str, float | None]] = {}
    for j, row in intact.items():
        out[j] = {}
        for k in ("positive_Nm", "negative_Nm"):
            out[j][k.replace("_Nm", "")] = (lesioned[j][k] / row[k]) if abs(row[k]) > floor_nm else None
    return out
