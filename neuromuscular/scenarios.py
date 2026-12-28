"""Scenarios shared by the M3 experiments and the M6 live neural workspace."""

from __future__ import annotations

import mujoco

from simulation.tasks import build_task_model

#: The M3 wrist scenario: only these joints move; every other joint is braced.
WRIST_FREE_JOINTS = ("flexion_r", "deviation_r")


def wrist_plant(free: tuple[str, ...] = WRIST_FREE_JOINTS) -> tuple[mujoco.MjModel, tuple[str, ...]]:
    """Reference model with every joint braced except ``free`` (MuJoCo joint equality braces, as in P5)."""
    base, _ = build_task_model({"id": "m3_base"})
    braced = tuple(base.joint(j).name for j in range(base.njnt) if base.joint(j).name not in free)
    model, _ = build_task_model({"id": "m3_wrist", "brace_joints": list(braced)})
    return model, braced
