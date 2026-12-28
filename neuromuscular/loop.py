"""The neural control loop. It writes ``data.ctrl`` and nothing else.

Each timestep:

1. ``mj_step1``: MuJoCo computes positions, velocities, moment arms and lengths for the current state.
2. If feedback is on, the sensors are read (delayed, noisy).
3. The controller returns a neural drive; the enabled reflexes add to it.
4. Optional motor-unit pool: drive -> excitation (otherwise excitation = drive).
5. Safeguards limit the excitation; an optional excitation mask (a nerve lesion) zeroes masked actuators;
   the result is written to ``data.ctrl``.
6. ``mj_step2``: MuJoCo computes activation dynamics, muscle force and integrates.

With the Euler integrator ``mj_step1`` + ``mj_step2`` is identical to ``mj_step``, so the loop adds no
dynamics of its own. Muscle force, activation and joint torque stay entirely MuJoCo's
(docs/MUSCLE_MODEL_EQUATIONS.md, section 10).
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from neuromuscular.controllers import Controller
from neuromuscular.motor_units import MotorUnitPool
from neuromuscular.safeguards import Safeguards
from neuromuscular.sensors import SensorSuite
from simulation.tasks import contact_normal_forces


@dataclass
class LoopLog:
    time_s: list[float] = field(default_factory=list)
    q_rad: list[np.ndarray] = field(default_factory=list)
    ctrl: list[np.ndarray] = field(default_factory=list)
    act: list[np.ndarray] = field(default_factory=list)
    tension_N: list[np.ndarray] = field(default_factory=list)
    reflex_drive: list[np.ndarray] = field(default_factory=list)
    completed: bool = True              # False when a safeguard check stopped the run
    finite: bool = True                 # final state finite
    stopped_at_s: float | None = None

    def arrays(self) -> dict[str, np.ndarray]:
        return {k: np.array(getattr(self, k)) for k in ("time_s", "q_rad", "ctrl", "act", "tension_N", "reflex_drive")}


class NeuromuscularLoop:
    def __init__(self, model: mujoco.MjModel, controller: Controller, sensors: SensorSuite | None = None,
                 reflexes: Sequence[Any] = (), pool: MotorUnitPool | None = None,
                 safeguards: Safeguards | None = None, feedback: bool = True,
                 excitation_mask: np.ndarray | None = None) -> None:
        if feedback and getattr(controller, "uses_feedback", False) and sensors is None:
            raise ValueError(f"{type(controller).__name__} uses feedback and needs sensors")
        for r in reflexes:
            missing = set(r.requires) - set(sensors.specs if sensors else ())
            if feedback and missing:
                raise ValueError(f"{type(r).__name__} needs sensor channels {sorted(missing)}")
        self.model, self.controller, self.sensors = model, controller, sensors
        self.reflexes, self.pool, self.feedback = tuple(reflexes), pool, feedback
        self.safeguards = safeguards or Safeguards()
        # 0 for actuators that may not be excited (e.g. a nerve lesion, simulation.lesions); applied last
        self.excitation_mask = None if excitation_mask is None else np.asarray(excitation_mask, dtype=float)
        self._limited = model.jnt_limited.astype(bool)
        self._qadr, self._vadr, self._ranges = model.jnt_qposadr.copy(), model.jnt_dofadr.copy(), model.jnt_range.copy()

    def reset(self, data: mujoco.MjData) -> None:
        mujoco.mj_forward(self.model, data)
        self.controller.reset(self.model, data)
        if self.sensors is not None:
            self.sensors.reset()
        for r in self.reflexes:
            r.reset()
        self.safeguards.reset()
        self._contact = 0.0
        self._step = 0
        self._u_prev = data.ctrl.copy()
        self.last_drive = np.zeros(self.model.nu)
        self.last_sensed: dict[str, np.ndarray] | None = None

    def step(self, data: mujoco.MjData) -> tuple[bool, np.ndarray]:
        """Advance one timestep. Returns (state ok, reflex drive applied)."""
        m = self.model
        mujoco.mj_step1(m, data)
        sensed = self.sensors.read(data, self._contact) if self.feedback and self.sensors is not None else None
        self.last_sensed = sensed                    # kept for display only; not read by the loop
        drive = np.asarray(self.controller.command(m, data, sensed, self._step), dtype=float).copy()
        reflex = np.zeros(m.nu)
        if sensed is not None:
            for r in self.reflexes:
                delta = r(sensed, drive + reflex)
                reflex += delta
        drive = np.minimum(np.maximum(drive + reflex, 0.0), 1.0)
        self.last_drive = drive                      # kept for display only; not read by the loop
        u = self.pool.excitation_from_drive(drive) if self.pool is not None else drive
        capped = self.safeguards.max_tension_fraction is not None
        tension = -data.actuator_force / m.actuator_gainprm[:, 2] if capped else None
        u = self.safeguards.limit(u, self._u_prev, m.opt.timestep, tension)
        if self.excitation_mask is not None:
            u = u * self.excitation_mask
        data.ctrl[:] = u
        mujoco.mj_step2(m, data)
        self._u_prev = u
        self._step += 1
        if self.sensors is not None and self.sensors.contact_geoms is not None:
            self._contact = contact_normal_forces(m, data, self.sensors.contact_geoms)[0]
        ok = self.safeguards.check(data.qpos[self._qadr], data.qvel[self._vadr], self._ranges, self._limited)
        return ok, reflex

    def run(self, data: mujoco.MjData, duration_s: float, record_dt_s: float = 0.01) -> LoopLog:
        """Reset, then step for ``duration_s``; a divergent run stops and is marked not finite. ``record_dt_s=0``: every step."""
        self.reset(data)
        log = LoopLog()

        def rec(reflex: np.ndarray) -> None:
            log.time_s.append(float(data.time))
            log.q_rad.append(data.qpos[self.model.jnt_qposadr].copy())
            log.ctrl.append(data.ctrl.copy())
            log.act.append(data.act.copy())
            log.tension_N.append(-data.actuator_force.copy())
            log.reflex_drive.append(reflex.copy())

        record_every = max(1, round(record_dt_s / self.model.opt.timestep))
        rec(np.zeros(self.model.nu))
        for k in range(round(duration_s / self.model.opt.timestep)):
            ok, reflex = self.step(data)
            if not ok:
                log.completed, log.stopped_at_s = False, float(data.time)
                break
            if (k + 1) % record_every == 0:
                rec(reflex)
        log.finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
        return log
