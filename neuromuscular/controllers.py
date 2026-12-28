"""Controllers: each returns a neural drive per muscle in [0, 1].

All are **computational abstractions**, not models of motor cortex or spinal circuits:

* ``OpenLoop``: a drive given as a function of time (for example a P5 task's activation phases).
* ``SynergyController``: drive = W c, with W a fixed non-negative muscle-weight matrix. A control
  convenience; W is not a measured synergy.
* ``PIDStaticOpt``: joint-space PID on the *sensed* joint angles, turned into muscle drive by static
  optimisation (``simulation.static_opt``). With feedback off it sends only its feedforward drive, the
  static-optimisation solution at the target posture, so one controller gives both the open-loop and the
  closed-loop condition.

Controllers receive ``sensed=None`` when the loop's feedback is off.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from typing import Protocol

import mujoco
import numpy as np

from simulation.kinematics import qpos_from_angles
from simulation.static_opt import solve_activations


class Controller(Protocol):
    def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None: ...

    def command(self, model: mujoco.MjModel, data: mujoco.MjData,
                sensed: Mapping[str, np.ndarray] | None, step: int) -> np.ndarray: ...


class OpenLoop:
    uses_feedback = False

    def __init__(self, schedule: Callable[[float], np.ndarray]) -> None:
        self.schedule = schedule

    def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        pass

    def command(self, model: mujoco.MjModel, data: mujoco.MjData,
                sensed: Mapping[str, np.ndarray] | None, step: int) -> np.ndarray:
        return np.asarray(self.schedule(float(data.time)), dtype=float)


class SynergyController:
    """drive = W @ c(t); W has shape (nu, k) with entries in [0, 1]."""

    uses_feedback = False

    def __init__(self, weights: np.ndarray, coefficients: Callable[[float], np.ndarray]) -> None:
        w = np.asarray(weights, dtype=float)
        if w.ndim != 2 or np.any(w < 0) or np.any(w > 1):
            raise ValueError("synergy weights must be a 2-D matrix with entries in [0, 1]")
        self.weights, self.coefficients = w, coefficients

    @classmethod
    def from_groups(cls, model: mujoco.MjModel, groups: Mapping[str, list[str]],
                    coefficients: Callable[[float], np.ndarray]) -> SynergyController:
        w = np.zeros((model.nu, len(groups)))
        for k, names in enumerate(groups.values()):
            for n in names:
                w[model.actuator(n).id, k] = 1.0
        return cls(w, coefficients)

    def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        pass

    def command(self, model: mujoco.MjModel, data: mujoco.MjData,
                sensed: Mapping[str, np.ndarray] | None, step: int) -> np.ndarray:
        return np.asarray(self.weights @ np.asarray(self.coefficients(float(data.time)), dtype=float))


class PIDStaticOpt:
    """PID on sensed joint angles -> desired joint torque -> static optimisation -> drive.

    tau = tau_ff + kp e + ki integral(e) - kd qdot_sensed, with e = q_target - q_sensed and tau_ff the
    gravity and passive torque at the target posture. Everything the controller computes uses
    ``internal_model`` (its model of the plant; default: the plant itself) and the sensed joint state only:
    tau_ff and the feedforward drive once at reset, and in the loop static optimisation with the internal
    model's moment arms and muscle gains at the *sensed* posture. It never reads the plant's state, so
    sensor delay, noise and plant mismatch all reach it.
    """

    uses_feedback = True

    def __init__(self, targets_rad: Mapping[str, float], kp: float, ki: float, kd: float,
                 hold_weight: float = 0.2, braced: tuple[str, ...] = (), lam: float = 1e-3,
                 control_period_s: float = 0.01, integral_limit_rad_s: float = 0.5,
                 base_angles_rad: Mapping[str, float] | None = None,
                 internal_model: mujoco.MjModel | None = None) -> None:
        self.targets, self.kp, self.ki, self.kd = dict(targets_rad), kp, ki, kd
        self.hold_weight, self.braced, self.lam = hold_weight, braced, lam
        self.period_s, self.integral_limit = control_period_s, integral_limit_rad_s
        self.base_angles = dict(base_angles_rad or {})
        self.internal_model = internal_model

    def reset(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        inner = model if self.internal_model is None else self.internal_model
        if (inner.nu, inner.nv) != (model.nu, model.nv):
            raise ValueError("internal model and plant differ in actuators or degrees of freedom")
        self.period = max(1, round(self.period_s / model.opt.timestep))
        q0 = qpos_from_angles(model, self.base_angles)
        self.q_target = qpos_from_angles(model, self.targets, base=q0)[model.jnt_qposadr]
        self.weights = np.full(model.nv, self.hold_weight)
        for jn in self.targets:
            self.weights[model.jnt_dofadr[model.joint(jn).id]] = 1.0
        for jn in self.braced:
            self.weights[model.jnt_dofadr[model.joint(jn).id]] = 0.0
        # feedforward: static optimisation at the target posture, zero velocity
        ref = mujoco.MjData(inner)
        ref.qpos[:] = qpos_from_angles(inner, self.targets, base=q0)
        mujoco.mj_forward(inner, ref)
        self.tau_ff = ref.qfrc_bias - ref.qfrc_passive
        self.u_ff = solve_activations(inner, ref, self.tau_ff, dof_weights=self.weights, lam=self.lam).activation
        self.integral = np.zeros(model.nv)
        self.u = self.u_ff.copy()
        self.residuals: list[float] = []
        self._inner, self._estimate = inner, ref

    def command(self, model: mujoco.MjModel, data: mujoco.MjData,
                sensed: Mapping[str, np.ndarray] | None, step: int) -> np.ndarray:
        if sensed is None:
            return self.u_ff.copy()
        if step % self.period == 0:
            inner, est = self._inner, self._estimate
            dt = self.period * model.opt.timestep
            q, qdot = sensed["joint_position"], sensed["joint_velocity"]
            err = self.q_target - q
            self.integral = np.clip(self.integral + err * dt, -self.integral_limit, self.integral_limit)
            tau = self.tau_ff + self.kp * err + self.ki * self.integral - self.kd * qdot
            est.qpos[inner.jnt_qposadr], est.qvel[inner.jnt_dofadr] = q, qdot
            mujoco.mj_forward(inner, est)
            res = solve_activations(inner, est, tau, dof_weights=self.weights, lam=self.lam)
            self.u = res.activation
            self.residuals.append(res.residual_norm)
        return self.u
