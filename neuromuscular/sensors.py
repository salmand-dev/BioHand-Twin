"""Sensory abstractions with delay, gain, noise and threshold.

These are **computational abstractions**, named after the receptors whose information they carry:

* ``muscle_length``   normalised muscle-tendon length l~ (spindle-like length signal)
* ``muscle_velocity`` normalised velocity v~ = v / (L0 v_max), positive when lengthening (spindle-like)
* ``muscle_force``    tension / F_max (Golgi-tendon-organ-like)
* ``joint_position``  hinge angles, rad;  ``joint_velocity`` rad/s
* ``contact``         total contact normal force on declared geoms, N

They are not models of afferent physiology: no fusimotor drive, no Ia/II/Ib transfer functions, no
adaptation. Signals are read from MuJoCo after ``mj_step1``, so positions and velocities belong to the
current state. ``muscle_force`` and ``contact`` are forces MuJoCo computed in the previous step, which
adds one timestep to their delay.

Processing per channel: dead zone (|x| <= threshold -> 0, otherwise shrunk towards 0 by threshold), gain,
additive Gaussian noise (seeded), then a delay of ``delay_steps`` timesteps.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Mapping
from dataclasses import dataclass, field

import mujoco
import numpy as np

from simulation.muscles import normalisation

CHANNELS = ("muscle_length", "muscle_velocity", "muscle_force", "joint_position", "joint_velocity", "contact")


@dataclass(frozen=True)
class ChannelSpec:
    gain: float = 1.0
    delay_steps: int = 0
    noise_std: float = 0.0          # in the channel's units, after the gain
    threshold: float = 0.0          # dead zone, in the channel's units, before the gain

    def __post_init__(self) -> None:
        if self.delay_steps < 0 or self.noise_std < 0 or self.threshold < 0:
            raise ValueError("delay_steps, noise_std and threshold must be >= 0")


class DelayLine:
    """Fixed delay of ``steps`` samples. Before enough samples exist, the first sample is repeated."""

    def __init__(self, steps: int) -> None:
        if steps < 0:
            raise ValueError("steps must be >= 0")
        self.steps = steps
        self._buf: deque[np.ndarray] = deque(maxlen=steps + 1)

    def push(self, x: np.ndarray) -> np.ndarray:
        x = np.array(x, dtype=float, copy=True)
        if not self._buf:
            self._buf.extend([x] * (self.steps + 1))
        else:
            self._buf.append(x)
        return self._buf[0].copy()


def dead_zone(x: np.ndarray, threshold: float) -> np.ndarray:
    return np.sign(x) * np.maximum(np.abs(x) - threshold, 0.0)


@dataclass
class SensorSuite:
    """All channels for one model. ``specs`` maps channel name -> ChannelSpec (missing channels are off)."""

    model: mujoco.MjModel
    specs: Mapping[str, ChannelSpec]
    seed: int = 0
    contact_geoms: set[int] | None = None
    reads: int = field(default=0, init=False)

    def __post_init__(self) -> None:
        unknown = set(self.specs) - set(CHANNELS)
        if unknown:
            raise ValueError(f"unknown sensor channels {sorted(unknown)}")
        self.reset()

    def reset(self) -> None:
        self._rng = np.random.default_rng(self.seed)
        self._lines = {k: DelayLine(s.delay_steps) for k, s in self.specs.items()}
        self._l0, self._lt = normalisation(self.model)
        self.reads = 0

    def true_values(self, data: mujoco.MjData, contact_N: float) -> dict[str, np.ndarray]:
        """The enabled channels only: this runs every step."""
        m, on = self.model, self.specs
        out = {}
        if "muscle_length" in on:
            out["muscle_length"] = (data.actuator_length - self._lt) / self._l0
        if "muscle_velocity" in on:
            out["muscle_velocity"] = data.actuator_velocity / (self._l0 * m.actuator_gainprm[:, 6])
        if "muscle_force" in on:
            out["muscle_force"] = -data.actuator_force / m.actuator_gainprm[:, 2]
        if "joint_position" in on:
            out["joint_position"] = data.qpos[m.jnt_qposadr].copy()
        if "joint_velocity" in on:
            out["joint_velocity"] = data.qvel[m.jnt_dofadr].copy()
        if "contact" in on:
            out["contact"] = np.array([contact_N])
        return out

    def read(self, data: mujoco.MjData, contact_N: float = 0.0) -> dict[str, np.ndarray]:
        """Push the current true values through every enabled channel; return the delayed outputs."""
        self.reads += 1
        true = self.true_values(data, contact_N)
        out = {}
        for name, spec in self.specs.items():
            x = true[name] if spec.threshold == 0 else dead_zone(true[name], spec.threshold)
            if spec.gain != 1.0:
                x = spec.gain * x
            if spec.noise_std > 0:
                x = x + self._rng.normal(0.0, spec.noise_std, x.shape)
            out[name] = self._lines[name].push(x)
        return out
