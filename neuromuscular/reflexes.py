"""Simplified reflex pathways. Each returns a change in neural drive per muscle.

All three are **computational abstractions** with illustrative gains:

* ``StretchReflex``: homonymous only. Lengthening velocity and length above a reference raise the drive of
  the same muscle. No reciprocal inhibition, no interneurons, no separate short- and long-latency parts.
* ``ForceFeedback``: autogenic, inhibitory. Tension above a fraction of F_max lowers the drive of the same
  muscle. It stands for the sign of Golgi-tendon-organ feedback only.
* ``ContactLimiter``: a safety heuristic, not a physiological reflex. Contact force above a limit scales
  every drive down.

Their delays come from the sensor channels they read (``neuromuscular.sensors``).
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

import numpy as np


@dataclass
class StretchReflex:
    velocity_gain: float                 # drive per unit normalised lengthening velocity
    length_gain: float = 0.0             # drive per unit normalised length above the reference
    reference_length: np.ndarray | None = field(default=None)  # set from the first reading if None
    requires = ("muscle_velocity", "muscle_length")

    def reset(self) -> None:
        self._ref = None if self.reference_length is None else np.asarray(self.reference_length, dtype=float)

    def __call__(self, sensed: Mapping[str, np.ndarray], drive: np.ndarray) -> np.ndarray:
        if getattr(self, "_ref", None) is None:
            self._ref = sensed["muscle_length"].copy()
        stretch = np.maximum(sensed["muscle_length"] - self._ref, 0.0)
        return self.velocity_gain * np.maximum(sensed["muscle_velocity"], 0.0) + self.length_gain * stretch


@dataclass
class ForceFeedback:
    gain: float                          # drive per unit normalised tension above the threshold
    threshold: float = 0.0               # fraction of F_max
    requires = ("muscle_force",)

    def reset(self) -> None:
        pass

    def __call__(self, sensed: Mapping[str, np.ndarray], drive: np.ndarray) -> np.ndarray:
        return -self.gain * np.maximum(sensed["muscle_force"] - self.threshold, 0.0)


@dataclass
class ContactLimiter:
    limit_N: float
    requires = ("contact",)

    def reset(self) -> None:
        pass

    def __call__(self, sensed: Mapping[str, np.ndarray], drive: np.ndarray) -> np.ndarray:
        f = float(sensed["contact"][0])
        if f <= self.limit_N:
            return np.zeros_like(drive)
        return drive * (self.limit_N / f - 1.0)
