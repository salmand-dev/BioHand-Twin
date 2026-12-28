"""Safeguards on the excitation sent to MuJoCo, and checks on the resulting state.

Limits act on excitation only (clip to [0, 1], rate limit, a tension cap that lowers excitation). The
checks only detect and record: joint-limit violations, non-finite state, and runaway velocity. A divergent
run is stopped, never repaired.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Safeguards:
    max_rate_per_s: float | None = None          # largest |du/dt| per muscle, 1/s
    max_tension_fraction: float | None = None    # tension / F_max above which excitation is scaled down
    joint_limit_tolerance_rad: float = np.radians(3.0)
    max_abs_qvel_rad_s: float = 100.0
    events: dict[str, int] = field(default_factory=dict)

    def reset(self) -> None:
        self.events = {}

    def _count(self, name: str, n: int = 1) -> None:
        if n:
            self.events[name] = self.events.get(name, 0) + int(n)

    def limit(self, u: np.ndarray, u_prev: np.ndarray, dt: float, tension_fraction: np.ndarray | None) -> np.ndarray:
        """Apply the excitation limits; count every intervention."""
        if not (u.min() >= 0.0 and u.max() <= 1.0):          # also true for a value that is not a number
            bad = ~np.isfinite(u)
            self._count("non_finite_command", int(bad.sum()))
            u = np.where(bad, 0.0, u)
            clipped = np.clip(u, 0.0, 1.0)
            self._count("clipped", int(np.sum(clipped != u)))
            u = clipped
        if self.max_rate_per_s is not None:
            step = self.max_rate_per_s * dt
            limited = np.clip(u, u_prev - step, u_prev + step)
            self._count("rate_limited", int(np.sum(limited != u)))
            u = limited
        if self.max_tension_fraction is not None and tension_fraction is not None:
            over = tension_fraction > self.max_tension_fraction
            self._count("tension_capped", int(over.sum()))
            u = np.where(over, u * self.max_tension_fraction / np.maximum(tension_fraction, 1e-12), u)
        return u

    def check(self, q: np.ndarray, qvel: np.ndarray, ranges: np.ndarray, limited: np.ndarray) -> bool:
        """Record limit violations; return False when the state has diverged."""
        fastest = float(np.abs(qvel).max())
        if not (math.isfinite(fastest) and math.isfinite(np.abs(q).max())):
            self._count("diverged_non_finite")
            return False
        if fastest > self.max_abs_qvel_rad_s:
            self._count("diverged_velocity")
            return False
        over = np.maximum(ranges[:, 0] - q, q - ranges[:, 1])
        self._count("joint_limit_exceeded", int(np.count_nonzero(limited & (over > self.joint_limit_tolerance_rad))))
        return True
