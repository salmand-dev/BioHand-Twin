"""Contact between two fingertips with the measured stiffness of the fingertip pulp.

MuJoCo turns penetration r into force through an "impedance" d(r) and a reference stiffness K (1/s2):

    force = K d(r)^2 / (1 - d(r)) / A * r        A = inverse effective mass of the two bodies (1/kg)

so with fixed settings (default or "direct", negative solref) a lighter finger gets a softer contact. Here K is scaled
with A, and d(r) follows the measured curve, so that the force depends on the compression and not on the finger's mass.

Pulp law (Jindrich et al. 2003): force = c0 b/m (exp(m x) - 1) after relaxation, which takes a few milliseconds. Two
equal pulps in series share the compression: x = r / 2. Relaxation is represented by a damper, c = c1/v dT/dr.
"""

from __future__ import annotations

from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import mujoco
import numpy as np
import yaml
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
PULP_SOURCE = "data/sources/fingertip_pulp.yaml"
#: Impedance at first touch, and the force (N) up to which the measured curve is followed (the taps' range).
FIRST_IMPEDANCE, LARGEST_FORCE_N = 0.1, 4.0
#: Force (N) at which the damper is matched.
DAMPING_AT_N = 1.0


@dataclass(frozen=True)
class PulpContact:
    """Contact of two pulps in series, in SI units and free of mass."""

    stiffness_scale: float    # N/m; force = scale * d^2 / (1 - d) * r
    damping_scale: float      # N s/m; damping = scale * d / (1 - d)
    solimp: tuple[float, float, float, float, float]


def pulp_parameters() -> dict[str, float]:
    """Mean values of the condition named in the source file, in SI units."""
    src = yaml.safe_load((ROOT / PULP_SOURCE).read_text(encoding="utf-8"))
    row = src["conditions"][src["used"]]
    return {"m": row["m"][0] * 1e3, "b": row["b"][0] * 1e3, "v": float(row["v"][0]), "c0": row["c0"][0], "c1": row["c1"][0]}


def pulp_force(compression_m: np.ndarray | float) -> np.ndarray:
    """Held force (N) of ONE pulp at a compression, from the published equation."""
    p = pulp_parameters()
    return p["c0"] * p["b"] / p["m"] * np.expm1(p["m"] * np.asarray(compression_m, dtype=float))


def impedance(r: np.ndarray | float, solimp: tuple[float, float, float, float, float]) -> np.ndarray:
    """MuJoCo's d(r) for a midpoint at the end of the width (a pure power curve)."""
    d0, d1, width, _, power = solimp
    return d0 + (d1 - d0) * np.clip(np.asarray(r, dtype=float) / width, 0.0, 1.0) ** power


def contact_force(r: np.ndarray | float, c: PulpContact) -> np.ndarray:
    d = impedance(r, c.solimp)
    return c.stiffness_scale * d ** 2 / (1 - d) * np.asarray(r, dtype=float)


@lru_cache(maxsize=1)
def two_pulps() -> PulpContact:
    """Fit MuJoCo's impedance curve to two equal pulps in series."""
    p = pulp_parameters()
    width = 2 * float(np.log1p(LARGEST_FORCE_N * p["m"] / (p["c0"] * p["b"])) / p["m"])
    d0 = FIRST_IMPEDANCE
    scale = p["c0"] * p["b"] / 2 * (1 - d0) / d0 ** 2      # stiffness at first touch
    g = LARGEST_FORCE_N / width / scale                    # d1^2 / (1 - d1) at the largest force
    d1 = (-g + np.sqrt(g * g + 4 * g)) / 2
    r = np.linspace(0.05, 1.0, 60) * width
    target = pulp_force(r / 2)

    def miss(x: np.ndarray) -> np.ndarray:
        return contact_force(r, PulpContact(scale, 0.0, (d0, d1, width, 0.9999, float(x[0])))) / target - 1

    power = float(least_squares(miss, [1.5], bounds=(1.0, 6.0)).x[0])
    solimp = (d0, float(d1), width, 0.9999, power)
    r1 = 2 * float(np.log1p(DAMPING_AT_N * p["m"] / (p["c0"] * p["b"])) / p["m"])
    slope = p["b"] * np.exp(p["m"] * r1 / 2) / 2           # dT/dr of the pair at that force
    d = float(impedance(r1, solimp))
    return PulpContact(scale, float(p["c1"] / p["v"] * slope * (1 - d) / d), solimp)


def apply_pulp_contact(model: mujoco.MjModel) -> None:
    """Give every explicit contact pair of a compiled model the measured pulp behaviour."""
    c = two_pulps()
    d1 = c.solimp[1]
    for i in range(model.npair):
        bodies = [model.geom_bodyid[g] for g in (model.pair_geom1[i], model.pair_geom2[i])]
        a = float(sum(model.body_invweight0[b][0] for b in bodies))
        # MuJoCo divides the direct values by d1^2 and d1
        model.pair_solref[i] = [-c.stiffness_scale * a * d1 ** 2, -c.damping_scale * a * d1]
        model.pair_solimp[i] = c.solimp
