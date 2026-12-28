"""Motor-unit pool: recruitment and rate coding (Potvin & Fuglevand 2017, equations 1-7).

The pool is used only as a **static map between neural drive and MuJoCo excitation**:

    E = drive * E_max,        u = F_pool(E) / F_pool(E_max)

where F_pool is the summed steady-state isometric force of the 120 units. The result is passed to
``data.ctrl``; MuJoCo's own activation dynamics and muscle force then apply unchanged. The twitch time
course, fatigue and firing-rate adaptation of the article are not used (no second activation dynamics).

Parameters are read from ``data/sources/potvin_fuglevand2017_motor_units.yaml``. They are generic
("one size fits all" in the article), not measured for any hand muscle, and the same pool is applied to
every actuator.
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
import yaml

SOURCE = Path(__file__).resolve().parents[1] / "data" / "sources" / "potvin_fuglevand2017_motor_units.yaml"


@dataclass(frozen=True)
class PoolParameters:
    n_units: int
    RP: float                 # range of twitch forces (eq 1)
    RR: float                 # range of recruitment threshold excitation (eq 2)
    minR_imp_s: float         # firing rate at recruitment
    gain_imp_s: float         # firing-rate gain per excitation unit (eq 3)
    maxR_first_imp_s: float
    maxR_last_imp_s: float
    CT_first_s: float         # contraction time of the weakest unit
    CT_last_s: float          # contraction time of the strongest unit

    @classmethod
    def from_source(cls, path: Path = SOURCE) -> PoolParameters:
        p = yaml.safe_load(path.read_text(encoding="utf-8"))["pool"]
        return cls(int(p["n_units"]), float(p["RP"]), float(p["RR"]), float(p["minR_imp_s"]),
                   float(p["gain_imp_s_per_unit"]), float(p["maxR_first_imp_s"]), float(p["maxR_last_imp_s"]),
                   float(p["CT_first_s"]), float(p["CT_last_s"]))


def normalised_force(nr: np.ndarray) -> np.ndarray:
    """Force-frequency relation (eqs 5-6): normalised force from normalised firing rate R x CT."""
    nr = np.asarray(nr, dtype=float)
    return np.where(nr <= 0.4, 0.3 * nr, 1.0 - np.exp(-2.0 * (nr * nr * nr)))      # faster than nr**3, equal to rounding


class MotorUnitPool:
    """Rested, isometric motor-unit pool; every method takes excitation E in the article's units."""

    def __init__(self, params: PoolParameters | None = None, table_step: float = 0.01) -> None:
        self.params = p = params or PoolParameters.from_source()
        i = np.arange(1, p.n_units + 1)
        frac = (i - 1) / (p.n_units - 1)
        self.P = np.exp(np.log(p.RP) * frac)                                   # eq 1
        self.RTE = np.exp(np.log(p.RR) * frac)                                 # eq 2
        # maxR falls linearly with relative threshold; CT follows the 1993 power law. Both readings are
        # identified by reproducing the article's maximum force (source file, "reading_of_unstated_details").
        self.maxR = p.maxR_first_imp_s - (p.maxR_first_imp_s - p.maxR_last_imp_s) * (self.RTE - 1) / (p.RR - 1)
        c = np.log(p.RP) / np.log(p.CT_first_s / p.CT_last_s)
        self.CT = p.CT_first_s * (1.0 / self.P) ** (1.0 / c)
        self.E_max = float(self.RTE[-1] + (self.maxR[-1] - p.minR_imp_s) / p.gain_imp_s)
        self.F_max = float(self.total_force(self.E_max))
        # the article's own search grid (excitation steps of 0.01), used to invert the map
        self._E_grid = np.linspace(0.0, self.E_max, round(self.E_max / table_step) + 1)
        self._u_grid = self.total_force(self._E_grid) / self.F_max

    def firing_rates(self, E: float | np.ndarray) -> np.ndarray:
        """Firing rate of every unit (imp/s), 0 for units not recruited (eq 3, saturating at maxR)."""
        e = np.asarray(E, dtype=float)[..., None]
        rate = np.minimum(self.params.gain_imp_s * (e - self.RTE) + self.params.minR_imp_s, self.maxR)
        return np.where(e >= self.RTE, rate, 0.0)

    def unit_forces(self, E: float | np.ndarray) -> np.ndarray:
        """Force of every unit in the article's force units (eqs 4-7)."""
        rate = self.firing_rates(E)
        return np.where(rate > 0, normalised_force(rate * self.CT) * self.P, 0.0)

    def total_force(self, E: float | np.ndarray) -> np.ndarray:
        return np.asarray(self.unit_forces(E).sum(axis=-1))

    def n_recruited(self, E: float | np.ndarray) -> np.ndarray:
        return np.asarray((np.asarray(E, dtype=float)[..., None] >= self.RTE).sum(axis=-1))

    def excitation_from_drive(self, drive: np.ndarray) -> np.ndarray:
        """Neural drive in [0, 1] (fraction of E_max) -> MuJoCo excitation in [0, 1]."""
        e = np.clip(np.asarray(drive, dtype=float), 0.0, 1.0) * self.E_max
        u, on = np.zeros(e.shape), e >= self.RTE[0]      # below the first threshold no unit is active; most muscles are there
        u[on] = self.total_force(e[on]) / self.F_max
        return u

    def drive_for_excitation(self, u: np.ndarray) -> np.ndarray:
        """Smallest grid drive whose excitation reaches ``u``, as in the article's 0.01 search."""
        u = np.clip(np.asarray(u, dtype=float), 0.0, 1.0)
        idx = np.minimum(np.searchsorted(self._u_grid, u - 1e-12, side="left"), len(self._E_grid) - 1)
        return np.asarray(self._E_grid[idx] / self.E_max)
