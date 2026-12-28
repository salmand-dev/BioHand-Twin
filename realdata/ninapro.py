"""Ninapro DB9 calibrated kinematics: loading, joint mapping, segmentation, subject splits (M4).

The data are never stored in this repository. They are read where they are downloaded (Colab, see
notebooks/), and only aggregate results are written back. Licence and provenance:
data/sources/ninapro_licence_audit.yaml. Mapping: data/mappings/ninapro_db9_to_biohand.yaml.
"""

from __future__ import annotations

import io
import itertools
import re
import zipfile
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
MAPPING = ROOT / "data" / "mappings" / "ninapro_db9_to_biohand.yaml"
SPLIT = ROOT / "data" / "splits" / "ninapro_db9_subjects.yaml"

#: DB9 subject numbers by source database (DB9 download page, checked 2026-11-07).
SOURCE_DB = {**{s: "DB1" for s in range(1, 28)}, **{s: "DB2" for s in range(28, 68)},
             **{s: "DB5" for s in range(68, 78)}}


class DataFormatError(ValueError):
    """The file does not have the variables described by the data descriptor."""


@dataclass
class Recording:
    """One subject x exercise file. ``angles_deg`` keeps the file's column order and units."""

    subject: int
    exercise: int
    angles_deg: np.ndarray        # (N, 22)
    names: list[str]              # 22 angle names, in column order
    restimulus: np.ndarray        # (N,) refined movement label, 0 = rest
    rerepetition: np.ndarray      # (N,)
    source: str                   # file path or zip member
    names_in_file: list[str] | None = None   # spelling in the file, when it differs from the mapping's

    def column(self, name: str) -> np.ndarray:
        return self.angles_deg[:, self.names.index(name)]


def load_mapping(path: Path = MAPPING) -> dict[str, Any]:
    return yaml.safe_load(path.read_text(encoding="utf-8"))


def _strings(value: Any) -> list[str] | None:
    """A MATLAB cell or char array of strings as a Python list, else None."""
    try:
        arr = np.asarray(value, dtype=object).ravel()
        out = []
        for v in arr:
            while isinstance(v, np.ndarray) and v.size == 1 and v.dtype == object:
                v = v.item()
            if isinstance(v, np.ndarray):
                v = "".join(map(str, v.ravel())) if v.dtype.kind in "US" else None
            if not isinstance(v, str):
                return None
            out.append(v.strip())
        return out
    except (TypeError, ValueError):
        return None


def normalise_name(name: str) -> str:
    """Comparison key for angle names: upper case, letters and digits only (MCP2-3_A ~ mcp2_3_a)."""
    return re.sub(r"[^A-Z0-9]", "", name.upper())


def strip_column_number(name: str, index: int) -> str:
    """Remove a "<n>:" prefix (as in "21:WRIST_F"); n must equal the 1-based column number."""
    m = re.fullmatch(r"\s*(\d+)\s*:\s*(.*)", name)
    if m is None:
        return name.strip()
    if int(m.group(1)) != index + 1:
        raise DataFormatError(f"angle name {name!r} is in column {index + 1}")
    return m.group(2).strip()


def name_lookup(mapping: Mapping[str, Any]) -> dict[str, str]:
    """Normalised article name and file name -> article name. Raises if two names collide."""
    out: dict[str, str] = {}
    for name, m in mapping["angles"].items():
        for alias in {name, m.get("file_name", name)}:
            key = normalise_name(alias)
            if out.get(key, name) != name:
                raise ValueError(f"angle names {out[key]!r} and {name!r} collide as {key!r}")
            out[key] = name
    return out


def describe_mat(variables: Mapping[str, Any]) -> list[dict[str, Any]]:
    """Names, shapes and types of the variables; text content only for string-like variables (no samples)."""
    out = []
    for k, v in variables.items():
        if k.startswith("__"):
            continue
        a = np.asarray(v, dtype=object) if not isinstance(v, np.ndarray) else v
        row: dict[str, Any] = {"name": k, "shape": list(a.shape), "dtype": str(a.dtype)}
        strings = _strings(v) if a.dtype == object or a.dtype.kind in "US" else None
        if strings is not None:
            row["strings"] = strings[:40]
        out.append(row)
    return out


def parse_mat(variables: Mapping[str, Any], mapping: Mapping[str, Any], source: str) -> Recording:
    """Build a Recording from loaded MATLAB variables; the angle-name variable is found by content.

    Each file name (after its "<n>:" prefix) must match an article name or a ``file_name`` of the mapping,
    ignoring case and separators; columns take the article's spelling. All 22 must match, otherwise the
    error lists the variables and the best candidate.
    """
    keys = {k.lower(): k for k in variables if not k.startswith("__")}
    missing = [v for v in ("angles", "restimulus", "rerepetition", "subject", "exercise") if v not in keys]
    if missing:
        raise DataFormatError(f"{source}: missing {missing}; variables are {sorted(keys)}")
    angles = np.asarray(variables[keys["angles"]], dtype=float)
    if angles.ndim != 2 or angles.shape[1] != 22:
        raise DataFormatError(f"{source}: angles shape {angles.shape}, expected (N, 22)")
    canonical = name_lookup(mapping)
    best: tuple[int, str, list[str]] = (-1, "", [])
    for k, v in variables.items():
        cand = _strings(v) if not k.startswith("__") else None
        if cand is not None and len(cand) == angles.shape[1]:
            hits = sum(normalise_name(strip_column_number(c, i)) in canonical for i, c in enumerate(cand))
            if hits > best[0]:
                best = (hits, k, cand)
    if best[0] < angles.shape[1]:
        raise DataFormatError(
            f"{source}: no variable holds the {angles.shape[1]} angle names; best candidate "
            f"{best[1] or None!r} matches {max(best[0], 0)}: {best[2]}; variables: {describe_mat(variables)}")
    names = [canonical[normalise_name(strip_column_number(c, i))] for i, c in enumerate(best[2])]
    if len(set(names)) != len(names):
        raise DataFormatError(f"{source}: angle names map to duplicates: {best[2]}")
    return Recording(subject=int(np.ravel(variables[keys["subject"]])[0]),
                     exercise=int(np.ravel(variables[keys["exercise"]])[0]), angles_deg=angles, names=names,
                     restimulus=np.ravel(variables[keys["restimulus"]]).astype(int),
                     rerepetition=np.ravel(variables[keys["rerepetition"]]).astype(int), source=source,
                     names_in_file=list(best[2]))


def _load_hdf5_mat(source: Any) -> dict[str, Any]:
    """MATLAB v7.3 (HDF5) fallback via h5py. NOT tested locally (h5py is not a project dependency);
    used only when scipy refuses the file. Arrays are transposed to MATLAB's row order; cell arrays of
    strings are decoded from their uint16 character references."""
    import h5py  # type: ignore[import-not-found]

    out: dict[str, Any] = {}
    with h5py.File(source, "r") as f:
        for k, ds in f.items():
            if not isinstance(ds, h5py.Dataset):
                continue
            if ds.dtype == h5py.ref_dtype:
                out[k] = np.array(["".join(map(chr, np.ravel(f[r][()]))) for r in np.ravel(ds[()])], dtype=object)
            else:
                out[k] = np.asarray(ds[()]).T
    return out


def _loadmat(source: Any) -> dict[str, Any]:
    from scipy.io import loadmat
    try:
        return dict(loadmat(source))
    except NotImplementedError:          # scipy: "Please use HDF reader for matlab v7.3 files"
        if hasattr(source, "seek"):
            source.seek(0)
        return _load_hdf5_mat(source)


def iter_mat_files(path: Path) -> Iterator[tuple[str, dict[str, Any]]]:
    """(source, variables) for every .mat file under ``path``: a folder, a zip, or zips nested in zips."""

    def from_zip(zf: zipfile.ZipFile, label: str) -> Iterator[tuple[str, dict[str, Any]]]:
        for info in sorted(zf.infolist(), key=lambda i: i.filename):
            name = info.filename
            if name.lower().endswith(".mat"):
                yield f"{label}!{name}", _loadmat(io.BytesIO(zf.read(info)))
            elif name.lower().endswith(".zip"):
                with zipfile.ZipFile(io.BytesIO(zf.read(info))) as inner:
                    yield from from_zip(inner, f"{label}!{name}")

    paths = [path] if path.is_file() else sorted(p for p in path.rglob("*") if p.suffix.lower() in (".mat", ".zip"))
    for p in paths:
        if p.suffix.lower() == ".mat":
            yield str(p), _loadmat(p)
        else:
            with zipfile.ZipFile(p) as zf:
                yield from from_zip(zf, p.name)


def iter_recordings(path: Path, mapping: Mapping[str, Any] | None = None) -> Iterator[Recording]:
    """Every .mat recording under ``path`` as a Recording."""
    mapping = mapping or load_mapping()
    for source, variables in iter_mat_files(path):
        yield parse_mat(variables, mapping, source)


def check_units(rec: Recording) -> dict[str, Any]:
    """Range check for the assumed unit (degrees): finite values within +-360 and a median span above 5.

    Columns with no finite value are listed and left out of the span (an all-missing column made the
    first full run report every file as implausible: the median of a NaN is NaN and fails every comparison).
    """
    a = rec.angles_deg
    finite = np.isfinite(a)
    has_data = finite.any(axis=0)
    span = np.array([np.percentile(a[finite[:, c], c], 99.5) - np.percentile(a[finite[:, c], c], 0.5)
                     for c in np.flatnonzero(has_data)])
    max_abs = float(np.max(np.abs(a[finite]))) if finite.any() else float("nan")
    median_span = float(np.median(span)) if span.size else float("nan")
    return {"non_finite_fraction": float(1 - finite.mean()), "max_abs": max_abs,
            "all_missing_columns": [rec.names[c] for c in np.flatnonzero(~has_data)],
            "median_span_p0.5_p99.5": median_span,
            "plausible_degrees": bool(span.size and max_abs <= 360 and median_span > 5)}


def to_model(rec: Recording, mapping: Mapping[str, Any] | None = None) -> dict[str, np.ndarray]:
    """Directly mapped angles as model joint values in radians (only ``kind: direct``)."""
    mapping = mapping or load_mapping()
    out = {}
    for name, m in mapping["angles"].items():
        if m["kind"] == "direct" and name in rec.names:
            out[m["joint"]] = m["sign"] * np.radians(rec.column(name))
    return out


def segments(restimulus: np.ndarray, rerepetition: np.ndarray) -> list[tuple[int, int, int, int]]:
    """Contiguous (movement, repetition, start, stop) runs with movement != 0; stop is exclusive."""
    lab = np.stack([restimulus, rerepetition], axis=1)
    change = np.flatnonzero(np.any(np.diff(lab, axis=0) != 0, axis=1)) + 1
    bounds = np.concatenate([[0], change, [len(lab)]])
    return [(int(restimulus[a]), int(rerepetition[a]), int(a), int(b))
            for a, b in itertools.pairwise(bounds) if restimulus[a] != 0]


def subject_split(seed: int = 20261107, fractions: tuple[float, float, float] = (0.6, 0.2, 0.2)) -> dict[str, Any]:
    """Subject-level train/validation/test split, stratified by source database. No subject is in two sets."""
    rng = np.random.default_rng(seed)
    out: dict[str, list[int]] = {"train": [], "validation": [], "test": []}
    for db in ("DB1", "DB2", "DB5"):
        subj = np.array([s for s, d in SOURCE_DB.items() if d == db])
        rng.shuffle(subj)
        n_val, n_test = round(fractions[1] * len(subj)), round(fractions[2] * len(subj))
        out["test"] += sorted(subj[:n_test].tolist())
        out["validation"] += sorted(subj[n_test:n_test + n_val].tolist())
        out["train"] += sorted(subj[n_test + n_val:].tolist())
    return {"seed": seed, "fractions": list(fractions), "unit": "subject", "stratified_by": "source database",
            **{k: sorted(v) for k, v in out.items()}}


def rom_comparison(values_rad: Mapping[str, np.ndarray], ranges_rad: Mapping[str, tuple[float, float]],
                   tolerance_rad: float) -> dict[str, dict[str, float]]:
    """Per joint: measured percentiles and the fraction of samples outside the model range by > tolerance."""
    out = {}
    for joint, v in values_rad.items():
        v = v[np.isfinite(v)]
        lo, hi = ranges_rad[joint]
        if v.size == 0:
            continue
        p1, p50, p99 = np.percentile(v, [1, 50, 99])
        out[joint] = {"n": int(v.size), "p1_rad": float(p1), "p50_rad": float(p50), "p99_rad": float(p99),
                      "model_lo_rad": float(lo), "model_hi_rad": float(hi),
                      "fraction_below": float(np.mean(v < lo - tolerance_rad)),
                      "fraction_above": float(np.mean(v > hi + tolerance_rad))}
    return out
