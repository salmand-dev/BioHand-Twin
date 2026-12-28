"""N2 step 2 (Colab): extract the right forearm and hand muscles and bones from BodyParts3D 4.0.

Runs where the archive is (notebooks/N2_anatomical_meshes_colab.ipynb); the archive is never stored in the
repository. Output: one small .npz with the simplified meshes and a manifest of their sources.

    python scripts/n2_extract_meshes.py --zip isa_BP3D_4.0_obj_99.zip --elements isa_element_parts.txt --out n2_meshes.npz

Licence (owner decision 2026-11-17: the more permissive statement on the current page):
"BodyParts3D, (c) The Database Center for Life Science licensed under CC Attribution 4.0 International".
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from simulation.mesh_fit import decimate, read_obj

AUDIT = ROOT / "data" / "sources" / "anatomical_meshes_audit.yaml"
ATTRIBUTION = "BodyParts3D, (c) The Database Center for Life Science licensed under CC Attribution 4.0 International"
#: Right-side bones used for registration: BodyParts3D concept id -> model body (data/sources/anatomical_meshes_audit.yaml).
BONES = {
    "FMA23464": "radius_r", "FMA23467": "ulna_r",
    "FMA24435": "scaphoid_r", "FMA24437": "lunate_r", "FMA24439": "triquetrum_r", "FMA24441": "pisiform_r",
    "FMA24443": "trapezium_r", "FMA23725": "trapezoid_r", "FMA24446": "capitate_r", "FMA24448": "hamate_r",
    "FMA24466": "secondmc_r", "FMA24468": "thirdmc_r", "FMA24470": "fourthmc_r", "FMA24472": "fifthmc_r",
}


def element_files(elements_txt: str) -> dict[str, list[str]]:
    out: dict[str, list[str]] = defaultdict(list)
    for line in elements_txt.splitlines()[1:]:
        parts = line.split("\t")
        if len(parts) >= 3:
            out[parts[0].strip()].append(parts[2].strip())
    return out


def extract(zip_path: Path, elements_path: Path, cell_mm: float) -> tuple[dict[str, np.ndarray], dict]:
    audit = yaml.safe_load(AUDIT.read_text(encoding="utf-8"))
    wanted: dict[str, list[str]] = {f"muscle:{k}": v for k, v in audit["bodyparts3d_right_side"].items() if v}
    wanted.update({f"bone:{body}": [fma] for fma, body in BONES.items()})
    elems = element_files(elements_path.read_text(encoding="utf-8"))
    arrays: dict[str, np.ndarray] = {}
    manifest: dict = {"attribution": ATTRIBUTION, "licence": "CC BY 4.0", "source": "BodyParts3D 4.0 (2013-06-19)",
                      "zip": zip_path.name, "zip_md5": hashlib.md5(zip_path.read_bytes()).hexdigest(),
                      "elements_md5": hashlib.md5(elements_path.read_bytes()).hexdigest(),
                      "decimation_cell_mm": cell_mm, "units": "as in the OBJ files (BodyParts3D: mm)",
                      "structures": {}, "missing": []}
    with zipfile.ZipFile(zip_path) as zf:
        by_stem = {Path(n).stem: n for n in zf.namelist() if n.lower().endswith(".obj")}
        for key, concepts in wanted.items():
            files = sorted({f for c in concepts for f in elems.get(c, [])})
            vs, fs, n0 = [], [], 0
            found = [f for f in files if f in by_stem]
            for f in found:
                v, fc = read_obj(zf.read(by_stem[f]).decode("utf-8", "replace"))
                vs.append(v)
                fs.append(fc + n0)
                n0 += len(v)
            if not vs:
                manifest["missing"].append({"structure": key, "concepts": concepts, "element_files": files})
                continue
            v_all, f_all = np.vstack(vs), np.vstack(fs)
            dv, df = decimate(v_all, f_all, cell_mm)
            arrays[f"{key}|v"], arrays[f"{key}|f"] = dv.astype(np.float32), df.astype(np.int32)
            manifest["structures"][key] = {"concepts": concepts, "element_files": found,
                                           "vertices_raw": len(v_all), "vertices": len(dv),
                                           "faces": len(df)}
    return arrays, manifest


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--zip", type=Path, required=True)
    ap.add_argument("--elements", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=Path("n2_meshes.npz"))
    ap.add_argument("--cell-mm", type=float, default=2.0)
    args = ap.parse_args()
    arrays, manifest = extract(args.zip, args.elements, args.cell_mm)
    np.savez_compressed(args.out, **arrays, manifest=np.array(json.dumps(manifest)))
    print(json.dumps({k: v for k, v in manifest.items() if k != "structures"}, indent=1))
    print("structures:", len(manifest["structures"]), "| total vertices:",
          sum(s["vertices"] for s in manifest["structures"].values()))


if __name__ == "__main__":
    main()
