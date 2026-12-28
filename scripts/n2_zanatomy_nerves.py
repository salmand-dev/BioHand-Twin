"""N2 step 2 (Colab, inside Blender): list and export upper-limb nerve and bone candidates from Z-Anatomy.

Run: blender -b <Z-Anatomy .blend> --python scripts/n2_zanatomy_nerves.py -- <out.npz>

Z-Anatomy's object names are not known in advance, so this script exports every mesh or curve object (curves are
exported with their bevel, as Blender evaluates them) whose name marks a nerve ("nerv", "plexus") and matches an
upper-limb term, in English or Latin, and every object whose name matches a forearm/hand bone term, keeping the
exact names. It also lists every object whose name contains "nerv" or "plexus", whatever its type. The local
fitting step chooses among them after the names have been read. World coordinates, after modifiers, in the
file's units.
Licence: "Z-Anatomy - The libre 3D atlas of anatomy - CC-BY-SA 4.0" (models derived from BodyParts3D).
"""

from __future__ import annotations

import json
import sys

import bpy  # type: ignore[import-not-found]
import numpy as np

NERVE_TERMS = ("median", "ulnar", "radial", "interosse", "digital", "musculocutan", "brachial", "palmar",
               "antebrach", "recurrent", "thenar")
BONE_TERMS = ("radius", "ulna", "scaphoid", "lunate", "triquetr", "pisiform", "trapezium", "trapezoid", "capitate",
              "hamate", "metacarpal", "os ")
NOT_BONE = ("nerv", "arter", "vena", "vein", "muscle", "musculus", "ligament", "tendon", "ramus", "plexus")


def mesh_arrays(obj: object) -> tuple[np.ndarray, np.ndarray]:
    deps = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(deps)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    v = np.array([(ev.matrix_world @ p.co)[:] for p in me.vertices], dtype=np.float32)
    f = np.array([t.vertices[:] for t in me.loop_triangles], dtype=np.int32)
    ev.to_mesh_clear()
    return v, f


def main() -> None:
    out = sys.argv[sys.argv.index("--") + 1]
    arrays: dict[str, np.ndarray] = {}
    names: dict = {"nerve_like": [], "exported": [], "failed": [], "types": {}, "blender": bpy.app.version_string}
    for obj in bpy.data.objects:
        names["types"][obj.type] = names["types"].get(obj.type, 0) + 1
        low = obj.name.lower()
        nerve_like = "nerv" in low or "plexus" in low
        if nerve_like:
            names["nerve_like"].append([obj.name, obj.type])
        if obj.type not in ("MESH", "CURVE"):
            continue
        if nerve_like and any(t in low for t in NERVE_TERMS):
            kind = "nerve"
        elif any(t in low for t in BONE_TERMS) and not any(t in low for t in NOT_BONE):
            kind = "bone"
        else:
            continue
        try:
            v, f = mesh_arrays(obj)
        except (RuntimeError, ReferenceError) as e:          # e.g. an object outside the evaluated scene
            names["failed"].append([obj.name, repr(e)])
            continue
        if len(v) == 0:
            names["failed"].append([obj.name, "no geometry"])
            continue
        key = f"{kind}:{obj.name}"
        arrays[f"{key}|v"], arrays[f"{key}|f"] = v, f
        names["exported"].append({"key": key, "type": obj.type, "vertices": len(v), "faces": len(f)})
    np.savez_compressed(out, **arrays, manifest=np.array(json.dumps(names)))
    print("nerve-like objects:", len(names["nerve_like"]), "| exported:", len(names["exported"]))


main()
