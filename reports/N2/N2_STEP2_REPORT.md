# N2, Step 2 — Anatomical Muscles and Nerves Fitted to the Model

- **Date:** 2026-12-25. Replaces the report of 2026-11-17, whose findings are summarised in section 7.
- **Plan:** `docs/NEXT_RELEASE_PLAN.md`, N2.
- **Owner decisions:** BodyParts3D under CC BY 4.0; nerves included, from Z-Anatomy (CC BY-SA 4.0); muscles and nerves should look real.
- **Status:** muscles and nerves are done and wait for the owner's review.
- **Nothing here enters the physics.** The model computes no muscle shape and has no nerves. Both layers are labelled illustrative.

Screenshots: [forearm](screenshots/forearm_palmar.png), [hand](screenshots/hand_palmar.png), [dorsal](screenshots/hand_dorsal.png), [grip](screenshots/grip_radial.png), [fist](screenshots/fist_palmar.png), [median nerve selected](screenshots/median_nerve_selected.png), [activation colours](screenshots/activation_colours.png). The look before this work is in `screenshots/first_version/`.

## 1. Inputs

Two Colab runs of `notebooks/N2_anatomical_meshes_colab.ipynb`. No source file was downloaded locally; only the returned zip files were processed.

| Run | Bundle sha256 | Results sha256 | Content |
|---|---|---|---|
| 1 | `23cf1076…` | `beba4e2b…` | 27 muscles, 14 bones. The nerve step had failed |
| 2 | `44f35b95…` | `613016fe…` | The same meshes, and 228 Z-Anatomy objects exported with Blender 4.2.0 (104 of them nerves) |

22 of the exported nerves are mapped to the catalog (`data/mappings/zanatomy_nerves_to_catalog.yaml`): the median, ulnar and radial nerves and their branches in the forearm and hand.

## 2. The pose of the source body

The source body is not posed like the model, so its pose is estimated before anything is attached.

| Joint | Muscles (BodyParts3D bones) | Nerves (Z-Anatomy bones) |
|---|---|---|
| Pronation-supination | −90°, at the joint limit | −85° |
| Wrist flexion | 3° | 1° |
| Wrist deviation | 4° | 8° |
| Rotation left between hand and forearm | 11.1° | 3.6° |

**Fingers and thumb.** The first version assumed they were straight, and that was its largest error. The angles are now those at which the model's own tendon paths run closest to the source tendons. The mean distance left is 3.6 to 4.8 mm per digit.

- **Independent check:** the nerves were not used in that estimate. Their median distance to the nearest digit fell from **11.9 mm** with straight fingers to **3.9 mm** with the estimate.
- **For the nerves only,** the angles were then refined on the nerves themselves, which gives 1.9 mm. That number is a fit, not a check.
- **Two angles lie outside the model's joint ranges:** MCP flexion of the little finger (−14°) and IP extension of the thumb (44°). They only place the source meshes and are never simulated.
- **Assumption without a cited source:** DIP angle = 2/3 of the PIP angle.

## 3. Placement on the skeleton

One similarity transform per segment, from paired bones:

| Segment | Bones | Trimmed RMS, muscles | Trimmed RMS, nerves |
|---|---|---|---|
| Forearm | 2 | **3.3 mm** | **3.4 mm** |
| Hand block | 12 | **1.6 mm** | **1.7 mm** |

The two segments need different scales (1.047 and 0.858 times the source), because the two bodies differ in proportions.

## 4. How the shapes are made

| Part | From the source | Display rule |
|---|---|---|
| **Belly** | The thick part of the mesh, resurfaced smoothly at the same volume | Moves with the path. Shortens by the whole change of path length and widens to keep its volume nearly constant |
| **Tendon** | The cross-section area of the mesh's thin part | A round tube on the path MuJoCo computes. Keeps its length (the model has rigid tendons). Radius kept within 0.5–3 mm |
| **Nerve** | The Z-Anatomy mesh, cut at the elbow | Carried by the nearest bones. Each digital branch follows only its own digit |
| **Colour** | — | Red belly, ivory tendon, yellow nerve, and fibre streaks along the path |

- **26 muscles** (62,422 vertices) and **21 nerve objects** (31,200 vertices) are shown.
- **Not in the picture:**
  - opponens digiti minimi and palmaris brevis, which the model does not contain;
  - the muscular branches of the radial nerve, which lie above the elbow. Only a short stub of the radial nerve's trunk is left for the same reason.
- **Flexor pollicis brevis is a mirror image.** The file listed for the right side lies on the left, 432 mm from the hand. Its mirror image lies 6 mm from the nearest hand bone and is used.
- **Hand muscle tendons:** eight of the nine hand muscles have a measured radius below the 0.5 mm limit, so theirs is the limit, not a measurement.
- **The constants were tuned by eye** after looking at the result. They are display settings.

## 5. Checks

| Check | Result |
|---|---|
| Placement rule, on synthetic shapes with known answers (`tests/test_n2_tissue_shape.py`) | Curve passes through the path points; tendons keep their length; belly volume within 4% when the path shortens by 30 mm |
| Whole pipeline, on synthetic bones and muscles (`tests/test_n2_fit_pipeline.py`) | Placement recovered; bellies back within 0.6 mm (median); mirrored muscle found; a muscle outside the limb left out |
| Recovery of known finger angles, synthetic | MCP within 8°, MCP + PIP within 6° |
| GDScript reference vs Python, muscles and nerves | **Equal within 2×10⁻⁶ m** |
| Shader vs GDScript reference (`tools/check_shape_gpu.gd`) | **At most 0.03% of the layer's pixels differ.** A two-frame error would change 22% to 78% |
| Rebuilding both files from the same input | Every number in both reports is identical |
| Full suite | 331 tests pass; ruff and mypy clean |
| Playback, `hand_closing`, 1600 × 900, AMD HD 8690M | Muscles 41–55 FPS, muscles and nerves 41–49 FPS, tubes 42–56 FPS, measured in turn in one process. The high value is the first repeat, on a cool laptop; it slows down as it heats up. **The new layers run about as fast as the tubes** |

**The earlier shader check was too weak.** It counted the interface among the compared pixels, so a two-frame error could have passed. It now compares only the layer's own pixels and measures what an error looks like.

### Distortion

Largest edge ratio of a triangle against neutral, for the worst object (p99, and the single worst triangle):

| Pose | Muscles | First version | Nerves |
|---|---|---|---|
| Pronation 89° | 2.9 (max 5.5) | 23 (max 50) | 1.6 (max 1.6) |
| Supination 89° | 2.0 (max 2.5) | 3.1 | 2.4 (max 2.5) |
| Wrist flexion 69° | 1.8 (max 2.6) | ≤ 2.8 (max 11.6) | 2.9 (max 3.8) |
| Wrist extension 69° | 1.5 (max 2.5) | ≤ 2.8 | 3.0 (max 3.1) |
| Ulnar deviation 24° | 2.0 (max 3.5) | ≤ 2.8 | 3.3 (max 4.3) |
| Fist (MCP and PIP 80°) | 2.3 (max 3.0) | 4.6 (max 25.6) | 1.9 (max 2.2) |

Pronator quadratus broke up in full pronation because its path has two points less than 1 mm apart there, whose direction means nothing. Such steps are now skipped.

## 6. Limitations

- **One other body,** fitted by two similarity transforms. It is not this model's anatomy, and not anyone's.
- **A tendon is only as anatomical as the model's path.** The thumb flexor, for example, crosses free space in straight lines, as the path does.
- **Some bellies lie far from their path,** because the source body has them there: flexor carpi ulnaris 27 mm, pronator teres 19 mm, extensor digitorum 18 mm (median).
- **The belly's width change is a display rule.** The model does not compute it, and contraction without a length change does not alter the shape.
- **Real tendons are often flat;** these are round. The extensor hood, retinacula, tendon sheaths, fascia, vessels and skin are not shown.
- **Nerves do not slide, tighten or avoid tissue.** They may pass through muscles.
- **Fibre streaks run along the path.** Real pennation is not known to the model.
- **The little finger is the weakest fit** of the fingers (4.8 mm).
- **No anatomist has reviewed the result.**
- **Licences:** the meshes stay out of git. The fitted nerve file is a derivative of Z-Anatomy, so any distributed copy must be CC BY-SA 4.0. The BodyParts3D page names CC BY 4.0 and also links CC BY-SA 2.1 Japan; confirm with DBCLS before distributing the muscle file.

## 7. What the first version (2026-11-17) found

Four faults were found and fixed then, and their fixes remain:
1. **Faces drawn inside out:** OBJ and Godot use opposite windings.
2. **Tendons that did not turn with the hand:** a second reference at the path's end now carries the twist.
3. **Slow playback:** vertices are placed in a shader, not in GDScript.
4. **The nerve step on Colab reported success without running:** paths are now absolute, and script errors fail the step.

## 8. Reproduction

```
.venv/Scripts/python.exe scripts/n2_fit_meshes.py --meshes <path>/n2_meshes.npz --nerves <path>/n2_nerves.npz
.venv/Scripts/python.exe scripts/n2_fit_nerves.py --nerves <path>/n2_nerves.npz
.venv/Scripts/python.exe scripts/n2_viewer_checks.py
```

Run them in this order: the nerve fit reads the finger pose from the muscle fit's report.
