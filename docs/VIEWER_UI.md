# Viewer UI

The Godot viewer plays recorded MuJoCo runs. It runs no physics. Design tokens are in `godot_app/scripts/ui_theme.gd`.

## Layout
- **Top bar:** task selector with a one-line caveat for that task, and Help.
- **Left:** layers, and a filterable bone list grouped by digit and region.
- **Centre:** 3D view with view presets, contact force, activation legend and a warning banner.
- **Bottom:** playback controls and the joint plot. Click or drag the plot to seek. The shaded band is the uncertainty band (below).
- **Right:** details of the selected bone or muscle, and a filterable muscle list grouped by region.
- **Status bar:** disclaimer, model fingerprint and telemetry schema.

Panels sit in containers, so they cannot overlap, and the 3D view is centred in the free area.

## Controls
| Input | Action |
|---|---|
| Left- or right-drag | Rotate |
| Middle-drag | Pan |
| Wheel | Zoom |
| Click | Select a bone (empty space clears the selection) |
| 1, 2, 3 | Dorsal, palmar, radial view |
| 4 | Frame the forearm too, or only the hand |
| F | Frame the recorded motion |
| Space | Play or pause |
| Left, Right | One frame back or forward |
| Home, End | First or last frame |
| Esc | Clear the selection, or close Help |
| F1 | Help |
| Ctrl and +, -, 0 | Text size |

## Design decisions
- **Colours:** a neutral dark theme, so the hand and data carry the colour. The generated design-system palette (neon green and red on black) was rejected, because it does not suit a scientific tool and red-green pairs fail with colour blindness.
- **Activation ramp:** blue to orange, readable with red-green colour blindness. The value is also shown as a number.
- **Meaning is never colour alone:** limits are dashed, warnings have an icon and text, unverified names have a question mark and a label, and selected rows are labelled in the details panel.
- **Scientific honesty in the UI:** each task shows its caveat. The validity warning appears on the frames it applies to. Simplified actuators are labelled, and lumped bones say they cannot move alone.
- **Font:** Godot's default font. Fira Sans, as the design system suggested, would need a bundled font file; this was left out of the first release.

## Uncertainty band
The shaded band in the joint plot holds 90 % of 400 repeated runs in which published spreads between people were applied (`reports/N3/N3_REPORT.md`).
- **What the line above the plot says:** how many spreads were varied, and that everything else is fixed. Under 0.5° it says that the varied spreads hardly move this joint.
- **When there is none:** in live mode, for a run recorded with another model version or with other task settings, and for a joint whose percentiles did not converge. The line says which.
- **Read the edges as rough:** for fingers that no muscle moves, they depend on the assumed shape of the spread between people (N3 report, section 5).
- **Uncertainty** switches it off.

## Checks
Automated in `tests/test_p7_viewer.py` through `godot_app/tools/check_viewer.gd`: no panel overlap at 4 window sizes, a usable 3D area, text contrast of at least 4.5:1, keyboard controls, filters, and linked selection.

Used with real mouse and keyboard input through desktop automation on Windows.

## Performance
About 45-48 FPS at 1600x900 with all layers on an AMD HD 8690M (60 FPS before the redesign). The first redesigned version dropped to 15 FPS because the muscle panel re-laid out on every frame; a lightweight bar and a separate plot cursor layer fixed most of that.

**Muscle tubes (2026-11-08, same computer, measured back to back with `tools/perf.gd`):**
- **Display:** 40 FPS with lines and 40 FPS with tubes.
- **Frame build:** 1.2 ms with lines, 3.7 ms with tubes.
- **The first tube version took 14 ms per frame and gave 35 FPS.** It built the mesh vertex by vertex. Packed arrays with shared rings fixed it.

## Muscle tubes (M6, option A)

- **What a tube is:** each muscle is drawn as a tube around the path MuJoCo computes. The tube moves exactly as the physics does.
- **What the thickness means:** relative peak force only. Radius = 0.3 mm + 0.12 mm × √(peak force). It is **not** the muscle's anatomical size or shape: the model has rigid tendons and no muscle/tendon split, so a tube has one radius along its whole length.
- **What the tubes do not show:** muscle bellies or tendon shapes. For those, see the deferred option B (licensed anatomical meshes, labelled illustrative).
- **Settings:** the *as tubes* layer is on by default, and shows when the anatomical shapes are off or not built. Turning it off shows the original lines.

## Anatomical muscles and nerves (N2, options B and C)

Both layers are **illustrative**. The model computes no muscle shape and has no nerves.

| Layer | What it shows | Built by |
|---|---|---|
| *as anatomical shapes (illustrative)* | Bellies from BodyParts3D (DBCLS, CC BY 4.0), one other body, fitted to this skeleton. Tendons are tubes on the paths MuJoCo computes | `scripts/n2_fit_meshes.py` |
| *Nerves (illustrative)* | Median, ulnar and radial nerves with their branches from Z-Anatomy (CC BY-SA 4.0), fitted to this skeleton and carried by its bones | `scripts/n2_fit_nerves.py` |

- **Availability:** each layer is on by default where its file exists in `godot_app/local_assets/` (gitignored). Without the file the layer is disabled, and the tubes show instead.
- **Colours:** *in natural colours* shows red bellies, ivory tendons and fibre streaks. These are **display conventions, not measurements**; the streaks run along the path and are not real fibre directions. Turn it off to see the computed activation on the bellies.
- **How a muscle moves:** the tendons keep their length and the belly takes up the change in path length, as the model assumes (a rigid tendon). The belly widens as it shortens, so that its volume stays nearly constant. The model does not compute that width.
- **Choosing a nerve** in the Anatomy tab highlights its muscles and its nerve shapes. **A lesion** turns the lesioned nerve or branch grey.
- **Where the vertices are placed:** in a vertex shader (`shape_skin.gd`, `nerve_skin.gd`). `tools/check_shape_gpu.gd` compares it with a GDScript reference, and `tests/test_n2_fit_pipeline.py` compares that reference with Python.
- **Lights:** they turn with the camera, so every view is lit alike.
- **Speed:** 41–55 FPS with muscles, 41–49 FPS with muscles and nerves, and 42–56 FPS with tubes (2026-12-25, AMD HD 8690M, 1600 × 900, `tools/perf_layers.gd`). The three styles are measured in turn in one process, because this laptop slows down as it heats up.
- **Numbers, method and limits:** `reports/N2/N2_STEP2_REPORT.md`.

## Live mode and workspaces (M6)

- **Live mode:** the top bar switches between *Recorded runs* and *Live (this computer)*. Live mode needs `scripts/biohand.py live` to be running.
- **Workspaces:** the left panel has four tabs: View, Anatomy, Muscles, Neural.
- **Highlights:** muscles highlighted from the Anatomy tab turn green.
- **Details:** protocol, data sources, tests and limits are in [LIVE_LINK.md](LIVE_LINK.md).
- **Screenshots:** `reports/M6/live_anatomy.png`, `live_muscles.png` and `live_neural.png`.

## Not tested or not included
- No person has used it, and there is no usability study.
- Not tested with a screen reader, on a touch screen, on high-DPI displays, or outside one Windows machine.
- Right- and middle-drag were not exercised with real input.
- English only.
- Bone picking uses bounding boxes, so a click near a bone may select it or a neighbour. The list is exact.
- Windows smaller than 1024x640 are not supported.
- The live workspaces have not been used by a person yet; only automated checks and screenshots.
