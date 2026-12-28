# Proposals for the Next Release

Written at the end of M7 (2026-11-17), at the owner's request. **Nothing here is approved.** Each item states what
it needs, and the risk that it would claim more than the model supports.

| # | Proposal | What it adds | Needs | Effort | Scientific risk and safeguard |
|---|---|---|---|---|---|
| 1 | **Nerve-lesion lessons** | Choose "ulnar nerve palsy" (or median, radial). Every actuator that nerve supplies is switched off, and the learner sees which movements fail and which muscles take over | The catalog links (M1), the live link (M6), a lesson panel | Small | Shows only the motor effect of removing these actuators in this model. No sensory loss, no adaptation, no variations. Labelled so |
| 2 | **Real-motion tracking** | Drive the model to follow measured Ninapro DB9 joint angles with the M3 controller (on Colab). Report the muscle excitations the model needs, and where it cannot follow | M4 pipeline, a time-varying PID target, Colab | Medium | Shows what this model would need, not what people's muscles do. Glove error (M4) limits which joints are usable |
| 3 | **EMG comparison (M4 remainder) and AI baselines (M5)** | The first comparison of model motion with measured EMG (FDS and ED electrodes). Then EMG-to-angle models trained on real data | Ninapro's answer on the DB1/DB2 licence | Medium–large | Planned in `docs/AI_EXTENSION_INTERFACE.md`: held-out subjects, predictions labelled |
| 4 | **Uncertainty bands** | Run tasks many times with the uncertain parameters varied within their stated ranges. Show results as bands in the viewer | `docs/SCIENTIFIC_ASSUMPTIONS.md` gives the parameters; P8 sensitivity code | Medium | Makes uncertainty visible instead of hidden. Ranges must come from sources, not guesses |
| 5 | **Anatomical meshes, options B and C** | Real muscle, tendon and nerve shapes fitted to the skeleton | Licence check of BodyParts3D / Z-Anatomy, registration work | Large | Shapes are not computed by the model. Always labelled "illustrative", and switchable |
| 6 | **Guided learning mode** | Short lessons and questions built on the workspaces: what a muscle does, what delay does to control, why a reflex can overshoot | Lesson content written from cited sources | Medium | Content must be checked against the sources the project already cites |
| 7 | **Viewer in a web browser** | Recorded runs playable in a browser with no installation (Godot web export) | Godot web export; the bone geometry's non-commercial licence decides whether it may be hosted | Medium | Hosting rules of the MoBL-ARMS geometry must be respected |
| 8 | **Godot checks in CI** | The viewer and live checks run on every push, not only on this computer | Godot in CI, and a test geometry that may be distributed (the real one may not) | Small–medium | — |
| 9 | **User sessions** | Two or three people use the workspaces while their difficulties are recorded | People and time | Small | The viewer has never been used by a person: this is the largest unknown in M6 |
| 10 | **Archival DOI** | A Zenodo DOI for the release, so a paper can cite an exact version | GitHub–Zenodo link at release time | Small | — |

## Suggested order

1. **Item 9:** user sessions, because it is cheap and finds real problems.
2. **Item 1:** nerve-lesion lessons, because it has high educational value at low cost and uses data the project already has.
3. **Item 4:** uncertainty bands, because it strengthens every claim and prepares a paper.
4. **Items 2 and 3,** when the EMG licence is answered.
5. **Items 5 and 7,** after their licence checks.
