# AI: Extension Interface and System Design

**No AI model is included or used in this release.**
- AI work (milestone M5) is deferred to the next release by the owner, together with the EMG part of M4. It needs real EMG data with a confirmed licence.
- This page is design only. It serves as the AI system design document named in `docs/NEUROMUSCULAR_PLAN.md` (M7).

## 1. Interface that exists today

`simulation/extensions.py`:

```python
class ControlPolicy(Protocol):
    def act(self, frame: Mapping[str, Any]) -> Mapping[str, float]: ...
```

A policy reads a telemetry frame (`schemas/telemetry_frame.schema.json`) and proposes muscle excitations. `as_controller(policy)` connects it to `BioHandSession.record`.

The same rule binds the neural layer (`neuromuscular/`) and the live link (`livelink/`): they only set excitation.

## 2. Owner decisions that constrain AI

- **AI learns from real human data, never from this model's own simulations.** The model is not validated, so a network trained on it would learn its errors.
- **Heavy work runs on an external platform (Colab).** That covers data download, processing and training. Only small results return to the repository.
- **No AI task that could be mistaken for diagnosis.** Anomaly detection and classification of our own tasks were dropped.

## 3. Planned design (M5)

| Part | Design | Ready now |
|---|---|---|
| Data | Ninapro DB9 kinematics (CC BY 4.0). EMG from DB1 or DB2 once Ninapro confirms the licence. Data stay outside git | Licence audit, joint mapping, pipeline (`realdata/`), Colab notebook |
| Splits | By subject, stratified by source database, fixed seed. Never by frame | `data/splits/ninapro_db9_subjects.yaml` |
| Tasks | (1) EMG → joint angles. (2) EMG → excitation, compared with static optimisation. Task 2 is never presented as the answer: the inverse problem has many solutions | — |
| Models | Linear baseline first, then MLP, GRU, TCN. PyTorch for training on Colab, ONNX for inference | — |
| Evaluation | Held-out subjects only. Per-joint error, inference latency, model size, reproducibility metadata (data hash, code bundle hash, seed, versions) | The Colab pattern of M4: bundle hash, data md5, environment record |
| Use in the twin | Predictions enter the simulation only as excitation, through `ControlPolicy` or the live link, and are labelled as predictions everywhere they appear. The planned "AI laboratory" workspace shows measured, simulated and predicted values side by side | Live link and workspace framework (M6) |

## 4. Rules for any module

- **MuJoCo stays the only dynamics.** A module may propose controls, but never sets joint states or forces directly.
- **Every proposal is validated** with the same `[0, 1]` range and name checks as any other control.
- **Outputs are labelled** as model estimates or predictions, not measurements.
- **A module needs a provenance record:**
  - training data and its licence;
  - code;
  - author;
  - feature definitions with SI units;
  - normalisation constants;
  - split;
  - evaluation results.

The four ONNX files reviewed on 2026-10-31 meet none of these requirements (a separate audit, not published). None is used.
