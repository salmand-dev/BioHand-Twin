# M3 — Neural Control Layer: Report

> **Note, 2026-12-26:** This report describes reference model v1 (six patches, 2 ms steps) and is left as it was written. Reference model v2 is described in `reports/D4/D4_REPORT.md`. The evidence file now holds the numbers of model v2, which are in `docs/NEURAL_CONTROL.md`. The conclusions are the same.

- Date: 2026-11-07
- Plan: `docs/NEUROMUSCULAR_PLAN.md`, M3.
- Documentation: `docs/NEURAL_CONTROL.md`.
- Evidence:
  - `reports/M3/neural_experiments.json`, from `scripts/m3_neural_experiments.py`. Two runs gave byte-identical files.
  - `reports/M3/test_run_output.txt`: 230 passed; ruff and mypy clean.
- Code: new package `neuromuscular/`, with tests in `tests/test_m3_neural.py` (22 tests).
- **The reference model is unchanged.** M3 adds no patch, and the model fingerprint is the same before and after every experiment.

## 1. What was built

| Part | Content | Basis |
|---|---|---|
| Excitation interface | The loop writes `data.ctrl` in [0, 1] and nothing else | Rule from M2 (`docs/MUSCLE_MODEL_EQUATIONS.md`, section 10) |
| Motor-unit pool | Recruitment, rate coding and force-frequency relation, used as a static drive → excitation map | Potvin & Fuglevand 2017, equations 1–7 (CC BY 4.0) |
| Sensors | Muscle length, velocity and tension; joint angle and velocity; contact force. Each has its own delay, gain, noise (seeded) and dead zone | Computational abstraction |
| Reflexes | Stretch (homonymous), force feedback (autogenic inhibition), contact limiter (safety heuristic) | Computational abstraction, illustrative gains |
| Controllers | Open loop, synergy (W·c), PID with static optimisation | Computational abstraction |
| Safeguards | Clip, rate limit, tension cap; detection of joint-limit violation, non-finite state and runaway velocity | — |

**Design decisions:**
- **The pool feeds MuJoCo's excitation.** It does not replace activation dynamics, so activation dynamics are never computed twice. The article's twitch time course, fatigue and adaptation are not used.
- **The loop uses `mj_step1` and `mj_step2`.** Sensors therefore read the current state. With the Euler integrator this is identical to `mj_step`, which a test checks bit for bit.
- **The controller sees only sensed signals and its own internal model.** In a first version, static optimisation read the plant's true muscle gains. That made the closed loop look perfect on a weakened plant for the wrong reason. It was changed before any results were recorded.

## 2. Motor-unit pool: source and checks

- **Source:** the article's JATS XML, in which the equations are text (md5 `974d50ea…`).
- **Not available:**
  - the 1993 paper behind the model (bot check, not bypassed);
  - the authors' MATLAB code (the short link no longer resolves).

| Check (from the article) | Article | Implementation |
|---|---|---|
| Maximum force | 2,216 units | 2215.98 |
| RTE(60) | 6.96 | 6.956 |
| R(60) at E = 20 | 21.04 imp/s | 21.044 |
| Last recruitment | 74.6 % of E_max | 74.63 % |
| Force at E = 1 | "1 force unit" | **0.526: discrepancy kept, nothing adjusted** |

**Two details are not stated in the article:** the contraction-time formula and how maxR decreases. Nine combinations of readings were tested against the maximum force:
- Only the implemented one reproduces 2,216.
- Two others come within 15 units (2,213 and 2,203).

A test repeats this comparison. **This is identification by reproduction, not by reading the 1993 paper,** and should be confirmed when that paper or the code can be obtained.

## 3. Experiments

All conditions were fixed in the script before the first run, except the reflex gain × delay table (section 3.4).

**Task:** track wrist flexion to 0.35 rad (20°). The other joints are braced.

### 3.1 PID gains

- **Rule:** lowest RMS error with overshoot below 10 %, on the nominal plant without delay. Grid of 18 combinations.
- **Selected:** kp 20 N·m/rad, kd 1.0 N·m·s/rad, ki 0.
- **The rule picks no integral term,** because the feedforward is exact on the nominal plant. A ki = 10 row is reported separately.

### 3.2 Open loop against closed loop

RMS error and final error, in degrees:

| Plant (controller keeps the nominal model) | Open loop | Closed loop | Closed loop, ki = 10 |
|---|---|---|---|
| Nominal | 1.56 / 0.11 | 0.00 / 0.00 | 0.24 / 0.18 |
| Wrist stiffness × 1.5 | 6.87 / 6.65 | 0.37 / 0.37 | 0.01 / 0.01 |
| Muscle force × 0.8 | 3.18 / 2.24 | 0.10 / 0.10 | 0.18 / 0.14 |

**Feedback reduces the error on every plant. Integral action removes the steady error under the stiffness change.**

### 3.3 Delay sensitivity

| Delay | 0 | 10 ms | 20 ms | 30 ms | 50 ms | 80 ms | 120 ms |
|---|---|---|---|---|---|---|---|
| RMS error (°) | 0.00 | 0.34 | 1.32 | 2.84 | 7.65 | 17.56 | 31.99 |
| Overshoot | 5 % | 6 % | 12 % | 25 % | 56 % | 131 % | 250 % |

- **Every run is finite and completes,** on both the nominal and the stiffer plant.
- From about 50 ms the oscillation is sustained. At 120 ms the wrist reaches its flexion limit.
- These gains were tuned without delay. **The delay values are sweep points, not physiological latencies.**

### 3.4 Reflexes

**Setup:** a 3 rad/s perturbation of wrist flexion velocity, with flexors and extensors held at a drive of 0.1.

**Without a reflex,** the peak response is 1.12°.

| Stretch gain × | 0 ms | 10 ms | 30 ms | 50 ms |
|---|---|---|---|---|
| 0.1 | 0.90 | 0.84 | 0.84 | 0.93 |
| 0.25 | 0.72 | 0.87 | 1.86 | 2.94 |
| 0.5 | 0.57 | 1.47 | 3.50 | 5.60 |
| 1.0 | 0.81 | 1.95 | 5.92 | 9.82 |

- **Without delay, the reflex always reduces the response.**
- **With delay and higher gain, it enlarges the response.** The perturbation decays within about 30 ms, so the delayed reflex arrives late and drives the wrist itself.
- The first run used gain × 1 only. **The gain × delay table was added after that run showed amplification,** and is labelled so in the evidence file.

### 3.5 Pool in the loop and safeguards

- **Open loop through the pool:** the static-optimisation drives (about 0.01) are below the first recruitment threshold (0.015). Excitation stays 0 and the error is 10.6°.
- **Closed loop through the pool:** the error falls to 2.1°.
- **Conclusion:** the pool is a different input–output map from excitation. This is a property of the pool, not a fault, and it is documented.
- **Rate limit of 5 /s:** it holds exactly, with 147 interventions.

## 4. Acceptance criteria (plan, M3)

| Criterion | Result |
|---|---|
| Feedback can be switched on and off | **PASS.** With feedback off, no sensor is read, no reflex acts, and the PID sends its feedforward (test) |
| Open- vs closed-loop comparison reported | **PASS** (section 3.2) |
| Delay-sensitivity test | **PASS** (sections 3.3 and 3.4) |
| All runs finite | **PASS.** Every recorded run is finite and completed |
| MuJoCo force computation unchanged | **PASS.** The package writes only `ctrl` (static test). With reflexes and the pool running, forces equal MuJoCo's gain × activation + bias. The loop with nothing enabled equals `mj_step` bit for bit. The model fingerprint is unchanged |
| Parameters with evidence labels | **PASS.** The pool comes from the source file with provenance; PID gains come from a pre-set rule; reflex gains and plant changes are labelled illustrative |

**M3 status: COMPLETE, with the limitations below.**

## 5. Limitations

- **The pool is generic.** The authors call its parameters representative, not specific to any muscle. It is applied unchanged to all 45 actuators.
- **Two pool details are identified by reproduction,** with a small margin over the alternatives. One stated value (force at E = 1) does not match the equations.
- **Sensors and reflexes are abstractions.** There are no afferent dynamics, no reciprocal inhibition and no spinal circuits. No result here says anything about human reflexes.
- **All gains are illustrative.** The PID gains were chosen without delay. No delay is taken from physiology.
- **There is one test task,** wrist flexion tracking with the other joints braced. The fingers and thumb were not tested with the neural layer.
- **Nothing is validated against human data.** That is the purpose of M4 (real kinematics and EMG).

## 5a. Open points deferred by the owner (2026-11-07)

The owner approved M3 and deferred these points. They stay open and are not resolved by M4:

1. Confirm the two pool details identified by reproduction (contraction-time formula, maxR decrease), against Fuglevand et al. 1993 or the authors' code.
2. The force at E = 1 discrepancy (article: 1 unit; equations: 0.526).
3. The reflex gain × delay table was added after the first run.
4. The design fix to the controller made before results were recorded (no open action; kept for the record).
5. All gains illustrative; generic pool; no validation against human data.

## 6. Files

- **New:**
  - `neuromuscular/` (7 modules)
  - `data/sources/potvin_fuglevand2017_motor_units.yaml`
  - `scripts/m3_neural_experiments.py`
  - `tests/test_m3_neural.py`
  - `docs/NEURAL_CONTROL.md`
  - `reports/M3/`
- **Changed:**
  - `pyproject.toml`: package list.
  - `.github/workflows/ci.yml`: mypy also checks `neuromuscular`.
  - `scripts/reproduce_all.py`
  - `docs/MUSCLE_MODEL_EQUATIONS.md`: section 10.
  - `docs/NEUROMUSCULAR_PLAN.md`
  - `docs/PHASE_LOG.md`
  - `README.md`
- **Nothing committed or pushed.**

## Next: M4

The real-data pipeline:
- Ninapro kinematics and EMG, after their licences are checked.
- Joint mapping.
- EMG → excitation.
- The first comparison of the model's motion with measured motion.

**Waiting for approval.**
