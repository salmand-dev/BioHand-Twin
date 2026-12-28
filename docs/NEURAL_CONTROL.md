# Neural Control Layer (M3)

The package `neuromuscular/` adds a neural control layer on top of the MuJoCo muscle model.

- **It writes only excitation** (`data.ctrl`, in [0, 1] per muscle).
- **MuJoCo stays the only dynamics.** Activation dynamics, muscle force and joint torque are computed by MuJoCo as described in `docs/MUSCLE_MODEL_EQUATIONS.md`.
- **Everything here is a computational abstraction.** None of it is a validated model of motor cortex, spinal circuits or receptors.
- **Evidence:** `reports/M3/neural_experiments.json`, from `scripts/m3_neural_experiments.py`. Tests: `tests/test_m3_neural.py`.

## 1. One timestep

| Step | Who | What |
|---|---|---|
| 1 | MuJoCo `mj_step1` | Positions, velocities, moment arms and muscle lengths for the current state |
| 2 | Sensors (if feedback is on) | Read, then delay, gain, noise and dead zone |
| 3 | Controller + reflexes | Neural drive per muscle |
| 4 | Motor-unit pool (optional) | Drive → excitation; otherwise excitation = drive |
| 5 | Safeguards | Clip, rate limit, tension cap; the result is written to `data.ctrl` |
| 6 | MuJoCo `mj_step2` | Activation dynamics, muscle force, integration |

With the model's Euler integrator, `mj_step1` + `mj_step2` is identical to `mj_step`. A test checks that the loop with nothing enabled reproduces plain `mj_step` bit for bit.

## 2. Components

| Component | What it is | What it is not | Parameters |
|---|---|---|---|
| `MotorUnitPool` | Recruitment and rate coding of Potvin & Fuglevand 2017 (equations 1–7), used as a static map: drive → summed steady-state force → excitation | Not a hand-muscle pool. The same generic pool is used for every muscle. No twitch time course, fatigue or firing-rate adaptation | From the article, `data/sources/potvin_fuglevand2017_motor_units.yaml` |
| `SensorSuite` | Length, velocity and tension signals per muscle; joint angle and velocity; contact force | Not afferent models: no fusimotor drive, no Ia/II/Ib dynamics | Delay (steps), gain, noise, dead zone per channel |
| `StretchReflex` | Lengthening velocity and stretch raise the drive of the same muscle | No reciprocal inhibition, interneurons or latency components | Illustrative gains |
| `ForceFeedback` | Tension above a threshold lowers the drive of the same muscle (the sign of Golgi feedback) | Not a Ib pathway model | Illustrative gain |
| `ContactLimiter` | Scales all drive down above a contact-force limit | A safety heuristic, not a reflex | Limit in N |
| `OpenLoop` | Drive as a function of time | — | — |
| `SynergyController` | drive = W·c with a fixed non-negative W | W is not a measured synergy | — |
| `PIDStaticOpt` | PID on sensed joint angles → torque → static optimisation → drive. With feedback off it sends its feedforward only | Not a model of motor planning | Gains from a pre-set rule (section 4) |
| `Safeguards` | Limits excitation; detects joint-limit violations, non-finite state and runaway velocity, and stops a divergent run | It never repairs a state | — |

**What the controller knows.** `PIDStaticOpt` uses only sensed signals and its own internal model of the plant. Feedforward and static optimisation are both computed on that internal model, at the sensed posture. It never reads the plant's true state, so sensor delay, noise and plant mismatch all reach it.

**Sensor timing.** Positions and velocities belong to the current state. Muscle tension and contact force are the values MuJoCo computed in the previous step, which adds one timestep (0.5 ms) to their delay.

## 3. Motor-unit pool

**Equations (Potvin & Fuglevand 2017, CC BY 4.0):**
- P(i) = e^(ln(RP)(i−1)/(n−1))
- RTE(i) = e^(ln(RR)(i−1)/(n−1))
- R = g(E − RTE) + minR, saturating at maxR(i)
- NR = R·CT
- NF = 0.3·NR for NR ≤ 0.4, otherwise 1 − e^(−2·NR³)
- F = Σ NF·P

**Parameters:** n = 120, RP = 100, RR = 50, minR = 8 imp/s, g = 1, maxR 35 → 25 imp/s, CT 90 → 30 ms, E_max = 67.

**Two details the article does not state:**
- **Contraction time** follows the Fuglevand 1993 power law, CT = 90 ms × (1/P)^(1/c).
- **maxR** falls linearly with relative threshold (RTE − 1)/(RR − 1).

Both readings were identified by reproducing the article's maximum force: **2215.98 units against the stated 2,216**. Of the other eight combinations tried:
- two come within 15 units: maxR proportional to RTE/RTE(n), the 1993 form (2,213); and both quantities linear in unit index (2,203);
- the rest give 2,092–2,469.

Only the chosen combination reproduces the stated value, but the margin is small. The identification should be confirmed against the 1993 paper or the authors' code when either can be retrieved.

**Reproduced from the article:**

| Check | Article | Implementation |
|---|---|---|
| Maximum force at E_max | 2,216 units | 2215.98 |
| RTE(60) | 6.96 | 6.956 |
| R(60) at E = 20 | 21.04 imp/s | 21.044 |
| Last unit recruited at | 74.6 % of E_max | 74.63 % |
| Force at E = 1 | "1 force unit" | **0.526: discrepancy, not resolved, nothing adjusted.** The stated value may refer to P(1) = 1 |

**Drive → excitation (selected rows):**

| Drive | Units recruited | Excitation |
|---|---|---|
| 0.1 | 58 | 0.046 |
| 0.3 | 92 | 0.223 |
| 0.5 | 107 | 0.460 |
| 0.8 | 120 | 0.863 |
| 1.0 | 120 | 1.000 |

The map is nonlinear and has a threshold: below a drive of 1/67 ≈ 0.015 no unit is recruited and the excitation is 0.

## 4. Experiments (fixed before the first run)

The numbers below come from reference model v2 with steps of 0.5 ms (recorded on 2026-12-26). The first numbers, from model v1, are in `reports/M3/M3_REPORT.md`.

**Setup:**
- **Plant:** the reference model with every joint braced except wrist flexion and deviation.
- **Task:** track wrist flexion of 0.35 rad (20°) from neutral, for 2 s.
- **Mismatch:** the controller always keeps the nominal model; the plant is changed on a copy:
  - wrist stiffness × 1.5;
  - all muscle peak forces × 0.8.

  These are illustrative perturbations, not physiological claims.
- **PID gains:** grid kp {5, 10, 20} × kd {0.4, 1, 2} × ki {0, 10} on the nominal plant without delay. Rule: lowest RMS error over 0.5–2 s, with overshoot below 10 %.
  - Selected: **kp 20 N·m/rad, kd 1.0 N·m·s/rad, ki 0**.
  - Integral action is not selected on the nominal plant, because the feedforward there is exact. ki = 10 is reported as a separate row.

### 4.1 Open loop against closed loop

RMS error over 0.5–2 s and final error, in degrees:

| Plant | Open loop | Closed loop (selected) | Closed loop, ki = 10 |
|---|---|---|---|
| Nominal | 1.40 / 0.08 | 0.00 / 0.00 | 0.24 / 0.18 |
| Wrist stiffness × 1.5 | 6.73 / 6.54 | 0.37 / 0.37 | 0.01 / 0.01 |
| Muscle force × 0.8 | 2.40 / 1.46 | 0.07 / 0.07 | 0.20 / 0.15 |

- **Feedback removes most of the error caused by plant mismatch.**
- A PD controller leaves a small steady error under the stiffness mismatch. Integral action removes it, at the cost of more overshoot on the nominal plant.

### 4.2 Delay sensitivity (closed loop, both feedback channels delayed)

| Delay | RMS error (°) | Overshoot | Peak-to-peak in the last 0.5 s (°) |
|---|---|---|---|
| 0 ms | 0.00 | 5 % | 0.00 |
| 10 ms | 0.21 | 6 % | 1.02 |
| 20 ms | 1.18 | 13 % | 3.33 |
| 30 ms | 2.67 | 23 % | 7.49 |
| 50 ms | 7.42 | 57 % | 21.27 |
| 80 ms | 17.46 | 131 % | 51.12 |
| 120 ms | 32.07 | 250 % | 91.60 |

- **Every run stays finite and completes.**
- Error rises with every increase in delay.
- **From about 50 ms, the wrist oscillates in a sustained way.** At 120 ms it reaches its flexion limit.
- These gains were chosen without delay. With delay, the controller would need lower gains. No physiological delay is claimed for any value here.

### 4.3 Motor-unit pool in the loop

| Condition | Final error (°) |
|---|---|
| Open loop, controller output read as drive | 6.90. All drives are below the first recruitment threshold, so excitation stays 0 |
| Closed loop, same | 1.92 |

- **The pool is a different input–output map.** A controller designed for excitation does not suit it unchanged.
- Feedback compensates much of the difference, but a steady error remains without integral action.
- To use the pool with an excitation controller, `drive_for_excitation` inverts the map. This reproduces the article's 0.01 search.

### 4.4 Reflexes

**Setup:**
- Wrist flexors and extensors are held at a constant drive of 0.1.
- The perturbation is an initial wrist flexion velocity of 3 rad/s.
- Response = perturbed run minus unperturbed run.

Peak response, in degrees:

| Stretch reflex gain × | 0 ms | 10 ms | 30 ms | 50 ms |
|---|---|---|---|---|
| (no reflex: 1.07) | | | | |
| 0.1 | 0.90 | 0.82 | 0.82 | 0.91 |
| 0.25 | 0.75 | 0.68 | 1.77 | 2.87 |
| 0.5 | 0.61 | 1.30 | 3.36 | 5.48 |
| 1.0 | 0.48 | 1.66 | 5.67 | 9.58 |

- **Without delay, the stretch reflex reduces the response at every gain.**
- **With delay and higher gains, the reflex makes the response larger.** The perturbation decays within about 30 ms, so a delayed reflex arrives after it and moves the wrist itself. At gain × 1 and 50 ms the response has not settled by 1 s.
- Adding force feedback (gain 0.5, 30 ms) does not prevent this: the peak is 5.84° and the response settles only after 0.98 s.
- **The gain × delay table was added after the first run**, which used gain × 1 only, because that run showed amplification.

### 4.5 Safeguards

- A step of wrist-flexor drive from 0 to 0.5 changes the excitation at 1000 /s without a limit.
- With a 5 /s rate limit the change stays at 5 /s (597 interventions), and 0.5 is reached at 0.1 s.
- Divergence detection is tested directly (non-finite state, velocity above the limit).

## 5. What M3 does not do

- No motor-unit pool specific to any hand muscle. No fatigue. No twitch dynamics.
- No reciprocal inhibition, presynaptic inhibition, or spinal interneuron models.
- No delays taken from physiology. All delays are sweep values, given in milliseconds and applied in whole timesteps of 0.5 ms.
- No validation against human perturbation responses.
- The wrist-tracking task is a test case, not a modelled human behaviour.

## 6. Use

```python
import mujoco
from neuromuscular.controllers import PIDStaticOpt
from neuromuscular.loop import NeuromuscularLoop
from neuromuscular.sensors import ChannelSpec, SensorSuite

ctrl = PIDStaticOpt({"flexion_r": 0.35}, kp=20.0, ki=0.0, kd=1.0)
sensors = SensorSuite(model, {"joint_position": ChannelSpec(delay_steps=20),    # 10 ms
                              "joint_velocity": ChannelSpec(delay_steps=20)})
loop = NeuromuscularLoop(model, ctrl, sensors, feedback=True)
log = loop.run(mujoco.MjData(model), duration_s=2.0)
```
