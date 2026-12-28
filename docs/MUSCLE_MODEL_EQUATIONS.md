# Muscle Model Equations

This document maps the requested muscle equations (Hill-type force, activation dynamics, joint torque) to what the simulation actually computes.

- **Source of truth:** MuJoCo 3.17.0, `src/engine/engine_util_misc.c` (`mju_muscleGain`, `mju_muscleBias`, `mju_muscleDynamics`). The file was retrieved 2026-11-07 (md5 `9b4416793b82d31bb003a113f7cc2330`).
- **All 45 actuators** are MuJoCo `muscle` actuators: dynamics type, gain type and bias type are all `muscle`.
- **No muscle force is computed or applied in Python.** Python only sets excitation (`ctrl`) and reads the results.
- **Verification:** `tests/test_m2_muscle_equations.py` re-implements every equation below and checks it against MuJoCo's functions, and against the forces in running simulations.

## 1. Parameters shared by all actuators

| Symbol | Meaning | Value | Where |
|---|---|---|---|
| r₀, r₁ | operating range of normalised length | 0.75, 1.05 | `gainprm[0:2]` |
| F_max | peak active force (N) | per muscle | `gainprm[2]` |
| l_min, l_max | ends of the active force-length curve (normalised) | 0.5, 1.6 | `gainprm[4:6]` |
| v_max | maximum shortening velocity (L₀/s) | 1.5 | `gainprm[6]` |
| f_pmax | passive force at l_max, as a fraction of F_max | 1.3 | `gainprm[7]` |
| f_vmax | force ratio at maximal lengthening | 1.2 | `gainprm[8]` |
| τ_act, τ_deact | activation and deactivation time constants (s) | 0.01, 0.04 | `dynprm[0:2]` |
| w | switching smoothness | 0, which means hard switching | `dynprm[2]` |
| [L_lo, L_hi] | actuator length range (m) | per muscle | `lengthrange` |

All of these except F_max and the length range are **generic class defaults (MyoSim), not muscle-specific measurements.**

## 2. Normalisation

$$L_0 = \frac{L_{hi} - L_{lo}}{r_1 - r_0}, \qquad \tilde{l} = r_0 + \frac{l - L_{lo}}{L_0}, \qquad \tilde{v} = \frac{\dot{l}}{L_0\, v_{max}}$$

- *l* is the muscle-tendon (actuator) length in m. *l̇* is its velocity in m/s.
- **L₀ is a length scale chosen so that the length range maps onto [r₀, r₁]. It is not an anatomical optimal fibre length.**
- The tendon is rigid: there is no tendon slack length and no separate fibre length.

## 3. Active force-length, f_L(l̃)

With a = (l_min + 1)/2 and b = (1 + l_max)/2:

| Region | f_L |
|---|---|
| l̃ < l_min or l̃ > l_max | 0 |
| l_min ≤ l̃ ≤ a | ½x², with x = (l̃ − l_min)/(a − l_min) |
| a < l̃ ≤ 1 | 1 − ½x², with x = (1 − l̃)/(1 − a) |
| 1 < l̃ ≤ b | 1 − ½x², with x = (l̃ − 1)/(b − 1) |
| b < l̃ ≤ l_max | ½x², with x = (l_max − l̃)/(l_max − b) |

## 4. Force-velocity, f_V(ṽ)

With y = f_vmax − 1:

| Region | f_V |
|---|---|
| ṽ ≤ −1 | 0 |
| −1 < ṽ ≤ 0 | (ṽ + 1)² |
| 0 < ṽ ≤ y | f_vmax − (y − ṽ)²/y |
| ṽ > y | f_vmax |

## 5. Passive force-length, f_P(l̃)

| Region | f_P |
|---|---|
| l̃ ≤ 1 | 0 |
| 1 < l̃ ≤ b | ½x², with x = (l̃ − 1)/(b − 1) |
| l̃ > b | ½ + x, with x = (l̃ − b)/(b − 1) |

## 6. Muscle force: the Hill form as implemented

$$F = -\,F_{max}\left[a\, f_L(\tilde{l})\, f_V(\tilde{v}) + f_{pmax}\, f_P(\tilde{l})\right]$$

- *a* ∈ [0, 1] is activation.
- The negative sign means tension: the muscle pulls.
- Units: N.

**Against the requested form** F_m = a F_max f_l f_v + F_passive:
- The structure is the same.
- The passive term is f_pmax · F_max · f_P.
- There is **no pennation factor** (cos α).
- There is **no tendon compliance**.

## 7. Activation dynamics

**Requested:** da/dt = (u − a)/τ.

**Implemented:** time constants that depend on activation (Millard et al. 2013).

$$\dot{a} = \frac{u - a}{\tau}, \qquad \tau = \begin{cases}\tau_{act}\,(0.5 + 1.5a) & u > a\\[2pt] \tau_{deact}/(0.5 + 1.5a) & u \le a\end{cases}$$

- *u* is excitation, clipped to [0, 1].
- *a* is clipped to [0, 1] inside τ.
- MuJoCo integrates *a* with the model's integrator (Euler, 0.5 ms; 2 ms before 2026-12-26).

## 8. Joint torque

$$\tau_{muscle} = \left(\frac{\partial l}{\partial q}\right)^{\!T} F = R(q)\, |F|, \qquad R = -\frac{\partial l}{\partial q}$$

- MuJoCo stores ∂l/∂q (`actuator_moment`) and adds the product to `qfrc_actuator`.
- R is the biomechanical moment arm the project reports in m/rad: positive when tension rotates the joint in its positive direction.
- The gear is 1 for every actuator.

## 9. What is not modelled

| Requested | Status | Consequence |
|---|---|---|
| Tendon elasticity and slack length | Not modelled (rigid tendon) | Adding them would mean replacing MuJoCo's muscle actuator, which is a model change |
| Pennation | Not modelled | Pennation angles exist only for the 6 muscles taken from Mirakhorlo et al. 2016, and are stored for reference |
| Muscle-specific curve shapes | Not modelled | All muscles share the curves above |
| Fatigue | Not modelled | — |
| Separate fibre and tendon lengths | Not available | Only the actuator (muscle-tendon) length exists |

## 10. Rule for later milestones

- **Neural control (M3)** may only set excitation *u*.
- It must not compute muscle forces, change activation outside MuJoCo, or apply forces to joints.
- `tests/test_m2_muscle_equations.py` checks that the simulation package writes no external joint or body forces.
- **Implemented in M3** (`neuromuscular/`, `docs/NEURAL_CONTROL.md`). `tests/test_m3_neural.py` checks that:
  - the package writes only `data.ctrl`, and never applied forces, activation or muscle parameters;
  - its loop with nothing enabled reproduces `mj_step` bit for bit;
  - with reflexes and the motor-unit pool running, every actuator force still equals MuJoCo's gain × activation + bias.
