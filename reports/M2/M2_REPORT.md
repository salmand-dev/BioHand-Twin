# M2 — Muscle-Model Mapping and Missing Muscles: Report

- Date: 2026-11-07
- Plan: `docs/NEUROMUSCULAR_PLAN.md`, M2.
- Evidence:
  - `reports/M2/hypothenar_derivation.json`
  - `reports/M2/test_run_output.txt`
  - `tests/test_m2_muscle_equations.py`
  - `tests/test_m2_hypothenar.py`
- Reference model is now: MyoHand fragment + `wrist_rom_v1`, `muscle_fixes_v1`, `limit_stiffness_v1`, `thumb_intrinsics_v1`, `passive_stiffness_v1`, `hypothenar_v1`. It has **45 actuators**.

## 1. Muscle-model mapping (`docs/MUSCLE_MODEL_EQUATIONS.md`)

The requested Hill-type equations are written out exactly as MuJoCo 3.17.0 computes them, from its source file (md5 `9b441679…`).

**What the comparison shows:**
- **Same structure** as the requested model: activation × F_max × force-length × force-velocity, plus passive force.
- **Activation dynamics** are not the requested single time constant. They follow Millard et al. 2013: the time constants depend on activation.
- **Not modelled:** pennation, tendon elasticity and slack length, muscle-specific curve shapes, fatigue.

**Verification (6 tests):**
- A separate re-implementation matches MuJoCo's functions over a grid of lengths, velocities, excitations and activations.
- It matches the forces in a running simulation of all 45 actuators to 1e-7.
- The joint torque matches momentᵀ · force.
- A test checks that the `simulation` package writes no applied forces. This is the "no double force" guarantee M3 must keep.

## 2. Missing muscles (patch `hypothenar_v1`)

**Source:** Mirakhorlo et al. 2016, the same specimen as the thumb muscles. Supplement Table 7 gives the points; Table 2 gives PCSA, which matches the paper's formula for all four muscles.

**Decision rules, written into `scripts/m2_derive_hypothenar.py` before the first run:**

| Muscle | Rule | Result |
|---|---|---|
| Flexor digiti minimi brevis (FDM) | R1: labelled points must lie on the right bone | **Labels swapped in Table 7.** The "insertion" lies at −1.75 of the MCP V–PIP V segment, on the carpus; the "origin" lies at 0.43, on the proximal phalanx. Corrected. After correction, the origin lies near the hamate, as Gray 1918 describes |
| FDM | R2: flexes MCP V and moves the little finger away from the ring finger (Gray 1918, p. 464) | **Pass:** +8.7 mm flexion and −8.6 mm abduction at the neutral pose. **Added**, at 6.2 N (PCSA 11.3 mm² × 0.55 N/mm²) |
| Abductor digiti minimi (ADM) | R1 and R2 | Labels consistent; actions as expected |
| ADM | R3: is the existing `UI_UB5` already this muscle? | **Yes, by the rule.** Same signs, with about half the moment arm (ratio 0.52–0.53; the limit is 0.5). **Not added**, to avoid representing one muscle twice. **The decision is close to the limit** |
| Opponens digiti minimi | R4 | **Not added.** It inserts on metacarpal V, which is rigid with the palm in this model, so it would cross no joint |
| Palmaris brevis | — | Not simulated: it moves no joint, and Table 2 records it as absent in the specimen |

**Mapping uncertainty:** the palm mapping error is the same as for the thumb (6.96 mm RMS). The PP V scale is 1.02.

**Finding:** FDM's abduction moment arm changes sign near full MCP flexion (−8.6 mm at 0° to +2.8 mm at 90°). Its path is a straight line with no wrapping, so this is plausible geometry but not validated.

## 3. Separating the combined interossei: evaluated, not done

**Why not:**
- Mirakhorlo et al. 2016 gives separate points and PCSA for each dorsal and palmar interosseus. The first dorsal interosseus even has two heads.
- But the model's `RI`, `LU_RB` and `UI_UB` actuators combine a muscle with a band of the extensor mechanism, routed to the middle and distal phalanges.
- Replacing them means removing upstream actuators and rebuilding that routing. That is a model change with no source for the band geometry.

**Recommendation:** keep the combined actuators, catalogued as *inferred by position* (M1). Revisit only with a source for the extensor-mechanism geometry.

## 4. Effects on existing results

| Check | Result |
|---|---|
| 8 tasks | All pass. Pinch force 0.80 N (0.79 before); others essentially unchanged |
| Cross-platform comparison | Recorded results regenerated with the new model |
| Glossary | FDM added and verified against TA2 (term 2530). Abductor and flexor digiti minimi are no longer listed as not represented; opponens digiti minimi still is |
| Catalog | FDM is now mapped directly; the R3 result is recorded on `UI_UB5` |
| **Known overlap** | The passive-stiffness patch was derived before FDM existed. FDM's passive force at the neutral pose is 0.03 N, so the effect on MCP V stiffness is negligible, but it is not zero |

## 5. Acceptance criteria (plan, M2)

| Criterion | Result |
|---|---|
| No double force | **PASS.** All actuators are MuJoCo muscles; Python applies no forces (test) |
| Equations documented and matched to MuJoCo | **PASS** (6 tests, including runtime forces) |
| Signs fixed in advance are met | **PASS** for FDM; ADM and ODM decided by the pre-set rules |
| No regression in the 8 tasks or the cross-platform tests | **PASS.** 8 of 8 tasks pass; full suite in `reports/M2/test_run_output.txt` |

**M2 status: COMPLETE, with the limitations below.**

## 6. Limitations

- **One specimen.** The point mapping has about 7 mm of error, and the specific tension was measured on the quadriceps, not the hand.
- **ADM decision is marginal** (ratio 0.52 against a limit of 0.5). A different but equally reasonable rule could have added ADM.
- **The FDM label swap is a correction of the source table**, justified by a geometric rule. The authors have not confirmed it.
- **No measured moment arms** were compared for the hypothenar muscles.
- **The muscle model itself is unchanged.** Its generic curves, rigid tendons and lack of pennation stay as they were.

## Next: M3

The neural control layer:
1. Excitation interface.
2. Motor-unit pool (Fuglevand et al. 1993).
3. Sensory abstractions with delays.
4. Controllers and reflexes.
5. Safeguards.

It may only set excitation (section 10 of the equations document). **Waiting for approval.**
