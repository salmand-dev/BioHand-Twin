# M4 — Real-Data Pipeline: Report (partial)

- Dates: 2026-11-07 to 2026-11-08
- Plan: `docs/NEUROMUSCULAR_PLAN.md`, M4.
- Method: `docs/REAL_DATA_PIPELINE.md`.
- **Status: PARTIAL.**
  - The kinematic range comparison ran on all 77 subjects.
  - The EMG comparison and M5 are deferred to the next release by the owner, until Ninapro answers on the EMG licence.
- Evidence, all aggregates only (no samples are stored in the repository):
  - `reports/M4/db9_kinematics_summary.json`
  - `reports/M4/colab_run_log.txt`
  - `reports/M4/colab_tests.txt`
  - `reports/M4/colab_environment.json`

## 1. Run

| Item | Value |
|---|---|
| Where | Google Colab; nothing was downloaded locally |
| Data | Ninapro DB9 `CALIBRATED_KINEMATIC_DB_v2.zip`, md5 `385df7a8…` = the Zenodo record (CC BY 4.0) |
| Code | Bundle sha256 `935a8628…` |
| Environment | Python 3.13.16 (the project declares < 3.13), numpy 2.1.3 (the lock says 2.4.6), MuJoCo 3.17.0 |
| Tests on Colab | 20 passed |
| Summary | Exit code 0. 77 subjects, 2 files each. Peak memory 4.1 GB |

**Three earlier runs stopped before a result**, each fixed in turn (`docs/REAL_DATA_PIPELINE.md`, section 4):
- **Run 1:** no log, because the log folder was missing from the bundle. Running out of memory was the likely cause but is not confirmed.
- **Run 2:** the angle names were not found.
- **Run 3:** the same failure, now diagnosed. The files spell the names differently from the article.

## 2. Data checks

| Check | Result |
|---|---|
| Subjects, movements | 77 subjects; every subject has 40 movements and 240 segments (40 × 6 repetitions), as in the protocol |
| Split | Every subject is in exactly one split set |
| Angle names | One order in all files. The file names are mapped through the `file_name` aliases |
| Inferred abduction labels (`MCP2_a` = MCP2-3) | **Supported.** That column never varies: its largest spread is 0, or it holds no finite value at all. The run could not tell which (see section 4). Both are what the authors' exclusion of that sensor predicts |
| Units | **Degrees, not radians.** Values reach 331 in magnitude |
| Subject numbers | The subject number stored inside the files differs from the DB9 numbering. The folder and file names (e.g. `s_28_angles/S28_E1_A1.mat`) follow the DB9 numbering, so those are used |
| Exercise numbers | DB2 files are numbered E1 and E2; DB1 and DB5 files E2 and E3 (each database's own exercise numbering) |

## 3. Result: measured angles against the model's joint ranges

- **Samples:** movement samples, decimated to 100 Hz.
- **Outside** means more than 5° beyond the model's limit.
- **A subject counts** when more than 1 % of its samples lie outside.
- **Columns:** median over subjects of each subject's 1st and 99th percentiles.

| Joint | Model range (°) | Median p1 (°) | Median p99 (°) | Subjects below | Subjects above | Median % outside |
|---|---|---|---|---|---|---|
| Wrist flexion | −70 … 70 | −94.9 | 37.8 | 49 | 17 | 3.4 |
| Wrist deviation | −25 … 10 | −43.0 | 15.0 | 58 | 39 | 7.5 |
| Thumb MP (model sign) | −45 … 40 | −28.8 | 17.4 | 4 | 2 | 0.0 |
| Thumb IP (model sign) | −75 … 25 | −72.9 | 31.0 | 27 | 40 | 2.9 |
| MCP 2 / 3 / 4 / 5 | 0 … 90 | −22.8 / −10.0 / −9.6 / −12.8 | 68.5 / 110.3 / 92.9 / 145.3 | 76 / 70 / 60 / 68 | 2 / 66 / 36 / 77 | 9.2 / 11.6 / 7.6 / 28.3 |
| PIP 2 / 3 / 4 / 5 | 0 … 90 | −15.3 / −28.5 / −46.2 / −10.6 | 119.2 / 47.0 / 105.2 / 68.5 | 77 / 69 / 71 / 68 | 69 / 2 / 46 / 13 | 14.8 / 40.2 / 46.8 / 5.5 |
| DIP 2 / 3 / 4 / 5 | 0 … 90 | −28.2 / −137.2 / −214.4 / −77.4 | 90.4 / 25.3 / 38.3 / 18.0 | 75 / 77 / 77 / 77 | 33 / 0 / 1 / 0 | 30.2 / 78.2 / 73.8 / 66.6 |
| Spread MCP3-4 (assumed relation) | −30 … 30 | −80.9 | 5.4 | 77 | 0 | 2.8 |
| Spread MCP4-5 (assumed relation) | −30 … 30 | −34.2 | 14.5 | 36 | 1 | 1.0 |

### What this shows, and what it does not

- **Many measured values cannot be real joint angles.** A median 1st percentile of −214° at DIP 4 is one example. Wrist-flexion percentiles of single subjects reach −179° and 123°.
  - These fit the authors' own warnings: DIP sensors are unreliable for small hands, and the gains come from an across-subject calibration of 10 subjects that is valid only for that glove.
  - The angles are also relative to a reference posture (hand flat on the table), which may not match the model's zero posture.
- **"Outside the model range" therefore mixes two things:** model limits that may be too narrow, and glove error. **This comparison cannot separate them.** In particular, it is **not evidence that the model's joint limits are wrong.**
- **The thumb MP joint is the only one** whose measured range sits almost entirely inside the model's range (median 0.0 % outside).
- **For the abduction spreads the relation itself is assumed.** The strongly negative MCP3-4 values suggest that the assumed sign or relation, or the sensor, does not hold. This is unresolved.

## 4. Faults found in my own checks (fixed after the run, not re-run)

1. **Units check:** it reported every file as implausible. An entirely missing column made the median span NaN, and a NaN fails every comparison. Fixed: such columns are listed and left out. The values themselves (up to 331, spans of tens of degrees) show degrees.
2. **Unused-column spread:** `max(0.0, NaN)` returns 0.0 in Python, so an entirely missing column looked like a constant one. Fixed: missing columns are now counted separately.

Neither fault affects the range statistics in section 3, which are computed per joint from finite values. Both fixes are tested (`tests/test_m4_realdata.py`). They will take effect on the next Colab run.

## 5. Acceptance criteria (plan, M4)

| Criterion | Result |
|---|---|
| Licences recorded | **PASS** (`data/sources/ninapro_licence_audit.yaml`) |
| Splits by subject, never by frame | **PASS** (`data/splits/ninapro_db9_subjects.yaml`, checked in the run) |
| Pipeline reproducible | **PARTIAL.** Code, data checksum and environment are recorded. Only one complete run; a second, identical run was not made |
| Comparison reported, whatever the result | **PARTIAL.** The kinematic range comparison is reported above. **The EMG motion comparison was not done** (deferred) |

**M4 status: PARTIAL. The remainder is deferred to the next release.**

## 6. Limitations

- **One complete run,** on an unsupported Python version (3.13) and an unlocked numpy (2.1.3). The Colab tests passed on it.
- **Glove error dominates several joints.** See section 3.
- **Four of the 22 angles have no model counterpart.** Two are compared only through an assumed relation, which the results put in doubt.
- **No EMG** and **no movement comparison.**
