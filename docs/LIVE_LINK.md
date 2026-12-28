# Live Link and Workspaces (M6)

M6 adds live interaction:
- **A Python server** runs the simulation and streams telemetry.
- **The Godot viewer** shows it and sends commands back.

**Rules (plan, M6):**
- Godot runs no physics and no AI.
- Every value shown comes from the running simulation or from a cited data file, and its source is labelled.
- The existing viewer tests keep passing.
- **The AI laboratory workspace is deferred with M5** (owner, 2026-11-08).

## 1. Plan (written before the code)

| Step | Content | Test |
|---|---|---|
| A | `livelink/core.py`: transport-free live simulation. Two modes:<br>• **muscle**: manual excitation on the reference model;<br>• **neural**: the M3 wrist scenario with the M3 controller, sensors, reflex and motor-unit pool | Unit tests: commands, validation, frames, invariants (writes only `ctrl`; M3 loop unchanged) |
| B | `livelink/server.py`: WebSocket server on 127.0.0.1 only, paced to real time, ~30 frames/s. The real-time factor is reported | Integration test over a local socket |
| C | Message schemas (`schemas/live_*.schema.json`) | Every message in the tests validates |
| D | Godot: `live_client.gd` (connection) and `workspaces.gd` (three workspaces), plus a *Recorded / Live* switch in `main.gd` | Headless Godot check against a test server; existing P7 checks |
| E | Anatomy data for the explorer exported into `godot_app/data/biohand_inventory.json` (catalog, nerves and links with Gray 1918 pages) | Inventory-is-current test |
| F | Documentation and report | — |

## 2. Protocol (version 1)

All messages are JSON text messages.

**From the server:**

| type | Content |
|---|---|
| `hello` | Protocol version, session metadata, actuator names, muscle groups, the neural scenario's limits and defaults, source labels |
| `frame` | `seq`, `mode`, `paused`, `realtime_factor`, `frame` (the telemetry frame of `schemas/telemetry_frame.schema.json`, with `bodies_godot` and `muscle_paths_godot`), `neural` (null in muscle mode), `sources` |
| `ack` | The command type and the resulting state |
| `error` | Message and the rejected command. The simulation continues unchanged |

**From the client:**

| type | Fields | Mode |
|---|---|---|
| `set_excitation` | `values`: {actuator: 0–1} | muscle |
| `set_group` | `group`, `value` 0–1 | muscle |
| `set_mode` | `mode`: `muscle` or `neural` | both |
| `set_neural` | any of `target_flexion_rad`, `feedback`, `delay_steps`, `stretch_reflex`, `reflex_gain_scale`, `motor_unit_pool` | neural |
| `reset` | — | both |
| `pause` | `paused` | both |

**Commands are validated before anything changes.** Unknown actuators, values outside [0, 1], targets outside the joint range and unknown fields are rejected with an `error`.

## 3. Neural workspace: what it runs

- **Plant:** the M3 wrist scenario. Every joint is braced except wrist flexion and deviation.
- **Controller:** `PIDStaticOpt` with the gains selected in M3 (`reports/M3/neural_experiments.json`, `gain_selection.selected`).
- **Sensors:** joint position and velocity with a configurable delay of up to 240 steps of 0.5 ms (120 ms). With the reflex on, also muscle length and velocity.
- **Stretch reflex:** M3's illustrative gains, scaled by `reflex_gain_scale`.
- **Motor-unit pool:** with the pool on, the controller's output is read as neural drive. M3 (section 4.3) shows this changes the input–output map.
- **Changing a setting rebuilds the loop from the current posture.** The controller's integral and the sensor buffers restart.

## 4. Use

1. Start the server on this computer:

```bash
.venv/Scripts/python.exe scripts/biohand.py live
```

2. Open the Godot viewer and choose **Live (this computer)** in the top bar.
   - **Pause** and **Reset** act on the server's simulation.
   - The joint plot shows the last ~10 s.

**Workspaces (left panel):**

| Tab | What it does | Where the values come from |
|---|---|---|
| View | Layers and the bone list | Unchanged from P7 |
| Anatomy | Nerves and catalog muscles.<br>• Choosing a nerve highlights, in green, the muscles it supplies.<br>• Choosing a muscle shows its TA2 name, Gray 1918 origin, insertion and page, how it is represented in the model, and its nerve supply.<br>• Works without the server | `godot_app/data/biohand_inventory.json` → `anatomy` (from the M1 files) |
| Muscles | Switches the server to muscle mode.<br>• Group sliders, and a slider for the muscle selected in the right panel.<br>• The selected muscle's tension over time | Live frames (MuJoCo) |
| Neural | Switches the server to neural mode.<br>• Target, feedback on/off, delay, stretch reflex and gain, motor-unit pool.<br>• Readout: target, actual and sensed (delayed) wrist flexion; drive and excitation of the six wrist muscles; recruited units with the pool on | Live frames (MuJoCo plus `neuromuscular/`), with source labels |

**Highlighting from the Anatomy tab:**
- A link the source makes to a whole muscle highlights all of the muscle's actuators.
- A link to named parts highlights only those parts. For example, lumbricals 3–4 for the ulnar nerve.
- Flexor digitorum profundus is shown under both the median and the ulnar nerve, marked as shared. Gray 1918 gives no split by digit, so none is shown.

## 5. Tests

**`tests/test_m6_livelink.py`:**
- the command schema: valid and invalid commands;
- loopback-only binding;
- the package writes only `ctrl`;
- muscle mode equals plain `mj_step`, bit for bit;
- neural mode equals the M3 loop, bit for bit;
- rejected commands change nothing;
- pause and motor-unit telemetry;
- a round trip over a local socket.

**The Godot viewer against a real server** (`godot_app/tools/check_live.gd`) checks:
- the four tabs;
- the nerve highlights (ulnar and median), compared with an independent reading of the M1 files;
- that remote URLs are refused;
- hello and frames arrive;
- a group command reaches MuJoCo's control input;
- the force history;
- the mode switch and the delay change;
- that a rejected command is shown;
- pause and reset;
- the return to recorded runs.

## 6. Found and fixed while building

- **Crash:** the joint plot crashed Godot when the live history had no time span (paused, or mixed clocks after a mode switch). The cause is a zero-length dashed line.
  - Fixed in the plot.
  - Live history now ignores frames with no new simulated time, and restarts on a mode switch or a reset.
  - **The crash was intermittent** (1 run in 3). Eight repeated runs pass after the fix.
- **Wrong highlight:** the anatomy highlight treated part-level nerve links as whole-muscle links, so lumbricals 1–2 were highlighted for the ulnar nerve. **The first test missed it,** because its reference function repeated the same logic. Both are fixed, with explicit assertions from the source.
- **Seen only in screenshots** (`reports/M6/live_*.png`):
  - row labels wrapped one letter per line;
  - the highlight colour was too close to the activation ramp;
  - live frames overwrote the anatomy text.

## 7. Limits

- **One machine.** Real time held (real-time factor 0.98–1.00, three runs) on the development computer, with ~40 KB per frame at about 30 frames/s. With all neural options on there is little reserve: other programs that use the processor fully push it below real time (`reports/D4/D4_REPORT.md`, section 6).
- **When the computer cannot keep up,** the server first sends fewer frames (at least one per 0.1 s of simulated time) and then runs slower than real time. It never skips physics, and the factor in the viewer says so.
- **The neural workspace has one scenario,** the M3 wrist with the other joints braced, and the M3 limits apply: illustrative gains, a generic pool, no validation against human data.
- **No person has used the workspaces yet.** All checks are automated.
- **Godot's own physics is never used.** `tests/test_p7_viewer.py` still checks that the viewer sources contain no physics nodes.
