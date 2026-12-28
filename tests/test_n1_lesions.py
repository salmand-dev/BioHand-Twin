"""N1: nerve lesions act only through excitation; the lesion sets follow the source links; the capacity is exact."""

import json
from pathlib import Path

import jsonschema
import numpy as np
import pytest
import yaml

from simulation.anatomy_catalog import Catalog
from simulation.lesions import lesion_set, lesion_targets
from simulation.myosim_source import DEFAULT_MYOSIM_DIR

ROOT = Path(__file__).resolve().parents[1]
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")
CAT = Catalog.load()
INN = yaml.safe_load((ROOT / "data/anatomy/innervation.yaml").read_text(encoding="utf-8"))


def _expected(target, shared):
    """Independent reading of the YAML: parts hit by the target; parts with another nerve or branch are shared."""
    raw = yaml.safe_load((ROOT / "data/anatomy/muscle_catalog.yaml").read_text(encoding="utf-8"))
    parts = {p["id"]: (m["id"], p.get("actuators", [])) for m in raw["muscles"] for p in m["parts"]}
    kind = "nerve" if target in {n["id"] for n in INN["nerves"]} else "branch"
    out = set()
    for pid, (mid, acts) in parts.items():
        links = [lk for lk in INN["links"] if pid in lk.get("parts", []) or mid in lk.get("muscles", [])]
        hits = [(lk["nerve"] == target) if kind == "nerve" else (lk.get("branch") == target) for lk in links]
        if any(hits) and (shared == "remove" or all(hits)):
            out.update(acts)
    return sorted(out)


@pytest.mark.parametrize("target", sorted(lesion_targets(CAT)))
@pytest.mark.parametrize("shared", ["keep", "remove"])
def test_lesion_sets_follow_the_source_links(target, shared):
    assert list(lesion_set(CAT, target, shared).removed) == _expected(target, shared)


def test_part_level_links_and_shared_muscles():
    ulnar, median = lesion_set(CAT, "ulnar"), lesion_set(CAT, "median")
    # Gray 1918 p. 465: lumbricals 1-2 median, 3-4 ulnar
    assert {"LU_RB4_r", "LU_RB5_r"} <= set(ulnar.removed) and not {"LU_RB2_r", "LU_RB3_r"} & set(ulnar.removed)
    assert {"LU_RB2_r", "LU_RB3_r"} <= set(median.removed)
    # FDP: shared by both nerves, no split by digit; kept by default, removed with shared="remove"
    fdp = {"FDP2_r", "FDP3_r", "FDP4_r", "FDP5_r"}
    assert not fdp & set(ulnar.removed) and fdp <= set(lesion_set(CAT, "ulnar", "remove").removed)
    assert set(ulnar.shared_parts) == {"fdp_index", "fdp_middle", "fdp_ring", "fdp_little"}
    radial = lesion_set(CAT, "radial")
    assert {"ECRL_r", "ECRB_r", "ECU_r", "EDC2_r", "EPL_r", "APL_r"} <= set(radial.removed) and radial.shared_parts == ()
    with pytest.raises(ValueError):
        lesion_set(CAT, "sciatic")
    with pytest.raises(ValueError):
        lesion_set(CAT, "ulnar", "maybe")


@pytest.fixture(scope="module")
def ref():
    import mujoco

    from simulation.patches import build_biohand_model
    m = build_biohand_model().model
    d = mujoco.MjData(m)
    d.qpos[m.jnt_qposadr[m.joint("flexion_r").id]] = 0.2
    mujoco.mj_forward(m, d)
    return m, d


@needs_model
def test_capacity_equals_linear_programming(ref):
    """Capacity is the exact optimum of max/min tau_j over activation in [0, 1] (scipy linprog as reference)."""
    from scipy.optimize import linprog

    from simulation.lesions import excitation_mask, torque_capacity, torque_coefficients
    m, d = ref
    mask = excitation_mask(m, lesion_set(CAT, "radial").removed)
    cap = torque_capacity(m, d, mask)
    c = torque_coefficients(m, d)
    bounds = [(0.0, float(mask[a])) for a in range(m.nu)]
    for jn in ("flexion_r", "deviation_r", "mcp2_flexion_r", "cmc_abduction_r"):
        col = c[:, m.jnt_dofadr[m.joint(jn).id]]
        hi = -linprog(-col, bounds=bounds, method="highs").fun
        lo = linprog(col, bounds=bounds, method="highs").fun
        assert cap[jn]["positive_Nm"] == pytest.approx(hi, abs=1e-9)
        assert cap[jn]["negative_Nm"] == pytest.approx(lo, abs=1e-9)


@needs_model
def test_neural_loop_mask_only_zeroes_excitation():
    import mujoco

    from neuromuscular.controllers import PIDStaticOpt
    from neuromuscular.loop import NeuromuscularLoop
    from neuromuscular.safeguards import Safeguards
    from neuromuscular.scenarios import wrist_plant
    from neuromuscular.sensors import ChannelSpec, SensorSuite
    from simulation.lesions import excitation_mask
    m, braced = wrist_plant()
    spec = ChannelSpec()

    def run(mask):
        loop = NeuromuscularLoop(m, PIDStaticOpt({"flexion_r": 0.3, "deviation_r": 0.0}, 20.0, 0.0, 1.0, braced=braced),
                                 SensorSuite(m, {"joint_position": spec, "joint_velocity": spec}),
                                 safeguards=Safeguards(max_rate_per_s=5.0), excitation_mask=mask)
        d = mujoco.MjData(m)
        loop.reset(d)
        ctrls = []
        for _ in range(800):
            loop.step(d)
            ctrls.append(d.ctrl.copy())
        return d, np.array(ctrls)

    d0, _ = run(None)
    d1, _ = run(np.ones(m.nu))
    assert np.array_equal(d0.qpos, d1.qpos)                         # a mask of ones changes nothing
    mask = excitation_mask(m, lesion_set(CAT, "radial").removed)
    _, ctrls = run(mask)
    assert np.all(ctrls[:, mask == 0] == 0.0)                       # exactly zero despite the rate limit


@needs_model
def test_live_lesion_round_trip():
    from livelink.core import LiveSimulation
    from simulation.api import load_schema
    sim = LiveSimulation()
    schema = load_schema("live_message")
    assert {t["id"] for t in sim.hello()["lesion_targets"]} == set(lesion_targets(CAT))
    assert sim.handle({"type": "set_lesion", "target": "sciatic"})["type"] == "error"
    assert sim.handle({"type": "set_lesion", "target": "radial", "shared": "maybe"})["type"] == "error"
    ack = sim.handle({"type": "set_lesion", "target": "radial"})
    assert ack["type"] == "ack" and "ECRB_r" in ack["state"]["lesion"]["removed"]
    sim.handle({"type": "set_group", "group": "wrist_extensors", "value": 1.0})
    sim.handle({"type": "set_group", "group": "wrist_flexors", "value": 0.4})
    sim.step(200)
    m = sim.muscle.model
    assert sim.muscle.data.ctrl[m.actuator("ECRB_r").id] == 0.0 and sim.muscle.data.ctrl[m.actuator("FCR_r").id] == 0.4
    msg = sim.frame_message(1, 1.0)
    jsonschema.validate(json.loads(json.dumps(msg)), schema)
    frac = msg["lesion"]["capacity_fraction"]["flexion_r"]
    # no wrist extension is left; flexion loses only the small flexion moment of radial muscles that cross the wrist
    assert frac["negative"] == pytest.approx(0.0, abs=1e-12) and 0.9 < frac["positive"] < 1.0
    sim.reset()
    assert sim.state()["lesion"]["target"] == "radial"              # reset clears excitation, keeps the lesion
    sim.handle({"type": "set_mode", "mode": "neural"})
    sim.step(120)
    nm = sim.neural.model
    assert all(sim.neural.data.ctrl[nm.actuator(a).id] == 0.0 for a in ("ECRL_r", "ECRB_r", "ECU_r"))
    assert sim.handle({"type": "set_lesion", "target": "none"})["state"]["lesion"] is None
    assert sim.frame_message(2, 1.0)["lesion"] is None
