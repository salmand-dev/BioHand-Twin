"""D6: a closing time of 0.75 s against 0.5 s for the pinch, judged by rules written before the runs."""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from d6_pinch_time import judge, pinch, sign_test, varied

from simulation.myosim_source import DEFAULT_MYOSIM_DIR
from simulation.tasks import load_config, load_config_d4

RULES_FILE = ROOT / "data" / "experiments" / "pinch_start_v2.yaml"
RULES = yaml.safe_load(RULES_FILE.read_text(encoding="utf-8"))
RESULT = json.loads((ROOT / "reports" / "D6" / "pinch_time.json").read_text(encoding="utf-8"))
REPORT = (ROOT / "reports" / "D6" / "D6_REPORT.md").read_text(encoding="utf-8")
NOW, NEW = RESULT["times"]


# ---- the rules ----
needs_model = pytest.mark.skipif(not (DEFAULT_MYOSIM_DIR / "myo_sim").is_dir(), reason="third_party/myo_sim not cloned")


def test_sign_test_against_hand_calculation():
    assert [sign_test(5, 0), sign_test(7, 1), sign_test(6, 1)] == [1 / 32, 9 / 256, 8 / 128]
    assert sign_test(0, 0) == 1 and sign_test(0, 3) == 1 and sign_test(2, 2) == 11 / 16


def runs(missed: list[int], course: bool = True) -> dict[str, np.ndarray]:
    passed = ~np.isin(np.arange(400), missed)
    return {"ok": np.ones(400, bool), "passed": passed, "course": np.full(400, course)}


@pytest.mark.parametrize(("now", "new", "adopted"), [
    ([150, 160, 170, 180, 190], [], True),                      # five repaired
    ([150, 160, 170, 180], [], False),                          # four may be chance
    (list(range(50)), [], False),                               # better only on the runs that raised the question
    ([150, 160, 170, 180, 190], [200], False),                  # one newly missed
    ([150, 160, 170, 180, 190], [*range(6)], False)])           # better on the unseen runs, worse on all
def test_adoption_needs_the_unseen_runs(now, new, adopted):
    assert judge(runs(now), runs(new), RULES)["adopted"] is adopted


def test_adoption_needs_the_course_and_healthy_runs():
    now, new = runs([150, 160, 170, 180, 190]), runs([])
    assert not judge(now, {**new, "course": np.zeros(400, bool)}, RULES)["rules"]["3_course"]
    assert not judge(now, {**new, "ok": np.arange(400) != 3}, RULES)["adopted"]


# ---- the evidence ----

def test_results_belong_to_the_rules():
    assert RESULT["rules_sha256"] == hashlib.sha256(RULES_FILE.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    assert (NOW["target_reached_at_s"], NEW["target_reached_at_s"]) == (RULES["current_s"], RULES["candidate_s"])
    known = RULES["known_when_this_was_written"]
    assert [NOW["passed_of_first_100"], NEW["passed_of_first_100"]] == list(known["draws_0_to_99"].values())
    a, b = (runs(r["missed_draws"]) for r in (NOW, NEW))
    again = judge(a, b, RULES)                                   # the course and the solver are checked with the counts below
    assert again["unseen_draws"] == RESULT["unseen_draws"] and RESULT["unseen_draws"]["passed_now"] == known["draws_100_to_399"]["passed_at_0.5_s"]
    assert RESULT["rules"] == {**again["rules"], "3_course": NEW["passed_and_course_kept"] >= NOW["passed_and_course_kept"],
                               "4_healthy": NEW["unhealthy"] == 0}
    assert RESULT["adopted"] == all(RESULT["rules"].values())


def test_the_task_uses_the_time_the_rules_chose():
    cfg, at = load_config("pinch"), RULES["candidate_s" if RESULT["adopted"] else "current_s"]
    assert cfg["policy"] == {**load_config_d4("pinch")["policy"], "target_reached_at_s": at} and cfg == pinch(at)


@needs_model
def test_a_draw_that_differs_repeats():
    """One run that only one closing time passes, at both times."""
    draw = next(i for i in NOW["missed_draws"] if i >= 100 and i not in NEW["missed_draws"])
    assert [varied((at, [draw]))[0][2] for at in (NOW["target_reached_at_s"], NEW["target_reached_at_s"])] == [False, True]


def test_report_numbers_match_the_evidence():
    u = RESULT["unseen_draws"]
    for line in (
        (f"| 1. New draws (300): more runs pass, p at most 0.05 | {u['passed_now']} | {u['passed_candidate']} ({u['only_candidate_passes']} repaired, "
         f"{u['only_now_passes']} lost, p = {u['sign_test_p']:.4f}) |"),
        f"| 2. All draws (400): more runs pass | {NOW['passed']} | {NEW['passed']} |",
        f"moving target | {NOW['passed_and_course_kept']} | {NEW['passed_and_course_kept']} |",
        f"| Runs in which an index joint goes beyond 88° | {NOW['an_index_joint_beyond_88_deg']} | {NEW['an_index_joint_beyond_88_deg']} |",
        f"| Joints of the pinch without an uncertainty band | {len(NOW['joints_without_a_band'])} | {len(NEW['joints_without_a_band'])} |",
        f"{NEW['passed_and_course_kept_unseen']} runs at 0.75 s pass and stay near the moving target, against {NOW['passed_and_course_kept_unseen']} at 0.5 s"):
        assert line in REPORT, line
    for r in RESULT["missed_at_candidate"]:
        assert f"| {r['draw']} | {r['index_mcp_stiffness_factor']} |" in REPORT and f"| {r['mean_force_N']} N | {r['posture_error_deg']}° |" in REPORT
    assert ("**not adopted.**" in REPORT) is not RESULT["adopted"]
