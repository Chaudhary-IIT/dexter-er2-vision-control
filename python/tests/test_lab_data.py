"""The hardware numbers quoted in the README, recomputed from the logs."""
import numpy as np
import pytest

from er2.lab import LAB, closed_loop, fopdt, step_metrics, table


@pytest.mark.parametrize(
    "run, overshoot, steady_error",
    [
        ("shoulder_steps_open_loop", 9.2, 3.67),
        ("shoulder_steps_initial", 12.7, 1.67),
        ("shoulder_steps_final_v1", 10.3, 1.09),
        ("shoulder_steps_final_v2", 2.1, 0.64),
        ("elbow_steps_final_v2", 4.1, 0.51),
        ("wrist_steps_final_v2", 2.9, 0.80),
        ("shoulder_steps_final_v2_50g", 3.0, 0.74),
    ],
)
def test_step_response(run, overshoot, steady_error):
    m = step_metrics(closed_loop(run))
    assert m["overshoot"] == pytest.approx(overshoot, abs=0.06)
    assert m["steady_error"] == pytest.approx(steady_error, abs=0.006)


@pytest.mark.parametrize("row, joint", [(0, "shoulder"), (1, "elbow"), (2, "wrist")])
def test_identified_models(row, joint):
    g = table(LAB / "models_and_gains.csv")
    log = table(LAB / "step_tests" / f"{joint}.csv")
    ev = table(LAB / "step_tests" / f"{joint}_events.csv")
    ok = log["markers_ok"] == 1
    t, y = log["t_s"][ok], log["angle_deg"][ok]
    y1 = fopdt(t, (ev["t_sent_s"], ev["command_deg"]), g["K"][row], g["L_ms"][row] / 1e3, g["tau_ms"][row] / 1e3, 0)
    y1 += np.mean(y - y1)
    fit = 100 * (1 - np.linalg.norm(y - y1) / np.linalg.norm(y - y.mean()))
    assert fit == pytest.approx(g["fit_pct"][row], abs=0.1)


def test_five_point_accuracy():
    t = table(LAB / "tasks" / "five_points_miss_mm.csv")
    means = [t[k].mean() for k in ("open_loop", "camera_pid", "learned_run1", "learned_run2")]
    assert means == pytest.approx([16.2, 13.2, 11.6, 9.4])


def test_untaught_spots():
    t = table(LAB / "tasks" / "untaught_spots_miss_mm.csv")
    assert t["miss_mm"][t["base_approach"] == "direct"].mean() == pytest.approx(9.3, abs=0.05)
    assert t["miss_mm"][t["base_approach"] == "one_sided"].mean() == pytest.approx(6.4, abs=0.05)
