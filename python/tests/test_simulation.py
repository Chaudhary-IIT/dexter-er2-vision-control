"""The Python port has to reproduce the MATLAB tables in results/simulation."""
import numpy as np
import pytest

from er2 import design, identify, motion, simulate
from er2.arm import JOINTS, Arm
from er2.lab import RESULTS, table


def rows(name, **where):
    t = table(RESULTS / "simulation" / name)
    keep = np.all([t[k] == v for k, v in where.items()], axis=0)
    return {k: v[keep] for k, v in t.items()}


@pytest.fixture(scope="module")
def arm():
    return Arm()


@pytest.fixture(scope="module")
def models(arm):
    return [identify.fit_models(*identify.step_test(arm, i, 6.0, 1000 + i)) for i in range(5)]


@pytest.fixture(scope="module")
def controllers(arm, models):
    final = [design.constrained_pid(arm, m["M2"]) for m in models]
    initial = [design.simc_pi(m["M1"], arm.Ts) for m in models]
    return {
        "final": simulate.final_controller(arm, final, [m["M2"] for m in models]),
        "initial": simulate.initial_controller(initial),
        "gains": final,
    }


def test_identification(models):
    ref = rows("T1_identification.csv", model="M2")
    for i, name in enumerate(JOINTS):
        m = models[i]["M2"]
        assert ref["joint"][i] == name
        assert [m.K, m.L, m.wn, m.zeta] == pytest.approx([ref[k][i] for k in ("K", "L_s", "wn_rad_s", "zeta")], rel=1e-5)


def test_final_design(arm, models, controllers):
    ref = rows("T4_margins_poles.csv", design="final")
    for i, g in enumerate(controllers["gains"]):
        assert [g.Kp, g.Ki, g.Kd] == pytest.approx([ref[k][i] for k in ("Kp", "Ki", "Kd")])
        m = design.margins(models[i]["M2"], g, arm.Ts)
        assert [m.PM, m.GM, m.Ms, m.radius] == pytest.approx(
            [ref[k][i] for k in ("PM_deg", "GM_dB", "Ms", "max_pole_radius")], rel=1e-4
        )
        assert m.Ms <= design.MS_MAX and m.PM >= design.PM_MIN and m.radius < 1


def test_design_is_robust(arm, models, controllers):
    for m, g in zip(models, controllers["gains"]):
        assert all(design.margins(p, g, arm.Ts).Ms <= design.MS_ROBUST for p in design.perturbed(m["M2"]))


@pytest.mark.parametrize("kind", ["final", "initial"])
def test_simultaneous_move(arm, controllers, kind):
    sc = motion.all_joints(arm)
    out = simulate.run(arm, controllers[kind], sc)
    ref = rows("T5_positioning_S1_S2.csv", case=f"S2 simultaneous ({kind})")
    peak, recovery = simulate.load_recovery(sc, out)
    assert simulate.tracking_rms(sc, out) == pytest.approx(ref["rms_track_deg"], rel=1e-4)
    assert peak == pytest.approx(ref["dist_peak_deg"], rel=1e-4)
    assert recovery == pytest.approx(ref["dist_recovery_s"], abs=1e-6)


@pytest.mark.parametrize("kind", ["final", "initial"])
def test_pick_and_place_path(arm, controllers, kind):
    err = simulate.tip_error(arm, simulate.run(arm, controllers[kind], motion.pick_and_place(arm)))
    ref = rows("T6_tracking_S3.csv", case=f"S3 {kind}", joint="end-effector")
    assert simulate.rms(err) == pytest.approx(ref["rms_track_deg"][0], rel=1e-4)
    assert err.max() == pytest.approx(ref["max_track_deg"][0], rel=1e-4)
