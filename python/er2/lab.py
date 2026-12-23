"""Load the logs recorded on the real arm and compute the step metrics."""
from pathlib import Path

import numpy as np

RESULTS = Path(__file__).resolve().parents[2] / "results"
LAB = RESULTS / "hardware"
CHANGES = np.array([0, 1.5, 5.5, 9.5, 13.5])  # reference changes in the closed-loop runs, s


def table(path):
    """CSV as a dict of columns; numeric columns become float arrays."""
    data = np.genfromtxt(path, delimiter=",", names=True, dtype=None, encoding="utf-8", deletechars="")
    return {n: np.atleast_1d(data[n]) for n in data.dtype.names}


def closed_loop(name):
    """Columns t_s, ref_<joint>_deg, angle_<joint>_deg and command_<joint>_deg."""
    return table(LAB / "closed_loop" / f"{name}.csv")


def step_metrics(log):
    """Largest overshoot (deg), mean |steady error| over the last second (deg) and IAE (deg s)."""
    t, over, ess, iae = log["t_s"], [], [], 0.0
    for joint in [c[4:-4] for c in log if c.startswith("ref_")]:
        r, y = log[f"ref_{joint}_deg"], log[f"angle_{joint}_deg"]
        for a, b in zip(CHANGES[1:-1], CHANGES[2:]):
            w = (t >= a) & (t < b)
            start, goal = r[t < a][-1], r[w][-1]
            over.append(max(0.0, np.max((y[w] - goal) * np.sign(goal - start))))
            ess.append(abs(np.mean(goal - y[w][t[w] > t[w][-1] - 1])))
            iae += np.trapezoid(np.abs(r[w] - y[w]), t[w])
    return dict(overshoot=max(over), steady_error=float(np.mean(ess)), iae=iae)


def fopdt(t, events, K, L, tau, c):
    """c + K e^{-Ls}/(tau s + 1) driven by the logged command changes."""
    ts, level = events
    y = np.full_like(t, c)
    for s, du in zip(ts, np.diff(level, prepend=0)):
        tt = np.maximum(t - s - L, 0)
        y += K * du * (1 - np.exp(-tt / tau))
    return y
