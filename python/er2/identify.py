"""Step-test identification: M0 gain + delay, M1 FOPDT, M2 SOPDT."""
from dataclasses import dataclass

import numpy as np

from .arm import gaussian, round_half_away


@dataclass
class Model:
    K: float
    L: float
    tau: float = np.nan
    wn: float = np.nan
    zeta: float = np.nan

    def basis(self, t):
        return unit_step(t, self.tau, self.wn, self.zeta)


def unit_step(t, tau=np.nan, wn=np.nan, zeta=np.nan):
    """Unit-gain step response for t >= 0, zero before. Parameters may be columns."""
    tt = np.maximum(t, 0)
    if np.all(np.isfinite(wn)):
        damp = np.sqrt(1 - zeta * zeta)
        y = 1 - np.exp(-zeta * wn * tt) * (np.cos(wn * damp * tt) + zeta / damp * np.sin(wn * damp * tt))
    elif np.all(np.isfinite(tau)):
        y = 1 - np.exp(-tt / tau)
    else:
        y = np.ones_like(tt)
    return np.where(t >= 0, y, 0.0)


def step_test(arm, joint, amplitude, seed, Tend=5.0, Tlog=0.01):
    """0, +amp, 0, -amp, 0 on one joint, logged at Tlog. Returns t, u, y."""
    M, N = round(Tlog / arm.h), round(Tend / Tlog)
    lag = round(arm.delay / arm.h)
    noise = arm.sigma * gaussian(seed, (N + 1) * 5).reshape(N + 1, 5)
    th, om, zero = np.zeros(5), np.zeros(5), np.zeros(5)
    t = np.arange(N + 1) * Tlog
    u, y = np.zeros(N + 1), np.zeros(N + 1)
    sent = np.zeros((N * M + 1, 5))
    for j in range(N * M + 1):
        if j % M == 0:
            k = j // M
            y[k] = (arm.qy * round_half_away((th + noise[k]) / arm.qy))[joint]
            u[k] = amplitude * ((0.2 <= k * Tlog < 1.4) - (2.6 <= k * Tlog < 3.8))
        sent[j, joint] = u[j // M]
        th, om = arm.step(th, om, sent[j - lag] if j >= lag else zero, zero)
    return t, u, y


def step_events(t, u):
    du = np.diff(u)
    k = np.nonzero(du)[0]
    return t[k + 1], du[k]


def predict(model, t, events):
    return model.K * sum(du * model.basis(t - ts - model.L) for ts, du in zip(*events))


def fit_percent(y, yh):
    return 100 * (1 - np.linalg.norm(y - yh) / np.linalg.norm(y - np.mean(y)))


def _search(t, y, events, delays, columns):
    best = (np.inf, None)
    for L in delays:
        phi = sum(du * unit_step((t - ts - L)[None, :], **columns) for ts, du in zip(*events))
        K = (phi @ y) / np.sum(phi * phi, axis=1)
        sse = np.sum((y - K[:, None] * phi) ** 2, axis=1)
        i = np.argmin(sse)
        if sse[i] < best[0]:
            values = {k: float(v[i, 0]) for k, v in columns.items()}
            best = (sse[i], Model(K=float(K[i]), L=float(L), **values))
    return best[1]


def _grid(wn, zeta):
    return dict(wn=np.repeat(wn, len(zeta))[:, None], zeta=np.tile(zeta, len(wn))[:, None])


def fit_models(t, u, y):
    """Coarse grid, then fine grid around the best point; K by least squares."""
    ev = step_events(t, u)
    coarse = np.arange(38) * 0.004

    def near(L):
        return np.maximum(L + np.arange(-4, 5) * 0.001, 0)

    m0 = _search(t, y, ev, np.arange(151) * 0.001, dict())
    m1 = _search(t, y, ev, coarse, dict(tau=(0.005 + np.arange(60) * 0.005)[:, None]))
    m1 = _search(t, y, ev, near(m1.L), dict(tau=np.maximum(m1.tau + np.arange(-10, 11) * 0.0005, 0.001)[:, None]))
    m2 = _search(t, y, ev, coarse, _grid(5.0 + np.arange(56), 0.10 + np.arange(43) * 0.02))
    fine_z = np.clip(m2.zeta + np.arange(-4, 5) * 0.005, 0.05, 0.98)
    m2 = _search(t, y, ev, near(m2.L), _grid(m2.wn + np.arange(-10, 11) * 0.1, fine_z))
    return {"M0": m0, "M1": m1, "M2": m2}
