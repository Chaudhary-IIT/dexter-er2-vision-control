"""Closed-loop simulation of the five joints and the metrics used in the study."""
from dataclasses import dataclass

import numpy as np

from .arm import gaussian, round_half_away
from .motion import quintic


@dataclass
class Controller:
    """One value per joint. Tt = inf switches anti-windup off, rate = inf the limiter."""

    Kp: np.ndarray
    Ki: np.ndarray
    Kd: np.ndarray
    Tf: np.ndarray
    Tt: np.ndarray
    rate: np.ndarray
    c1: np.ndarray
    c2: np.ndarray
    advance: np.ndarray


def initial_controller(gains):
    z, inf = np.zeros(5), np.full(5, np.inf)
    return Controller(np.array([g.Kp for g in gains]), np.array([g.Ki for g in gains]), z, z, inf, inf, z, z, z)


def final_controller(arm, gains, models):
    Kp, Ki, Kd, Tf = (np.array([getattr(g, k) for g in gains]) for k in ("Kp", "Ki", "Kd", "Tf"))
    wn, zeta, L = (np.array([getattr(m, k) for m in models]) for k in ("wn", "zeta", "L"))
    Ti = Kp / Ki
    Tt = np.where(Kd > 0, np.sqrt(Ti * Kd / Kp), Ti)
    return Controller(
        Kp, Ki, Kd, Tf, np.maximum(Tt, 2 * arm.Ts), arm.rate.copy(),
        c1=2 * zeta / wn, c2=1 / wn**2, advance=L + arm.Ts / 2,
    )


def _load(arm, sc, t):
    d = np.zeros(5)
    for t_on, fraction in sc.load_steps:
        if t >= t_on:
            d += arm.wnl * fraction
    if sc.payload and sc.payload[0] <= t < sc.payload[1]:
        r = quintic(sc.kt, sc.kq, t)[0]
        d += arm.wnl * (arm.Gp @ np.sin(np.radians(arm.S @ r)))
    return d


def run(arm, c, sc):
    """Returns a dict with t, reference r, true angle theta and command v (n x 5)."""
    Ts, h = arm.Ts, arm.h
    M, N, lag = round(Ts / h), round(sc.Tend / Ts), round(arm.delay / h)
    noise = arm.sigma * gaussian(sc.seed, (N + 1) * 5).reshape(N + 1, 5)
    a = c.Tf / (c.Tf + Ts)
    th, om, x, ef_old, v_old = (np.zeros(5) for _ in range(5))
    sent = np.zeros((N * M + 1, 5))
    out = {k: np.zeros((N + 1, 5)) for k in ("r", "theta", "v")}
    out["t"] = np.arange(N + 1) * Ts

    for j in range(N * M + 1):
        if j % M == 0:
            k, t = j // M, (j // M) * Ts
            r = quintic(sc.kt, sc.kq, t)[0]
            ahead = [quintic(sc.kt, sc.kq, t + adv) for adv in c.advance]
            ff = np.array([q[i] + c.c1[i] * dq[i] + c.c2[i] * ddq[i] for i, (q, dq, ddq) in enumerate(ahead)])
            y = arm.qy * round_half_away((th + noise[k]) / arm.qy)
            ef = a * ef_old + (1 - a) * (r - y)
            u = ff + c.Kp * ef + x + c.Kd * (ef - ef_old) / Ts
            v = v_old + np.clip(u - v_old, -c.rate * Ts, c.rate * Ts)
            v = np.clip(v, arm.umin, arm.umax)
            out["r"][k], out["theta"][k], out["v"][k] = r, th, v
            x = x + Ts * (c.Ki * ef + (v - u) / c.Tt)
            ef_old, v_old = ef, v
            held = arm.qu * round_half_away(v / arm.qu)
        sent[j] = held
        ud = sent[j - lag] if j >= lag else np.zeros(5)
        th, om = arm.step(th, om, ud, _load(arm, sc, j * h))
    return out


def tip_error(arm, out):
    """Tool-tip error in mm at every sample."""
    return 1000 * np.linalg.norm(arm.tip(out["theta"]) - arm.tip(out["r"]), axis=1)


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def tracking_rms(sc, out):
    """RMS tracking error per joint during the move (+0.5 s)."""
    t = out["t"]
    w = (t >= sc.t_move[0]) & (t <= sc.t_move[1] + 0.5)
    return np.array([rms(e) for e in (out["r"] - out["theta"])[w].T])


def load_recovery(sc, out, band=0.25):
    """Peak error after the load step and time to return within the band, per joint."""
    t_on = sc.load_steps[0][0]
    after = out["t"] >= t_on
    t, e = out["t"][after], np.abs(out["theta"][after] - sc.kq[-1])
    late = [t[x > band][-1] - t_on + t[1] - t[0] if (x > band).any() else 0.0 for x in e.T]
    return e.max(axis=0), np.array(late)
