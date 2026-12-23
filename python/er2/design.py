"""Sampled-data loop analysis and the constrained PID design."""
from dataclasses import dataclass, replace

import numpy as np
from scipy.linalg import expm

from .identify import Model

MS_MAX, PM_MIN, MS_ROBUST = 1.4, 55.0, 2.0
NOISE_BUDGET = 0.05  # deg, half the command resolution
KD_GRID = np.arange(7) * 0.0025
KP_GRID = np.arange(41) * 0.02
KI_GRID = 0.2 + np.arange(149) * 0.1
PERTURBED = [(0.7, 1, 1, 1), (1, 0.7, 1, 1), (1, 1, 2, 1), (1, 1, 1, 1.2), (0.8, 0.8, 1.67, 1.1)]  # wn zeta L K


@dataclass
class Gains:
    Kp: float
    Ki: float
    Kd: float = 0.0
    Tf: float = 0.0


@dataclass
class Margins:
    PM: float
    GM: float
    Ms: float
    wc: float
    delay: float
    radius: float


def discretise(m: Model, Ts):
    """Exact ZOH of the SOPDT model with fractional delay; numerator, denominator in z."""
    A = np.array([[0, 1], [-m.wn**2, -2 * m.zeta * m.wn]])
    B = np.array([[0], [m.K * m.wn**2]])
    C = np.array([[1.0, 0]])
    d = int(np.floor(m.L / Ts))
    rest = m.L - d * Ts

    def zoh(tau):
        E = expm(np.block([[A * tau, B * tau], [np.zeros((1, 3))]]))
        return E[:2, :2], E[:2, 2:]

    Phi, _ = zoh(Ts)
    E1, Gb = zoh(Ts - rest)
    Ga = E1 @ zoh(rest)[1]
    p = np.poly(Phi)
    nb = np.poly(Phi - Gb @ C) - p
    na = np.poly(Phi - Ga @ C) - p
    return np.append(nb, 0) + np.append(0, na), np.append(p, np.zeros(d + 1))


def controller_tf(g: Gains, Ts):
    """F(z) * (Kp + Ki Ts/(z-1) + Kd (z-1)/(Ts z)) with F(z) = (1-a) z/(z-a)."""
    a = g.Tf / (g.Tf + Ts)
    num = g.Kp * Ts * np.array([1, -1, 0]) + g.Ki * Ts**2 * np.array([0, 1, 0]) + g.Kd * np.array([1, -2, 1])
    return np.convolve([1 - a, 0], num), np.convolve([1, -a], Ts * np.array([1, -1, 0]))


def analyse(G, C, Ts, n=4000):
    """Worst-case margins, sensitivity peak and closed-loop pole radius."""
    w = np.logspace(-2, np.log10(np.pi / Ts), n)
    z = np.exp(1j * w * Ts)
    L = np.polyval(C[0], z) * np.polyval(G[0], z) / (np.polyval(C[1], z) * np.polyval(G[1], z))
    gain, phase, lw = np.log(np.abs(L)), np.degrees(np.unwrap(np.angle(L))), np.log(w)

    PM, wc = np.inf, np.nan
    for i in np.nonzero((gain[:-1] >= 0) & (gain[1:] < 0))[0]:
        f = gain[i] / (gain[i] - gain[i + 1])
        pm = (phase[i] + f * (phase[i + 1] - phase[i]) + 180) % 360
        pm -= 360 * (pm > 180)
        if pm < PM:
            PM, wc = pm, np.exp(lw[i] + f * (lw[i + 1] - lw[i]))

    GM = np.inf
    turn = np.floor((phase + 180) / 360)
    for i in np.nonzero(turn[:-1] != turn[1:])[0]:
        f = (360 * max(turn[i], turn[i + 1]) - 180 - phase[i]) / (phase[i + 1] - phase[i])
        GM = min(GM, -20 * (gain[i] + f * (gain[i + 1] - gain[i])) / np.log(10))

    delay = np.radians(PM) / wc if np.isfinite(wc) else np.inf
    return Margins(PM, GM, np.max(np.abs(1 / (1 + L))), wc, delay, _radius(G, C))


def _radius(G, C):
    return np.max(np.abs(np.roots(np.polyadd(np.convolve(C[1], G[1]), np.convolve(C[0], G[0])))))


def margins(model, gains, Ts):
    return analyse(discretise(model, Ts), controller_tf(gains, Ts), Ts)


def perturbed(m: Model):
    return [replace(m, wn=m.wn * a, zeta=m.zeta * b, L=m.L * c, K=m.K * d) for a, b, c, d in PERTURBED]


def noise_std(arm, G, C):
    """Command std caused by angle noise and quantisation through C/(1 + CG)."""
    z = np.exp(1j * np.linspace(1e-5, np.pi, 2001))
    c = np.polyval(C[0], z) / np.polyval(C[1], z)
    g = np.polyval(G[0], z) / np.polyval(G[1], z)
    power = np.abs(c / (1 + c * g)) ** 2
    dw = (np.pi - 1e-5) / 2000
    return np.sqrt(arm.sigma**2 + arm.qy**2 / 12) * np.sqrt(np.sum((power[1:] + power[:-1]) / 2) * dw / np.pi)


def simc_pi(m1: Model, Ts):
    """Initial design: SIMC PI on the FOPDT model with tau_c = theta."""
    theta = m1.L + Ts / 2
    Kc = m1.tau / (m1.K * 2 * theta)
    return Gains(Kc, Kc / min(m1.tau, 8 * theta))


def largest_ki(model, Ts, Tf, Kd):
    """Largest Ki on the grid that meets the margins on the nominal and perturbed models."""
    G = discretise(model, Ts)
    Gr = [discretise(m, Ts) for m in perturbed(model)]
    z = np.exp(1j * np.logspace(-2, np.log10(np.pi / Ts), 600) * Ts)
    a = Tf / (Tf + Ts)
    F = (1 - a) * z / (z - a)
    resp = [np.polyval(n, z) / np.polyval(d, z) for n, d in [G] + Gr]
    limit = [MS_MAX] + [MS_ROBUST] * len(Gr)
    best = None
    for Kp in KP_GRID:
        C = F * (Kp + KI_GRID[:, None] * Ts / (z - 1) + Kd * (z - 1) / (Ts * z))
        ok = np.all([np.max(np.abs(1 / (1 + C * g)), axis=1) <= m for g, m in zip(resp, limit)], axis=0)
        for Ki in KI_GRID[ok][::-1]:
            if best and Ki <= best.Ki:
                break
            g = Gains(Kp, Ki, Kd, Tf)
            c = controller_tf(g, Ts)
            r = analyse(G, c, Ts, n=1500)
            if r.radius < 1 and r.PM >= PM_MIN and all(_radius(p, c) < 1 for p in Gr):
                best = g
                break
    return best


def constrained_pid(arm, m2: Model):
    """Final design: sweep Kd, keep the largest Ki inside the noise budget."""
    G, best = discretise(m2, arm.Ts), None
    for Kd in KD_GRID:
        g = largest_ki(m2, arm.Ts, arm.Ts, Kd)
        if g and noise_std(arm, G, controller_tf(g, arm.Ts)) <= NOISE_BUDGET and (best is None or g.Ki > best.Ki):
            best = g
    return best
