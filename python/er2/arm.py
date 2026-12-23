"""Virtual Dexter ER2: parameters, servo dynamics, noise and forward kinematics."""
from dataclasses import dataclass, field, replace

import numpy as np

JOINTS = ["J1 Base", "J2 Shoulder", "J3 Elbow", "J4 Wrist pitch", "J5 Wrist roll"]


def _array(values):
    return field(default_factory=lambda: np.array(values, dtype=float))


@dataclass
class Arm:
    """Angles in deg, time in s. See simulation/lib/er2_params.m."""

    h: float = 0.001
    Ts: float = 0.020
    wnl: np.ndarray = _array([300, 280, 300, 330, 360])
    band: np.ndarray = _array([12, 12, 12, 10, 10])
    taum: np.ndarray = _array([0.060, 0.070, 0.050, 0.030, 0.020])
    deadband: float = 0.25
    delay: float = 0.030
    qu: float = 0.1
    qy: float = 0.2
    sigma: float = 0.15
    umin: np.ndarray = _array([-90, -80, -90, -90, -90])
    umax: np.ndarray = _array([90, 80, 90, 90, 90])
    rate: np.ndarray = _array([120, 90, 120, 150, 180])
    Gf: np.ndarray = _array([[0, 0, 0], [0.10, 0.08, 0.05], [0, 0.08, 0.05], [0, 0, 0.06], [0, 0, 0]])
    Gp: np.ndarray = _array([[0, 0, 0], [0.067, 0.060, 0.040], [0, 0.060, 0.040], [0, 0, 0.080], [0, 0, 0]])
    S: np.ndarray = _array([[0, 1, 0, 0, 0], [0, 1, 1, 0, 0], [0, 1, 1, 1, 0]])
    Kc: np.ndarray = _array(
        [[0, 0, 0, 0, 0], [0, 0, -0.06, 0, 0], [0, -0.12, 0, 0, 0], [0, 0, -0.08, 0, 0.05], [0, 0, 0, 0.05, 0]]
    )
    link: np.ndarray = _array([0.10, 0.20, 0.18, 0.12])

    def with_changes(self, **changes):
        return replace(self, **changes)

    def rates(self, th, om, ud, load):
        es = ud - th
        dz = np.maximum(es - self.deadband, 0) + np.minimum(es + self.deadband, 0)
        duty = np.clip(dz / self.band, -1, 1)
        gravity = (self.wnl[:, None] * self.Gf) @ np.sin(np.radians(self.S @ th))
        return om, (self.wnl * duty - om + gravity + self.Kc @ om + load) / self.taum

    def step(self, th, om, ud, load):
        """One RK4 step of length h."""
        h = self.h
        k1t, k1o = self.rates(th, om, ud, load)
        k2t, k2o = self.rates(th + 0.5 * h * k1t, om + 0.5 * h * k1o, ud, load)
        k3t, k3o = self.rates(th + 0.5 * h * k2t, om + 0.5 * h * k2o, ud, load)
        k4t, k4o = self.rates(th + h * k3t, om + h * k3o, ud, load)
        return th + h / 6 * (k1t + 2 * k2t + 2 * k3t + k4t), om + h / 6 * (k1o + 2 * k2o + 2 * k3o + k4o)

    def joints_xyz(self, q):
        """Positions (m) of base, shoulder, elbow, wrist and tool tip for one pose q."""
        d1, *a = self.link
        elev = np.radians(np.cumsum(q[1:4]))
        r = np.concatenate([[0, 0], np.cumsum(a * np.sin(elev))])
        z = np.concatenate([[0, d1], d1 + np.cumsum(a * np.cos(elev))])
        base = np.radians(q[0])
        return np.column_stack([r * np.cos(base), r * np.sin(base), z])

    def tip(self, q):
        """Tool-tip positions (m) for an n x 5 array of poses."""
        d1, a2, a3, a4 = self.link
        e = np.radians(np.cumsum(q[:, 1:4], axis=1))
        r = a2 * np.sin(e[:, 0]) + a3 * np.sin(e[:, 1]) + a4 * np.sin(e[:, 2])
        z = d1 + a2 * np.cos(e[:, 0]) + a3 * np.cos(e[:, 1]) + a4 * np.cos(e[:, 2])
        base = np.radians(q[:, 0])
        return np.column_stack([r * np.cos(base), r * np.sin(base), z])


def round_half_away(x):
    """MATLAB-style rounding (numpy rounds halves to even)."""
    return np.sign(x) * np.floor(np.abs(x) + 0.5)


def gaussian(seed, n):
    """Same LCG + Box-Muller sequence as er2_lcg_randn.m."""
    m = 2**32
    s, z = seed % m, np.zeros(n + 1)
    for i in range(0, n, 2):
        s = (1664525 * s + 1013904223) % m
        u1 = (s + 1) / (m + 1)
        s = (1664525 * s + 1013904223) % m
        u2 = (s + 1) / (m + 1)
        r = np.sqrt(-2 * np.log(u1))
        z[i], z[i + 1] = r * np.cos(2 * np.pi * u2), r * np.sin(2 * np.pi * u2)
    return z[:n]
