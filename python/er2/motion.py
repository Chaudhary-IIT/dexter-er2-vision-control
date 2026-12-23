"""Quintic references and the validation scenarios S1 to S4."""
from dataclasses import dataclass, field

import numpy as np

TARGET = np.array([60.0, 40, -50, 45, 75])
LOAD = np.array([-0.15, -0.20, -0.15, -0.10, -0.10])  # of stall torque


@dataclass
class Scenario:
    name: str
    kt: np.ndarray
    kq: np.ndarray
    seed: int
    t_move: tuple
    load_steps: list = field(default_factory=list)  # (t_on, fraction)
    payload: tuple = None  # (t_grasp, t_drop)

    @property
    def Tend(self):
        return self.kt[-1]


def quintic(kt, kq, t):
    """Position, velocity and acceleration of the rest-to-rest path through the knots."""
    zero = np.zeros(kq.shape[1])
    k = np.searchsorted(kt, t, side="right") - 1
    if k < 0:
        return kq[0], zero, zero
    if k >= len(kt) - 1:
        return kq[-1], zero, zero
    T = kt[k + 1] - kt[k]
    s, dq = (t - kt[k]) / T, kq[k + 1] - kq[k]
    return (
        kq[k] + dq * (10 * s**3 - 15 * s**4 + 6 * s**5),
        dq / T * (30 * s**2 - 60 * s**3 + 30 * s**4),
        dq / T**2 * (60 * s - 180 * s**2 + 120 * s**3),
    )


def move_time(dq, rate, fraction=0.6):
    """Shortest time (0.1 s grid, at least 0.8 s) with peak speed below fraction*rate."""
    T = np.max(1.875 * np.abs(dq) / (fraction * rate))
    return max(np.ceil(T * 10 - 1e-9) / 10, 0.8)


def single_joint(arm, i):
    on = np.arange(5) == i
    return _point_to_point(arm, f"S1_J{i + 1}", TARGET * on, LOAD * on, 2000 + i)


def all_joints(arm):
    return _point_to_point(arm, "S2", TARGET, LOAD, 3000)


def _point_to_point(arm, name, dq, load, seed):
    t1 = 0.5 + move_time(dq, arm.rate)
    kq = np.vstack([np.zeros((2, 5)), dq, dq])
    return Scenario(name, np.array([0, 0.5, t1, 8.0]), kq, seed, (0.5, t1), load_steps=[(5.0, load)])


def pick_and_place(arm):
    path = np.array(
        [
            [0, 0, 0, 0, 0],
            [-40, 30, 35, 45, 0],
            [-40, 45, 30, 40, 0],
            [-40, 45, 30, 40, 0],
            [-40, 30, 35, 45, 0],
            [50, 30, 35, 45, 60],
            [50, 45, 30, 40, 60],
            [50, 45, 30, 40, 60],
            [0, 0, 0, 0, 0],
        ],
        dtype=float,
    )
    kt = [0, 0.5]
    for dq in np.diff(path, axis=0):
        kt.append(kt[-1] + (move_time(dq, arm.rate) if dq.any() else 0.5))
    t_move = (0.5, kt[-1])
    payload = (kt[3], kt[8])
    kt = np.array(kt + [np.ceil(kt[-1] + 1.5)])
    return Scenario("S3", kt, np.vstack([path[:1], path, path[-1:]]), 4000, t_move, payload=payload)


def raw_steps():
    dq = np.array([40.0, 30, -30, 40, 50])
    kq = np.vstack([np.zeros((2, 5)), dq, dq])
    return Scenario("S4", np.array([0, 0.5, 0.5, 4.0]), kq, 5000, (0.5, 0.5))
