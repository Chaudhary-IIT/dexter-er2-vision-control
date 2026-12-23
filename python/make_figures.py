"""Draw the README figures from the committed data and the simulation.

    python make_figures.py            all still figures
    python make_figures.py --gif      also the animated pick-and-place run (slow)
"""
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from er2 import design, identify, motion, simulate
from er2.arm import JOINTS, Arm
from er2.lab import LAB, RESULTS, closed_loop, fopdt, step_metrics, table

OUT = RESULTS.parent / "docs" / "images"
BLUE, ORANGE = "#257de0", "#f47230"
FIVE = [BLUE, ORANGE, "#00b894", "#f2a600", "#ee7fac"]
INK, MUTED, GRID = "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({
    "figure.dpi": 100, "savefig.dpi": 200, "savefig.facecolor": "white", "font.size": 10,
    "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED, "ytick.color": MUTED,
    "axes.edgecolor": GRID, "axes.spines.top": False, "axes.spines.right": False,
    "axes.titlesize": 10.5, "axes.titleweight": "bold", "axes.titlelocation": "left",
    "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID, "grid.linewidth": 0.8,
    "lines.linewidth": 2, "lines.solid_capstyle": "round", "legend.frameon": False,
    "xtick.major.size": 0, "ytick.major.size": 0,
})


def save(fig, name):
    fig.savefig(OUT / name, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    print("wrote", name)


def bars(ax, labels, values, points=None, highlight=None, unit="mm", label_x=None):
    y = np.arange(len(labels))[::-1]
    colors = [BLUE if highlight is None or i in highlight else "#b9c4d0" for i in range(len(labels))]
    ax.barh(y, values, height=0.5, color=colors)
    top = np.array(values, dtype=float)
    if points is not None:
        for yi, p in zip(y, points):
            ax.scatter(p, np.full(len(p), yi), s=26, color=INK, edgecolor="white", linewidth=1, zorder=3)
        top = np.array([max(v, max(p)) for v, p in zip(values, points)])
    for yi, v, t in zip(y, values, top):
        ax.annotate(f"{v:.1f} {unit}", (label_x or t, yi), xytext=(8, 0), textcoords="offset points", va="center", weight="bold")
    ax.set_yticks(y, labels, color=INK)
    ax.set_xlim(0, top.max() * 1.18)
    ax.grid(axis="y", visible=False)


def accuracy():
    five = table(LAB / "tasks" / "five_points_miss_mm.csv")
    free = table(LAB / "tasks" / "untaught_spots_miss_mm.csv")
    fig, (a, b) = plt.subplots(2, 1, figsize=(8.4, 4.3), height_ratios=[4, 2], sharex=True, layout="constrained")
    runs = [five[k] for k in ("open_loop", "camera_pid", "learned_run1", "learned_run2")]
    labels = ["Servos only (open loop)", "Camera PID", "+ learned correction, 1st run", "+ learned correction, 2nd run"]
    bars(a, labels, [r.mean() for r in runs], runs, highlight=[3], label_x=28.5)
    a.set_title("Five marked targets: fingertip miss measured with a ruler (dots: single targets)")
    a.text(28.5, 3.62, "  mean", color=MUTED, va="center")
    a.set_ylim(-0.5, 3.8)
    runs = [free["miss_mm"][free["base_approach"] == k] for k in ("direct", "one_sided")]
    bars(b, ["Correction map", "+ one-sided base approach"], [r.mean() for r in runs], runs, highlight=[1], label_x=28.5)
    b.set_title("Spots the arm was never taught")
    b.set_xlabel("miss (mm)")
    b.set_xlim(0, 33)
    save(fig, "accuracy.png")


def shoulder_steps():
    runs = [("shoulder_steps_open_loop", "Servo only"), ("shoulder_steps_final_v1", "PI + feedforward (v1)"),
            ("shoulder_steps_final_v2", "+ integrator freeze (v2)")]
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.3), sharey=True, layout="constrained")
    for ax, (name, title) in zip(axes, runs):
        log, m = closed_loop(name), step_metrics(closed_loop(name))
        t = log["t_s"]
        ax.plot(t, log["ref_shoulder_deg"], color=MUTED, lw=1.5, ls=(0, (4, 3)), label="reference")
        ax.plot(t, log["angle_shoulder_deg"], color=BLUE, label="measured")
        ax.set_title(f"{title}\n", pad=2)
        ax.text(0, 1.03, f"overshoot {m['overshoot']:.1f}°, steady error {m['steady_error']:.2f}°",
                transform=ax.transAxes, color=MUTED)
        ax.set_xlabel("time (s)")
    axes[0].set_ylabel("shoulder angle (deg)")
    axes[2].legend(loc="upper right", fontsize=9)
    save(fig, "shoulder_steps.png")


def step_identification():
    g = table(LAB / "models_and_gains.csv")
    fig, axes = plt.subplots(1, 3, figsize=(11, 3.1), sharey=True, layout="constrained")
    for i, (ax, joint) in enumerate(zip(axes, ["shoulder", "elbow", "wrist"])):
        log, ev = (table(LAB / "step_tests" / f"{joint}{s}.csv") for s in ("", "_events"))
        ok = log["markers_ok"] == 1
        t, y = log["t_s"][ok], log["angle_deg"][ok]
        K, L, tau = g["K"][i], g["L_ms"][i] / 1e3, g["tau_ms"][i] / 1e3
        fit = fopdt(t, (ev["t_sent_s"], ev["command_deg"]), K, L, tau, 0)
        ax.scatter(t, y, s=5, color="#a9b4c0", label="camera", rasterized=True)
        ax.plot(t, fit + np.mean(y - fit), color=BLUE, label="first order + dead time")
        ax.set_title(f"{joint.capitalize()}\n", pad=2)
        ax.text(0, 1.03, f"K {K:.2f}, dead time {L * 1e3:.0f} ms, τ {tau * 1e3:.0f} ms, fit {g['fit_pct'][i]:.0f} %",
                transform=ax.transAxes, color=MUTED, fontsize=9)
        ax.set_xlabel("time (s)")
    axes[0].set_ylabel("angle from home (deg)")
    axes[0].legend(loc="lower left", fontsize=9, markerscale=2.5)
    save(fig, "step_identification.png")


def ablation():
    t = table(RESULTS / "simulation" / "T7_ablation.csv")
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 2.7), layout="constrained")
    rows = [("All provisions on", 0), ("Static feedforward only", 7), ("No integral action", 3), ("No feedforward", 6)]
    bars(a, [r[0] for r in rows], [t["S3_ee_rms_mm"][r[1]] for r in rows], highlight=[0])
    a.set_title("Pick-and-place path: tool-tip RMS error")
    a.set_xlabel("mm")
    rows = [("All provisions on", 0), ("No rate limit", 5), ("No anti-windup", 4)]
    bars(b, [r[0] for r in rows], [t["S4_mean_overshoot_pct"][r[1]] for r in rows], highlight=[0], unit="%")
    b.set_title("Raw step references: mean overshoot")
    b.set_xlabel("%")
    save(fig, "ablation.png")


def kd_tradeoff():
    t = table(RESULTS / "simulation" / "T3_kd_selection.csv")
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.4), layout="constrained")
    for joint, color in zip(JOINTS, FIVE):
        w = t["joint"] == joint
        kd, ki, noise = 1e3 * t["Kd"][w], t["Ki"][w], t["sigma_u_noise_deg"][w]
        pick = np.nonzero(t["within_budget"][w])[0][-1]
        for ax, y in ((a, ki), (b, noise)):
            ax.plot(kd, y, color=color, label=joint[3:])
            ax.scatter(kd[pick], y[pick], s=60, color=color, edgecolor="white", linewidth=1.5, zorder=3)
    b.axhline(design.NOISE_BUDGET, color=MUTED, lw=1.5, ls=(0, (4, 3)))
    b.text(15, 0.0485, "noise budget 0.05°", color=MUTED, ha="right", va="top")
    a.set_title("Largest integral gain inside the margins (1/s)")
    b.set_title("Command noise from the sensor (deg)")
    a.set_ylim(0, 13)
    a.legend(loc="upper left", ncols=3, fontsize=9)
    for ax in (a, b):
        ax.set_xlabel("derivative gain (ms)")
    save(fig, "kd_tradeoff.png")


def bode(arm, gains, models):
    w = np.logspace(-1, np.log10(np.pi / arm.Ts), 600)
    z = np.exp(1j * w * arm.Ts)
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.4), layout="constrained")
    for name, color, g, m in zip(JOINTS, FIVE, gains, models):
        (ng, dg), (nc, dc) = design.discretise(m, arm.Ts), design.controller_tf(g, arm.Ts)
        L = np.polyval(ng, z) * np.polyval(nc, z) / (np.polyval(dg, z) * np.polyval(dc, z))
        axes[0].semilogx(w, 20 * np.log10(np.abs(L)), color=color, label=name[3:])
        axes[1].semilogx(w, np.degrees(np.unwrap(np.angle(L))), color=color)
    axes[0].axhline(0, color=MUTED, lw=1)
    axes[1].axhline(-180, color=MUTED, lw=1)
    axes[0].set_ylim(-50, 40)
    axes[1].set_ylim(-450, -60)
    axes[0].set_title("Open loop, magnitude (dB)")
    axes[1].set_title("Open loop, phase (deg)")
    axes[0].legend(loc="lower left", fontsize=9)
    for ax in axes:
        ax.set_xlabel("frequency (rad/s)")
        ax.minorticks_off()
    save(fig, "bode.png")


def robustness():
    t = table(RESULTS / "simulation" / "T9_parameter_variation_S3.csv")
    labels = ["Nominal", "Heavier links (time constant +50 %)", "Weak supply (speed -30 %)", "Radio link (60 ms delay)",
              "Gravity +50 %", "Servo deadband doubled", "Joint coupling doubled", "Combined worst case"]
    fig, ax = plt.subplots(figsize=(8.4, 3.6), layout="constrained")
    bars(ax, labels, t["ee_rms_mm"], highlight=[0])
    ax.set_title("Tool-tip RMS error on the pick-and-place path, gains unchanged")
    ax.set_xlabel("mm")
    save(fig, "robustness.png")


def tracking(arm, final, initial):
    s2, s3 = motion.all_joints(arm), motion.pick_and_place(arm)
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 3.4), width_ratios=[1, 1.35], layout="constrained")
    y = np.arange(5)[::-1]
    for c, off, color, name in ((initial, 0.2, ORANGE, "SIMC PI"), (final, -0.2, BLUE, "final PID")):
        v = simulate.tracking_rms(s2, simulate.run(arm, c, s2))
        a.barh(y + off, v, height=0.34, color=color, label=name)
        for yi, x in zip(y + off, v):
            a.annotate(f"{x:.2f}", (x, yi), xytext=(5, 0), textcoords="offset points", va="center", fontsize=9)
    a.set_yticks(y, [j[3:] for j in JOINTS], color=INK)
    a.set_xlim(0, 1.2)
    a.grid(axis="y", visible=False)
    a.set_xlabel("RMS tracking error (deg)")
    a.set_title("All five joints moving together")
    a.set_ylim(-0.5, 5.3)
    a.legend(loc="upper right", ncols=2, fontsize=9)
    for c, color, name in ((initial, ORANGE, "SIMC PI"), (final, BLUE, "final PID")):
        out = simulate.run(arm, c, s3)
        err = simulate.tip_error(arm, out)
        b.plot(out["t"], err, color=color, label=f"{name}, RMS {simulate.rms(err):.1f} mm")
    b.set_ylim(0, 48)
    b.set_xlabel("time (s)")
    b.set_ylabel("tool-tip error (mm)")
    b.set_title("Pick-and-place path with a 100 g payload")
    b.legend(loc="upper right", ncols=2, fontsize=9)
    save(fig, "tracking.png")


def animation(arm, final, fps=15, speed=1.0):
    from io import BytesIO

    from PIL import Image

    sc = motion.pick_and_place(arm)
    out = simulate.run(arm, final, sc)
    err, tip = simulate.tip_error(arm, out), arm.tip(out["theta"])
    t = out["t"]
    fig = plt.figure(figsize=(4.8, 6.13), dpi=100)
    ax = fig.add_axes([-0.08, 0.27, 1.16, 0.74], projection="3d", computed_zorder=False)
    ex = fig.add_axes([0.13, 0.085, 0.82, 0.16])
    frames = []
    for now in np.arange(0, sc.Tend, speed / fps):
        k = min(int(round(now / arm.Ts)), len(t) - 1)
        carrying = sc.payload[0] <= t[k] < sc.payload[1]
        ax.clear()
        for r in (0.15, 0.30, 0.45):
            a = np.linspace(0, 2 * np.pi, 90)
            ax.plot(r * np.cos(a), r * np.sin(a), 0, color=GRID, lw=1, zorder=1)
        ax.plot(*tip[: k + 1].T, color=ORANGE, lw=1.4, zorder=2)
        p = arm.joints_xyz(out["theta"][k])
        ax.plot(*p.T, color="#3a4654", lw=7, solid_joinstyle="round", zorder=3)
        ax.scatter(*p[1:-1].T, s=80, color=BLUE, depthshade=False, zorder=4, edgecolor="white", linewidth=1.5)
        ax.scatter(*p[-1], s=150 if carrying else 55, marker="s" if carrying else "o", color=ORANGE,
                   depthshade=False, zorder=5, edgecolor="white", linewidth=1.5)
        ax.set(xlim=(-0.05, 0.4), ylim=(-0.32, 0.32), zlim=(0, 0.62))
        ax.set_box_aspect((0.45, 0.64, 0.62), zoom=1.25)
        ax.view_init(elev=18, azim=-80)
        ax.set_axis_off()
        ex.clear()
        ex.plot(t[: k + 1], err[: k + 1], color=BLUE)
        ex.set(xlim=(0, sc.Tend), ylim=(0, 25), xlabel="time (s)", yticks=(0, 10, 20))
        ex.set_title("tool-tip error (mm)" + ("  ·  carrying 100 g" if carrying else ""), fontsize=10, weight="normal")
        buf = BytesIO()
        fig.savefig(buf, dpi=75)
        frames.append(Image.open(buf).convert("RGB"))
    plt.close(fig)
    palette = frames[len(frames) // 2].quantize(128)
    frames = [f.quantize(palette=palette, dither=Image.Dither.NONE) for f in frames]
    frames[0].save(OUT.parent / "media" / "simulation.gif", save_all=True, append_images=frames[1:], duration=1000 // fps, loop=0)
    print("wrote simulation.gif")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    accuracy()
    shoulder_steps()
    step_identification()
    ablation()
    kd_tradeoff()
    robustness()

    arm = Arm()
    fits = [identify.fit_models(*identify.step_test(arm, i, 6.0, 1000 + i)) for i in range(5)]
    models = [f["M2"] for f in fits]
    gains = [design.constrained_pid(arm, m) for m in models]
    final = simulate.final_controller(arm, gains, models)
    initial = simulate.initial_controller([design.simc_pi(f["M1"], arm.Ts) for f in fits])
    bode(arm, gains, models)
    tracking(arm, final, initial)
    if "--gif" in sys.argv:
        animation(arm, final)
