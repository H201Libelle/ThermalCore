"""First lag sweep: tau x dead time x sensor noise x turbulence, Reichmann pilot.

    python analysis/scripts/sweep_lag.py [--seeds 12] [--out analysis/results]

Writes sweep_lag.csv, theory_vs_sim.csv, three PNG figures and summary.md.
Every flight starts already circling at 45 deg with its circle centre 60 m
from the core (bearing and phase from the seed), so the runs measure centring,
not thermal search.
"""
from __future__ import annotations

import argparse
import copy
import csv
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from thermalcore import Config, load  # noqa: E402
from thermalcore import analytic  # noqa: E402
from thermalcore.metrics import summarise  # noqa: E402
from thermalcore.sim import centring_run  # noqa: E402

TAUS = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0]
DEAD = [0.0, 0.5, 1.0]
NOISE = [0.0, 0.3, 1.0, 3.0]
TURB = ["none", "moderate"]
D0 = 60.0
DT = 1 / 60
DURATION = 120.0


def vario(tau, td, noise):
    v = load("vario", "ideal")
    v.update(id=f"sweep_tau{tau}_td{td}_n{noise}", tau_s=tau, dead_time_s=td, noise_sigma_ms=noise,
             sample_rate_hz=20)
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=12)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "results"))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    th = load("thermal", "mvp_gauss_ring")
    gl = load("glider", "ls1f_360kg")
    pilot = load("pilot", "reichmann_default")
    oracle = dict(pilot, uses="truth")

    cases, configs, pilots = [], [], []
    for turb in TURB:
        tu = load("turbulence", turb)
        for noise in NOISE:
            for td in DEAD:
                for tau in TAUS:
                    v = vario(tau, td, noise)
                    for s in range(1, args.seeds + 1):
                        cases.append(dict(turbulence=turb, noise=noise, Td=td, tau=tau, seed=s, pilot="vario"))
                        configs.append(Config(th, gl, tu, v, seed=s))
                        pilots.append(pilot)
            # oracle: perceives the true TE climb (no instrument at all)
            for s in range(1, args.seeds + 1):
                cases.append(dict(turbulence=turb, noise=noise, Td=np.nan, tau=np.nan, seed=s, pilot="truth"))
                configs.append(Config(th, gl, tu, vario(0.0, 0.0, noise), seed=s))
                pilots.append(oracle)

    t0 = time.time()
    res = centring_run(configs, pilots, dt=DT, duration=DURATION, d0=D0)
    m = summarise(res, D0)
    print(f"{len(configs)} flights in {time.time() - t0:.1f} s")

    rows = []
    for i, c in enumerate(cases):
        rows.append({**c, **{k: float(v[i]) for k, v in m.items()}})
    keys = list(rows[0].keys())
    with open(out / "sweep_lag.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    # ---------------------------------------------------- theory vs simulation
    trows = []
    for td in DEAD:
        for tau in TAUS:
            p = analytic.predict(th, gl, vario(tau, td, 0.0), pilot, dt=DT)
            sel = [r for r in rows if r["turbulence"] == "none" and r["noise"] == 0.0 and r["pilot"] == "vario"
                   and r["Td"] == td and r["tau"] == tau]
            dec = np.array([r["decay_rate"] for r in sel])
            pre = np.array([r["precession"] for r in sel])
            trows.append(dict(Td=td, tau=tau, dpsi_deg=p["dpsi_deg"], gain=p["gain"],
                              decay_theory=p["decay_rate"], decay_sim=float(np.nanmedian(dec)) if np.isfinite(dec).any() else np.nan,
                              decay_sim_n=int(np.isfinite(dec).sum()),
                              precession_theory=-p["precession"],
                              precession_sim=float(np.nanmedian(pre)) if np.isfinite(pre).any() else np.nan,
                              climb_ratio_sim=float(np.median([r["climb_ratio"] for r in sel]))))
    po = analytic.predict(th, gl, vario(0, 0, 0), oracle, dt=DT)
    with open(out / "theory_vs_sim.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(trows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(trows)

    figures(out, rows, trows, po)
    write_summary(out, rows, trows, po, len(configs), args.seeds)


# ------------------------------------------------------------------ figures
SERIES = ["#257de0", "#f47230", "#00b894"]   # dataviz reference slots 1-3 (validated all-pairs, light)
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def _style(ax):
    ax.grid(True, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.tick_params(colors=INK2, labelsize=9)


def _med(rows, **sel):
    vals = [r for r in rows if all((r[k] == v) or (isinstance(v, float) and np.isnan(v) and np.isnan(r[k]))
                                   for k, v in sel.items())]
    return vals


def figures(out, rows, trows, po):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update({"font.size": 10, "text.color": INK, "axes.labelcolor": INK2})

    # 1. theory vs simulation
    fig, ax = plt.subplots(figsize=(7.2, 4.4), dpi=150)
    _style(ax)
    for j, td in enumerate(DEAD):
        tr = [t for t in trows if t["Td"] == td]
        x = [t["tau"] for t in tr]
        ax.plot(x, [t["decay_theory"] for t in tr], color=SERIES[j], lw=2)
        ax.plot(x, [t["decay_sim"] for t in tr], "o", color=SERIES[j], ms=7, mec="white", mew=1.5,
                label=f"Td = {td:g} s")
        ax.annotate(f"Td = {td:g} s", (x[-1], tr[-1]["decay_theory"]), xytext=(6, 0), textcoords="offset points",
                    va="center", fontsize=9, color=INK)
    ax.axhline(0, color="#999999", lw=1)
    ax.set_xlabel("Vario first-order time constant τ (s)")
    ax.set_ylabel("Offset decay rate σ (1/s)")
    ax.set_title("Centring rate: first-harmonic theory (lines) vs simulation (dots, median of seeds)",
                 fontsize=10, loc="left", color=INK)
    ax.text(0.0, -0.2, "No turbulence, no sensor noise. Missing dots: the offset never fell to 0.3·d0 in 120 s.",
            transform=ax.transAxes, fontsize=8, color=INK2)
    ax.set_xlim(-0.1, 4.7)
    ax.legend(frameon=False, fontsize=9, loc="upper right")
    fig.tight_layout()
    fig.savefig(out / "fig1_theory_vs_sim.png")
    plt.close(fig)

    # 2. & 3. climb ratio and residual offset, small multiples by noise, moderate turbulence
    for fname, key, ylab, title in (
        ("fig2_climb_ratio.png", "climb_ratio", "Mean climb / centred climb",
         "Climb efficiency over a 120 s centring run (moderate turbulence)"),
        ("fig3_residual_offset.png", "d_tail", "Turn-averaged offset, last 30 s (m)",
         "Residual offset of the circle from the core (moderate turbulence)"),
    ):
        fig, axes = plt.subplots(1, len(NOISE), figsize=(12.5, 3.9), dpi=150, sharey=True)
        for a_i, (ax, noise) in enumerate(zip(axes, NOISE)):
            _style(ax)
            for j, td in enumerate(DEAD):
                med, lo, hi = [], [], []
                for tau in TAUS:
                    v = np.array([r[key] for r in rows if r["turbulence"] == "moderate" and r["noise"] == noise
                                  and r["pilot"] == "vario" and r["Td"] == td and r["tau"] == tau])
                    med.append(np.median(v))
                    lo.append(np.percentile(v, 25))
                    hi.append(np.percentile(v, 75))
                ax.fill_between(TAUS, lo, hi, color=SERIES[j], alpha=0.12, lw=0)
                ax.plot(TAUS, med, color=SERIES[j], lw=2, marker="o", ms=5, label=f"Td = {td:g} s")
            orc = np.array([r[key] for r in rows if r["turbulence"] == "moderate" and r["noise"] == noise
                            and r["pilot"] == "truth"])
            ax.axhline(np.median(orc), color="#666666", lw=1.2, ls="--")
            ax.text(TAUS[-1], np.median(orc), "pilot reads true climb", fontsize=8, color=INK2,
                    ha="right", va="bottom")
            ax.set_title(f"sensor noise σ = {noise:g} m/s @ 20 Hz", fontsize=9, color=INK)
            ax.set_xlabel("τ (s)")
            if a_i == 0:
                ax.set_ylabel(ylab)
        axes[0].legend(frameon=False, fontsize=8, loc="best")
        fig.suptitle(title + " — median and interquartile band of seeds", fontsize=10, x=0.01, ha="left", color=INK)
        fig.tight_layout()
        fig.savefig(out / fname)
        plt.close(fig)


def write_summary(out, rows, trows, po, n_flights, seeds):
    def med(**sel):
        v = [r for r in rows if all(r[k] == val for k, val in sel.items())]
        return np.median([r["climb_ratio"] for r in v]), np.median([r["d_tail"] for r in v])

    lines = ["# Lag sweep: first results", "",
             f"{n_flights} simulated flights ({seeds} seeds per case), dt = {DT:.4f} s, {DURATION:g} s each, "
             f"start already circling at 45° with the circle centre {D0:g} m from the core.",
             "Generated by `analysis/scripts/sweep_lag.py`; numbers below are medians over seeds.", "",
             "## Theory vs simulation (no turbulence, no noise)", "",
             "| Td (s) | τ (s) | Δψ theory (°) | σ theory (1/s) | σ sim (1/s) | precession theory / sim (rad/s) | climb ratio sim |",
             "|---|---|---|---|---|---|---|"]
    for t in trows:
        lines.append(f"| {t['Td']:g} | {t['tau']:g} | {t['dpsi_deg']:.0f} | {t['decay_theory']:.4f} | "
                     f"{t['decay_sim']:.4f} | {t['precession_theory']:.4f} / {t['precession_sim']:.4f} | "
                     f"{t['climb_ratio_sim']:.2f} |")
    lines += ["", f"Oracle pilot (reads the true TE climb): Δψ = {po['dpsi_deg']:.0f}°, "
                  f"σ = {po['decay_rate']:.4f} 1/s.", "",
              "Precession sign: bearing of the circle centre seen from the core, clockwise positive; "
              "the pilot turns right (clockwise), so negative means against the turn.", "",
              "## Climb ratio / residual offset (m), moderate turbulence", "",
              "| noise σ (m/s) | Td (s) | " + " | ".join(f"τ={t:g}" for t in TAUS) + " |",
              "|---|---|" + "---|" * len(TAUS)]
    for noise in NOISE:
        for td in DEAD:
            cells = []
            for tau in TAUS:
                c, d = med(turbulence="moderate", noise=noise, Td=td, tau=tau, pilot="vario")
                cells.append(f"{c:.2f} / {d:.0f}")
            lines.append(f"| {noise:g} | {td:g} | " + " | ".join(cells) + " |")
    (out / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
