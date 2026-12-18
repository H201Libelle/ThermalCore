"""Frozen turbulence sweep: does a spatially fixed lift pattern limit centring, and does lag matter?

    python analysis/scripts/sweep_frozen.py [--seeds 24] [--out analysis/results]

Theory (thermalcore.analytic.frozen_offset): the pilot settles where the
field's first harmonic round the circle cancels the thermal's, so the residual
offset is Rayleigh-distributed with a median set by sigma, L, R and G, and
independent of the instrument lag. Writes sweep_frozen.csv, fig4 and
summary_frozen.md.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from thermalcore import Config, analytic, derive_glider, load  # noqa: E402
from thermalcore.metrics import turn_average  # noqa: E402
from thermalcore.model import make_field, field_w, thermal_profile  # noqa: E402
from thermalcore.sim import centring_run  # noqa: E402

TAUS = [0.0, 0.5, 1.0, 1.5, 2.0, 3.0]
DEAD = [0.0, 0.5]
FIELDS = [(0.0, 40.0), (0.3, 25.0), (0.3, 40.0), (0.3, 80.0), (0.6, 25.0), (0.6, 40.0), (0.6, 80.0)]
D0 = 30.0
DT = 1 / 60
DURATION = 240.0
TAIL = 60.0


def turbulence(sigma, length):
    t = load("turbulence", "frozen_light")
    t.update(id=f"field_s{sigma}_L{length}", field_sigma_ms=sigma, field_length_m=length, path_sigma_ms=0.1)
    return t


def vario(tau, td):
    v = load("vario", "ideal")
    v.update(id=f"tau{tau}_td{td}", tau_s=tau, dead_time_s=td, sample_rate_hz=20)
    return v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=24)
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "results"))
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    th, gl = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg")
    pilot = load("pilot", "reichmann_default")

    cases, configs = [], []
    for sigma, length in FIELDS:
        tu = turbulence(sigma, length)
        for td in DEAD:
            for tau in TAUS:
                v = vario(tau, td)
                for s in range(1, args.seeds + 1):
                    cases.append(dict(field_sigma=sigma, field_L=length, Td=td, tau=tau, seed=s))
                    configs.append(Config(th, gl, tu, v, seed=s))
    t0 = time.time()
    res = centring_run(configs, [pilot] * len(configs), dt=DT, duration=DURATION, d0=D0)
    print(f"{len(configs)} flights in {time.time() - t0:.1f} s")

    dbar = turn_average(res.d, res.dt_record, res.turn_period)
    tail = res.t >= res.t[-1] - TAIL
    i_tail = np.argmax(tail)
    climb_tail = (res.h[-1] - res.h[i_tail]) / (res.t[-1] - res.t[i_tail])

    # reference: the same field, circle centred exactly on the true core
    p = analytic.turn(derive_glider(gl), pilot["bank_nominal_deg"] * math.pi / 180)
    ang = np.linspace(0, 2 * math.pi, 360, endpoint=False)
    rows = []
    for i, c in enumerate(cases):
        cfg = configs[i]
        f = make_field(cfg.turbulence, cfg.seed)
        xs, ys = p["R"] * np.sin(ang), p["R"] * np.cos(ang)
        w_core = float(thermal_profile(th, p["R"])) + float(np.mean(field_w(f, xs, ys)))
        sink = float(thermal_profile(th, p["R"])) - res.w_centred[i]
        rows.append({**c, "d_tail": float(np.nanmean(dbar[tail, i])),
                     "climb_tail": float(climb_tail[i]),
                     "climb_core_circle": w_core - sink,
                     "climb_gain_vs_core": float(climb_tail[i] - (w_core - sink))})
    with open(out / "sweep_frozen.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()), lineterminator="\n")
        w.writeheader()
        w.writerows(rows)

    theory = {}
    for sigma, length in FIELDS:
        theory[(sigma, length)] = analytic.frozen_offset(th, gl, turbulence(sigma, length), pilot)
    figure(out, rows, theory)
    summary(out, rows, theory, len(configs), args.seeds)


SERIES = ["#257de0", "#f47230", "#00b894"]
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"


def figure(out, rows, theory):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    lengths = sorted({L for s, L in FIELDS if s > 0})
    fig, axes = plt.subplots(1, len(lengths), figsize=(11.5, 3.9), dpi=150, sharey=True)
    for a_i, (ax, L) in enumerate(zip(axes, lengths)):
        ax.grid(True, color=GRID, lw=0.8)
        ax.set_axisbelow(True)
        for sp in ("top", "right"):
            ax.spines[sp].set_visible(False)
        ax.tick_params(colors=INK2, labelsize=9)
        series = [(0.0, 40.0, "no frozen field"), (0.3, L, "σ = 0.3 m/s"), (0.6, L, "σ = 0.6 m/s")]
        for j, (s, LL, label) in enumerate(series):
            med = [np.median([r["d_tail"] for r in rows if r["field_sigma"] == s and r["field_L"] == LL
                              and r["Td"] == 0.0 and r["tau"] == tau]) for tau in TAUS]
            ax.plot(TAUS, med, color=SERIES[j], lw=2, marker="o", ms=5, label=label)
            if s > 0:
                th_med = theory[(s, LL)]["offset_median"]
                ax.axhline(th_med, color=SERIES[j], lw=1.2, ls="--")
        ax.set_title(f"field correlation length L = {L:g} m", fontsize=9, color=INK)
        ax.set_xlabel("vario τ (s), no dead time")
        if a_i == 0:
            ax.set_ylabel("residual offset, median of seeds (m)")
    axes[-1].legend(frameon=False, fontsize=8, loc="lower left", bbox_to_anchor=(0.02, 0.1))
    fig.suptitle("Frozen turbulence: simulated residual offset (lines) vs first-harmonic theory (dashed)",
                 fontsize=10, x=0.01, ha="left", color=INK)
    fig.tight_layout()
    fig.savefig(out / "fig4_frozen_offset.png")
    plt.close(fig)


def summary(out, rows, theory, n, seeds):
    def med(key, **sel):
        v = [r[key] for r in rows if all(r[k] == x for k, x in sel.items())]
        return float(np.median(v))

    lines = ["# Frozen turbulence: first results", "",
             f"{n} flights ({seeds} seeds per case), {DURATION:g} s each, start circling at 45° with the centre "
             f"{D0:g} m off; metrics over the last {TAIL:g} s. Path turbulence 0.1 m/s on top of the frozen field.",
             "Generated by `analysis/scripts/sweep_frozen.py`.", "",
             "## Residual offset (m): simulation median vs theory median",
             "", "| σ (m/s) | L (m) | theory | " + " | ".join(f"τ={t:g}" for t in TAUS) + " | Td=0.5, τ=1 |",
             "|---|---|---|" + "---|" * len(TAUS) + "---|"]
    for s, L in FIELDS:
        th = f"{theory[(s, L)]['offset_median']:.1f}" if s > 0 else "—"
        cells = [f"{med('d_tail', field_sigma=s, field_L=L, Td=0.0, tau=t):.1f}" for t in TAUS]
        lines.append(f"| {s:g} | {L:g} | {th} | " + " | ".join(cells) +
                     f" | {med('d_tail', field_sigma=s, field_L=L, Td=0.5, tau=1.0):.1f} |")
    lines += ["", "## Climb in the last 60 s minus climb of a circle centred on the true core (m/s)", "",
              "Positive: the pilot's apparent core is better than the true one.", "",
              "| σ (m/s) | L (m) | " + " | ".join(f"τ={t:g}" for t in TAUS) + " |",
              "|---|---|" + "---|" * len(TAUS)]
    for s, L in FIELDS:
        cells = [f"{med('climb_gain_vs_core', field_sigma=s, field_L=L, Td=0.0, tau=t):+.3f}" for t in TAUS]
        lines.append(f"| {s:g} | {L:g} | " + " | ".join(cells) + " |")
    (out / "summary_frozen.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
