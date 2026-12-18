"""Analyse one sandbox flight log (key E in the game).

    python analysis/scripts/analyse_flight.py thermalcore_<vario>_seed<seed>.json [--png out.png]

Prints the centring metrics, the exact-replay check (v2 logs) and a first
fit of the Reichmann pilot model to the human's bank-vs-needle behaviour.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from thermalcore import flightlog  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--png", help="write a figure (track + offset) to this path")
    args = ap.parse_args()

    log = flightlog.load(args.log)
    s = flightlog.summarise(log)
    print(f"seed {s['seed']}  vario {s['vario']}  turbulence {s['turbulence']}  log v{log.get('version', 1)}")
    print(f"gain {s['gain_m']:+.0f} m in {s['duration_s']:.0f} s  ->  {s['climb_ms']:+.2f} m/s "
          f"= {s['climb_ratio']:.2f} of a centred 45 deg circle ({s['w_centred_ms']:.2f} m/s)")
    print(f"circling {100 * s['circling_fraction']:.0f} % of the time, mean bank {s['mean_bank_circling_deg']:.0f} deg")
    print(f"time to <20 m offset: {s['t_target_s']:.0f} s   offset over last 30 s: {s['d_tail_m']:.1f} m")
    if log.get("version", 1) >= 2:
        r = flightlog.replay(log)
        worst = max(r.max_sample_error.values())
        print(f"exact replay: largest difference from the logged samples {worst:.1e} "
              f"(the samples are rounded to 3-4 decimals)")
    f = flightlog.fit_reichmann(log)
    print(f"Reichmann fit: |bank| = {f['phi0_deg']:.0f} deg - ({f['k_rad_per_ms2']:.2f} rad/(m/s^2)) * "
          f"d(vario)/dt delayed {f['delay_s']:.1f} s   R^2 = {f['r2']:.2f} (n = {f['n']})")

    if args.png:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        x, y = flightlog.column(log, "x_m"), flightlog.column(log, "y_m")
        th = log["params"]["thermal"]
        fig, (a1, a2) = plt.subplots(1, 2, figsize=(11, 4.6), dpi=140)
        a1.plot(x, y, color="#257de0", lw=1.2, label="ground track")
        a1.plot(s["cx"], s["cy"], ".", color="#f47230", ms=2, label="circle centre")
        a1.plot(*th["centre_m"], "x", color="#191919", ms=10, mew=2, label="thermal core")
        a1.set_aspect("equal")
        a1.set_xlabel("x east (m)")
        a1.set_ylabel("y north (m)")
        a1.legend(frameon=False, fontsize=8)
        a2.plot(s["t"], s["dbar"], color="#f47230", lw=2)
        a2.set_xlabel("t (s)")
        a2.set_ylabel("turn-averaged circle offset (m)")
        for ax in (a1, a2):
            ax.grid(True, color="#e6e6e6")
            for sp in ("top", "right"):
                ax.spines[sp].set_visible(False)
        fig.suptitle(f"seed {s['seed']} · {s['vario']} · {s['turbulence']} · climb ratio {s['climb_ratio']:.2f}",
                     fontsize=10, x=0.01, ha="left")
        fig.tight_layout()
        fig.savefig(args.png)
        print(f"figure: {args.png}")


if __name__ == "__main__":
    main()
