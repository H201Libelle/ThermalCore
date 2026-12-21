"""Realistic thermals (model.md 3.2, centring-theory.md section 20): amorphous, evolving, wind.

Conservative straight-in entry (wrong-way turn, miss 50 m from the thermal's
flux centre, lead 300 m, turn at 1 m/s), 180 s, LS1-f with the study speed
dynamics (ls1f_360kg_dyn), moderate turbulence, 12 seeds per case. Metric:
energy-height gain h + V^2/2g (m). Reference: the best fixed 45 deg circle
(analytic.best_circle) flown for the whole run; for an evolving thermal, the
best circle at each moment (an oracle that never lags).

  A  shape:   round core vs 6 amorphous shapes (4 lobes, same lift flux)
  B  evolve:  the same shapes changing slowly (period 240 s, wander 0.3 sigma, strength +-30 %)
  C  wind:    0 / 4 / 8 m/s, the thermal drifting at half the wind (dU 0 / 2 / 4 m/s through it),
              wind ahead / behind / from the core's side / from the other side, wide and narrow thermals
  D  column:  sensitivity of C to the column size and edge sharpness (assumptions)

Run from analysis/: python scripts/sweep_realistic.py  (about 3 min)
Writes analysis/results/realistic_thermals.json.
"""
import json, math, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from thermalcore import Config, analytic, load  # noqa: E402
from thermalcore.metrics import summarise  # noqa: E402
from thermalcore.params import DEG, derive_glider  # noqa: E402
from thermalcore.sim import centring_run  # noqa: E402

SEEDS = 12
DUR = 180.0
G0 = 9.80665
ENTRY = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
OUT = Path(__file__).resolve().parents[1] / "results" / "realistic_thermals.json"

GL = load("glider", "ls1f_360kg_dyn")
TURB = load("turbulence", "moderate")
INSTR = {"SN10 1 s": load("vario", "ilec_sn10_filtered"), "LXNAV 2 s": load("vario", "lxnav_s8x"),
         "Winter 3 s": load("vario", "winter_5stvm5"), "LARUS inercial": load("vario", "larus")}
TECH = {"Reichmann": load("pilot", "reichmann_default"), "combinada": load("pilot", "combined"),
        "Reichmann + asiento": load("pilot", "reichmann_feel")}
SHAPES = [1, 2, 3, 4, 5, 6]
EVOLVE = {"evolve_period_s": 240.0, "evolve_wander": 0.3, "evolve_strength": 0.3}


def turn_r():
    gd = derive_glider(GL)
    return analytic.turn(gd, 45 * DEG)


def run(th, instr, tech, wind_relative=None):
    """All instrument x technique combinations for one thermal; returns {(instr, tech): stats}."""
    keys = [(i, t) for i in instr for t in tech]
    cfgs, pilots = [], []
    for i, t in keys:
        for s in range(1, SEEDS + 1):
            cfgs.append(Config(th, GL, TURB, INSTR[i], seed=s))
            pilots.append(TECH[t])
    res = centring_run(cfgs, pilots, dt=1 / 60, duration=DUR, entry=ENTRY, wind_relative=wind_relative)
    e = res.h + res.v ** 2 / (2 * G0)
    gain = e[-1] - e[0]
    k = res.t >= DUR - 60.0
    d_end = np.hypot(np.nanmean(res.cx[k], 0), np.nanmean(res.cy[k], 0))
    out = {}
    for j, key in enumerate(keys):
        sl = slice(j * SEEDS, (j + 1) * SEEDS)
        g = gain[sl]
        out[key] = {"gain_m": float(np.median(g)), "q1": float(np.percentile(g, 25)), "q3": float(np.percentile(g, 75)),
                    "d_end_m": float(np.median(d_end[sl])), "lost": int(np.sum(d_end[sl] > 150.0)),
                    "t_entry_s": float(np.nanmedian(res.t_entry[sl]))}
    return out


def oracle(th, evolving=False):
    """Best 45 deg circle climb (m/s): fixed at t = 0, or tracked instant by instant."""
    ts = turn_r()
    sink = analytic._sink_of_phi(derive_glider(GL), 45 * DEG)
    times = np.arange(0.0, DUR + 1, 20.0) if evolving else [0.0]
    w = [analytic.best_circle(th, ts["R"], t)[2] for t in times]
    return float(np.mean(w)) - sink


def pack(d):
    return [dict(instr=i, tech=t, **v) for (i, t), v in d.items()]


def main():
    t0 = time.time()
    base = load("thermal", "mvp_gauss_ring")
    narrow = load("thermal", "narrow_strong")
    out = {"meta": {"seeds": SEEDS, "duration_s": DUR, "entry": ENTRY, "glider": GL["id"], "turbulence": TURB["id"],
                    "R_m": turn_r()["R"], "metric": "energy height gain h + V^2/2g, median over seeds"}}
    three = ["SN10 1 s", "LXNAV 2 s", "Winter 3 s"]
    techs = list(TECH)
    # A + B: shape and evolution
    rows = []
    for name, th, evo in [("redonda", base, False)] + [(f"amorfa {s}", dict(base, shape={"lobes": 4, "seed": s}), False)
                                                       for s in SHAPES] \
            + [(f"amorfa {s} evoluciona", dict(base, shape=dict({"lobes": 4, "seed": s}, **EVOLVE)), True) for s in SHAPES]:
        r = run(th, three, techs)
        ref = oracle(th, evo)
        rows += [dict(thermal=name, evolving=evo, best_circle_climb_ms=ref, **x) for x in pack(r)]
        print(f"{name:22s} best circle {ref:.2f} m/s ->", {k: round(v['gain_m']) for k, v in r.items() if k[1] == 'Reichmann'},
              f"{time.time() - t0:.0f} s", flush=True)
    out["shape"] = rows
    # C: wind
    rows = []
    four = three + ["LARUS inercial"]
    for tname, th0 in (("ancha", base), ("estrecha", narrow)):
        for U in (0.0, 4.0, 8.0):
            for rel in (["head"] if U == 0 else ["head", "tail", "core_side", "far_side"]):
                th = th0 if U == 0 else dict(th0, wind={"speed_ms": U, "from_deg": 0.0, "drift_fraction": 0.5})
                r = run(th, four, ["Reichmann", "combinada"], wind_relative=rel)
                rows += [dict(thermal=tname, wind_ms=U, d_u_ms=0.5 * U, direction=rel, **x) for x in pack(r)]
                print(f"wind {tname} {U} {rel:9s}", {k[0]: round(v['gain_m']) for k, v in r.items() if k[1] == 'Reichmann'},
                      f"{time.time() - t0:.0f} s", flush=True)
    out["wind"] = rows
    # D: column assumptions (narrow thermal, 8 m/s, wind ahead)
    rows = []
    for scale in (1.5, 2.0, 3.0):
        for edge in (2.0, 4.0):
            th = dict(narrow, wind={"speed_ms": 8.0, "from_deg": 0.0, "drift_fraction": 0.5,
                                    "column_scale": scale, "edge_exponent": edge})
            r = run(th, ["SN10 1 s", "LARUS inercial"], ["Reichmann"], wind_relative="head")
            rows += [dict(column_scale=scale, edge_exponent=edge, **x) for x in pack(r)]
            print(f"column {scale} edge {edge}", {k[0]: round(v['gain_m']) for k, v in r.items()}, flush=True)
    out["column"] = rows
    OUT.write_text(json.dumps(out, indent=1) + "\n", encoding="utf-8")
    print("written", OUT, f"{time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
