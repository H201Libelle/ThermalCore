"""Pablo's narrow-thermal switch technique against Reichmann, combined and one-shot tighten (2026-12-20).

Very narrow thermal (very_narrow: 6.5 m/s, sigma 45 m), conservative straight-in
entry (wrong-way turn, miss 50 m), 240 s, LS1-f with the study speed dynamics
(ls1f_360kg_dyn), moderate and rough turbulence, ILEC SN10 / LXNAV S8x / Winter,
24 seeds per case. The metric is the energy-height gain h + V^2/2g, because the
switch ends the run flying faster. Also reported: roll-ins, time in the tight
phase, mean bank and climb over the last 120 s. Writes results/switch_narrow.json
(centring-theory.md section 19).

Run from analysis/: python scripts/sweep_switch.py  (about 1-3 min)
"""
import copy, json, math, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from thermalcore import Config, load  # noqa: E402
from thermalcore.metrics import summarise  # noqa: E402
from thermalcore.sim import centring_run  # noqa: E402

SEEDS = 24
DUR = 240.0
G0 = 9.80665
ENTRY = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
OUT = Path(__file__).resolve().parents[1] / "results" / "switch_narrow.json"

gl = load("glider", "ls1f_360kg_dyn")
TH = load("thermal", "very_narrow")
P = {k: load("pilot", k) for k in ("reichmann_default", "combined", "tighten_stay", "switch_tight",
                                    "switch_tight_seat", "switch_tight_level")}
INSTR = [("SN10 1 s", load("vario", "ilec_sn10_filtered")), ("LXNAV 2 s", load("vario", "lxnav_s8x")),
         ("Winter 3 s", load("vario", "winter_5stvm5"))]


def sw(base="switch_tight", **kw):
    p = copy.deepcopy(P[base])
    p["switch"].update(kw)
    return p


def lag_s(v, omega=0.37):
    """Time equivalent of the vario's phase lag at the 45 deg turn frequency."""
    return (math.atan(omega * v["tau_s"]) + omega * v["dead_time_s"]) / omega


TECH = [
    ("Reichmann 45 deg", lambda v: P["reichmann_default"]),
    ("combined 45 deg", lambda v: P["combined"]),
    ("Reichmann at 55 deg from the start", lambda v: dict(P["reichmann_default"], bank_nominal_deg=55)),
    ("one-shot tighten 55 deg", lambda v: P["tighten_stay"]),
    ("switch 60 deg +10 km/h", lambda v: P["switch_tight"]),
    ("switch 55 deg +5 km/h", lambda v: sw(tight_bank_deg=55, tight_speed_kmh=5)),
    ("switch 60 deg, no extra speed", lambda v: sw(tight_speed_kmh=0)),
    ("switch 60 +10, peak from the seat", lambda v: P["switch_tight_seat"]),
    ("switch 60 +10, anticipating the vario lag", lambda v: sw(anticipation_s=1.5 + lag_s(v))),
    ("switch 60 +10, no anticipation", lambda v: sw(anticipation_s=0.0)),
    ("switch 60 +10, level trigger", lambda v: P["switch_tight_level"]),
]


def run(turb_id):
    turb = load("turbulence", turb_id)
    cfgs, pilots, labels = [], [], []
    for tl, make in TECH:
        for il, v in INSTR:
            labels.append((tl, il))
            p = make(v)
            for s in range(1, SEEDS + 1):
                cfgs.append(Config(TH, gl, turb, v, seed=s))
                pilots.append(p)
    t0 = time.time()
    res = centring_run(cfgs, pilots, dt=1 / 60, duration=DUR, entry=ENTRY)
    sm = summarise(res, None)
    he = res.h + res.v ** 2 / (2 * G0)
    gain = he[-1] - he[0]
    k0 = int(round(120 / res.dt_record))
    bank_late = np.degrees(np.abs(res.phi[k0:]).mean(axis=0))
    climb_late = (he[-1] - he[k0]) / (res.t[-1] - res.t[k0])
    rows = []
    for i, (tl, il) in enumerate(labels):
        sl = slice(i * SEEDS, (i + 1) * SEEDS)
        tt = sm["t_target"][sl]
        tf = res.t_first_rollin[sl]
        rows.append(dict(technique=tl, instrument=il,
                         gain_med=float(np.median(gain[sl])), gain_q25=float(np.percentile(gain[sl], 25)),
                         gain_q75=float(np.percentile(gain[sl], 75)), centred=int(np.isfinite(tt).sum()),
                         d_tail_med=float(np.nanmedian(sm["d_tail"][sl])),
                         rollins_med=float(np.median(res.n_rollins[sl])), t_tight_med=float(np.median(res.t_tight[sl])),
                         t_first_rollin_med=float(np.nanmedian(tf)) if np.isfinite(tf).any() else None,
                         bank_late_med=float(np.median(bank_late[sl])), climb_late_med=float(np.median(climb_late[sl]))))
    print(f"{turb_id}: {len(cfgs)} flights, {time.time() - t0:.0f} s", file=sys.stderr)
    return rows


def main():
    out = {"thermal": TH["id"], "glider": gl["id"], "duration_s": DUR, "seeds": SEEDS, "entry": ENTRY,
           "metric": "energy height h + V^2/2g gained, m", "results": {t: run(t) for t in ("moderate", "rough")}}
    OUT.write_text(json.dumps(out, indent=1) + "\n")
    for r in out["results"]["moderate"]:
        print(f"{r['technique']:44s} {r['instrument']:11s} {r['gain_med']:6.0f}")


if __name__ == "__main__":
    main()
