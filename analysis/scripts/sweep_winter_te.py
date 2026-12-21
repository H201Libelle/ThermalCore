"""Winter 5 StVM 5 on a TE probe versus on plain static (2026-12-19).

Two scenarios: the conservative straight-in entry (wrong-way turn, 180 s) and a
circling start 60 m from the core (120 s). Three speed models (model.md 4.2): the
study default ls1f_360kg_dyn (kappa 0.5, airspeed response 3 s) and two quasi-static references,
instantaneous constant CL (speed follows the bank at once) and constant airspeed
at the 45 deg value.
Pilot airspeed-hold error given as the band a pilot quotes for one turn,
+-0 (theoretical only), 2.5, 5, 10, 15, 20 km/h (Pablo, 2026-12-20: +-5 is very
good control, 5-10 normal, 15-20 clumsy). The band is taken as +-2 sigma of a
Gauss-Markov process with 3 s correlation, so sigma_V = band / 2. The ILEC SN10
(TE) is the fast-vario reference. Four techniques, 24 seeds per case, moderate
turbulence. Metric: energy-height gain h + V^2/2g, so that the airspeed left at
the end does not count as height. Writes medians, quartiles, centred count, time
to centre, tail offset and bank standard deviation to results/winter_te.json.

Run from analysis/: python scripts/sweep_winter_te.py  (about 3 min)
"""
import json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from thermalcore import Config, load
from thermalcore.metrics import summarise
from thermalcore.model import derive_glider
from thermalcore.sim import centring_run

SEEDS = 24
ENTRY = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
gl = load("glider", "ls1f_360kg")
TH = load("thermal", "mvp_gauss_ring")
TURB = load("turbulence", "moderate")
VARIOS = (("compensado", load("vario", "winter_5stvm5")),
          ("sin compensar", load("vario", "winter_5stvm5_static")),
          ("SN10 (TE)", load("vario", "ilec_sn10_filtered")))
SPEED_BANDS_KMH = (0.0, 2.5, 5.0, 10.0, 15.0, 20.0)       # +- band in one turn; sigma_V = band / 2
G0 = 9.80665
V45_KMH = derive_glider(gl)["v_ref"] * 3.6                # constant-CL airspeed at 45 deg
LAWS = (("Dinámica (κ 0.5, 3 s)", load("glider", "ls1f_360kg_dyn")),
        ("CL constante instantáneo", gl),
        ("Velocidad constante", dict(gl, speed_mode="constant_v", airspeed_kmh=V45_KMH)))
TECH = (("Reichmann", load("pilot", "reichmann_default")),
        ("Combinada", load("pilot", "combined")),
        ("Reichmann + asiento", load("pilot", "reichmann_feel")),
        ("Solo nivel", load("pilot", "level_surge")))


def main():
    out = []
    for scen, entry, dur in (("entrada", ENTRY, 180.0), ("girando", None, 120.0)):
        cases = []
        for law, g in LAWS:
            for band in SPEED_BANDS_KMH:
                sv = band / 2.0
                gg = dict(g, speed_error_sigma_kmh=sv, speed_error_tau_s=3.0)
                for vn, v in VARIOS:
                    for tn, p in TECH:
                        cases.append((dict(scenario=scen, speed_law=law, speed_band_kmh=band, speed_error_kmh=sv,
                                           vario=vn, technique=tn), gg, v, p))
        t0 = time.time()
        cfgs, pil = [], []
        for _, gg, v, p in cases:
            for s in range(1, SEEDS + 1):
                cfgs.append(Config(TH, gg, TURB, v, seed=s))
                pil.append(p)
        res = centring_run(cfgs, pil, dt=1 / 60, duration=dur, d0=60.0, entry=entry)
        sm = summarise(res, None if entry else 60.0)
        e = res.h + res.v ** 2 / (2 * G0)
        gain = e[-1] - e[0]
        late = res.t > 60
        for i, (meta, *_) in enumerate(cases):
            sl = slice(i * SEEDS, (i + 1) * SEEDS)
            tt = sm["t_target"][sl]
            ok = np.isfinite(tt)
            out.append(dict(meta,
                            gain_m=round(float(np.median(gain[sl])), 1),
                            q25_m=round(float(np.percentile(gain[sl], 25)), 1),
                            q75_m=round(float(np.percentile(gain[sl], 75)), 1),
                            centred=int(ok.sum()), seeds=SEEDS,
                            t_centre_s=round(float(np.median(tt[ok])), 1) if ok.any() else None,
                            d_tail_m=round(float(np.nanmedian(sm["d_tail"][sl])), 1),
                            bank_sd_deg=round(float(np.median(np.std(res.phi[late][:, sl], axis=0))) * 180 / np.pi, 1)))
        print(f"{scen}: {len(cases)} cases, {time.time() - t0:.0f} s", file=sys.stderr)
    path = Path(__file__).resolve().parents[1] / "results" / "winter_te.json"
    path.write_text(json.dumps(out, indent=1, ensure_ascii=False) + "\n")
    for r in out:
        tc = f"{r['t_centre_s']:.0f}" if r["t_centre_s"] is not None else "-"
        print(f"{r['scenario']:8s} {r['speed_law']:20s} +-{r['speed_band_kmh']:4.1f} {r['vario']:14s} "
              f"{r['technique']:20s} {r['gain_m']:6.0f} [{r['q25_m']:5.0f},{r['q75_m']:5.0f}] "
              f"centred {r['centred']:2d} t {tc:>4} d_tail {r['d_tail_m']:4.0f} bank_sd {r['bank_sd_deg']:4.1f}")


if __name__ == "__main__":
    main()
