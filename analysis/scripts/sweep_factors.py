"""One-factor-at-a-time sweep behind the conclusions document (2026-12-19).

Baseline: straight-in entry passing 50 m from the core, wrong-way turn when the
reading exceeds 1 m/s, 180 s, moderate turbulence, ILEC SN10 Filtered, Reichmann
default, 24 seeds per case. Each case changes one factor. Writes medians and
quartiles of the altitude gained to results/factor_sweep*.json.

Speed model (argument, model.md 4.2):
  dyn (default)  glider ls1f_360kg_dyn: kappa 0.5, airspeed response 3 s -> factor_sweep.json
  cl             glider ls1f_360kg: instantaneous constant CL (the 2026-12-19 study
                 before the speed dynamics; quasi-static reference)  -> factor_sweep_cl.json
  v              constant airspeed at the 45 deg constant-CL value (quasi-static reference) -> factor_sweep_v.json

Run from analysis/: python scripts/sweep_factors.py [dyn|cl|v]  (about 2-3 min each)
"""
import copy, json, sys, time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from thermalcore import Config, load
from thermalcore.metrics import summarise
from thermalcore.params import derive_glider
from thermalcore.sim import centring_run

SEEDS = 24
DUR = 180.0
ENTRY = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
SPEED = sys.argv[1] if len(sys.argv) > 1 else "dyn"
if SPEED == "dyn":
    gl = load("glider", "ls1f_360kg_dyn")
elif SPEED == "cl":
    gl = load("glider", "ls1f_360kg")
elif SPEED == "v":
    _g = load("glider", "ls1f_360kg")
    gl = dict(_g, speed_mode="constant_v", airspeed_kmh=derive_glider(_g)["v_ref"] * 3.6)
else:
    raise SystemExit("speed model must be dyn, cl or v")
TH = load("thermal", "mvp_gauss_ring")
TURB = load("turbulence", "moderate")
P = {k: load("pilot", k) for k in ("reichmann_default", "reichmann_asymmetric", "level_surge",
                                    "combined", "tighten_stay", "reichmann_feel")}
V = {k: load("vario", k) for k in ("ideal", "larus", "ilec_sn10_filtered", "lxnav_s8x", "winter_5stvm5")}
BASE_V = V["ilec_sn10_filtered"]


def vmod(base=None, **kw):
    v = copy.deepcopy(base or BASE_V)
    v.update(kw)
    return v


def pmod(base="reichmann_default", **kw):
    p = copy.deepcopy(P[base])
    p.update(kw)
    return p


def run(group, cases, entry=ENTRY, turb=None, thermal=None, duration=DUR, d0=60.0):
    t0 = time.time()
    cfgs, pilots = [], []
    for c in cases:
        th = c.get("thermal", thermal or TH)
        tu = c.get("turb", turb or TURB)
        for s in range(1, SEEDS + 1):
            cfgs.append(Config(th, c.get("glider", gl), tu, c["vario"], seed=s))
            pilots.append(c["pilot"])
    res = centring_run(cfgs, pilots, dt=1 / 60, duration=duration, d0=d0, entry=entry)
    sm = summarise(res, None if entry else d0)
    gain = res.h[-1] - res.h[0]
    out = []
    for i, c in enumerate(cases):
        sl = slice(i * SEEDS, (i + 1) * SEEDS)
        tt = sm["t_target"][sl]
        ok = np.isfinite(tt)
        g = gain[sl]
        out.append(dict(group=group, label=c["label"], **{k: v for k, v in c.items() if k in ("x", "series")},
                        gain_med=float(np.median(g)), gain_q25=float(np.percentile(g, 25)),
                        gain_q75=float(np.percentile(g, 75)),
                        centred=int(ok.sum()), t_centre_med=float(np.median(tt[ok])) if ok.any() else None,
                        t_entry_med=float(np.nanmedian(res.t_entry[sl])) if entry else None,
                        d_tail_med=float(np.nanmedian(sm["d_tail"][sl]))))
    print(f"{group}: {len(cases)} cases, {time.time() - t0:.0f} s", file=sys.stderr)
    return out


R = []
INSTR = [("LARUS", V["larus"]), ("SN10 1 s", V["ilec_sn10_filtered"]),
         ("LXNAV 2 s", V["lxnav_s8x"]), ("Winter 3 s", V["winter_5stvm5"])]
TECH = [("Reichmann", "reichmann_default"), ("Reichmann asimétrico", "reichmann_asymmetric"),
        ("Solo nivel", "level_surge"), ("Combinada", "combined"), ("Cierre único", "tighten_stay")]

# A. technique x instrument (+ perfect instrument + oracle)
cases = []
for tl, pk in TECH:
    for il, v in [("Ideal", V["ideal"])] + INSTR:
        cases.append(dict(label=f"{tl} | {il}", series=tl, x=il, vario=v, pilot=P[pk]))
cases.append(dict(label="Oráculo (lee el aire real)", series="Oráculo", x="-", vario=V["ideal"],
                  pilot=pmod(uses="truth")))
R += run("A_technique", cases)

# B. seat of the pants: ignore / add / feel as the main cue
cases = []
for il, v in INSTR[1:]:
    cases.append(dict(label=f"Solo vario | {il}", series="Solo vario", x=il, vario=v, pilot=P["reichmann_default"]))
    cases.append(dict(label=f"Vario + asiento | {il}", series="Vario + asiento", x=il, vario=v, pilot=P["reichmann_feel"]))
    cases.append(dict(label=f"Asiento principal | {il}", series="Asiento principal", x=il, vario=v,
                      pilot=pmod("reichmann_feel", gain_rad_per_ms2=0.1, feel_gain_rad_per_ms2=0.4)))
    cases.append(dict(label=f"Solo asiento | {il}", series="Solo asiento", x=il, vario=v,
                      pilot=pmod("reichmann_feel", gain_rad_per_ms2=0.0, feel_gain_rad_per_ms2=0.4)))
for thr in (0.0, 0.05, 0.1, 0.2, 0.3):
    cases.append(dict(label=f"Umbral asiento {thr} | Winter 3 s", series="Umbral asiento", x=thr,
                      vario=V["winter_5stvm5"], pilot=pmod("reichmann_feel", feel_threshold_ms2=thr)))
R += run("B_feel", cases)

# C. pure delay vs lag (phase at the turn frequency), Reichmann and combined
cases = []
for pl, pk in (("Reichmann", "reichmann_default"), ("Combinada", "combined")):
    for tau in (0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0):
        cases.append(dict(label=f"{pl} | lag {tau}", series=f"{pl} · lag", x=tau,
                          vario=vmod(tau_s=tau, dead_time_s=0.0), pilot=P[pk]))
    for td in (0.5, 1.0, 1.5, 2.0, 3.0):
        cases.append(dict(label=f"{pl} | retardo {td}", series=f"{pl} · retardo", x=td,
                          vario=vmod(tau_s=0.0, dead_time_s=td), pilot=P[pk]))
R += run("C_delay_lag", cases)

# D. precision: noise x lag, sampling, resolution
cases = []
for noise in (0.0, 0.1, 0.3, 1.0, 3.0):
    for tau in (0.0, 0.5, 1.0, 2.0, 3.0):
        cases.append(dict(label=f"ruido {noise} | lag {tau}", series=f"ruido {noise}", x=tau,
                          vario=vmod(noise_sigma_ms=noise, tau_s=tau), pilot=P["reichmann_default"]))
for hz in (1, 2, 5, 20, 60):
    cases.append(dict(label=f"muestreo {hz} Hz", series="muestreo", x=hz, vario=vmod(sample_rate_hz=hz),
                      pilot=P["reichmann_default"]))
for q in (0.0, 0.1, 0.2, 0.5, 1.0):
    cases.append(dict(label=f"resolución {q}", series="resolución", x=q, vario=vmod(quantization_ms=q),
                      pilot=P["reichmann_default"]))
R += run("D_precision", cases)

# E. accuracy: bias and scale, Reichmann and one-shot tighten (absolute threshold)
cases = []
tight_abs = pmod("tighten_stay")
tight_abs["tighten"] = dict(tight_abs["tighten"], reference="absolute", threshold_ms=2.0)
for pl, p in (("Reichmann", P["reichmann_default"]), ("Cierre único (relativo)", P["tighten_stay"]),
              ("Cierre único (absoluto 2 m/s)", tight_abs)):
    for b in (-1.0, -0.5, 0.0, 0.5, 1.0):
        cases.append(dict(label=f"{pl} | sesgo {b}", series=f"{pl} · sesgo", x=b, vario=vmod(bias_ms=b), pilot=p))
    for s in (-0.3, -0.15, 0.15, 0.3):
        cases.append(dict(label=f"{pl} | escala {s}", series=f"{pl} · escala", x=s, vario=vmod(scale_error=s), pilot=p))
R += run("E_accuracy", cases)

# F. TE compensation and gusts
cases = []
for k in (0.0, 0.5, 0.8, 0.9, 1.0, 1.1, 1.2):
    cases.append(dict(label=f"TE {k}", series="TE", x=k, vario=vmod(te_compensation=k), pilot=P["reichmann_default"]))
R += run("F_te", cases)
for U in (-0.5, 0.0, 0.5, 1.0):
    th = dict(TH, radial_flow_ms=U)
    cases = []
    for gr in (0.0, 0.5, 1.0):
        for il, v in (("SN10 1 s", V["ilec_sn10_filtered"]), ("Winter 3 s", V["winter_5stvm5"])):
            cases.append(dict(label=f"radial {U} | rechazo {gr} | {il}", series=f"{il} · rechazo {gr}", x=U,
                              vario=vmod(v, gust_rejection=gr), pilot=P["reichmann_default"], thermal=th))
    R += run(f"F_gust_U{U}", cases)


# G. checks: no turbulence for asymmetric/tighten; TE loop vs pilot gain
NONE = load("turbulence", "none")
cases = []
for tl, pk in TECH:
    for il, v in INSTR[1:]:
        cases.append(dict(label=f"sin turb. | {tl} | {il}", series=tl, x=il, vario=v, pilot=P[pk], turb=NONE))
R += run("G_no_turb", cases)
cases = []
for kr in (0.15, 0.3, 0.45):
    for k in (0.8, 0.9, 1.0):
        cases.append(dict(label=f"k Reichmann {kr} | TE {k}", series=f"k {kr}", x=k,
                          vario=vmod(te_compensation=k), pilot=pmod(gain_rad_per_ms2=kr)))
R += run("G_te_gain", cases)


cases = []
for td in (0.6, 1.1, 2.1):
    cases.append(dict(label=f"SN10 + retardo {td}", series="retardo", x=td, vario=vmod(dead_time_s=td), pilot=P["reichmann_default"]))
cases.append(dict(label="SN10 + ruido 1 sin filtro", series="ruido", x=1, vario=vmod(noise_sigma_ms=1.0, tau_s=0.0), pilot=P["reichmann_default"]))
cases.append(dict(label="SN10 + ruido 3 con filtro 1 s", series="ruido", x=3, vario=vmod(noise_sigma_ms=3.0), pilot=P["reichmann_default"]))
R += run("H_tornado", cases)
NAR = load("thermal", "narrow_strong")
cases = []
for tl, pk in TECH:
    for il, v in INSTR[1:]:
        cases.append(dict(label=f"estrecha | {tl} | {il}", series=tl, x=il, vario=v, pilot=P[pk], thermal=NAR))
R += run("I_narrow", cases, entry=dict(ENTRY, miss_m=30.0))
cases = []
for tl, pk in TECH:
    for il, v in INSTR[1:]:
        cases.append(dict(label=f"girando d0 60 | {tl} | {il}", series=tl, x=il, vario=v, pilot=P[pk]))
R += run("J_circling", cases, entry=None, duration=120.0)
# K. real instruments, same pilot (Reichmann and combined)
REAL = ["larus", "ilec_sb8_1s", "ilec_sn10_filtered", "winter_5stvm5_s", "lxnav_s8x", "borgelt_b800",
        "cambridge_302", "winter_5stvm5", "ilec_sb8_3s", "ilec_sn10_extra_slow", "xcvario"]
cases = []
for pl, pk in (("Reichmann", "reichmann_default"), ("Combinada", "combined")):
    for vid in REAL:
        cases.append(dict(label=f"{pl} | {vid}", series=pl, x=vid, vario=load("vario", vid), pilot=P[pk]))
R += run("K_real", cases)
TH_IN = dict(TH, radial_flow_ms=-0.5); TH_OUT = dict(TH, radial_flow_ms=0.5)
rp = P["reichmann_default"]
C = [
 ("ref", "Referencia", vmod(), rp, None),
 ("lag", "Lag de 1 a 2 s", vmod(tau_s=2.0), rp, None),
 ("lag", "Lag de 1 a 3 s", vmod(tau_s=3.0), rp, None),
 ("lag", "Retardo puro +0.5 s", vmod(dead_time_s=0.6), rp, None),
 ("lag", "Retardo puro +1 s", vmod(dead_time_s=1.1), rp, None),
 ("prec", "Ruido 3 m/s por muestra (con el filtro de 1 s)", vmod(noise_sigma_ms=3.0), rp, None),
 ("prec", "Ruido 1 m/s por muestra, sin filtro", vmod(noise_sigma_ms=1.0, tau_s=0.0), rp, None),
 ("prec", "Muestreo a 2 Hz", vmod(sample_rate_hz=2), rp, None),
 ("prec", "Resolución 0.5 m/s", vmod(quantization_ms=0.5), rp, None),
 ("acc", "Sesgo +0.5 m/s", vmod(bias_ms=0.5), rp, None),
 ("acc", "Sesgo −0.5 m/s", vmod(bias_ms=-0.5), rp, None),
 ("acc", "Error de escala −15 %", vmod(scale_error=-0.15), rp, None),
 ("acc", "Error de escala +15 %", vmod(scale_error=0.15), rp, None),
 ("te", "Compensación TE al 80 %", vmod(te_compensation=0.8), rp, None),
 ("te", "Compensación TE al 90 %", vmod(te_compensation=0.9), rp, None),
 ("te", "Compensación TE al 110 %", vmod(te_compensation=1.1), rp, None),
 ("te", "Flujo radial 0.5 m/s hacia fuera", vmod(), rp, TH_OUT),
 ("te", "Ídem con rechazo total de ráfagas", vmod(gust_rejection=1.0), rp, TH_OUT),
 ("te", "Flujo radial 0.5 m/s hacia dentro", vmod(), rp, TH_IN),
 ("pil", "Sensación de asiento (umbral 0.1 m/s²)", vmod(), P["reichmann_feel"], None),
 ("pil", "Técnica combinada", vmod(), P["combined"], None),
 ("pil", "Abrir poco, cerrar mucho", vmod(), P["reichmann_asymmetric"], None),
]
cases = [dict(label=l, series=g, x=i, vario=v, pilot=p, **({"thermal": th} if th else {})) for i, (g, l, v, p, th) in enumerate(C)]
if SPEED == "dyn":
    # the speed model's own assumptions, on the same reference
    for l, kw in (("Velocidad: κ 0.5 → 1 (sigue al CL)", dict(speed_coupling=1.0)),
                  ("Velocidad: κ 0.5 → 0 (constante)", dict(speed_coupling=0.0)),
                  ("Velocidad: respuesta 3 → 1.5 s", dict(speed_response_tau_s=1.5)),
                  ("Velocidad: respuesta 3 → 6 s", dict(speed_response_tau_s=6.0)),
                  ("Velocidad: respuesta instantánea", dict(speed_response_tau_s=0.0))):
        cases.append(dict(label=l, series="spd", x=len(cases), vario=vmod(), pilot=rp, glider=dict(gl, **kw)))
R += run("tornado", cases)

out = Path(__file__).resolve().parents[1] / "results" / ("factor_sweep.json" if SPEED == "dyn" else f"factor_sweep_{SPEED}.json")
json.dump(R, open(out, "w"), indent=1, ensure_ascii=False)
print(f"wrote {out} ({len(R)} cases)", file=sys.stderr)
