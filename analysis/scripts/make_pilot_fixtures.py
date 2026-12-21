"""Reference runs of the pilot family for the JS port (web/test/pilots.test.js).

    python analysis/scripts/make_pilot_fixtures.py

Writes testdata/pilots/<case>.json: full parameters, the seeds, 1 s samples of
altitude, offset and bank from sim.centring_run, the tighten time, and the
first-harmonic prediction (analytic.predict_technique).
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from thermalcore import Config, analytic, load  # noqa: E402
from thermalcore.sim import centring_run  # noqa: E402

OUT = Path(__file__).resolve().parents[2] / "testdata" / "pilots"
SEEDS = [1, 2, 3]
DURATION = 60.0
DT = 1 / 60

CASES = [
    # name, pilot, vario, turbulence, pilot overrides[, thermal overrides[, vario overrides[, glider overrides]]]
    ("reichmann_mvp", "reichmann_default", "mvp_tau1p5", "none", {}),
    ("asymmetric_fast", "reichmann_asymmetric", "fast_digital", "moderate", {}),
    ("level_wait3", "level_surge", "ideal", "none", {"level_wait_s": 3.0}),
    ("combined_slow", "combined", "slow_tau3_td1", "moderate", {}),
    ("tighten_relative", "tighten_stay", "classic_needle", "frozen_light", {}),
    ("tighten_absolute", "tighten_stay", "fast_digital", "none",
     {"tighten": {"threshold_ms": 1.6, "reference": "absolute", "bank_deg": 52, "after_s": 5.0}}),
    ("radial_outflow", "reichmann_default", "fast_digital", "none", {}, {"radial_flow_ms": 0.8}),
    ("radial_inflow_rejecting", "reichmann_default", "fast_digital", "moderate", {}, {"radial_flow_ms": -0.6},
     {"gust_rejection": 0.8}),
    ("feel_slow_outflow", "reichmann_feel", "slow_tau3_td1", "moderate", {}, {"radial_flow_ms": 0.5}),
    ("two_pole", "reichmann_default", "two_pole_0p7", "none", {}),
    ("speed_error_static_winter", "reichmann_default", "winter_5stvm5_static", "moderate", {}, {}, {},
     {"speed_error_sigma_kmh": 3.0, "speed_error_tau_s": 3.0}),
    ("speed_dynamics_static_winter", "reichmann_default", "winter_5stvm5_static", "moderate", {}, {}, {},
     {"speed_coupling": 0.5, "speed_response_tau_s": 3.0, "speed_error_sigma_kmh": 2.0, "speed_error_tau_s": 3.0}),
]
# straight-in entries (sim.centring_run entry=...)
ENTRY = {
    "entry_away_winter": dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away"),
    "entry_toward_sn10": dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="toward"),
}
CASES += [
    ("entry_away_winter", "reichmann_default", "winter_5stvm5", "moderate", {}),
    ("entry_toward_sn10", "combined", "ilec_sn10_filtered", "none", {}),
]
# Pablo's switch technique (pilot "switch"), very narrow thermal, short memory so that every phase shows up
VERY_NARROW = {k: v for k, v in load("thermal", "very_narrow").items() if k not in ("id", "name", "notes")}
DYN = {"speed_coupling": 0.5, "speed_response_tau_s": 3.0}
SW = dict(load("pilot", "switch_tight")["switch"], after_turns=1.5, probe_turns=1)
ENTRY["switch_memory_entry_sn10"] = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
CASES += [
    ("switch_memory_entry_sn10", "switch_tight", "ilec_sn10_filtered", "moderate", {"switch": SW}, VERY_NARROW, {}, DYN),
    ("switch_seat_winter", "switch_tight_seat", "winter_5stvm5", "moderate",
     {"switch": dict(SW, source="seat", after_turns=1)}, VERY_NARROW),
    ("switch_level_lxnav", "switch_tight_level", "lxnav_s8x", "rough",
     {"switch": dict(SW, trigger="level", level_threshold_ms=0.8, after_turns=1, tight_speed_kmh=0)}, VERY_NARROW, {}, DYN),
]
DURATION_OF = {"switch_memory_entry_sn10": 150.0, "switch_seat_winter": 120.0, "switch_level_lxnav": 120.0}
# realistic thermals (model.md 3.2): amorphous lobes, slow evolution, wind round a soft column
SHAPE = {"lobes": 4, "seed": 3}
EVOLVE = {"lobes": 5, "seed": 7, "evolve_period_s": 120.0, "evolve_wander": 0.4, "evolve_strength": 0.4}
WIND = {"speed_ms": 6.0, "from_deg": 0.0, "drift_fraction": 0.5}
ENTRY["amorphous_entry_sn10"] = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
ENTRY["wind_core_side_winter"] = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
CASES += [
    ("amorphous_entry_sn10", "reichmann_default", "ilec_sn10_filtered", "moderate", {}, {"shape": SHAPE}),
    ("evolving_lxnav", "combined", "lxnav_s8x", "none", {}, {"shape": EVOLVE}),
    ("wind_core_side_winter", "reichmann_default", "winter_5stvm5", "moderate", {}, {"wind": WIND}, {}, DYN),
    ("wind_shape_feel_outflow", "reichmann_feel", "slow_tau3_td1", "moderate", {},
     {"shape": EVOLVE, "wind": dict(WIND, skew_per_ms=0.15, edge_exponent=3.0), "radial_flow_ms": 0.3}),
]
DURATION_OF.update({"amorphous_entry_sn10": 120.0, "evolving_lxnav": 120.0, "wind_core_side_winter": 120.0})
WIND_REL = {"wind_core_side_winter": "core_side", "wind_shape_feel_outflow": 45.0}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    gl = load("glider", "ls1f_360kg")
    for name, pid, vid, tid, over, *more in CASES:
        th_over, v_over, g_over = (list(more) + [{}, {}, {}])[:3]
        th = dict(load("thermal", "mvp_gauss_ring"), **th_over)
        pilot = dict(load("pilot", pid), **over)
        vario, turb = dict(load("vario", vid), **v_over), load("turbulence", tid)
        glider = dict(gl, **g_over)
        cfgs = [Config(th, glider, turb, vario, seed=s) for s in SEEDS]
        entry = ENTRY.get(name)
        duration = DURATION_OF.get(name, DURATION)
        wrel = WIND_REL.get(name)
        res = centring_run(cfgs, [pilot] * len(SEEDS), dt=DT, duration=duration, d0=60.0, entry=entry,
                           wind_relative=wrel)
        every = int(round(1.0 / res.dt_record))
        idx = np.arange(0, len(res.t), every)
        pred = analytic.predict_technique(th, glider, vario, pilot, dt=DT, duration=duration, d0=60.0)
        doc = {
            "case": name,
            "params": {"thermal": th, "glider": glider, "turbulence": turb, "vario": vario},
            "pilot": pilot, "seeds": SEEDS, "dt": DT, "duration": duration, "d0": 60.0, "entry": entry,
            "wind_relative": wrel,
            "t_entry": [None if not np.isfinite(x) else float(x) for x in res.t_entry],
            "t": res.t[idx].round(6).tolist(),
            "h": res.h[idx].T.tolist(), "phi": res.phi[idx].T.tolist(),
            # offset is undefined (null) while an entry run flies wings level
            "d": [[None if not np.isfinite(x) else float(x) for x in row] for row in res.d[idx].T],
            "w_centred": res.w_centred.tolist(), "turn_period": res.turn_period.tolist(),

            "predict": {k: (None if isinstance(v, float) and not np.isfinite(v) else v) for k, v in pred.items()},
        }
        if pilot.get("switch"):
            doc["n_rollins"] = res.n_rollins.tolist()
            doc["t_first_rollin"] = [None if not np.isfinite(x) else float(x) for x in res.t_first_rollin]
        with open(OUT / f"{name}.json", "w", encoding="utf-8") as fh:
            json.dump(doc, fh, indent=1)
            fh.write("\n")
        print(name, "climb", np.round((res.h[-1] - res.h[0]) / duration, 3), "d_end", np.round(res.d[-1], 1),
              "roll-ins", res.n_rollins)


if __name__ == "__main__":
    main()
