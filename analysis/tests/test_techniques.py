"""Pilot technique family (pilot.TechniquePilot) and its first-harmonic theory."""
import json
from pathlib import Path

import numpy as np
import pytest

from thermalcore import Config, analytic, load
from thermalcore.metrics import summarise
from thermalcore.sim import centring_run

ROOT = Path(__file__).resolve().parents[2]


def _env():
    return load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg"), load("turbulence", "none")


def _run(vario, pilot, seeds=4, duration=150.0):
    th, gl, tu = _env()
    cfgs = [Config(th, gl, tu, vario, seed=s) for s in range(1, seeds + 1)]
    return centring_run(cfgs, [pilot] * seeds, dt=1 / 60, duration=duration, d0=60)


def test_family_theory_reduces_to_reichmann():
    th, gl, _ = _env()
    p = load("pilot", "reichmann_default")
    for vid in ("ideal", "mvp_tau1p5", "slow_tau3_td1", "uncompensated_tau1"):
        v = load("vario", vid)
        a, b = analytic.predict(th, gl, v, p), analytic.predict_technique(th, gl, v, p)
        assert b["sigma"] == pytest.approx(a["decay_rate"], rel=1e-12, abs=1e-15)
        assert b["dpsi_deg"] == pytest.approx(a["dpsi_deg"], rel=1e-12)


@pytest.mark.parametrize("wait", [0.0, 2.0, 3.0])
def test_level_law_centres_with_sin_dpsi(wait):
    """A pure level law needs delay: sigma ~ sin(dpsi), so waiting speeds it up."""
    th, gl, _ = _env()
    v = dict(load("vario", "ideal"), sample_rate_hz=20)
    pilot = dict(load("pilot", "level_surge"), level_wait_s=wait)
    theory = analytic.predict_technique(th, gl, v, pilot)["sigma"]
    sim = np.nanmedian(summarise(_run(v, pilot), 60)["decay_rate"])
    assert sim == pytest.approx(theory, rel=0.2)


def test_level_term_rescues_a_slow_vario():
    v = dict(load("vario", "ideal"), tau_s=3.0, sample_rate_hz=20)
    r = summarise(_run(v, load("pilot", "reichmann_default")), 60)
    c = summarise(_run(v, load("pilot", "combined")), 60)
    assert np.median(c["climb_ratio"]) > np.median(r["climb_ratio"]) + 0.05
    th, gl, _ = _env()
    assert analytic.predict_technique(th, gl, v, load("pilot", "combined"))["sigma"] > \
        3 * analytic.predict_technique(th, gl, v, load("pilot", "reichmann_default"))["sigma"]


def test_closed_form_climb_ratio():
    """ratio = 1 - d0^2 |lap w(R)| (1 - exp(-2 sigma T)) / (8 sigma w_c T), within 0.02 when centring is brisk."""
    th, gl, _ = _env()
    p = load("pilot", "reichmann_default")
    for tau in (0.0, 1.0, 2.0):
        v = dict(load("vario", "ideal"), tau_s=tau, sample_rate_hz=20)
        pred = analytic.predict_technique(th, gl, v, p, duration=120.0, d0=60.0)
        res = _run(v, p, duration=120.0)
        assert np.median(summarise(res, 60)["climb_ratio"]) == pytest.approx(pred["ratio_theory"], abs=0.02)


def test_tighten_fires_once_and_holds():
    v = load("vario", "fast_digital")
    pilot = dict(load("pilot", "tighten_stay"))
    res = _run(v, pilot, seeds=3, duration=90.0)
    late = res.t > 60
    # after tightening, bank sits around the new base (55 deg), not the nominal 45 deg
    assert np.all(np.median(np.abs(res.phi[late]), axis=0) > np.radians(50))


def test_pilot_fixtures_reproduce():
    """testdata/pilots (read by the JS test) must match the current Python model."""
    for path in sorted((ROOT / "testdata" / "pilots").glob("*.json")):
        doc = json.loads(path.read_text())
        th, gl, tu, v = (doc["params"][k] for k in ("thermal", "glider", "turbulence", "vario"))
        cfgs = [Config(th, gl, tu, v, seed=s) for s in doc["seeds"]]
        res = centring_run(cfgs, [doc["pilot"]] * len(cfgs), dt=doc["dt"], duration=doc["duration"], d0=doc["d0"],
                           entry=doc.get("entry"), wind_relative=doc.get("wind_relative"))
        every = int(round(1.0 / res.dt_record))
        h = res.h[::every].T
        assert np.max(np.abs(h - np.array(doc["h"]))) < 1e-9, path.name


def test_entry_wrong_way_takes_longer_and_lag_delays_the_turn_in():
    th, gl, tu = _env()
    p = load("pilot", "reichmann_default")
    e = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0)
    out = {}
    for vid in ("ideal", "winter_5stvm5"):
        for d in ("toward", "away"):
            cfgs = [Config(th, gl, tu, load("vario", vid), seed=s) for s in range(1, 5)]
            res = centring_run(cfgs, [p] * 4, dt=1 / 60, duration=150.0, entry=dict(e, direction=d))
            assert np.all(np.isfinite(res.t_entry))
            assert np.all(np.isnan(res.d[res.t < res.t_entry.min() - 0.2]))   # wings level: no circle yet
            out[vid, d] = (res, summarise(res, None))
    # same turn-in instant whichever way the pilot turns; a slower vario turns in later
    assert np.allclose(out["ideal", "toward"][0].t_entry, out["ideal", "away"][0].t_entry)
    assert np.all(out["winter_5stvm5", "away"][0].t_entry > out["ideal", "away"][0].t_entry + 2.0)
    # the wrong way costs time to centre and altitude
    assert np.median(out["ideal", "away"][1]["t_target"]) > np.median(out["ideal", "toward"][1]["t_target"]) + 20
    assert np.median(out["ideal", "away"][1]["climb"]) < np.median(out["ideal", "toward"][1]["climb"]) - 0.1


def test_tighten_waits_after_the_turn_in_not_after_the_start():
    th, gl, tu = _env()
    p = load("pilot", "tighten_stay")
    after = p["tighten"]["after_s"]
    cfgs = [Config(th, gl, tu, load("vario", "ideal"), seed=s) for s in range(1, 7)]
    res = centring_run(cfgs, [p] * 6, dt=1 / 60, duration=150.0,
                       entry=dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away"))
    fired = np.isfinite(res.t_tighten)
    assert fired.any()
    assert np.all(res.t_tighten[fired] >= res.t_entry[fired] + after - 1e-9)
