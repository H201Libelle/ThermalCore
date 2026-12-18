import json
import math

import numpy as np
import pytest

from thermalcore import Config, Flight, derive_glider, load, rng, thermal_profile
from thermalcore.params import DEG, G0, REPO, fit_polar


def test_polar_fit_reproduces_points():
    g = load("glider", "ls1f_360kg")
    pts = [(p["v_kmh"], p["sink_ms"]) for p in g["polar"]["points"]]
    a, b = fit_polar(pts)
    for v_kmh, w in pts:
        v = v_kmh / 3.6
        assert abs(a * v ** 3 + b / v - w) < 0.01


def test_mass_scaling_moves_polar_along_sqrt_w():
    g = load("glider", "ls1f_360kg")
    ref = derive_glider(dict(g, mass_kg=g["polar"]["reference_mass_kg"]))
    gd = derive_glider(g)
    s = math.sqrt(g["mass_kg"] / g["polar"]["reference_mass_kg"])
    v = 30.0
    w_ref = ref["A"] * v ** 3 + ref["B"] / v
    w = gd["A"] * (s * v) ** 3 + gd["B"] / (s * v)
    assert w == pytest.approx(s * w_ref, rel=1e-12)


def test_constant_cl_sink_follows_n_to_1_5():
    gd = derive_glider(load("glider", "ls1f_360kg"))
    w1 = gd["A"] * gd["v1"] ** 3 + gd["B"] / gd["v1"]
    phi = 45 * DEG
    n = 1 / math.cos(phi)
    v = gd["v1"] * math.sqrt(n)
    assert gd["A"] * v ** 3 + gd["B"] * n * n / v == pytest.approx(w1 * n ** 1.5, rel=1e-12)


def test_rng_matches_stored_values():
    s = rng.stream_seed(42, 1)
    got = [float(rng.uniform(s)[0]) for _ in range(3)]
    want = json.loads((REPO / "testdata" / "rng_seed42_stream1.json").read_text())
    assert got == want


def test_energy_balance_in_still_air():
    """Far from the thermal, no turbulence, steady turn: dh/dt equals minus the polar sink."""
    th = load("thermal", "mvp_gauss_ring")
    cfg = Config(th, load("glider", "ls1f_360kg"), load("turbulence", "none"), load("vario", "ideal"), seed=3)
    fl = Flight([cfg], 1 / 120)
    fl.reset(5000.0, 5000.0, 0.0, 30 * DEG, h=1000.0)
    w_s = float(fl.w_s[0])
    for _ in range(1200):
        fl.step(np.zeros(1))
    assert (fl.h[0] - 1000.0) / 10.0 == pytest.approx(-w_s, abs=1e-6)
    assert fl.display[0] == pytest.approx(-w_s, abs=1e-6)


def test_dead_time_is_exact_in_steps():
    v = dict(load("vario", "ideal"), dead_time_s=0.5, sample_rate_hz=120)
    cfg = Config(load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg"), load("turbulence", "none"), v, 1)
    fl = Flight([cfg], 1 / 120)
    fl.reset(0.0, 150.0, 0.0, 0.0, vario_init=0.0)
    s_hist, d_hist = [], []
    for _ in range(200):
        fl.step(np.zeros(1))
        s_hist.append(float(fl.s_in[0]))
        d_hist.append(float(fl.display[0]))
    # display at step k equals the input 60 steps earlier
    assert np.allclose(d_hist[60:], s_hist[:-60], atol=0, rtol=0)


def test_te_compensation_removes_stick_thermal():
    """Rolling in at constant CL speeds the glider up; an uncompensated vario sees a dip."""
    base = dict(thermal=load("thermal", "mvp_gauss_ring"), glider=load("glider", "ls1f_360kg"),
                turbulence=load("turbulence", "none"))
    cfgs = [Config(**base, vario=dict(load("vario", "ideal"), te_compensation=k), seed=1) for k in (1.0, 0.0)]
    fl = Flight(cfgs, 1 / 120)
    fl.reset(5000.0, 5000.0, 0.0, 0.0)
    worst = np.zeros(2)
    for _ in range(120):
        fl.step(np.full(2, 40 * DEG))
        worst = np.minimum(worst, fl.display - fl.w_te)
    assert abs(worst[0]) < 1e-12
    assert worst[1] < -0.3


def test_thermal_profile_values_from_readme():
    th = load("thermal", "mvp_gauss_ring")
    assert float(thermal_profile(th, 0.0)) == pytest.approx(2.97, abs=0.005)
    assert float(thermal_profile(th, 240.0)) == pytest.approx(-1.43, abs=0.01)
