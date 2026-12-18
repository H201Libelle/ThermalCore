import math

import numpy as np
import pytest

from thermalcore import Config, analytic, flightlog, load
from thermalcore.metrics import turn_average
from thermalcore.model import field_w, make_field
from thermalcore.params import REPO
from thermalcore.sim import centring_run

FIXTURE = REPO / "testdata" / "logs" / "fixture_v2.json"


@pytest.mark.parametrize("cov,expected", [("gaussian", math.exp(-0.5)), ("exponential", math.exp(-1.0))])
def test_field_statistics(cov, expected):
    """Ensemble variance sigma^2 and correlation C(L)/sigma^2 = exp(-1/2) or exp(-1)."""
    turb = dict(load("turbulence", "frozen_light"), field_sigma_ms=1.0, field_length_m=40.0,
                field_covariance=cov, field_modes=64)
    a, b = [], []
    for seed in range(1, 1201):
        f = make_field(turb, seed)
        a.append(float(field_w(f, 0.0, 0.0)))
        b.append(float(field_w(f, 40.0, 0.0)))
    a, b = np.array(a), np.array(b)
    assert np.var(a) == pytest.approx(1.0, rel=0.1)
    assert np.mean(a * b) / np.var(a) == pytest.approx(expected, abs=0.07)


def test_first_harmonic_closed_form():
    sigma, length, r = 0.3, 40.0, 71.8
    a = (r / length) ** 2
    i1 = sum((a / 2) ** (2 * m + 1) / (math.factorial(m) * math.factorial(m + 1)) for m in range(60))
    assert analytic.first_harmonic_var(sigma, length, r) == pytest.approx(4 * sigma ** 2 * math.exp(-a) * i1, rel=1e-9)


def test_frozen_offset_matches_theory():
    th, gl, pilot = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg"), load("pilot", "reichmann_default")
    tu = dict(load("turbulence", "frozen_light"), field_sigma_ms=0.3, field_length_m=80.0, path_sigma_ms=0.0)
    v = dict(load("vario", "ideal"), tau_s=1.0, sample_rate_hz=20)
    cfgs = [Config(th, gl, tu, v, seed=s) for s in range(1, 25)]
    res = centring_run(cfgs, [pilot] * len(cfgs), dt=1 / 60, duration=200, d0=30)
    dbar = turn_average(res.d, res.dt_record, res.turn_period)
    sim = np.median(np.nanmean(dbar[res.t >= res.t[-1] - 60], axis=0))
    theory = analytic.frozen_offset(th, gl, tu, pilot)["offset_median"]
    assert sim == pytest.approx(theory, rel=0.25)


def test_fixture_log_replays_exactly():
    log = flightlog.load(FIXTURE)
    r = flightlog.replay(log)
    for name, err in r.max_sample_error.items():
        assert err <= 5.01e-4, name           # = rounding of the stored samples
    assert r.t[-1] == pytest.approx(log["steps"] * log["dt"])


def test_fixture_log_summary():
    s = flightlog.summarise(flightlog.load(FIXTURE))
    assert 0.0 < s["climb_ratio"] < 1.0
    assert s["circling_fraction"] > 0.8
    assert np.isfinite(s["d_tail_m"])
