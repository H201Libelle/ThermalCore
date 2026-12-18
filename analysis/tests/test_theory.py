"""The first-harmonic theory must predict the simulated centring rate."""
import numpy as np
import pytest

from thermalcore import Config, analytic, load
from thermalcore.metrics import summarise
from thermalcore.sim import centring_run


@pytest.mark.parametrize("tau,td", [(0.0, 0.0), (1.0, 0.0), (0.5, 0.5), (1.5, 0.0)])
def test_decay_rate_matches_theory(tau, td):
    th, gl = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg")
    pilot = load("pilot", "reichmann_default")
    v = dict(load("vario", "ideal"), tau_s=tau, dead_time_s=td, sample_rate_hz=20)
    cfgs = [Config(th, gl, load("turbulence", "none"), v, seed=s) for s in range(1, 5)]
    res = centring_run(cfgs, [pilot] * 4, dt=1 / 60, duration=120, d0=60)
    sim = np.nanmedian(summarise(res, 60)["decay_rate"])
    theory = analytic.predict(th, gl, v, pilot, dt=1 / 60)["decay_rate"]
    assert sim == pytest.approx(theory, rel=0.12)


def test_beyond_90_degrees_does_not_centre():
    th, gl = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg")
    pilot = load("pilot", "reichmann_default")
    v = load("vario", "slow_tau3_td1")
    p = analytic.predict(th, gl, v, pilot, dt=1 / 60)
    assert p["dpsi_deg"] > 90
    res = centring_run([Config(th, gl, load("turbulence", "none"), v, seed=s) for s in (1, 2)], [pilot] * 2)
    assert np.all(summarise(res, 60)["d_tail"] > 60)


def test_uncompensated_inner_loop_flagged_unstable():
    th, gl = load("thermal", "mvp_gauss_ring"), load("glider", "ls1f_360kg")
    p = analytic.predict(th, gl, load("vario", "uncompensated_tau1"), load("pilot", "reichmann_default"))
    assert not p["inner_loop_stable"]
