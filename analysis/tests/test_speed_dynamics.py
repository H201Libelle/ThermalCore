"""Speed dynamics (glider speed_coupling, speed_response_tau_s): model.md section 4.2."""
import math

import numpy as np

from thermalcore import Config, load
from thermalcore.model import Flight
from thermalcore.params import DEG, G0, derive_glider
from thermalcore.sim import centring_run

TH = load("thermal", "mvp_gauss_ring")
TU = load("turbulence", "moderate")
P = load("pilot", "reichmann_default")
V = load("vario", "winter_5stvm5_static")


def _run(gl, seed=3, dur=40.0):
    return centring_run([Config(TH, gl, TU, V, seed=seed)], [P], dt=1 / 60, duration=dur)


def test_defaults_are_bit_identical_to_no_keys():
    gl = load("glider", "ls1f_360kg")
    a = _run(gl)
    b = _run(dict(gl, speed_coupling=1.0, speed_response_tau_s=0.0, speed_ref_bank_deg=45.0))
    assert np.array_equal(a.h, b.h) and np.array_equal(a.phi, b.phi)


def test_zero_coupling_is_constant_airspeed_at_the_reference_bank():
    gl = load("glider", "ls1f_360kg")
    v_ref_kmh = derive_glider(gl)["v1"] / math.sqrt(math.cos(45 * DEG)) * 3.6
    a = _run(dict(gl, speed_coupling=0.0))
    b = _run(dict(gl, speed_mode="constant_v", airspeed_kmh=v_ref_kmh))
    assert np.allclose(a.h, b.h, atol=1e-6) and np.allclose(a.phi, b.phi, atol=1e-9)


def test_airspeed_relaxes_first_order_and_trades_height_exactly():
    dt, t_r = 1 / 60, 3.0
    gl = dict(load("glider", "ls1f_360kg"), speed_coupling=0.5, speed_response_tau_s=t_r)
    th = dict(TH, core_strength_ms=0.0, ring_strength_ms=0.0)
    fl = Flight([Config(th, gl, load("turbulence", "none"), load("vario", "ideal"), seed=1)], dt)
    fl.reset(0.0, 0.0, 0.0, 45 * DEG, h=0.0, vario_init=None)
    assert abs(fl.v[0] - fl.speed(fl.phi)[0]) < 1e-12          # starts at the steady state
    p = -20 * DEG                                              # roll from 45 to 30 deg
    while fl.phi[0] > 30 * DEG + 1e-9:
        fl.step(np.array([max(p, (30 * DEG - fl.phi[0]) / dt)]))
    v_star, v0 = fl.speed(fl.phi)[0], fl.v[0]
    assert v0 > v_star + 0.1                                   # still faster than the new target
    for k in range(1, 601):
        e_old = fl.h[0] + fl.v[0] ** 2 / (2 * G0)
        fl.step(np.zeros(1))
        assert abs(fl.v[0] - (v_star + (v0 - v_star) * math.exp(-k * dt / t_r))) < 1e-9
        assert abs(fl.h[0] + fl.v[0] ** 2 / (2 * G0) - e_old + fl.w_s[0] * dt) < 1e-9


def test_speed_response_is_a_lead_lag_on_the_curvature_gain():
    # kappa = 1 at 45 deg: kappa_phi(jw) / kappa_phi(0) = (1 + 2 j w T) / (1 + j w T)
    from thermalcore import analytic
    t_r, w, phi = 3.0, 0.37, 45 * DEG
    gd = derive_glider(dict(load("glider", "ls1f_360kg"), speed_response_tau_s=t_r))
    ratio = analytic.speed_terms(gd, phi, w, 1.0)[0] / analytic.speed_terms(gd, phi, 0.0, 1.0)[0]
    assert abs(ratio - complex(1, 2 * w * t_r) / complex(1, w * t_r)) < 1e-6


def test_theory_tracks_the_simulation_with_speed_dynamics():
    from thermalcore import analytic
    from thermalcore.metrics import summarise
    gl = dict(load("glider", "ls1f_360kg"), speed_coupling=0.5, speed_response_tau_s=3.0)
    for vn in ("ideal", "lxnav_s8x"):
        v = load("vario", vn)
        cfgs = [Config(TH, gl, load("turbulence", "none"), v, seed=s) for s in range(1, 5)]
        res = centring_run(cfgs, [P] * 4, dt=1 / 60, duration=120, d0=60)
        sim = np.nanmedian(summarise(res, 60)["decay_rate"])
        theory = analytic.predict_technique(TH, gl, v, P, dt=1 / 60)["sigma"]
        assert abs(theory / sim - 1) < 0.2, (vn, sim, theory)
