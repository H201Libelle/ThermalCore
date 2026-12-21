"""Pilot's airspeed-hold error (glider speed_error_*) and what a static vario makes of it."""
import numpy as np

from thermalcore import Config, load
from thermalcore.model import Flight
from thermalcore.params import DEG, G0
from thermalcore.sim import centring_run


def _flight(vario, sigma_kmh, tau_s=3.0, n=8, dt=1 / 60):
    gl = dict(load("glider", "ls1f_360kg"), speed_error_sigma_kmh=sigma_kmh, speed_error_tau_s=tau_s)
    th = dict(load("thermal", "mvp_gauss_ring"), core_strength_ms=0.0, ring_strength_ms=0.0)
    cfgs = [Config(th, gl, load("turbulence", "none"), vario, seed=s) for s in range(1, n + 1)]
    fl = Flight(cfgs, dt)
    fl.reset(np.zeros(n), np.zeros(n), np.zeros(n), np.full(n, 45 * DEG), h=0.0, vario_init=None)
    return fl


def test_speed_error_statistics_and_energy_exchange():
    sigma, dt = 3.0, 1 / 60
    fl = _flight(load("vario", "ideal"), sigma)
    v_law = fl.speed(fl.phi).copy()
    dv, e_err = [], []
    for _ in range(int(900 / dt)):
        v_old, h_old = fl.v.copy(), fl.h.copy()
        fl.step(np.zeros(fl.n))
        dv.append(fl.v - v_law)
        # height is traded for speed exactly: d(h + V^2/2g) = -w_s dt in still air
        e_err.append((fl.h + fl.v ** 2 / (2 * G0)) - (h_old + v_old ** 2 / (2 * G0)) + fl.w_s * dt)
    dv = np.array(dv)
    assert abs(dv.std() / (sigma / 3.6) - 1.0) < 0.15
    assert np.max(np.abs(e_err)) < 1e-9


def test_static_vario_reads_the_speed_exchange_te_vario_does_not():
    dt = 1 / 60
    static = dict(load("vario", "winter_5stvm5_static"), tau_s=0.0, sample_rate_hz=60)
    te = dict(static, te_compensation=1.0)
    for vario, k in ((static, 1.0), (te, 0.0)):
        fl = _flight(vario, 3.0)
        for _ in range(600):
            v_old = fl.v.copy()
            fl.step(np.zeros(fl.n))
            stick = (fl.v ** 2 - v_old ** 2) / (2 * G0 * dt)
            assert np.allclose(fl.s_in, fl.w_te - k * stick, atol=1e-12)


def test_zero_speed_error_is_bit_identical_to_no_keys():
    gl = load("glider", "ls1f_360kg")
    th, tu, v, p = load("thermal", "mvp_gauss_ring"), load("turbulence", "moderate"), load("vario", "winter_5stvm5_static"), load("pilot", "reichmann_default")
    a = centring_run([Config(th, gl, tu, v, seed=3)], [p], dt=1 / 60, duration=40.0)
    b = centring_run([Config(th, dict(gl, speed_error_sigma_kmh=0.0), tu, v, seed=3)], [p], dt=1 / 60, duration=40.0)
    assert np.array_equal(a.h, b.h) and np.array_equal(a.phi, b.phi)
