"""Radial flow (TE zoom + advection), gust rejection and the seat-of-the-pants channel."""
import math

import numpy as np
import pytest

from thermalcore import Config, analytic, load
from thermalcore.metrics import summarise
from thermalcore.model import Flight, thermal_uv
from thermalcore.params import DEG, G0
from thermalcore.sim import centring_run


def _thermal(u):
    return dict(load("thermal", "mvp_gauss_ring"), radial_flow_ms=u)


def _run(th, vario, pilot, turb="none", seeds=6, duration=150.0):
    gl, tu = load("glider", "ls1f_360kg"), load("turbulence", turb)
    cfgs = [Config(th, gl, tu, vario, seed=s) for s in range(1, seeds + 1)]
    return centring_run(cfgs, [pilot] * seeds, dt=1 / 60, duration=duration, d0=60)


def _ideal():
    return dict(load("vario", "ideal"), sample_rate_hz=20)


def test_radial_profile_peak_and_continuity():
    th = _thermal(0.7)
    s = th["core_sigma_m"]
    r = np.linspace(1.0, 400.0, 4000)
    ux, uy = thermal_uv(th, r, np.zeros_like(r))
    assert np.max(ux) == pytest.approx(0.7, rel=1e-6)
    assert r[np.argmax(ux)] == pytest.approx(1.5852 * s, rel=0.01)
    assert np.allclose(uy, 0.0)
    # divergence (1/r) d(r u_r)/dr is proportional to the core's w(r): mass continuity
    div = np.gradient(r * ux, r) / r
    core = np.exp(-r * r / (2 * s * s))
    ratio = (div / core)[1:-1]                 # np.gradient is one-sided at the ends
    assert np.allclose(ratio, ratio[100], rtol=1e-3)
    assert analytic.radial_flow(th, 72.0)[0] == pytest.approx(float(thermal_uv(th, 72.0, 0.0)[0]), rel=1e-12)


def test_zoom_follows_the_air_along_the_path():
    """Circling in radial flow: zoom = -(V^2/g) [f(R) + f'(R) (n . d)], f = u_r / r (analytic.radial_gust)."""
    th = _thermal(0.5)
    gl = load("glider", "ls1f_360kg")
    fl = Flight([Config(th, gl, load("turbulence", "none"), _ideal(), seed=1)], 1 / 240)
    phi = 45 * DEG
    v = float(fl.speed(np.array([phi]))[0])
    r = v * v / (G0 * math.tan(phi))
    cx0, cy0 = 10.0, 0.0                       # circle centre 10 m east of the core (d/R = 0.14)
    fl.reset(cx0 - r, cy0, 0.0, phi)           # on the west side, heading north (clockwise)
    w = G0 * math.tan(phi) / v
    zoom, proj = [], []
    for _ in range(int(round(2 * math.pi / w / fl.dt))):
        fl.step(np.zeros(1))
        cx, cy = fl.circle_centre()
        ex, ey = (fl.x - cx) / r, (fl.y - cy) / r
        zoom.append(fl.w_gust[0])
        proj.append(float(cx[0] * ex[0] + cy[0] * ey[0]))
    zoom, proj = np.array(zoom[10:]), np.array(proj[10:])
    bias, g_te = analytic.radial_gust(th, v, r)
    coef, *_ = np.linalg.lstsq(np.c_[np.ones_like(proj), proj], zoom, rcond=None)
    assert bias == pytest.approx(-analytic.radial_flow(th, r)[0] * math.tan(phi), rel=1e-6)
    assert coef[0] == pytest.approx(bias, rel=0.03)
    assert coef[1] == pytest.approx(g_te, rel=0.05)          # TE slope -G + g_te: G_v = G - g_te
    assert np.std(zoom - coef[0] - coef[1] * proj) < 0.2 * np.std(zoom)    # rest: O(d/R) = 0.14 terms


def test_turning_in_a_uniform_wind_is_no_gust():
    """Far from the thermal the wind is uniform: a full turn there changes neither airspeed nor height."""
    th = dict(load("thermal", "mvp_gauss_ring"), core_strength_ms=0.0, ring_strength_ms=0.0,
              wind={"speed_ms": 8.0, "from_deg": 30.0, "drift_fraction": 0.5})
    gl = load("glider", "ls1f_360kg")
    fl = Flight([Config(th, gl, load("turbulence", "none"), _ideal(), seed=1)], 1 / 120)
    fl.reset(5000.0, 0.0, 0.0, 45 * DEG)
    for _ in range(3000):
        fl.step(np.zeros(1))
    assert np.max(np.abs(fl.w_gust)) < 1e-9
    assert abs(fl.h[0] + fl.sink(fl.v, fl.phi)[0] * 3000 / 120) < 1e-6


@pytest.mark.parametrize("u,rej,tol", [(0.5, 1.0, 0.10), (-0.5, 1.0, 0.10), (0.5, 0.0, 0.15), (-0.5, 0.0, 0.15)])
def test_radial_flow_centring_rate(u, rej, tol):
    th = _thermal(u)
    v = dict(_ideal(), gust_rejection=rej)
    p = load("pilot", "reichmann_default")
    theory = analytic.predict_technique(th, load("glider", "ls1f_360kg"), v, p)["sigma"]
    sim = np.nanmedian(summarise(_run(th, v, p), 60)["decay_rate"])
    assert sim == pytest.approx(theory, rel=tol)


def test_outflow_costs_climb_whatever_the_vario():
    """The steady zoom -u_r(R) tan(phi) is real height: gust rejection hides it from the vario, not from h."""
    th = _thermal(1.0)
    p = load("pilot", "reichmann_default")
    gl = load("glider", "ls1f_360kg")
    pr = analytic.predict_technique(th, gl, _ideal(), p)
    te = np.median(summarise(_run(th, dict(_ideal(), gust_rejection=0.0), p, duration=120), 60)["climb_ratio"])
    ins = np.median(summarise(_run(th, dict(_ideal(), gust_rejection=1.0), p, duration=120), 60)["climb_ratio"])
    calm = np.median(summarise(_run(_thermal(0.0), _ideal(), p, duration=120), 60)["climb_ratio"])
    assert abs(ins - te) < 0.03
    assert calm - te == pytest.approx(-pr["gust_bias"] / pr["w_centred"], abs=0.05)


def test_feel_channel_rescues_a_slow_vario():
    th = load("thermal", "mvp_gauss_ring")
    v = load("vario", "slow_tau3_td1")
    plain = summarise(_run(th, v, load("pilot", "reichmann_default"), duration=120), 60)
    feel = summarise(_run(th, v, load("pilot", "reichmann_feel"), duration=120), 60)
    assert np.median(plain["climb_ratio"]) < 0.5
    assert np.median(feel["climb_ratio"]) > 0.85


def test_feel_channel_theory():
    th = load("thermal", "mvp_gauss_ring")
    gl = load("glider", "ls1f_360kg")
    p = dict(load("pilot", "reichmann_feel"), feel_threshold_ms2=0.0)
    for vid in ("fast_digital", "slow_tau3_td1"):
        v = load("vario", vid)
        theory = analytic.predict_technique(th, gl, v, p)["sigma"]
        sim = np.nanmedian(summarise(_run(th, v, p), 60)["decay_rate"])
        assert sim == pytest.approx(theory, rel=0.25)
