"""Amorphous, evolving and wind-swept thermals (spec/model.md section 3.2)."""
import math

import numpy as np
import pytest

from thermalcore import Config, load
from thermalcore.model import Flight, lobe_state, thermal_lobes, thermal_uv, thermal_w
from thermalcore.sim import centring_run

BASE = load("thermal", "mvp_gauss_ring")
NO_RING = dict(BASE, ring_strength_ms=0.0)


def _grid(half=900.0, n=721):
    g = np.linspace(-half, half, n)
    return np.meshgrid(g, g), (g[1] - g[0]) ** 2


def _flux(th, t=0.0):
    (x, y), da = _grid()
    return float(np.sum(thermal_w(th, x, y, t)) * da)


def test_round_core_flux():
    assert _flux(NO_RING) == pytest.approx(2 * math.pi * 3.0 * 100.0 ** 2, rel=1e-6)


@pytest.mark.parametrize("seed", [1, 2, 5])
def test_lobes_keep_the_flux_and_the_centroid(seed):
    th = dict(NO_RING, shape={"lobes": 4, "seed": seed})
    assert _flux(th) == pytest.approx(_flux(NO_RING), rel=1e-6)
    (x, y), da = _grid()
    w = thermal_w(th, x, y)
    assert float(np.sum(w * x) / np.sum(w)) == pytest.approx(0.0, abs=1e-6)
    assert float(np.sum(w * y) / np.sum(w)) == pytest.approx(0.0, abs=1e-6)
    # amorphous: not round (lift at 80 m differs by bearing)
    a = np.linspace(0, 2 * math.pi, 72, endpoint=False)
    ring = thermal_w(th, 80 * np.sin(a), 80 * np.cos(a))
    assert np.std(ring) > 0.1 * np.mean(ring)


def test_evolving_starts_as_the_frozen_shape_and_moves():
    sh = {"lobes": 5, "seed": 7}
    frozen = dict(NO_RING, shape=sh)
    evo = dict(NO_RING, shape=dict(sh, evolve_period_s=240.0, evolve_wander=0.3, evolve_strength=0.3))
    (x, y), _ = _grid(400.0, 81)
    assert np.array_equal(thermal_w(frozen, x, y), thermal_w(evo, x, y, 0.0))
    assert np.max(np.abs(thermal_w(evo, x, y, 90.0) - thermal_w(evo, x, y, 0.0))) > 0.3
    lb = thermal_lobes(evo)
    cx, cy, amp = lobe_state(lb, 240.0 * 0.8 * 0.5)
    assert np.all(np.hypot(cx - lb["cx"], cy - lb["cy"]) <= 2 * 0.3 * 100.0 + 1e-9)
    assert np.all(amp >= 0.0)


def test_wind_makes_an_egg_narrow_upwind():
    th = dict(NO_RING, wind={"speed_ms": 6.0, "from_deg": 0.0, "drift_fraction": 0.5})   # from north: downwind is south
    up = thermal_w(th, 0.0, 120.0)
    down = thermal_w(th, 0.0, -120.0)
    assert down > 2 * up
    assert float(thermal_w(th, 0.0, 0.0)) == pytest.approx(3.0 / (1 + 0.5 * 0.3 ** 2), rel=1e-12)
    assert _flux(th) == pytest.approx(_flux(NO_RING), rel=1e-3)


def test_wind_round_a_soft_column():
    th = dict(BASE, wind={"speed_ms": 8.0, "from_deg": 90.0, "drift_fraction": 0.5})       # from east: blows west
    ux, uy = thermal_uv(th, np.array([0.0, 2000.0]), np.array([0.0, 0.0]))
    assert abs(ux[0]) < 1e-12 and abs(uy[0]) < 1e-12                 # still inside the column
    assert ux[1] == pytest.approx(-4.0, rel=1e-9) and abs(uy[1]) < 1e-9
    # divergence-free everywhere (central differences)
    (x, y), _ = _grid(500.0, 101)
    h = 0.01
    div = (thermal_uv(th, x + h, y)[0] - thermal_uv(th, x - h, y)[0]
           + thermal_uv(th, x, y + h)[1] - thermal_uv(th, x, y - h)[1]) / (2 * h)
    assert np.max(np.abs(div)) < 1e-6


def test_wind_relative_turns_with_the_approach():
    th = dict(BASE, wind={"speed_ms": 6.0, "from_deg": 0.0, "drift_fraction": 0.5})
    cfgs = [Config(th, load("glider", "ls1f_360kg"), load("turbulence", "none"), load("vario", "ideal"), seed=s)
            for s in (1, 2, 3, 4)]
    p = load("pilot", "reichmann_default")
    entry = dict(miss_m=50.0, lead_m=300.0, threshold_ms=1.0, direction="away")
    for rel in ("head", "tail", "core_side", "far_side"):
        res = centring_run(cfgs, [p] * 4, duration=2.0, entry=entry, wind_relative=rel)
        assert res.t[-1] == pytest.approx(2.0)
    # head wind: the glider's ground speed along the track is airspeed - dU (outside the column)
    fl = Flight(cfgs[:1], 1 / 60)
    fl.wind_from = np.array([0.0])
    fl.reset(0.0, -1500.0, 0.0, 0.0)              # heading north into a wind from the north, far south of the core
    y0 = fl.y.copy()
    for _ in range(60):
        fl.step(np.zeros(1))
    assert float(fl.y[0] - y0[0]) == pytest.approx(float(fl.v[0]) - 3.0, abs=0.05)
