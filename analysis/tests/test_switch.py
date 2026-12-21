"""Pablo's narrow-thermal switch technique (pilot key "switch", pilot.TechniquePilot._switch_step)."""
import math

import numpy as np
import pytest

from thermalcore import Config, load, sim
from thermalcore.model import Flight
from thermalcore.pilot import TechniquePilot

DT = 1 / 60


def _cfgs(thermal="very_narrow", vario="ilec_sn10_filtered", turb="none", glider="ls1f_360kg", seeds=3):
    return [Config(load("thermal", thermal), load("glider", glider), load("turbulence", turb), load("vario", vario), seed=s)
            for s in range(1, seeds + 1)]


def test_switch_flies_reichmann_until_the_first_roll_in():
    cfgs = _cfgs(thermal="mvp_gauss_ring")
    sw = sim.centring_run(cfgs, [load("pilot", "switch_tight")] * 3, dt=DT, duration=90.0, d0=60)
    re = sim.centring_run(cfgs, [load("pilot", "reichmann_default")] * 3, dt=DT, duration=90.0, d0=60)
    assert np.all(sw.n_rollins >= 1)
    before = sw.t < sw.t_first_rollin.min() - 0.05
    assert before.sum() > 100
    # phase 0 is the Reichmann law itself, bit for bit
    assert np.array_equal(sw.phi[before], re.phi[before])
    assert np.array_equal(sw.h[before], re.h[before])
    # and the first roll-in waits for the Reichmann turns (3 nominal turns of 17 s)
    assert np.all(sw.t_first_rollin > 3 * re.turn_period - 1.0)


def test_tight_phase_banks_hard_and_flies_faster():
    p = load("pilot", "switch_tight")
    cfgs = _cfgs()
    res = sim.centring_run(cfgs, [p] * 3, dt=DT, duration=150.0, d0=40)
    fl = Flight(cfgs[:1], DT)
    tb = math.radians(p["switch"]["tight_bank_deg"])
    settled = (res.phase == 2) & (np.abs(res.phi) > tb - math.radians(0.5))
    assert settled.sum() > 100
    # instantaneous speed law here: in the tight phase the airspeed is the law's plus the commanded extra
    v_law = fl.speed(np.abs(res.phi[settled]))
    assert np.allclose(res.v[settled] - v_law, p["switch"]["tight_speed_kmh"] / 3.6, atol=1e-9)
    assert np.all(res.v[res.phase == 0] - fl.speed(np.abs(res.phi[res.phase == 0])) == 0.0)
    assert np.all(res.t_tight > 20.0)


def test_lost_lift_goes_back_to_probe_turns_and_rolls_in_again():
    p = dict(load("pilot", "switch_tight_seat"))
    p["switch"] = dict(p["switch"], after_turns=1, probe_turns=1)
    res = sim.centring_run(_cfgs(vario="winter_5stvm5", turb="moderate"), [p] * 3, dt=DT, duration=120.0, d0=60)
    assert np.all(res.n_rollins >= 2)
    for j in range(3):
        ph = res.phase[:, j]
        k_probe = np.flatnonzero((ph[1:] == 1) & (ph[:-1] == 2))
        assert k_probe.size >= 1                      # tight -> probe
        k0 = k_probe[0] + 1
        k1 = k0 + np.flatnonzero(ph[k0:] != 1)[0] if np.any(ph[k0:] != 1) else len(ph)
        # probe turns: back to about 40 deg (very attenuated Reichmann), once the roll-out is done
        mid = slice(k0 + int(3 / res.dt_record), k1)
        assert abs(np.degrees(np.median(np.abs(res.phi[mid, j]))) - p["switch"]["probe_bank_deg"]) < 4.0


class _Recording(TechniquePilot):
    """TechniquePilot that keeps the glider's distance to the core and the switch phase at every step."""

    def command(self, flight):
        out = super().command(flight)
        self.rec.append((np.hypot(flight.x, flight.y).copy(), self.sw_phase.copy()))
        return out


@pytest.fixture
def recording(monkeypatch):
    made = []

    def factory(*a, **k):
        pl = _Recording(*a, **k)
        pl.rec = []
        made.append(pl)
        return pl

    monkeypatch.setattr(sim, "TechniquePilot", factory)
    return made


def test_memory_rolls_in_just_before_the_closest_point(recording):
    """With a lag-free reading the remembered peak is the closest point to the core; the roll-in
    starts anticipation_s before it, so on the near side of the circle."""
    # no Reichmann correction before the switch (gain 0): the first circle stays where it started,
    # so "the closest point" is well defined when the pilot arms after one turn
    p = dict(load("pilot", "switch_tight"), uses="truth", reaction_delay_s=0.0, gain_rad_per_ms2=0.0)
    p["switch"] = dict(p["switch"], after_turns=1)
    res = sim.centring_run(_cfgs(seeds=4), [p] * 4, dt=DT, duration=60.0, d0=40)
    r = np.array([x[0] for x in recording[0].rec])            # (steps, N) distance to the core
    ph = np.array([x[1] for x in recording[0].rec])
    one_turn = int(round(res.turn_period[0] / DT))
    for j in range(4):
        k = np.flatnonzero(ph[:, j] == 2)[0]                   # first step in the tight phase
        prev = r[k - one_turn:k, j]
        frac = (r[k, j] - prev.min()) / (prev.max() - prev.min())
        assert frac < 0.25, (j, frac)


def test_level_trigger_needs_the_vario():
    p = dict(load("pilot", "switch_tight_level"))
    p["switch"] = dict(p["switch"], source="seat")
    with pytest.raises(ValueError):
        TechniquePilot([p], DT, turn_period=17.0)
