"""Generate testdata/golden/*.json: reference trajectories the JS port must reproduce.

    python analysis/scripts/make_golden.py

Each file holds the full parameter set, seed, dt, the initial state, a
piecewise-constant roll-rate command and the recorded states. The command is
open-loop so the test exercises physics only.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from thermalcore import Config, Flight, load  # noqa: E402
from thermalcore.params import DEG, REPO  # noqa: E402

FIELDS = ["t", "x", "y", "chi", "phi", "v", "h", "u", "u_field", "w_air", "w_s", "w_te", "s_in", "display"]

# (start time s, roll-rate command deg/s)
PROFILE = [[0.0, 30.0], [1.5, 0.0], [8.0, -20.0], [9.0, 0.0], [12.0, 35.0], [13.0, 0.0],
           [17.0, -60.0], [19.0, 0.0], [22.0, 50.0], [24.0, 0.0]]

CASES = [
    dict(name="constant_cl_needle_moderate", thermal="mvp_gauss_ring", glider="ls1f_360kg",
         turbulence="moderate", vario="classic_needle", seed=42,
         init=dict(x=150.0, y=-80.0, chi_deg=300.0, phi_deg=0.0, h=1000.0, vario_init=0.0)),
    dict(name="constant_cl_fast_digital_rough", thermal="mvp_gauss_ring", glider="ls1f_360kg",
         turbulence="rough", vario="fast_digital", seed=7,
         init=dict(x=-60.0, y=40.0, chi_deg=10.0, phi_deg=20.0, h=500.0, vario_init=None)),
    dict(name="uncompensated_slow", thermal="mvp_gauss_ring", glider="ls1f_360kg",
         turbulence="calm", vario="uncompensated_tau1", seed=123456789,
         init=dict(x=0.0, y=190.0, chi_deg=180.0, phi_deg=0.0, h=1000.0, vario_init=0.0)),
    dict(name="frozen_field_gaussian", thermal="mvp_gauss_ring", glider="ls1f_360kg",
         turbulence="frozen_strong", vario="fast_digital", seed=31337,
         init=dict(x=40.0, y=-120.0, chi_deg=75.0, phi_deg=10.0, h=900.0, vario_init=None)),
    dict(name="frozen_field_exponential", thermal="mvp_gauss_ring", glider="ls1f_360kg",
         turbulence="frozen_light", vario="mvp_tau1p5", seed=99,
         turbulence_override=dict(field_covariance="exponential", field_modes=48, path_sigma_ms=0.0),
         init=dict(x=-150.0, y=-150.0, chi_deg=45.0, phi_deg=0.0, h=1000.0, vario_init=0.0)),
    dict(name="constant_v_slow_td1", thermal="gauss_only", glider="ls1f_360kg",
         turbulence="none", vario="slow_tau3_td1", seed=1, glider_override=dict(speed_mode="constant_v"),
         init=dict(x=100.0, y=0.0, chi_deg=0.0, phi_deg=-30.0, h=800.0, vario_init=0.0)),
]

DT = 1 / 120
DURATION = 26.0
RECORD_EVERY = 12


def p_cmd(t):
    val = 0.0
    for t0, rate in PROFILE:
        if t + 1e-12 >= t0:
            val = rate
    return val * DEG


def run(case):
    th, gl = load("thermal", case["thermal"]), load("glider", case["glider"])
    gl.update(case.get("glider_override", {}))
    tu, va = load("turbulence", case["turbulence"]), load("vario", case["vario"])
    tu.update(case.get("turbulence_override", {}))
    fl = Flight([Config(th, gl, tu, va, seed=case["seed"])], DT)
    ini = case["init"]
    fl.reset(ini["x"], ini["y"], ini["chi_deg"] * DEG, ini["phi_deg"] * DEG, ini["h"], ini["vario_init"])
    rec = []

    def snap():
        rec.append([float(fl.t)] + [float(getattr(fl, f)[0]) for f in FIELDS[1:]])

    snap()
    steps = int(round(DURATION / DT))
    for i in range(steps):
        fl.step(np.array([p_cmd(fl.t)]))
        if (i + 1) % RECORD_EVERY == 0:
            snap()
    return {
        "name": case["name"], "dt": DT, "steps": steps, "record_every": RECORD_EVERY, "seed": case["seed"],
        "params": {"thermal": th, "glider": gl, "turbulence": tu, "vario": va},
        "init": ini, "roll_rate_profile_deg_s": PROFILE, "fields": FIELDS, "records": rec,
    }


def main():
    out = REPO / "testdata" / "golden"
    out.mkdir(parents=True, exist_ok=True)
    for case in CASES:
        g = run(case)
        (out / f"{case['name']}.json").write_text(json.dumps(g, indent=1) + "\n", encoding="utf-8")
        print(case["name"], len(g["records"]), "records")


if __name__ == "__main__":
    main()
