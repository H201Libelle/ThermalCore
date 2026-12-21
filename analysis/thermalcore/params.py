"""Load the shared JSON parameter files in spec/params and derive SI quantities.

The JSON files use human units with explicit suffixes (km/h, deg). Everything
returned from here is SI (m, s, rad, m/s). web/src/physics.js implements the
same derivations; testdata/golden checks that both agree.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

G0 = 9.80665  # m/s^2, standard gravity
DEG = math.pi / 180.0

REPO = Path(__file__).resolve().parents[2]
PARAMS_DIR = REPO / "spec" / "params"
KINDS = ("thermal", "glider", "turbulence", "vario", "pilot")


def load(kind: str, pid: str) -> dict:
    """Read spec/params/<kind>/<pid>.json."""
    if kind not in KINDS:
        raise ValueError(f"unknown parameter kind {kind!r}")
    with open(PARAMS_DIR / kind / f"{pid}.json", encoding="utf-8") as fh:
        return json.load(fh)


def load_all() -> dict[str, dict[str, dict]]:
    """Every parameter file, as {kind: {id: params}}."""
    out: dict[str, dict[str, dict]] = {}
    for kind in KINDS:
        out[kind] = {}
        for path in sorted((PARAMS_DIR / kind).glob("*.json")):
            with open(path, encoding="utf-8") as fh:
                d = json.load(fh)
            if d["id"] != path.stem:
                raise ValueError(f"{path}: id {d['id']!r} does not match file name")
            out[kind][d["id"]] = d
    return out


def fit_polar(points_kmh_ms: list[tuple[float, float]]) -> tuple[float, float]:
    """Least-squares fit of w = A V^3 + B / V to (V [km/h], sink [m/s]) points.

    This is the sink rate of a parabolic drag polar, C_D = C_D0 + K C_L^2:
    A = rho S C_D0 / (2 W) and B = 2 K W / (rho S). Solved through the 2x2
    normal equations so the JS port gets the same numbers.
    """
    s66 = s22 = sm22 = rw3 = rw1 = 0.0
    for v_kmh, w in points_kmh_ms:
        v = v_kmh / 3.6
        s66 += v ** 6
        s22 += v ** 2
        sm22 += v ** -2
        rw3 += w * v ** 3
        rw1 += w / v
    det = s66 * sm22 - s22 * s22
    a = (rw3 * sm22 - s22 * rw1) / det
    b = (s66 * rw1 - s22 * rw3) / det
    return a, b


def derive_glider(g: dict) -> dict:
    """SI quantities used by the physics step.

    Returns A, B at the flying mass, the speed law, stall speed and the
    effective bank limit (which may be set by CLmax in constant_v mode).
    """
    pts = [(p["v_kmh"], p["sink_ms"]) for p in g["polar"]["points"]]
    a_ref, b_ref = fit_polar(pts)
    s = math.sqrt(g["mass_kg"] / g["polar"]["reference_mass_kg"])
    a = a_ref / s ** 2          # w_m(V) = s * w_ref(V / s)
    b = b_ref * s ** 2
    weight = g["mass_kg"] * G0
    rho, area = g["rho_kg_m3"], g["wing_area_m2"]
    vs1 = math.sqrt(2 * weight / (rho * area * g["cl_max"]))
    max_bank = g["max_bank_deg"] * DEG
    mode = g["speed_mode"]
    if mode == "constant_cl":
        v1 = g["thermal_speed_margin"] * vs1
        v0 = float("nan")
    elif mode == "constant_v":
        v0 = g["airspeed_kmh"] / 3.6
        v1 = float("nan")
        n_max = rho * area * v0 ** 2 * g["cl_max"] / (2 * weight)
        if n_max <= 1.0:
            raise ValueError("constant_v airspeed is below the 1-g stall speed")
        max_bank = min(max_bank, math.acos(1.0 / n_max))
    else:
        raise ValueError(f"unknown speed_mode {mode!r}")
    return {
        "mode": mode,
        "A": a,
        "B": b,
        "weight_N": weight,
        "vs1": vs1,
        "v1": v1,
        "v0": v0,
        "max_bank": max_bank,
        "roll_rate_max": g["roll_rate_max_deg_s"] * DEG,
        # speed dynamics (model.md 4.2): steady-state coupling to the constant-CL law and response time
        "kappa": float(g.get("speed_coupling", 1.0)),
        "v_ref": v1 / math.sqrt(math.cos(g.get("speed_ref_bank_deg", 45.0) * DEG)) if mode == "constant_cl" else v0,
        "t_resp": float(g.get("speed_response_tau_s", 0.0)),
    }


def speed(gd: dict, phi):
    """True airspeed at bank phi for the derived glider gd (works on arrays)."""
    import numpy as np

    if gd["mode"] == "constant_cl":
        v = gd["v1"] / np.sqrt(np.cos(phi))
        k = gd.get("kappa", 1.0)
        return v if k == 1.0 else gd["v_ref"] + k * (v - gd["v_ref"])
    return np.full_like(np.asarray(phi, dtype=float), gd["v0"])


def sink(gd: dict, v, phi):
    """Sink rate w_s = A V^3 + B n^2 / V, n = 1 / cos(phi), positive down."""
    import numpy as np

    n = 1.0 / np.cos(phi)
    return gd["A"] * v ** 3 + gd["B"] * n * n / v


def vario_steps(v: dict, dt: float) -> tuple[int, int]:
    """Integer dead-time steps and sample interval (in steps) for a vario."""
    nd = int(math.floor(v["dead_time_s"] / dt + 0.5))
    m = max(1, int(math.floor(1.0 / (v["sample_rate_hz"] * dt) + 0.5)))
    return nd, m
