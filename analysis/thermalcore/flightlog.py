"""Sandbox flight logs (format 'thermalcore-flight-log').

v2 logs carry the seed, every parameter, the launch state and the roll-command
events, so `replay` reproduces the flight step by step with the reference
model, at the full 120 Hz, and checks it against the 10 Hz samples the game
recorded. v1 logs (no events) can still be summarised from their samples.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .model import Config, Flight, thermal_profile
from .params import DEG, G0
from .metrics import first_crossing

FIELDS_V2 = ["t_s", "x_m", "y_m", "h_m", "bank_deg", "heading_deg", "tas_ms",
             "w_air_ms", "w_te_ms", "vario_ms", "roll_input"]


def load(path) -> dict:
    with open(path, encoding="utf-8") as fh:
        log = json.load(fh)
    if log.get("format") != "thermalcore-flight-log":
        raise ValueError(f"{path}: not a thermalcore flight log")
    log["_samples"] = np.array(log["samples"], dtype=float)
    log["_col"] = {name: i for i, name in enumerate(log["fields"])}
    return log


def column(log: dict, name: str) -> np.ndarray:
    return log["_samples"][:, log["_col"][name]]


@dataclass
class Replay:
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    h: np.ndarray
    phi: np.ndarray
    chi: np.ndarray
    v: np.ndarray
    w_air: np.ndarray
    w_te: np.ndarray
    display: np.ndarray
    max_sample_error: dict   # largest |replay - logged| per logged field


def replay(log: dict) -> Replay:
    """Re-fly a v2 log with the Python reference model and compare with its samples."""
    if log.get("version", 1) < 2:
        raise ValueError("replay needs a v2 log (roll_events); v1 logs can only be summarised")
    p = log["params"]
    fl = Flight([Config(p["thermal"], p["glider"], p["turbulence"], p["vario"], seed=int(log["seed"]))],
                log["dt"])
    s0 = log["start"]
    fl.reset(s0["x"], s0["y"], s0["chi"], s0["phi"], h=s0["h"], vario_init=0.0)
    p_max = fl.p_max[0]
    events = sorted(log["roll_events"])
    ev_i, cmd = 0, 0.0
    n = int(log["steps"])
    out = {k: np.empty(n + 1) for k in ("t", "x", "y", "h", "phi", "chi", "v", "w_air", "w_te", "display")}

    def put(i):
        out["t"][i] = fl.t
        for k, attr in (("x", "x"), ("y", "y"), ("h", "h"), ("phi", "phi"), ("chi", "chi"), ("v", "v"),
                        ("w_air", "w_air"), ("w_te", "w_te"), ("display", "display")):
            out[k][i] = getattr(fl, attr)[0]

    put(0)
    for k in range(n):
        while ev_i < len(events) and events[ev_i][0] <= k:
            cmd = float(events[ev_i][1])
            ev_i += 1
        fl.step(np.array([cmd * p_max]))
        put(k + 1)

    # compare with the logged samples at their step indices
    t_log = column(log, "t_s")
    idx = np.rint(t_log / log["dt"]).astype(int)
    idx = idx[idx <= n]
    m = len(idx)
    pairs = {"x_m": out["x"], "y_m": out["y"], "h_m": out["h"], "bank_deg": out["phi"] / DEG,
             "tas_ms": out["v"], "w_air_ms": out["w_air"], "w_te_ms": out["w_te"], "vario_ms": out["display"]}
    err = {}
    for name, series in pairs.items():
        # samples are rounded to 3-4 decimals in the game; the error floor is that rounding
        err[name] = float(np.max(np.abs(series[idx] - column(log, name)[:m]))) if m else float("nan")
    return Replay(max_sample_error=err, **out)


def circle_centre(x, y, chi, phi, v):
    """Centre of curvature of a coordinated turn; NaN when |bank| < 5 deg."""
    omega = G0 * np.tan(phi) / v
    with np.errstate(divide="ignore", invalid="ignore"):
        r = np.where(np.abs(phi) > 5 * DEG, v / omega, np.nan)
    return x + r * np.cos(chi), y - r * np.sin(chi)


def summarise(log: dict, nominal_bank_deg: float = 45.0, d_target: float = 20.0) -> dict:
    """Metrics of one human flight, from the logged 10 Hz samples."""
    t = column(log, "t_s")
    x, y, h = column(log, "x_m"), column(log, "y_m"), column(log, "h_m")
    phi = column(log, "bank_deg") * DEG
    chi = column(log, "heading_deg") * DEG
    v = column(log, "tas_ms")
    th = log["params"]["thermal"]
    cx, cy = circle_centre(x, y, chi, phi, v)
    d = np.hypot(cx - th["centre_m"][0], cy - th["centre_m"][1])
    circling = np.abs(phi) > 20 * DEG
    # reference: perfectly centred circle at the nominal bank, no turbulence
    from .params import derive_glider
    from .analytic import turn
    gd = derive_glider(log["params"]["glider"])
    ts = turn(gd, nominal_bank_deg * DEG)
    n = 1 / math.cos(nominal_bank_deg * DEG)
    w_centred = float(thermal_profile(th, ts["R"])) - (gd["A"] * ts["V"] ** 3 + gd["B"] * n * n / ts["V"])
    duration = t[-1] - t[0] if len(t) > 1 else float("nan")
    climb = (h[-1] - h[0]) / duration
    # turn-averaged offset while circling
    dt = float(np.median(np.diff(t))) if len(t) > 1 else 0.1
    w = max(1, int(round(ts["period"] / dt)))
    d_c = np.where(circling, d, np.nan)
    dbar = np.array([np.nanmean(d_c[max(0, i - w + 1):i + 1]) if np.any(np.isfinite(d_c[max(0, i - w + 1):i + 1]))
                     else np.nan for i in range(len(t))])
    tail = t >= t[-1] - 30
    return {
        "seed": log["seed"], "vario": log["params"]["vario"]["id"], "turbulence": log["params"]["turbulence"]["id"],
        "duration_s": float(duration), "gain_m": float(h[-1] - h[0]), "climb_ms": float(climb),
        "climb_ratio": float(climb / w_centred), "w_centred_ms": w_centred,
        "circling_fraction": float(np.mean(circling)),
        "mean_bank_circling_deg": float(np.degrees(np.mean(np.abs(phi[circling])))) if circling.any() else float("nan"),
        "t_target_s": float(first_crossing(t, dbar[:, None], d_target)[0]),
        "d_tail_m": float(np.nanmean(dbar[tail])) if np.any(np.isfinite(dbar[tail])) else float("nan"),
        "t": t, "d": d, "dbar": dbar, "cx": cx, "cy": cy,
    }


def fit_reichmann(log: dict, delays=np.arange(0.0, 2.01, 0.1), tau_d: float = 0.5) -> dict:
    """Fit |bank| = phi0 - k * D[vario](t - T) over circling samples, for each delay T.

    D is the same derivative filter as the pilot model. Returns the delay with
    the best R^2, and the gain k (rad per m/s^2). A first look at how a human
    pilot uses the needle; it needs several minutes of circling to mean much.
    """
    t = column(log, "t_s")
    dt = float(np.median(np.diff(t)))
    w = column(log, "vario_ms")
    a = 1 - math.exp(-dt / tau_d)
    z = np.empty_like(w)
    z[0] = w[0]
    for i in range(1, len(w)):
        z[i] = z[i - 1] + (w[i] - z[i - 1]) * a
    rate = (w - z) / tau_d
    bank = np.abs(column(log, "bank_deg") * DEG)
    best = None
    for T in delays:
        s = int(round(T / dt))
        r = np.roll(rate, s)
        r[:s] = np.nan
        ok = np.isfinite(r) & (bank > 20 * DEG)
        if ok.sum() < 50:
            continue
        A = np.c_[np.ones(ok.sum()), -r[ok]]
        coef, *_ = np.linalg.lstsq(A, bank[ok], rcond=None)
        resid = bank[ok] - A @ coef
        r2 = 1 - resid.var() / bank[ok].var() if bank[ok].var() > 0 else float("nan")
        if best is None or r2 > best["r2"]:
            best = {"delay_s": float(T), "phi0_deg": float(np.degrees(coef[0])), "k_rad_per_ms2": float(coef[1]),
                    "r2": float(r2), "n": int(ok.sum())}
    return best or {"delay_s": float("nan"), "phi0_deg": float("nan"), "k_rad_per_ms2": float("nan"),
                    "r2": float("nan"), "n": 0}
