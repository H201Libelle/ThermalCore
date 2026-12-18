"""Scenarios built on model.Flight and pilot.ReichmannPilot."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import rng
from .model import Config, Flight, thermal_profile
from .params import G0
from .pilot import ReichmannPilot


@dataclass
class CentringResult:
    t: np.ndarray            # (T,) s
    d: np.ndarray            # (T, N) distance circle centre -> core, m
    cx: np.ndarray           # (T, N) circle centre relative to the core, m
    cy: np.ndarray
    h: np.ndarray            # (T, N) altitude above start, m
    phi: np.ndarray          # (T, N) bank, rad
    display: np.ndarray      # (T, N) vario display, m/s
    w_te: np.ndarray         # (T, N) true TE climb, m/s
    w_centred: np.ndarray    # (N,) climb of a perfectly centred circle at nominal bank, m/s
    turn_period: np.ndarray  # (N,) s, at nominal bank
    dt_record: float


def centring_run(configs: list[Config], pilots: list[dict], *, dt: float = 1 / 60,
                 duration: float = 120.0, d0: float = 60.0, record_dt: float = 0.1) -> CentringResult:
    """Start every flight already circling at nominal bank, circle centre d0 from the core.

    Bearing of the offset and the starting point on the circle are drawn from
    each config's seed (stream STREAM_START), so seed s gives the same
    geometry whatever the instrument.
    """
    fl = Flight(configs, dt)
    pl = ReichmannPilot(pilots, dt)
    n = fl.n

    st = np.concatenate([rng.stream_seed(c.seed, rng.STREAM_START) for c in configs])
    beta = 2 * math.pi * rng.uniform(st)          # bearing core -> circle centre
    chi0 = 2 * math.pi * rng.uniform(st)          # initial heading
    cx0 = np.array([c.thermal["centre_m"][0] for c in configs]) + d0 * np.sin(beta)
    cy0 = np.array([c.thermal["centre_m"][1] for c in configs]) + d0 * np.cos(beta)

    phi0 = pl.sign * pl.phi0
    v = fl.speed(phi0)
    r_signed = v / (G0 * np.tan(phi0) / v)
    x0 = cx0 - r_signed * np.cos(chi0)
    y0 = cy0 + r_signed * np.sin(chi0)
    fl.reset(x0, y0, chi0, phi0, h=0.0, vario_init=None)
    pl.reset(np.where(pl.use_truth, fl.w_te, fl.display))

    r0 = np.abs(r_signed)
    w_centred = np.array([float(thermal_profile(c.thermal, r)) for c, r in zip(configs, r0)]) - fl.sink(v, phi0)
    turn_period = 2 * math.pi * r0 / v

    steps = int(round(duration / dt))
    every = max(1, int(round(record_dt / dt)))
    rec = {k: [] for k in ("t", "cx", "cy", "h", "phi", "display", "w_te")}

    def record():
        cx, cy = fl.circle_centre()
        rec["t"].append(fl.t)
        rec["cx"].append(cx)
        rec["cy"].append(cy)
        rec["h"].append(fl.h.copy())
        rec["phi"].append(fl.phi.copy())
        rec["display"].append(fl.display.copy())
        rec["w_te"].append(fl.w_te.copy())

    record()
    for i in range(steps):
        fl.step(pl.command(fl))
        if (i + 1) % every == 0:
            record()

    out = {k: np.array(v_) for k, v_ in rec.items()}
    core = np.array([c.thermal["centre_m"] for c in configs], dtype=float)
    cx, cy = out["cx"] - core[:, 0], out["cy"] - core[:, 1]
    return CentringResult(t=out["t"], d=np.hypot(cx, cy), cx=cx, cy=cy, h=out["h"], phi=out["phi"],
                          display=out["display"], w_te=out["w_te"], w_centred=w_centred,
                          turn_period=turn_period, dt_record=every * dt)


def game_start(fl: Flight, seeds, offset: float = 190.0, altitude: float = 1000.0) -> dict:
    """Sandbox launch geometry (mirror of TCPhysics.gameStart): wings level, offset m from the core."""
    st = np.concatenate([rng.stream_seed(s, rng.STREAM_START) for s in np.atleast_1d(seeds)])
    bearing = 2 * math.pi * rng.uniform(st)
    off = (rng.uniform(st) - 0.5) * 80 * math.pi / 180
    cx = np.array([th["centre_m"][0] for th in fl.thermals])
    cy = np.array([th["centre_m"][1] for th in fl.thermals])
    x = cx + np.sin(bearing) * offset
    y = cy + np.cos(bearing) * offset
    fl.reset(x, y, bearing + math.pi + off, 0.0, h=altitude, vario_init=0.0)
    return {"x": x, "y": y, "chi": fl.chi.copy(), "phi": np.zeros(fl.n), "h": np.full(fl.n, altitude)}
