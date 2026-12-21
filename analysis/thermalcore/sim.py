"""Scenarios built on model.Flight and pilot.TechniquePilot."""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import rng
from .model import Config, Flight, thermal_profile
from .params import DEG, G0
from .pilot import TechniquePilot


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
    t_entry: np.ndarray = None  # (N,) s, time the pilot turned in (entry start; NaN otherwise)
    t_tighten: np.ndarray = None  # (N,) s, time of the one-shot tighten (NaN if it never fired)
    n_rollins: np.ndarray = None  # (N,) switch technique: roll-ins to the tight bank (0 without it)
    t_first_rollin: np.ndarray = None  # (N,) s, first roll-in (NaN if none)
    t_tight: np.ndarray = None    # (N,) s, time spent in the tight phase
    phase: np.ndarray = None      # (T, N) switch phase 0 Reichmann, 1 probe, 2 tight (None without it)
    v: np.ndarray = None          # (T, N) airspeed, m/s (energy height h + v^2 / 2g)


def centring_run(configs: list[Config], pilots: list[dict], *, dt: float = 1 / 60,
                 duration: float = 120.0, d0: float = 60.0, record_dt: float = 0.1,
                 entry: dict | None = None, wind_relative=None) -> CentringResult:
    """Start every flight already circling at nominal bank, circle centre d0 from the core.

    Bearing of the offset and the starting point on the circle are drawn from
    each config's seed (stream STREAM_START), so seed s gives the same
    geometry whatever the instrument.

    entry = {"miss_m", "lead_m", "threshold_ms", "direction"} starts instead
    wings level, lead_m before the point where a straight track passes miss_m
    from the core (track bearing and side from the same two draws); the pilot
    turns when the perceived reading exceeds threshold_ms, "toward" the core's
    side or "away" from it (TechniquePilot.begin_entry). d0 is then unused.

    wind_relative turns each thermal's wind with the geometry: "head", "tail",
    "core_side", "far_side" (the wind blows from ahead, behind, the side the
    core is on, the other side) or a bearing in degrees clockwise from the track
    (entry) or from the core -> circle-centre bearing (circling start). None
    keeps wind.from_deg.
    """
    fl = Flight(configs, dt)
    n = fl.n
    sign = np.array([1.0 if p["turn_direction"] == "right" else -1.0 for p in pilots])
    phi_nom = sign * np.array([p["bank_nominal_deg"] * DEG for p in pilots])
    v_nom = fl.speed(phi_nom)
    period_nom = 2 * math.pi * v_nom / (G0 * np.abs(np.tan(phi_nom)))
    pl = TechniquePilot(pilots, dt, turn_period=period_nom)

    st = np.concatenate([rng.stream_seed(c.seed, rng.STREAM_START) for c in configs])
    beta = 2 * math.pi * rng.uniform(st)          # bearing core -> circle centre
    chi0 = 2 * math.pi * rng.uniform(st)          # initial heading
    cx0 = np.array([c.thermal["centre_m"][0] for c in configs]) + d0 * np.sin(beta)
    cy0 = np.array([c.thermal["centre_m"][1] for c in configs]) + d0 * np.cos(beta)

    phi0 = pl.sign * pl.phi0
    v = fl.speed(phi0)
    r_signed = v / (G0 * np.tan(phi0) / v)
    core = np.array([c.thermal["centre_m"] for c in configs], dtype=float)
    side = np.where(chi0 < math.pi, 1.0, -1.0)               # core right (+1) or left (-1) of the track
    if wind_relative is not None:
        rel = {"head": 0.0, "tail": 180.0, "core_side": 90.0 * side, "far_side": -90.0 * side}.get(wind_relative) \
            if isinstance(wind_relative, str) else float(wind_relative)
        if rel is None:
            raise ValueError(f"unknown wind_relative {wind_relative!r}")
        fl.wind_from = np.mod(np.degrees(beta) + rel, 360.0) * np.ones(n)
    if entry is None:
        x0 = cx0 - r_signed * np.cos(chi0)
        y0 = cy0 + r_signed * np.sin(chi0)
        fl.reset(x0, y0, chi0, phi0, h=0.0, vario_init=None)
    else:
        hx, hy = np.sin(beta), np.cos(beta)                  # track direction
        nx, ny = np.cos(beta), -np.sin(beta)                 # right-hand normal
        miss, lead = entry["miss_m"], entry["lead_m"]
        x0 = core[:, 0] - side * miss * nx - lead * hx
        y0 = core[:, 1] - side * miss * ny - lead * hy
        fl.reset(x0, y0, beta, np.zeros(n), h=0.0, vario_init=None)
    pl.reset(np.where(pl.use_truth, fl.w_te, fl.display), seat0=fl.w_air + fl.w_gust)
    if entry is not None:
        pl.begin_entry(entry["threshold_ms"], entry["direction"], core)

    r0 = np.abs(r_signed)
    w_centred = np.array([float(thermal_profile(c.thermal, r)) for c, r in zip(configs, r0)]) - fl.sink(v, phi0)
    turn_period = 2 * math.pi * r0 / v

    steps = int(round(duration / dt))
    every = max(1, int(round(record_dt / dt)))
    rec = {k: [] for k in ("t", "cx", "cy", "h", "phi", "display", "w_te", "phase", "v")}

    def record():
        cx, cy = fl.circle_centre()
        rec["t"].append(fl.t)
        rec["cx"].append(cx)
        rec["cy"].append(cy)
        rec["h"].append(fl.h.copy())
        rec["phi"].append(fl.phi.copy())
        rec["display"].append(fl.display.copy())
        rec["w_te"].append(fl.w_te.copy())
        rec["v"].append(np.broadcast_to(fl.v, (n,)).copy())
        if pl.has_switch:
            rec["phase"].append(np.where(pl.sw, pl.sw_phase, 0))

    record()
    for i in range(steps):
        fl.step(pl.command(fl))
        if (i + 1) % every == 0:
            record()

    out = {k: np.array(v_) for k, v_ in rec.items()}
    if pl.has_switch:
        sw_stats = dict(n_rollins=pl.sw_count.copy(), t_first_rollin=pl.sw_t_first.copy(),
                        t_tight=pl.sw_time_tight.copy(), phase=out["phase"])
    else:
        sw_stats = dict(n_rollins=np.zeros(n, dtype=int), t_first_rollin=np.full(n, np.nan),
                        t_tight=np.zeros(n), phase=None)
    if entry is not None:
        # no circle until the turn is established: |bank| first reaches 0.8 of nominal after the turn-in
        # (while rolling in, the instantaneous centre of curvature is far away and means nothing)
        est = (out["t"][:, None] >= pl.t_entry[None, :]) & (np.abs(out["phi"]) >= 0.8 * pl.phi0[None, :])
        before = np.cumsum(est, axis=0) == 0
        out["cx"] = np.where(before, np.nan, out["cx"])
        out["cy"] = np.where(before, np.nan, out["cy"])
    cx, cy = out["cx"] - core[:, 0], out["cy"] - core[:, 1]
    return CentringResult(t=out["t"], d=np.hypot(cx, cy), cx=cx, cy=cy, h=out["h"], phi=out["phi"],
                          display=out["display"], w_te=out["w_te"], w_centred=w_centred,
                          turn_period=turn_period, dt_record=every * dt, t_entry=pl.t_entry.copy(), t_tighten=pl.t_tighten.copy(),
                          v=out["v"], **sw_stats)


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
