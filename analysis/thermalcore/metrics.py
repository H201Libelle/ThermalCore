"""Centring metrics, shared by simulations and (later) sandbox flight logs."""
from __future__ import annotations

import numpy as np

from .sim import CentringResult


def turn_average(x: np.ndarray, dt: float, period: np.ndarray) -> np.ndarray:
    """Trailing moving average over one turn period, per column.

    NaN until the window holds one full turn of finite samples (the first
    period, and the wings-level approach of an entry run)."""
    out = np.full_like(x, np.nan, dtype=float)
    ok = np.isfinite(x)
    c = np.cumsum(np.vstack([np.zeros((1, x.shape[1])), np.where(ok, x, 0.0)]), axis=0)
    k = np.cumsum(np.vstack([np.zeros((1, x.shape[1]), int), ok.astype(int)]), axis=0)
    for j in range(x.shape[1]):
        w = max(1, int(round(period[j] / dt)))
        if w < x.shape[0]:
            full = (k[w + 1:, j] - k[1:-w, j]) == w
            out[w:, j] = np.where(full, (c[w + 1:, j] - c[1:-w, j]) / w, np.nan)
    return out


def first_crossing(t: np.ndarray, y: np.ndarray, level) -> np.ndarray:
    """First time each column of y drops below level (NaN if never), linearly interpolated."""
    level = np.broadcast_to(np.asarray(level, float), (y.shape[1],))
    out = np.full(y.shape[1], np.nan)
    for j in range(y.shape[1]):
        below = np.nonzero(y[:, j] < level[j])[0]
        below = below[below > 0]
        if below.size:
            i = below[0]
            y0, y1 = y[i - 1, j], y[i, j]
            if np.isnan(y0):
                out[j] = t[i]
            else:
                out[j] = t[i - 1] + (t[i] - t[i - 1]) * (y0 - level[j]) / (y0 - y1)
    return out


def summarise(res: CentringResult, d0: float | None, d_target: float = 20.0, tail: float = 30.0) -> dict:
    """Per-flight metrics.

    climb_ratio   mean climb over the run / climb of a perfectly centred circle
    t_target      first time the turn-averaged offset is below d_target (s)
    d_tail        mean turn-averaged offset over the last `tail` seconds (m)
    decay_rate    ln(0.7/0.3) / (t(0.3 d0) - t(0.7 d0)) of the turn-averaged offset (1/s);
                  d0 None (entry runs): the first turn-averaged offset after the turn-in
    precession    mean rate of change of the offset bearing over the same window (rad/s,
                  positive clockwise seen from above, i.e. in the sense of a right turn)
    """
    t, dt = res.t, res.dt_record
    dbar = turn_average(res.d, dt, res.turn_period)
    duration = t[-1] - t[0]
    climb = (res.h[-1] - res.h[0]) / duration
    if d0 is None:
        ref = np.array([col[np.isfinite(col)][0] if np.isfinite(col).any() else np.nan for col in dbar.T])
    else:
        ref = np.full(dbar.shape[1], float(d0))
    t07 = first_crossing(t, dbar, 0.7 * ref)
    t03 = first_crossing(t, dbar, 0.3 * ref)
    decay = np.log(0.7 / 0.3) / (t03 - t07)
    # bearing of the circle centre as seen from the core (from north, clockwise positive)
    ang = np.unwrap(np.arctan2(res.cx, res.cy), axis=0)
    prec = np.full(res.d.shape[1], np.nan)
    for j in range(res.d.shape[1]):
        if np.isfinite(t07[j]) and np.isfinite(t03[j]):
            i0, i1 = np.searchsorted(t, [t07[j], t03[j]])
            prec[j] = (ang[i1, j] - ang[i0, j]) / (t[i1] - t[i0])
    tail_mask = t >= t[-1] - tail
    return {
        "climb": climb,
        "climb_ratio": climb / res.w_centred,
        "t_target": first_crossing(t, dbar, d_target),
        "d_tail": np.nanmean(dbar[tail_mask], axis=0),
        "decay_rate": decay,
        "precession": prec,
    }
