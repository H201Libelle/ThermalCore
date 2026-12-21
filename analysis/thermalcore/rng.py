"""Seeded random streams, bit-identical to web/src/physics.js.

mulberry32 is a 32-bit generator that is trivial to write identically in
JavaScript (Math.imul) and numpy (uint32 wrap-around). It is not a
cryptographic or high-quality statistical generator; it is used here so that a
thermal seed played in the browser can be replayed exactly in Python.
"""
from __future__ import annotations

import math

import numpy as np

U32 = np.uint32
STREAM_TURBULENCE = 1
STREAM_VARIO_NOISE = 2
STREAM_START = 3
STREAM_FIELD = 4
STREAM_SPEED = 5      # pilot's airspeed-hold error (glider speed_error_*)
STREAM_SHAPE = 6      # amorphous thermal lobes (thermal shape.seed, not the flight seed)


def stream_seed(seed, stream: int) -> np.ndarray:
    """Independent stream state from a user seed: (seed*0x9E3779B1 + k*0x85EBCA77) mod 2^32."""
    s = np.asarray(seed, dtype=np.uint64) & 0xFFFFFFFF
    v = (s * 0x9E3779B1 + stream * 0x85EBCA77) & 0xFFFFFFFF
    return np.atleast_1d(v.astype(np.uint32))


def uniform(state: np.ndarray, mask: np.ndarray | None = None) -> np.ndarray:
    """Advance the (masked) states in place; return U[0, 1) for every element.

    Elements outside the mask are not advanced and get NaN.
    """
    with np.errstate(over="ignore"):
        if mask is None:
            state += U32(0x6D2B79F5)
            a = state
        else:
            state[mask] += U32(0x6D2B79F5)
            a = state[mask]
        t = (a ^ (a >> U32(15))) * (a | U32(1))
        t = (t + (t ^ (t >> U32(7))) * (t | U32(61))) ^ t
        u = (t ^ (t >> U32(14))).astype(np.float64) / 4294967296.0
    if mask is None:
        return u
    out = np.full(state.shape, np.nan)
    out[mask] = u
    return out


def normal(state: np.ndarray, mask: np.ndarray | None = None) -> np.ndarray:
    """Box-Muller from two consecutive uniforms (the second sine branch is discarded)."""
    u1 = uniform(state, mask)
    u2 = uniform(state, mask)
    return np.sqrt(-2.0 * np.log(1.0 - u1)) * np.cos(2.0 * math.pi * u2)
