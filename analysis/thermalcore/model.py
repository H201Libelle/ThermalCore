"""Reference physics: thermal, glider, turbulence and variometer, batched.

One `Flight` holds N independent flights (one per configuration and seed) as
numpy arrays and advances them together with `step(p_cmd)`. The order of
operations inside `step` is the specification (spec/model.md, section 6) and
web/src/physics.js follows it line for line.

Units: SI throughout. Frame: x east, y north, heading chi from north,
clockwise positive; bank phi positive to the right (clockwise turn).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from . import rng
from .params import G0, derive_glider, vario_steps

TWO_PI = 2.0 * math.pi


# --------------------------------------------------------------------- air
def thermal_w(th: dict, x, y):
    """Vertical air velocity of a gauss_ring thermal at (x, y), m/s, up positive."""
    if th["model"] != "gauss_ring":
        raise ValueError(f"unknown thermal model {th['model']!r}")
    dx = x - th["centre_m"][0]
    dy = y - th["centre_m"][1]
    r2 = dx * dx + dy * dy
    core = th["core_strength_ms"] * np.exp(-r2 / (2.0 * th["core_sigma_m"] ** 2))
    d = np.sqrt(r2) - th["ring_radius_m"]
    ring = th["ring_strength_ms"] * np.exp(-(d * d) / (2.0 * th["ring_sigma_m"] ** 2))
    return core - ring


def make_field(turb: dict, seed: int) -> dict:
    """Spatially frozen turbulence: random Fourier modes drawn from stream STREAM_FIELD.

    u(x, y) = sigma sqrt(2/M) sum_i cos(kx_i x + ky_i y + phase_i). With wave
    vectors k ~ N(0, I/L^2) the covariance is sigma^2 exp(-r^2 / 2L^2)
    ('gaussian'); with k = g / (L |s|), g ~ N(0, I), s ~ N(0, 1) (a 2-D Cauchy)
    it is sigma^2 exp(-r/L) ('exponential'). Modes are drawn whatever sigma is,
    so one seed gives the same field shape at every level.
    """
    m = int(turb["field_modes"])
    length = turb["field_length_m"]
    cov = turb["field_covariance"]
    if cov not in ("gaussian", "exponential"):
        raise ValueError(f"unknown field_covariance {cov!r}")
    st = rng.stream_seed(seed, rng.STREAM_FIELD)
    kx, ky, ph = np.zeros(m), np.zeros(m), np.zeros(m)
    for i in range(m):
        gx = float(rng.normal(st)[0])
        gy = float(rng.normal(st)[0])
        scale = 1.0 / length
        if cov == "exponential":
            scale /= abs(float(rng.normal(st)[0]))
        kx[i], ky[i] = gx * scale, gy * scale
        ph[i] = 2.0 * math.pi * float(rng.uniform(st)[0])
    amp = turb["field_sigma_ms"] * math.sqrt(2.0 / m) if m > 0 else 0.0
    return {"kx": kx, "ky": ky, "phase": ph, "amp": amp}


def field_w(field: dict, x, y):
    """Frozen-field vertical velocity at (x, y); x, y may be arrays of equal shape."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    if field["amp"] == 0.0 or field["kx"].size == 0:
        return np.zeros_like(x)
    arg = np.multiply.outer(x, field["kx"]) + np.multiply.outer(y, field["ky"]) + field["phase"]
    return field["amp"] * np.cos(arg).sum(axis=-1)


def thermal_profile(th: dict, r):
    """Radial profile w(r) of an axisymmetric thermal."""
    return thermal_w(th, th["centre_m"][0] + np.asarray(r, dtype=float), th["centre_m"][1])


# ------------------------------------------------------------- configuration
@dataclass
class Config:
    thermal: dict
    glider: dict
    turbulence: dict
    vario: dict
    seed: int = 1


def _stack(values, dtype=float):
    return np.array(values, dtype=dtype)


class Flight:
    """N flights advanced in lock-step with a fixed time step dt."""

    def __init__(self, configs: list[Config], dt: float):
        self.dt = float(dt)
        self.n = n = len(configs)
        self.cfg = configs
        # Each thermal is evaluated per element group; store per-element copies.
        self.thermals = [c.thermal for c in configs]
        self._same_thermal = all(t is configs[0].thermal or t == configs[0].thermal for t in self.thermals)

        gds = [derive_glider(c.glider) for c in configs]
        self.gd = gds
        self.mode_cl = _stack([gd["mode"] == "constant_cl" for gd in gds], bool)
        self.v1 = _stack([gd["v1"] for gd in gds])
        self.v0 = _stack([gd["v0"] for gd in gds])
        self.A = _stack([gd["A"] for gd in gds])
        self.B = _stack([gd["B"] for gd in gds])
        self.max_bank = _stack([gd["max_bank"] for gd in gds])
        self.p_max = _stack([gd["roll_rate_max"] for gd in gds])

        self.turb_sigma = _stack([c.turbulence["path_sigma_ms"] for c in configs])
        self.turb_len = _stack([c.turbulence["path_length_m"] for c in configs])
        # frozen field: (N, M) mode arrays; flights without a field get zero amplitude
        fields = [make_field(c.turbulence, c.seed) for c in configs]
        m = max(f["kx"].size for f in fields)
        self.f_kx, self.f_ky, self.f_ph = np.zeros((n, m)), np.zeros((n, m)), np.zeros((n, m))
        self.f_amp = np.zeros(n)
        for i, f in enumerate(fields):
            k = f["kx"].size
            self.f_kx[i, :k], self.f_ky[i, :k], self.f_ph[i, :k] = f["kx"], f["ky"], f["phase"]
            self.f_amp[i] = f["amp"]
        self.f_mask = np.zeros((n, m), bool)
        for i, f in enumerate(fields):
            self.f_mask[i, :f["kx"].size] = True
        self._has_field = bool(np.any(self.f_amp != 0.0))

        v = [c.vario for c in configs]
        steps = [vario_steps(vv, dt) for vv in v]
        self.nd = _stack([s[0] for s in steps], int)
        self.m_samp = _stack([s[1] for s in steps], int)
        self.noise = _stack([vv["noise_sigma_ms"] for vv in v])
        self.bias = _stack([vv["bias_ms"] for vv in v])
        self.scale = _stack([vv["scale_error"] for vv in v])
        self.k_te = _stack([vv["te_compensation"] for vv in v])
        tau = _stack([vv["tau_s"] for vv in v])
        self.alpha1 = np.where(tau > 0, 1.0 - np.exp(-dt / np.where(tau > 0, tau, 1.0)), 1.0)
        self.has_needle = _stack([vv["needle"] is not None for vv in v], bool)
        self.wn = _stack([TWO_PI * vv["needle"]["natural_freq_hz"] if vv["needle"] else 0.0 for vv in v])
        self.zeta = _stack([vv["needle"]["damping"] if vv["needle"] else 0.0 for vv in v])
        self.quant = _stack([vv["quantization_ms"] for vv in v])

        seeds = [c.seed for c in configs]
        self.rng_turb = np.concatenate([rng.stream_seed(s, rng.STREAM_TURBULENCE) for s in seeds])
        self.rng_noise = np.concatenate([rng.stream_seed(s, rng.STREAM_VARIO_NOISE) for s in seeds])

        self.buf_len = int(self.nd.max()) + 1
        z = np.zeros(n)
        self.x, self.y, self.chi, self.phi = z.copy(), z.copy(), z.copy(), z.copy()
        self.v, self.h, self.u, self.u_field = z.copy(), z.copy(), z.copy(), z.copy()
        self.w_air, self.w_s, self.w_te, self.s_in = z.copy(), z.copy(), z.copy(), z.copy()
        self.held, self.y1, self.y2, self.y2dot, self.display = z.copy(), z.copy(), z.copy(), z.copy(), z.copy()
        self.buf = np.zeros((n, self.buf_len))
        self.k = 0
        self.t = 0.0

    # ----------------------------------------------------------- glider laws
    def speed(self, phi):
        return np.where(self.mode_cl, self.v1 / np.sqrt(np.cos(phi)), self.v0)

    def sink(self, v, phi):
        n = 1.0 / np.cos(phi)
        return self.A * v ** 3 + self.B * n * n / v

    def field(self, x, y):
        """Frozen-field component at each flight's own position."""
        if not self._has_field:
            return np.zeros(self.n)
        arg = self.f_kx * x[:, None] + self.f_ky * y[:, None] + self.f_ph
        return self.f_amp * np.where(self.f_mask, np.cos(arg), 0.0).sum(axis=1)

    def air(self, x, y):
        if self._same_thermal:
            return thermal_w(self.thermals[0], x, y)
        return np.array([thermal_w(th, xi, yi) for th, xi, yi in zip(self.thermals, x, y)])

    # ------------------------------------------------------------ initialise
    def reset(self, x, y, chi, phi, h=0.0, vario_init=None):
        """Place every flight. Draws the stationary initial turbulence value.

        vario_init: value loaded into every vario state (delay line, filters,
        display). None means the true TE climb rate at the start point.
        """
        n = self.n
        self.x = np.broadcast_to(np.asarray(x, float), (n,)).copy()
        self.y = np.broadcast_to(np.asarray(y, float), (n,)).copy()
        self.chi = np.mod(np.broadcast_to(np.asarray(chi, float), (n,)).copy(), TWO_PI)
        self.phi = np.clip(np.broadcast_to(np.asarray(phi, float), (n,)).copy(), -self.max_bank, self.max_bank)
        self.h = np.broadcast_to(np.asarray(h, float), (n,)).copy()
        self.v = self.speed(self.phi)
        self.u = self.turb_sigma * rng.normal(self.rng_turb)
        self.u_field = self.field(self.x, self.y)
        self.w_air = self.air(self.x, self.y) + self.u + self.u_field
        self.w_s = self.sink(self.v, self.phi)
        self.w_te = self.w_air - self.w_s
        self.s_in = self.w_te.copy()
        init = self.w_te.copy() if vario_init is None else np.broadcast_to(np.asarray(vario_init, float), (n,)).copy()
        self.buf[:] = init[:, None]
        self.held = init.copy()
        self.y1 = init.copy()
        self.y2 = init.copy()
        self.y2dot = np.zeros(n)
        self.display = self._quantise(init)
        self.k = 0
        self.t = 0.0

    def _quantise(self, y):
        q = np.where(self.quant > 0, self.quant, 1.0)
        return np.where(self.quant > 0, q * np.floor(y / q + 0.5), y)

    # ------------------------------------------------------------------ step
    def step(self, p_cmd):
        """Advance every flight by dt with roll-rate command p_cmd (rad/s)."""
        dt = self.dt
        # 1. roll
        p = np.clip(p_cmd, -self.p_max, self.p_max)
        self.phi = np.clip(self.phi + p * dt, -self.max_bank, self.max_bank)
        # 2. speed law
        v_old = self.v
        self.v = self.speed(self.phi)
        # 3. heading, 4. position (semi-implicit Euler: new heading, new speed)
        omega = G0 * np.tan(self.phi) / self.v
        self.chi = np.mod(self.chi + omega * dt, TWO_PI)
        self.x = self.x + self.v * np.sin(self.chi) * dt
        self.y = self.y + self.v * np.cos(self.chi) * dt
        # 5. turbulence: Gauss-Markov in distance flown (+ frozen field in 6.)
        a = np.exp(-self.v * dt / self.turb_len)
        self.u = a * self.u + self.turb_sigma * np.sqrt(1.0 - a * a) * rng.normal(self.rng_turb)
        # 6.-8. air (thermal + path turbulence + frozen field), sink, energy
        self.u_field = self.field(self.x, self.y)
        self.w_air = self.air(self.x, self.y) + self.u + self.u_field
        self.w_s = self.sink(self.v, self.phi)
        dek = (self.v * self.v - v_old * v_old) / (2.0 * G0)
        self.h = self.h + (self.w_air - self.w_s) * dt - dek
        self.w_te = self.w_air - self.w_s
        # 9. what the pressure port sees
        self.s_in = self.w_te - (1.0 - self.k_te) * dek / dt
        # 10. variometer
        self._vario_step()
        self.k += 1
        self.t = self.k * dt

    def _vario_step(self):
        dt, k, n = self.dt, self.k, self.n
        # dead time
        self.buf[:, k % self.buf_len] = self.s_in
        delayed = self.buf[np.arange(n), (k - self.nd) % self.buf_len]
        # sample and hold
        mask = (k % self.m_samp) == 0
        if mask.any():
            z = rng.normal(self.rng_noise, mask)
            sample = (1.0 + self.scale) * delayed + self.bias + self.noise * z
            self.held = np.where(mask, sample, self.held)
        # first-order lag
        self.y1 = self.y1 + (self.held - self.y1) * self.alpha1
        # optional second-order needle (semi-implicit Euler)
        acc = self.wn * self.wn * (self.y1 - self.y2) - 2.0 * self.zeta * self.wn * self.y2dot
        y2dot = self.y2dot + acc * dt
        y2 = self.y2 + y2dot * dt
        self.y2dot = np.where(self.has_needle, y2dot, 0.0)
        self.y2 = np.where(self.has_needle, y2, self.y1)
        self.display = self._quantise(self.y2)

    # ----------------------------------------------------------- diagnostics
    def circle_centre(self):
        """Instantaneous centre of curvature (m). NaN when wings are level."""
        omega = G0 * np.tan(self.phi) / self.v
        with np.errstate(divide="ignore", invalid="ignore"):
            r = np.where(np.abs(omega) > 1e-6, self.v / omega, np.nan)
        return self.x + r * np.cos(self.chi), self.y - r * np.sin(self.chi)
