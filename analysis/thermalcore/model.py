"""Reference physics: thermal, glider, turbulence and variometer, batched.

One `Flight` holds N independent flights (one per configuration and seed) as
numpy arrays and advances them together with `step(p_cmd)`. The order of
operations inside `step` is the specification (spec/model.md, section 6) and
web/src/physics.js follows it line for line.

Units: SI throughout. Frame: x east, y north, heading chi from north,
clockwise positive; bank phi positive to the right (clockwise turn).
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

from . import rng
from .params import G0, derive_glider, vario_steps

TWO_PI = 2.0 * math.pi
# max over x of (1 - exp(-x^2/2)) / x (at x = 1.5852): normalises the radial-flow profile
RADIAL_PEAK = 0.45125623407830817


# --------------------------------------------------------------------- air
def _wind(th: dict, wind_from=None):
    """Relative wind of a thermal (model.md 3.2): (dU, downwind east, downwind north, skew e).

    dU = (1 - drift_fraction) * speed_ms is the wind through the thermal: the
    thermal drifts at drift_fraction of the wind (Predelli 2023: at the wind it
    had when it left the ground, about half the wind aloft). wind_from (deg,
    scalar or per-flight array) overrides wind.from_deg.
    """
    wd = th.get("wind")
    if not wd:
        return 0.0, 0.0, 0.0, 0.0
    du = (1.0 - wd.get("drift_fraction", 0.5)) * wd.get("speed_ms", 0.0)
    frm = wd.get("from_deg", 0.0) if wind_from is None else wind_from
    a = np.asarray(frm, float) * (math.pi / 180.0)
    e = min(wd.get("skew_max", 0.6), wd.get("skew_per_ms", 0.1) * abs(du))
    return du, -np.sin(a), -np.cos(a), e


@lru_cache(maxsize=64)
def _lobes_cached(key: str) -> dict:
    sh, a0, s0 = json.loads(key)
    k = int(sh.get("lobes", 4))
    st = rng.stream_seed(int(sh.get("seed", 1)), rng.STREAM_SHAPE)
    u = np.array([float(rng.uniform(st)[0]) for _ in range(10 * k)]).reshape(k, 10)
    spread, smin, smax = sh.get("spread", 1.2), sh.get("size_min", 0.35), sh.get("size_max", 0.7)
    per = sh.get("evolve_period_s", 0.0)
    rho = spread * s0 * np.sqrt(u[:, 0])
    alpha = TWO_PI * u[:, 1]
    cx, cy = rho * np.sin(alpha), rho * np.cos(alpha)
    size = s0 * (smin + (smax - smin) * u[:, 2])
    q = 1.0 + (sh.get("aspect_max", 2.2) - 1.0) * u[:, 3]
    beta = math.pi * u[:, 4]
    weight = 0.4 + 0.6 * u[:, 5]
    # same vertical volume flux as the symmetric core: sum A_k size_k^2 = a0 s0^2
    # sequential sums (not np.sum's pairwise ones) so web/src/physics.js adds in the same order
    amp = weight * (a0 * s0 * s0 / sum(float(v) for v in weight * size * size))
    flux = amp * size * size
    ftot = sum(float(v) for v in flux)
    cx = cx - sum(float(v) for v in flux * cx) / ftot           # flux centroid on the thermal centre
    cy = cy - sum(float(v) for v in flux * cy) / ftot
    return {"cx": cx, "cy": cy, "size": size, "q": q, "mx": np.sin(beta), "my": np.cos(beta), "amp": amp,
            "per1": per * (0.8 + 0.4 * u[:, 6]), "gam": TWO_PI * u[:, 7],
            "per2": per * (0.8 + 0.4 * u[:, 8]), "dlt": TWO_PI * u[:, 9],
            "wander": sh.get("evolve_wander", 0.3) * s0, "eps": sh.get("evolve_strength", 0.3)}


def thermal_lobes(th: dict) -> dict | None:
    """Amorphous core (thermal 'shape'): K elliptical Gaussian lobes drawn from shape.seed."""
    sh = th.get("shape")
    if not sh:
        return None
    return _lobes_cached(json.dumps([sh, th["core_strength_ms"], th["core_sigma_m"]], sort_keys=True))


def lobe_state(lb: dict, t: float):
    """Lobe centres (offsets from the thermal centre) and strengths at time t."""
    if lb["per1"][0] <= 0.0 or t == 0.0:
        return lb["cx"], lb["cy"], lb["amp"]
    a1 = TWO_PI * t / lb["per1"] + lb["gam"]
    cx = lb["cx"] + lb["wander"] * (np.sin(a1) - np.sin(lb["gam"]))
    cy = lb["cy"] + lb["wander"] * (np.cos(a1) - np.cos(lb["gam"]))
    amp = lb["amp"] * (1.0 + lb["eps"] * (np.sin(TWO_PI * t / lb["per2"] + lb["dlt"]) - np.sin(lb["dlt"])))
    return cx, cy, amp


def _egg(r2, pw, e):
    """(r / (1 + e cos theta))^2 with cos theta = p.w / r: narrow upwind, stretched downwind."""
    r = np.sqrt(r2)
    den = r + e * pw
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(den > 0, r2 * r2 / (den * den), 0.0)


def thermal_w(th: dict, x, y, t: float = 0.0, wind_from=None):
    """Vertical air velocity of a gauss_ring thermal at (x, y) and time t, m/s, up positive.

    Optional 'shape' replaces the Gaussian core by elliptical lobes (amorphous,
    evolving if shape.evolve_period_s > 0); optional 'wind' stretches each lobe
    downwind (egg shape, model.md 3.2). The sink ring stays round.
    """
    if th["model"] != "gauss_ring":
        raise ValueError(f"unknown thermal model {th['model']!r}")
    dx = x - th["centre_m"][0]
    dy = y - th["centre_m"][1]
    r2 = dx * dx + dy * dy
    lb = thermal_lobes(th)
    du, wx, wy, e = _wind(th, wind_from)
    if lb is None and e == 0.0:
        core = th["core_strength_ms"] * np.exp(-r2 / (2.0 * th["core_sigma_m"] ** 2))
    elif lb is None:
        rho2 = _egg(r2, dx * wx + dy * wy, e)
        core = th["core_strength_ms"] / (1.0 + 0.5 * e * e) * np.exp(-rho2 / (2.0 * th["core_sigma_m"] ** 2))
    else:
        cx, cy, amp = lobe_state(lb, t)
        core = 0.0
        for k in range(cx.size):
            px, py = dx - cx[k], dy - cy[k]
            xi = px * lb["mx"][k] + py * lb["my"][k]          # along the major axis
            eta = px * lb["my"][k] - py * lb["mx"][k]
            s2 = lb["size"][k] ** 2
            n2 = xi * xi / (s2 * lb["q"][k]) + eta * eta * lb["q"][k] / s2
            if e != 0.0:
                n2 = n2 * _egg(px * px + py * py, px * wx + py * wy, e) / np.where(px * px + py * py > 0, px * px + py * py, 1.0)
            core = core + amp[k] / (1.0 + 0.5 * e * e) * np.exp(-0.5 * n2)
    d = np.sqrt(r2) - th["ring_radius_m"]
    ring = th["ring_strength_ms"] * np.exp(-(d * d) / (2.0 * th["ring_sigma_m"] ** 2))
    return core - ring


def thermal_uv(th: dict, x, y, wind_from=None):
    """Horizontal air velocity (east, north) relative to the thermal, m/s.

    Radial flow (radial_flow_ms): mass continuity with the core. If the core's
    w scales with height as w(r, z) = f(z) w(r), then
    r u_r = -(f'/f) integral_0^r w s ds, which for the Gaussian core is
        u_r(r) = U sigma (1 - exp(-r^2 / 2 sigma^2)) / (RADIAL_PEAK r)
    with U = radial_flow_ms the peak radial speed (at r = 1.585 sigma),
    positive outwards (w weakening with height), negative inwards. The sink
    ring carries no radial flow (approximation).

    Wind (model.md 3.2): the outer air passes the thermal at dU; the thermal is a
    soft column of radius a = column_scale * core_sigma the wind flows round,
    stream function psi = dU eta G(r), G = 1 - exp(-(r/a)^p) (eta: crosswind
    coordinate), so the flow is divergence-free, still inside the column and
    dU downwind far from it.
    """
    dx = np.asarray(x, float) - th["centre_m"][0]
    dy = np.asarray(y, float) - th["centre_m"][1]
    ur_pk = th.get("radial_flow_ms") or 0.0
    du, wx, wy, _ = _wind(th, wind_from)
    ux, uy = np.zeros_like(dx), np.zeros_like(dy)
    r2 = dx * dx + dy * dy
    if ur_pk != 0.0:
        s = th["core_sigma_m"]
        with np.errstate(divide="ignore", invalid="ignore"):
            f = ur_pk * s * (1.0 - np.exp(-r2 / (2.0 * s * s))) / (RADIAL_PEAK * r2)
        f = np.where(r2 > 1e-12, f, ur_pk / (2.0 * RADIAL_PEAK * s))   # u_r / r as r -> 0
        ux, uy = f * dx, f * dy
    if du != 0.0:
        wd = th["wind"]
        a = wd.get("column_scale", 2.0) * th["core_sigma_m"]
        pe = wd.get("edge_exponent", 4.0)
        sv = (r2 / (a * a)) ** (0.5 * pe)
        ex = np.exp(-sv)
        gg = 1.0 - ex
        with np.errstate(divide="ignore", invalid="ignore"):
            hh = np.where(r2 > 1e-12, pe * sv * ex / r2, 2.0 / (a * a) if pe == 2.0 else 0.0)   # G'(r) / r
        xi = dx * wx + dy * wy                 # downwind
        eta = dx * wy - dy * wx                # to the right of downwind
        u_xi = du * (gg + eta * eta * hh)
        u_eta = -du * xi * eta * hh
        ux = ux + u_xi * wx + u_eta * wy
        uy = uy + u_xi * wy - u_eta * wx
    return ux, uy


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
        # pilot's airspeed-hold error: Gauss-Markov in time added to the speed law (0 = exact)
        self.sv_sigma = _stack([(c.glider.get("speed_error_sigma_kmh") or 0.0) / 3.6 for c in configs])
        self.sv_tau = _stack([c.glider.get("speed_error_tau_s") or 4.0 for c in configs])
        self._has_speed_err = bool(np.any(self.sv_sigma > 0))
        # speed dynamics: steady state v_ref + kappa (V1 sqrt(n) - v_ref), reached with time constant t_resp
        self.kappa = _stack([gd["kappa"] for gd in gds])
        self.v_ref = _stack([gd["v_ref"] for gd in gds])
        self._has_coupling = bool(np.any(self.mode_cl & (self.kappa != 1.0)))
        self.t_resp = _stack([gd["t_resp"] for gd in gds])
        self.a_resp = np.where(self.t_resp > 0, 1.0 - np.exp(-self.dt / np.where(self.t_resp > 0, self.t_resp, 1.0)), 1.0)
        self._has_resp = bool(np.any(self.t_resp > 0))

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
        self.gust_pass = _stack([1.0 - (vv.get("gust_rejection") or 0.0) for vv in v])
        self._has_radial = any((c.thermal.get("radial_flow_ms") or 0.0) != 0.0 or _wind(c.thermal)[0] != 0.0
                               for c in configs)
        # per-flight wind direction (deg from); centring_run may turn it relative to the approach
        self.wind_from = _stack([(c.thermal.get("wind") or {}).get("from_deg", 0.0) for c in configs])

        seeds = [c.seed for c in configs]
        self.rng_turb = np.concatenate([rng.stream_seed(s, rng.STREAM_TURBULENCE) for s in seeds])
        self.rng_noise = np.concatenate([rng.stream_seed(s, rng.STREAM_VARIO_NOISE) for s in seeds])
        self.rng_speed = np.concatenate([rng.stream_seed(s, rng.STREAM_SPEED) for s in seeds])

        self.buf_len = int(self.nd.max()) + 1
        z = np.zeros(n)
        self.x, self.y, self.chi, self.phi = z.copy(), z.copy(), z.copy(), z.copy()
        self.v, self.h, self.u, self.u_field = z.copy(), z.copy(), z.copy(), z.copy()
        self.w_air, self.w_s, self.w_te, self.s_in = z.copy(), z.copy(), z.copy(), z.copy()
        self.ux, self.uy, self.w_gust = z.copy(), z.copy(), z.copy()
        self.dv = z.copy()
        self.dv_cmd = None        # pilot airspeed command added to the target (switch technique), m/s
        self.held, self.y1, self.y2, self.y2dot, self.display = z.copy(), z.copy(), z.copy(), z.copy(), z.copy()
        self.buf = np.zeros((n, self.buf_len))
        self.k = 0
        self.t = 0.0

    # ----------------------------------------------------------- glider laws
    def speed(self, phi):
        """Steady-state airspeed for bank phi (the target the airspeed relaxes to)."""
        v = np.where(self.mode_cl, self.v1 / np.sqrt(np.cos(phi)), self.v0)
        if self._has_coupling:
            v = np.where(self.mode_cl & (self.kappa != 1.0), self.v_ref + self.kappa * (v - self.v_ref), v)
        return v

    def sink(self, v, phi):
        n = 1.0 / np.cos(phi)
        return self.A * v ** 3 + self.B * n * n / v

    def field(self, x, y):
        """Frozen-field component at each flight's own position."""
        if not self._has_field:
            return np.zeros(self.n)
        arg = self.f_kx * x[:, None] + self.f_ky * y[:, None] + self.f_ph
        return self.f_amp * np.where(self.f_mask, np.cos(arg), 0.0).sum(axis=1)

    def air(self, x, y, t=0.0):
        if self._same_thermal:
            return thermal_w(self.thermals[0], x, y, t, self.wind_from)
        return np.array([thermal_w(th, xi, yi, t, wf)
                         for th, xi, yi, wf in zip(self.thermals, x, y, self.wind_from)])

    def wind(self, x, y):
        """Horizontal air velocity relative to the thermal (radial flow + wind) at each flight's position."""
        if self._same_thermal:
            return thermal_uv(self.thermals[0], x, y, self.wind_from)
        uv = np.array([thermal_uv(th, xi, yi, wf) for th, xi, yi, wf in zip(self.thermals, x, y, self.wind_from)],
                      dtype=float)
        return uv[:, 0], uv[:, 1]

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
        self.dv = np.zeros(n)
        self.dv_cmd = None
        self.v = self.speed(self.phi)
        self.u = self.turb_sigma * rng.normal(self.rng_turb)
        self.u_field = self.field(self.x, self.y)
        self.w_air = self.air(self.x, self.y) + self.u + self.u_field
        self.w_s = self.sink(self.v, self.phi)
        self.w_te = self.w_air - self.w_s
        self.s_in = self.w_te.copy()
        if self._has_radial:
            self.ux, self.uy = self.wind(self.x, self.y)
        else:
            self.ux, self.uy = np.zeros(n), np.zeros(n)
        self.w_gust = np.zeros(n)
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
        # 2. speed law (+ the pilot's airspeed-hold error, Gauss-Markov in time); with a response
        #    time the airspeed relaxes to that target instead of following it instantly
        v_old = self.v
        if self._has_speed_err:
            a = np.exp(-dt / self.sv_tau)
            self.dv = a * self.dv + self.sv_sigma * np.sqrt(1.0 - a * a) * rng.normal(self.rng_speed)
        if self._has_resp:
            v_t = self.speed(self.phi) + self.dv
            if self.dv_cmd is not None:
                v_t = v_t + self.dv_cmd
            self.v = np.where(self.t_resp > 0, self.v + self.a_resp * (v_t - self.v), v_t)
        elif self.dv_cmd is not None:
            self.v = self.speed(self.phi) + self.dv + self.dv_cmd
        else:
            self.v = self.speed(self.phi) + self.dv
        # 3. heading, 4. position (semi-implicit Euler: new heading, new speed)
        omega = G0 * np.tan(self.phi) / self.v
        self.chi = np.mod(self.chi + omega * dt, TWO_PI)
        if self._has_radial:
            # ground velocity = air-relative velocity + horizontal air motion where the step starts
            self.x = self.x + (self.v * np.sin(self.chi) + self.ux) * dt
            self.y = self.y + (self.v * np.cos(self.chi) + self.uy) * dt
        else:
            self.x = self.x + self.v * np.sin(self.chi) * dt
            self.y = self.y + self.v * np.cos(self.chi) * dt
        # 5. turbulence: Gauss-Markov in distance flown (+ frozen field in 6.)
        a = np.exp(-self.v * dt / self.turb_len)
        self.u = a * self.u + self.turb_sigma * np.sqrt(1.0 - a * a) * rng.normal(self.rng_turb)
        # 6.-8. air (thermal + path turbulence + frozen field), sink, energy
        self.u_field = self.field(self.x, self.y)
        self.w_air = self.air(self.x, self.y, (self.k + 1) * dt) + self.u + self.u_field
        self.w_s = self.sink(self.v, self.phi)
        dek = (self.v * self.v - v_old * v_old) / (2.0 * G0)
        self.h = self.h + (self.w_air - self.w_s) * dt - dek
        self.w_te = self.w_air - self.w_s
        # 8b. horizontal flow: the air's velocity changing along the path by du changes the airspeed
        #     by dV = -e.du (e: heading; turning in a uniform wind changes nothing); held, that is a
        #     zoom of V dV / g
        if self._has_radial:
            ux, uy = self.wind(self.x, self.y)
            dv_g = -((ux - self.ux) * np.sin(self.chi) + (uy - self.uy) * np.cos(self.chi))
            self.ux, self.uy = ux, uy
            dzoom = self.v * dv_g / G0
            self.h = self.h + dzoom
            self.w_gust = dzoom / dt
        # 9. what the pressure port sees (a TE probe sees the zoom as climb; gust_rejection removes it)
        self.s_in = self.w_te - (1.0 - self.k_te) * dek / dt
        if self._has_radial:
            self.s_in = self.s_in + self.gust_pass * self.w_gust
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
