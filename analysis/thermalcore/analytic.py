"""First-harmonic (turn-averaged) theory of centring with a lagged instrument.

Derivation: spec/centring-theory.md. Summary, for a circle of radius R flown at
speed V and turn rate omega whose centre is offset by the vector d from the
core of an axisymmetric thermal with lift gradient G = -dw/dr at r = R:

    dd/dt = -lambda0 * |H_eff| * Rot(dpsi) d,   lambda0 = 1/2 V^2 (dkappa/dphi) k G

so |d| decays at  sigma = lambda0 |H_eff| cos(dpsi)  and the offset bearing
precesses at  lambda0 |H_eff| sin(dpsi), against the sense of the turn.
H_eff(j omega) is the transfer from true TE climb to bank, without the ideal
derivative and the gain, closed around the pilot's own sink and TE loop.
Centring is lost when dpsi >= 90 deg.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .model import RADIAL_PEAK, thermal_profile, thermal_uv, thermal_w
from .params import DEG, G0, derive_glider, speed, vario_steps


# -------------------------------------------------------------- turn state
def turn(gd: dict, phi: float) -> dict:
    v = float(speed(gd, phi))            # steady-state airspeed (speed_coupling included)
    omega = G0 * math.tan(phi) / v
    r = v / omega
    return {"V": v, "omega": omega, "R": r, "period": 2 * math.pi / omega}


def dkappa_dphi(gd: dict, phi: float) -> float:
    """Steady-state derivative of path curvature with bank at the operating point (1/m/rad)."""
    if gd["mode"] == "constant_cl" and gd.get("kappa", 1.0) == 1.0:
        return G0 * math.cos(phi) / gd["v1"] ** 2           # kappa = g sin(phi) / V1^2
    if gd["mode"] != "constant_cl":
        return G0 / (math.cos(phi) ** 2 * gd["v0"] ** 2)     # kappa = g tan(phi) / V0^2
    return speed_terms(gd, phi, 0.0, 1.0)[0].real


def _dv_dphi(gd: dict, phi: float, h: float = 1e-5) -> float:
    if gd["mode"] != "constant_cl":
        return 0.0
    return (turn(gd, phi + h)["V"] - turn(gd, phi - h)["V"]) / (2 * h)


def speed_terms(gd: dict, phi: float, omega: float, k_te: float):
    """Curvature, sink and TE slopes per radian of bank as complex gains at frequency omega.

    The airspeed relaxes to its steady state V*(phi) with time constant t_resp
    (model.md 4.2), so a bank change acts first at constant airspeed and the
    speed part follows through 1/(1 + j omega t_resp):
        kappa_phi = g sec^2(phi)/V^2 - 2 g tan(phi)/V^3 dV*/dphi / (1 + j omega t_resp)
        c_s       = dw_s/dphi|_V + dw_s/dV|_phi dV*/dphi / (1 + j omega t_resp)
        c_te      = (1 - k_te) V dV*/dphi / g / (1 + j omega t_resp)
    With t_resp = 0 and speed_coupling 1 they are the old real constant-CL values.
    """
    if gd.get("t_resp", 0.0) == 0.0 and gd.get("kappa", 1.0) == 1.0:
        return (complex(dkappa_dphi(gd, phi)), complex(sink_slope(gd, phi)), complex(te_coefficient(gd, phi, k_te)))
    v = turn(gd, phi)["V"]
    n = 1.0 / math.cos(phi)
    t = math.tan(phi)
    lag = 1.0 / complex(1.0, omega * gd.get("t_resp", 0.0))
    dv = _dv_dphi(gd, phi)
    kap = G0 * n * n / v ** 2 - 2 * G0 * t / v ** 3 * dv * lag
    cs = gd["B"] * 2 * n * n * t / v + (3 * gd["A"] * v * v - gd["B"] * n * n / v ** 2) * dv * lag
    cte = (1.0 - k_te) * v * dv / G0 * lag
    return complex(kap), complex(cs), complex(cte)


def _sink_of_phi(gd: dict, phi: float) -> float:
    v = turn(gd, phi)["V"]
    n = 1 / math.cos(phi)
    return gd["A"] * v ** 3 + gd["B"] * n * n / v


def sink_slope(gd: dict, phi: float, h: float = 1e-5) -> float:
    """c_s = d w_s / d phi along the speed law (m/s per rad)."""
    return (_sink_of_phi(gd, phi + h) - _sink_of_phi(gd, phi - h)) / (2 * h)


def te_coefficient(gd: dict, phi: float, k_te: float, h: float = 1e-5) -> float:
    """c_te such that an imperfect TE vario adds -c_te * dphi/dt to its input (m/rad)."""
    if gd["mode"] != "constant_cl":
        return 0.0
    v = lambda p: turn(gd, p)["V"]
    dv = (v(phi + h) - v(phi - h)) / (2 * h)
    return (1.0 - k_te) * v(phi) * dv / G0


def lift_gradient(th: dict, r: float, h: float = 1e-3) -> float:
    """G = -dw/dr at radius r (1/s)."""
    return -float(thermal_profile(th, r + h) - thermal_profile(th, r - h)) / (2 * h)


# ----------------------------------------------------- linear blocks in s
def _pade(T: float):
    """Second-order Pade approximation of exp(-sT) as (num, den) poly1d."""
    if T <= 0:
        return np.poly1d([1.0]), np.poly1d([1.0])
    return np.poly1d([T * T / 12, -T / 2, 1.0]), np.poly1d([T * T / 12, T / 2, 1.0])


@dataclass
class Chain:
    """Transfer from true TE climb to bank magnitude, excluding the gain k and the ideal derivative."""
    dead_time: float      # vario dead time + half the sample interval + pilot reaction time (s)
    lags: list            # first-order time constants (s): vario tau, derivative filter, roll
    needle: tuple | None  # (omega_n, zeta) or None

    def freq(self, omega: float) -> complex:
        s = 1j * omega
        h = np.exp(-s * self.dead_time)
        for tau in self.lags:
            h /= 1 + s * tau
        if self.needle:
            wn, z = self.needle
            h *= wn * wn / (s * s + 2 * z * wn * s + wn * wn)
        return complex(h)

    def poly(self):
        num, den = _pade(self.dead_time)
        for tau in self.lags:
            den = den * np.poly1d([tau, 1.0])
        if self.needle:
            wn, z = self.needle
            num = num * wn * wn
            den = den * np.poly1d([1.0, 2 * z * wn, wn * wn])
        return num, den


def chain_for(vario: dict | None, pilot: dict, dt: float) -> Chain:
    """vario=None: the pilot perceives the true TE climb (oracle)."""
    nd_p = int(math.floor(pilot["reaction_delay_s"] / dt + 0.5))
    td = nd_p * dt
    lags = [t for t in (pilot["derivative_tau_s"], pilot["roll_tau_s"]) if t > 0]
    needle = None
    if vario is None:
        return Chain(td, lags, None)
    nd, m = vario_steps(vario, dt)
    # zero-order hold of interval m*dt ~ delay m*dt/2 (its sinc gain is ~1 at turn frequency)
    td += nd * dt + 0.5 * m * dt
    if vario["tau_s"] > 0:
        lags.append(vario["tau_s"])
    if vario["needle"]:
        needle = (2 * math.pi * vario["needle"]["natural_freq_hz"], vario["needle"]["damping"])
    return Chain(td, lags, needle)


# ---------------------------------------------------------------- predict
def predict(thermal: dict, glider: dict, vario: dict, pilot: dict, dt: float = 1 / 60) -> dict:
    gd = derive_glider(glider)
    phi0 = pilot["bank_nominal_deg"] * DEG
    ts = turn(gd, phi0)
    w, v = ts["omega"], ts["V"]
    G = lift_gradient(thermal, ts["R"])
    k = pilot["gain_rad_per_ms2"]
    truth = pilot.get("uses", "vario") == "truth"
    ch = chain_for(None if truth else vario, pilot, dt)
    H = ch.freq(w)
    k_te = 1.0 if truth else vario["te_compensation"]
    kap, cs, cte = speed_terms(gd, phi0, w, k_te)
    lam0 = 0.5 * v * v * abs(kap) * k * G
    L = k * 1j * w * H * (cs + 1j * w * cte)
    # the airspeed response puts the curvature gain kap at a phase lead arg(kap)
    H_eff = H / (1 - L) * (kap / abs(kap))
    # inner loop (own sink / TE feedback) stability from the Pade polynomial model:
    # 1 - k s (cs(s) + cte(s) s) num/den = 0 with cs(s) = c_phi + c_v/(1+sT), cte(s) = c_te0/(1+sT):
    # den (1+sT) - k s num (c_phi (1+sT) + c_v + c_te0 s) = 0  (T = 0: the old polynomial)
    num, den = ch.poly()
    t_r = gd.get("t_resp", 0.0)
    if t_r == 0.0:
        char = den - np.poly1d([k * cte.real, k * cs.real, 0.0]) * num
    else:
        c0, cte0 = speed_terms(gd, phi0, 0.0, k_te)[1:]
        c_phi = gd["B"] * 2 * math.cos(phi0) ** -2 * math.tan(phi0) / v
        c_v = c0.real - c_phi
        char = den * np.poly1d([t_r, 1.0]) - np.poly1d([k * (cte0.real + c_phi * t_r), k * (c_phi + c_v), 0.0]) * num
    roots = char.roots
    inner_stable = bool(np.all(roots.real < 0))
    dpsi = -math.atan2(H_eff.imag, H_eff.real)
    gain = abs(H_eff)
    return {
        "V": v, "omega": w, "R": ts["R"], "period": ts["period"], "G": G,
        "lambda0": lam0, "H": H, "H_eff": H_eff, "gain": gain,
        "dpsi_deg": dpsi / DEG, "decay_rate": lam0 * gain * math.cos(dpsi),
        "precession": lam0 * gain * math.sin(dpsi),
        "c_s": cs.real, "c_te": cte.real, "inner_loop_stable": inner_stable,
        "inner_loop_max_real_root": float(np.max(roots.real)) if len(roots) else -math.inf,
    }


def vario_only_table(omega: float, taus, dead_times) -> list[dict]:
    """|H| and phase of exp(-s Td)/(1 + s tau) at the turn frequency (the 2026-12-17 table)."""
    rows = []
    for tau in taus:
        for td in dead_times:
            h = np.exp(-1j * omega * td) / (1 + 1j * omega * tau)
            dpsi = -math.atan2(h.imag, h.real)
            rows.append({"tau": tau, "Td": td, "gain": abs(h), "dpsi_deg": dpsi / DEG,
                         "effective": abs(h) * math.cos(dpsi)})
    return rows


# ----------------------------------------------------- frozen turbulence
def first_harmonic_var(sigma: float, length: float, radius: float, covariance: str = "gaussian",
                       n: int = 4096) -> float:
    """E|a1|^2 of a frozen random field sampled round a circle of radius R.

    a1 is the complex first-harmonic amplitude, (1/pi) * integral of u(theta) e^{-i theta}.
    For a homogeneous field with covariance C(r):
        E|a1|^2 = (2/pi) * integral_0^{2pi} C(2R sin(D/2)) cos(D) dD
    which for C = sigma^2 exp(-r^2/2L^2) is 4 sigma^2 e^{-a} I1(a), a = R^2/L^2.
    """
    d = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    r = 2 * radius * np.abs(np.sin(d / 2))
    if covariance == "gaussian":
        c = sigma ** 2 * np.exp(-r ** 2 / (2 * length ** 2))
    elif covariance == "exponential":
        c = sigma ** 2 * np.exp(-r / length)
    else:
        raise ValueError(covariance)
    return float((2 / math.pi) * np.mean(c * np.cos(d)) * 2 * math.pi)


def frozen_offset(thermal: dict, glider: dict, turbulence: dict, pilot: dict) -> dict:
    """Equilibrium circle offset caused by a frozen field (first-harmonic theory).

    A centring law that nulls the first harmonic of the climb round the circle
    settles where G d* = a1: the thermal's own first harmonic cancels the
    field's. Lag does not move this fixed point (it rotates the correction,
    and Rot(dpsi) * 0 = 0); it only changes how fast, or whether, it is reached.
    d* is a 2-D Gaussian vector, so |d*| is Rayleigh with
        rms = sqrt(E|a1|^2) / G,   median = rms * sqrt(ln 2).
    """
    gd = derive_glider(glider)
    ts = turn(gd, pilot["bank_nominal_deg"] * DEG)
    G = lift_gradient(thermal, ts["R"])
    var = first_harmonic_var(turbulence["field_sigma_ms"], turbulence["field_length_m"], ts["R"],
                             turbulence["field_covariance"])
    rms = math.sqrt(var) / G
    return {"R": ts["R"], "G": G, "a1_rms": math.sqrt(var), "offset_rms": rms,
            "offset_median": rms * math.sqrt(math.log(2))}


# ------------------------------------------------- technique family (pilot.TechniquePilot)
def laplacian(th: dict, r: float, h: float = 0.5) -> float:
    """Laplacian of the axisymmetric lift field at radius r (1/(m s))."""
    w0, wp, wm = (float(thermal_profile(th, x)) for x in (r, r + h, r - h))
    return (wp - 2 * w0 + wm) / (h * h) + (wp - wm) / (2 * h) / r


def radial_flow(th: dict, r: float) -> tuple[float, float]:
    """Radial speed u_r(r) (m/s, outwards +) and horizontal divergence (1/r) d(r u_r)/dr (1/s)."""
    ur_pk = th.get("radial_flow_ms") or 0.0
    if ur_pk == 0.0:
        return 0.0, 0.0
    s = th["core_sigma_m"]
    e = math.exp(-r * r / (2 * s * s))
    return ur_pk * s * (1 - e) / (RADIAL_PEAK * r), ur_pk * e / (RADIAL_PEAK * s)


def radial_gust(th: dict, v: float, r: float) -> tuple[float, float]:
    """Airspeed-hold zoom of circling in the radial flow, to first order in the offset d.

    Flying along the path the air's velocity changes by Du/Dt = (V e . grad) u;
    with u = f(r) x (f = u_r / r) the airspeed changes at -V e.(e.grad)u =
    -V [f(R) + f'(R) (n . d)] (n: circle-centre -> glider), and held, that is a zoom
        w_gust = -(V^2 / g) [f(R) + f'(R) (n . d)].
    Returns (bias, g_te): the steady climb change -(V^2/g) f(R) = -u_r(R) tan(phi)
    (outflow costs climb, inflow gives it) and g_te = -(V^2/g) f'(R), what the
    zoom takes off the lift gradient G seen by a TE vario and the seat.
    """
    if not (th.get("radial_flow_ms") or 0.0):
        return 0.0, 0.0
    h = 1e-3 * r
    f = radial_flow(th, r)[0] / r
    fp = (radial_flow(th, r + h)[0] / (r + h) - radial_flow(th, r - h)[0] / (r - h)) / (2 * h)
    k = v * v / G0
    return -k * f, -k * fp


def dead_zone_gain(x: float) -> float:
    """Describing-function gain of a unit dead zone of half-width x * A on a sinusoid of amplitude A."""
    if x <= 0.0:
        return 1.0
    if x >= 1.0:
        return 0.0
    return 1.0 - (2.0 / math.pi) * (math.asin(x) + x * math.sqrt(1.0 - x * x))


def predict_technique(thermal: dict, glider: dict, vario: dict, pilot: dict, dt: float = 1 / 60,
                      duration: float = 120.0, d0: float = 60.0) -> dict:
    """First-harmonic theory for the technique family; web/src/pilots.js predict() is its port.

    The pilot's correction per unit first harmonic of the lift is
        K = H_w k_L - j omega H k_mean,   k_mean = (k_open + k_close) / 2
    (H_w: the chain with the extra level wait), closed round the pilot's own sink
    and TE loop, K_eff = K / (1 + K (c_s + j omega c_te)), and
        sigma = -1/2 R V kappa_phi G Im(K_eff).
    For Reichmann this is lambda0 |H_eff| cos(dpsi); for a pure level law,
    lambda_L |H| sin(dpsi_L). dpsi_deg is the phase of the equivalent
    Reichmann correction (negative for a level law that acts in time).
    Also returns the closed-form climb ratio of a round started d0 off
    (mean climb on an offset circle = W(0) + d^2/4 lap w(R)).

    Radial flow u_r (thermal radial_flow_ms) enters three times (radial_gust):
    - zoom: holding airspeed while the air's velocity changes along the path is a
      zoom -(V^2/g) [f(R) + f'(R) (n . d)], f = u_r / r: a steady climb change
      -u_r(R) tan(phi) (gust_bias) and a part in phase with the lift harmonic,
      so a TE vario sees G_v = G - (1 - gust_rejection) g_te, g_te = -(V^2/g) f'(R);
    - advection: the circle drifts with the mean air velocity round it,
      (D(R)/2) d with D the horizontal divergence, so sigma loses D(R)/2.
    The feel channel (feel_gain_rad_per_ms2) adds K_F = -j omega k_F H_F on
    G_F = G - g_te, outside the pilot's own sink/TE loop:
        sigma = -1/2 R V kappa_phi Im[(G_v K + G_F K_F) / (1 + K (c_s + j omega c_te))] - D/2
    The feel dead zone (feel_threshold_ms2) enters as its describing-function
    gain at the felt amplitude of an offset d0, omega |G_F| d0 / |1 + j omega tau_F|,
    so sigma is the rate at the start of the round; the seat stops helping
    below feel_floor_m.
    """
    gd = derive_glider(glider)
    phi0 = pilot["bank_nominal_deg"] * DEG
    ts = turn(gd, phi0)
    w, v, r = ts["omega"], ts["V"], ts["R"]
    G = lift_gradient(thermal, r)
    lap = laplacian(thermal, r)
    truth = pilot.get("uses", "vario") == "truth"
    ch = chain_for(None if truth else vario, pilot, dt)
    H = ch.freq(w)
    nw = int(math.floor((pilot.get("level_wait_s") or 0.0) / dt + 0.5))
    Hw = Chain(ch.dead_time + nw * dt, ch.lags, ch.needle).freq(w)
    k = pilot["gain_rad_per_ms2"]
    k_mean = 0.5 * ((pilot.get("gain_open_rad_per_ms2") or k) + (pilot.get("gain_close_rad_per_ms2") or k))
    k_l = pilot.get("level_gain_rad_per_ms") or 0.0
    K = Hw * k_l - 1j * w * H * k_mean
    k_te = 1.0 if truth else vario["te_compensation"]
    kap, cs, cte = speed_terms(gd, phi0, w, k_te)
    ur, div = radial_flow(thermal, r)
    bias, g_te = radial_gust(thermal, v, r)
    rej = 1.0 if truth else (vario.get("gust_rejection") or 0.0)
    g_v = G - (1.0 - rej) * g_te
    k_f = pilot.get("feel_gain_rad_per_ms2") or 0.0
    g_f = G - g_te
    Kf = 0j
    n_dz, floor = float("nan"), float("nan")
    if k_f:
        nd_p = int(math.floor(pilot["reaction_delay_s"] / dt + 0.5))
        tau_f = pilot.get("feel_tau_s") or 0.5
        lags_f = [t for t in (tau_f, pilot["roll_tau_s"]) if t > 0]
        Kf = -1j * w * Chain(nd_p * dt, lags_f, None).freq(w) * k_f
        thr = pilot.get("feel_threshold_ms2") or 0.0
        per_m = w * abs(g_f) / math.hypot(1.0, w * tau_f)     # felt acceleration per metre of offset
        n_dz = dead_zone_gain(thr / (per_m * d0)) if thr > 0 and per_m > 0 else 1.0
        floor = thr / per_m if per_m > 0 else float("inf")
        Kf = Kf * n_dz
    # kap is complex when the airspeed lags the bank (model.md 4.2): its phase is a lead
    T = (g_v * K + g_f * Kf) / (1 + K * (cs + 1j * w * cte))
    if kap.imag == 0.0:
        coef = 0.5 * r * v * kap.real
    else:
        T, coef = T * kap, 0.5 * r * v
    sigma = -coef * T.imag - 0.5 * div
    dpsi = -math.atan2(T.real, -T.imag)
    wc = float(thermal_profile(thermal, r)) - _sink_of_phi(gd, phi0)
    if lap < 0 and sigma > 0:
        loss = d0 * d0 * abs(lap) * (1 - math.exp(-2 * sigma * duration)) / (8 * sigma)
        ratio = 1 - loss / (wc * duration) + bias / wc
    else:
        loss = ratio = float("nan")
    return {"V": v, "omega": w, "R": r, "period": ts["period"], "G": G, "laplacian": lap,
            "w_centred": wc, "sigma": sigma, "dpsi_deg": dpsi / DEG, "precession": -coef * T.real,
            "loss_m": loss, "ratio_theory": ratio, "u_r": ur, "divergence": div, "G_vario": g_v, "gust_bias": bias,
            "G_feel": g_f, "feel_gain_factor": n_dz, "feel_floor_m": floor}


# ------------------------------------------------- non-round thermals and wind
def circle_mean_w(th: dict, cx: float, cy: float, r: float, t: float = 0.0, wind_from=None, n: int = 180) -> float:
    """Mean vertical air velocity round a circle of radius r centred at (cx, cy)."""
    a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    return float(np.mean(thermal_w(th, cx + r * np.sin(a), cy + r * np.cos(a), t, wind_from)))


def best_circle(th: dict, r: float, t: float = 0.0, wind_from=None) -> tuple[float, float, float]:
    """Centre (relative to the thermal centre) and mean lift of the best circle of radius r at time t."""
    x0, y0 = th["centre_m"]
    g = np.linspace(-1.5, 1.5, 31) * th["core_sigma_m"]
    best = max((circle_mean_w(th, x0 + gx, y0 + gy, r, t, wind_from, 72), gx, gy) for gx in g for gy in g)
    w, bx, by = best
    step = g[1] - g[0]
    while step > 0.25:                                   # pattern search
        cand = [(circle_mean_w(th, x0 + bx + dx, y0 + by + dy, r, t, wind_from), bx + dx, by + dy)
                for dx, dy in ((step, 0), (-step, 0), (0, step), (0, -step))]
        top = max(cand)
        if top[0] > w:
            w, bx, by = top
        else:
            step *= 0.5
    return bx, by, circle_mean_w(th, x0 + bx, y0 + by, r, t, wind_from)


def circle_drift(th: dict, cx: float, cy: float, r: float, wind_from=None, n: int = 180) -> tuple[float, float]:
    """Mean horizontal air velocity round a circle (centre relative to the thermal centre): how the circle drifts.

    Centred on the soft column it is dU [G(r) + r G'(r) / 2] downwind (G = 1 - exp(-(r/a)^p)).
    """
    a = np.linspace(0.0, 2 * math.pi, n, endpoint=False)
    x0, y0 = th["centre_m"]
    ux, uy = thermal_uv(th, x0 + cx + r * np.sin(a), y0 + cy + r * np.cos(a), wind_from)
    return float(np.mean(ux)), float(np.mean(uy))


def tracking_offset(th: dict, mu: complex, r: float, wind_from=None, lost_m: float | None = None):
    """Steady circle centre under a drift: the fixed point of mu (c - c_b) = v(c) (complex east + j north).

    mu = sigma + j precession is the centring rate of predict_technique; c_b the
    best circle. To first order |c - c_b| = |v| / |mu|: the slower the centring
    (lag lowers |H|, so |mu|), the farther the circle trails; pure delay only
    turns it (while cos(dpsi) > 0). Returns (offset from c_b in m, c) or
    (inf, None) when no fixed point exists within lost_m (the thermal is lost).
    """
    bx, by, _ = best_circle(th, r, 0.0, wind_from)
    lost = lost_m if lost_m is not None else 2.5 * th["core_sigma_m"]
    c = complex(bx, by)
    for _ in range(400):
        vx, vy = circle_drift(th, c.real, c.imag, r, wind_from)
        new = complex(bx, by) + complex(vx, vy) / mu
        if abs(new - complex(bx, by)) > lost:
            return float("inf"), None
        if abs(new - c) < 1e-3:
            c = new
            break
        c = 0.5 * c + 0.5 * new
    else:
        return float("inf"), None
    return abs(c - complex(bx, by)), (c.real, c.imag)
