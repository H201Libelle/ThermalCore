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

from .model import thermal_profile
from .params import DEG, G0, derive_glider, vario_steps


# -------------------------------------------------------------- turn state
def turn(gd: dict, phi: float) -> dict:
    v = gd["v1"] / math.sqrt(math.cos(phi)) if gd["mode"] == "constant_cl" else gd["v0"]
    omega = G0 * math.tan(phi) / v
    r = v / omega
    return {"V": v, "omega": omega, "R": r, "period": 2 * math.pi / omega}


def dkappa_dphi(gd: dict, phi: float) -> float:
    """Derivative of path curvature with bank at the operating point (1/m/rad)."""
    if gd["mode"] == "constant_cl":
        return G0 * math.cos(phi) / gd["v1"] ** 2           # kappa = g sin(phi) / V1^2
    return G0 / (math.cos(phi) ** 2 * gd["v0"] ** 2)         # kappa = g tan(phi) / V0^2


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
    lam0 = 0.5 * v * v * dkappa_dphi(gd, phi0) * k * G
    truth = pilot.get("uses", "vario") == "truth"
    ch = chain_for(None if truth else vario, pilot, dt)
    H = ch.freq(w)
    k_te = 1.0 if truth else vario["te_compensation"]
    cs = sink_slope(gd, phi0)
    cte = te_coefficient(gd, phi0, k_te)
    L = k * 1j * w * H * (cs + 1j * w * cte)
    H_eff = H / (1 - L)
    # inner loop (own sink / TE feedback) stability from the Pade polynomial model:
    # 1 - k s (cs + cte s) num/den = 0  ->  den - k s (cs + cte s) num = 0
    num, den = ch.poly()
    char = den - np.poly1d([k * cte, k * cs, 0.0]) * num
    roots = char.roots
    inner_stable = bool(np.all(roots.real < 0))
    dpsi = -math.atan2(H_eff.imag, H_eff.real)
    gain = abs(H_eff)
    return {
        "V": v, "omega": w, "R": ts["R"], "period": ts["period"], "G": G,
        "lambda0": lam0, "H": H, "H_eff": H_eff, "gain": gain,
        "dpsi_deg": dpsi / DEG, "decay_rate": lam0 * gain * math.cos(dpsi),
        "precession": lam0 * gain * math.sin(dpsi),
        "c_s": cs, "c_te": cte, "inner_loop_stable": inner_stable,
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
