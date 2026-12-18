"""Pilot models (Python only; the human is the pilot in the sandbox).

ReichmannPilot implements the classic rule "shallow the bank while the climb
improves, steepen it while the climb gets worse" as a continuous law

    |phi_cmd| = phi_0 - k * d(w_p)/dt,     clipped to [phi_min, phi_max]

where w_p is what the pilot perceives (the vario display, or the true TE
climb for the oracle). The derivative is taken through a first-order filter
s / (tau_d s + 1), then delayed by the reaction time T_p. Roll follows
p_cmd = (phi_cmd - phi) / tau_roll, rate-limited by the glider.
"""
from __future__ import annotations

import math

import numpy as np

from .params import DEG


class ReichmannPilot:
    def __init__(self, pilots: list[dict], dt: float):
        self.dt = dt
        n = len(pilots)
        self.n = n
        self.sign = np.array([1.0 if p["turn_direction"] == "right" else -1.0 for p in pilots])
        self.phi0 = np.array([p["bank_nominal_deg"] * DEG for p in pilots])
        self.phi_min = np.array([p["bank_min_deg"] * DEG for p in pilots])
        self.phi_max = np.array([p["bank_max_deg"] * DEG for p in pilots])
        self.k = np.array([p["gain_rad_per_ms2"] for p in pilots])
        tau_d = np.array([p["derivative_tau_s"] for p in pilots])
        if np.any(tau_d <= 0):
            raise ValueError("derivative_tau_s must be > 0")
        self.tau_d = tau_d
        self.alpha_d = 1.0 - np.exp(-dt / tau_d)
        self.nd = np.array([int(math.floor(p["reaction_delay_s"] / dt + 0.5)) for p in pilots])
        self.tau_r = np.array([p["roll_tau_s"] for p in pilots])
        self.use_truth = np.array([p.get("uses", "vario") == "truth" for p in pilots])
        self.buf_len = int(self.nd.max()) + 1
        self.z = np.zeros(n)
        self.buf = np.zeros((n, self.buf_len))
        self.i = 0
        self.last_rate = np.zeros(n)

    def reset(self, w0):
        self.z = np.broadcast_to(np.asarray(w0, float), (self.n,)).copy()
        self.buf[:] = 0.0
        self.i = 0

    def command(self, flight) -> np.ndarray:
        """Roll-rate command for the current flight state."""
        w_p = np.where(self.use_truth, flight.w_te, flight.display)
        self.z = self.z + (w_p - self.z) * self.alpha_d
        rate = (w_p - self.z) / self.tau_d
        self.buf[:, self.i % self.buf_len] = rate
        delayed = self.buf[np.arange(self.n), (self.i - self.nd) % self.buf_len]
        self.i += 1
        self.last_rate = delayed
        mag = np.clip(self.phi0 - self.k * delayed, self.phi_min, self.phi_max)
        phi_cmd = self.sign * mag
        return (phi_cmd - flight.phi) / self.tau_r
