"""Pilot models (Python reference; web/src/pilots.js is the line-for-line port).

A pilot is not an automatic controller, so each centring technique is
modelled as the rule a pilot applies (spec/model.md section 8). One class,
TechniquePilot, covers the whole family; with only the Reichmann keys set it
reduces exactly (bit for bit) to the original continuous Reichmann law

    |phi_cmd| = phi_0 - k * D[w_p](t - T_p),   D = s / (tau_d s + 1)

The general law is

    |phi_cmd| = clip(phi_base + k_L * lev(t - T_p - T_w) - k_+/- * D[w_p](t - T_p))

- k_+ (gain_open) applies while the reading improves (D > 0: shallow the
  bank), k_- (gain_close) while it gets worse (steepen). Reichmann: k_+ = k_-.
- lev = w_f - mean of w_f over one nominal turn, w_f = w_p through
  1 / (tau_d s + 1): "how much better than this turn's average". k_L > 0
  steepens in above-average lift ("tighten in the strong surge").
  T_w (level_wait_s) is an extra, deliberate wait on that term only.
- tighten (optional, once): when lev (reference "turn_mean") or w_f
  (reference "absolute") exceeds threshold_ms, after_s after the turn-in (t = 0 when starting in the turn), phi_base
  switches to bank_deg for the rest of the flight ("tighten to stay").
- feel (optional, "seat of the pants"): - k_F * dz(a(t - T_p)), where
  a = D_F[w_seat], D_F = s / (tau_F s + 1), is the vertical acceleration the
  pilot feels without any instrument: w_seat = w_air + w_gust (the air's
  vertical motion plus the zoom from horizontal gusts; the pilot is assumed
  to discount accelerations from their own roll and speed changes), and dz
  a dead zone of feel_threshold_ms2 (perception threshold). Same sign as the
  Reichmann term: steepen when the seat says the lift is falling away.

- switch (optional, Pablo's narrow-thermal technique, 2026-12-20): a mode
  switch, not a blend. Phase REICH: the law above (Reichmann) from the
  turn-in for after_turns turns, used to locate the lift. Then the pilot is
  armed: with trigger "memory" he rolls in to tight_bank_deg anticipation_s
  before the heading at which the perceived signal peaked during the last
  turn (vario: w_f(t - T_p) with its lag; seat: the air's vertical velocity
  through 1/(tau_d s + 1), no instrument); with trigger "level" when w_f
  exceeds its turn mean by level_threshold_ms (or, if a whole turn passes
  without such a surge, at the remembered peak). Phase TIGHT: base bank
  tight_bank_deg, Reichmann gain tight_gain (it can only open: the bank is at
  the limit), airspeed + tight_speed_kmh (flight.dv_cmd). When the signal has
  averaged, over the last tight turn, below the turn mean it had before the
  roll-in (checked once lost_turns tight turns have passed), phase PROBE:
  base probe_bank_deg, gain probe_gain ("very attenuated Reichmann", near
  perfect circles to locate the peak again) for probe_turns turns, then armed
  again.

- entry (optional, begin_entry): the pilot first flies wings level and turns
  in when the perceived reading w_f(t - T_p) exceeds threshold_ms, towards the
  side of the track where the core is ("toward") or the other way ("away", the
  wrong guess); from then on the law above applies.

w_p is what the pilot perceives (the vario display, or the true TE climb for
the oracle). Roll follows p_cmd = (phi_cmd - phi) / tau_roll, rate-limited by
the glider.
"""
from __future__ import annotations

import math

import numpy as np

from .params import DEG

G0 = 9.80665


def turn_rate(flight):
    """Current turn rate |g tan(phi) / V| (rad/s)."""
    return np.abs(G0 * np.tan(flight.phi) / flight.v)


def _get(p: dict, key: str, default):
    v = p.get(key)
    return default if v is None else v


class TechniquePilot:
    def __init__(self, pilots: list[dict], dt: float, turn_period=None):
        self.dt = dt
        n = len(pilots)
        self.n = n
        self.ar = np.arange(n)
        self.sign = np.array([1.0 if p["turn_direction"] == "right" else -1.0 for p in pilots])
        self.phi0 = np.array([p["bank_nominal_deg"] * DEG for p in pilots])
        self.phi_min = np.array([p["bank_min_deg"] * DEG for p in pilots])
        self.phi_max = np.array([p["bank_max_deg"] * DEG for p in pilots])
        k = np.array([p["gain_rad_per_ms2"] for p in pilots])
        self.k = k
        self.k_open = np.array([_get(p, "gain_open_rad_per_ms2", p["gain_rad_per_ms2"]) for p in pilots])
        self.k_close = np.array([_get(p, "gain_close_rad_per_ms2", p["gain_rad_per_ms2"]) for p in pilots])
        self.k_lev = np.array([_get(p, "level_gain_rad_per_ms", 0.0) for p in pilots])
        tau_d = np.array([p["derivative_tau_s"] for p in pilots])
        if np.any(tau_d <= 0):
            raise ValueError("derivative_tau_s must be > 0")
        self.tau_d = tau_d
        self.alpha_d = 1.0 - np.exp(-dt / tau_d)
        self.nd = np.array([int(math.floor(p["reaction_delay_s"] / dt + 0.5)) for p in pilots])
        self.nw = np.array([int(math.floor(_get(p, "level_wait_s", 0.0) / dt + 0.5)) for p in pilots])
        self.tau_r = np.array([p["roll_tau_s"] for p in pilots])
        self.use_truth = np.array([p.get("uses", "vario") == "truth" for p in pilots])
        self.k_feel = np.array([_get(p, "feel_gain_rad_per_ms2", 0.0) for p in pilots])
        tau_f = np.array([_get(p, "feel_tau_s", 0.5) for p in pilots])
        if np.any(tau_f <= 0):
            raise ValueError("feel_tau_s must be > 0")
        self.tau_f = tau_f
        self.alpha_f = 1.0 - np.exp(-dt / tau_f)
        self.feel_thr = np.array([_get(p, "feel_threshold_ms2", 0.0) for p in pilots])
        self.has_feel = bool(np.any(self.k_feel != 0))

        tg = [p.get("tighten") for p in pilots]
        self.has_tighten = np.array([t is not None for t in tg])
        self.t_thr = np.array([t["threshold_ms"] if t else np.inf for t in tg])
        self.t_abs = np.array([bool(t) and t["reference"] == "absolute" for t in tg])
        self.t_bank = np.array([t["bank_deg"] * DEG if t else 0.0 for t in tg])
        self.t_after = np.array([int(math.floor(t["after_s"] / dt + 0.5)) if t else 0 for t in tg])

        sw = [p.get("switch") for p in pilots]
        self.sw = np.array([w is not None for w in sw])
        self.has_switch = bool(np.any(self.sw))
        if self.has_switch:
            g = lambda w, k, d: (w.get(k, d) if w else d)
            self.sw_after = np.array([g(w, "after_turns", 3.0) for w in sw]) * 2 * math.pi
            self.sw_tbank = np.array([g(w, "tight_bank_deg", 60.0) for w in sw]) * DEG
            self.sw_tgain = np.array([g(w, "tight_gain_rad_per_ms2", 0.1) for w in sw])
            self.sw_tdv = np.array([g(w, "tight_speed_kmh", 0.0) for w in sw]) / 3.6
            self.sw_pbank = np.array([g(w, "probe_bank_deg", 40.0) for w in sw]) * DEG
            self.sw_pgain = np.array([g(w, "probe_gain_rad_per_ms2", 0.1) for w in sw])
            self.sw_pturns = np.array([g(w, "probe_turns", 2.0) for w in sw]) * 2 * math.pi
            self.sw_antic = np.array([g(w, "anticipation_s", 1.5) for w in sw])
            self.sw_mem = np.array([g(w, "trigger", "memory") == "memory" for w in sw])
            self.sw_thr = np.array([g(w, "level_threshold_ms", 0.8) for w in sw])
            self.sw_seat = np.array([g(w, "source", "vario") == "seat" for w in sw])
            self.sw_lost = np.array([g(w, "lost_turns", 1.0) for w in sw])
            for w in sw:
                if w and w.get("trigger", "memory") not in ("memory", "level"):
                    raise ValueError(f"unknown switch trigger {w['trigger']!r}")
                if w and w.get("source", "vario") not in ("vario", "seat"):
                    raise ValueError(f"unknown switch source {w['source']!r}")
                if w and w.get("trigger") == "level" and w.get("source", "vario") != "vario":
                    raise ValueError("the level trigger uses the vario")

        # running mean over one nominal turn: only needed by the level term and a relative trigger
        need_mean = (self.k_lev != 0) | (self.has_tighten & ~self.t_abs) | self.sw
        if np.any(need_mean):
            if turn_period is None:
                raise ValueError("turn_period is needed for the level term / relative trigger")
            tp = np.broadcast_to(np.asarray(turn_period, float), (n,))
            self.nm = np.array([max(1, int(math.floor(t / dt + 0.5))) for t in tp])
        else:
            self.nm = np.ones(n, dtype=int)

        # switch memory: perceived signal and heading over 1.25 nominal turns
        # memory of the switch: the last two nominal turns (per flight); ring buffer sized for the longest
        self.sw_n = np.array([int(math.ceil(2.0 * m)) for m in self.nm])
        self.sw_len = int(self.sw_n.max()) if self.has_switch else 1
        self.buf_len = int(self.nd.max()) + 1
        self.lev_len = int((self.nd + self.nw).max()) + 1
        self.reset(0.0)

    def reset(self, w0, seat0=None):
        """w0: first perceived reading; seat0: first w_seat (feel channel), default 0."""
        w0 = np.broadcast_to(np.asarray(w0, float), (self.n,)).copy()
        self.z = w0.copy()
        self.zf = np.zeros(self.n) if seat0 is None else np.broadcast_to(np.asarray(seat0, float), (self.n,)).copy()
        self.feel_buf = np.zeros((self.n, self.buf_len))
        self.last_feel = np.zeros(self.n)
        self.buf = np.zeros((self.n, self.buf_len))
        self.lev_buf = np.zeros((self.n, self.lev_len))
        self.sig_buf = np.zeros((self.n, self.buf_len))
        self.mbuf = np.tile(w0[:, None], (1, int(self.nm.max())))
        self.msum = w0 * self.nm
        self.i = 0
        self.phi_base = self.phi0.copy()
        self.tightened = np.zeros(self.n, dtype=bool)
        self.t_tighten = np.full(self.n, np.nan)
        self.last_rate = np.zeros(self.n)
        self.last_lev = np.zeros(self.n)
        self.cruising = np.zeros(self.n, dtype=bool)
        self.t_entry = np.full(self.n, np.nan)
        self.i_turn = np.zeros(self.n, dtype=int)     # step of the turn-in (0 when starting in the turn)
        self.entry_thr = np.full(self.n, np.inf)
        self.entry_toward = np.ones(self.n, dtype=bool)
        self.core = np.zeros((self.n, 2))
        if self.has_switch:
            self.zs = self.zf.copy()
            self.seat_buf = np.zeros((self.n, self.buf_len))
            self.src_hist = np.zeros((self.n, self.sw_len))
            self.chi_hist = np.zeros((self.n, self.sw_len))
            self.sw_phase = np.zeros(self.n, dtype=int)      # 0 REICH, 1 PROBE, 2 TIGHT
            self.sw_armed = np.zeros(self.n, dtype=bool)
            self.sw_armed_acc = np.zeros(self.n)             # heading turned since armed (rad)
            self.sw_acc = np.zeros(self.n)                   # heading turned in the current phase (rad)
            self.sw_chi_prev = None
            self.sw_target = np.zeros(self.n)
            self.sw_err_prev = np.full(self.n, np.nan)
            self.sw_ref = np.zeros(self.n)
            self.sw_m = np.ones(self.n, dtype=int)           # samples in one tight turn
            self.sw_sum = np.zeros(self.n)                   # running sum of src over the last sw_m samples
            self.sw_t_in = np.zeros(self.n)                  # time since the roll-in (s)
            self.sw_count = np.zeros(self.n, dtype=int)      # roll-ins so far
            self.sw_t_first = np.full(self.n, np.nan)        # time of the first roll-in (s)
            self.sw_time_tight = np.zeros(self.n)            # time spent in TIGHT (s)

    def begin_entry(self, threshold_ms, direction, core_xy):
        """Fly wings level until the perceived reading exceeds threshold_ms, then turn
        towards ("toward") or away from ("away") the side of the track where the core is."""
        if direction not in ("toward", "away"):
            raise ValueError(f"unknown entry direction {direction!r}")
        self.cruising[:] = True
        self.entry_thr[:] = threshold_ms
        self.entry_toward[:] = direction == "toward"
        self.core = np.broadcast_to(np.asarray(core_xy, float), (self.n, 2)).copy()

    def command(self, flight) -> np.ndarray:
        """Roll-rate command for the current flight state."""
        ar = self.ar
        w_p = np.where(self.use_truth, flight.w_te, flight.display)
        self.z = self.z + (w_p - self.z) * self.alpha_d
        rate = (w_p - self.z) / self.tau_d
        # running mean of the filtered reading over one nominal turn
        j = self.i % self.nm
        old = self.mbuf[ar, j]
        self.mbuf[ar, j] = self.z
        self.msum = self.msum + (self.z - old)
        lev = self.z - self.msum / self.nm

        self.buf[:, self.i % self.buf_len] = rate
        self.lev_buf[:, self.i % self.lev_len] = lev
        self.sig_buf[:, self.i % self.buf_len] = self.z
        rate_d = self.buf[ar, (self.i - self.nd) % self.buf_len]
        lev_w = self.lev_buf[ar, (self.i - self.nd - self.nw) % self.lev_len]
        if np.any(self.has_tighten):
            lev_r = self.lev_buf[ar, (self.i - self.nd) % self.lev_len]
            sig_r = self.sig_buf[ar, (self.i - self.nd) % self.buf_len]
            probe = np.where(self.t_abs, sig_r, lev_r)
            fire = self.has_tighten & ~self.tightened & ~self.cruising & (self.i - self.i_turn >= self.t_after) & (probe > self.t_thr)
            self.t_tighten[fire] = self.i * self.dt
            self.tightened |= fire
            self.phi_base = np.where(self.tightened, self.t_bank, self.phi0)
        if np.any(self.cruising):
            sig_e = self.sig_buf[ar, (self.i - self.nd) % self.buf_len]
            fire = self.cruising & (sig_e > self.entry_thr)
            if np.any(fire):
                dx, dy = self.core[:, 0] - flight.x, self.core[:, 1] - flight.y
                # core on the right of the track (heading clockwise from north) <=> sin(chi) dy - cos(chi) dx < 0
                toward = np.where(np.sin(flight.chi) * dy - np.cos(flight.chi) * dx < 0, 1.0, -1.0)
                self.sign = np.where(fire, np.where(self.entry_toward, toward, -toward), self.sign)
                self.t_entry[fire] = self.i * self.dt
                self.i_turn[fire] = self.i
                self.cruising = self.cruising & ~fire
        if self.has_feel:
            seat = flight.w_air + flight.w_gust
            self.zf = self.zf + (seat - self.zf) * self.alpha_f
            acc = (seat - self.zf) / self.tau_f
            acc = np.sign(acc) * np.maximum(np.abs(acc) - self.feel_thr, 0.0)
            self.feel_buf[:, self.i % self.buf_len] = acc
            feel_d = self.feel_buf[ar, (self.i - self.nd) % self.buf_len]
            self.last_feel = feel_d
        if self.has_switch:
            # the level trigger reacts to what the pilot perceives, i.e. after the reaction delay
            self._switch_step(flight, ar, self.lev_buf[ar, (self.i - self.nd) % self.lev_len])
        self.i += 1
        self.last_rate = rate_d
        self.last_lev = lev_w

        kd = np.where(rate_d > 0, self.k_open, self.k_close)
        if self.has_switch:
            ph = np.where(self.sw, self.sw_phase, 0)
            kd = np.where(ph == 1, self.sw_pgain, np.where(ph == 2, self.sw_tgain, kd))
            self.phi_base = np.where(ph == 1, self.sw_pbank, np.where(ph == 2, self.sw_tbank, self.phi_base))
            flight.dv_cmd = np.where(ph == 2, self.sw_tdv, 0.0)
        if self.has_feel:
            mag = np.clip(self.phi_base + self.k_lev * lev_w - kd * rate_d - self.k_feel * feel_d,
                          self.phi_min, self.phi_max)
        else:
            mag = np.clip(self.phi_base + self.k_lev * lev_w - kd * rate_d, self.phi_min, self.phi_max)
        phi_cmd = np.where(self.cruising, 0.0, self.sign * mag)
        return (phi_cmd - flight.phi) / self.tau_r


    def _switch_step(self, flight, ar, lev_r):
        """Pablo's switch technique (see the module docstring). Called once per step after
        the perceived signals are updated; self.i is the current step (not yet incremented)."""
        i = self.i
        seat = flight.w_air + flight.w_gust
        self.zs = self.zs + (seat - self.zs) * self.alpha_d
        self.seat_buf[:, i % self.buf_len] = self.zs
        seat_d = self.seat_buf[ar, (i - self.nd) % self.buf_len]
        sig_d = self.sig_buf[ar, (i - self.nd) % self.buf_len]
        src = np.where(self.sw_seat, seat_d, sig_d)
        # what the pilot associates with each heading: the perceived signal now, the heading now
        self.src_hist[:, i % self.sw_len] = src
        self.chi_hist[:, i % self.sw_len] = flight.chi

        chi = flight.chi
        if self.sw_chi_prev is None:
            self.sw_chi_prev = chi.copy()
        dchi = np.mod(chi - self.sw_chi_prev + math.pi, 2 * math.pi) - math.pi
        self.sw_chi_prev = chi.copy()
        active = self.sw & ~self.cruising
        self.sw_acc = np.where(active, self.sw_acc + np.abs(dchi), self.sw_acc)
        self.sw_armed_acc = np.where(active & self.sw_armed, self.sw_armed_acc + np.abs(dchi), 0.0)
        self.sw_time_tight = self.sw_time_tight + np.where(active & (self.sw_phase == 2), self.dt, 0.0)

        # arm after the Reichmann turns (phase 0) or the probe turns (phase 1)
        need = np.where(self.sw_phase == 0, self.sw_after, self.sw_pturns)
        arm = active & ~self.sw_armed & (self.sw_phase != 2) & (self.sw_acc >= need)
        if np.any(arm):
            mean, chi_pk = self._memory(i, ar)
            w_turn = turn_rate(flight)
            self.sw_target = np.where(arm, chi_pk - self.sign * w_turn * self.sw_antic, self.sw_target)
            self.sw_ref = np.where(arm, mean, self.sw_ref)
            self.sw_armed |= arm
            self.sw_err_prev = np.where(arm, np.nan, self.sw_err_prev)

        # roll-in
        mem_err = np.mod(self.sign * (chi - self.sw_target) + math.pi, 2 * math.pi) - math.pi
        cross = (self.sw_err_prev < 0) & (mem_err >= 0) & (np.abs(mem_err) < 0.5 * math.pi)
        # level trigger: the reading beats its turn mean by the threshold; if a whole turn passes
        # without that (lift too even to show a surge), roll in at the remembered peak anyway
        level_fire = (lev_r > self.sw_thr) | (cross & (self.sw_armed_acc >= 2 * math.pi))
        fire = active & self.sw_armed & np.where(self.sw_mem, cross, level_fire)
        self.sw_err_prev = np.where(self.sw_armed, mem_err, np.nan)
        if np.any(fire):
            if not self.sw_mem.all():
                self.sw_ref = np.where(fire & ~self.sw_mem, self._memory(i, ar)[0], self.sw_ref)
            self.sw_phase = np.where(fire, 2, self.sw_phase)
            self.sw_armed &= ~fire
            # one tight turn, from the steady airspeed at the tight bank
            v_t = flight.speed(self.sw_tbank) + self.sw_tdv
            t_tt = 2 * math.pi * v_t / (G0 * np.tan(self.sw_tbank))
            m = np.clip(np.floor(t_tt / self.dt + 0.5).astype(int), 1, self.sw_n - 1)
            self.sw_m = np.where(fire, m, self.sw_m)
            k = np.arange(self.sw_len)[None, :]
            win = np.where(k < self.sw_m[:, None], self.src_hist[ar[:, None], (i - k) % self.sw_len], 0.0)
            self.sw_sum = np.where(fire, np.cumsum(win, axis=1)[:, -1], self.sw_sum)
            self.sw_t_in = np.where(fire, 0.0, self.sw_t_in)
            self.sw_count = self.sw_count + fire
            self.sw_t_first = np.where(fire & np.isnan(self.sw_t_first), i * self.dt, self.sw_t_first)

        # lost: averaged over the last tight turn, the signal is below the reference -> probe turns
        tight = active & (self.sw_phase == 2)
        old = self.src_hist[ar, (i - self.sw_m) % self.sw_len]
        self.sw_sum = np.where(tight & ~fire, self.sw_sum + src - old, self.sw_sum)
        self.sw_t_in = np.where(tight, self.sw_t_in + self.dt, self.sw_t_in)
        t_check = self.sw_lost * self.sw_m * self.dt
        lost = tight & (self.sw_t_in >= t_check) & (self.sw_sum / self.sw_m < self.sw_ref)
        if np.any(lost):
            self.sw_phase = np.where(lost, 1, self.sw_phase)
            self.sw_acc = np.where(lost, 0.0, self.sw_acc)
        # the turn count of phase 0 starts at the turn-in
        self.sw_acc = np.where(self.cruising, 0.0, self.sw_acc)

    def _memory(self, i, ar):
        """Mean of the perceived signal over the memory (the last two nominal turns, or since the
        start) and the heading of its first harmonic, i.e. where it has been strongest on average.
        Sequential sums, newest sample first (the JS port adds in the same order)."""
        k = np.arange(self.sw_len)[None, :]
        idx = (i - k) % self.sw_len
        nwin = np.minimum(i + 1, self.sw_n)
        mask = k < nwin[:, None]
        hs = np.where(mask, self.src_hist[ar[:, None], idx], 0.0)
        hc = self.chi_hist[ar[:, None], idx]
        mean = np.cumsum(hs, axis=1)[:, -1] / nwin
        dev = np.where(mask, hs - mean[:, None], 0.0)
        sx = np.cumsum(dev * np.sin(hc), axis=1)[:, -1]
        cx = np.cumsum(dev * np.cos(hc), axis=1)[:, -1]
        return mean, np.arctan2(sx, cx)

# The original continuous Reichmann pilot is the special case with only the base keys.
ReichmannPilot = TechniquePilot
