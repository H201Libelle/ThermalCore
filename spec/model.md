# ThermalCore model specification (v0.1)

This document is the contract between the Python reference model
(`analysis/thermalcore`) and the browser sandbox (`web/src/physics.js`).
Section 7 (step order) is normative: both implementations follow it line for
line, and `testdata/golden` checks that they agree.

Status of each statement is marked where it matters:
**[phys]** established physics, **[approx]** a modelling approximation with a
known direction of error, **[assume]** a parameter or behaviour chosen without
data, to be replaced by measurement.

## 1. Purpose

Quantify how the dynamic and static characteristics of a variometer (lag,
dead time, sampling, noise, bias, scale error, total-energy compensation)
limit how well and how fast a pilot can centre a circling sailplane in a
thermal. The analytic model makes the prediction; the Python simulation checks
it with the nonlinear model; the sandbox lets a human pilot test it.

## 2. Units and frames

- SI everywhere inside the models (m, s, rad, m/s). Parameter files use
  human units with explicit suffixes (`_kmh`, `_deg`, `_hz`), converted on load.
- Horizontal frame: x east, y north. Heading χ measured from north, clockwise
  positive. Velocity = V (sin χ, cos χ).
- Bank φ positive to the right, so φ > 0 is a clockwise turn.
- Vertical speeds positive up. Sink rate w_s is positive down.
- g = 9.80665 m/s², ρ = 1.225 kg/m³ (ISA sea level) **[assume]**: altitude
  effects on TAS and turn radius are not modelled yet.

## 3. Thermal

Model `gauss_ring` (`spec/params/thermal/*.json`), axisymmetric and steady:

    w(r) = W_c exp(−r² / 2σ_c²) − W_s exp(−(r − r_s)² / 2σ_s²)

Lift core plus a ring of compensating sink. With W_s = 0 it is the plain
Gaussian `W₀ exp(−(r/r_c)²)` with r_c = √2 σ_c. The MVP values
(`mvp_gauss_ring`) are illustrative, not fitted **[assume]**.

Planned: Allen (2006) updraft model, wind drift and tilt, multiple cores and
spatially frozen structure that is revisited on each lap.

## 4. Glider

### 4.1 Polar

Parabolic drag polar **[approx]**, C_D = C_D0 + K C_L², which gives the sink
rate in a steady turn with load factor n = 1/cos φ:

    w_s(V, n) = A V³ + B n² / V,   A = ρ S C_D0 / 2W,   B = 2 K W / ρ S       [phys, given the polar form]

A and B are a least-squares fit (2×2 normal equations) to the polar points at
the reference mass, then scaled to the flying mass with s = √(m/m_ref):
A_m = A/s², B_m = B s² (the polar moves along lines through the origin) **[phys]**.

LS1-f data: XCSoar `PolarStore.cpp`, entry "LS-1f" (Idaflieg), 345 kg:
100/120/150 km/h → 0.75/0.98/1.60 m/s. Fit residuals < 6 mm/s. At 360 kg the
fit gives a minimum sink of 0.64 m/s at 74 km/h. **Thermalling speeds sit
below the lowest measured point, so sink there is extrapolated and probably
optimistic near C_Lmax** **[approx]**.

S = 9.75 m² and m_max = 390 kg are from the LS1-f flight manual. C_Lmax = 1.57 is
derived, not measured: manual §2.3 gives the green-arc lower limit 80 km/h =
1.1 V_S1 at 390 kg and forward CG, so V_S1 = 72.7 km/h.

### 4.2 Speed law

- `constant_cl` (default): the pilot flies a fixed margin above the stall
  speed for the current load factor, V = m_V · V_S1 · √n = V₁ √n.
  Then R = V₁² / (g sin φ) and w_s = w_s(V₁, 1) · n^{3/2} **[assume: margin m_V = 1.15]**.
- `constant_v`: V fixed; the bank limit becomes min(φ_max, arccos(1/n_max)),
  n_max = ρ S V² C_Lmax / 2W.

The MVP held V constant but scaled sink as n^{3/2}, which is the constant-C_L
law; the two are now consistent.

### 4.3 Kinematics

Coordinated, quasi-steady turn **[approx]**: no sideslip, no wind, no
phugoid. Speed changes are instantaneous and exchange energy with height
(section 4.4). Turn rate ω = g tan φ / V.

Roll: φ̇ = p, |p| ≤ p_max, |φ| ≤ φ_max. The sandbox maps a held arrow key to
p = ±p_max (42 °/s, carried over from the MVP **[assume]**). The pilot model
commands p = (φ_cmd − φ)/τ_roll.

### 4.4 Energy

    d/dt (h + V²/2g) = w_air − w_s                                              [phys]

The true total-energy (TE) climb is w_TE = w_air − w_s. A pressure-altitude
vario sees ḣ = w_TE − V V̇ / g.

## 5. Turbulence

Two independent components (`spec/params/turbulence`), both optional:

**Path component.** First-order Gauss–Markov process in distance flown:

    u_{k+1} = a u_k + σ_p √(1 − a²) ξ_k,   a = exp(−V Δt / L_p),   ξ ~ N(0, 1)

Stationary start, u₀ = σ_p ξ₀. It is not spatially frozen: crossing the same
air on the next lap gives uncorrelated values.

**Frozen field.** A random field fixed in space for the whole flight, built
from M random Fourier modes:

    u_f(x, y) = σ_f √(2/M) Σᵢ cos(k_{x,i} x + k_{y,i} y + φᵢ)

- `gaussian` covariance: k ~ N(0, I/L_f²), giving C(r) = σ_f² exp(−r²/2L_f²).
- `exponential` covariance: k = g / (L_f |s|), with g ~ N(0, I) and
  s ~ N(0, 1) (a 2-D Cauchy distribution), giving C(r) = σ_f² exp(−r/L_f).

Both are exact in the ensemble; any single realisation is approximate.
The field is re-sampled on every lap, so it carries energy at the turn
frequency and its harmonics, which is what interacts with centring (theory
note, section 9). All levels are illustrative **[assume]**. A field that
evolves in time (rising bubbles) is not modelled yet.

## 6. Variometer

Input: s = w_TE − (1 − k_TE) V V̇ / g, with k_TE = 1 for perfect TE
compensation and 0 for none. Then, in order:

1. Dead time T_d, rounded to an integer number of steps N_d = ⌊T_d/Δt + ½⌋.
2. Sample and hold every M = max(1, ⌊1/(f_s Δt) + ½⌋) steps:
   m = (1 + e_scale) s_delayed + b + σ_n ξ. Noise is white per sample, so its
   one-sided PSD is 2σ_n²/f_s **[approx: real sensors have coloured noise]**.
3. First-order lag τ, exact discretisation y₁ += (m − y₁)(1 − e^{−Δt/τ}).
4. Optional second-order needle (ω_n, ζ), semi-implicit Euler.
5. Display quantisation q: q ⌊y/q + ½⌋.

Presets in `spec/params/vario` are illustrative, not specific products,
except `mvp_tau1p5`, which reproduces the MVP instrument.

## 7. Step order (normative)

Given roll-rate command p_cmd:

1. p = clip(p_cmd, ±p_max); φ = clip(φ + p Δt, ±φ_max)
2. V_old = V; V = speed(φ)
3. ω = g tan φ / V; χ = (χ + ω Δt) mod 2π
4. x += V sin χ Δt; y += V cos χ Δt
5. a = exp(−V Δt/L_p); u = a u + σ_p √(1−a²) ξ_turb
6. w_air = w_thermal(x, y) + u + u_f(x, y)
7. w_s = A V³ + B n² / V
8. ΔE_k = (V² − V_old²)/2g; h += (w_air − w_s) Δt − ΔE_k; w_TE = w_air − w_s
9. s = w_TE − (1 − k_TE) ΔE_k / Δt
10. vario: delay line write/read, sample if k mod M = 0 (draws ξ_noise), lag, needle, quantise
11. k += 1; t = k Δt

Random numbers: mulberry32, one stream per purpose, stream state
(seed · 0x9E3779B1 + k · 0x85EBCA77) mod 2³² with k = 1 turbulence,
2 vario noise, 3 start geometry, 4 frozen field. The field's modes are drawn
once at creation, in the order g_x, g_y, [s], φ for each mode. Normal deviates by Box–Muller from two
consecutive uniforms, cosine branch only. A ξ is drawn on every step for
turbulence (also when σ = 0) and at every sample instant for noise, so a
seed gives the same streams whatever the parameter values.

Δt = 1/120 s in the sandbox and golden tests; 1/60 s for Python sweeps.

## 8. Pilot model (Python only)

Reichmann-type continuous law, `spec/params/pilot`:

    |φ_cmd| = clip(φ₀ − k · D[w_p](t − T_p), φ_min, φ_max),   D = s / (τ_d s + 1)

w_p is the vario display, or the true w_TE for the oracle pilot (`uses: truth`).
Gain, derivative filter, reaction time and roll lag are assumptions to be
fitted to human flight logs in phase 3 **[assume]**.

## 9. Metrics

From the instantaneous centre of curvature c = p + (V/ω)(cos χ, −sin χ):

- d(t) = |c − core|, and d̄(t), its trailing average over one turn period.
- climb ratio = mean climb over the run / climb of a perfectly centred circle
  at nominal bank.
- t_target: first time d̄ < 20 m.
- d_tail: mean d̄ over the last 30 s.
- decay rate σ = ln(0.7/0.3) / (t(0.3 d₀) − t(0.7 d₀)), and the precession
  rate of the offset bearing over the same window.

Sandbox logs (`thermalcore-flight-log`, key E). Version 2 carries:

- the seed, Δt and every parameter;
- the launch state, from `gameStart` (stream 3);
- the number of steps flown;
- the roll-command events [k, c], meaning command c ∈ {−1, 0, +1} applies from step k onwards;
- 10 Hz samples.

`analysis/thermalcore/flightlog.py` re-flies the log step by step and
checks it against the samples. Agreement is at the rounding of the stored
samples (5e-4). It then computes the same metrics as for the simulations,
plus a first fit of the Reichmann law to the human's bank and vario data.
Version 1 logs (no events) can be summarised but not replayed.

## 10. Validation

- `testdata/golden/*.json`: six open-loop trajectories covering both speed
  laws, all vario features, path turbulence and frozen fields with both
  covariances.
- `testdata/logs/fixture_v2.json`: a log written by the game's own log code
  (`web/test/make_fixture_log.js`), which Python must replay exactly. `node --test "web/test/*.test.js"` replays
  them in JS and fails above 1e-7 absolute; the worst observed difference is 1.4e-12 m (altitude after 26 s).
- `analysis/tests`: polar fit, mass scaling, energy balance, exact dead time,
  TE compensation, RNG values, golden reproducibility, params.js sync, and
  theory against simulation (±12 %).
