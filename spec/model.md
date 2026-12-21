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

### 3.1 Round thermal and radial flow

Model `gauss_ring` (`spec/params/thermal/*.json`), axisymmetric and steady:

    w(r) = W_c exp(−r² / 2σ_c²) − W_s exp(−(r − r_s)² / 2σ_s²)

Lift core plus a ring of compensating sink. With W_s = 0 it is the plain
Gaussian `W₀ exp(−(r/r_c)²)` with r_c = √2 σ_c. The MVP values
(`mvp_gauss_ring`) are illustrative, not fitted **[assume]**.

**Radial flow** (optional `radial_flow_ms`, U; absent = 0). Horizontal air
velocity u_r(r) r̂, from mass continuity with the core: if the core's w
scales with height as f(z) w(r), then r u_r = −(f′/f) ∫₀ʳ w s ds **[phys]**,
which for the Gaussian core gives

    u_r(r) = U σ_c (1 − exp(−r²/2σ_c²)) / (c r),   c = max_x (1 − e^{−x²/2})/x = 0.451256…

U is the peak radial speed (at r = 1.585 σ_c), positive outwards (w weakening
with height, e.g. towards the thermal's top), negative inwards (w
strengthening with height). The horizontal divergence is
D(r) = (U/cσ_c) exp(−r²/2σ_c²). The sink ring carries no radial flow
**[approx]**. Scale: Nadler (SSA/OSTIV 2023) quotes 2 kt of horizontal flow
at the edge of a 10 kt thermal (20 %), and large-eddy simulations with
horizontal flow of the same order as the vertical **[uncertain]**.

### 3.2 Amorphous and evolving thermals, wind

All optional; absent, the thermal is the round, steady one above bit for bit.

**Shape** (`shape`: `lobes` K, `seed`, `spread`, `size_min`, `size_max`,
`aspect_max`). The Gaussian core is replaced by K elliptical Gaussian lobes
drawn once from stream 6 of `shape.seed` (not the flight seed, so every
flight sees the same thermal): per lobe, in this order, ten uniforms u₀…u₉:
centre at ρ = spread σ_c √u₀, bearing 2π u₁; size s = σ_c (s_min +
(s_max − s_min) u₂); axis ratio q = 1 + (q_max − 1) u₃; major-axis bearing
π u₄; weight a = 0.4 + 0.6 u₅; then the evolution draws below. Each lobe is
A exp(−½ [ξ²/(s² q) + η² q/s²]) (ξ, η along and across its major axis), with
A = a W_c σ_c² / Σ a s², so the vertical volume flux equals the round core's;
the lobes are then shifted so their flux centroid sits on `centre_m`.
Defaults 4 lobes, spread 1.2, size 0.35–0.7 σ_c, q ≤ 2.2 **[assume]**: they
give irregular cross-sections, sometimes two cores, like the multi-core
clusters of glider swarm data (Ultsch, Technical Soaring 36(4), 2012), not
fitted. The sink ring stays round.

**Evolution** (`evolve_period_s` P > 0, `evolve_wander` w, `evolve_strength`
ε ≤ 0.5). Lobe k wanders on a circle of radius w σ_c with period
P_k = P (0.8 + 0.4 u₆) from phase γ = 2π u₇, and its strength breathes as
1 + ε [sin(2πt/P′_k + δ) − sin δ], P′_k = P (0.8 + 0.4 u₈), δ = 2π u₉, so at
t = 0 it is the frozen shape. Defaults P 240 s, w 0.3, ε 0.3 **[assume]**: a
shape that changes visibly within one 180 s climb. w_thermal takes the time t.

**Wind** (`wind`: `speed_ms` U, `from_deg`, `drift_fraction` f, `column_scale`,
`edge_exponent` p, `skew_per_ms`, `skew_max`). Predelli (Technical Soaring
47(2), 2023) finds thermals rising vertically in wind, drifting at the wind
they had when they left the ground (about half the wind aloft at the Hamburg
mast), with the air inside moving with the thermal and the outer wind flowing
round it without a wake (drag coefficient about zero) **[phys, few cases]**.
So the model works in the thermal's frame: the outer air passes at
ΔU = (1 − f) U, and the thermal is a soft column of radius a = column_scale σ_c
the wind flows round, with stream function

    ψ = ΔU η G(r),   G(r) = 1 − exp(−(r/a)^p)

(η the crosswind coordinate), so u_ξ = ΔU (G + η² G′/r), u_η = −ΔU ξ η G′/r:
divergence-free, still inside the column, ΔU downwind far from it, up to
1 + p e^{−(1+p)/p} times faster at the flanks. Defaults f 0.5, a = 2 σ_c,
p = 4 **[assume]**: the column size and edge are the least known inputs, and
the results depend on them (centring-theory section 20). The lift is also
stretched downwind, narrow upwind (Martens, cited by Predelli: narrow on the
windward side, widening to leeward): each lobe's (or the core's) normalised
radius is divided by 1 + e cos θ, θ from downwind, e = min(skew_max,
skew_per_ms ΔU) (defaults 0.6 and 0.1 per m/s **[assume]**), and its
strength by 1 + e²/2 to keep the flux. `sim.centring_run(wind_relative=)`
turns the wind with the approach: "head", "tail", "core_side", "far_side" or
degrees clockwise from the track.

Not modelled: tilt (Predelli saw none; with a tilt α the climbing glider
drifts against its section at about its own sink rate × tan α, ~0.25 m/s for
1:4), wind shear with height, thermal break-up in strong wind.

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

Airspeed-hold error (optional, glider keys `speed_error_sigma_kmh` σ_V,
`speed_error_tau_s` T_V, default 0 and 4 s): the pilot does not hold the
law exactly; V = speed(φ) + δV with δV a first-order Gauss–Markov process
in time, δV ← a δV + σ_V √(1−a²) ξ_speed, a = exp(−Δt/T_V), δV = 0 at reset.
Through 4.4 the exchange of height for speed is exact, so a TE vario does not
see δV and an uncompensated one reads −(V/g) dV/dt
**[assume: σ_V and T_V; no measured pilot data]**.

Speed dynamics (optional, glider keys `speed_coupling` κ, `speed_ref_bank_deg`
φ_ref, `speed_response_tau_s` T_r; defaults 1, 45° and 0 = the laws above).
Both laws above are quasi-static: the airspeed follows the bank instantly. With
the stick held, the angle of attack (C_L) stays put and the airspeed tends to the
constant-C_L value, but through the phugoid (period ≈ π√2·V/g, 12 s at 95 km/h);
the pilot also holds speed only in part. The steady-state target becomes
V* = v_ref + κ (V₁√n − v_ref), v_ref = V₁ / √cos φ_ref (`constant_cl` only;
κ = 1 is constant C_L, κ = 0 constant airspeed v_ref), and the airspeed relaxes to
it, V ← V + (1 − e^{−Δt/T_r}) (V* + δV − V); T_r = 0 sets V = V* + δV. At reset
V = V*. Pilot and theory code use V* as the steady-state speed
**[assume: κ and T_r; T_r ≈ a quarter phugoid period is the physical scale]**.

Commanded extra airspeed (pilot, not glider): the switch technique (section 8)
adds ΔV_cmd = tight_speed_kmh / 3.6 to the target while tight, V* + δV + ΔV_cmd
(or V = speed(φ) + δV + ΔV_cmd when T_r = 0); 0 otherwise.

### 4.3 Kinematics

Coordinated, quasi-steady turn **[approx]**: no sideslip, no phugoid.
Speed changes are instantaneous and exchange energy with height
(section 4.4). Turn rate ω = g tan φ / V. The horizontal air motion is the
thermal's radial flow and the wind round it (section 3), both relative to the
thermal: the glider flies at airspeed V on heading χ through it, so its
velocity in the thermal's frame is V (sin χ, cos χ) + u(x, y). When the air's
velocity changes along the path by Δu, the airspeed changes by −e·Δu (e the
heading); turning in a uniform wind changes nothing. Holding the airspeed
turns that into height, V ΔV / g (step 8b). In a turn the lift's horizontal
part m g tan φ points to the circle's centre, so air moving outwards at u_r
takes m g tan φ u_r of power: circling in an outflow costs u_r tan φ of climb,
in an inflow it gives it.

Roll: φ̇ = p, |p| ≤ p_max, |φ| ≤ φ_max. The sandbox maps a held arrow key to
p = ±p_max (42 °/s, carried over from the MVP **[assume]**). The pilot model
commands p = (φ_cmd − φ)/τ_roll.

### 4.4 Energy

    d/dt (h + V²/2g) = w_air − w_s                                              [phys]

The true total-energy (TE) climb is w_TE = w_air − w_s. A pressure-altitude
vario sees ḣ = w_TE − V V̇ / g.

Horizontal gusts. With the airspeed held by the speed law, a change dH of
headwind (H = −u · (sin χ, cos χ)) is a zoom dh = V dH / g **[approx:
quasi-steady]**. Its rate w_gust = V Ḣ / g adds to ḣ and is read as climb by a
TE vario, whose energy is relative to the air. Over a closed lap in a steady
field it averages to zero; it is not lift. This is Nadler's "TE is sensitive
to gusts, as the square of TAS".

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

Input: s = w_TE − (1 − k_TE) V V̇ / g + (1 − r_g) w_gust, with k_TE = 1 for
perfect TE compensation and 0 for none, and r_g (`gust_rejection`, absent = 0)
the fraction of the gust zoom the instrument removes: 0 for a pneumatic or
electronic TE vario, 1 for an ideal inertial one that knows the wind and
reads the air-mass energy. Values between are illustrative **[assume]**. Then, in order:

1. Dead time T_d, rounded to an integer number of steps N_d = ⌊T_d/Δt + ½⌋.
2. Sample and hold every M = max(1, ⌊1/(f_s Δt) + ½⌋) steps:
   m = (1 + e_scale) s_delayed + b + σ_n ξ. Noise is white per sample, so its
   one-sided PSD is 2σ_n²/f_s **[approx: real sensors have coloured noise]**.
3. First-order lag τ, exact discretisation y₁ += (m − y₁)(1 − e^{−Δt/τ}).
4. Optional second-order needle (ω_n, ζ), semi-implicit Euler.
5. Display quantisation q: q ⌊y/q + ½⌋.

Presets in `spec/params/vario` are of two kinds. Archetypes are illustrative
(`mvp_tau1p5` reproduces the MVP instrument). Real instruments (Winter
5 StVM 5 and 5 StVM 5 "S", ILEC SB-8/SC-7 with the 1 s and 3 s filters, ILEC
SN10, Cambridge 302, Borgelt B800, LXNAV S8x/S10x, XCVario, LARUS) take the
time constant, filter order and sample rate from the manufacturer's
documents, listed in `sources`; every value the documents do not give (pure
delay, sensor noise, gust rejection, filter order where unstated) is named in
`assumed` **[assume]**. All assume a good TE probe; in practice the
installation often limits a vario more than the instrument does.

## 7. Step order (normative)

Given roll-rate command p_cmd:

1. p = clip(p_cmd, ±p_max); φ = clip(φ + p Δt, ±φ_max)
2. V_old = V; if σ_V > 0: δV = a δV + σ_V √(1−a²) ξ_speed; V = speed(φ) + δV (with T_r > 0: V ← V + (1 − e^{−Δt/T_r}) (speed(φ) + δV − V), speed(φ) = V*)
3. ω = g tan φ / V; χ = (χ + ω Δt) mod 2π
4. x += (V sin χ + u_x) Δt; y += (V cos χ + u_y) Δt, with (u_x, u_y) the
   horizontal air velocity (radial flow + wind) where the step starts (zero without either)
5. a = exp(−V Δt/L_p); u = a u + σ_p √(1−a²) ξ_turb
6. w_air = w_thermal(x, y, (k + 1) Δt) + u + u_f(x, y)
7. w_s = A V³ + B n² / V
8. ΔE_k = (V² − V_old²)/2g; h += (w_air − w_s) Δt − ΔE_k; w_TE = w_air − w_s
8b. with radial flow or wind only: u_new = u(x, y); ΔV = −[(u_new,x − u_x) sin χ + (u_new,y − u_y) cos χ]
   (the change of the air along the path, at the new heading; until 2026-12-20 the change of
   headwind −u·e was used, which also counted turning in a uniform flow as a gust);
   (u_x, u_y) = u_new; Δz = V ΔV / g; h += Δz; w_gust = Δz/Δt
9. s = w_TE − (1 − k_TE) ΔE_k / Δt (+ (1 − r_g) w_gust with radial flow or wind)
10. vario: delay line write/read, sample if k mod M = 0 (draws ξ_noise), lag, needle, quantise
11. k += 1; t = k Δt

Random numbers: mulberry32, one stream per purpose, stream state
(seed · 0x9E3779B1 + k · 0x85EBCA77) mod 2³² with k = 1 turbulence,
2 vario noise, 3 start geometry, 4 frozen field, 5 airspeed-hold error
(drawn on every step, only when σ_V > 0), 6 thermal shape (from `shape.seed`,
10 uniforms per lobe at creation). The field's modes are drawn
once at creation, in the order g_x, g_y, [s], φ for each mode. Normal deviates by Box–Muller from two
consecutive uniforms, cosine branch only. A ξ is drawn on every step for
turbulence (also when σ = 0) and at every sample instant for noise, so a
seed gives the same streams whatever the parameter values.

Δt = 1/120 s in the sandbox and golden tests; 1/60 s for Python sweeps.

## 8. Pilot model: centring techniques

A pilot is not an automatic controller, so each centring technique is the
rule a pilot applies. One law covers the family (`analysis/thermalcore/pilot.py`,
ported in `web/src/pilots.js`; presets in `spec/params/pilot`):

    |φ_cmd| = clip(φ_base + k_L · lev(t − T_p − T_w) − k_± · D[w_p](t − T_p), φ_min, φ_max)
    D = s / (τ_d s + 1),   w_f = w_p / (τ_d s + 1),   lev = w_f − mean of w_f over one nominal turn

- **Reichmann** (`reichmann_default`): k_+ = k_− = k, k_L = 0. Shallow while
  the reading improves, steepen while it gets worse.
- **Asymmetric** (`reichmann_asymmetric`): k_+ (gain_open, reading improving)
  ≠ k_− (gain_close, reading worse): "open a little, close a lot".
- **Level** (`level_surge`): k = 0, k_L > 0. Steepen while the reading is
  above this turn's average ("tighten in the strong lift"); T_w
  (level_wait_s) is a deliberate extra wait on this term only.
- **Combined** (`combined`): Reichmann plus the level term.
- **One-shot tighten** (`tighten_stay`, key `tighten`): once lev
  (reference `turn_mean`) or w_f (reference `absolute`) exceeds
  threshold_ms, after_s after the turn-in (from t = 0 when the flight starts in the turn), φ_base switches from φ₀ to bank_deg for the
  rest of the flight.
- **Switch** (`switch_tight`, `switch_tight_seat`, `switch_tight_level`, key
  `switch`): Pablo's narrow-thermal technique, a mode switch, not a blend.
  Phase 0 (Reichmann): the law above, unchanged, for after_turns turns of
  heading from the turn-in. Then the pilot is armed: the remembered peak is
  the heading of the first harmonic of the perceived signal s over the memory
  (the last 2 nominal turns), atan2(Σ (s − s̄) sin χ, Σ (s − s̄) cos χ), with
  s = w_f(t − T_p) (vario, its lag included) or the seat signal
  w_seat / (τ_d s + 1) delayed by T_p (`source: seat`); the target heading
  is that peak minus anticipation_s times the current turn rate. Trigger
  `memory`: roll in when the heading crosses the target; trigger `level`:
  when lev(t − T_p) > level_threshold_ms, or at the target once a whole
  armed turn has passed without such a surge. Phase 2 (tight): φ_base =
  tight_bank_deg, gain tight_gain, airspeed + tight_speed_kmh (added to the
  speed law's target, section 4.2). Lost: once lost_turns tight turns have
  passed, the mean of s over the last tight turn (period from the steady
  airspeed at the tight bank) below its mean over the memory before the
  roll-in → phase 1 (probe): φ_base = probe_bank_deg, gain probe_gain, for
  probe_turns turns, then armed again. φ_max is raised to the tight bank
  where needed. Sums run sequentially, newest sample first (Python and JS
  add in the same order). Anticipation, gains and the lost test are
  assumptions **[assume]**.

- **Seat of the pants** (`reichmann_feel`, keys `feel_*`): adds
  −k_F · dz(D_F[w_seat](t − T_p)), D_F = s/(τ_F s + 1), on the vertical
  acceleration the pilot feels with no instrument: w_seat = w_air + w_gust.
  The pilot is assumed to discount the accelerations of their own roll and
  speed changes **[assume]**. dz is a dead zone of feel_threshold_ms2: absolute
  heave detection thresholds measured at 0.3–1 Hz are 0.05–0.15 m/s² (Nesti et
  al. 2014, Exp Brain Res 232:303, table 2); at the turn frequency and under
  the 1.4 g of the turn the real threshold is probably higher **[uncertain]**.

w_p is the vario display, or the true w_TE for the oracle pilot (`uses: truth`).
The mean over one turn is a moving sum over round(T/Δt) samples of w_f, with
T the turn period at φ₀, started full of the initial reading. With only the
Reichmann keys the law is bit for bit the original Reichmann pilot. Gains,
filter, reaction time, roll lag, wait and thresholds are assumptions to be
fitted to flight logs **[assume]**.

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
- `testdata/pilots/*.json`: centring runs of every pilot technique, with
  turbulence, frozen fields, both tighten references, radial flow with and
  without gust rejection, the feel channel, the two-pole filter and the
  switch technique (memory, seat and level triggers, roll-in count and time);
  `web/src/pilots.js` must reproduce them (worst observed difference 3e-13).
- `analysis/tests`: polar fit, mass scaling, energy balance, exact dead time,
  TE compensation, RNG values, golden reproducibility, params.js sync, and
  theory against simulation (±12 %).
