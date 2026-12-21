# Centring with a lagged instrument: first-harmonic theory

Implemented in `analysis/thermalcore/analytic.py`; checked against the
nonlinear simulation in `analysis/tests/test_theory.py` and
`analysis/results/fig1_theory_vs_sim.png`.

## 1. Assumptions

1. Axisymmetric, steady thermal w(r), locally linear across the circle:
   the offset d of the circle centre from the core is small compared with the
   scale over which the gradient G = −dw/dr changes.
2. Steady circle of radius R, speed V, turn rate ω, nominal bank φ₀; the
   pilot's bank corrections δφ are small.
3. Linear, time-invariant instrument and pilot chain (no saturation, no
   quantisation, noise ignored).
4. Separation of time scales: the offset changes slowly compared with one turn
   (λ ≪ ω), so turn averages are meaningful.

## 2. Signal seen on the circle

Let e_r be the unit vector from the circle centre to the glider and t the unit
tangent (velocity direction). The distance to the core is |d + R e_r| ≈ R + d·e_r, so

    w(θ) ≈ w(R) − G (d · e_r)
    dw/dt = −G ω (d · t)                              (since de_r/dt = ω t)

The first harmonic of the lift around the circle has amplitude G|d| and peaks
on the core side. Its rate of change is largest a quarter turn earlier, where
the glider is heading straight at the core.

## 3. How bank moves the circle

For any planar path, the centre of curvature is c = p + n/κ, with n the inward
normal. With Frenet's formulas (ṗ = V t, ṅ = −κ V t):

    ċ = −(κ̇ / κ²) n                                                     [exact]

Write κ = κ₀ + δκ, δκ = κ_φ δφ with κ_φ = dκ/dφ, and integrate by parts over a
turn. The boundary term is periodic, so the turn-averaged drift is

    ⟨ċ⟩ = −(V/κ₀) ⟨δκ t⟩ = −R V κ_φ ⟨δφ t⟩

Flattening the bank (δφ < 0) while heading along t moves the centre along t.

κ_φ depends on the speed law:

- constant V: κ = g tan φ / V², κ_φ = g sec²φ / V²
- constant C_L: κ = g sin φ / V₁², κ_φ = g cos φ / V₁²

## 4. Reichmann pilot, ideal instrument

With |φ| = φ₀ − k dw/dt, we get δφ = k G ω (d·t). Using ⟨t tᵀ⟩ = I/2:

    ḋ = −λ₀ d,     λ₀ = ½ V² κ_φ k G

For constant C_L this is λ₀ = ½ g k G, independent of bank. The continuous
form of Reichmann's rule is therefore a proper centring law: with an ideal
instrument it reduces the offset exponentially, straight towards the core.

## 5. Lagged instrument

The instrument and pilot chain multiply the first harmonic by
H(jω) = |H| e^{−jΔψ}. The correction is then applied Δψ later around the
circle. Averaging ⟨t(θ − Δψ) t(θ)ᵀ⟩ = ½ Rot(Δψ) gives

    ḋ = −λ₀ |H| Rot(Δψ) d

- The offset decays at σ = λ₀ |H| cos Δψ.
- It precesses at λ₀ |H| sin Δψ, against the sense of the turn: the
  circle centre spirals round the core.
- For Δψ ≥ 90° there is no centring; the offset grows until the
  nonlinearities (finite thermal size, bank limits) stop it.

H(jω) includes, as implemented:

    H = e^{−jω(T_d + T_s/2 + T_p)} · 1/(1 + jωτ) · [needle] · 1/(1 + jωτ_d) · 1/(1 + jωτ_roll)

T_s/2 approximates the zero-order hold of the sampler.

## 6. The pilot's own sink and TE loop

Steepening raises the sink rate and, at constant C_L, the airspeed. Both feed
back into the vario:

    δw_TE = δw_air − c_s δφ,         c_s = dw_s/dφ
    δs    = δw_TE − c_te δφ̇,         c_te = (1 − k_TE) V (dV/dφ) / g

Closing this inner loop at the turn frequency gives

    H_eff = H / (1 − L),   L = k jω H (c_s + jω c_te)

For the LS1-f at 45° (c_s ≈ 1.6 m/s/rad) with the default pilot, closing
this loop adds about 10° of phase lead and 7 % of gain with an ideal vario,
and 5° of lead with the MVP vario. It partly offsets the lag; it does not
remove it. The inner loop has its
own stability limit: in the low-order case without delays it is
k c_s < τ_d + τ_roll + τ. The code checks it from a 2nd-order Padé model.

With no TE compensation (k_TE = 0), c_te ≈ 36 m/rad at 45°. The inner loop is
then unstable (root at +7.6 s⁻¹ with τ = 1 s). The simulated pilot ends up
cycling bank between about 22° and 59°, a "stick thermal" limit cycle, and the
climb ratio drops to about 0.55.

## 7. Numbers for the defaults

LS1-f at 360 kg, constant C_L with margin 1.15, φ₀ = 45°: V = 26.5 m/s (95 km/h),
R = 71.8 m, T = 17.0 s, ω = 0.370 rad/s. MVP thermal: G(R) = 0.022 s⁻¹.
Default pilot: k = 0.3 rad/(m/s²), τ_d = 0.5 s, T_p = 0.3 s, τ_roll = 0.5 s,
so λ₀ = 0.032 s⁻¹ (a 31 s time constant, about two turns).

The table of σ against τ and T_d, theory against simulation, is in
`analysis/results/summary.md`. Agreement is within ±10 % wherever the
simulated offset fell far enough to measure.

## 8. What the theory does not cover

- Time-varying noise. Disturbances far from ω barely move the circle centre,
  because the average over a turn rejects them. Only noise near ω acts. That
  is why a lag filter on the vario pays off only when the raw rate noise is
  large (see the sweep). Frozen spatial structure is different; see
  section 9.
- Large offsets (d comparable to R or σ_c), thermal entry, and the search phase.
- Human perception: thresholds, the audio cadence acting as an extra sampler,
  and learned phase compensation. Phase 3 fits these from sandbox logs.

## 9. Frozen turbulence: where the pilot settles

Add a frozen field u_f(x, y) to the thermal. On a circle centred at c, its
first harmonic is a vector a₁(c), with the same convention as the thermal's
own first harmonic −G d. The centring law drives the total first harmonic to
zero, so the circle settles at

    G d* = a₁                                                      (first order)

**Lag does not move this fixed point.** It multiplies the correction by
|H| Rot(Δψ), and Rot(Δψ)·0 = 0. Lag only changes how fast the circle gets
there, and whether it gets there at all (Δψ < 90°). For a homogeneous field
with covariance C(r), sampled round a circle of radius R:

    E|a₁|² = (2/π) ∫₀^{2π} C(2R sin(Δ/2)) cos Δ dΔ
           = 4σ² e^{−a} I₁(a),   a = R²/L²   (Gaussian C)

d* is a 2-D Gaussian vector, so |d*| has a Rayleigh distribution with
rms √E|a₁|²/G and median rms·√(ln 2). For the defaults (R = 71.8 m,
G = 0.022 s⁻¹, L = 40 m) the median is 10 m at σ = 0.3 m/s and 20 m at
σ = 0.6 m/s, against 2–3 m with no field.

The simulation (`analysis/results/summary_frozen.md`, fig. 4) agrees within
16 % for L ≥ 40 m and τ ≤ 2 s, and within 10 % at L = 80 m. Two departures are informative:

- **Short correlation length (L = 25 m) with a fast vario (τ = 0).** The
  offset is 30–40 % above theory, and the climb is 0.08–0.14 m/s below that
  of a circle centred on the true core. The field's higher harmonics (2ω,
  3ω, …) reach the derivative pilot and make the bank jitter. A lag of
  τ ≈ 1–2 s filters them out and brings both back towards theory. This is
  the noise-versus-lag optimum, but it comes from spatial structure, not
  from sensor noise.
- **τ = 3 s.** The circle has not reached its fixed point within 240 s:
  σ = 0.0065 s⁻¹ is too slow.

The offset is not a loss in itself. At the fixed point the pilot is centred
on the best local lift distribution. For L ≥ 40 m and τ ≥ 1 s the climb
there is within 0.003 m/s of a circle centred on the true core, or better by
up to 0.036 m/s.

## 10. What an offset costs: closed-form climb deficit

For a circle of radius R whose centre is d off the core of an axisymmetric
thermal, expanding |d + R e_r| to second order and averaging round the circle:

    W̄(d) = w(R) + (d²/4) ∇²w(R),      ∇²w = w'' + w'/r

For the MVP thermal at R = 71.8 m, ∇²w = −5.1·10⁻⁴ (m s)⁻¹: 10, 20 and 30 m
of offset cost 0.013, 0.05 and 0.11 m/s. Quadrature gives the same within 1 %
up to 30 m and 3 % at 50 m. With |d| = d₀ e^{−σt}, the height lost in a round
of length T and the climb ratio are

    Δh = d₀² |∇²w| (1 − e^{−2σT}) / (8σ),      ratio ≈ 1 − Δh / (w_c T)

(`analytic.predict_technique`, `ratio_theory`). Against the no-turbulence
sweep (d₀ = 60 m, T = 120 s) this is within 0.02 for σ ≥ 0.0085 s⁻¹, and 0.02 to
0.06 near Δψ = 90°, where the offset stays large. If ∇²w(R) > 0 (a circle
wider than the core), the centred circle is a local minimum of the mean
climb; the centring laws still drive d to zero.

## 11. The technique family

Write the pilot's correction per unit first harmonic of the lift as a
complex gain K, closed round the pilot's own sink and TE loop,
K_eff = K / (1 + K (c_s + jω c_te)). Averaging over a turn gives

    σ = −½ R V κ_φ G · Im K_eff          (centring rate)
    precession = −½ R V κ_φ G · Re K_eff  (positive against the turn)

**Reichmann**, K = −jωkH, gives section 5.

**Level law** ("tighten in the strong lift"), K = k_L H e^{−jωT_w}. The
correction is in phase with the lift, without the derivative's quarter-turn
lead, so

    σ = λ_L |H| sin Δψ_L,      λ_L = ½ V² κ_φ (k_L/ω) G

With a fast vario and an immediate reaction it mostly turns the circle round
the core. It centres fastest when the chain delays it by a quarter turn, and
diverges beyond 180°. Simulated with an ideal vario and k_L = kω =
0.111 rad/(m/s): σ = 0.011 s⁻¹ with no wait, 0.035 s⁻¹ with T_w = 3 s
(Reichmann: 0.033 s⁻¹), divergence at 8 s. Theory within 10–15 %, 25 % at worst.

**Combined**, K = H (k_L − jωk):

    σ = |H| (λ_R cos Δψ + λ_L sin Δψ) = |H| √(λ_R² + λ_L²) · cos(Δψ − atan(k_L / (kω)))

The level term is a phase lead of atan(k_L/(kω)), 45° for k_L = kω. It
rescues slow instruments: with τ = 3 s, σ goes from 0.005 to 0.030 s⁻¹; with
T_d = 1 s and τ = 2 s, from 0 to 0.031 s⁻¹ (simulation; theory within 10 %).

**Asymmetric Reichmann** (k₊ opening, k₋ closing). The describing function
of a two-slope gain on a sinusoid of amplitude A_D (the derivative at ω) has
first-harmonic gain (k₊ + k₋)/2 and a mean of (k₋ − k₊) A_D / π. So it centres
like Reichmann with the mean gain, and banks steeper on average by an amount
that vanishes as d → 0 but rectifies turbulence into a steeper mean bank.
Derived, not yet checked against simulation.

**One-shot tighten.** A step in curvature at the switch point moves the
centre by R − R′ towards the glider's position (c = p + n/κ). Switching at
the lift peak moves it towards the core; lag rotates that by Δψ. With the
constant-C_L law R = V₁²/(g sin φ), so 45° → 55° only shrinks R from 72 to
62 m. ω rises too, so the same vario lag costs more phase afterwards: in a
narrow thermal with a slow vario, tightening loses the thermal.

**Timing rules from the manuals** (straighten 60° after the weakest lift;
level the wings almost a quarter turn after the worst point) match the
geometry: flattening moves the centre along the heading, which points at the
core a quarter turn after the weakest point, and the rules leave about 30°
for instrument and roll lag. Not yet modelled.

## 12. Horizontal gusts: radial flow, gust rejection and the seat of the pants

**Zoom on an offset circle** (corrected 2026-12-20). When the air's velocity
changes along the path, the airspeed changes by dV = −e·du (e the heading);
holding the airspeed turns that into a zoom w_gust = (V/g) dV/dt. Turning in
a uniform flow is no gust. (Until 2026-12-20 the model took the change of
headwind −u·e, which also counted the turn of e: the "downwind turn" error.
It produced a spurious in-phase term ω² u_r(R)/g and missed the steady one
below. The numbers in this section and in section 15 are the corrected ones.)
With u = f(ρ) ρ (f = u_r/ρ) and the glider at c + R e_r, to first order in d/R

    w_gust = −(V²/g) [f(R) + f′(R) (d·e_r)]

- a steady part −(V²/g) u_r(R)/R = −u_r(R) tan φ: in a turn the lift's
  horizontal part m g tan φ points to the circle's centre, and air moving out
  at u_r takes m g tan φ u_r of power. Circling in an outflow costs
  u_r(R) tan φ of climb, in an inflow it gives it. It is real height, so it
  is the same whatever the vario;
- a part in phase with the lift's first harmonic −G (d·e_r), so a TE vario
  (and the seat) see

      G_v = G − (1 − r_g) g_te,   g_te = −(V²/g) f′(R)

  For a linear field (u_r ∝ ρ, f′ = 0) it vanishes: only the curvature of the
  radial profile shows up in the vario. No filter separates it from the lift
  (same frequency and phase); only gust rejection r_g removes it.

**Seat of the pants.** The felt acceleration channel K_F = −jω k_F H_F, with
H_F = e^{−jωT_p}/((1 + jωτ_F)(1 + jωτ_roll)), sees G_F = G − g_te (the body
feels the zoom too) and lies outside the pilot's own sink/TE loop
(section 6), so

    σ = −½ R V κ_φ · Im[(G_v K + G_F K_F) / (1 + K (c_s + jω c_te))] − D(R)/2

The perception dead zone δ enters as its describing-function gain
N = 1 − (2/π)[asin x + x√(1 − x²)], x = δ/A, at the felt amplitude of the
starting offset, A = ω|G_F| d₀/|1 + jωτ_F|. So the formula gives the rate at
the start, and the seat stops helping below d_floor = δ|1 + jωτ_F|/(ω|G_F|)
(12.6 m for δ = 0.1 m/s² with the defaults, 22.7 m in an outflow of 1 m/s).

**Numbers** (defaults: 45°, R = 72 m, T = 17 s, G = 0.022 s⁻¹, σ_c = 100 m).
u_r(R) = 0.70 U and D(R)/2 = 0.0086 U s⁻¹ per m/s of U; steady zoom
−0.70 U m/s; g_te = 0.0024 U s⁻¹, so G_v/G = 1 − 0.11 U with r_g = 0.
Simulation (Reichmann, glider ls1f_360kg, no turbulence, 6 seeds, 150 s, d₀ 60 m),
σ in s⁻¹ (theory → simulation) and climb ratio (theory / simulation):

| vario | U (m/s) | r_g = 0 (TE) | r_g = 1 (inertial) |
|---|---|---|---|
| ideal | +1.0 (outflow) | 0.020 → 0.021; 0.23 / 0.24 | 0.023 → 0.023; 0.24 / 0.25 |
| ideal | +0.5 | 0.026 → 0.027; 0.59 / 0.59 | 0.027 → 0.028; 0.60 / 0.59 |
| ideal | 0 | 0.032 → 0.032; 0.95 / 0.94 | — |
| ideal | −0.5 (inflow) | 0.038 → 0.038; 1.31 / 1.29 | 0.036 → 0.037; 1.31 / 1.29 |
| ideal | −1.0 | 0.044 → 0.043; 1.66 / 1.64 | 0.040 → 0.041; 1.66 / 1.64 |
| τ 1.5 s | +1.0 | 0.009 → 0.011; 0.14 / 0.21 | 0.011 → 0.010; 0.17 / 0.20 |
| τ 1.5 s | +0.5 | 0.014 → 0.015; 0.55 / 0.57 | 0.015 → 0.015; 0.55 / 0.56 |

σ within 10 % (20 % for the slow vario in a 1 m/s outflow). The radial flow
acts mainly through the steady zoom: an outflow of 1 m/s (0.70 m/s at the
circle) takes 0.70 m/s of climb from every instrument, and gust rejection
changes the result by 0.01. Earlier versions of this table (TE outflow 0.81
against 0.93 with rejection) came from the spurious headwind term.

The feel channel (k_F = k = 0.3 rad/(m/s²), τ_F = 0.5 s, 12 seeds, 120 s,
climb ratio): with the slow vario (τ 3 s + 1 s), which cannot centre on its
own (0.43), it reaches 0.94 with no dead zone, 0.88 with 0.1 m/s² and 0.79
with 0.2 m/s²; in moderate turbulence 0.96, 0.93 and 0.89 (turbulence lifts
the felt signal over the threshold). With the slow vario the offset settles
where the seat stops feeling the difference: median 25 m with δ = 0.1 and
42 m with δ = 0.2 (floor 12.6 and 25 m), because below the floor only the
vario acts and it cannot centre. With a fast vario the seat adds 0.01–0.02.
With no dead zone the theory is within 25 % on σ and the closed-form climb
ratio within 0.01; with the dead zone the ratio from the start-of-round σ is
optimistic by up to 0.06, and it predicts the divergence of the slow vario
in a 1 m/s outflow with δ = 0.1 (simulated climb ratio 0.48).

**Two-pole filter.** A critically damped second-order filter with the same
phase lag at the turn frequency as a first-order τ (2 atan(ωτ₂) = atan(ωτ))
gives the same climb with a white-noise sensor (3.5 m/s per 10 Hz sample):
within ±0.015 for τ = 1–3 s, with and without turbulence. Its steeper
roll-off matters for gusts above the turn frequency, not for the radial-flow
error, which sits at the turn frequency.

## 13. Real instruments, same pilot

Default thermal, LS1-f at 45°, d₀ = 60 m, 120 s, 12 seeds; altitude gained
(climb ratio). A centred circle gains 121 m. Instrument values from the
manufacturers' documents (`spec/params/vario`, fields `sources` and `assumed`).

| instrument | Δψ Reichmann | Reichmann, calm | Reichmann, moderate turb. | Reichmann, outflow 0.6 m/s | combined, calm |
|---|---|---|---|---|---|
| LARUS (no delay, gust rejection 0.8 assumed) | 18° | 114 m (0.94) | 116 m (0.95) | 112 m (0.92) | 108 m (0.89) |
| ILEC SB-8/SC-7, 1 s (2nd order) | 43° | 113 m (0.94) | 114 m (0.94) | 105 m (0.87) | 112 m (0.92) |
| ILEC SN10 Filtered (1 s) | 43° | 113 m (0.93) | 114 m (0.94) | 104 m (0.86) | 111 m (0.92) |
| Winter 5 StVM 5 "S" (1.8 s) | 57° | 108 m (0.90) | 110 m (0.91) | 95 m (0.79) | 112 m (0.93) |
| LXNAV S8x/S10x (2 s) | 61° | 106 m (0.88) | 108 m (0.89) | 91 m (0.75) | 112 m (0.93) |
| Borgelt B800 (about 2 s) | 63° | 105 m (0.87) | 107 m (0.88) | 89 m (0.74) | 113 m (0.93) |
| Cambridge 302 (2.3 s to 67 %) | 64° | 105 m (0.86) | 106 m (0.88) | 88 m (0.73) | 113 m (0.93) |
| Winter 5 StVM 5 (3.0 s) | 74° | 96 m (0.79) | 99 m (0.81) | 74 m (0.61) | 112 m (0.93) |
| ILEC SB-8/SC-7, 3 s | 74° | 95 m (0.79) | 98 m (0.81) | 73 m (0.60) | 112 m (0.93) |
| ILEC SN10 Extra Slow / XCVario (3 s) | 76° | 93 m (0.77) | 96 m (0.79) | 70 m (0.58) | 112 m (0.92) |

With Reichmann the instruments rank by the phase lag their time constant
adds at the turn frequency: 21 m between the fastest and the slowest in calm
air, 42 m in a 0.6 m/s outflow. With the combined technique (Reichmann plus
the level term, whose phase lead cancels the lag) they all gain 111–113 m,
except LARUS (108 m), where the lead overshoots (Δψ = −30°). The pilot
gains are assumptions, so this shows the size of the effect, not a ranking
of products.

## 14. Straight-in entry and the wrong-way turn

Scenario (`sim.centring_run(entry=...)`): the glider flies wings level
towards the thermal on a track that passes 50 m from the core, starting
300 m before the point of closest approach (in the sink ring). The pilot
turns in when the perceived reading exceeds 1 m/s, towards the core's side
or the other way (the conservative case: the pilot cannot tell the side).
Then the technique law centres. Default thermal, 45°, 180 s, 12 seeds, no
turbulence unless stated; a circle centred from t = 0 would gain 182 m.

| instrument | turn-in | Reichmann, toward: gain / t(<20 m) | Reichmann, away | away, moderate turb. | combined, away |
|---|---|---|---|---|---|
| LARUS | 10.9 s | 147 m / 51 s | 111 m / 88 s | 108 m / 93 s | 101 m / 83 s |
| ILEC SB-8/SC-7, 1 s | 11.9 s | 150 m / 40 s | 114 m / 98 s | 114 m / 104 s | 119 m / 66 s |
| ILEC SN10 Filtered | 12.1 s | 150 m / 39 s | 111 m / 105 s | 111 m / 107 s | 119 m / 68 s |
| Winter "S" (1.8 s) | 12.8 s | 150 m / 36 s | 92 m / 156 s | 93 m / 149 s | 122 m / 72 s |
| LXNAV S8x/S10x (2 s) | 13.1 s | 149 m / 44 s | 80 m / not in 180 s | 82 m / not | 123 m / 74 s |
| Borgelt B800 | 13.2 s | 149 m / 47 s | 76 m / not | 78 m / not | 123 m / 75 s |
| Cambridge 302 | 13.2 s | 148 m / 51 s | 72 m / not | 74 m / not | 123 m / 76 s |
| Winter (3.0 s) | 14.2 s | 137 m / 162 s | 17 m / not | 22 m / not | 117 m / 94 s |
| ILEC SB-8/SC-7, 3 s | 14.3 s | 136 m / 172 s | 14 m / not | 19 m / not | 117 m / 95 s |
| ILEC SN10 Extra Slow, XCVario (3 s) | 14.3 s | 133 m / not | 0 m / not | 6 m / not | 116 m / 96 s |

Turning the wrong way puts the first circle about 130 m from the core
instead of 35–60 m. There the lift gradient is weak and the signal round
the circle is small, so the instrument's lag decides the outcome: with
Reichmann the 1 s instruments recover in about 100 s, the 2 s ones are still
more than 20 m off after 180 s, and the 3 s ones lose the thermal. The lag
also delays the turn-in by up to 3.4 s (75 m of track). The combined
technique's phase lead brings every instrument in within 66–96 s. The
pilot gains are assumptions; the spread, not the exact numbers, is the
result.

## 15. One-factor sweep (conclusions)

`analysis/scripts/sweep_factors.py` changes one factor at a time on the
section-14 scenario (wrong-way turn, 180 s, moderate turbulence, 24 seeds)
with the ILEC SN10 Filtered and the default Reichmann pilot as reference.
The default speed model is the dynamic one of section 18 (glider
`ls1f_360kg_dyn`, kappa 0.5, T_V 3 s): reference 142 m, results in
`analysis/results/factor_sweep.json`. Headline deltas: lag 1 -> 2 s -13 m,
1 -> 3 s -57 m (3/24 centred); +0.5 / +1 s pure delay -5 / -23 m; 3 m/s
noise per sample with the 1 s filter -9 m, 1 m/s without filter -32 m; 2 Hz
sampling -2 m; 0.5 m/s resolution -2 m; bias +0.5 / -0.5 m/s -3 / +1 m
(only through the turn-in decision; -1 m/s: 23/24 never turn); scale -/+15 %
-4 / +1 m; TE compensation 0 % -25 m (never centres, 56 m tail offset),
80 % +1 m, 90 % 0, 110 % -1 m, 120 % -3 m; radial outflow 0.5 m/s -61 m
(-60 m with full gust rejection: it is the steady u_r tan phi, section 12),
inflow +60 m (until 2026-12-20: -14, -4 and +5 m with the spurious headwind term); seat of the pants +3 m;
combined technique +2 m; asymmetric Reichmann +1 m; speed model kappa -> 1
-8 m, kappa -> 0 +5 m, T_V 1.5 / 6 / 0 s -3 / +1 / -8 m.

`python scripts/sweep_factors.py cl` repeats the sweep with the
instantaneous constant-CL law used before section 18 (reference 110 m,
`factor_sweep_cl.json`: lag 1 -> 3 s -93 m, TE 80 % -105 m, lost), and `v`
with constant airspeed at the 45 deg value (`factor_sweep_v.json`).

Under-compensated TE closes a positive loop bank -> airspeed (constant-CL
speed law, dV/dphi = V tan(phi)/2, about 0.23 m/s per degree at 45 deg) ->
false sink -> steeper bank; its gain scales with k_R (1 - k_TE). With the
instantaneous law, at 90 % a pilot gain of 0.15 loses nothing, 0.3 loses
8 m and 0.45 loses 30 m. With the speed dynamics the false reading is halved
(kappa 0.5) and spread over T_V, and the loop no longer fires: k_R 0.45 gains
143 m at 80 % against 145 m at 100 %.

The one-shot tighten counts after_s from the turn-in; in the straight-in
scenario it otherwise fired during the first (wrong-way) circle.

## 16. Winter on a TE probe versus on plain static

`analysis/scripts/sweep_winter_te.py` flies the Winter 5 StVM 5 (tau 3.0 s)
on a TE probe (`winter_5stvm5`) and on plain static (`winter_5stvm5_static`,
k_TE = 0), with the ILEC SN10 (TE) as the fast reference, four techniques,
three speed laws and a pilot airspeed-hold error. The error is given as the
+- band a pilot sees in one turn, 0 (theoretical only), 2.5, 5, 10, 15 and
20 km/h, taken as 2 sigma_V of a Gauss-Markov process with 3 s correlation
(model.md section 4.2). Pablo's piloting judgement (2026-12-20): +-5 km/h is
very good control, +-5-10 is normal, +-15-20 is a clumsy pilot; it lumps the
pilot's own scatter with the gusts at the thermal's edge. Metric: energy
height h + V^2/2g. Results: `analysis/results/winter_te.json` (24 seeds per
case).

On static the vario reads dh/dt = TE - (V/g) dV/dt; at 95 km/h, 2 km/h gained
in 2 s reads as 0.75 m/s of false sink.

- Speed dynamics (default, entry scenario), combined technique,
  compensated / static / SN10 by band 0, 2.5, 5, 10, 15, 20 km/h:
  150/146/149, 150/142/149, 148/136/147, 143/113/142, 136/79/134,
  129/38/124 m; the static Winter centres in 24, 23, 20, 16, 5 and 1 of 24
  flights. In the normal band (+-5-10) it loses 12-30 m to the compensated
  one and fails to centre in 4-8 of 24; the compensated one loses only 2-7 m,
  through the radius scatter (R ~ V^2), not through its reading. Seat of the
  pants holds the static Winter better (146 / 135 m at +-5 / +-10).
  Pure Reichmann gives static 145 m against compensated 102 m at zero error
  (109 against 99 at +-10): the false reading follows the bank change and
  acts as phase lead on the 3 s lag. Not a practical result: the model pilot
  cannot discount his own stick thermals and the model has no horizontal
  gusts inside the thermal.
- Speed follows the bank instantaneously (constant CL, entry scenario): the bank -> speed ->
  false reading loop of section 15 at full gain. No technique centres
  (0/24 flights); Reichmann -76 m and combined -62 m lose the thermal, with
  the bank oscillating about +-14 deg; level law +34 m (it reacts with the
  opposite sign, so the loop stays damped) against 95 m compensated.
- Airspeed held (constant airspeed at the 45 deg value): identical to the TE
  probe when sigma_V = 0; the cost grows with the band as with the dynamics.
- Circling start (120 s, 60 m), speed following the bank instantaneously:
  compensated 98-117 m, static 69-99 m; the level law is the least affected
  (99 m). With the speed dynamics, zero error: 110-118 m both; +-10 km/h:
  compensated 106-115 m, static 95-110 m (centred in 12-15 of 24).
- Side finding: at constant airspeed dR/dphi = -2R, against -R cot(phi) at
  constant CL (-R at 45 deg), so each bank correction moves the circle twice
  as far; the compensated Winter with the combined technique gains 146 m
  instead of 118 m. The speed law is itself a centring parameter: section 18.

The bands are piloting judgement, not measurements. Lumping the gusts into
the pilot's error favours the TE probe: a horizontal gust is read by a TE
vario too (Nadler), and horizontal turbulence inside the thermal is not
modelled here.

## 17. How large is the pure delay in practice

In a real variometer the pure (transport) delay is one to two orders of
magnitude below the lag, and the study's real-instrument presets use
0-0.1 s (Winter 0, ILEC SB-8 0.005 s published, LXNAV 0.05 s, the rest 0.1 s
assumed):

- Pneumatic lines: the pressure wave travels at the speed of sound, about
  9 ms through 3 m of tubing. The line's resistance and volume add lag, not
  delay, and are small next to the flask.
- Sensors and electronics: the ILEC SB-8 flow sensor responds in 5 ms;
  conversion and processing in digital varios are of order 10-100 ms.
- The exception is a digital filter built as a moving average or regression
  window, which is linear-phase: pure delay of half the window. That delay is
  then the published filter itself, not something added to it.

At the turn frequency 0.1 s is 2 deg of phase, against 20-48 deg for lags of
1-3 s. The pilot is the dominant pure delay: 0.3 s of reaction (6 deg) in the
model, inside the pilot's total of about 27 deg. The dead times of seconds in
the sensitivity sweeps (section 15: +0.5 s, +1 s) and in the generic presets
`slow_tau3_td1` (1 s), `classic_needle` (0.3 s), `fast_digital` and
`two_pole_0p7` (0.25 s) are sensitivity values, not physical ones; those
presets keep them because the golden fixtures depend on them, and the
explorer's archetypes use 0.01 s (pneumatic) and 0.1 s (electronic) instead.

## 18. Airspeed dynamics in the turn

Both quasi-static speed laws (constant CL: V = V1 sqrt(n); constant airspeed)
make the airspeed follow the bank instantly. Neither is physical: with the
stick fixed the airspeed reaches its new trim through the phugoid (period
pi sqrt(2) V/g, about 12 s at 95 km/h), i.e. in roughly a quarter period,
about 3 s, the same time scale as the pilot's corrections; and the pilot
holds the airspeed only in part. The default model (model.md section 4.2,
glider keys `speed_coupling`, `speed_ref_bank_deg`, `speed_response_tau_s`):

    V* = v_ref + kappa (V1 sqrt(n) - v_ref),   v_ref = V1 / sqrt(cos phi_ref)
    T_V dV/dt = V* + dV_pilot - V

with kappa = 0.5 (assumed), T_V = 3 s and phi_ref = 45 deg, so the circle at
45 deg flies at 95 km/h as before (the 182 m bound of section 14 holds).
Defaults kappa = 1, T_V = 0 reproduce the instantaneous constant-CL law bit
for bit.

First harmonic. With bank perturbation delta-phi, the curvature
kappa_c = g tan(phi) / V^2 responds as

    kappa_phi(jw) = g sec^2(phi) / V^2 - (2 g tan(phi) / V^3) (dV*/dphi) / (1 + jw T_V)

so the radius moves first as at constant airspeed and then relaxes toward
the stick-fixed value. For kappa = 1 at 45 deg, dR/dphi = -R (1 + 2 s T_V) /
(1 + s T_V): at the turn frequency (w = 0.37 rad/s) and T_V = 3 s that is
1.63 times the centring gain and 18 deg of phase lead (1.44 and 19.5 deg at
2 s, 1.75 and 15.4 deg at 4 s). The own-sink and TE inner-loop terms carry
the same factor 1 / (1 + jw T_V):

    c_s(jw)  = B 2 n^2 tan(phi) / V + (3 A V^2 - B n^2 / V^2) (dV*/dphi) / (1 + jw T_V)
    c_te(jw) = (1 - k_TE) V (dV*/dphi) / g / (1 + jw T_V)

`analytic.speed_terms` returns the three complex terms; `predict` and
`predict_technique` multiply the loop by kappa_phi / |kappa_phi| (phase) and
solve the inner loop with the extra pole of T_V. Against simulation (circling,
no turbulence, 8 seeds) the decay rate is within 15-20 % in most cases; at
large total phase (Winter with Reichmann, combined with an ideal vario at
T_V 1.5-3 s) the theory is 31-45 % high.

Entry scenario, Reichmann unless stated (m in 180 s; instantaneous constant
CL | dynamics | constant airspeed):

    SN10 1 s              110 | 142 | 147
    LXNAV 2 s              80 | 130 | 125
    Winter 3 s             19 |  96 |  58
    combined, Winter      118 | 145 | 146
    seat, Winter          119 | 144 | 145
    TE 80 %, SN10           5 | 143 | 147
    outflow 0.5, SN10      75 | 128 | 131
    circling, Winter       98 | 110 | 106   (120 s)

For slow varios the dynamic law beats both quasi-static laws because of the
phase lead, so the latter are reference cases, not bounds. Robust across all
three: the slow Winter with pure Reichmann is the worst case; combined and
seat of the pants rescue it; outflow with a slow vario loses the thermal;
precision and accuracy matter little. Model-dependent: the cost of short TE
compensation and of lag (1 -> 3 s: -93 m instantaneous, -57 m dynamic).
kappa, T_V and sigma_V are the first things to calibrate from flight logs
(airspeed and bank at 1 Hz or more).

## 19. Very narrow thermals: radius, stall margin and the switch technique

Pablo's technique for narrow, strong, turbulent thermals (2026-12-20):
Reichmann to probe, then, after at least 3 turns, roll in hard (50-60 deg,
flying faster) where he knows the strong part is, anticipating; hold while
climbing; when the lift is lost, a few near-perfect turns at about 40 deg
with a very attenuated Reichmann, then again. Model: pilot key `switch`
(model.md section 8), presets `switch_tight` (vario memory),
`switch_tight_seat`, `switch_tight_level`; thermal `very_narrow` (Gaussian
6.5 m/s, sigma 45 m, illustrative).

Radius. At a fixed stall margin m (V = m V_S1 sqrt(n)),

    R = V^2 / (g tan phi) = m^2 V_S1^2 / (g sin phi),   w_s(phi) = w_s(45 deg) (n / sqrt 2)^{3/2}

so at the same margin 45 -> 60 deg only shrinks the radius by
sin 45 / sin 60 = 0.82 (72 -> 60 m for the LS1-f at m = 1.15-1.16) and adds
0.75 m/s of own sink; the rest has to come from m (squared) or the wing
loading (V_S1^2). With the study speed law (kappa 0.5) the steady margin at
60 deg is 1.06 (R 50 m); +10 km/h restores 1.16.

Centring stops paying when the circle is wider than the core. For a Gaussian
core the circle-average lift is flat in the offset while R > sqrt(2) sigma
(the Laplacian at R changes sign at R = sqrt(2) sigma); in `very_narrow` at
45 deg (R 72 m > 64 m) the centred climb +0.38 m/s is unchanged up to 30 m of
offset. Centred climbs (LS1-f, dyn law): 45 deg +0.38; 55 deg +5 km/h (m 1.15,
R 62 m) +0.80; 60 deg +10 km/h (m 1.16, R 60 m) +0.63; 55 deg (m 1.09, R 56 m)
+1.35; 60 deg (m 1.06, R 50 m) +1.57 m/s.

Simulation (`very_narrow`, wrong-way entry miss 50 m, 240 s, moderate
turbulence, LS1-f dyn, 24 seeds; median energy-height gain h + V^2/2g, m,
because the switch ends faster):

| technique | SN10 1 s | LXNAV 2 s | Winter 3 s |
|---|---|---|---|
| Reichmann 45 deg | 93 | 106 | 112 |
| combined 45 deg | 61 | 75 | 79 |
| Reichmann at 55 deg from the start | 246 | 101 | -292 |
| one-shot tighten 55 deg | 252 | 179 | -226 |
| switch 60 deg +10 km/h | 71 | 69 | 37 |
| switch 55 deg +5 km/h | 100 | 126 | 104 |
| switch 60 deg, no extra speed | 272 | 137 | 60 |
| switch 60 +10, peak from the seat | 124 | 128 | 66 |
| switch 60 +10, anticipating the vario lag | 74 | 74 | 55 |
| switch 60 +10, no anticipation | 81 | 68 | 21 |
| switch 60 +10, level trigger | 63 | 57 | 75 |

Rough turbulence changes no conclusion (Reichmann 112/121/113, switch 60 deg
no extra speed 264/146/62).

- At 45 deg every vario reaches the ceiling of that radius (about 91 m).
  The Winter's extra (0.55 vs 0.38 m/s late climb) comes from a limit-cycle
  orbit about 30 m from the core with a bank standard deviation of about
  6 deg, not from centring
  **[unexplained, to check]**.
- Flying steeper with Reichmann loses the thermal with slow varios. Theory:
  the total phase of the Winter goes from 66 deg at 45 deg to 84 deg at
  55 deg (omega 0.37 -> 0.50 rad/s), sigma drops 2.3 times, and from the
  wrong-way entry the small circle never reaches the core. Not bank
  saturation: with phi_max 75 deg it still loses it (-270 m).
- The switch never loses the thermal: Reichmann only in slow turns, the
  roll-in by memory. At equal margin it does not pay in this thermal (+0.25
  m/s centred, eaten by 3 Reichmann turns and probe turns at 40 deg, where
  the centred climb is -0.2 m/s).
- Lag enters the switch through the memory: the remembered peak heading lags
  by the vario's phase. With a lag-free reading the roll-in comes 1.0 s
  before the closest point (anticipation 1.5 s minus the 0.5 s filter); with
  the SN10 0.3 s after it; without anticipation 1.8 s after
  (tests/test_switch.py).

Stall caveat. The model has no stall. Quasi-steady, uniform wing, no gust
alleviation, C_Lmax 1.57 and lift slope a = 5.8 /rad **[assume]**: the
vertical gust that reaches C_Lmax is u = V (C_Lmax / a) (1 - 1/m^2), about
0.9 m/s at 60 deg and m 1.06 against 2.2 m/s at m 1.16; at R = 50 m the inner
tip (b/2 = 7.5 m) flies 15 % slower. The no-extra-speed rows are an upper
bound: in rough narrow thermals that margin is not flyable, which is why
pilots add speed when they tighten.

## 20. Realistic thermals: amorphous, evolving and in wind (2026-12-20)

Model: spec/model.md section 3.2. Sweep: `analysis/scripts/sweep_realistic.py`
-> `analysis/results/realistic_thermals.json`. Scenario of section 14
(wrong-way turn, miss 50 m from the thermal's flux centre), 180 s, moderate
turbulence, speed dynamics (ls1f_360kg_dyn), 12 seeds, energy-height gain.

**Reference.** Lobes with the round core's flux concentrate the lift: the
best fixed 45 deg circle (`analytic.best_circle`) climbs 1.3-2.0 m/s in the six
shapes against 1.0 m/s in the round core. So results are given as a fraction
of that circle flown for the whole run; for an evolving thermal, of the best
circle at each moment (an oracle that never lags).

**Amorphous, frozen** (6 shapes, median fraction of the best circle; round core
in brackets): Reichmann SN10 0.74 (0.80), LXNAV 0.73 (0.74), Winter 0.68
(0.55); combined 0.74-0.76 (0.82-0.83); Reichmann + seat 0.72-0.75. Reichmann
is a gradient method on the first harmonic: it climbs to the nearest maximum
of the circle-mean lift, not to the best one (shape 5: 53-65 m of 331 m for
every instrument, stuck on a secondary lobe). Concentrated lobes give steeper
gradients and so faster centring, which is why the slow vario loses less here
than in the round core.

**Evolving** (period 240 s, wander 0.3 sigma_c, strength +-30 %): Reichmann
SN10 0.63, LXNAV 0.59, Winter 0.46 of the oracle; combined 0.61-0.64; seat
0.63-0.65. A moving best circle is followed with a trailing offset
|v| / |mu| (mu = sigma + j precession, below), so lag (smaller |H|, smaller
|mu|) costs more than in a frozen thermal: Winter -0.22, SN10 -0.11.

**Wind: drift of the circle.** In the thermal's frame the circle drifts with
the mean air velocity round it (`analytic.circle_drift`); centred on the
column it is

    v = dU [G(R) + R G'(R) / 2]  downwind

0.050 dU for the wide thermal (sigma_c 100 m, a = 200 m) and 0.35 dU for the
narrow one (sigma_c 60 m, a = 120 m) at R = 72 m. The centring loop
mu (c - c_b) = v(c) settles with the circle trailing the best circle c_b by
|v|/|mu| to first order (`analytic.tracking_offset`; pure delay only turns
the offset while cos dpsi > 0, lag lengthens it). The best circle itself sits
downwind of the peak because of the egg shape. Check (circling start, no
turbulence, 300 s, 6 seeds, Reichmann, circle centre from the core,
simulation / theory): wide thermal, wind 2-6 m/s: 9-31 m / 9-27 m (8-24 m
of it is the best circle's own position, the trailing part is 1-5 m); 8 m/s:
48 m / 35 m for SN10 and LXNAV, the Winter loses the thermal. Narrow thermal,
2 m/s: 19 m / 15 m; from 4 m/s the theory still finds a steady circle but the
simulation loses it.

**Wind: the TE gust at the column's edge.** Circling across the edge, the
glider passes from still air to dU and back once per turn: the airspeed jumps
by up to dU in a couple of seconds and a TE vario reads V dV/g/dt (4 m/s in
2 s: about 5 m/s), locked to the turn and to the circle's position. With
gust rejection the narrow thermal is held: SN10, wind 4 m/s, 19 m and climb
ratio 1.00 (r_g = 1) against 81 m and 0.65 (r_g = 0); wind 6 m/s, 29 m and
0.96 against lost; Winter with r_g = 1 at 6 m/s, 33 m and 0.90. So in this
model narrow thermals are lost in wind by the TE reading of the edge shear,
not by the drift. Around a closed circle a divergence-free flow gives no net
energy (the integral of e.du round the loop is the flux through it, zero),
unlike the radial flow of section 12.

**Wind sweep** (entry, median over 4 directions [range], wind U, the thermal
drifting at U/2, dU = U/2; lost = circle more than 150 m from the core over
the last 60 s, out of 48):

| thermal | U | technique | SN10 1 s | LXNAV 2 s | Winter 3 s | LARUS (r_g 0.8) |
|---|---|---|---|---|---|---|
| wide | 0 | Reichmann | 146 | 135 | 100 | 143 |
| wide | 4 | Reichmann | 130 [115, 141] | 113 [86, 135] | 47 [-3, 105] | 136 [127, 139] |
| wide | 8 | Reichmann | -60, lost 29 | -177, lost 36 | -154, lost 34 | 115 [75, 122] |
| wide | 4 | combined | 141 | 143 | 140 | 127 |
| wide | 8 | combined | 63, lost 16 | 41, lost 20 | -8, lost 16 | 106 |
| narrow | 0 | Reichmann | 155 | 150 | 128 | 151 |
| narrow | 4 | Reichmann | 86 [65, 104] | 107 [-129, 135] | -93, lost 32 | 150 [134, 155] |
| narrow | 8 | Reichmann | lost 48 | lost 48 | lost 48 | 111, lost 12 |
| narrow | 4 | combined | 124 | 148 | 148 | 131 |
| narrow | 8 | combined | -49, lost 22 | 9 | -14 | 104, lost 12 |

The phase lead of the combined technique (section 7) absorbs the edge-gust
error up to dU = 2 m/s for every TE instrument; at dU = 4 m/s only the
gust-rejecting instrument keeps most climbs.

**Column assumptions** (narrow, 8 m/s, wind ahead, Reichmann; SN10 / LARUS):
a = 1.5 sigma_c: 45 / 118 m (p = 2), -90 / 87 (p = 4); a = 2: -65 / 126,
-103 / 97; a = 3: 141 / 137, 149 / 131. A column 2.5 times the circle's radius
shelters the circle and the wind hardly matters; at 2 sigma_c or less the TE
vario loses the thermal. The column's size relative to the circle is the
input these conclusions hang on, and there are no measurements of it here
**[uncertain]**: Predelli's gliders drifted with the thermal while circling in
it (the circle inside the column), and one record shows the wind inside
falling from about 3 to 2 m/s (partly inside).
