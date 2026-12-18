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
