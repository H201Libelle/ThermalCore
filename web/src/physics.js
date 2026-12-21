/* ============================================================================
 * ThermalCore physics — JavaScript port of analysis/thermalcore/model.py
 *
 * The Python package is the reference model. This file follows the same
 * order of operations (spec/model.md, section 6) for a single flight, and
 * web/test/golden.test.js checks it against testdata/golden/*.json.
 *
 * No DOM access: the same file runs in the browser (window.TCPhysics) and
 * under Node (module.exports).
 *
 * Units: SI. Frame: x east, y north, heading chi from north, clockwise
 * positive; bank phi positive to the right.
 * ========================================================================== */

(function (root) {
  'use strict';

  const G0 = 9.80665;
  const DEG = Math.PI / 180;
  const TWO_PI = 2 * Math.PI;
  // max over x of (1 - exp(-x^2/2)) / x (at x = 1.5852): normalises the radial-flow profile
  const RADIAL_PEAK = 0.45125623407830817;

  const STREAM_TURBULENCE = 1;
  const STREAM_VARIO_NOISE = 2;
  const STREAM_START = 3;
  const STREAM_FIELD = 4;
  const STREAM_SPEED = 5;
  const STREAM_SHAPE = 6;

  /* ------------------------------------------------------------- random */

  /** Stream state from a user seed: (seed*0x9E3779B1 + k*0x85EBCA77) mod 2^32. */
  function streamSeed(seed, stream) {
    return (Math.imul(seed >>> 0, 0x9E3779B1) + Math.imul(stream, 0x85EBCA77)) >>> 0;
  }

  /** mulberry32; bit-identical to analysis/thermalcore/rng.py. */
  function makeRng(state) {
    let a = state >>> 0;
    const uniform = () => {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = Math.imul(a ^ (a >>> 15), a | 1);
      t = (t + Math.imul(t ^ (t >>> 7), t | 61)) ^ t;
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
    const normal = () => {
      const u1 = uniform();
      const u2 = uniform();
      return Math.sqrt(-2 * Math.log(1 - u1)) * Math.cos(TWO_PI * u2);
    };
    return { uniform, normal };
  }

  /* ------------------------------------------------------------- thermal */

  /**
   * Relative wind of a thermal (model._wind, model.md 3.2): the outer air passes
   * the thermal at dU = (1 - drift_fraction) speed_ms; windFrom (deg) overrides
   * wind.from_deg. Returns {du, wx, wy, e}: downwind unit vector and egg skew.
   */
  function windOf(th, windFrom) {
    const wd = th.wind;
    if (!wd) return { du: 0, wx: 0, wy: 0, e: 0 };
    const df = wd.drift_fraction === undefined ? 0.5 : wd.drift_fraction;
    const du = (1 - df) * (wd.speed_ms || 0);
    const frm = windFrom === undefined || windFrom === null ? (wd.from_deg || 0) : windFrom;
    const a = frm * (Math.PI / 180);
    const sMax = wd.skew_max === undefined ? 0.6 : wd.skew_max;
    const sPer = wd.skew_per_ms === undefined ? 0.1 : wd.skew_per_ms;
    return { du, wx: -Math.sin(a), wy: -Math.cos(a), e: Math.min(sMax, sPer * Math.abs(du)) };
  }

  const LOBES = new Map();
  /** Amorphous core (model.thermal_lobes): K elliptical lobes from stream STREAM_SHAPE of shape.seed. */
  function thermalLobes(th) {
    const sh = th.shape;
    if (!sh) return null;
    const key = JSON.stringify([sh, th.core_strength_ms, th.core_sigma_m]);
    if (LOBES.has(key)) return LOBES.get(key);
    const g = (k, d) => (sh[k] === undefined ? d : sh[k]);
    const K = g('lobes', 4) | 0;
    const r = makeRng(streamSeed(g('seed', 1), STREAM_SHAPE));
    const a0 = th.core_strength_ms, s0 = th.core_sigma_m;
    const spread = g('spread', 1.2), smin = g('size_min', 0.35), smax = g('size_max', 0.7), per = g('evolve_period_s', 0);
    const L = { cx: [], cy: [], size: [], q: [], mx: [], my: [], amp: [], per1: [], gam: [], per2: [], dlt: [],
      wander: g('evolve_wander', 0.3) * s0, eps: g('evolve_strength', 0.3) };
    const wt = [];
    for (let k = 0; k < K; k++) {
      const u = [];
      for (let j = 0; j < 10; j++) u.push(r.uniform());
      const rho = spread * s0 * Math.sqrt(u[0]);
      const alpha = TWO_PI * u[1];
      L.cx.push(rho * Math.sin(alpha)); L.cy.push(rho * Math.cos(alpha));
      L.size.push(s0 * (smin + (smax - smin) * u[2]));
      L.q.push(1 + (g('aspect_max', 2.2) - 1) * u[3]);
      const beta = Math.PI * u[4];
      L.mx.push(Math.sin(beta)); L.my.push(Math.cos(beta));
      wt.push(0.4 + 0.6 * u[5]);
      L.per1.push(per * (0.8 + 0.4 * u[6])); L.gam.push(TWO_PI * u[7]);
      L.per2.push(per * (0.8 + 0.4 * u[8])); L.dlt.push(TWO_PI * u[9]);
    }
    let sw = 0;
    for (let k = 0; k < K; k++) sw += wt[k] * L.size[k] * L.size[k];
    const scale = a0 * s0 * s0 / sw;
    for (let k = 0; k < K; k++) L.amp.push(wt[k] * scale);
    let ft = 0, fx = 0, fy = 0;
    for (let k = 0; k < K; k++) ft += L.amp[k] * L.size[k] * L.size[k];
    for (let k = 0; k < K; k++) fx += L.amp[k] * L.size[k] * L.size[k] * L.cx[k];
    for (let k = 0; k < K; k++) fy += L.amp[k] * L.size[k] * L.size[k] * L.cy[k];
    const ox = fx / ft, oy = fy / ft;
    for (let k = 0; k < K; k++) { L.cx[k] -= ox; L.cy[k] -= oy; }
    LOBES.set(key, L);
    return L;
  }

  /** Lobe centres (offsets from the thermal centre) and strengths at time t (model.lobe_state). */
  function lobeState(L, t) {
    if (L.per1[0] <= 0 || t === 0) return { cx: L.cx, cy: L.cy, amp: L.amp };
    const cx = [], cy = [], amp = [];
    for (let k = 0; k < L.cx.length; k++) {
      const a1 = TWO_PI * t / L.per1[k] + L.gam[k];
      cx.push(L.cx[k] + L.wander * (Math.sin(a1) - Math.sin(L.gam[k])));
      cy.push(L.cy[k] + L.wander * (Math.cos(a1) - Math.cos(L.gam[k])));
      amp.push(L.amp[k] * (1 + L.eps * (Math.sin(TWO_PI * t / L.per2[k] + L.dlt[k]) - Math.sin(L.dlt[k]))));
    }
    return { cx, cy, amp };
  }

  /** (r / (1 + e cos theta))^2, cos theta = p.w / r (model._egg). */
  function egg(r2, pw, e) {
    const r = Math.sqrt(r2);
    const den = r + e * pw;
    return den > 0 ? r2 * r2 / (den * den) : 0;
  }

  /**
   * Horizontal air velocity [east, north] relative to the thermal, m/s
   * (model.thermal_uv): radial flow (continuity with the Gaussian core, peak
   * radial_flow_ms at r = 1.585 sigma, outwards positive) + the wind round a
   * soft column, psi = dU eta (1 - exp(-(r/a)^p)).
   */
  function thermalUV(th, x, y, windFrom) {
    const ur = th.radial_flow_ms || 0;
    const W = windOf(th, windFrom);
    if (ur === 0 && W.du === 0) return [0, 0];
    const dx = x - th.centre_m[0];
    const dy = y - th.centre_m[1];
    const r2 = dx * dx + dy * dy;
    let ux = 0, uy = 0;
    if (ur !== 0) {
      const s = th.core_sigma_m;
      const f = r2 > 1e-12
        ? ur * s * (1 - Math.exp(-r2 / (2 * s * s))) / (RADIAL_PEAK * r2)
        : ur / (2 * RADIAL_PEAK * s);
      ux = f * dx; uy = f * dy;
    }
    if (W.du !== 0) {
      const wd = th.wind;
      const a = (wd.column_scale === undefined ? 2 : wd.column_scale) * th.core_sigma_m;
      const pe = wd.edge_exponent === undefined ? 4 : wd.edge_exponent;
      const sv = Math.pow(r2 / (a * a), 0.5 * pe);
      const ex = Math.exp(-sv);
      const gg = 1 - ex;
      const hh = r2 > 1e-12 ? pe * sv * ex / r2 : (pe === 2 ? 2 / (a * a) : 0);
      const xi = dx * W.wx + dy * W.wy;
      const eta = dx * W.wy - dy * W.wx;
      const uXi = W.du * (gg + eta * eta * hh);
      const uEta = -W.du * xi * eta * hh;
      ux += uXi * W.wx + uEta * W.wy;
      uy += uXi * W.wy - uEta * W.wx;
    }
    return [ux, uy];
  }

  /** Vertical air velocity at (x, y) and time t (model.thermal_w): Gaussian core or lobes, egg-skewed by wind, minus the ring. */
  function thermalW(th, x, y, t, windFrom) {
    const dx = x - th.centre_m[0];
    const dy = y - th.centre_m[1];
    const r2 = dx * dx + dy * dy;
    const L = thermalLobes(th);
    const W = windOf(th, windFrom);
    let core;
    if (!L && W.e === 0) {
      core = th.core_strength_ms * Math.exp(-r2 / (2 * th.core_sigma_m * th.core_sigma_m));
    } else if (!L) {
      const rho2 = egg(r2, dx * W.wx + dy * W.wy, W.e);
      core = th.core_strength_ms / (1 + 0.5 * W.e * W.e) * Math.exp(-rho2 / (2 * th.core_sigma_m * th.core_sigma_m));
    } else {
      const S = lobeState(L, t || 0);
      core = 0;
      for (let k = 0; k < S.cx.length; k++) {
        const px = dx - S.cx[k], py = dy - S.cy[k];
        const xi = px * L.mx[k] + py * L.my[k];
        const eta = px * L.my[k] - py * L.mx[k];
        const s2 = L.size[k] * L.size[k];
        let n2 = xi * xi / (s2 * L.q[k]) + eta * eta * L.q[k] / s2;
        if (W.e !== 0) {
          const p2 = px * px + py * py;
          n2 = n2 * egg(p2, px * W.wx + py * W.wy, W.e) / (p2 > 0 ? p2 : 1);
        }
        core += S.amp[k] / (1 + 0.5 * W.e * W.e) * Math.exp(-0.5 * n2);
      }
    }
    const d = Math.sqrt(r2) - th.ring_radius_m;
    const ring = th.ring_strength_ms * Math.exp(-(d * d) / (2 * th.ring_sigma_m * th.ring_sigma_m));
    return core - ring;
  }

  /* ------------------------------------------------- frozen turbulence */

  /** Random Fourier modes from stream STREAM_FIELD; same draws as model.make_field. */
  function makeField(turb, seed) {
    const m = turb.field_modes | 0;
    const L = turb.field_length_m;
    const cov = turb.field_covariance;
    if (cov !== 'gaussian' && cov !== 'exponential') throw new Error(`unknown field_covariance ${cov}`);
    const r = makeRng(streamSeed(seed, STREAM_FIELD));
    const kx = new Float64Array(m);
    const ky = new Float64Array(m);
    const ph = new Float64Array(m);
    for (let i = 0; i < m; i++) {
      const gx = r.normal();
      const gy = r.normal();
      let scale = 1 / L;
      if (cov === 'exponential') scale /= Math.abs(r.normal());
      kx[i] = gx * scale;
      ky[i] = gy * scale;
      ph[i] = TWO_PI * r.uniform();
    }
    const amp = m > 0 ? turb.field_sigma_ms * Math.sqrt(2 / m) : 0;
    return { kx, ky, ph, amp };
  }

  function fieldW(field, x, y) {
    if (field.amp === 0) return 0;
    let s = 0;
    for (let i = 0; i < field.kx.length; i++) s += Math.cos(field.kx[i] * x + field.ky[i] * y + field.ph[i]);
    return field.amp * s;
  }

  /* -------------------------------------------------------------- glider */

  /** Least-squares fit of w = A V^3 + B / V through the 2x2 normal equations. */
  function fitPolar(points) {
    let s66 = 0, s22 = 0, sm22 = 0, rw3 = 0, rw1 = 0;
    for (const p of points) {
      const v = p.v_kmh / 3.6;
      s66 += v ** 6;
      s22 += v ** 2;
      sm22 += v ** -2;
      rw3 += p.sink_ms * v ** 3;
      rw1 += p.sink_ms / v;
    }
    const det = s66 * sm22 - s22 * s22;
    return { A: (rw3 * sm22 - s22 * rw1) / det, B: (s66 * rw1 - s22 * rw3) / det };
  }

  function deriveGlider(g) {
    const fit = fitPolar(g.polar.points);
    const s = Math.sqrt(g.mass_kg / g.polar.reference_mass_kg);
    const A = fit.A / (s * s);
    const B = fit.B * s * s;
    const weight = g.mass_kg * G0;
    const vs1 = Math.sqrt(2 * weight / (g.rho_kg_m3 * g.wing_area_m2 * g.cl_max));
    let maxBank = g.max_bank_deg * DEG;
    let v1 = NaN;
    let v0 = NaN;
    if (g.speed_mode === 'constant_cl') {
      v1 = g.thermal_speed_margin * vs1;
    } else if (g.speed_mode === 'constant_v') {
      v0 = g.airspeed_kmh / 3.6;
      const nMax = g.rho_kg_m3 * g.wing_area_m2 * v0 * v0 * g.cl_max / (2 * weight);
      if (nMax <= 1) throw new Error('constant_v airspeed is below the 1-g stall speed');
      maxBank = Math.min(maxBank, Math.acos(1 / nMax));
    } else {
      throw new Error(`unknown speed_mode ${g.speed_mode}`);
    }
    return {
      mode: g.speed_mode, A, B, weight_N: weight, vs1, v1, v0, max_bank: maxBank,
      roll_rate_max: g.roll_rate_max_deg_s * DEG,
      // speed dynamics (model.md 4.2): steady-state coupling to the constant-CL law and response time
      kappa: g.speed_coupling ?? 1,
      v_ref: g.speed_mode === 'constant_cl' ? v1 / Math.sqrt(Math.cos((g.speed_ref_bank_deg ?? 45) * DEG)) : v0,
      t_resp: g.speed_response_tau_s || 0
    };
  }

  // steady-state airspeed for bank phi (the target the airspeed relaxes to)
  function speedOf(gd, phi) {
    if (gd.mode !== 'constant_cl') return gd.v0;
    const v = gd.v1 / Math.sqrt(Math.cos(phi));
    const k = gd.kappa ?? 1;
    return k === 1 ? v : gd.v_ref + k * (v - gd.v_ref);
  }

  function sinkOf(gd, v, phi) {
    const n = 1 / Math.cos(phi);
    return gd.A * v * v * v + gd.B * n * n / v;
  }

  function turnRate(gd, phi) {
    return G0 * Math.tan(phi) / speedOf(gd, phi);
  }

  function turnRadius(gd, phi) {
    const w = Math.abs(turnRate(gd, phi));
    return w < 1e-6 ? Infinity : speedOf(gd, phi) / w;
  }

  /* --------------------------------------------------------------- vario */

  function varioSteps(v, dt) {
    const nd = Math.floor(v.dead_time_s / dt + 0.5);
    const m = Math.max(1, Math.floor(1 / (v.sample_rate_hz * dt) + 0.5));
    return { nd, m };
  }

  /* -------------------------------------------------------------- flight */

  /**
   * One flight. params = { thermal, glider, turbulence, vario } as loaded from
   * spec/params; seed is an unsigned 32-bit integer.
   */
  function createFlight(params, dt, seed) {
    const gd = deriveGlider(params.glider);
    const v = params.vario;
    const steps = varioSteps(v, dt);
    const f = {
      params, gd, dt, seed: seed >>> 0,
      thermal: params.thermal,
      turbSigma: params.turbulence.path_sigma_ms,
      turbLen: params.turbulence.path_length_m,
      field: makeField(params.turbulence, seed >>> 0),
      nd: steps.nd,
      mSamp: steps.m,
      alpha1: v.tau_s > 0 ? 1 - Math.exp(-dt / v.tau_s) : 1,
      hasNeedle: !!v.needle,
      wn: v.needle ? TWO_PI * v.needle.natural_freq_hz : 0,
      zeta: v.needle ? v.needle.damping : 0,
      hasRadial: (params.thermal.radial_flow_ms || 0) !== 0 || windOf(params.thermal).du !== 0,
      windFrom: params.thermal.wind ? (params.thermal.wind.from_deg || 0) : 0,
      gustPass: 1 - (v.gust_rejection || 0),
      rngTurb: makeRng(streamSeed(seed, STREAM_TURBULENCE)),
      rngNoise: makeRng(streamSeed(seed, STREAM_VARIO_NOISE)),
      rngSpeed: makeRng(streamSeed(seed, STREAM_SPEED)),
      svSigma: (params.glider.speed_error_sigma_kmh || 0) / 3.6,
      svTau: params.glider.speed_error_tau_s || 4.0,
      aResp: gd.t_resp > 0 ? 1 - Math.exp(-dt / gd.t_resp) : 1,
      buf: new Float64Array(steps.nd + 1),
      // state
      x: 0, y: 0, chi: 0, phi: 0, v: 0, h: 0, u: 0, u_field: 0,
      w_air: 0, w_s: 0, w_te: 0, s_in: 0,
      ux: 0, uy: 0, w_gust: 0, dv: 0, dvCmd: 0,
      held: 0, y1: 0, y2: 0, y2dot: 0, display: 0,
      k: 0, t: 0
    };
    return f;
  }

  function quantise(f, y) {
    const q = f.params.vario.quantization_ms;
    return q > 0 ? q * Math.floor(y / q + 0.5) : y;
  }

  function wrap(a) {
    a %= TWO_PI;
    return a < 0 ? a + TWO_PI : a;
  }

  /** Place the flight; varioInit = null loads the true TE climb into the vario. */
  function reset(f, x, y, chi, phi, h, varioInit) {
    f.x = x;
    f.y = y;
    f.chi = wrap(chi);
    f.phi = Math.max(-f.gd.max_bank, Math.min(f.gd.max_bank, phi));
    f.h = h;
    f.dv = 0;
    f.dvCmd = 0;
    f.v = speedOf(f.gd, f.phi);
    f.u = f.turbSigma * f.rngTurb.normal();
    f.u_field = fieldW(f.field, f.x, f.y);
    f.w_air = thermalW(f.thermal, f.x, f.y, 0, f.windFrom) + f.u + f.u_field;
    f.w_s = sinkOf(f.gd, f.v, f.phi);
    f.w_te = f.w_air - f.w_s;
    f.s_in = f.w_te;
    if (f.hasRadial) {
      const uv = thermalUV(f.thermal, f.x, f.y, f.windFrom);
      f.ux = uv[0];
      f.uy = uv[1];
    } else {
      f.ux = 0; f.uy = 0;
    }
    f.w_gust = 0;
    const init = varioInit === null || varioInit === undefined ? f.w_te : varioInit;
    f.buf.fill(init);
    f.held = init;
    f.y1 = init;
    f.y2 = init;
    f.y2dot = 0;
    f.display = quantise(f, init);
    f.k = 0;
    f.t = 0;
  }

  /** Advance by dt with roll-rate command pCmd (rad/s). Same order as model.Flight.step. */
  function step(f, pCmd) {
    const dt = f.dt;
    const gd = f.gd;
    const v = f.params.vario;

    // 1. roll
    const p = Math.max(-gd.roll_rate_max, Math.min(gd.roll_rate_max, pCmd));
    f.phi = Math.max(-gd.max_bank, Math.min(gd.max_bank, f.phi + p * dt));
    // 2. speed law (+ the pilot's airspeed-hold error, Gauss-Markov in time)
    const vOld = f.v;
    if (f.svSigma > 0) {
      const a = Math.exp(-dt / f.svTau);
      f.dv = a * f.dv + f.svSigma * Math.sqrt(1 - a * a) * f.rngSpeed.normal();
    }
    // dvCmd: extra airspeed the pilot commands (switch technique, tight phase); 0 otherwise
    if (gd.t_resp > 0) {
      // the airspeed relaxes to the target instead of following it instantly
      const vt = speedOf(gd, f.phi) + f.dv + f.dvCmd;
      f.v = f.v + f.aResp * (vt - f.v);
    } else {
      f.v = speedOf(gd, f.phi) + f.dv + f.dvCmd;
    }
    // 3. heading, 4. position
    const omega = G0 * Math.tan(f.phi) / f.v;
    f.chi = wrap(f.chi + omega * dt);
    if (f.hasRadial) {
      // ground velocity = air-relative velocity + horizontal air motion where the step starts
      f.x += (f.v * Math.sin(f.chi) + f.ux) * dt;
      f.y += (f.v * Math.cos(f.chi) + f.uy) * dt;
    } else {
      f.x += f.v * Math.sin(f.chi) * dt;
      f.y += f.v * Math.cos(f.chi) * dt;
    }
    // 5. turbulence: Gauss-Markov in distance flown
    const a = Math.exp(-f.v * dt / f.turbLen);
    f.u = a * f.u + f.turbSigma * Math.sqrt(1 - a * a) * f.rngTurb.normal();
    // 6.-8. air (thermal + path turbulence + frozen field), sink, energy
    f.u_field = fieldW(f.field, f.x, f.y);
    f.w_air = thermalW(f.thermal, f.x, f.y, (f.k + 1) * dt, f.windFrom) + f.u + f.u_field;
    f.w_s = sinkOf(gd, f.v, f.phi);
    const dek = (f.v * f.v - vOld * vOld) / (2 * G0);
    f.h += (f.w_air - f.w_s) * dt - dek;
    f.w_te = f.w_air - f.w_s;
    // 8b. horizontal flow: the air's velocity changing along the path by du changes the airspeed
    //     by dV = -e.du (turning in a uniform wind changes nothing); held, a zoom of V dV / g
    if (f.hasRadial) {
      const uv = thermalUV(f.thermal, f.x, f.y, f.windFrom);
      const dvG = -((uv[0] - f.ux) * Math.sin(f.chi) + (uv[1] - f.uy) * Math.cos(f.chi));
      f.ux = uv[0];
      f.uy = uv[1];
      const dzoom = f.v * dvG / G0;
      f.h += dzoom;
      f.w_gust = dzoom / dt;
    }
    // 9. what the pressure port sees (a TE probe sees the zoom as climb; gust_rejection removes it)
    f.s_in = f.w_te - (1 - v.te_compensation) * dek / dt;
    if (f.hasRadial) f.s_in += f.gustPass * f.w_gust;
    // 10. variometer
    const L = f.buf.length;
    f.buf[f.k % L] = f.s_in;
    const delayed = f.buf[(((f.k - f.nd) % L) + L) % L];
    if (f.k % f.mSamp === 0) {
      const z = f.rngNoise.normal();
      f.held = (1 + v.scale_error) * delayed + v.bias_ms + v.noise_sigma_ms * z;
    }
    f.y1 += (f.held - f.y1) * f.alpha1;
    if (f.hasNeedle) {
      const acc = f.wn * f.wn * (f.y1 - f.y2) - 2 * f.zeta * f.wn * f.y2dot;
      f.y2dot += acc * dt;
      f.y2 += f.y2dot * dt;
    } else {
      f.y2dot = 0;
      f.y2 = f.y1;
    }
    f.display = quantise(f, f.y2);

    f.k += 1;
    f.t = f.k * dt;
  }

  /**
   * Launch geometry of a sandbox round, from stream STREAM_START: a point
   * `offset` metres from the core on a random bearing, pointing back at the
   * core within +/-40 deg, wings level. Mirrored by sim.game_start in Python.
   */
  function gameStart(f, seed, offset, altitude) {
    const th = f.thermal;
    const r = makeRng(streamSeed(seed, STREAM_START));
    const bearing = r.uniform() * TWO_PI;
    const off = (r.uniform() - 0.5) * 80 * DEG;
    const x = th.centre_m[0] + Math.sin(bearing) * offset;
    const y = th.centre_m[1] + Math.cos(bearing) * offset;
    reset(f, x, y, bearing + Math.PI + off, 0, altitude, 0);
    return { x, y, chi: f.chi, phi: 0, h: altitude };
  }

  /* ---------------------------------------------------------- flight log */

  const LOG_FIELDS = ['t_s', 'x_m', 'y_m', 'h_m', 'bank_deg', 'heading_deg', 'tas_ms',
                      'w_air_ms', 'w_te_ms', 'vario_ms', 'roll_input'];

  /** One flight-log sample (rounded as stored). */
  function logRow(f, command) {
    return [
      +f.t.toFixed(4), +f.x.toFixed(3), +f.y.toFixed(3), +f.h.toFixed(3),
      +(f.phi / DEG).toFixed(3), +(f.chi / DEG).toFixed(3), +f.v.toFixed(3),
      +f.w_air.toFixed(4), +f.w_te.toFixed(4), +f.display.toFixed(4), command
    ];
  }

  /** The exported document, format thermalcore-flight-log v2. */
  function logDocument(o) {
    return {
      format: 'thermalcore-flight-log',
      version: 2,
      exported: o.exported,
      seed: o.flight.seed,
      dt: o.flight.dt,
      log_interval_s: o.logInterval,
      params: o.flight.params,
      round: o.round,
      // Exact replay: start state, then roll command c (-1/0/+1) from step k on,
      // p_cmd = c * roll_rate_max, for `steps` steps of dt (analysis/thermalcore/flightlog.py).
      start: o.start,
      start_offset_m: o.startOffset,
      steps: o.flight.k,
      roll_events: o.rollEvents.slice(),
      fields: LOG_FIELDS.slice(),
      samples: o.samples
    };
  }

  const TCPhysics = {
    G0, DEG, TWO_PI, STREAM_TURBULENCE, STREAM_VARIO_NOISE, STREAM_START, STREAM_FIELD, STREAM_SPEED,
    RADIAL_PEAK, streamSeed, makeRng, thermalW, thermalUV, thermalLobes, lobeState, windOf, makeField, fieldW, gameStart, LOG_FIELDS, logRow, logDocument, fitPolar, deriveGlider, speedOf, sinkOf,
    turnRate, turnRadius, varioSteps, createFlight, reset, step
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = TCPhysics;
  else root.TCPhysics = TCPhysics;
})(typeof globalThis !== 'undefined' ? globalThis : this);
