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

  const STREAM_TURBULENCE = 1;
  const STREAM_VARIO_NOISE = 2;
  const STREAM_START = 3;
  const STREAM_FIELD = 4;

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

  function thermalW(th, x, y) {
    const dx = x - th.centre_m[0];
    const dy = y - th.centre_m[1];
    const r2 = dx * dx + dy * dy;
    const core = th.core_strength_ms * Math.exp(-r2 / (2 * th.core_sigma_m * th.core_sigma_m));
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
      roll_rate_max: g.roll_rate_max_deg_s * DEG
    };
  }

  function speedOf(gd, phi) {
    return gd.mode === 'constant_cl' ? gd.v1 / Math.sqrt(Math.cos(phi)) : gd.v0;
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
      rngTurb: makeRng(streamSeed(seed, STREAM_TURBULENCE)),
      rngNoise: makeRng(streamSeed(seed, STREAM_VARIO_NOISE)),
      buf: new Float64Array(steps.nd + 1),
      // state
      x: 0, y: 0, chi: 0, phi: 0, v: 0, h: 0, u: 0, u_field: 0,
      w_air: 0, w_s: 0, w_te: 0, s_in: 0,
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
    f.v = speedOf(f.gd, f.phi);
    f.u = f.turbSigma * f.rngTurb.normal();
    f.u_field = fieldW(f.field, f.x, f.y);
    f.w_air = thermalW(f.thermal, f.x, f.y) + f.u + f.u_field;
    f.w_s = sinkOf(f.gd, f.v, f.phi);
    f.w_te = f.w_air - f.w_s;
    f.s_in = f.w_te;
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
    // 2. speed law
    const vOld = f.v;
    f.v = speedOf(gd, f.phi);
    // 3. heading, 4. position
    const omega = G0 * Math.tan(f.phi) / f.v;
    f.chi = wrap(f.chi + omega * dt);
    f.x += f.v * Math.sin(f.chi) * dt;
    f.y += f.v * Math.cos(f.chi) * dt;
    // 5. turbulence: Gauss-Markov in distance flown
    const a = Math.exp(-f.v * dt / f.turbLen);
    f.u = a * f.u + f.turbSigma * Math.sqrt(1 - a * a) * f.rngTurb.normal();
    // 6.-8. air (thermal + path turbulence + frozen field), sink, energy
    f.u_field = fieldW(f.field, f.x, f.y);
    f.w_air = thermalW(f.thermal, f.x, f.y) + f.u + f.u_field;
    f.w_s = sinkOf(gd, f.v, f.phi);
    const dek = (f.v * f.v - vOld * vOld) / (2 * G0);
    f.h += (f.w_air - f.w_s) * dt - dek;
    f.w_te = f.w_air - f.w_s;
    // 9. what the pressure port sees
    f.s_in = f.w_te - (1 - v.te_compensation) * dek / dt;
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
    G0, DEG, TWO_PI, STREAM_TURBULENCE, STREAM_VARIO_NOISE, STREAM_START, STREAM_FIELD,
    streamSeed, makeRng, thermalW, makeField, fieldW, gameStart, LOG_FIELDS, logRow, logDocument, fitPolar, deriveGlider, speedOf, sinkOf,
    turnRate, turnRadius, varioSteps, createFlight, reset, step
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = TCPhysics;
  else root.TCPhysics = TCPhysics;
})(typeof globalThis !== 'undefined' ? globalThis : this);
