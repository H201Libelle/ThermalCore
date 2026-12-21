/* ThermalCore shared catalogue: instruments, techniques, thermals and the scenario
 * builders used by both pages (explorer.html and cockpit.html), so that the two
 * fly the same set-ups. Depends on params.js and physics.js. */
(function (root) {
  'use strict';

  const PARAMS = root.TCParams;
  const PHYS = root.TCPhysics;
  const TWO_PI = 2 * Math.PI;
  const clone = (o) => JSON.parse(JSON.stringify(o));

  const baseV = (id) => clone(PARAMS.vario[id]);
  const cheapBaro = { dead_time_s: 0.05, sample_rate_hz: 10, noise_sigma_ms: 3.5, tau_s: 0, quantization_ms: 0, needle: null };
  const VARIOS = [
    // pure delay set to physical values (2026-12-19): pneumatic ~0.01 s (pressure wave through the lines),
    // electronic <= 0.1 s; the spec presets keep their original dead times for the golden fixtures
    { id: 'pneumatic', label: 'Neumático de capacidad, con aguja', make: () => Object.assign(baseV('classic_needle'), { dead_time_s: 0.01 }) },
    { id: 'electronic_fast', label: 'Electrónico, filtro rápido (τ 0.5 s)', make: () => Object.assign(baseV('fast_digital'), { dead_time_s: 0.1 }) },
    { id: 'electronic_raw', label: 'Electrónico barato, sin filtrar', make: () => Object.assign(baseV('ideal'), cheapBaro) },
    { id: 'electronic_filtered', label: 'Electrónico barato, filtrado (τ 1 s)', make: () => Object.assign(baseV('ideal'), cheapBaro, { tau_s: 1.0 }) },
    // same phase lag at the 17 s turn as tau 1 s: 2 atan(w tau2) = atan(w tau), tau2 = 0.484 s
    { id: 'electronic_2pole', label: 'Electrónico barato, filtro de 2 polos (equivale a τ 1 s)', make: () => Object.assign(baseV('ideal'), cheapBaro, { needle: { natural_freq_hz: 0.3288, damping: 1.0 } }) },
    { id: 'inertial', label: 'Híbrido inercial (baro + IMU)', make: () => Object.assign(baseV('ideal'), { dead_time_s: 0.1, sample_rate_hz: 20, noise_sigma_ms: 0.1, tau_s: 0.2, gust_rejection: 0.8 }) },
    { id: 'slow', label: 'Lento (τ 3 s, 10 Hz)', make: () => Object.assign(baseV('slow_tau3_td1'), { dead_time_s: 0.1 }) },
    { id: 'no_te', label: 'Sin compensación TE (τ 1 s)', make: () => baseV('uncompensated_tau1') },
    { id: 'ideal', label: 'Ideal (sin retardo ni ruido)', make: () => baseV('ideal') }
  ];
  // Real instruments: spec/params/vario/<id>.json (values, sources and what is assumed); es = short summary for the page
  const REAL = [
    ['winter_5stvm5', 'Winter 5 StVM 5 (aleta, τ 3.0 s)', 'Publicado: constante de tiempo 3.0 s, ±5 m/s. Supuesto: respuesta de 1.er orden, sin retardo puro; rozamiento e histéresis no modelados.'],
    ['winter_5stvm5_static', 'Winter 5 StVM 5 sin compensar (toma estática)', 'El mismo instrumento conectado a la estática, sin sonda TE: lee dh/dt, así que cada cambio de velocidad aparece como ascendencia o descendencia («stick thermals»).'],
    ['winter_5stvm5_s', 'Winter 5 StVM 5 «S» (aleta, τ 1.8 s)', 'Publicado: constante de tiempo 1.8 s, depósito de 0.9 l. Supuesto: respuesta de 1.er orden, sin retardo puro.'],
    ['ilec_sb8_1s', 'ILEC SB-8 / SC-7, filtro «1 s»', 'Publicado: sensor de flujo térmico (5 ms) y filtro activo de 2.º orden muy amortiguado, 90 % en 2 s y 100 % en 2.5 s. Ajustado aquí a ζ 0.7 y 0.21 Hz.'],
    ['ilec_sb8_3s', 'ILEC SB-8 / SC-7, filtro «3 s»', 'Publicado: filtro activo de 1.er orden, 90 % en unos 7 s (τ = 3.0 s), «casi igual que un vario de aleta».'],
    ['ilec_sn10_filtered', 'ILEC SN10, «Filtered» (1 s)', 'Publicado: respuesta nominal de 1 s con DSP; es el ajuste recomendado. Supuesto: 1.er orden, 0.1 s de retardo, 20 Hz y ruido de 0.05 m/s por muestra.'],
    ['ilec_sn10_extra_slow', 'ILEC SN10, «Extra Slow» (3 s)', 'Publicado: respuesta nominal de 3 s, para aire turbulento o mala compensación TE. Supuesto: como el «Filtered».'],
    ['cambridge_302', 'Cambridge 302 (2.3 s al 67 %)', 'Publicado: tiempo al 67 % ajustable, 2.3 s recomendado (τ = 2.07 s si es de 1.er orden). Supuesto: 1.er orden, retardo, muestreo y ruido.'],
    ['borgelt_b800', 'Borgelt B800 (unos 2 s)', 'Publicado: constante de tiempo básica de «unos 2 segundos», TE por sonda. Supuesto: 1.er orden, retardo, muestreo y ruido.'],
    ['lxnav_s8x', 'LXNAV S8x / S10x (filtro 2 s)', 'Publicado: muestreo a 100 Hz, filtro de aguja de 0.1 a 5 s, 2.0 s por defecto. Supuesto: 1.er orden, 0.05 s de retardo, ruido.'],
    ['xcvario', 'XCVario (amortiguación 3 s)', 'Publicado: «Vario Damping» de 3 s por defecto, con filtro de Kalman. Supuesto: 1.er orden de 3 s, que puede exagerar el retardo.'],
    ['larus', 'LARUS (GNSS + IMU, Kalman)', 'Publicado: fusión GNSS + IMU «sin retardo», TE con velocidad GNSS y viento promediado, ráfagas cortas «en gran parte filtradas», precisión de unos 2.5 cm/s. Supuesto: rechazo de ráfagas 0.8.']
  ].filter(([id]) => PARAMS.vario[id]);
  for (const [id, label, es] of REAL) VARIOS.push({ id, label, es, real: true, make: () => baseV(id) });
  const TECHS = [
    { id: 'reichmann_default', label: 'Reichmann' },
    { id: 'reichmann_asymmetric', label: 'Reichmann asimétrico (abro poco, cierro mucho)' },
    { id: 'level_surge', label: 'Cerrar en la subida fuerte (nivel)' },
    { id: 'combined', label: 'Combinada: Reichmann + cerrar en la fuerte' },
    { id: 'tighten_stay', label: 'Reichmann + cierre único para quedarse' },
    { id: 'switch_tight', label: 'Conmutación (térmica estrecha): Reichmann, luego cerrar fuerte por memoria' }
  ];
  const THERMALS = [
    { id: 'mvp_gauss_ring', label: 'Ancha (núcleo 3 m/s, σ 100 m)' },
    { id: 'narrow_strong', label: 'Estrecha (núcleo 4.5 m/s, σ 60 m)' },
    { id: 'very_narrow', label: 'Muy estrecha (núcleo 6.5 m/s, σ 45 m)' }
  ];
  const TURBS = [
    { id: 'none', label: 'Ninguna' },
    { id: 'calm', label: 'Débil' },
    { id: 'moderate', label: 'Moderada' },
    { id: 'rough', label: 'Fuerte' },
    { id: 'frozen_light', label: 'Estructura fija, suave' },
    { id: 'frozen_strong', label: 'Estructura fija, fuerte' }
  ].filter((t) => PARAMS.turbulence[t.id]);


  /** Thermal as set: preset + radial flow + shape (amorphous / evolving, model.md 3.2) + wind. */
  function thermalFor(s) {
    const th = Object.assign(clone(PARAMS.thermal[s.thermal]), { radial_flow_ms: s.radial || 0 });
    if (s.shape !== 'round') {
      th.shape = { lobes: 4, seed: s.shapeSeed };
      if (s.shape === 'evolving') Object.assign(th.shape, { evolve_period_s: 240, evolve_wander: 0.3, evolve_strength: 0.3 });
    }
    if (s.wind > 0) th.wind = { speed_ms: s.wind, from_deg: 0, drift_fraction: s.drift };
    return th;
  }
  const isRealistic = (s) => s.shape !== 'round' || s.wind > 0;

  /** Glider as flown: speed law (constant CL, constant airspeed or the dynamic law) and speed-hold error (+-band = 2 sigma). */
  function gliderFor(s) {
    const g = Object.assign(clone(PARAMS.glider.ls1f_360kg), { speed_error_sigma_kmh: (s.svBand || 0) / 2, speed_error_tau_s: 3 });
    if (s.speedLaw === 'v') {
      const gd = PHYS.deriveGlider(g);
      Object.assign(g, { speed_mode: 'constant_v', airspeed_kmh: gd.v1 / Math.sqrt(Math.cos(s.bank * Math.PI / 180)) * 3.6 });
    } else if (s.speedLaw === 'dyn') {
      // model.md 4.2: steady state v_ref + kappa (V1 sqrt(n) - v_ref), v_ref at the nominal bank; response time T_r
      Object.assign(g, { speed_coupling: s.kappa, speed_response_tau_s: s.tResp, speed_ref_bank_deg: s.bank });
    }
    return g;
  }

  /** Straight-in entry (sim.centring_run entry), or null when the run starts circling. */
  const entryFor = (s) => (s.start === 'circling' ? null
    : { miss_m: s.miss, lead_m: s.lead, threshold_ms: s.threshold, direction: s.start });

  /** Pilot parameters as flown at the scenario's nominal bank. */
  function pilotFor(pilot, s) {
    const p = clone(pilot);
    p.bank_nominal_deg = s.bank;
    if (p.tighten) p.tighten.bank_deg = Math.max(p.tighten.bank_deg, s.bank);
    if (p.switch) p.bank_max_deg = Math.max(p.bank_max_deg, p.switch.tight_bank_deg);
    return p;
  }

  /** Best circle of radius R (analytic.best_circle): mean lift and centre offset. */
  function bestCircle(th, R, t, windFrom) {
    const mean = (x, y, n = 72) => {
      let sum = 0;
      for (let k = 0; k < n; k++) { const a = TWO_PI * k / n; sum += PHYS.thermalW(th, x + R * Math.sin(a), y + R * Math.cos(a), t, windFrom); }
      return sum / n;
    };
    const x0 = th.centre_m[0], y0 = th.centre_m[1], s0 = th.core_sigma_m;
    let best = [-Infinity, 0, 0];
    for (let i = -12; i <= 12; i++) for (let j = -12; j <= 12; j++) {
      const w = mean(x0 + i * s0 / 8, y0 + j * s0 / 8, 36);
      if (w > best[0]) best = [w, i * s0 / 8, j * s0 / 8];
    }
    let [w, bx, by] = [mean(x0 + best[1], y0 + best[2]), best[1], best[2]];
    for (let step = s0 / 8; step > 0.5; ) {
      let moved = false;
      for (const [dx, dy] of [[step, 0], [-step, 0], [0, step], [0, -step]]) {
        const c = mean(x0 + bx + dx, y0 + by + dy);
        if (c > w) { w = c; bx += dx; by += dy; moved = true; break; }
      }
      if (!moved) step /= 2;
    }
    return { w, x: bx, y: by };
  }

  root.TCCatalog = { VARIOS, TECHS, THERMALS, TURBS, thermalFor, isRealistic, gliderFor, entryFor, pilotFor, bestCircle };
})(typeof globalThis !== 'undefined' ? globalThis : this);
