/* ThermalCore explorer: compare variometers and centring techniques by simulation.
 * Physics: src/physics.js; pilots, metrics and theory: src/pilots.js (both verified
 * against the Python reference). This file is only the page: inputs, runs, charts. */
{
  'use strict';

  const PARAMS = window.TCParams;
  const PIL = window.TCPilots;
  const DEG = Math.PI / 180;
  const TWO_PI = 2 * Math.PI;
  const COLORS = ['var(--s1)', 'var(--s2)', 'var(--s3)'];
  const NAMES = ['A', 'B', 'C'];
  const clone = (o) => JSON.parse(JSON.stringify(o));
  const $ = (id) => document.getElementById(id);

  /* ------------------------------------------------------------ presets */

  const CAT = window.TCCatalog;
  const { VARIOS, TECHS, THERMALS, TURBS } = CAT;

  // vario fields: [key, label, scale (shown = stored * scale), step, min, max] (min/max as shown)
  const VFIELDS = [
    ['dead_time_s', 'Retardo puro T_d (s; real 0–0.1)', 1, 0.01, 0, 5, 'Retardo'],
    ['tau_s', 'Lag τ (s)', 1, 0.1, 0, 10],
    ['noise_sigma_ms', 'Ruido por muestra (m/s)', 1, 0.05, 0, 20, 'Precisión'],
    ['sample_rate_hz', 'Muestreo (Hz)', 1, 1, 1, 60],
    ['quantization_ms', 'Resolución (m/s)', 1, 0.05, 0, 2],
    ['bias_ms', 'Sesgo (m/s)', 1, 0.1, -5, 5, 'Exactitud'],
    ['scale_error', 'Error de escala (%)', 100, 1, -90, 200],
    ['te_compensation', 'Compensación TE (0 a 1)', 1, 0.05, 0, 1.5],
    ['gust_rejection', 'Rechazo de ráfagas (0 a 1)', 1, 0.1, 0, 1]
  ];
  const K_DEG = 1 / DEG; // rad -> deg for gains
  const PFIELDS = {
    gain_rad_per_ms2: ['k Reichmann (° por m/s²)', K_DEG, 0.5],
    gain_open_rad_per_ms2: ['k al abrir (° por m/s²)', K_DEG, 0.5],
    gain_close_rad_per_ms2: ['k al cerrar (° por m/s²)', K_DEG, 0.5],
    level_gain_rad_per_ms: ['k nivel (° por m/s)', K_DEG, 0.5],
    level_wait_s: ['Espera en el nivel (s)', 1, 0.5],
    reaction_delay_s: ['Tiempo de reacción (s)', 1, 0.05],
    feel_gain_rad_per_ms2: ['k asiento (° por m/s²)', K_DEG, 0.5],
    feel_threshold_ms2: ['Umbral de percepción (m/s²)', 1, 0.05]
  };
  const FEEL = PARAMS.pilot.reichmann_feel;
  const hasFeel = (c) => (c.pilot.feel_gain_rad_per_ms2 || 0) > 0;
  /** The config whose pilot flies config c (A's when the same pilot is used for all). */
  const pc = (c) => (state.samePilot ? state.configs[0] : c);
  const configLabel = (c) => {
    const p = pc(c);
    return `${VARIOS.find((v) => v.id === c.varioId).label}${c.modified ? ' (modificado)' : ''} · ${TECHS.find((t) => t.id === p.techId).label}${hasFeel(p) ? ' + asiento' : ''}`;
  };
  const TFIELDS = [['threshold_ms', 'Umbral sobre la media (m/s)', 1, 0.1], ['bank_deg', 'Alabeo al cerrar (°)', 1, 1]];
  // switch technique: [key, label, step, min, max]
  const SWFIELDS = [
    ['after_turns', 'Vueltas de Reichmann antes de cambiar', 0.5, 0.5, 10],
    ['tight_bank_deg', 'Alabeo al cerrar (°)', 1, 40, 70],
    ['tight_speed_kmh', 'Velocidad extra al cerrar (km/h)', 1, 0, 30],
    ['anticipation_s', 'Anticipación (s)', 0.1, 0, 5],
    ['probe_bank_deg', 'Alabeo de sondeo (°)', 1, 25, 50],
    ['probe_turns', 'Vueltas de sondeo', 0.5, 0.5, 5],
    ['level_threshold_ms', 'Subida franca: umbral sobre la media (m/s)', 0.1, 0, 5]
  ];
  const SW_TRIGGERS = [{ id: 'memory', label: 'Por memoria del rumbo (anticipando)' }, { id: 'level', label: 'Al notar la subida franca (reactivo)' }];
  const SW_SOURCES = [{ id: 'vario', label: 'Variómetro' }, { id: 'seat', label: 'Asiento (sin instrumento)' }];
  const PHASE_ES = ['Reichmann', 'sondeo', 'cerrado'];
  const pilotKeys = (tech) => ({
    reichmann_default: ['gain_rad_per_ms2', 'reaction_delay_s'],
    reichmann_asymmetric: ['gain_open_rad_per_ms2', 'gain_close_rad_per_ms2', 'reaction_delay_s'],
    level_surge: ['level_gain_rad_per_ms', 'level_wait_s', 'reaction_delay_s'],
    combined: ['gain_rad_per_ms2', 'level_gain_rad_per_ms', 'level_wait_s', 'reaction_delay_s'],
    tighten_stay: ['gain_rad_per_ms2', 'reaction_delay_s'],
    switch_tight: ['gain_rad_per_ms2', 'reaction_delay_s']
  }[tech]);

  /* -------------------------------------------------------------- state */

  const makeConfig = (varioId, techId) => ({
    on: true,
    varioId, vario: VARIOS.find((v) => v.id === varioId).make(),
    techId, pilot: clone(PARAMS.pilot[techId])
  });
  const defaults = () => ({
    thermal: 'mvp_gauss_ring', turbulence: 'none', bank: 45, d0: 60, duration: 180, seeds: 12, radial: 0, speedLaw: 'dyn', kappa: 0.5, tResp: 3, svBand: 5,
    shape: 'round', shapeSeed: 1, wind: 0, drift: 0.5, windDir: 'head',
    start: 'away', miss: 50, threshold: 1.0, lead: 300,
    samePilot: true,
    configs: [makeConfig('ilec_sn10_filtered', 'reichmann_default'), makeConfig('lxnav_s8x', 'reichmann_default'), makeConfig('winter_5stvm5', 'reichmann_default')]
  });
  let state;

  /* ------------------------------------------------------------ controls */

  const opt = (list, sel) => list.map((o) => `<option value="${o.id}"${o.id === sel ? ' selected' : ''}>${o.label}</option>`).join('');
  const optVario = (sel) => `<optgroup label="Instrumentos reales (datos publicados)">${opt(VARIOS.filter((v) => v.real), sel)}</optgroup>` +
    `<optgroup label="Arquetipos ilustrativos">${opt(VARIOS.filter((v) => !v.real), sel)}</optgroup>`;
  const esc = (t) => String(t).replace(/[&<>"]/g, (ch) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[ch]));
  function sourceNote(c) {
    const v = VARIOS.find((x) => x.id === c.varioId);
    if (!v.real) return '';
    const src = (PARAMS.vario[v.id].sources || []).map((s, k) => `<a href="${esc(s.url)}" target="_blank" rel="noopener">fuente${k ? ' ' + (k + 1) : ''}</a>`).join(' · ');
    return `<p class="note full src">${v.es}${c.modified ? ' <b>Modificado a mano.</b>' : ''} ${src}</p>`;
  }
  const num = (id, value, step) => `<input id="${id}" type="number" step="${step}" value="${+value.toFixed(2)}" />`;

  function renderScenario() {
    $('g-thermal').innerHTML = opt(THERMALS, state.thermal);
    $('g-turb').innerHTML = opt(TURBS, state.turbulence);
    $('g-bank').value = state.bank;
    $('g-d0').value = state.d0;
    $('g-dur').value = state.duration;
    $('g-seeds').value = state.seeds;
    $('g-radial').value = state.radial;
    $('g-shape').value = state.shape;
    $('g-shapeseed').value = state.shapeSeed;
    $('g-shapeseed').disabled = state.shape === 'round';
    $('g-wind').value = state.wind;
    $('g-drift').value = state.drift;
    $('g-winddir').value = state.windDir;
    $('g-drift').disabled = $('g-winddir').disabled = !state.wind;
    $('g-speed').value = state.speedLaw;
    $('g-kappa').value = state.kappa;
    $('g-tresp').value = state.tResp;
    $('g-kappa').disabled = $('g-tresp').disabled = state.speedLaw !== 'dyn';
    $('g-svband').value = String(state.svBand);
    $('g-same').checked = !!state.samePilot;
    $('g-start').value = state.start;
    $('g-miss').value = state.miss;
    $('g-thr').value = state.threshold;
    $('g-lead').value = state.lead;
    const entry = state.start !== 'circling';
    document.querySelectorAll('[data-mode]').forEach((el) => { el.hidden = (el.dataset.mode === 'entry') !== entry; });
  }
  const entryOpts = () => CAT.entryFor(state);

  function renderCards() {
    $('cards').innerHTML = state.configs.map((c, i) => {
      const v = c.vario;
      const vf2 = VFIELDS.map(([k, lab, sc, st, , , sec]) => (sec ? `<p class="sec">${sec}</p>` : '') + `<label>${lab}${num(`v${i}-${k}`, (v[k] ?? 0) * sc, st)}</label>`);
      const needle = `<label class="full check"><input type="checkbox" id="v${i}-needle"${v.needle ? ' checked' : ''} /> 2.º orden (aguja o filtro de 2 polos)</label>` +
        (v.needle ? `<label>Frecuencia natural (Hz)${num(`v${i}-nf`, v.needle.natural_freq_hz, 0.05)}</label><label>Amortiguamiento ζ${num(`v${i}-nz`, v.needle.damping, 0.05)}</label>` : '');
      const pf = pilotKeys(c.techId).map((k) => {
        const [lab, sc, st] = PFIELDS[k];
        return `<label>${lab}${num(`p${i}-${k}`, (c.pilot[k] ?? c.pilot.gain_rad_per_ms2) * sc, st)}</label>`;
      }).join('');
      const feel = `<label class="full check"><input type="checkbox" id="f${i}-on"${hasFeel(c) ? ' checked' : ''} /> Usa también la sensación en el asiento</label>` +
        (hasFeel(c) ? ['feel_gain_rad_per_ms2', 'feel_threshold_ms2'].map((k) => {
          const [lab, sc, st] = PFIELDS[k];
          return `<label>${lab}${num(`p${i}-${k}`, (c.pilot[k] ?? 0) * sc, st)}</label>`;
        }).join('') : '');
      const tf = c.pilot.tighten ? TFIELDS.map(([k, lab, sc, st]) => `<label>${lab}${num(`t${i}-${k}`, c.pilot.tighten[k] * sc, st)}</label>`).join('') : '';
      const sw = c.pilot.switch;
      const swf = sw ? `<label class="full">Cuándo cierra<select id="s${i}-trigger">${opt(SW_TRIGGERS, sw.trigger || 'memory')}</select></label>` +
        `<label class="full">Dónde localiza el pico<select id="s${i}-source"${(sw.trigger || 'memory') === 'level' ? ' disabled' : ''}>${opt(SW_SOURCES, sw.source || 'vario')}</select></label>` +
        SWFIELDS.filter(([k]) => k !== 'level_threshold_ms' || sw.trigger === 'level')
          .map(([k, lab, st]) => `<label>${lab}${num(`s${i}-${k}`, sw[k] ?? 0, st)}</label>`).join('') : '';
      return `<fieldset class="card${c.on ? '' : ' off'}" data-i="${i}">
        <legend><span class="sw" style="background:${COLORS[i]}"></span>Configuración ${NAMES[i]}
          <label class="on"><input type="checkbox" id="on${i}"${c.on ? ' checked' : ''} /> activa</label></legend>
        <div class="body"><div class="grid">
          <label class="full">Variómetro<select id="vsel${i}">${optVario(c.varioId)}</select></label>${sourceNote(c)}
          ${vf2.slice(0, 2).join('')}${needle}${vf2.slice(2).join('')}
          <p class="sec">Piloto</p>${i > 0 && state.samePilot
            ? `<p class="note full">El mismo que en A: ${TECHS.find((t) => t.id === state.configs[0].techId).label}${hasFeel(state.configs[0]) ? ' + asiento' : ''}.</p>`
            : `<label class="full">Técnica de centrado<select id="tsel${i}">${opt(TECHS, c.techId)}</select></label>${pf}${tf}${swf}${feel}`}
        </div></div></fieldset>`;
    }).join('');
  }

  /** Apply one edited field to the state (untouched fields keep their exact preset values). */
  function applyField(el) {
    const id = el.id;
    let m;
    if (id === 'g-thermal') state.thermal = el.value;
    else if (id === 'g-turb') state.turbulence = el.value;
    else if (id === 'g-bank') state.bank = clampNum(el.value, 30, 55, 45);
    else if (id === 'g-d0') state.d0 = clampNum(el.value, 5, 200, 60);
    else if (id === 'g-dur') state.duration = clampNum(el.value, 20, 400, 120);
    else if (id === 'g-seeds') state.seeds = Math.round(clampNum(el.value, 1, 48, 12));
    else if ((m = id.match(/^on(\d)$/))) state.configs[+m[1]].on = el.checked;
    else if (id === 'g-radial') state.radial = clampNum(el.value, -2, 2, 0);
    else if (id === 'g-shape') { state.shape = el.value; renderScenario(); }
    else if (id === 'g-shapeseed') state.shapeSeed = Math.round(clampNum(el.value, 1, 6, 1));
    else if (id === 'g-wind') { state.wind = clampNum(el.value, 0, 15, 0); renderScenario(); }
    else if (id === 'g-drift') state.drift = clampNum(el.value, 0, 1, 0.5);
    else if (id === 'g-winddir') state.windDir = el.value;
    else if (id === 'g-speed') { state.speedLaw = el.value; renderScenario(); }
    else if (id === 'g-kappa') state.kappa = clampNum(el.value, 0, 1.5, 0.5);
    else if (id === 'g-tresp') state.tResp = clampNum(el.value, 0, 20, 3);
    else if (id === 'g-svband') state.svBand = clampNum(el.value, 0, 20, 5);
    else if (id === 'g-same') state.samePilot = el.checked;
    else if (id === 'g-start') state.start = el.value;
    else if (id === 'g-miss') state.miss = clampNum(el.value, 0, 250, 50);
    else if (id === 'g-thr') state.threshold = clampNum(el.value, 0, 5, 1);
    else if (id === 'g-lead') state.lead = clampNum(el.value, 50, 1000, 300);
    if ((m = id.match(/^v(\d)-/))) state.configs[+m[1]].modified = true;
    if ((m = id.match(/^v(\d)-needle$/))) state.configs[+m[1]].vario.needle = el.checked ? { natural_freq_hz: 1.0, damping: 0.7 } : null;
    else if ((m = id.match(/^v(\d)-nf$/))) state.configs[+m[1]].vario.needle.natural_freq_hz = clampNum(el.value, 0.02, 10, 1);
    else if ((m = id.match(/^v(\d)-nz$/))) state.configs[+m[1]].vario.needle.damping = clampNum(el.value, 0.1, 3, 0.7);
    else if ((m = id.match(/^f(\d)-on$/))) {
      const pl = state.configs[+m[1]].pilot;
      for (const k of ['feel_gain_rad_per_ms2', 'feel_tau_s', 'feel_threshold_ms2']) {
        if (el.checked) pl[k] = FEEL[k];
        else delete pl[k];
      }
    } else if ((m = id.match(/^v(\d)-(\w+)$/))) {
      const f = VFIELDS.find((x) => x[0] === m[2]);
      state.configs[+m[1]].vario[m[2]] = clampNum(el.value, f[4], f[5], f[4]) / f[2];
    } else if ((m = id.match(/^p(\d)-(\w+)$/))) {
      state.configs[+m[1]].pilot[m[2]] = clampNum(el.value, 0, 1e3, 0) / PFIELDS[m[2]][1];
    } else if ((m = id.match(/^t(\d)-(\w+)$/))) {
      const f = TFIELDS.find((x) => x[0] === m[2]);
      state.configs[+m[1]].pilot.tighten[m[2]] = clampNum(el.value, -10, 89, 0) / f[2];
    } else if ((m = id.match(/^s(\d)-(trigger|source)$/))) {
      const sw = state.configs[+m[1]].pilot.switch;
      sw[m[2]] = el.value;
      if (m[2] === 'trigger' && el.value === 'level') sw.source = 'vario';   // the level trigger reads the vario
      if (m[2] === 'trigger' && el.value === 'level' && sw.level_threshold_ms === undefined) sw.level_threshold_ms = 0.8;
      renderCards();
    } else if ((m = id.match(/^s(\d)-(\w+)$/))) {
      const f = SWFIELDS.find((x) => x[0] === m[2]);
      state.configs[+m[1]].pilot.switch[m[2]] = clampNum(el.value, f[3], f[4], f[3]);
    }
  }

  function clampNum(s, lo, hi, dflt) {
    const x = parseFloat(s);
    return Number.isFinite(x) ? Math.min(hi, Math.max(lo, x)) : dflt;
  }

  /* -------------------------------------------------------------- runs */

  const pilotFor = (c) => CAT.pilotFor(pc(c).pilot, state);

  function quantiles(cols, q) {
    return cols.map((col) => {
      const s = col.filter(Number.isFinite).sort((a, b) => a - b);
      if (!s.length) return NaN;
      const x = (s.length - 1) * q, lo = Math.floor(x), hi = Math.ceil(x);
      return s[lo] + (s[hi] - s[lo]) * (x - lo);
    });
  }
  const median = (a) => quantiles([a], 0.5)[0];

  const thermalNow = () => CAT.thermalFor(state);
  const isRealistic = () => CAT.isRealistic(state);
  const bestCircle = CAT.bestCircle;
  const gliderNow = () => CAT.gliderFor(state);

  /** Energy height above the start (m): h + V^2/2g - (h0 + V0^2/2g). */
  function energyHeight(r) {
    const g2 = 2 * window.TCPhysics.G0;
    const e0 = r.h[0] + r.v[0] * r.v[0] / g2;
    return r.h.map((h, k) => h + r.v[k] * r.v[k] / g2 - e0);
  }

  /** Turn-averaged circle centre (trailing mean over one turn; partial mean during the first turn). */
  function smoothCentre(cx, cy, n) {
    const ox = [], oy = [];
    let sx = 0, sy = 0, c = 0;
    for (let k = 0; k < cx.length; k++) {
      if (Number.isFinite(cx[k])) { sx += cx[k]; sy += cy[k]; c++; }
      if (k >= n && Number.isFinite(cx[k - n])) { sx -= cx[k - n]; sy -= cy[k - n]; c--; }
      ox.push(c ? sx / c : NaN); oy.push(c ? sy / c : NaN);   // NaN while flying straight (no circle yet)
    }
    return { x: ox, y: oy };
  }

  function runAll() {
    const out = [];
    const env = { thermal: thermalNow(), glider: gliderNow(), turbulence: PARAMS.turbulence[state.turbulence] };
    const opts = { dt: 1 / 60, duration: state.duration, d0: state.d0, recordDt: 0.5, entry: entryOpts(),
      windRelative: state.wind > 0 ? state.windDir : null };
    state.configs.forEach((c, i) => {
      if (!c.on) return;
      const params = Object.assign({}, env, { vario: c.vario });
      const pilot = pilotFor(c);
      const runs = [], sums = [];
      for (let s = 1; s <= state.seeds; s++) {
        const r = PIL.centringRun(params, pilot, s, opts);
        runs.push(r);
        sums.push(PIL.summarise(r));
      }
      const n = runs[0].t.length;
      // energy height h + V^2/2g above the start: fair when techniques end at different airspeeds
      const he = runs.map(energyHeight);
      const hc = [], dc = [];
      for (let k = 0; k < n; k++) {
        hc.push(he.map((e) => e[k]));
        dc.push(sums.map((s) => s.dbar[k]));
      }
      out.push({
        i, name: NAMES[i], color: COLORS[i], c,
        t: runs[0].t,
        hMed: quantiles(hc, 0.5), hQ1: quantiles(hc, 0.25), hQ3: quantiles(hc, 0.75),
        dMed: quantiles(dc, 0.5),
        anim: (() => {
          const a = PIL.centringRun(params, pilot, 1, Object.assign({}, opts, { recordDt: 0.1 }));
          const c = smoothCentre(a.cx, a.cy, Math.max(1, Math.round(a.turnPeriod / a.dtRecord)));
          return { t: a.t, x: a.x, y: a.y, h: energyHeight(a), cx: c.x, cy: c.y, phase: a.phase, sw: !!pilot.switch, phi: a.phi,
            nTurn: Math.round(a.turnPeriod / a.dtRecord), dt: a.dtRecord, windFrom: a.windFrom };
        })(),
        wCentred: runs[0].wCentred,
        gain: median(he.map((e) => e[e.length - 1])),
        rollins: median(runs.map((r) => r.nRollins)),
        tTight: median(runs.map((r) => r.tTight)),
        ratio: median(sums.map((s) => s.climbRatio)),
        tTarget: median(sums.map((s) => s.tTarget)),
        tTargetN: sums.filter((s) => Number.isFinite(s.tTarget)).length,
        tEntry: median(runs.map((r) => r.tEntry)),
        tEntryN: runs.filter((r) => Number.isFinite(r.tEntry)).length,
        dTail: median(sums.map((s) => s.dTail)),
        sigmaSim: median(sums.map((s) => s.decayRate)),
        theory: (() => {
          // first-harmonic theory assumes a round, still thermal: not shown for amorphous or wind-swept ones
          const pr = PIL.predict(params, pilot, opts);
          return isRealistic() ? Object.assign(pr, { sigma: NaN, dpsiDeg: NaN, ratioTheory: NaN }) : pr;
        })()
      });
    });
    if (out.length && isRealistic()) {
      // reference: best circle for the whole run (evolving: the best circle at each moment, an oracle that never lags)
      const th = env.thermal, R = out[0].theory.R, wf = out[0].anim.windFrom;
      const times = state.shape === 'evolving' ? Array.from({ length: Math.floor(state.duration / 20) + 1 }, (_, k) => 20 * k) : [0];
      const wb = times.reduce((s, t) => s + bestCircle(th, R, t, wf).w, 0) / times.length;
      const sink = out[0].theory.wCentred - window.TCPhysics.thermalW(th, th.centre_m[0] + R, th.centre_m[1]);
      out.forEach((r) => { r.refClimb = wb + sink; });
    }
    return out;
  }

  /* ------------------------------------------------------------- charts */

  const SVGNS = 'http://www.w3.org/2000/svg';
  const fmt = (x, d = 0) => (Number.isFinite(x) ? x.toFixed(d) : '—');

  function niceTicks(lo, hi, n = 5) {
    const span = hi - lo || 1;
    const step0 = span / n, mag = 10 ** Math.floor(Math.log10(step0));
    const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => span / s <= n) || mag * 10;
    const out = [];
    for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(10));
    return out;
  }

  function path(xs, ys, X, Y) {
    let d = '', pen = false;
    for (let k = 0; k < xs.length; k++) {
      if (!Number.isFinite(ys[k])) { pen = false; continue; }
      d += `${pen ? 'L' : 'M'}${X(xs[k]).toFixed(1)},${Y(ys[k]).toFixed(1)}`;
      pen = true;
    }
    return d;
  }

  function band(xs, lo, hi, X, Y) {
    const ok = xs.map((_, k) => Number.isFinite(lo[k]) && Number.isFinite(hi[k]));
    let top = '', bot = '';
    xs.forEach((x, k) => { if (ok[k]) top += `${top ? 'L' : 'M'}${X(x).toFixed(1)},${Y(hi[k]).toFixed(1)}`; });
    for (let k = xs.length - 1; k >= 0; k--) if (ok[k]) bot += `L${X(xs[k]).toFixed(1)},${Y(lo[k]).toFixed(1)}`;
    return top ? top + bot + 'Z' : '';
  }

  /** Line chart with optional IQR bands, a dashed reference, direct end labels and a hover crosshair. */
  function lineChart(svg, spec) {
    const W = svg.clientWidth || 600, H = svg.clientHeight || 300;
    const m = { l: 52, r: 40, t: 10, b: 36 };
    const xmax = spec.xmax;
    let ylo = spec.ymin ?? Infinity, yhi = -Infinity;
    for (const s of spec.series) for (const arr of [s.y, s.lo, s.hi]) if (arr) for (const v of arr) if (Number.isFinite(v)) { ylo = Math.min(ylo, v); yhi = Math.max(yhi, v); }
    if (spec.ref) for (const v of spec.ref.y) if (Number.isFinite(v)) { ylo = Math.min(ylo, v); yhi = Math.max(yhi, v); }
    if (!Number.isFinite(ylo)) { ylo = 0; yhi = 1; }
    const pad = (yhi - ylo) * 0.06 || 1;
    ylo = spec.ymin ?? ylo - pad; yhi += pad;
    const X = (x) => m.l + (x / xmax) * (W - m.l - m.r);
    const Y = (y) => H - m.b - ((y - ylo) / (yhi - ylo)) * (H - m.t - m.b);
    let g = '';
    for (const v of niceTicks(ylo, yhi)) g += `<line class="gridline" x1="${m.l}" x2="${W - m.r}" y1="${Y(v)}" y2="${Y(v)}"/><g class="axis"><text x="${m.l - 6}" y="${Y(v) + 4}" text-anchor="end">${v}</text></g>`;
    for (const v of niceTicks(0, xmax, 6)) g += `<g class="axis"><text x="${X(v)}" y="${H - m.b + 16}" text-anchor="${v >= xmax - 1e-9 ? 'end' : 'middle'}">${v}</text></g>`;
    g += `<g class="axis"><line x1="${m.l}" x2="${W - m.r}" y1="${H - m.b}" y2="${H - m.b}"/><text x="${W - m.r}" y="${H - 4}" text-anchor="end">${spec.xLabel}</text><text transform="translate(13,${(m.t + H - m.b) / 2}) rotate(-90)" text-anchor="middle">${spec.yLabel}</text></g>`;
    if (spec.guide !== undefined) g += `<line x1="${m.l}" x2="${W - m.r}" y1="${Y(spec.guide)}" y2="${Y(spec.guide)}" stroke="var(--ref)" stroke-dasharray="2 4"/>`;
    for (const s of spec.series) if (s.lo) g += `<path d="${band(s.t, s.lo, s.hi, X, Y)}" fill="${s.color}" fill-opacity=".16" stroke="none"/>`;
    if (spec.ref) g += `<path d="${path(spec.ref.t, spec.ref.y, X, Y)}" fill="none" stroke="var(--ref)" stroke-width="2" stroke-dasharray="6 5"/>`;
    for (const s of spec.series) g += `<path d="${path(s.t, s.y, X, Y)}" fill="none" stroke="${s.color}" stroke-width="2.25" stroke-linejoin="round"/>`;
    // direct end labels, nudged apart
    const ends = spec.series.map((s) => {
      let k = s.y.length - 1; while (k > 0 && !Number.isFinite(s.y[k])) k--;
      return { name: s.name, y: Y(s.y[k]) };
    }).sort((a, b) => a.y - b.y);
    for (let k = 1; k < ends.length; k++) if (ends[k].y - ends[k - 1].y < 15) ends[k].y = ends[k - 1].y + 15;
    for (const e of ends) g += `<text class="lbl" x="${W - m.r + 6}" y="${e.y + 4}">${e.name}</text>`;
    g += `<line class="now" id="${svg.id}-now" y1="${m.t}" y2="${H - m.b}" x1="-10" x2="-10"/>`;
    g += `<line class="cross" id="${svg.id}-x" y1="${m.t}" y2="${H - m.b}" x1="-10" x2="-10"/><rect x="${m.l}" y="${m.t}" width="${W - m.l - m.r}" height="${H - m.t - m.b}" fill="transparent" id="${svg.id}-hit"/>`;
    svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
    svg.innerHTML = g;
    nowLines[svg.id] = { el: svg.querySelector(`#${svg.id}-now`), X };
    const hit = svg.querySelector(`#${svg.id}-hit`), cross = svg.querySelector(`#${svg.id}-x`), tip = $('tip');
    const show = (ev) => {
      const r = svg.getBoundingClientRect();
      const x = Math.max(0, Math.min(xmax, ((ev.clientX - r.left) - m.l) / (W - m.l - m.r) * xmax));
      const s0 = spec.series[0];
      if (!s0) return;
      let k = 0; while (k < s0.t.length - 1 && s0.t[k] < x) k++;
      cross.setAttribute('x1', X(s0.t[k])); cross.setAttribute('x2', X(s0.t[k]));
      tip.innerHTML = `<b>t = ${fmt(s0.t[k], 1)} s</b>` + spec.series.map((s) => `<span><i style="background:${s.color}"></i>${s.name}: ${fmt(s.y[k], spec.dp ?? 0)} ${spec.unit}</span>`).join('') +
        (spec.ref ? `<span><i style="background:var(--ref)"></i>${spec.ref.name}: ${fmt(spec.ref.y[k], spec.dp ?? 0)} ${spec.unit}</span>` : '');
      tip.hidden = false;
      const tx = ev.clientX + 14, tw = tip.offsetWidth;
      tip.style.left = `${tx + tw > innerWidth - 8 ? ev.clientX - tw - 14 : tx}px`;
      tip.style.top = `${ev.clientY + 12}px`;
    };
    hit.addEventListener('pointermove', show);
    hit.addEventListener('pointerleave', () => { tip.hidden = true; cross.setAttribute('x1', -10); cross.setAttribute('x2', -10); });
  }

  /* --------------------------------------------- animated track panels */

  const nowLines = {};
  const reduceMotion = window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;
  const anim = { t: 0, playing: !reduceMotion, speed: 10, prev: 0, raf: 0, panels: [] };

  /** One square panel per configuration, all at the same scale; static layer drawn once. */
  function buildPanels(res) {
    const box = $('panels');
    box.innerHTML = res.map((r) => `<div class="panel"><p class="ph"><span class="sw" style="background:${r.color}"></span><b>${r.name}</b> ${configLabel(r.c)}</p>
      <svg id="xy-${r.name}" class="chart chart-sq" role="img" aria-label="Trayectoria animada de la configuración ${r.name}"></svg>
      <p class="readout" id="ro-${r.name}"></p></div>`).join('');
    const th = thermalNow();
    const R = res.length ? res[0].theory.R : 72;
    let ext = state.d0 + R + 30;
    for (const r of res) for (let k = 0; k < r.anim.x.length; k++) ext = Math.max(ext, Math.abs(r.anim.x[k]) + 10, Math.abs(r.anim.y[k]) + 10);
    // entry runs: frame the thermal, the approach comes in from the edge
    const span = Math.min(ext, state.start === 'circling' ? 2.2 * (state.d0 + R) : state.miss + 2 * R + 50);
    anim.panels = res.map((r) => {
      const svg = $(`xy-${r.name}`);
      const W = svg.clientWidth || 300, H = W;
      const S = (W / 2 - 8) / span;
      const P = (x, y) => [W / 2 + x * S, H / 2 - y * S];
      const wOf = (rr) => window.TCPhysics.thermalW(th, th.centre_m[0] + rr, th.centre_m[1]);
      let g = '';
      if (isRealistic()) {
        g += `<image class="lift" x="0" y="0" width="${W}" height="${H}" preserveAspectRatio="none" href="${liftImage(th, 0, r.anim.windFrom, span, W)}"/>`;
        if (state.wind > 0) g += windArrows(th, r.anim.windFrom, span, W, P, r.name);
      } else for (const lvl of [2.5, 2, 1.5, 1, 0.5]) {
        let lo = 0, hi = span * 2;
        if (wOf(0) < lvl) continue;
        for (let it = 0; it < 40; it++) { const mid = (lo + hi) / 2; if (wOf(mid) > lvl) lo = mid; else hi = mid; }
        g += `<circle cx="${W / 2}" cy="${H / 2}" r="${lo * S}" fill="var(--red)" fill-opacity=".05" stroke="var(--red)" stroke-opacity=".18"/>`;
      }
      if (state.radial) {
        // radial flow: arrows just outside the centred circle, outwards (+) or inwards (−)
        const r0 = R * 1.3 * S, len = 14, dir = Math.sign(state.radial);
        for (let a = 0; a < 8; a++) {
          const c = Math.cos(a * Math.PI / 4), sn = Math.sin(a * Math.PI / 4);
          const x1 = W / 2 + c * (r0 - dir * len / 2), y1 = H / 2 + sn * (r0 - dir * len / 2);
          const x2 = W / 2 + c * (r0 + dir * len / 2), y2 = H / 2 + sn * (r0 + dir * len / 2);
          g += `<line x1="${x1}" y1="${y1}" x2="${x2}" y2="${y2}" stroke="var(--mute)" stroke-width="1.5" marker-end="url(#ah-${r.name})"/>`;
        }
      }
      g += `<defs><marker id="ah-${r.name}" viewBox="0 0 6 6" refX="5" refY="3" markerWidth="6" markerHeight="6" orient="auto"><path d="M0,0L6,3L0,6Z" fill="var(--mute)"/></marker></defs>`;
      g += `<circle cx="${W / 2}" cy="${H / 2}" r="${R * S}" fill="none" stroke="var(--ref)" stroke-dasharray="2 4"/>`;
      g += `<path class="past" stroke="${r.color}" d=""/><path class="turn" stroke="${r.color}" d=""/><path class="tight" stroke="${r.color}" d=""/><path class="ctr" d=""/>`;
      g += `<circle cx="${W / 2}" cy="${H / 2}" r="4.5" fill="var(--ink)"/>`;
      g += `<circle class="cmark" r="4" cx="-20" cy="-20"/><polygon class="glider" fill="${r.color}" points=""/>`;
      const bar = 50 * S;
      g += `<g class="axis"><line x1="10" x2="${10 + bar}" y1="${H - 12}" y2="${H - 12}" stroke-width="2"/><text x="10" y="${H - 18}">50 m</text></g>`;
      svg.setAttribute('viewBox', `0 0 ${W} ${H}`);
      svg.innerHTML = g;
      const a = r.anim;
      const pts = a.x.map((x, k) => P(x, a.y[k]));
      const ptsS = pts.map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`);
      const cpts = a.cx.map((x, k) => P(x, a.cy[k]));
      const cS = cpts.map(([x, y]) => `${x.toFixed(1)},${y.toFixed(1)}`);
      const kc0 = a.cx.findIndex(Number.isFinite);
      return {
        r, a, pts, ptsS, cpts, cS, kc0: kc0 < 0 ? Infinity : kc0,
        past: svg.querySelector('.past'), turn: svg.querySelector('.turn'), tight: svg.querySelector('.tight'), ctr: svg.querySelector('.ctr'),
        cmark: svg.querySelector('.cmark'), glider: svg.querySelector('.glider'), ro: $(`ro-${r.name}`),
        lift: svg.querySelector('.lift'), th, span, W, liftT: 0
      };
    });
  }

  /** Lift field as a raster (red up, blue down; alpha with strength) for an SVG <image>. */
  function liftImage(th, t, windFrom, span, W) {
    const n = 90;
    const cv = document.createElement('canvas');
    cv.width = cv.height = n;
    const ctx = cv.getContext('2d');
    const img = ctx.createImageData(n, n);
    for (let j = 0; j < n; j++) {
      for (let i = 0; i < n; i++) {
        const x = th.centre_m[0] + ((i + 0.5) / n * 2 - 1) * span * (W / 2) / (W / 2 - 8);
        const y = th.centre_m[1] - ((j + 0.5) / n * 2 - 1) * span * (W / 2) / (W / 2 - 8);
        const w = window.TCPhysics.thermalW(th, x, y, t, windFrom);
        const k = 4 * (j * n + i);
        if (w >= 0) { img.data[k] = 228; img.data[k + 1] = 0; img.data[k + 2] = 43; img.data[k + 3] = Math.min(150, 32 * w); }
        else { img.data[k] = 47; img.data[k + 1] = 111; img.data[k + 2] = 208; img.data[k + 3] = Math.min(110, -55 * w); }
      }
    }
    ctx.putImageData(img, 0, 0);
    return cv.toDataURL();
  }

  /** Arrows of the wind relative to the thermal (round the soft column) and the column's edge. */
  function windArrows(th, windFrom, span, W, P, name) {
    let g = '';
    const S = (W / 2 - 8) / span;
    const a = 2 * th.core_sigma_m;
    g += `<circle cx="${W / 2}" cy="${W / 2}" r="${a * S}" fill="none" stroke="var(--mute)" stroke-opacity=".5" stroke-dasharray="1 3"/>`;
    const du = (1 - state.drift) * state.wind;
    for (let i = -3; i <= 3; i++) {
      for (let j = -3; j <= 3; j++) {
        const x = th.centre_m[0] + i * span / 3.4, y = th.centre_m[1] + j * span / 3.4;
        const [ux, uy] = window.TCPhysics.thermalUV(th, x, y, windFrom);
        const m = Math.hypot(ux, uy);
        if (m < 0.15 * du) continue;
        const L = 26 * m / Math.max(du, 1e-9);
        const [px, py] = P(x, y);
        g += `<line x1="${(px - L / 2 * ux / m).toFixed(1)}" y1="${(py + L / 2 * uy / m).toFixed(1)}" x2="${(px + L / 2 * ux / m).toFixed(1)}" y2="${(py - L / 2 * uy / m).toFixed(1)}" stroke="var(--mute)" stroke-opacity=".7" stroke-width="1.2" marker-end="url(#ah-${name})"/>`;
      }
    }
    return g;
  }

  function drawFrame() {
    const T = state.duration;
    const tNow = Math.min(anim.t, T);
    for (const p of anim.panels) {
      const a = p.a;
      if (p.lift && state.shape === 'evolving') {
        // evolving thermal: redraw the lift field every 5 s of flight
        const tb = 5 * Math.floor(tNow / 5);
        if (tb !== p.liftT) { p.liftT = tb; p.lift.setAttribute('href', liftImage(p.th, tb, a.windFrom, p.span, p.W)); }
      }
      const k = Math.max(0, Math.min(a.t.length - 1, Math.round(tNow / a.dt)));
      const k0 = Math.max(0, k - a.nTurn);
      p.past.setAttribute('d', k0 > 0 ? 'M' + p.ptsS.slice(0, k0 + 1).join('L') : '');
      p.turn.setAttribute('d', 'M' + p.ptsS.slice(k0, k + 1).join('L'));
      if (a.sw) {
        // switch technique: the stretches flown in the tight phase, thicker
        let dT = '', open = false;
        for (let q = k0; q <= k; q++) {
          if (a.phase[q] === 2) { dT += (open ? 'L' : 'M') + p.ptsS[q]; open = true; } else open = false;
        }
        p.tight.setAttribute('d', dT);
      }
      const hasC = k >= p.kc0;
      p.ctr.setAttribute('d', hasC ? 'M' + p.cS.slice(p.kc0, k + 1).join('L') : '');
      p.cmark.setAttribute('cx', hasC ? p.cpts[k][0] : -20);
      p.cmark.setAttribute('cy', hasC ? p.cpts[k][1] : -20);
      const [gx, gy] = p.pts[k];
      const [hx, hy] = p.pts[Math.max(0, k - 1)];
      const [jx, jy] = p.pts[Math.min(a.t.length - 1, k + 1)];
      const ang = Math.atan2(jy - hy, jx - hx);
      const tri = [[9, 0], [-6, 5], [-6, -5]].map(([u, v]) => `${(gx + u * Math.cos(ang) - v * Math.sin(ang)).toFixed(1)},${(gy + u * Math.sin(ang) + v * Math.cos(ang)).toFixed(1)}`).join(' ');
      p.glider.setAttribute('points', tri);
      const d = Math.hypot(a.cx[k], a.cy[k]);
      const h = a.h[k];
      const phaseTxt = a.sw && Number.isFinite(d) ? `${PHASE_ES[a.phase[k]]} a ${fmt(Math.abs(a.phi[k]) / DEG)}° · ` : '';
      p.ro.textContent = `${phaseTxt}${Number.isFinite(d) ? `descentrado ${fmt(d)} m` : 'en recto, buscando'} · ${h >= 0 ? '+' : '−'}${fmt(Math.abs(h))} m`;
    }
    $('clock').textContent = `${fmt(tNow)} s de ${T} s`;
    $('scrub').value = Math.round(1000 * tNow / T);
    for (const id in nowLines) {
      const nl = nowLines[id];
      if (!nl.el) continue;
      const x = nl.X(tNow);
      nl.el.setAttribute('x1', x);
      nl.el.setAttribute('x2', x);
    }
  }

  function tick(ts) {
    const dt = anim.prev ? Math.min(0.1, (ts - anim.prev) / 1000) : 0;
    anim.prev = ts;
    anim.t += dt * anim.speed;
    if (anim.t > state.duration + 1.5 * anim.speed) anim.t = 0;   // hold the last frame ~1.5 s, then loop
    drawFrame();
    anim.raf = anim.playing ? requestAnimationFrame(tick) : 0;
  }

  function setPlaying(on) {
    anim.playing = on;
    $('play').textContent = on ? 'Pausa' : 'Reproducir';
    if (on && !anim.raf) { anim.prev = 0; anim.raf = requestAnimationFrame(tick); }
    if (!on && anim.raf) { cancelAnimationFrame(anim.raf); anim.raf = 0; }
  }

  /* -------------------------------------------------------------- render */

  let last = [];

  function drawCharts() {
    const res = last;
    const T = state.duration;
    const refW = res.length ? (isRealistic() ? res[0].refClimb : res[0].theory.wCentred) : NaN;
    const ref = res.length ? { name: isRealistic() ? 'Mejor círculo' : 'Círculo centrado', t: res[0].t, y: res[0].t.map((t) => refW * t) } : null;
    lineChart($('chart-h'), {
      xmax: T, xLabel: 'tiempo (s)', yLabel: 'altura de energía ganada (m)', unit: 'm',
      series: res.map((r) => ({ name: r.name, color: r.color, t: r.t, y: r.hMed, lo: r.hQ1, hi: r.hQ3 })), ref
    });
    lineChart($('chart-d'), {
      xmax: T, xLabel: 'tiempo (s)', yLabel: 'descentrado (m)', unit: 'm', ymin: 0, guide: 20,
      series: res.map((r) => ({ name: r.name, color: r.color, t: r.t, y: r.dMed }))
    });
    buildPanels(res);
    anim.t = Math.min(anim.t, state.duration);
    drawFrame();
  }

  function renderResults() {
    const res = last;
    $('n-seeds').textContent = state.seeds;
    $('legend').innerHTML = res.map((r) => `<span><i style="background:${r.color}"></i>${r.name}: ${configLabel(r.c)}</span>`).join('') +
      `<span><i class="dash"></i>${isRealistic() ? 'Mejor círculo' : 'Círculo centrado'}</span>`;
    const best = Math.max(...res.map((r) => r.gain));
    $('stats').querySelector('tbody').innerHTML = res.map((r) => `<tr>
      <td data-l="Config."><span class="sw" style="background:${r.color}"></span>${r.name}</td>
      <td data-l="Altura ganada (m)" class="${r.gain === best && res.length > 1 ? 'best' : ''}">${fmt(r.gain)}</td>
      <td data-l="Climb ratio">${fmt(r.ratio, 2)}${Number.isFinite(r.theory.ratioTheory) && state.turbulence === 'none' && state.start === 'circling' ? ` <span class="note">(teoría ${fmt(r.theory.ratioTheory, 2)})</span>` : ''}</td>
      <td data-l="Gira a los (s)">${state.start === 'circling' ? '—' : r.tEntryN > state.seeds / 2 ? fmt(r.tEntry, 1) : `no (${r.tEntryN}/${state.seeds})`}</td>
      <td data-l="Centrado a <20 m (s)">${r.tTargetN > state.seeds / 2 ? fmt(r.tTarget) : `no (${r.tTargetN}/${state.seeds})`}</td>
      <td data-l="Descentrado final (m)">${fmt(r.dTail)}</td>
      <td data-l="σ sim / teoría (1/s)">${fmt(r.sigmaSim, 3)} / ${fmt(r.theory.sigma, 3)}</td>
      <td data-l="Fase equiv. (°)">${pc(r.c).pilot.tighten || pc(r.c).pilot.switch ? `${fmt(r.theory.dpsiDeg)}*` : fmt(r.theory.dpsiDeg)}</td></tr>`).join('');
    const parts = res.map((r) => `${r.name}\u00a0${fmt(r.gain)}\u00a0m`).join(' · ');
    const refGain = res.length ? (isRealistic() ? res[0].refClimb : res[0].theory.wCentred) * state.duration : NaN;
    $('headline').textContent = res.length ? `Altura ganada en ${state.duration} s: ${parts}` : 'Activa al menos una configuración';
    const how = state.start === 'circling' ? `Empieza girando con el círculo a ${state.d0} m del núcleo.`
      : `Llega en recto, pasando a ${state.miss} m del núcleo; cuando el vario marca ${state.threshold} m/s gira ${state.start === 'away' ? 'hacia el lado contrario a la térmica (caso conservador)' : 'hacia la térmica'} y centra con la técnica elegida.`;
    const refTxt = !isRealistic() ? 'Un círculo centrado desde el principio' : state.shape === 'evolving' ? 'El mejor círculo en cada momento (un oráculo sin retraso)' : 'El mejor círculo fijo desde el principio';
    $('subline').textContent = res.length ? `${how} ${refTxt} ganaría ${fmt(refGain)} m (cota superior). Mismo planeador, misma térmica y mismas semillas en todas las configuraciones: ${state.samePilot ? 'mismo piloto, solo cambia el vario' : 'cambian el vario y la técnica'}.` : '';
    const hasT = res.some((r) => pc(r.c).pilot.tighten || pc(r.c).pilot.switch);
    $('theory-note').textContent = 'σ es la tasa a la que se reduce el descentrado; la teoría de primer armónico la predice sin simular. La fase equivalente mide cuánto llega tarde la corrección: por encima de 90° no hay centrado.' +
      (hasT ? ' * Con cierre único o conmutación, la teoría solo vale hasta que el piloto cierra.' : '') +
      (state.start !== 'circling' ? ' Con entrada en recto, σ describe el centrado una vez girando (desde el primer descentrado promediado); el climb ratio incluye el tramo en recto y no tiene fórmula cerrada.'
        : state.turbulence !== 'none' ? ' La teoría del climb ratio solo se muestra sin turbulencia.' : '') + radialNote(res) + windNote(res) + feelNote(res) + switchNote(res);
    drawCharts();
  }

  function radialNote(res) {
    if (!state.radial || !res.length) return '';
    const th = res[0].theory;
    const out = th.uR > 0;
    return ` Flujo radial: en el radio de giro (${fmt(th.R)} m) el aire ${out ? 'sale' : 'entra'} a ${fmt(Math.abs(th.uR), 2)} m/s. ` +
      `Mantener la velocidad mientras el aire cambia a lo largo del círculo ${out ? 'cuesta' : 'da'} ${fmt(Math.abs(th.gustBias), 2)} m/s de ascenso (u_r·tan φ); ` +
      `un vario TE sin rechazo de ráfagas ve el gradiente multiplicado por ${fmt(th.gFeel / th.G, 2)}, ` +
      `y el arrastre del aire ${out ? 'resta' : 'suma'} ${fmt(Math.abs(th.divergence) / 2, 4)} 1/s a σ.`;
  }

  function windNote(res) {
    if (!isRealistic() || !res.length) return '';
    let t = ' La teoría de primer armónico supone una térmica redonda y quieta, así que aquí no se muestra.';
    if (state.wind > 0) {
      const du = (1 - state.drift) * state.wind;
      t += ` Viento ${fmt(state.wind)} m/s; la térmica deriva a ${fmt(state.drift * state.wind, 1)} m/s, así que el aire de fuera la rodea a ${fmt(du, 1)} m/s` +
        ` (flechas; círculo punteado: borde supuesto de la columna, 2σ). Dentro de la columna el aire va con la térmica. Al cruzar el borde, un vario TE lee el cambio de viento como ascendencia o descendencia; un vario inercial con rechazo de ráfagas, no.`;
    }
    if (state.shape === 'evolving') t += ' La forma cambia con un periodo de unos 4 min: cada lóbulo se desplaza hasta 0.6σ y su fuerza varía ±30 %.';
    return t;
  }

  function switchNote(res) {
    const s = res.filter((r) => pc(r.c).pilot.switch);
    if (!s.length) return '';
    return ' Conmutación: ' + s.map((r) => `${r.name} cierra ${fmt(r.rollins)} ${r.rollins === 1 ? 'vez' : 'veces'} y va cerrado ${fmt(r.tTight)} s`).join('; ') +
      ' (medianas). Antes de cerrar vuela Reichmann; tras perder la subida, vueltas de sondeo a alabeo menor y vuelve a cerrar en el rumbo recordado.';
  }

  function feelNote(res) {
    const f = res.filter((r) => hasFeel(pc(r.c)) && (pc(r.c).pilot.feel_threshold_ms2 || 0) > 0);
    if (!f.length) return '';
    return ' Asiento: por debajo de ' + f.map((r) => `${fmt(r.theory.feelFloorM)} m (${r.name})`).join(', ') +
      ' de descentrado la aceleración que se nota queda bajo el umbral de percepción y solo corrige el vario; la teoría usa el efecto del umbral al descentrado inicial.';
  }

  let timer = 0;
  function schedule() {
    clearTimeout(timer);
    document.body.classList.add('busy');
    timer = setTimeout(() => {
      try { last = runAll(); renderResults(); } finally { document.body.classList.remove('busy'); }
    }, 60);
  }

  /* -------------------------------------------------------------- events */

  function onChange(ev) {
    const id = ev.target.id || '';
    const sel = id.match(/^(vsel|tsel)(\d)$/);
    if (sel) {
      const c = state.configs[+sel[2]];
      if (sel[1] === 'vsel') { c.varioId = ev.target.value; c.vario = VARIOS.find((v) => v.id === c.varioId).make(); c.modified = false; }
      else { c.techId = ev.target.value; c.pilot = clone(PARAMS.pilot[c.techId]); }
      renderCards();
      document.getElementById(id)?.focus();
    } else {
      applyField(ev.target);
      if (id === 'g-start') renderScenario();
      if (/^(on\d|v\d-needle|f\d-on|g-same)$/.test(id)) {
        renderCards();
        document.getElementById(id)?.focus();
      } else if (/^v\d-/.test(id)) {
        // first manual edit of a real instrument: update its note in place (keeps keyboard focus)
        const i = +id[1];
        const note = document.querySelector(`.card[data-i="${i}"] .src`);
        if (note) note.outerHTML = sourceNote(state.configs[i]);
      }
    }
    save();
    schedule();
  }

  function save() {
    try { window.claude?.hot?.snapshot?.(() => state); } catch (e) { /* no host */ }
  }

  function start(saved) {
    state = saved && saved.configs && saved.configs.length === 3
      ? Object.assign({ radial: 0, samePilot: false, start: 'circling', miss: 50, threshold: 1.0, lead: 300, speedLaw: 'dyn', kappa: 0.5, tResp: 3, svBand: 5,
        shape: 'round', shapeSeed: 1, wind: 0, drift: 0.5, windDir: 'head' }, saved) : defaults();
    renderScenario();
    renderCards();
    document.querySelector('.controls').addEventListener('change', onChange);
    $('play').addEventListener('click', () => setPlaying(!anim.playing));
    $('speed').addEventListener('change', (ev) => { anim.speed = +ev.target.value; });
    $('scrub').addEventListener('input', (ev) => {
      setPlaying(false);
      anim.t = (+ev.target.value / 1000) * state.duration;
      drawFrame();
    });
    if (reduceMotion) anim.t = state.duration;
    setPlaying(anim.playing);
    save();
    schedule();
    const ro = new ResizeObserver(() => { if (last.length) drawCharts(); });
    ro.observe($('chart-h'));
  }

  const hot = window.claude?.hot;
  if (hot?.ready) hot.ready(start);
  else start(hot?.data ?? null);
}
