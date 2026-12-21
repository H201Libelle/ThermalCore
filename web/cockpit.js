/* ThermalCore cockpit explorer: the explorer's flights, stepped in real time and seen
 * from the cockpit. Physics: src/physics.js; pilots: src/pilots.js (centringStart /
 * centringStep fly exactly what centringRun records); presets: src/catalog.js.
 * This file is only the page: the view, the panel, the sound, the map and the inputs. */
{
  'use strict';

  const PARAMS = window.TCParams;
  const PHYS = window.TCPhysics;
  const PIL = window.TCPilots;
  const CAT = window.TCCatalog;
  const { VARIOS, TECHS, THERMALS, TURBS } = CAT;
  const DEG = Math.PI / 180;
  const TWO_PI = 2 * Math.PI;
  const G0 = PHYS.G0;
  const DT = 1 / 60;            // model step (s): the explorer's
  const REC_EVERY = 6;          // record every 0.1 s
  const ALT0 = 1000;            // start altitude shown on the altimeter (m), arbitrary
  const CLOUD_BASE = 1900;      // m
  const NAMES = ['A', 'B', 'C'];
  const FEEL = PARAMS.pilot.reichmann_feel;
  const PHASE_ES = ['Reichmann', 'sondeo', 'cerrado'];
  const clone = (o) => JSON.parse(JSON.stringify(o));
  const $ = (id) => document.getElementById(id);
  const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
  const fmt = (x, d = 0) => (Number.isFinite(x) ? (Math.abs(x) < 0.5 * 10 ** -d ? 0 : x).toFixed(d).replace('-', '−') : '—');
  const sgn = (x, d = 0) => (Number.isFinite(x) ? (x >= 0.5 * 10 ** -d ? '+' : '') + fmt(x, d) : '—');
  const reduceMotion = window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;

  /* -------------------------------------------------------------- state */

  const makeConfig = (varioId, techId) => ({ on: true, varioId, techId, feel: false });
  const defaults = () => ({
    thermal: 'mvp_gauss_ring', turbulence: 'none', bank: 45, duration: 180, d0: 60, radial: 0,
    speedLaw: 'dyn', kappa: 0.5, tResp: 3, svBand: 5,
    shape: 'round', shapeSeed: 1, wind: 0, drift: 0.5, windDir: 'head',
    start: 'away', miss: 50, threshold: 1.0, lead: 300, seed: 1,
    samePilot: true, seat: 0, speed: 1, frame: 'thermal', aid: true, ghosts: true, idealNeedle: true, soundSrc: 'cockpit',
    configs: [makeConfig('ilec_sn10_filtered', 'reichmann_default'), makeConfig('lxnav_s8x', 'reichmann_default'), makeConfig('winter_5stvm5', 'reichmann_default')]
  });
  let state;
  /** The config whose pilot flies config c (A's when the same pilot is used for all). */
  const pc = (c) => (state.samePilot ? state.configs[0] : c);
  const varioOf = (c) => VARIOS.find((v) => v.id === c.varioId);
  const techOf = (c) => TECHS.find((t) => t.id === pc(c).techId);
  const TECH_SHORT = { reichmann_default: 'Reichmann', reichmann_asymmetric: 'Reichmann asimétrico', level_surge: 'Cerrar en la fuerte',
    combined: 'Combinada', tighten_stay: 'Cierre único', switch_tight: 'Conmutación' };
  const techShort = (c) => (TECH_SHORT[pc(c).techId] || techOf(c).label) + (pc(c).feel ? ' + asiento' : '');
  const configLabel = (c) => `${varioOf(c).label} · ${techOf(c).label}${pc(c).feel ? ' + asiento' : ''}`;

  function pilotOf(c) {
    const p = clone(PARAMS.pilot[pc(c).techId]);
    if (pc(c).feel) for (const k of ['feel_gain_rad_per_ms2', 'feel_tau_s', 'feel_threshold_ms2']) p[k] = FEEL[k];
    return CAT.pilotFor(p, state);
  }

  /* ------------------------------------------------------------- colours */

  let COLORS = [];
  function readColors() {
    const probe = document.createElement('span');
    document.body.appendChild(probe);
    COLORS = ['--s1', '--s2', '--s3'].map((v) => { probe.style.color = `var(${v})`; return getComputedStyle(probe).color; });
    probe.style.color = 'var(--ink)'; COLORS.ink = getComputedStyle(probe).color;
    probe.style.color = 'var(--mute)'; COLORS.mute = getComputedStyle(probe).color;
    probe.style.color = 'var(--line)'; COLORS.line = getComputedStyle(probe).color;
    probe.remove();
  }
  // fixed colours for the outside view and the panel (the same in light and dark page themes)
  const SKY_TOP = '#3d7cc9', SKY_HZ = '#cfe2f1', HAZE = [196, 212, 214];
  const FIELDS = [[121, 150, 86], [140, 166, 98], [168, 164, 104], [104, 134, 78], [150, 160, 110], [182, 170, 120], [77, 106, 62], [160, 140, 100]];
  const GHOST = ['#1d5fae', '#c4511b', '#00866b'];

  /* ---------------------------------------------------------- simulation */

  let sim = null;

  function build() {
    const th = CAT.thermalFor(state);
    const env = { thermal: th, glider: CAT.gliderFor(state), turbulence: PARAMS.turbulence[state.turbulence] };
    const opts = { dt: DT, d0: state.d0, entry: CAT.entryFor(state), windRelative: state.wind > 0 ? state.windDir : null };
    const runs = [];
    state.configs.forEach((c, i) => {
      if (i > 0 && !c.on) return;
      const params = Object.assign({}, env, { vario: varioOf(c).make() });
      const ses = PIL.centringStart(params, pilotOf(c), state.seed, opts);
      const f = ses.f;
      runs.push({
        i, name: NAMES[i], c, ses, label: configLabel(c),
        e0: f.h + f.v * f.v / (2 * G0),
        rec: { t: [], x: [], y: [], cx: [], cy: [], phi: [], disp: [] },
        tCentred: NaN, offset: NaN
      });
    });
    const f0 = runs[0].ses.f;
    const W = PHYS.windOf(th, f0.windFrom);
    const U = th.wind ? th.wind.speed_ms : 0;
    // ground frame = thermal frame + drift t (the thermal drifts at U - dU downwind)
    const drift = [(U - W.du) * W.wx, (U - W.du) * W.wy];
    // reference: centred circle from the start at the nominal bank (best circle for amorphous or wind-swept thermals)
    const v = PHYS.speedOf(f0.gd, state.bank * DEG);
    const R = v * v / (G0 * Math.tan(state.bank * DEG));
    let refClimb = runs[0].ses.wCentred;
    if (CAT.isRealistic(state)) {
      const sink = refClimb - PHYS.thermalW(th, th.centre_m[0] + R, th.centre_m[1]);
      const n = state.shape === 'evolving' ? Math.min(10, Math.floor(state.duration / 20) + 1) : 1;
      let wb = 0;
      for (let k = 0; k < n; k++) wb += CAT.bestCircle(th, R, n > 1 ? k * state.duration / (n - 1) : 0, f0.windFrom).w;
      refClimb = wb / n + sink;
    }
    sim = {
      th, runs, drift, U, W, R, refClimb, k: 0, t: 0, target: 0, done: false,
      turnN: Math.max(1, Math.round(runs[0].ses.turnPeriod / (DT * REC_EVERY))),
      clouds: makeClouds(state.seed), raster: null
    };
    runs.forEach(record);
    if (!runs.some((r) => r.i === state.seat)) state.seat = 0;
    renderSeatSelect();
    mapState.span = mapState.spanS = initialSpan();
    updateReadouts(true);
  }

  function record(r) {
    const f = r.ses.f, th = sim.th, rec = r.rec;
    const [cx, cy] = PIL.circleCentre(f);
    rec.t.push(f.t);
    rec.x.push(f.x - th.centre_m[0]); rec.y.push(f.y - th.centre_m[1]);
    rec.cx.push(cx - th.centre_m[0]); rec.cy.push(cy - th.centre_m[1]);
    rec.phi.push(f.phi); rec.disp.push(f.display);
    // offset of the circle from the core: mean centre over the last turn, once a whole turn has been flown
    const pl = r.ses.pl;
    const n = rec.t.length, m = sim.turnN;
    const tTurn = Number.isFinite(pl.tEntry) ? pl.tEntry : (pl.cruising ? Infinity : 0);
    if (!pl.cruising && f.t - tTurn >= m * DT * REC_EVERY && n >= m) {
      let sx = 0, sy = 0, k = 0;
      for (let j = n - m; j < n; j++) if (Number.isFinite(rec.cx[j]) && Math.abs(rec.cx[j]) < 5e3) { sx += rec.cx[j]; sy += rec.cy[j]; k++; }
      r.offset = k ? Math.hypot(sx / k, sy / k) : NaN;
      r.cMean = k ? [sx / k, sy / k] : null;
      if (!Number.isFinite(r.tCentred) && r.offset < 20) r.tCentred = f.t;
    } else { r.offset = NaN; r.cMean = null; }
  }

  function stepAll() {
    for (const r of sim.runs) PIL.centringStep(r.ses);
    sim.k += 1;
    sim.t = sim.k * DT;
    if (sim.k % REC_EVERY === 0) sim.runs.forEach(record);
    if (sim.t >= state.duration - 1e-9) finish();
  }

  const energyGain = (r) => r.ses.f.h + r.ses.f.v * r.ses.f.v / (2 * G0) - r.e0;
  const seatRun = () => sim.runs.find((r) => r.i === state.seat) || sim.runs[0];
  /** 20 s mean of the needle (the averager of electronic varios). */
  function average(r, secs = 20) {
    const d = r.rec.disp, n = Math.min(d.length, Math.round(secs / (DT * REC_EVERY)));
    let s = 0;
    for (let j = d.length - n; j < d.length; j++) s += d[j];
    return n ? s / n : NaN;
  }

  /* ---------------------------------------------------------- the clouds */

  function makeClouds(seed) {
    const rng = PHYS.makeRng(PHYS.streamSeed(seed + 101, 7));
    const out = [];
    for (let k = 0; k < 26; k++) {
      const r = 2500 + 9000 * Math.sqrt(rng.uniform()), a = TWO_PI * rng.uniform();
      out.push(cloud(rng, r * Math.sin(a), r * Math.cos(a), 0.6 + 0.8 * rng.uniform()));
    }
    return out;
  }
  function cloud(rng, x, y, size) {
    const puffs = [];
    const n = 6 + Math.floor(5 * rng.uniform());
    for (let j = 0; j < n; j++) {
      const rr = size * (140 + 180 * rng.uniform());
      const a = TWO_PI * rng.uniform(), d = size * 260 * rng.uniform();
      puffs.push([d * Math.sin(a), d * Math.cos(a), rr * (0.55 + 0.9 * rng.uniform()), rr]);
    }
    return { x, y, base: CLOUD_BASE + 120 * (rng.uniform() - 0.5), puffs };
  }
  // the thermal's own cumulus, over the thermal (deterministic shape)
  const thermalCloud = (() => {
    const rng = PHYS.makeRng(12345);
    return cloud(rng, 0, 0, 1.5);
  })();

  /* ------------------------------------------------------------- the view */

  const LW = 1200, LH = 960;
  const CX = LW / 2, CY = 262;
  const FOC = (LW / 2) / Math.tan(50 * DEG);
  const NEAR = 4;
  const cv = $('cockpit');
  const mainCtx = cv.getContext('2d');
  let ctx = mainCtx;   // the drawing helpers paint into ctx: the main canvas, or a cached layer while it is painted

  /** A static piece of the cockpit (panel, instrument faces), painted once at the current pixel scale and reused. */
  const layers = new Map();
  let pixelScale = 1;
  function layer(key, x, y, w, h, paint) {
    key = `${key}@${pixelScale}`;
    let L = layers.get(key);
    if (!L) {
      const c = document.createElement('canvas');
      c.width = Math.ceil(w * pixelScale); c.height = Math.ceil(h * pixelScale);
      const main = ctx;
      ctx = c.getContext('2d');
      ctx.setTransform(pixelScale, 0, 0, pixelScale, -x * pixelScale, -y * pixelScale);
      try { paint(); } finally { ctx = main; }
      L = { c, scale: pixelScale };
      layers.set(key, L);
    }
    ctx.drawImage(L.c, x, y, w, h);
  }

  function fitCanvas(c, w, h) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const cw = Math.max(1, Math.round(c.clientWidth * dpr));
    const ch = Math.max(1, Math.round(c.clientWidth * h / w * dpr));
    if (c.width !== cw || c.height !== ch) { c.width = cw; c.height = ch; }
    return cw / w;
  }

  /** Camera for the seat run: ground position, altitude, heading and bank. */
  function camera() {
    const r = seatRun(), f = r.ses.f;
    const gx = f.x + sim.drift[0] * sim.t, gy = f.y + sim.drift[1] * sim.t;
    return { x: gx, y: gy, z: ALT0 + f.h, sc: Math.sin(f.chi), cc: Math.cos(f.chi), sp: Math.sin(f.phi), cp: Math.cos(f.phi), phi: f.phi };
  }
  /** World offset (dx east, dy north, dz up) to camera axes: forward, right (banked), up (banked). */
  function cam3(c, dx, dy, dz) {
    const xf = dx * c.sc + dy * c.cc;
    const xr = dx * c.cc - dy * c.sc;
    return [xf, xr * c.cp - dz * c.sp, dz * c.cp + xr * c.sp];
  }
  const scr = (p) => [CX + FOC * p[1] / p[0], CY - FOC * p[2] / p[0]];

  function hash(i, j) {
    let h = (i * 374761393 + j * 668265263) | 0;
    h = (h ^ (h >>> 13)) * 1274126177 | 0;
    return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
  }
  const mix = (c, k) => `rgb(${Math.round(c[0] + (HAZE[0] - c[0]) * k)},${Math.round(c[1] + (HAZE[1] - c[1]) * k)},${Math.round(c[2] + (HAZE[2] - c[2]) * k)})`;

  /** Clip a camera-space polygon to xf >= NEAR (Sutherland-Hodgman). */
  function clipNear(poly) {
    const out = [];
    for (let k = 0; k < poly.length; k++) {
      const a = poly[k], b = poly[(k + 1) % poly.length];
      const ia = a[0] >= NEAR, ib = b[0] >= NEAR;
      if (ia) out.push(a);
      if (ia !== ib) {
        const s = (NEAR - a[0]) / (b[0] - a[0]);
        out.push([NEAR, a[1] + s * (b[1] - a[1]), a[2] + s * (b[2] - a[2])]);
      }
    }
    return out;
  }

  function drawOutside(c) {
    ctx.save();
    ctx.beginPath(); ctx.rect(0, 0, LW, LH); ctx.clip();
    // sky and ground base in the banked frame: the horizon passes through the boresight, tilted by the bank
    ctx.save();
    ctx.translate(CX, CY); ctx.rotate(-c.phi);
    let g = ctx.createLinearGradient(0, -CY * 1.7, 0, 0);
    g.addColorStop(0, SKY_TOP); g.addColorStop(1, SKY_HZ);
    ctx.fillStyle = g; ctx.fillRect(-1600, -1600, 3200, 1600);
    g = ctx.createLinearGradient(0, 0, 0, 700);
    g.addColorStop(0, `rgb(${HAZE})`); g.addColorStop(0.08, 'rgb(150,170,132)'); g.addColorStop(1, 'rgb(112,140,86)');
    ctx.fillStyle = g; ctx.fillRect(-1600, 0, 3200, 1600);
    ctx.restore();

    // fields: a world-fixed grid of patches, coloured by cell, hazier with distance
    const C = 260, N = 20;
    const i0 = Math.floor(c.x / C), j0 = Math.floor(c.y / C);
    const V = [];
    for (let a = 0; a <= 2 * N; a++) {
      const row = [];
      for (let b = 0; b <= 2 * N; b++) row.push(cam3(c, (i0 - N + a) * C - c.x, (j0 - N + b) * C - c.y, -c.z));
      V.push(row);
    }
    for (let a = 0; a < 2 * N; a++) {
      for (let b = 0; b < 2 * N; b++) {
        const p = [V[a][b], V[a + 1][b], V[a + 1][b + 1], V[a][b + 1]];
        const maxF = Math.max(p[0][0], p[1][0], p[2][0], p[3][0]);
        if (maxF < NEAR) continue;
        const minF = Math.min(p[0][0], p[1][0], p[2][0], p[3][0]);
        const poly = minF >= NEAR ? p : clipNear(p);
        if (poly.length < 3) continue;
        const pts = poly.map(scr);
        let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
        for (const [x, y] of pts) { x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y); }
        if (x1 < 0 || x0 > LW || y1 < 0 || y0 > LH) continue;
        const h = hash(i0 - N + a, j0 - N + b);
        const col = FIELDS[Math.floor(h * FIELDS.length)];
        const dist = (p[0][0] + p[2][0]) / 2;
        ctx.fillStyle = mix(col, clamp(Math.pow(Math.max(0, dist) / 5600, 1.3), 0, 0.85));
        ctx.beginPath();
        ctx.moveTo(pts[0][0], pts[0][1]);
        for (let k = 1; k < pts.length; k++) ctx.lineTo(pts[k][0], pts[k][1]);
        ctx.closePath();
        ctx.fill();
      }
    }
    // haze over the far ground
    ctx.save();
    ctx.translate(CX, CY); ctx.rotate(-c.phi);
    g = ctx.createLinearGradient(0, 0, 0, 60);
    g.addColorStop(0, `rgba(${HAZE},0.95)`); g.addColorStop(1, `rgba(${HAZE},0)`);
    ctx.fillStyle = g; ctx.fillRect(-1600, 0, 3200, 60);
    ctx.restore();

    drawClouds(c);
    if (state.aid) drawAid(c);
    if (state.ghosts) drawGhosts(c);
    ctx.restore();
  }

  function drawClouds(c) {
    const drift = sim.U > 0 ? [sim.U * sim.W.wx * sim.t, sim.U * sim.W.wy * sim.t] : [0, 0];
    const list = sim.clouds.map((cl) => ({ cl, x: cl.x + drift[0], y: cl.y + drift[1] }));
    const tc = [sim.th.centre_m[0] + sim.drift[0] * sim.t, sim.th.centre_m[1] + sim.drift[1] * sim.t];
    list.push({ cl: thermalCloud, x: tc[0], y: tc[1] });
    const items = [];
    for (const it of list) {
      for (const [px, py, rz, rr] of it.cl.puffs) {
        const p = cam3(c, it.x + px - c.x, it.y + py - c.y, it.cl.base + rz - c.z);
        if (p[0] < 60) continue;
        const [sx, sy] = scr(p);
        const rad = FOC * rr / p[0];
        if (sx + rad < 0 || sx - rad > LW || sy + rad < 0 || sy - rad > LH) continue;
        items.push([p[0], sx, sy, rad]);
      }
    }
    items.sort((a, b) => b[0] - a[0]);
    for (const [d, sx, sy, rad] of items) {
      const fog = clamp(d / 22000, 0, 0.7);
      const g = ctx.createRadialGradient(sx, sy - rad * 0.35, rad * 0.1, sx, sy, rad);
      g.addColorStop(0, `rgba(255,255,255,${0.97 - fog * 0.4})`);
      g.addColorStop(0.75, `rgba(240,244,248,${0.92 - fog * 0.4})`);
      g.addColorStop(1, `rgba(200,210,222,${0.0})`);
      ctx.fillStyle = g;
      ctx.beginPath(); ctx.arc(sx, sy, rad, 0, TWO_PI); ctx.fill();
    }
  }

  /** Visual aid: the thermal's core (or its lobes) as a faint vertical column, from the ground to cloud base. */
  function drawAid(c) {
    const th = sim.th;
    const tc = [th.centre_m[0] + sim.drift[0] * sim.t, th.centre_m[1] + sim.drift[1] * sim.t];
    const cols = [];
    const L = PHYS.thermalLobes(th);
    if (L) {
      const S = PHYS.lobeState(L, sim.t);
      const amax = Math.max(...S.amp);
      for (let k = 0; k < S.cx.length; k++) cols.push([tc[0] + S.cx[k], tc[1] + S.cy[k], L.size[k], S.amp[k] / amax]);
    } else cols.push([tc[0], tc[1], th.core_sigma_m, 1]);
    for (const [x, y, s, a] of cols) {
      const b = cam3(c, x - c.x, y - c.y, -c.z);
      const t = cam3(c, x - c.x, y - c.y, CLOUD_BASE - c.z);
      if (b[0] < 30) continue;
      const pb = scr(b), pt = scr(t);
      const w = FOC * s / b[0];
      let ux = pt[0] - pb[0], uy = pt[1] - pb[1];
      const n = Math.hypot(ux, uy) || 1;
      ux /= n; uy /= n;
      const nx = -uy * w, ny = ux * w;
      const g = ctx.createLinearGradient(pb[0] - nx, pb[1] - ny, pb[0] + nx, pb[1] + ny);
      g.addColorStop(0, 'rgba(228,0,43,0)');
      g.addColorStop(0.5, `rgba(228,0,43,${0.16 * a})`);
      g.addColorStop(1, 'rgba(228,0,43,0)');
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.moveTo(pb[0] - nx, pb[1] - ny); ctx.lineTo(pb[0] + nx, pb[1] + ny);
      ctx.lineTo(pt[0] + nx, pt[1] + ny); ctx.lineTo(pt[0] - nx, pt[1] - ny);
      ctx.closePath(); ctx.fill();
    }
  }

  /** The other configurations' gliders, flying the same air (they do not see each other). */
  /** Relative height in words: above, below or level (|dz| < 1.5 m). */
  function relHeight(dz) {
    if (Math.abs(dz) < 1.5) return ['=', 'misma altura'];
    return dz > 0 ? ['▲', `${fmt(dz)} m más alto`] : ['▼', `${fmt(-dz)} m más bajo`];
  }

  // lower edge of the outside view that the panel leaves clear at the centre
  const VIEW_B = 372;
  const placed = [];
  /** Keep labels in the view apart when two gliders sit in the same direction; returns the new top. */
  function placeLabel(lx, ly, w, h) {
    for (let guard = 0; guard < 4; guard++) {
      const hit = placed.find((b) => lx < b[0] + b[2] && b[0] < lx + w && ly < b[1] + b[3] && b[1] < ly + h);
      if (!hit) break;
      ly = hit[1] + hit[3] + 4 + h > VIEW_B - 4 ? hit[1] - h - 4 : hit[1] + hit[3] + 4;
    }
    placed.push([lx, ly, w, h]);
    return ly;
  }

  /** A glider out of the view: a marker on the edge of the window, pointing at it, with its height. */
  function edgeMarker(p, r, dx, dy, dz, part) {
    const M = 30, x0 = M, x1 = LW - M, y0 = M, y1 = VIEW_B - 26;
    // in front: towards its projection; behind or alongside: on the side it is on, above or below
    let ux = p[1], uy = -p[2];
    if (p[0] < 8) { ux = p[1] >= 0 ? 1 : -1; uy = Math.abs(dz) < 1.5 ? 0 : (dz > 0 ? -0.3 : 0.12); }
    const n = Math.hypot(ux, uy) || 1; ux /= n; uy /= n;
    const tx = ux > 0 ? (x1 - CX) / ux : ux < 0 ? (x0 - CX) / ux : Infinity;
    const ty = uy > 0 ? (y1 - CY) / uy : uy < 0 ? (y0 - CY) / uy : Infinity;
    const k = Math.min(tx, ty);
    const x = CX + ux * k, y = CY + uy * k;
    if (part === 'arrow') {
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(Math.atan2(uy, ux));
      ctx.beginPath(); ctx.moveTo(16, 0); ctx.lineTo(-6, -11); ctx.lineTo(-2, 0); ctx.lineTo(-6, 11); ctx.closePath();
      ctx.fillStyle = GHOST[r.i]; ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2; ctx.lineJoin = 'round';
      ctx.fill(); ctx.stroke();
      ctx.restore();
      return;
    }
    const [arrow, words] = relHeight(dz);
    const behind = p[0] < 0 ? ' · detrás' : '';
    const l1 = `${r.name} · ${fmt(Math.hypot(dx, dy))} m${behind}`, l2 = `${arrow} ${words}`;
    ctx.font = '700 14px Archivo, system-ui, sans-serif';
    const w = Math.max(ctx.measureText(l1).width, ctx.measureText(l2).width) + 16, h = 40;
    let lx = x - ux * 34 - w / 2, ly = y - uy * 34 - h / 2;
    lx = Math.min(LW - w - 4, Math.max(4, lx)); ly = Math.min(VIEW_B - h - 4, Math.max(4, ly));
    ly = placeLabel(lx, ly, w, h);
    ctx.fillStyle = 'rgba(12,14,18,.62)';
    ctx.beginPath(); ctx.roundRect(lx, ly, w, h, 6); ctx.fill();
    ctx.fillStyle = GHOST_LIGHT[r.i]; ctx.fillRect(lx, ly, 4, h);
    ctx.fillStyle = '#ffffff'; ctx.fillText(l1, lx + 10, ly + 16);
    ctx.font = '600 13px Archivo, system-ui, sans-serif';
    ctx.fillStyle = dz >= 1.5 ? '#9be7a6' : dz <= -1.5 ? '#ffb3a1' : '#e8e8e8';
    ctx.fillText(l2, lx + 10, ly + 33);
  }

  /**
   * The other gliders, at their true position and height relative to the seat glider. A dashed line
   * drops (or rises) from each one to the seat glider's own height, which lies on the horizon line:
   * a glider above the horizon is higher than you, one below it is lower.
   */
  function drawGhosts(c) {
    const me = seatRun();
    const list = [], away = [];
    for (const r of sim.runs) {
      if (r === me) continue;
      const f = r.ses.f;
      const dx = f.x - me.ses.f.x, dy = f.y - me.ses.f.y, dz = f.h - me.ses.f.h;
      const p = cam3(c, dx, dy, dz);
      const q = p[0] >= 8 ? scr(p) : null;
      if (q && q[0] > 0 && q[0] < LW && q[1] > 0 && q[1] < VIEW_B) list.push([p[0], r, dx, dy, dz]);
      else away.push([p, r, dx, dy, dz]);
    }
    placed.length = 0;
    for (const a of away) edgeMarker(...a, 'arrow');
    const labels = [];
    list.sort((a, b) => b[0] - a[0]);
    for (const [d, r, dx, dy, dz] of list) {
      const f = r.ses.f;
      const sc = Math.sin(f.chi), cc = Math.cos(f.chi), sp = Math.sin(f.phi), cp = Math.cos(f.phi);
      const wing = [cc * cp, -sc * cp, -sp], fwd = [sc, cc, 0], up = [sp * cc, -sp * sc, cp];
      const P = (k1, k2, k3) => cam3(c, dx + k1 * fwd[0] + k2 * wing[0] + k3 * up[0], dy + k1 * fwd[1] + k2 * wing[1] + k3 * up[1], dz + k1 * fwd[2] + k2 * wing[2] + k3 * up[2]);
      const ok = (...q) => q.every((v) => v[0] >= NEAR);
      const poly = (pts) => {
        if (!ok(...pts)) return;
        ctx.beginPath();
        pts.forEach((v, j) => { const s = scr(v); j ? ctx.lineTo(s[0], s[1]) : ctx.moveTo(s[0], s[1]); });
        ctx.closePath(); ctx.fill(); ctx.stroke();
      };
      const s0 = scr(P(0, 0, 0));
      // drop line to the seat glider's height (on the horizon line)
      const lv = cam3(c, dx, dy, 0);
      if (Math.abs(dz) >= 1.5 && lv[0] >= NEAR) {
        const s1 = scr(lv);
        ctx.save();
        ctx.setLineDash([5, 5]);
        ctx.strokeStyle = 'rgba(255,255,255,.85)'; ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(s0[0], s0[1]); ctx.lineTo(s1[0], s1[1]); ctx.stroke();
        ctx.setLineDash([]);
        ctx.beginPath(); ctx.arc(s1[0], s1[1], 3, 0, TWO_PI); ctx.fillStyle = '#ffffff'; ctx.fill();
        ctx.restore();
      }
      // silhouette: tapered wing (15 m span), fuselage, tailplane and fin
      ctx.fillStyle = GHOST[r.i];
      ctx.strokeStyle = 'rgba(255,255,255,.9)';
      ctx.lineWidth = 1;
      ctx.lineJoin = 'round';
      poly([P(0.35, -7.5, 0), P(0.5, 0, 0), P(0.35, 7.5, 0), P(-0.15, 7.5, 0), P(-0.6, 0, 0), P(-0.15, -7.5, 0)]);
      poly([P(-4.6, -1.5, 0), P(-4.4, 1.5, 0), P(-5.0, 1.5, 0), P(-5.0, -1.5, 0)]);
      poly([P(-4.3, 0, 0), P(-5.0, 0, 1.3), P(-5.3, 0, 1.3), P(-5.2, 0, 0)]);
      if (ok(P(2, 0, 0), P(-5, 0, 0))) {
        const A = scr(P(2, 0, 0)), B = scr(P(-5, 0, 0));
        ctx.strokeStyle = GHOST[r.i];
        ctx.lineWidth = Math.max(2, FOC * 0.6 / d);
        ctx.lineCap = 'round';
        ctx.beginPath(); ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]); ctx.stroke();
      }
      // label: name, distance and height relative to you (drawn after every silhouette)
      if (s0[0] > -40 && s0[0] < LW + 40 && s0[1] > -40 && s0[1] < LH + 40) labels.push(() => {
        const [arrow, words] = relHeight(dz);
        const l1 = `${r.name} · ${fmt(Math.hypot(dx, dy))} m`, l2 = `${arrow} ${words}`;
        ctx.font = '700 15px Archivo, system-ui, sans-serif';
        const w = Math.max(ctx.measureText(l1).width, ctx.measureText(l2).width) + 16;
        const lx = Math.min(LW - w - 6, s0[0] + 14), ly = placeLabel(lx, Math.max(6, s0[1] - 52), w, 44);
        ctx.fillStyle = 'rgba(12,14,18,.62)';
        ctx.beginPath(); ctx.roundRect(lx, ly, w, 44, 6); ctx.fill();
        ctx.fillStyle = GHOST_LIGHT[r.i];
        ctx.fillRect(lx, ly, 4, 44);
        ctx.fillStyle = '#ffffff';
        ctx.fillText(l1, lx + 10, ly + 18);
        ctx.font = '600 14px Archivo, system-ui, sans-serif';
        ctx.fillStyle = dz >= 1.5 ? '#9be7a6' : dz <= -1.5 ? '#ffb3a1' : '#e8e8e8';
        ctx.fillText(l2, lx + 10, ly + 37);
      });
    }
    for (const a of away) edgeMarker(...a, 'label');
    for (const f of labels) f();
  }

  /* --------------------------------------- the cockpit: canopy, sides and a DG-style T panel */

  // T panel: a wide top bar for the flight instruments, a central stem for the flight computer
  const BAR = { x0: 120, x1: 1080, y0: 372, y1: 648, r: 64 };
  const STEM = { x0: 360, x1: 840, f: 46 };
  function tPath() {
    const { x0, x1, y0, y1, r } = BAR, f = STEM.f;
    ctx.beginPath();
    ctx.moveTo(x0 + r, y0);
    ctx.lineTo(x1 - r, y0); ctx.arcTo(x1, y0, x1, y0 + r, r);
    ctx.lineTo(x1, y1 - r); ctx.arcTo(x1, y1, x1 - r, y1, r);
    ctx.lineTo(STEM.x1 + f, y1); ctx.arcTo(STEM.x1, y1, STEM.x1, y1 + f, f);
    ctx.lineTo(STEM.x1, LH + 40); ctx.lineTo(STEM.x0, LH + 40);
    ctx.lineTo(STEM.x0, y1 + f); ctx.arcTo(STEM.x0, y1, STEM.x0 - f, y1, f);
    ctx.lineTo(x0 + r, y1); ctx.arcTo(x0, y1, x0, y1 - r, r);
    ctx.lineTo(x0, y0 + r); ctx.arcTo(x0, y0, x0 + r, y0, r);
    ctx.closePath();
  }
  // canopy rails run from the bottom corners up to the panel; outside them the landscape shows (as in a DG)
  const RAIL_L = [[-20, 940], [BAR.x0 + 34, BAR.y1 - 12]];
  const RAIL_R = [[LW + 20, 940], [BAR.x1 - 34, BAR.y1 - 12]];

  function drawShell() {
    ctx.save();
    // a faint reflection on the perspex
    let g = ctx.createLinearGradient(0, 0, LW * 0.55, LH * 0.6);
    g.addColorStop(0, 'rgba(255,255,255,.08)'); g.addColorStop(0.4, 'rgba(255,255,255,0)');
    ctx.fillStyle = g; ctx.fillRect(0, 0, LW, LH);

    // cockpit inside the rails: side walls and floor
    g = ctx.createLinearGradient(0, BAR.y1 - 20, 0, LH);
    g.addColorStop(0, '#2a2d32'); g.addColorStop(1, '#141619');
    ctx.fillStyle = g;
    ctx.beginPath();
    ctx.moveTo(...RAIL_L[0]); ctx.lineTo(...RAIL_L[1]); ctx.lineTo(...RAIL_R[1]); ctx.lineTo(...RAIL_R[0]);
    ctx.lineTo(LW + 20, LH + 10); ctx.lineTo(-20, LH + 10); ctx.closePath(); ctx.fill();
    // the pilot's legs either side of the stem
    for (const m of [1, -1]) {
      const X = (x) => (m > 0 ? x : LW - x);
      g = ctx.createLinearGradient(X(150), LH, X(330), 660);
      g.addColorStop(0, '#15171a'); g.addColorStop(1, '#2c3036');
      ctx.fillStyle = g;
      ctx.beginPath();
      ctx.moveTo(X(120), LH + 10);
      ctx.bezierCurveTo(X(150), 850, X(215), 735, X(292), 676);
      ctx.quadraticCurveTo(X(338), 646, X(STEM.x0 + 8), 690);
      ctx.lineTo(X(STEM.x0 + 8), LH + 10);
      ctx.closePath(); ctx.fill();
      ctx.strokeStyle = 'rgba(255,255,255,.06)'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(X(150), 900); ctx.bezierCurveTo(X(175), 820, X(230), 735, X(300), 682); ctx.stroke();
    }
    // padded canopy rails with their stitching
    for (const rl of [RAIL_L, RAIL_R]) {
      ctx.lineCap = 'round';
      ctx.strokeStyle = '#1b1d21'; ctx.lineWidth = 26;
      ctx.beginPath(); ctx.moveTo(...rl[0]); ctx.lineTo(...rl[1]); ctx.stroke();
      ctx.strokeStyle = '#3f444b'; ctx.lineWidth = 4;
      ctx.beginPath(); ctx.moveTo(rl[0][0], rl[0][1] - 10); ctx.lineTo(rl[1][0], rl[1][1] - 10); ctx.stroke();
      ctx.strokeStyle = 'rgba(176,52,52,.7)'; ctx.lineWidth = 1.5; ctx.setLineDash([5, 5]);
      ctx.beginPath(); ctx.moveTo(rl[0][0], rl[0][1] + 4); ctx.lineTo(rl[1][0], rl[1][1] + 4); ctx.stroke();
      ctx.setLineDash([]);
    }

    // the T panel: grey face inside a black padded coaming
    tPath(); ctx.fillStyle = '#33363b'; ctx.fill();
    ctx.save();
    tPath(); ctx.clip();
    g = ctx.createLinearGradient(0, BAR.y0, 0, LH);
    g.addColorStop(0, 'rgba(255,255,255,.05)'); g.addColorStop(1, 'rgba(0,0,0,.25)');
    ctx.fillStyle = g; ctx.fillRect(0, BAR.y0, LW, LH - BAR.y0);
    tPath(); ctx.strokeStyle = '#16171a'; ctx.lineWidth = 30; ctx.stroke();
    tPath(); ctx.strokeStyle = 'rgba(255,255,255,.07)'; ctx.lineWidth = 33; ctx.setLineDash([1, 4]); ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
    tPath(); ctx.strokeStyle = '#0a0b0c'; ctx.lineWidth = 2.5; ctx.stroke();
    ctx.restore();
  }

  /** Yaw string taped to the canopy (the model has no sideslip, so it streams straight back). */
  function yawString(t) {
    const x0 = CX, y0 = 64;
    ctx.save();
    ctx.fillStyle = 'rgba(235,235,235,.85)';
    ctx.fillRect(x0 - 7, y0 - 3, 14, 6);
    ctx.strokeStyle = '#d23b2b'; ctx.lineWidth = 3; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(x0, y0);
    for (let k = 1; k <= 8; k++) ctx.lineTo(x0 + 1.6 * Math.sin(t * 9 + k * 0.9) * k / 8, y0 - k * 6);
    ctx.stroke();
    ctx.restore();
  }

  /** Panel compass on top of the coaming: a card read from behind (as in a real one). */
  function compass(cx, y, chi) {
    ctx.save();
    ctx.fillStyle = '#121315';
    ctx.beginPath(); ctx.roundRect(cx - 62, y - 54, 124, 60, 8); ctx.fill();
    const wx0 = cx - 48, wy0 = y - 44, ww = 96, wh = 36;
    ctx.beginPath(); ctx.roundRect(wx0, wy0, ww, wh, 5); ctx.fillStyle = '#e9e3cf'; ctx.fill();
    ctx.clip();
    const hd = ((chi / DEG) % 360 + 360) % 360, k = 2.3;
    ctx.strokeStyle = '#1a1a1a'; ctx.fillStyle = '#1a1a1a';
    ctx.textAlign = 'center'; ctx.font = '700 15px Archivo, system-ui, sans-serif';
    for (let d = Math.floor((hd - 30) / 5) * 5; d <= hd + 30; d += 5) {
      const x = cx - (d - hd) * k;
      const dd = ((d % 360) + 360) % 360;
      ctx.lineWidth = dd % 10 ? 1 : 1.6;
      ctx.beginPath(); ctx.moveTo(x, wy0); ctx.lineTo(x, wy0 + (dd % 10 ? 5 : 9)); ctx.stroke();
      if (dd % 30 === 0) ctx.fillText({ 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[dd] || String(dd / 10), x, wy0 + 30);
    }
    ctx.restore();
    ctx.strokeStyle = '#e4002b'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(cx, y - 47); ctx.lineTo(cx, y - 5); ctx.stroke();
  }

  /* ------------------------------------------------------- instruments */

  function placard(x, y, text, size = 13) {
    ctx.font = `700 ${size}px Archivo, system-ui, sans-serif`;
    ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
    const w = ctx.measureText(text).width + 16;
    ctx.fillStyle = '#17191c';
    ctx.beginPath(); ctx.roundRect(x - w / 2, y - size - 3, w, size + 9, 4); ctx.fill();
    ctx.fillStyle = '#e9e9e9';
    ctx.fillText(text, x, y);
    ctx.textAlign = 'start';
  }

  function shortName(s, n) {
    s = s.replace(/\s*\(.*?\)\s*/g, ' ').trim();
    return s.length > n ? s.slice(0, n - 1) + '…' : s;
  }

  /** Instrument case: mounting screws, black bezel and the face. */
  function face(cx, cy, rad, colour) {
    const sd = (rad + 13) * 0.86;
    for (const [sx, sy] of [[-1, -1], [1, -1], [-1, 1], [1, 1]]) {
      ctx.fillStyle = '#17181b';
      ctx.beginPath(); ctx.arc(cx + sx * sd, cy + sy * sd, 6, 0, TWO_PI); ctx.fill();
      ctx.strokeStyle = '#5a5f66'; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(cx + sx * sd - 3.5, cy + sy * sd); ctx.lineTo(cx + sx * sd + 3.5, cy + sy * sd); ctx.stroke();
    }
    ctx.fillStyle = '#0b0c0e';
    ctx.beginPath(); ctx.arc(cx, cy, rad + 10, 0, TWO_PI); ctx.fill();
    ctx.strokeStyle = '#3e4249'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(cx, cy, rad + 10, 0, TWO_PI); ctx.stroke();
    ctx.fillStyle = colour;
    ctx.beginPath(); ctx.arc(cx, cy, rad, 0, TWO_PI); ctx.fill();
  }
  function glass(cx, cy, rad) {
    const g = ctx.createLinearGradient(cx - rad, cy - rad, cx + rad * 0.3, cy + rad * 0.3);
    g.addColorStop(0, 'rgba(255,255,255,.10)'); g.addColorStop(0.5, 'rgba(255,255,255,0)');
    ctx.fillStyle = g;
    ctx.beginPath(); ctx.arc(cx, cy, rad, 0, TWO_PI); ctx.fill();
  }
  function tick(cx, cy, rad, a, len, w) {
    ctx.lineWidth = w;
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(a) * rad, cy + Math.sin(a) * rad);
    ctx.lineTo(cx + Math.cos(a) * (rad - len), cy + Math.sin(a) * (rad - len));
    ctx.stroke();
  }
  function label(t, x, y, size, colour, weight = 700, style = '') {
    ctx.font = `${style} ${weight} ${Math.round(size)}px Archivo, system-ui, sans-serif`;
    ctx.fillStyle = colour;
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(t, x, y);
    ctx.textAlign = 'start'; ctx.textBaseline = 'alphabetic';
  }
  function needle(cx, cy, rad, a, colour, w = 5) {
    ctx.save();
    ctx.translate(cx, cy); ctx.rotate(a);
    ctx.fillStyle = colour;
    ctx.beginPath();
    ctx.moveTo(-rad * 0.2, -w / 2); ctx.lineTo(rad * 0.88, -w * 0.25); ctx.lineTo(rad * 0.93, 0); ctx.lineTo(rad * 0.88, w * 0.25); ctx.lineTo(-rad * 0.2, w / 2);
    ctx.closePath(); ctx.fill();
    ctx.fillStyle = '#1f2125';
    ctx.beginPath(); ctx.arc(0, 0, Math.max(5, rad * 0.07), 0, TWO_PI); ctx.fill();
    ctx.restore();
  }

  /**
   * The ideal vario's needle, laid over the cockpit vario on the same scale: a thin red needle with a
   * tip that reaches the scale, drawn on top so it stays visible when both needles agree. The angle
   * between the two needles is what the instrument (lag, delay, noise, compensation) adds.
   */
  function idealNeedle(cx, cy, rad, w, inner = -0.12) {
    ctx.save();
    ctx.translate(cx, cy); ctx.rotate(vAng(w));
    ctx.strokeStyle = 'rgba(255,59,59,.95)'; ctx.lineWidth = Math.max(2.2, rad * 0.022); ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(rad * inner, 0); ctx.lineTo(rad * 0.86, 0); ctx.stroke();
    ctx.fillStyle = '#ff3b3b'; ctx.strokeStyle = '#3a0000'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(rad * 0.8, -rad * 0.045); ctx.lineTo(rad * 0.99, 0); ctx.lineTo(rad * 0.8, rad * 0.045); ctx.closePath();
    ctx.fill(); ctx.stroke();
    if (inner < 0) {
      ctx.fillStyle = '#ff3b3b';
      ctx.beginPath(); ctx.arc(0, 0, Math.max(3, rad * 0.035), 0, TWO_PI); ctx.fill();
    }
    ctx.restore();
  }

  // vario scale: zero at 9 o'clock, climb clockwise over the top, +-5 m/s at +-165 deg
  const vAng = (v) => Math.PI + clamp(v, -5.3, 5.3) / 5 * 165 * DEG;

  /** Mechanical vane vario (Winter style): black face, white needle, up/down arrows, no digits. */
  function varioWinter(cx, cy, rad, w, o = {}) {
    layer(`vw:${cx}:${cy}:${rad}:${!!o.compact}:${o.brand || ''}`, cx - rad - 24, cy - rad - 24, 2 * rad + 48, 2 * rad + 48, () => varioWinterFace(cx, cy, rad, o));
    needle(cx, cy, rad, vAng(w), o.needle || '#ffffff', rad * 0.075);
    if (Number.isFinite(o.ideal)) idealNeedle(cx, cy, rad, o.ideal);
  }
  function varioWinterFace(cx, cy, rad, o) {
    face(cx, cy, rad, '#111214');
    ctx.strokeStyle = '#f0f0f0';
    for (let k = -25; k <= 25; k++) tick(cx, cy, rad - 3, vAng(k / 5), k % 5 ? rad * 0.06 : rad * 0.14, k % 5 ? 1.2 : 3);
    for (let k = -5; k <= 5; k++) {
      if (Math.abs(k) === 5) continue;
      const a = vAng(k);
      label(String(Math.abs(k)), cx + Math.cos(a) * rad * 0.7, cy + Math.sin(a) * rad * 0.7, rad * 0.17, '#f0f0f0');
    }
    if (!o.compact) {
      label('↑', cx - rad * 0.34, cy - rad * 0.3, rad * 0.22, '#f0f0f0');
      label('↓', cx - rad * 0.34, cy + rad * 0.3, rad * 0.22, '#f0f0f0');
      label('m/s', cx + rad * 0.3, cy - rad * 0.3, rad * 0.11, '#c9ccd1', 500);
      label(o.brand || 'winter', cx + rad * 0.3, cy + rad * 0.3, rad * 0.13, o.brandColour || '#f0f0f0', 700, 'italic');
    }
    glass(cx, cy, rad);
  }

  /** Electronic vario (LX / ILEC style): light scale ring, round LCD with the averager, a pointer on the ring. */
  function varioLX(cx, cy, rad, w, avg, ideal) {
    layer(`vlx:${cx}:${cy}:${rad}`, cx - rad - 24, cy - rad - 24, 2 * rad + 48, 2 * rad + 48, () => varioLXFace(cx, cy, rad));
    ctx.font = `700 ${Math.round(rad * 0.28)}px ui-monospace, Menlo, Consolas, monospace`;
    ctx.fillStyle = '#46c8ff'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(sgn(avg, 1), cx + rad * 0.04, cy + rad * 0.02);
    ctx.font = `500 ${Math.round(rad * 0.12)}px ui-monospace, Menlo, Consolas, monospace`;
    ctx.fillStyle = '#a7e6ff';
    ctx.fillText(`${sgn(w, 1)} m/s`, cx, cy + rad * 0.32);
    ctx.textAlign = 'start'; ctx.textBaseline = 'alphabetic';
    // the pointer runs round the ring, outside the LCD
    ctx.save();
    ctx.translate(cx, cy); ctx.rotate(vAng(w));
    ctx.fillStyle = '#ff6a00'; ctx.strokeStyle = '#3a1a00'; ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(rad * 0.62, -rad * 0.05); ctx.lineTo(rad * 0.97, -rad * 0.012); ctx.lineTo(rad * 0.97, rad * 0.012); ctx.lineTo(rad * 0.62, rad * 0.05);
    ctx.closePath(); ctx.fill(); ctx.stroke();
    ctx.restore();
    if (Number.isFinite(ideal)) idealNeedle(cx, cy, rad, ideal, 0.62);
  }
  function varioLXFace(cx, cy, rad) {
    face(cx, cy, rad, '#dcdcd6');
    ctx.strokeStyle = '#151515';
    for (let k = -25; k <= 25; k++) tick(cx, cy, rad - 3, vAng(k / 5), k % 5 ? rad * 0.06 : rad * 0.13, k % 5 ? 1.2 : 2.6);
    for (let k = -4; k <= 4; k++) {
      const a = vAng(k);
      label(String(Math.abs(k)), cx + Math.cos(a) * rad * 0.76, cy + Math.sin(a) * rad * 0.76, rad * 0.14, '#151515');
    }
    // round LCD
    ctx.fillStyle = '#0b171b';
    ctx.beginPath(); ctx.arc(cx, cy, rad * 0.6, 0, TWO_PI); ctx.fill();
    ctx.strokeStyle = '#7d8a8f'; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(cx, cy, rad * 0.6, 0, TWO_PI); ctx.stroke();
    label('AVG', cx - rad * 0.22, cy - rad * 0.24, rad * 0.11, '#46c8ff');
    glass(cx, cy, rad);
  }

  /** Airspeed indicator (Winter style): expanded low-speed scale, green / yellow arcs, red line, approach triangle. */
  const asiAng = (v) => (-150 + 315 * Math.pow(clamp((v - 40) / 240, -0.02, 1.03), 0.8) - 90) * DEG;
  function asiWinter(cx, cy, rad, kmh) {
    layer(`asi:${cx}:${cy}:${rad}`, cx - rad - 24, cy - rad - 24, 2 * rad + 48, 2 * rad + 48, () => asiFace(cx, cy, rad));
    needle(cx, cy, rad, asiAng(kmh), '#ffffff', rad * 0.07);
  }
  function asiFace(cx, cy, rad) {
    face(cx, cy, rad, '#111214');
    const ang = asiAng;
    const arc = (v0, v1, col, rr, wdt) => {
      ctx.strokeStyle = col; ctx.lineWidth = wdt;
      ctx.beginPath(); ctx.arc(cx, cy, rr, ang(v0), ang(v1)); ctx.stroke();
    };
    // illustrative limits for the model's 15 m glider (LS1-f class)
    arc(70, 180, '#2fae4f', rad - 7, 7);
    arc(180, 250, '#f2c230', rad - 7, 7);
    ctx.strokeStyle = '#e4002b'; tick(cx, cy, rad - 1, ang(250), rad * 0.18, 4);
    ctx.strokeStyle = '#f0f0f0';
    for (let v = 40; v <= 280; v += 10) tick(cx, cy, rad - 12, ang(v), [40, 60, 80, 100, 120, 150, 200, 250].includes(v) ? rad * 0.12 : rad * 0.06, [40, 60, 80, 100, 120, 150, 200, 250].includes(v) ? 2.6 : 1.2);
    for (const v of [40, 60, 80, 100, 120, 150, 200, 250]) {
      const a = ang(v);
      label(String(v), cx + Math.cos(a) * rad * 0.64, cy + Math.sin(a) * rad * 0.64, rad * 0.15, '#f0f0f0');
    }
    const a95 = ang(95);
    ctx.fillStyle = '#f2c230';
    ctx.beginPath();
    ctx.moveTo(cx + Math.cos(a95) * (rad - 15), cy + Math.sin(a95) * (rad - 15));
    ctx.lineTo(cx + Math.cos(a95 - 0.06) * (rad - 1), cy + Math.sin(a95 - 0.06) * (rad - 1));
    ctx.lineTo(cx + Math.cos(a95 + 0.06) * (rad - 1), cy + Math.sin(a95 + 0.06) * (rad - 1));
    ctx.closePath(); ctx.fill();
    label('winter', cx, cy - rad * 0.3, rad * 0.13, '#f0f0f0', 700, 'italic');
    label('km/h', cx + rad * 0.02, cy + rad * 0.34, rad * 0.12, '#c9ccd1', 500);
    glass(cx, cy, rad);
  }

  /** Two-pointer altimeter: long hand 1000 m per turn, short hand 10 km per turn, pressure window. */
  const altAng = (v) => (-90 + v * 360) * DEG;
  function altimeter(cx, cy, rad, alt) {
    layer(`alt:${cx}:${cy}:${rad}`, cx - rad - 24, cy - rad - 24, 2 * rad + 48, 2 * rad + 48, () => altFace(cx, cy, rad));
    // third hand (100 km per turn) with its triangle, short broad hand (10 km), long hand (1 km)
    ctx.save();
    ctx.translate(cx, cy); ctx.rotate(altAng(alt / 100000));
    ctx.strokeStyle = '#d8dbe0'; ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(rad * 0.84, 0); ctx.stroke();
    ctx.fillStyle = '#ffffff';
    ctx.beginPath(); ctx.moveTo(rad * 0.97, 0); ctx.lineTo(rad * 0.84, -rad * 0.06); ctx.lineTo(rad * 0.84, rad * 0.06); ctx.closePath(); ctx.fill();
    ctx.restore();
    needle(cx, cy, rad * 0.56, altAng(alt / 10000), '#e4e6ea', rad * 0.14);
    needle(cx, cy, rad, altAng((alt % 1000) / 1000), '#ffffff', rad * 0.06);
  }
  function altFace(cx, cy, rad) {
    face(cx, cy, rad, '#111214');
    const ang = altAng;
    ctx.strokeStyle = '#f0f0f0';
    for (let k = 0; k < 50; k++) tick(cx, cy, rad - 3, ang(k / 50), k % 5 ? rad * 0.06 : rad * 0.14, k % 5 ? 1.2 : 3);
    for (let k = 0; k < 10; k++) {
      const a = ang(k / 10);
      label(String(k), cx + Math.cos(a) * rad * 0.7, cy + Math.sin(a) * rad * 0.7, rad * 0.19, '#f0f0f0');
    }
    label('ALT', cx - rad * 0.3, cy - rad * 0.02, rad * 0.13, '#f0f0f0');
    label('winter', cx, cy - rad * 0.36, rad * 0.13, '#f0f0f0', 700, 'italic');
    label('m', cx - rad * 0.3, cy + rad * 0.16, rad * 0.1, '#c9ccd1', 500);
    // striped low-altitude flag, seen through its window below 3 km
    ctx.save();
    ctx.beginPath(); ctx.arc(cx, cy, rad * 0.5, 25 * DEG, 65 * DEG); ctx.arc(cx, cy, rad * 0.24, 65 * DEG, 25 * DEG, true); ctx.closePath();
    ctx.fillStyle = '#f0f0f0'; ctx.fill(); ctx.clip();
    ctx.strokeStyle = '#111214'; ctx.lineWidth = rad * 0.05;
    for (let k = -8; k <= 8; k++) { ctx.beginPath(); ctx.moveTo(cx + k * rad * 0.1, cy); ctx.lineTo(cx + k * rad * 0.1 + rad * 0.6, cy + rad * 0.6); ctx.stroke(); }
    ctx.restore();
    ctx.fillStyle = '#050505';
    ctx.fillRect(cx + rad * 0.18, cy - rad * 0.09, rad * 0.36, rad * 0.18);
    ctx.font = `500 ${Math.round(rad * 0.11)}px ui-monospace, Menlo, Consolas, monospace`;
    ctx.fillStyle = '#e8e8e8'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText('1013', cx + rad * 0.36, cy + rad * 0.005);
    ctx.textAlign = 'start'; ctx.textBaseline = 'alphabetic';
    glass(cx, cy, rad);
  }

  const isMechanical = (c) => /^winter/.test(c.varioId) || c.varioId === 'pneumatic';

  /* ---------------------------------------------------- flight computer */

  const SCREEN_PAL = { ink: '#151515', mute: '#4d5257', cols: ['#1d5fae', '#c4511b', '#00866b'], outline: '#ffffff', small: true };

  function flightComputer(x, y, w, h, r) {
    const f = r.ses.f, pl = r.ses.pl;
    ctx.save();
    ctx.fillStyle = '#0a0b0c';
    ctx.beginPath(); ctx.roundRect(x, y, w, h, 10); ctx.fill();
    ctx.strokeStyle = '#4a4f56'; ctx.lineWidth = 2; ctx.stroke();
    const sx = x + 8, sy = y + 8, sw = w - 16, sh = h - 16;
    ctx.beginPath(); ctx.rect(sx, sy, sw, sh); ctx.clip();
    // header: who flies and what the pilot is doing
    const rec = r.rec, n = rec.phi.length;
    const dphi = n > 5 ? (Math.abs(rec.phi[n - 1]) - Math.abs(rec.phi[n - 6])) / DEG : 0;
    const side = f.phi > 0.02 ? 'dcha' : f.phi < -0.02 ? 'izda' : '';
    let phase;
    if (pl.cruising) phase = `Recto: busca >${fmt(state.threshold, 1)} m/s`;
    else if (pl.hasSwitch) phase = `Giro ${side} · ${PHASE_ES[pl.swPhase]}`;
    else phase = `Giro a la ${side}`;
    const cue = pl.cruising ? '' : dphi > 0.4 ? 'CIERRA ▲' : dphi < -0.4 ? 'ABRE ▼' : 'mantiene';
    ctx.fillStyle = '#1e6f37'; ctx.fillRect(sx, sy, sw, 42);
    ctx.font = '700 14px Archivo, system-ui, sans-serif'; ctx.fillStyle = '#ffffff';
    let t1 = `${r.name} · ${techShort(r.c)}`;
    while (ctx.measureText(t1).width > sw - 12 && t1.length > 4) t1 = t1.slice(0, -2) + '…';
    ctx.fillText(t1, sx + 7, sy + 17);
    ctx.font = '500 13px Archivo, system-ui, sans-serif'; ctx.fillStyle = '#dff3e4';
    ctx.fillText(phase, sx + 7, sy + 35);
    if (cue) {
      ctx.font = '800 13px Archivo, system-ui, sans-serif';
      ctx.fillStyle = cue === 'CIERRA ▲' ? '#ffd27a' : cue === 'ABRE ▼' ? '#bfe0ff' : '#dff3e4';
      ctx.textAlign = 'right'; ctx.fillText(cue, sx + sw - 7, sy + 35); ctx.textAlign = 'start';
    }
    // moving map
    const my = sy + 42, mh = sh - 42 - 46;
    ctx.fillStyle = '#eef1e8'; ctx.fillRect(sx, my, sw, mh);
    ctx.save();
    ctx.translate(sx, my);
    ctx.beginPath(); ctx.rect(0, 0, sw, mh); ctx.clip();
    renderMap(ctx, sw, mh, SCREEN_PAL, mapState.spanS);
    const gs = Math.hypot(f.v * Math.sin(f.chi) + f.ux + sim.drift[0], f.v * Math.cos(f.chi) + f.uy + sim.drift[1]) * 3.6;
    ctx.font = '700 12px Archivo, system-ui, sans-serif';
    ctx.lineWidth = 3; ctx.strokeStyle = 'rgba(255,255,255,.85)'; ctx.fillStyle = '#151515';
    const ov = `${fmt(Math.abs(f.phi) / DEG)}° · GS ${fmt(gs)} km/h`;
    ctx.strokeText(ov, 6, 15); ctx.fillText(ov, 6, 15);
    ctx.restore();
    // data fields
    const dy = my + mh, cw = sw / 3;
    ctx.fillStyle = '#121416'; ctx.fillRect(sx, dy, sw, 46);
    const cells = [['ALT', `${fmt(ALT0 + f.h)} m`], ['ENERGÍA', `${sgn(energyGain(r))} m`], ['DESCENTR.', Number.isFinite(r.offset) ? `${fmt(r.offset)} m` : '—']];
    cells.forEach(([k, v], j) => {
      const cx = sx + cw * j;
      if (j) { ctx.strokeStyle = '#2c3035'; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(cx, dy + 4); ctx.lineTo(cx, dy + 42); ctx.stroke(); }
      ctx.font = '600 10px Archivo, system-ui, sans-serif'; ctx.fillStyle = '#9aa2aa';
      ctx.fillText(k, cx + 6, dy + 14);
      ctx.font = '700 17px ui-monospace, Menlo, Consolas, monospace'; ctx.fillStyle = '#ffffff';
      ctx.fillText(v, cx + 6, dy + 36);
    });
    ctx.restore();
  }

  function drawPanel() {
    const r = seatRun(), f = r.ses.f;
    compass(CX, BAR.y0 + 4, f.chi);
    asiWinter(270, 510, 104, f.v * 3.6);
    const ideal = state.idealNeedle ? f.w_te : NaN;
    if (isMechanical(r.c)) varioWinter(600, 508, 112, f.display, { ideal });
    else varioLX(600, 508, 112, f.display, average(r), ideal);
    altimeter(930, 510, 104, ALT0 + f.h);
    placard(600, 670, `VARIO: ${shortName(varioOf(r.c).label, 36).toUpperCase()}`, 12);
    flightComputer(STEM_SCREEN.x, STEM_SCREEN.y, STEM_SCREEN.w, STEM_SCREEN.h, r);
    audioSwitch(snd.on);
    toggleSwitch(SWITCH_IDEAL, state.idealNeedle, 'IDEAL', '#ff3b3b');
  }

  const STEM_SCREEN = { x: 435, y: 684, w: 330, h: 262 };
  // toggle switches on the panel (they can be clicked): AUDIO right of the flight computer, IDEAL
  // between the vario and the altimeter (lays the ideal vario's needle over the cockpit vario)
  const SWITCH = { cx: 803, cy: 772, w: 40, h: 96 };
  const SWITCH_IDEAL = { cx: 766, cy: 578, w: 30, h: 70 };
  function toggleSwitch(sw, on, title, led) {
    const { cx, cy, w, h } = sw, k = h / 96;
    label(title, cx, cy - h / 2 - 12, 11, '#e9e9e9', 700);
    ctx.fillStyle = '#17191c';
    ctx.beginPath(); ctx.roundRect(cx - w / 2, cy - h / 2, w, h, 6); ctx.fill();
    ctx.strokeStyle = '#4a4f56'; ctx.lineWidth = 1.5; ctx.stroke();
    label('ON', cx, cy - h / 2 + 12 * k + 1, 10 * Math.max(0.85, k), on ? led : '#9aa2aa', 700);
    label('OFF', cx, cy + h / 2 - 11 * k - 1, 10 * Math.max(0.85, k), on ? '#9aa2aa' : '#e9e9e9', 700);
    // nut and lever
    ctx.fillStyle = '#9ea3aa';
    ctx.beginPath(); ctx.arc(cx, cy, 10 * k + 1, 0, TWO_PI); ctx.fill();
    ctx.fillStyle = '#5e636a';
    ctx.beginPath(); ctx.arc(cx, cy, 6 * k + 0.5, 0, TWO_PI); ctx.fill();
    const tipY = on ? cy - 27 * k : cy + 27 * k;
    const g = ctx.createLinearGradient(cx - 4, 0, cx + 4, 0);
    g.addColorStop(0, '#f3f4f6'); g.addColorStop(1, '#8d9299');
    ctx.strokeStyle = g; ctx.lineWidth = 6 * k + 1; ctx.lineCap = 'round';
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx, tipY); ctx.stroke();
    ctx.fillStyle = '#e8e9ec';
    ctx.beginPath(); ctx.arc(cx, tipY, 5.5 * k + 0.8, 0, TWO_PI); ctx.fill();
    ctx.fillStyle = on ? led : '#33363b';
    ctx.beginPath(); ctx.arc(cx, cy + h / 2 + 14 * k + 2, 5 * k + 0.5, 0, TWO_PI); ctx.fill();
    ctx.strokeStyle = '#0b0c0d'; ctx.lineWidth = 1.5; ctx.stroke();
  }
  function audioSwitch(on) { toggleSwitch(SWITCH, on, 'AUDIO', '#5dff7a'); }
  const hitSwitch = (sw, x, y) => Math.abs(x - sw.cx) < sw.w / 2 + 8 && Math.abs(y - sw.cy) < sw.h / 2 + 24;
  const onSwitch = (x, y) => hitSwitch(SWITCH, x, y) || hitSwitch(SWITCH_IDEAL, x, y);

  function drawEnd() {
    const res = sim.runs.map((r) => [r, energyGain(r)]);
    ctx.save();
    ctx.fillStyle = 'rgba(10,12,14,.8)';
    ctx.beginPath(); ctx.roundRect(CX - 310, 56, 620, 92 + 28 * res.length, 12); ctx.fill();
    ctx.fillStyle = '#ffffff';
    ctx.textAlign = 'center';
    ctx.font = '800 24px Archivo, system-ui, sans-serif';
    ctx.fillText(`Fin: ${fmt(state.duration)} s`, CX, 94);
    ctx.font = '500 17px Archivo, system-ui, sans-serif';
    res.forEach(([r, e], k) => {
      ctx.fillStyle = GHOST_LIGHT[r.i];
      ctx.fillText(`${r.name}: ${sgn(e)} m de energía · ${shortName(varioOf(r.c).label, 28)} · ${techShort(r.c)}`, CX, 126 + 28 * k);
    });
    ctx.fillStyle = '#d7dadf';
    ctx.font = '500 15px Archivo, system-ui, sans-serif';
    ctx.fillText(`Círculo centrado desde el principio: ${sgn(sim.refClimb * state.duration)} m`, CX, 126 + 28 * res.length + 6);
    ctx.restore();
  }
  const GHOST_LIGHT = ['#8cc0ff', '#ffab80', '#6fe3c4'];

  function drawCockpit() {
    const s = fitCanvas(cv, LW, LH);
    ctx.setTransform(s, 0, 0, s, 0, 0);
    const c = camera();
    pixelScale = s;
    drawOutside(c);
    yawString(performance.now() / 1000);
    layer('shell', 0, 0, LW, LH, drawShell);
    drawPanel();
    if (sim.done) drawEnd();
  }

  /** The ideal vario: a simulation reference, outside the cockpit. */
  const iv = $('ideal');
  function drawIdeal() {
    const S = 160;
    const s = fitCanvas(iv, S, S);
    const main = ctx, ps = pixelScale;
    ctx = iv.getContext('2d');
    pixelScale = s;
    ctx.setTransform(s, 0, 0, s, 0, 0);
    ctx.clearRect(0, 0, S, S);
    varioWinter(S / 2, S / 2, 66, seatRun().ses.f.w_te, { needle: '#ff3b3b', brand: 'ideal', brandColour: '#ff8a8a' });
    ctx = main; pixelScale = ps;
  }

  /* --------------------------------------------------------------- the map */

  const mv = $('map');
  const mctx = mv.getContext('2d');
  const mapState = { span: 200, spanS: 200, rasterAt: -1e9 };
  function initialSpan() {
    const e = CAT.entryFor(state);
    return clamp(e ? Math.hypot(e.lead_m, e.miss_m) * 1.12 : state.d0 + 160, 150, 700);
  }

  function liftRaster(span) {
    const n = 128, th = sim.th;
    const c = document.createElement('canvas');
    c.width = c.height = n;
    const x2 = c.getContext('2d');
    const img = x2.createImageData(n, n);
    const wf = sim.runs[0].ses.f.windFrom;
    for (let j = 0; j < n; j++) {
      for (let i = 0; i < n; i++) {
        const x = th.centre_m[0] + ((i + 0.5) / n * 2 - 1) * span;
        const y = th.centre_m[1] - ((j + 0.5) / n * 2 - 1) * span;
        const w = PHYS.thermalW(th, x, y, sim.t, wf);
        const k = 4 * (j * n + i);
        if (w >= 0) { img.data[k] = 228; img.data[k + 1] = 0; img.data[k + 2] = 43; img.data[k + 3] = Math.min(150, 32 * w); }
        else { img.data[k] = 47; img.data[k + 1] = 111; img.data[k + 2] = 208; img.data[k + 3] = Math.min(110, -55 * w); }
      }
    }
    x2.putImageData(img, 0, 0);
    return { c, span, t: sim.t };
  }

  /** Map scale follows the gliders, so the core stays readable once they circle; the lift raster follows the scale. */
  function updateMapScale(realDt) {
    let far = 0;
    for (const r of sim.runs) far = Math.max(far, Math.hypot(r.ses.f.x - sim.th.centre_m[0], r.ses.f.y - sim.th.centre_m[1]));
    const want = clamp(far * 1.3, 140, 700);
    mapState.span += (want - mapState.span) * Math.min(1, realDt / 1.2);
    const fs = seatRun().ses.f;
    const wantS = clamp(Math.hypot(fs.x - sim.th.centre_m[0], fs.y - sim.th.centre_m[1]) * 1.35, 110, 700);
    mapState.spanS += (wantS - mapState.spanS) * Math.min(1, realDt / 1.2);
    const span = mapState.span;
    const now = performance.now();
    const rs = sim.raster;
    const need = Math.max(span * 1.6, mapState.spanS * 2.3);
    if (!rs || (Math.abs(rs.span - need) / rs.span > 0.12 && now - mapState.rasterAt > 250) ||
        (state.shape === 'evolving' && sim.t - rs.t > 2 && now - mapState.rasterAt > 250)) {
      sim.raster = liftRaster(Math.max(span * 1.6, mapState.spanS * 2.3));
      mapState.rasterAt = now;
    }
  }

  /** Lift, core, tracks and gliders in a W x H box (thermal frame, north up), with the given palette. */
  /**
   * A glider seen from above, nose along heading chi (east = sin chi, north = cos chi); h = half span in
   * px. Proportions of a 15 m glider: length about 0.45 of the span, slender wing, small tailplane.
   */
  function glyphGlider(g, x, y, chi, h, fill, outline) {
    g.save();
    g.translate(x, y);
    g.rotate(chi);
    g.beginPath();
    g.moveTo(0, -0.44 * h);                                   // nose
    g.quadraticCurveTo(0.075 * h, -0.42 * h, 0.075 * h, -0.2 * h);
    g.lineTo(0.14 * h, -0.2 * h); g.lineTo(h, -0.12 * h); g.lineTo(h, -0.02 * h); g.lineTo(0.14 * h, 0.02 * h);  // right wing
    g.lineTo(0.06 * h, 0.02 * h); g.lineTo(0.03 * h, 0.34 * h);
    g.lineTo(0.2 * h, 0.35 * h); g.lineTo(0.2 * h, 0.44 * h); g.lineTo(-0.2 * h, 0.44 * h); g.lineTo(-0.2 * h, 0.35 * h);  // tailplane
    g.lineTo(-0.03 * h, 0.34 * h); g.lineTo(-0.06 * h, 0.02 * h);
    g.lineTo(-0.14 * h, 0.02 * h); g.lineTo(-h, -0.02 * h); g.lineTo(-h, -0.12 * h); g.lineTo(-0.14 * h, -0.2 * h);  // left wing
    g.lineTo(-0.075 * h, -0.2 * h);
    g.quadraticCurveTo(-0.075 * h, -0.42 * h, 0, -0.44 * h);
    g.closePath();
    g.lineJoin = 'round';
    g.lineWidth = 2.5; g.strokeStyle = outline; g.stroke();
    g.fillStyle = fill; g.fill();
    g.restore();
  }

  /** Map label with a halo, moved to a free corner around (x, y) when it would cover another one. */
  function mapLabel(g, text, x, y, pal, taken) {
    const w = g.measureText(text).width, hgt = pal.small ? 11 : 12;
    const tries = [[9, -7], [9, hgt + 9], [-9 - w, -7], [-9 - w, hgt + 9], [9, -11 - hgt], [-9 - w, -11 - hgt],
      [9, 2 * hgt + 13], [-9 - w, 2 * hgt + 13], [-w / 2, -14], [-w / 2, 2 * hgt + 6]];
    let pos = tries[0], best = Infinity;
    for (const t of tries) {
      const bx = x + t[0], by = y + t[1] - hgt;
      let a = 0;
      for (const b of taken) a += Math.max(0, Math.min(bx + w, b[0] + b[2]) - Math.max(bx, b[0])) * Math.max(0, Math.min(by + hgt, b[1] + b[3]) - Math.max(by, b[1]));
      if (a < best) { best = a; pos = t; }
      if (a === 0) break;
    }
    taken.push([x + pos[0], y + pos[1] - hgt, w, hgt]);
    g.lineWidth = 3; g.strokeStyle = pal.outline; g.lineJoin = 'round';
    g.strokeText(text, x + pos[0], y + pos[1]);
    g.fillStyle = pal.ink;
    g.fillText(text, x + pos[0], y + pos[1]);
  }

  function renderMap(g, W, H, pal, span) {
    const kk = (Math.min(W, H) / 2 - 8) / span;
    const ox = W / 2, oy = H / 2;
    const P = (x, y) => [ox + x * kk, oy - y * kk];
    const r0 = sim.raster;
    g.imageSmoothingEnabled = true;
    const half = r0.span * kk;
    g.drawImage(r0.c, ox - half, oy - half, 2 * half, 2 * half);

    // centred circle and, with wind, the edge of the column the air goes round
    g.setLineDash([2, 4]);
    g.strokeStyle = pal.mute; g.lineWidth = 1;
    g.beginPath(); g.arc(ox, oy, sim.R * kk, 0, TWO_PI); g.stroke();
    if (sim.U > 0) {
      g.setLineDash([1, 3]);
      g.beginPath(); g.arc(ox, oy, 2 * sim.th.core_sigma_m * kk, 0, TWO_PI); g.stroke();
    }
    g.setLineDash([]);

    const ground = state.frame === 'ground';
    const seat = seatRun();
    for (const r of sim.runs) {
      const rec = r.rec, n = rec.x.length;
      const pt = (j) => P(rec.x[j] + (ground ? sim.drift[0] * (rec.t[j] - sim.t) : 0), rec.y[j] + (ground ? sim.drift[1] * (rec.t[j] - sim.t) : 0));
      const split = Math.max(0, n - sim.turnN);
      g.strokeStyle = pal.cols[r.i];
      g.lineJoin = 'round'; g.lineCap = 'round';
      g.globalAlpha = 0.32; g.lineWidth = 1.2;
      g.beginPath();
      for (let j = 0; j <= split && j < n; j++) { const [x, y] = pt(j); j ? g.lineTo(x, y) : g.moveTo(x, y); }
      g.stroke();
      g.globalAlpha = 1; g.lineWidth = r === seat ? 2.8 : 2;
      g.beginPath();
      for (let j = split; j < n; j++) { const [x, y] = pt(j); j > split ? g.lineTo(x, y) : g.moveTo(x, y); }
      g.stroke();
    }
    // core and the seat glider's mean circle centre
    g.fillStyle = pal.ink;
    g.beginPath(); g.arc(ox, oy, pal.small ? 3.5 : 4, 0, TWO_PI); g.fill();
    if (seat.cMean && !ground) {
      const [x, y] = P(seat.cMean[0], seat.cMean[1]);
      g.strokeStyle = pal.ink; g.lineWidth = 2;
      g.beginPath(); g.arc(x, y, 4.5, 0, TWO_PI); g.stroke();
    }
    // gliders: the seat glider as a glider seen from above, the others as arrows labelled with their
    // height relative to it (▲ higher, ▼ lower, = level within 1.5 m)
    const taken = [];
    const seatF = seat.ses.f;
    const [sx, sy] = P(seatF.x - sim.th.centre_m[0], seatF.y - sim.th.centre_m[1]);
    const hs = pal.small ? 15 : 19;
    g.font = `700 ${pal.small ? 11 : 12}px Archivo, system-ui, sans-serif`;
    for (const r of sim.runs) {
      if (r === seat) continue;
      const f = r.ses.f;
      const [x, y] = P(f.x - sim.th.centre_m[0], f.y - sim.th.centre_m[1]);
      const sc = Math.sin(f.chi), cc = Math.cos(f.chi);
      const L = 8 * (pal.small ? 0.85 : 1);
      g.fillStyle = pal.cols[r.i];
      g.strokeStyle = pal.outline;
      g.lineWidth = 1.5;
      g.beginPath();
      g.moveTo(x + sc * L, y - cc * L);
      g.lineTo(x - sc * L * 0.6 + cc * L * 0.55, y + cc * L * 0.6 + sc * L * 0.55);
      g.lineTo(x - sc * L * 0.6 - cc * L * 0.55, y + cc * L * 0.6 - sc * L * 0.55);
      g.closePath(); g.fill(); g.stroke();
      taken.push([x - L, y - L, 2 * L, 2 * L]);
    }
    glyphGlider(g, sx, sy, seatF.chi, hs, pal.cols[seat.i], pal.outline);
    mapLabel(g, seat.name, sx + hs * 0.55, sy + hs * 0.75, pal, taken);
    taken.push([sx - hs, sy - 0.45 * hs, 2 * hs, 0.9 * hs]);
    for (const r of sim.runs) {
      if (r === seat) continue;
      const f = r.ses.f;
      const [x, y] = P(f.x - sim.th.centre_m[0], f.y - sim.th.centre_m[1]);
      const dz = f.h - seatF.h;
      mapLabel(g, `${r.name} ${Math.abs(dz) < 1.5 ? '=' : (dz > 0 ? '▲' : '▼') + fmt(Math.abs(dz))}`, x, y, pal, taken);
    }
    // scale, north and wind
    const nice = [20, 50, 100, 200, 500].find((m) => m * kk > Math.min(W, H) * 0.16) || 500;
    g.strokeStyle = pal.ink; g.lineWidth = 2;
    g.beginPath(); g.moveTo(10, H - 10); g.lineTo(10 + nice * kk, H - 10); g.stroke();
    g.font = `500 ${pal.small ? 11 : 12}px Archivo, system-ui, sans-serif`;
    g.fillStyle = pal.mute;
    g.fillText(`${nice} m`, 10, H - 16);
    g.textAlign = 'right';
    g.fillText('N ↑', W - 8, pal.small ? 14 : 18);
    g.textAlign = 'start';
    if (sim.U > 0) {
      const ax = pal.small ? W - 26 : 34, ay = pal.small ? H - 30 : 40, L = pal.small ? 13 : 18;
      const wx = sim.W.wx, wy = sim.W.wy;
      g.strokeStyle = pal.ink; g.fillStyle = pal.ink; g.lineWidth = 2;
      g.beginPath(); g.moveTo(ax - wx * L, ay + wy * L); g.lineTo(ax + wx * L, ay - wy * L); g.stroke();
      const hx = ax + wx * L, hy = ay - wy * L;
      g.beginPath();
      g.moveTo(hx + wx * 6, hy - wy * 6);
      g.lineTo(hx - wx * 2 + wy * 5, hy + wy * 2 + wx * 5);
      g.lineTo(hx - wx * 2 - wy * 5, hy + wy * 2 - wx * 5);
      g.closePath(); g.fill();
      g.fillStyle = pal.mute;
      if (pal.small) {
        g.textAlign = 'right';
        g.fillText(`${fmt(sim.U)} m/s`, W - 8, H - 8);
        g.textAlign = 'start';
      } else {
        g.fillText(`viento ${fmt(sim.U)} m/s`, 8, 76);
        g.fillText(`térmica ${fmt(Math.hypot(sim.drift[0], sim.drift[1]), 1)} m/s`, 8, 92);
      }
    }
  }

  function drawMap() {
    const S = mv.clientWidth || 360;
    const k0 = fitCanvas(mv, S, S);
    mctx.setTransform(k0, 0, 0, k0, 0, 0);
    mctx.clearRect(0, 0, S, S);
    renderMap(mctx, S, S, { ink: COLORS.ink, mute: COLORS.mute, cols: COLORS, outline: COLORS.ink === 'rgb(17, 17, 17)' ? '#ffffff' : '#0e0e0e', small: false }, mapState.span);
  }


  /* ----------------------------------------------------------- the sound */

  const snd = { on: false, ctx: null, osc: null, gain: null, phase: 0 };
  function toggleSound() {
    if (!snd.ctx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (!AC) { $('sound').textContent = 'Sin sonido en este navegador'; $('sound').disabled = true; return; }
      snd.ctx = new AC();
      snd.osc = snd.ctx.createOscillator();
      snd.osc.type = 'triangle';
      const lp = snd.ctx.createBiquadFilter();
      lp.type = 'lowpass'; lp.frequency.value = 2400;
      snd.gain = snd.ctx.createGain();
      snd.gain.gain.value = 0;
      snd.osc.connect(lp); lp.connect(snd.gain); snd.gain.connect(snd.ctx.destination);
      snd.osc.start();
    }
    snd.on = !snd.on;
    if (snd.on && snd.ctx.state === 'suspended') snd.ctx.resume();
    $('sound').setAttribute('aria-pressed', String(snd.on));
    $('sound').textContent = snd.on ? 'Sonido activado' : 'Activar sonido';
  }
  /** Classic electronic-vario audio: beeps rising in pitch and rate with climb, a low tone in strong sink. */
  function soundUpdate(realDt) {
    if (!snd.ctx) return;
    const now = snd.ctx.currentTime;
    let g = 0, fr = 600;
    if (snd.on && playing && !sim.done) {
      const f = seatRun().ses.f;
      const w = state.soundSrc === 'ideal' ? f.w_te : f.display;
      if (w > 0.2) {
        const rate = Math.min(7, 1.5 + 0.9 * w);
        snd.phase = (snd.phase + realDt * rate) % 1;
        g = snd.phase < 0.5 ? 0.13 : 0;
        fr = Math.min(1600, 640 + 120 * w);
      } else if (w < -1.5) {
        g = 0.06; fr = Math.max(200, 420 + 45 * w); snd.phase = 0;
      } else snd.phase = 0;
    }
    snd.osc.frequency.setTargetAtTime(fr, now, 0.012);
    snd.gain.gain.setTargetAtTime(g, now, 0.006);
  }

  /* --------------------------------------------------------- the readouts */

  let roAt = 0;
  function updateReadouts(force) {
    const now = performance.now();
    if (!force && now - roAt < 250) return;
    roAt = now;
    const seat = seatRun();
    let html = '';
    for (const r of sim.runs) {
      const pl = r.ses.pl;
      const turn = Number.isFinite(pl.tEntry) ? `${fmt(pl.tEntry)} s` : (pl.cruising ? 'aún no' : 'desde el inicio');
      html += `<div class="ro${r === seat ? ' seat' : ''}">
        <div class="hd"><i class="sw" style="background:${COLORS[r.i]}"></i>${r.name}${r === seat ? ' · en cabina' : ''}</div>
        <div class="lab">${esc(r.label)}</div>
        <div class="vals">
          <span>Energía<b>${sgn(energyGain(r))} m</b></span>
          <span>Descentrado<b>${Number.isFinite(r.offset) ? fmt(r.offset) + ' m' : '—'}</b></span>
          <span>Gira a los<b>${state.start === 'circling' ? '—' : turn}</b></span>
          <span>Centra (&lt;20 m)<b>${Number.isFinite(r.tCentred) ? fmt(r.tCentred) + ' s' : '—'}</b></span>
        </div>
      </div>`;
    }
    html += `<p class="ro ref">Círculo centrado desde el principio (${fmt(state.bank)}°): ${sgn(sim.refClimb * sim.t)} m a los ${fmt(sim.t)} s${CAT.isRealistic(state) ? ' (el mejor círculo, que no se ve afectado por el retraso)' : ''}.</p>`;
    $('readouts').innerHTML = html;
    $('clock').textContent = `${fmt(sim.t)} / ${fmt(state.duration)} s`;
    const fs = seat.ses.f;
    $('ideal-val').textContent = `${sgn(fs.w_te, 1)} m/s`;
    $('cockpit-val').textContent = `${sgn(fs.display, 1)} m/s`;
    $('cockpit-name').textContent = shortName(varioOf(seat.c).label, 30);
    $('map-note').textContent = state.frame === 'ground'
      ? 'Centrado en la térmica; norte arriba. Trazas sobre el suelo: la térmica se las lleva el viento.'
      : 'Centrado en la térmica; norte arriba. Rojo: ascendencia; azul: descendencia. Punteado: círculo centrado.';
  }

  /* ---------------------------------------------------------- the clock */

  let playing = !reduceMotion;
  let lastTs = null;
  function setPlaying(p) {
    playing = p;
    $('play').textContent = sim.done ? 'Repetir' : playing ? 'Pausa' : 'Seguir';
  }
  function finish() {
    sim.done = true;
    setPlaying(false);
  }
  function frame(ts) {
    const realDt = lastTs === null ? 0 : Math.min(0.1, (ts - lastTs) / 1000);
    lastTs = ts;
    if (playing && !sim.done) {
      sim.target = Math.min(state.duration, sim.target + realDt * state.speed);
      let guard = 0;
      while (!sim.done && sim.t + DT / 2 < sim.target && guard++ < 2000) stepAll();
    }
    updateMapScale(realDt);
    drawCockpit();
    drawIdeal();
    drawMap();
    updateReadouts(false);
    soundUpdate(realDt);
    requestAnimationFrame(frame);
  }
  function restart() {
    build();
    setPlaying(true);
  }

  /* ------------------------------------------------------------ controls */

  const opt = (list, sel) => list.map((o) => `<option value="${o.id}"${o.id === sel ? ' selected' : ''}>${o.label}</option>`).join('');
  const optVario = (sel) => `<optgroup label="Instrumentos reales (datos publicados)">${opt(VARIOS.filter((v) => v.real), sel)}</optgroup>` +
    `<optgroup label="Arquetipos ilustrativos">${opt(VARIOS.filter((v) => !v.real), sel)}</optgroup>`;
  const esc = (t) => String(t).replace(/[&<>"]/g, (ch) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[ch]));
  function sourceNote(c) {
    const v = varioOf(c);
    if (!v.real) return '';
    const src = (PARAMS.vario[v.id].sources || []).map((s, k) => `<a href="${esc(s.url)}" target="_blank" rel="noopener">fuente${k ? ' ' + (k + 1) : ''}</a>`).join(' · ');
    return `<p class="note src">${v.es} ${src}</p>`;
  }

  function renderScenario() {
    $('g-thermal').innerHTML = opt(THERMALS, state.thermal);
    $('g-turb').innerHTML = opt(TURBS, state.turbulence);
    $('g-shape').value = state.shape;
    $('g-shapeseed').value = state.shapeSeed;
    $('g-shapeseed').disabled = state.shape === 'round';
    $('g-wind').value = state.wind;
    $('g-drift').value = state.drift;
    $('g-winddir').value = state.windDir;
    $('g-drift').disabled = $('g-winddir').disabled = !state.wind;
    $('g-start').value = state.start;
    $('g-bank').value = state.bank;
    $('g-dur').value = state.duration;
    $('g-speed').value = state.speedLaw;
    $('g-svband').value = String(state.svBand);
    $('g-seed').value = state.seed;
    $('g-same').checked = state.samePilot;
    $('speed').value = String(state.speed);
    $('frame').value = state.frame;
    $('aid').checked = state.aid;
    $('ideal-needle').checked = state.idealNeedle !== false;
    $('ghosts').checked = state.ghosts;
    $('sound-src').value = state.soundSrc;
  }

  function renderCards() {
    $('cards').innerHTML = state.configs.map((c, i) => {
      const p = pc(c);
      const lockP = state.samePilot && i > 0;
      return `<fieldset class="card${i > 0 && !c.on ? ' off' : ''}" data-i="${i}">
        <legend><i class="sw" style="background:${COLORS[i]}"></i>${NAMES[i]}${i > 0 ? `<label class="on"><input type="checkbox" id="on${i}"${c.on ? ' checked' : ''} /> volar</label>` : ''}</legend>
        <div class="body grid">
          <label>Variómetro<select id="v${i}">${optVario(c.varioId)}</select></label>
          ${sourceNote(c)}
          <label>Técnica de centrado<select id="t${i}"${lockP ? ' disabled' : ''}>${opt(TECHS, p.techId)}</select></label>
          <label class="check"><input type="checkbox" id="f${i}"${p.feel ? ' checked' : ''}${lockP ? ' disabled' : ''} /> Usa también el asiento</label>
          ${lockP ? '<p class="note">Mismo piloto que A.</p>' : ''}
        </div>
      </fieldset>`;
    }).join('');
  }

  function renderSeatSelect() {
    const sel = $('seat');
    sel.innerHTML = sim.runs.map((r) => `<option value="${r.i}"${r.i === state.seat ? ' selected' : ''}>${r.name} · ${esc(shortName(varioOf(r.c).label, 26))}</option>`).join('');
  }

  const clampNum = (v, lo, hi, d) => { const x = parseFloat(v); return Number.isFinite(x) ? clamp(x, lo, hi) : d; };

  function onChange(ev) {
    const el = ev.target, id = el.id;
    let m;
    if (id === 'g-thermal') state.thermal = el.value;
    else if (id === 'g-turb') state.turbulence = el.value;
    else if (id === 'g-shape') state.shape = el.value;
    else if (id === 'g-shapeseed') state.shapeSeed = Math.round(clampNum(el.value, 1, 6, 1));
    else if (id === 'g-wind') state.wind = clampNum(el.value, 0, 15, 0);
    else if (id === 'g-drift') state.drift = clampNum(el.value, 0, 1, 0.5);
    else if (id === 'g-winddir') state.windDir = el.value;
    else if (id === 'g-start') state.start = el.value;
    else if (id === 'g-bank') state.bank = clampNum(el.value, 30, 55, 45);
    else if (id === 'g-dur') state.duration = clampNum(el.value, 30, 600, 180);
    else if (id === 'g-speed') state.speedLaw = el.value;
    else if (id === 'g-svband') state.svBand = clampNum(el.value, 0, 20, 5);
    else if (id === 'g-seed') state.seed = Math.round(clampNum(el.value, 1, 12, 1));
    else if (id === 'g-same') state.samePilot = el.checked;
    else if ((m = id.match(/^on(\d)$/))) state.configs[+m[1]].on = el.checked;
    else if ((m = id.match(/^v(\d)$/))) state.configs[+m[1]].varioId = el.value;
    else if ((m = id.match(/^t(\d)$/))) state.configs[+m[1]].techId = el.value;
    else if ((m = id.match(/^f(\d)$/))) state.configs[+m[1]].feel = el.checked;
    else return;
    renderScenario();
    if (/^(on\d|v\d|t\d|f\d|g-same)$/.test(id)) { renderCards(); document.getElementById(id)?.focus(); }
    save();
    restart();
  }

  /** The IDEAL switch and its checkbox: lay the ideal vario's needle over the cockpit vario. */
  function setIdealNeedle(on) {
    state.idealNeedle = !!on;
    $('ideal-needle').checked = state.idealNeedle;
    save();
  }

  function save() {
    try { window.claude?.hot?.snapshot?.(() => state); } catch (e) { /* no host */ }
  }

  function start(saved) {
    state = saved && saved.configs && saved.configs.length === 3 ? Object.assign(defaults(), saved) : defaults();
    readColors();
    renderScenario();
    renderCards();
    document.querySelector('.cockpit-controls').addEventListener('change', onChange);
    $('play').addEventListener('click', () => {
      if (sim.done) restart();
      else setPlaying(!playing);
    });
    $('restart').addEventListener('click', restart);
    $('speed').addEventListener('change', (ev) => { state.speed = +ev.target.value; save(); });
    $('seat').addEventListener('change', (ev) => { state.seat = +ev.target.value; save(); updateReadouts(true); });
    $('frame').addEventListener('change', (ev) => { state.frame = ev.target.value; save(); updateReadouts(true); });
    $('aid').addEventListener('change', (ev) => { state.aid = ev.target.checked; save(); });
    $('ideal-needle').addEventListener('change', (ev) => setIdealNeedle(ev.target.checked));
    $('ghosts').addEventListener('change', (ev) => { state.ghosts = ev.target.checked; save(); });
    $('sound').addEventListener('click', toggleSound);
    const logical = (ev) => { const b = cv.getBoundingClientRect(); return [(ev.clientX - b.left) / b.width * LW, (ev.clientY - b.top) / b.height * LH]; };
    cv.addEventListener('click', (ev) => {
      const [x, y] = logical(ev);
      if (hitSwitch(SWITCH, x, y)) toggleSound();
      else if (hitSwitch(SWITCH_IDEAL, x, y)) setIdealNeedle(!state.idealNeedle);
    });
    cv.addEventListener('mousemove', (ev) => { cv.style.cursor = onSwitch(...logical(ev)) ? 'pointer' : ''; });
    $('sound-src').addEventListener('change', (ev) => { state.soundSrc = ev.target.value; save(); });
    window.matchMedia?.('(prefers-color-scheme: dark)').addEventListener?.('change', () => { readColors(); renderCards(); });
    build();
    setPlaying(playing);
    save();
    requestAnimationFrame(frame);
    // for tests and for jumping ahead: advance the flights to t seconds
    window.TCCockpit = {
      advance(t) { while (!sim.done && sim.t + DT / 2 < Math.min(t, state.duration)) stepAll(); sim.target = sim.t; updateReadouts(true); },
      draw() { updateMapScale(0); drawCockpit(); drawIdeal(); drawMap(); },
      get sim() { return sim; }, get state() { return state; }
    };
  }

  const hot = window.claude?.hot;
  if (hot?.ready) hot.ready(start);
  else start(hot?.data ?? null);
}
