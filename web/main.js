/* ============================================================================
 * ThermalCore — a 2D thermal centring trainer
 *
 * Top-down view. The sailplane (an LS-1f) is flown with one control, bank
 * angle, on the LEFT / RIGHT arrow keys. All of the physics (thermal, polar,
 * turbulence, variometer) lives in src/physics.js, a line-for-line port of
 * the Python reference model in analysis/, with its parameters taken from
 * spec/params via src/params.js. This file is the game: input, rendering,
 * audio, scoring and the flight log.
 * ========================================================================== */

'use strict';

const DEG = Math.PI / 180;
const TWO_PI = Math.PI * 2;
const PHYS = window.TCPhysics;
const PARAMS = window.TCParams;

/* ------------------------------------------------------------------ config */

const CFG = {
  physics: {
    step: 1 / 120,          // fixed integration step (s); golden vectors use the same
  },

  // Presets the player can cycle through. Ids refer to spec/params/<kind>/<id>.json.
  presets: {
    thermal: 'mvp_gauss_ring',
    glider: 'ls1f_360kg',
    turbulence: ['calm', 'moderate', 'rough', 'none'],
    vario: ['mvp_tau1p5', 'fast_digital', 'classic_needle', 'slow_tau3_td1', 'uncompensated_tau1', 'ideal'],
  },

  round: {
    duration: 120,          // s
    startAltitude: 1000,    // m
    startOffset: 190,       // m from the core at launch
  },

  trace: {
    sampleInterval: 0.1,    // s between ground-track samples
    memory: 75,             // s of ground track kept on screen
  },

  log: {
    sampleInterval: 0.1,    // s between flight-log samples
  },

  // Filled from the selected presets by applySelection().
  thermal: null,
  vario: null,
};

/* --------------------------------------------------------------- selection */

const query = new URLSearchParams(window.location.search);

function pickIndex(list, wanted, fallback) {
  const i = list.indexOf(wanted);
  return i >= 0 ? i : fallback;
}

const selection = {
  varioIndex: pickIndex(CFG.presets.vario, query.get('vario'), 0),
  turbIndex: pickIndex(CFG.presets.turbulence, query.get('turb'), 0),
  // ?seed=N fixes the seed for every round (repeatable trials); otherwise a new one each round.
  fixedSeed: query.has('seed') ? (Number(query.get('seed')) >>> 0) : null,
};

function currentParams() {
  return {
    thermal: PARAMS.thermal[CFG.presets.thermal],
    glider: PARAMS.glider[CFG.presets.glider],
    turbulence: PARAMS.turbulence[CFG.presets.turbulence[selection.turbIndex]],
    vario: PARAMS.vario[CFG.presets.vario[selection.varioIndex]],
  };
}

/** Old MVP field names, kept for the drawing code. */
function applySelection() {
  const p = currentParams();
  const t = p.thermal;
  CFG.thermal = {
    x: t.centre_m[0],
    y: t.centre_m[1],
    coreStrength: t.core_strength_ms,
    coreSigma: t.core_sigma_m,
    ringStrength: Math.max(t.ring_strength_ms, 1e-6),
    ringRadius: t.ring_radius_m,
    ringSigma: t.ring_sigma_m,
  };
  CFG.vario = { range: p.vario.range_ms, name: p.vario.name, id: p.vario.id };
  return p;
}

/* --------------------------------------------------------------- utilities */

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

/** Exact discrete gain of a first-order lag over `dt`, so behaviour does not
 *  depend on the frame rate the way a naive Euler blend would. */
const lagAlpha = (dt, tau) => 1 - Math.exp(-dt / tau);

/* ------------------------------------------------- physics (see physics.js) */

let flight = null;   // TCPhysics flight state, recreated every round

function airVerticalSpeed(x, y) {
  return PHYS.thermalW(currentParams().thermal, x, y);
}

function turnRadius(bank) {
  return PHYS.turnRadius(flight.gd, bank);
}

function polarSink(bank) {
  return PHYS.sinkOf(flight.gd, PHYS.speedOf(flight.gd, bank), bank);
}

/* ------------------------------------------------------------------- state */

// A read-only view of the flight in the MVP's field names, refreshed after
// every physics step, so the rendering code did not have to change.
const glider = {
  x: 0,
  y: 0,
  altitude: 0,
  heading: 0,       // rad, 0 = north (+y), increasing clockwise
  bank: 0,          // rad, positive = right turn
  airspeed: 0,      // m/s TAS
  netClimb: 0,      // true total-energy climb rate (m/s)
  airClimb: 0,      // vertical speed of the air alone (m/s)
  varioIndicated: 0 // what the variometer shows (m/s)
};

function syncGlider() {
  glider.x = flight.x;
  glider.y = flight.y;
  glider.altitude = flight.h;
  glider.heading = flight.chi;
  glider.bank = flight.phi;
  glider.airspeed = flight.v;
  glider.netClimb = flight.w_te;
  glider.airClimb = flight.w_air;
  glider.varioIndicated = flight.display;
}

const round = {
  phase: 'ready',   // 'ready' | 'flying' | 'finished'
  elapsed: 0,
  startAltitude: CFG.round.startAltitude,
  maxAltitude: CFG.round.startAltitude,
  timeInLift: 0,
  bestClimb: 0,
  seed: 0
};

const trace = [];          // ground track: { x, y, w }
let traceTimer = 0;

const flightLog = [];      // samples for export: see exportLog()
let logTimer = 0;

const input = { left: false, right: false };

const options = { blind: false, muted: false, showLagGhost: false };

/* ------------------------------------------------------------------- round */

function newSeed() {
  if (selection.fixedSeed !== null) return selection.fixedSeed;
  return Math.floor(Math.random() * 4294967296) >>> 0;
}

function resetRound() {
  const params = applySelection();
  round.seed = newSeed();
  flight = PHYS.createFlight(params, CFG.physics.step, round.seed);

  // Start geometry comes from its own seeded stream, so a seed always gives
  // the same launch whatever vario or turbulence is selected.
  const start = PHYS.makeRng(PHYS.streamSeed(round.seed, PHYS.STREAM_START));
  const bearing = start.uniform() * TWO_PI;
  const offset = (start.uniform() - 0.5) * 80 * DEG;   // up to 40 deg off the core
  const r = CFG.round.startOffset;
  const x = CFG.thermal.x + Math.sin(bearing) * r;
  const y = CFG.thermal.y + Math.cos(bearing) * r;
  PHYS.reset(flight, x, y, bearing + Math.PI + offset, 0, CFG.round.startAltitude, 0);
  syncGlider();

  round.phase = 'ready';
  round.elapsed = 0;
  round.startAltitude = CFG.round.startAltitude;
  round.maxAltitude = CFG.round.startAltitude;
  round.timeInLift = 0;
  round.bestClimb = 0;

  trace.length = 0;
  traceTimer = 0;
  flightLog.length = 0;
  logTimer = 0;

  camera.x = glider.x;
  camera.y = glider.y;

  ui.varioLabel.textContent = `Variometer — ${CFG.vario.name}`;
  refreshOverlay();
}

/* ---------------------------------------------------------------- integrate */

function stepPhysics(dt) {
  // The glider holds whatever bank it is left at; the keys command roll rate.
  const command = (input.right ? 1 : 0) - (input.left ? 1 : 0);
  PHYS.step(flight, command * flight.gd.roll_rate_max);
  syncGlider();
}

function logSample() {
  flightLog.push([
    +flight.t.toFixed(4), +flight.x.toFixed(3), +flight.y.toFixed(3), +flight.h.toFixed(3),
    +(flight.phi / DEG).toFixed(3), +(flight.chi / DEG).toFixed(3), +flight.v.toFixed(3),
    +flight.w_air.toFixed(4), +flight.w_te.toFixed(4), +flight.display.toFixed(4),
    (input.left ? -1 : 0) + (input.right ? 1 : 0)
  ]);
}

/** Download the flight as JSON: everything needed to replay or score it in Python. */
function exportLog() {
  if (!flight || flightLog.length === 0) return;
  const doc = {
    format: 'thermalcore-flight-log',
    version: 1,
    exported: new Date().toISOString(),
    seed: round.seed,
    dt: CFG.physics.step,
    log_interval_s: CFG.log.sampleInterval,
    params: currentParams(),
    round: { duration_s: CFG.round.duration, elapsed_s: round.elapsed, phase: round.phase },
    fields: ['t_s', 'x_m', 'y_m', 'h_m', 'bank_deg', 'heading_deg', 'tas_ms',
             'w_air_ms', 'w_te_ms', 'vario_ms', 'roll_input'],
    samples: flightLog
  };
  const blob = new Blob([JSON.stringify(doc)], { type: 'application/json' });
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = `thermalcore_${CFG.vario.id}_seed${round.seed}.json`;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}

function stepRound(dt) {
  round.elapsed += dt;
  if (glider.netClimb > 0) round.timeInLift += dt;
  if (glider.altitude > round.maxAltitude) round.maxAltitude = glider.altitude;
  if (glider.varioIndicated > round.bestClimb) round.bestClimb = glider.varioIndicated;

  traceTimer += dt;
  if (traceTimer >= CFG.trace.sampleInterval) {
    traceTimer = 0;
    trace.push({ x: glider.x, y: glider.y, w: glider.netClimb });
    const maxSamples = Math.round(CFG.trace.memory / CFG.trace.sampleInterval);
    if (trace.length > maxSamples) trace.shift();
  }

  logTimer += dt;
  if (logTimer >= CFG.log.sampleInterval - 1e-9) {
    logTimer = 0;
    logSample();
  }

  if (round.elapsed >= CFG.round.duration) {
    round.elapsed = CFG.round.duration;
    endRound();
  }
}

function startRound() {
  if (round.phase === 'flying') return;
  if (round.phase === 'finished') resetRound();
  round.phase = 'flying';
  refreshOverlay();
}

function endRound() {
  round.phase = 'finished';
  refreshOverlay();
}

/* ------------------------------------------------------------------ camera */

const camera = { x: 0, y: 0, scale: 1 };

function updateCamera(dt) {
  const a = lagAlpha(dt, 0.45);
  camera.x += (glider.x - camera.x) * a;
  camera.y += (glider.y - camera.y) * a;
}

/* ------------------------------------------------------------------- input */

const world = document.getElementById('world');
const ctx = world.getContext('2d');

let viewWidth = 0;
let viewHeight = 0;

function resizeCanvas() {
  const dpr = window.devicePixelRatio || 1;
  const rect = world.getBoundingClientRect();

  // A hidden or not-yet-laid-out canvas reports zero; keep the last good size
  // rather than dividing by it later.
  if (rect.width < 1 || rect.height < 1) return;

  viewWidth = rect.width;
  viewHeight = rect.height;

  world.width = Math.round(rect.width * dpr);
  world.height = Math.round(rect.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  // Fit roughly 700 m across the shorter axis of the view.
  camera.scale = Math.min(viewWidth, viewHeight) / 700;
}

window.addEventListener('resize', () => {
  resizeCanvas();
  setupVarioCanvas();
});

window.addEventListener('keydown', (e) => {
  if (!options.muted) audioVario.resume();

  switch (e.key) {
    case 'ArrowLeft':  input.left = true;  e.preventDefault(); break;
    case 'ArrowRight': input.right = true; e.preventDefault(); break;
    case ' ':
    case 'Enter':
      startRound();
      e.preventDefault();
      break;
    case 'r':
    case 'R':
      resetRound();
      break;
    case 'b':
    case 'B':
      options.blind = !options.blind;
      break;
    case 'l':
    case 'L':
      options.showLagGhost = !options.showLagGhost;
      break;
    case 'm':
    case 'M':
      options.muted = !options.muted;
      if (!options.muted) audioVario.resume();
      break;
    case 'v':
    case 'V':
      // Changing the instrument starts a fresh round: a log must have one vario.
      if (round.phase === 'flying') break;
      selection.varioIndex = (selection.varioIndex + 1) % CFG.presets.vario.length;
      resetRound();
      break;
    case 't':
    case 'T':
      if (round.phase === 'flying') break;
      selection.turbIndex = (selection.turbIndex + 1) % CFG.presets.turbulence.length;
      resetRound();
      break;
    case 'e':
    case 'E':
      exportLog();
      break;
  }
});

window.addEventListener('keyup', (e) => {
  if (e.key === 'ArrowLeft') input.left = false;
  if (e.key === 'ArrowRight') input.right = false;
});

// Losing focus mid-turn should not leave a key stuck down.
window.addEventListener('blur', () => {
  input.left = false;
  input.right = false;
});

world.addEventListener('pointerdown', () => {
  if (!options.muted) audioVario.resume();
  startRound();
});

/* -------------------------------------------------------------- world view */

function worldToScreen(wx, wy) {
  return {
    x: viewWidth / 2 + (wx - camera.x) * camera.scale,
    y: viewHeight / 2 - (wy - camera.y) * camera.scale
  };
}

/* --------------------------------------------------------------- particles */

/**
 * Specks of dust circulating in the thermal. They rotate faster near the core
 * (real thermals carry rotation) and are drawn warm where the air is going up,
 * cold where it is going down.
 */
const PARTICLE_COUNT = 260;
const PARTICLE_FIELD = 340; // m, radius of the region they are seeded in
const particles = [];

function initParticles() {
  particles.length = 0;
  for (let i = 0; i < PARTICLE_COUNT; i++) {
    particles.push({
      angle: Math.random() * TWO_PI,
      radius: Math.sqrt(Math.random()) * PARTICLE_FIELD,
      phase: Math.random() * TWO_PI,
      size: 0.7 + Math.random() * 1.5
    });
  }
}

function updateParticles(dt) {
  const t = CFG.thermal;
  for (const q of particles) {
    const spin = 0.42 * Math.exp(-(q.radius * q.radius) / (2 * (t.coreSigma * 1.6) ** 2));
    q.angle += (spin + 0.02) * dt;
    q.radius -= 3.5 * dt * Math.exp(-(q.radius * q.radius) / (2 * (t.ringRadius) ** 2));
    q.phase += dt * 1.4;
    if (q.radius < 6) {
      q.radius = PARTICLE_FIELD * (0.85 + Math.random() * 0.15);
      q.angle = Math.random() * TWO_PI;
    }
  }
}

function drawParticles() {
  const t = CFG.thermal;
  ctx.save();
  for (const q of particles) {
    const wx = t.x + Math.sin(q.angle) * q.radius;
    const wy = t.y + Math.cos(q.angle) * q.radius;
    const s = worldToScreen(wx, wy);
    if (s.x < -20 || s.x > viewWidth + 20 || s.y < -20 || s.y > viewHeight + 20) continue;

    const w = airVerticalSpeed(wx, wy);
    const twinkle = 0.65 + 0.35 * Math.sin(q.phase);

    if (w > 0.05) {
      const a = clamp(w / CFG.thermal.coreStrength, 0, 1) * 0.55 * twinkle;
      ctx.fillStyle = `rgba(255, 196, 92, ${a})`;
    } else if (w < -0.15) {
      const a = clamp(-w / CFG.thermal.ringStrength, 0, 1) * 0.3 * twinkle;
      ctx.fillStyle = `rgba(120, 170, 235, ${a})`;
    } else {
      continue;
    }

    ctx.beginPath();
    ctx.arc(s.x, s.y, q.size, 0, TWO_PI);
    ctx.fill();
  }
  ctx.restore();
}

/* ---------------------------------------------------------------- scenery */

/** 100 m ground grid, so the camera following the glider still reads as motion. */
function drawGrid() {
  const spacing = 100;
  const step = spacing * camera.scale;
  if (step < 8) return;

  const originX = viewWidth / 2 - camera.x * camera.scale;
  const originY = viewHeight / 2 + camera.y * camera.scale;

  ctx.save();
  ctx.lineWidth = 1;
  ctx.strokeStyle = 'rgba(120, 150, 185, 0.07)';
  ctx.beginPath();
  for (let x = originX % step; x < viewWidth; x += step) {
    ctx.moveTo(Math.round(x) + 0.5, 0);
    ctx.lineTo(Math.round(x) + 0.5, viewHeight);
  }
  for (let y = originY % step; y < viewHeight; y += step) {
    ctx.moveTo(0, Math.round(y) + 0.5);
    ctx.lineTo(viewWidth, Math.round(y) + 0.5);
  }
  ctx.stroke();
  ctx.restore();
}

/** A deliberately faint hint of where the lift is — enough to hunt with, not
 *  enough to centre with. Hidden entirely in blind mode. */
function drawThermalField() {
  const t = CFG.thermal;
  const c = worldToScreen(t.x, t.y);

  const sinkOuter = (t.ringRadius + 2.2 * t.ringSigma) * camera.scale;
  const coreOuter = 2.6 * t.coreSigma * camera.scale;

  ctx.save();

  // Sink ring: a cool halo peaking at ringRadius.
  const ring = ctx.createRadialGradient(c.x, c.y, 0, c.x, c.y, Math.max(sinkOuter, 1));
  const ringStop = clamp((t.ringRadius * camera.scale) / Math.max(sinkOuter, 1), 0.01, 0.99);
  ring.addColorStop(0, 'rgba(70, 120, 190, 0)');
  ring.addColorStop(ringStop * 0.55, 'rgba(70, 120, 190, 0.03)');
  ring.addColorStop(ringStop, 'rgba(74, 126, 200, 0.10)');
  ring.addColorStop(1, 'rgba(70, 120, 190, 0)');
  ctx.fillStyle = ring;
  ctx.beginPath();
  ctx.arc(c.x, c.y, sinkOuter, 0, TWO_PI);
  ctx.fill();

  // Lift core: warm, additive so it reads as glow rather than paint.
  ctx.globalCompositeOperation = 'lighter';
  const core = ctx.createRadialGradient(c.x, c.y, 0, c.x, c.y, Math.max(coreOuter, 1));
  core.addColorStop(0, 'rgba(245, 165, 36, 0.17)');
  core.addColorStop(0.45, 'rgba(232, 140, 40, 0.07)');
  core.addColorStop(1, 'rgba(220, 120, 40, 0)');
  ctx.fillStyle = core;
  ctx.beginPath();
  ctx.arc(c.x, c.y, coreOuter, 0, TWO_PI);
  ctx.fill();

  ctx.restore();
}

/* ------------------------------------------------------------ ground track */

/** Colour for a climb rate: green through grey to red. */
function climbColour(w, alpha) {
  if (w >= 0) {
    const k = clamp(w / 2.5, 0, 1);
    const r = Math.round(120 - 46 * k);
    const g = Math.round(160 + 62 * k);
    const b = Math.round(150 - 22 * k);
    return `rgba(${r}, ${g}, ${b}, ${alpha})`;
  }
  const k = clamp(-w / 2.5, 0, 1);
  const r = Math.round(120 + 128 * k);
  const g = Math.round(160 - 47 * k);
  const b = Math.round(150 - 37 * k);
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

/**
 * The ground track, coloured by the climb rate actually experienced. This is
 * the same picture a modern thermal assistant draws, and it is the fastest way
 * to see that your circle is offset from the core.
 */
function drawTrace() {
  if (trace.length < 2) return;

  ctx.save();
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';

  for (let i = 1; i < trace.length; i++) {
    const a = trace[i - 1];
    const b = trace[i];
    const age = i / trace.length;          // 0 = oldest, 1 = newest
    const alpha = 0.10 + 0.75 * age * age;

    const p1 = worldToScreen(a.x, a.y);
    const p2 = worldToScreen(b.x, b.y);

    ctx.strokeStyle = climbColour(b.w, alpha);
    ctx.lineWidth = 1.6 + 2.2 * age;
    ctx.beginPath();
    ctx.moveTo(p1.x, p1.y);
    ctx.lineTo(p2.x, p2.y);
    ctx.stroke();
  }

  ctx.restore();
}

/** Dashed circle showing where the current bank angle will take the glider. */
function drawTurnCircle() {
  if (Math.abs(glider.bank) < 3 * DEG) return;

  const r = turnRadius(glider.bank);
  if (!isFinite(r) || r > 1200) return;

  const side = Math.sign(glider.bank);
  const cx = glider.x + side * r * Math.cos(glider.heading);
  const cy = glider.y - side * r * Math.sin(glider.heading);
  const c = worldToScreen(cx, cy);

  ctx.save();
  ctx.setLineDash([4, 7]);
  ctx.strokeStyle = 'rgba(160, 190, 220, 0.22)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(c.x, c.y, r * camera.scale, 0, TWO_PI);
  ctx.stroke();
  ctx.restore();
}

/* ----------------------------------------------------------------- glider */

/**
 * Top-down LS-1f: slim pod-and-boom fuselage, a long 15 m Standard Class wing
 * and a T-tail. Drawn at a fixed pixel size rather than to scale — at the map
 * scale used here a real 15 m span would be about a dozen pixels wide.
 *
 * The span is foreshortened by cos(bank), which is what a banked wing actually
 * looks like from directly above.
 */
function drawGlider() {
  const s = worldToScreen(glider.x, glider.y);
  const span = 46;                      // px, wingtip to wingtip at zero bank
  const half = span / 2;
  const squash = Math.cos(glider.bank); // top-down foreshortening

  ctx.save();
  ctx.translate(s.x, s.y);
  ctx.rotate(glider.heading);           // local -y is the nose

  // Soft drop shadow so the glider separates from the trace underneath.
  ctx.shadowColor = 'rgba(0, 0, 0, 0.6)';
  ctx.shadowBlur = 8;
  ctx.shadowOffsetY = 2;

  ctx.scale(squash, 1);                 // wings foreshorten, fuselage does not

  // --- wing -----------------------------------------------------------
  const rootLE = -3.2, rootTE = 4.0;    // chord at the root (px, +y = aft)
  const tipLE = -1.0, tipTE = 1.0;      // chord at the tip
  ctx.fillStyle = '#e8eef6';
  ctx.beginPath();
  ctx.moveTo(-half, tipLE);
  ctx.lineTo(-2.6, rootLE);
  ctx.lineTo(2.6, rootLE);
  ctx.lineTo(half, tipLE);
  ctx.lineTo(half, tipTE);
  ctx.lineTo(2.6, rootTE);
  ctx.lineTo(-2.6, rootTE);
  ctx.lineTo(-half, tipTE);
  ctx.closePath();
  ctx.fill();

  // --- tailplane (T-tail, sitting on top of the fin) --------------------
  const tailSpan = span * 0.20;
  ctx.beginPath();
  ctx.moveTo(-tailSpan, 17.5);
  ctx.lineTo(tailSpan, 17.5);
  ctx.lineTo(tailSpan, 21.0);
  ctx.lineTo(-tailSpan, 21.0);
  ctx.closePath();
  ctx.fill();

  ctx.scale(1 / squash, 1);             // back to unsquashed for the fuselage

  // --- fuselage ---------------------------------------------------------
  ctx.beginPath();
  ctx.moveTo(0, -14);                   // nose
  ctx.quadraticCurveTo(3.4, -9, 3.4, -2);
  ctx.quadraticCurveTo(3.4, 6, 1.5, 13);
  ctx.lineTo(1.3, 21);                  // fin trailing edge
  ctx.lineTo(-1.3, 21);
  ctx.lineTo(-1.5, 13);
  ctx.quadraticCurveTo(-3.4, 6, -3.4, -2);
  ctx.quadraticCurveTo(-3.4, -9, 0, -14);
  ctx.closePath();
  ctx.fillStyle = '#f4f8fd';
  ctx.fill();

  ctx.shadowColor = 'transparent';

  // --- canopy -----------------------------------------------------------
  ctx.beginPath();
  ctx.ellipse(0, -6.2, 2.3, 5.0, 0, 0, TWO_PI);
  ctx.fillStyle = 'rgba(70, 120, 170, 0.85)';
  ctx.fill();

  // --- wingtip marks, so the direction of bank is readable ---------------
  ctx.scale(squash, 1);
  ctx.fillStyle = glider.bank > 0 ? 'rgba(74, 222, 128, 0.9)' : 'rgba(120, 150, 185, 0.5)';
  ctx.fillRect(half - 4, tipLE, 4, tipTE - tipLE);
  ctx.fillStyle = glider.bank < 0 ? 'rgba(74, 222, 128, 0.9)' : 'rgba(120, 150, 185, 0.5)';
  ctx.fillRect(-half, tipLE, 4, tipTE - tipLE);

  ctx.restore();
}

/* ------------------------------------------------------------------- chrome */

/** North arrow and a scale bar in the corner. */
function drawChrome() {
  ctx.save();
  ctx.strokeStyle = 'rgba(160, 190, 220, 0.35)';
  ctx.fillStyle = 'rgba(160, 190, 220, 0.55)';
  ctx.lineWidth = 1.2;
  ctx.font = '10px ui-monospace, monospace';

  // North arrow (the view is north-up, which keeps circles readable).
  const nx = viewWidth - 32;
  const ny = 34;
  ctx.beginPath();
  ctx.moveTo(nx, ny + 12);
  ctx.lineTo(nx, ny - 12);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(nx, ny - 14);
  ctx.lineTo(nx - 4, ny - 6);
  ctx.lineTo(nx + 4, ny - 6);
  ctx.closePath();
  ctx.fill();
  ctx.textAlign = 'center';
  ctx.fillText('N', nx, ny + 24);

  // Scale bar.
  const metres = 100;
  const px = metres * camera.scale;
  const bx = 18;
  const by = viewHeight - 22;
  ctx.beginPath();
  ctx.moveTo(bx, by);
  ctx.lineTo(bx + px, by);
  ctx.moveTo(bx, by - 4);
  ctx.lineTo(bx, by + 4);
  ctx.moveTo(bx + px, by - 4);
  ctx.lineTo(bx + px, by + 4);
  ctx.stroke();
  ctx.textAlign = 'left';
  ctx.fillText(`${metres} m`, bx, by - 8);

  ctx.restore();
}

/* -------------------------------------------------------------- variometer */

/**
 * A Winter-style pneumatic vario face: zero at the nine o'clock position with
 * climb sweeping clockwise over the top, so needle-up always means going up.
 * Full scale is +/- 5 m/s over 130 degrees either side of zero.
 */
const varioCanvas = document.getElementById('vario');
const vctx = varioCanvas.getContext('2d');

const VARIO_FACE = 260;             // logical drawing size (px)
const VARIO_SWEEP = 130 * DEG;      // deflection at full scale

function setupVarioCanvas() {
  const dpr = window.devicePixelRatio || 1;
  varioCanvas.width = Math.round(VARIO_FACE * dpr);
  varioCanvas.height = Math.round(VARIO_FACE * dpr);
  vctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}

function varioAngle(v) {
  return Math.PI + clamp(v / CFG.vario.range, -1, 1) * VARIO_SWEEP;
}

function drawNeedle(cx, cy, angle, length, width, colour, tail) {
  vctx.save();
  vctx.translate(cx, cy);
  vctx.rotate(angle);
  vctx.fillStyle = colour;
  vctx.beginPath();
  vctx.moveTo(length, 0);
  vctx.lineTo(0, -width);
  vctx.lineTo(-tail, -width * 0.55);
  vctx.lineTo(-tail, width * 0.55);
  vctx.lineTo(0, width);
  vctx.closePath();
  vctx.fill();
  vctx.restore();
}

function drawVario() {
  const cx = VARIO_FACE / 2;
  const cy = VARIO_FACE / 2;
  const r = VARIO_FACE / 2 - 12;

  vctx.clearRect(0, 0, VARIO_FACE, VARIO_FACE);

  // --- bezel and face ----------------------------------------------------
  vctx.beginPath();
  vctx.arc(cx, cy, r + 8, 0, TWO_PI);
  vctx.fillStyle = '#0c1017';
  vctx.fill();
  vctx.lineWidth = 3;
  vctx.strokeStyle = '#2b3646';
  vctx.stroke();

  const face = vctx.createRadialGradient(cx, cy - r * 0.3, r * 0.1, cx, cy, r);
  face.addColorStop(0, '#1b2431');
  face.addColorStop(1, '#0d1219');
  vctx.beginPath();
  vctx.arc(cx, cy, r, 0, TWO_PI);
  vctx.fillStyle = face;
  vctx.fill();

  // --- coloured sectors: climb green, sink red ---------------------------
  vctx.lineWidth = 7;
  vctx.strokeStyle = 'rgba(74, 222, 128, 0.20)';
  vctx.beginPath();
  vctx.arc(cx, cy, r - 6, varioAngle(0), varioAngle(CFG.vario.range));
  vctx.stroke();

  vctx.strokeStyle = 'rgba(248, 113, 113, 0.16)';
  vctx.beginPath();
  vctx.arc(cx, cy, r - 6, varioAngle(-CFG.vario.range), varioAngle(0));
  vctx.stroke();

  // --- graduations -------------------------------------------------------
  vctx.textAlign = 'center';
  vctx.textBaseline = 'middle';
  for (let v = -CFG.vario.range; v <= CFG.vario.range + 1e-6; v += 0.5) {
    const major = Math.abs(v - Math.round(v)) < 1e-6;
    const a = varioAngle(v);
    const cos = Math.cos(a);
    const sin = Math.sin(a);
    const outer = r - 4;
    const inner = outer - (major ? 13 : 7);

    vctx.beginPath();
    vctx.moveTo(cx + cos * outer, cy + sin * outer);
    vctx.lineTo(cx + cos * inner, cy + sin * inner);
    vctx.lineWidth = major ? 2.2 : 1.2;
    vctx.strokeStyle = major ? 'rgba(220, 232, 245, 0.85)' : 'rgba(160, 180, 205, 0.4)';
    vctx.stroke();

    if (major) {
      const lr = inner - 14;
      vctx.fillStyle = 'rgba(226, 236, 248, 0.9)';
      vctx.font = '600 15px ui-monospace, "Consolas", monospace';
      vctx.fillText(String(Math.abs(Math.round(v))), cx + cos * lr, cy + sin * lr);
    }
  }

  vctx.fillStyle = 'rgba(140, 160, 185, 0.75)';
  vctx.font = '600 12px ui-monospace, "Consolas", monospace';
  vctx.fillText('m/s', cx, cy + r * 0.42);
  vctx.font = '10px ui-monospace, "Consolas", monospace';
  vctx.fillStyle = 'rgba(140, 160, 185, 0.45)';
  vctx.fillText('VARIO', cx, cy - r * 0.42);

  // --- the true, unlagged climb rate, for comparison ---------------------
  if (options.showLagGhost) {
    drawNeedle(cx, cy, varioAngle(glider.netClimb), r - 22, 2.2,
      'rgba(245, 165, 36, 0.45)', 14);
  }

  // --- the needle the pilot actually has ---------------------------------
  drawNeedle(cx, cy, varioAngle(glider.varioIndicated), r - 16, 5,
    '#f2f6fb', 26);

  vctx.beginPath();
  vctx.arc(cx, cy, 8, 0, TWO_PI);
  vctx.fillStyle = '#39465a';
  vctx.fill();
  vctx.beginPath();
  vctx.arc(cx, cy, 3.5, 0, TWO_PI);
  vctx.fillStyle = '#0c1017';
  vctx.fill();
}

/* -------------------------------------------------------------- audio vario */

/**
 * Audio vario: interrupted tone in lift, rising in pitch and repetition rate
 * with the climb; a continuous low tone in strong sink; silence in the weak
 * band between, which is what makes the transition audible at all.
 */
const audioVario = {
  ctx: null,
  osc: null,
  gain: null,
  phase: 0,

  ensure() {
    if (this.ctx) return;
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return;

    this.ctx = new AC();
    this.osc = this.ctx.createOscillator();
    this.gain = this.ctx.createGain();
    const lp = this.ctx.createBiquadFilter();

    this.osc.type = 'square';
    this.osc.frequency.value = 440;
    lp.type = 'lowpass';
    lp.frequency.value = 2400;
    this.gain.gain.value = 0;

    this.osc.connect(lp).connect(this.gain).connect(this.ctx.destination);
    this.osc.start();
  },

  // Browsers will not start an AudioContext without a user gesture.
  resume() {
    this.ensure();
    if (this.ctx && this.ctx.state === 'suspended') this.ctx.resume();
  },

  update(dt, v, silent) {
    if (!this.ctx) return;

    let target = 0;
    let freq = 440;

    if (!silent && v > 0.15) {
      const c = clamp(v, 0, CFG.vario.range);
      freq = 420 * Math.pow(2, c / 2.6);
      const rate = 1.4 + 1.7 * c;                  // beeps per second
      const duty = clamp(0.58 - 0.055 * c, 0.22, 0.58);
      this.phase = (this.phase + rate * dt) % 1;
      target = this.phase < duty ? 0.06 : 0;
    } else if (!silent && v < -1.0) {
      const s = clamp(v, -CFG.vario.range, -1);
      freq = 255 * Math.pow(2, (s + 1) / 6);
      this.phase = 0;
      target = 0.045;                              // continuous sink tone
    } else {
      this.phase = 0;
    }

    const now = this.ctx.currentTime;
    this.osc.frequency.setTargetAtTime(freq, now, 0.02);
    this.gain.gain.setTargetAtTime(target, now, 0.008);
  }
};

/* ------------------------------------------------------------------ render */

function render() {
  ctx.clearRect(0, 0, viewWidth, viewHeight);

  drawGrid();

  if (!options.blind) {
    drawThermalField();
    drawParticles();
  }

  drawTrace();
  drawTurnCircle();
  drawGlider();
  drawChrome();
  drawVario();
}

/* ---------------------------------------------------------- instrument panel */

const ui = {
  vario: document.getElementById('vario-value'),
  alt: document.getElementById('alt-value'),
  gain: document.getElementById('alt-gain'),
  timer: document.getElementById('timer-value'),
  timerFill: document.getElementById('timer-fill'),
  bank: document.getElementById('bank-value'),
  radius: document.getElementById('radius-value'),
  sink: document.getElementById('sink-value'),
  air: document.getElementById('air-value'),
  avg: document.getElementById('avg-value'),
  inLift: document.getElementById('inlift-value'),
  tas: document.getElementById('tas-value'),
  varioLabel: document.getElementById('vario-label'),
  badgeBlind: document.getElementById('badge-blind'),
  badgeMuted: document.getElementById('badge-muted'),
  overlay: document.getElementById('overlay'),
  overlayTitle: document.getElementById('overlay-title'),
  overlayBody: document.getElementById('overlay-body'),
  overlayStats: document.getElementById('overlay-stats'),
  overlayCue: document.getElementById('overlay-cue')
};

const signed = (v, digits = 2) => (v >= 0 ? '+' : '') + v.toFixed(digits);

let hudTimer = 0;

function updateHud(dt) {
  // The needle is redrawn every frame; the digits only need ~20 Hz.
  hudTimer += dt;
  if (hudTimer < 0.05) return;
  hudTimer = 0;

  const gain = glider.altitude - round.startAltitude;
  const remaining = Math.max(0, CFG.round.duration - round.elapsed);

  ui.vario.textContent = signed(glider.varioIndicated, 1);
  ui.vario.style.color =
    glider.varioIndicated > 0.1 ? 'var(--lift)' :
    glider.varioIndicated < -0.1 ? 'var(--sink)' : 'var(--text)';

  ui.alt.textContent = Math.round(glider.altitude);
  ui.gain.textContent = signed(gain, 0);
  ui.gain.className = 'delta ' + (gain > 0 ? 'up' : gain < 0 ? 'down' : '');

  ui.timer.textContent = remaining.toFixed(1);
  ui.timerFill.style.transform = `scaleX(${remaining / CFG.round.duration})`;
  ui.timerFill.classList.toggle('low', remaining <= 20);

  const bankDeg = Math.abs(glider.bank) / DEG;
  const side = glider.bank > 1 * DEG ? ' R' : glider.bank < -1 * DEG ? ' L' : '';
  ui.bank.textContent = `${bankDeg.toFixed(0)}°${side}`;

  const r = turnRadius(glider.bank);
  ui.radius.textContent = isFinite(r) && r < 9999 ? `${r.toFixed(0)} m` : '∞';

  ui.sink.textContent = (-polarSink(glider.bank)).toFixed(2);
  ui.tas.textContent = (glider.airspeed * 3.6).toFixed(0);
  ui.air.textContent = signed(glider.airClimb, 2);
  ui.air.style.color = glider.airClimb > 0 ? 'var(--lift)' : 'var(--sink)';

  ui.avg.textContent = round.elapsed > 1 ? signed(gain / round.elapsed, 2) : '0.00';
  ui.inLift.textContent = round.elapsed > 0.5
    ? `${Math.round((round.timeInLift / round.elapsed) * 100)}%`
    : '0%';

  ui.badgeBlind.hidden = !options.blind;
  ui.badgeMuted.hidden = !options.muted;
}

/** A short note on what to fix next, keyed off how the round actually went. */
function debrief(gain, avgClimb, inLiftPct) {
  if (gain >= 90) {
    return 'Textbook. You found the core quickly and held it near 45° of bank.';
  }
  if (gain >= 55) {
    return 'Solidly centred. The remaining loss is in the first turns — commit to a ' +
           'correction as soon as the vario starts falling, not after it bottoms out.';
  }
  if (gain >= 20) {
    return 'You were in the thermal but circling off to one side. Remember the ' +
           `${CFG.vario.name} vario is late: the best lift is before the peak reading.`;
  }
  if (gain >= 0) {
    return 'Barely holding on. Try a steeper turn — at 45° the circle is small ' +
           'enough to stay inside the core, and shallow circles drift out into the sink.';
  }
  if (inLiftPct < 25) {
    return 'Mostly outside the thermal. When the vario reads sink all the way round, ' +
           'straighten up briefly and move on before turning again.';
  }
  return 'Losing height while turning. Watch where the needle peaks, then shift the ' +
         'circle towards that side on the next lap.';
}

function refreshOverlay() {
  if (round.phase === 'flying') {
    ui.overlay.hidden = true;
    return;
  }

  ui.overlay.hidden = false;

  if (round.phase === 'ready') {
    ui.overlayTitle.textContent = 'ThermalCore';
    ui.overlayBody.textContent =
      'You are climbing away in an LS-1f. A thermal is somewhere close by — find ' +
      'its core, centre your circle on it, and gain as much altitude as you can in ' +
      '120 seconds.';
    ui.overlayStats.innerHTML = [
      ['Variometer', `${CFG.vario.name} <kbd>V</kbd>`],
      ['Turbulence', `${CFG.presets.turbulence[selection.turbIndex]} <kbd>T</kbd>`],
      ['Seed', `${round.seed}${selection.fixedSeed !== null ? ' (fixed)' : ''}`]
    ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
    ui.overlayStats.hidden = false;
    ui.overlayCue.innerHTML = 'Press <kbd>Space</kbd> or click to launch';
    return;
  }

  const gain = glider.altitude - round.startAltitude;
  const avgClimb = gain / CFG.round.duration;
  const inLiftPct = Math.round((round.timeInLift / CFG.round.duration) * 100);

  ui.overlayTitle.textContent = gain > 0
    ? `+${Math.round(gain)} m gained`
    : `${Math.round(gain)} m lost`;
  ui.overlayBody.textContent = debrief(gain, avgClimb, inLiftPct);

  ui.overlayStats.innerHTML = [
    ['Altitude gained', `${signed(gain, 0)} m`],
    ['Average climb', `${signed(avgClimb, 2)} m/s`],
    ['Best indicated climb', `${signed(round.bestClimb, 2)} m/s`],
    ['Time in lift', `${inLiftPct}%`],
    ['Peak altitude', `${Math.round(round.maxAltitude)} m`],
    ['Variometer', CFG.vario.name],
    ['Seed', String(round.seed)]
  ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
  ui.overlayStats.hidden = false;

  ui.overlayCue.innerHTML =
    'Press <kbd>R</kbd> or <kbd>Space</kbd> to fly again &middot; <kbd>E</kbd> exports the flight log';
}

/* --------------------------------------------------------------- main loop */

let lastFrame = performance.now();
let accumulator = 0;

function frame(now) {
  // A tab that was backgrounded must not fast-forward the whole flight.
  const dt = Math.min((now - lastFrame) / 1000, 0.25);
  lastFrame = now;

  if (round.phase === 'flying') {
    accumulator += dt;
    while (accumulator >= CFG.physics.step) {
      stepPhysics(CFG.physics.step);
      stepRound(CFG.physics.step);
      accumulator -= CFG.physics.step;
    }
  } else {
    accumulator = 0;
  }

  updateCamera(dt);
  updateParticles(dt);
  audioVario.update(dt, glider.varioIndicated, options.muted || round.phase !== 'flying');
  updateHud(dt);
  render();

  requestAnimationFrame(frame);
}

resizeCanvas();
setupVarioCanvas();
initParticles();
resetRound();
requestAnimationFrame(frame);
