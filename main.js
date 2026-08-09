/* ============================================================================
 * ThermalCore — a 2D thermal centring trainer
 *
 * Top-down view. The sailplane (an LS-1f) flies at a constant airspeed; the
 * only control is bank angle, applied with the LEFT / RIGHT arrow keys. The
 * air mass around a fixed thermal core supplies lift or sink, the glider's
 * own polar supplies sink, and the difference is what the variometer sees —
 * about 1.5 seconds after it actually happened.
 * ========================================================================== */

'use strict';

const DEG = Math.PI / 180;
const TWO_PI = Math.PI * 2;

/* ------------------------------------------------------------------ config */

const CFG = {
  physics: {
    step: 1 / 120,          // fixed integration step (s)
    g: 9.80665,             // m/s^2
    airspeed: 25,           // m/s TAS, held constant (~90 km/h)
    maxBank: 60 * DEG,
    rollRate: 42 * DEG,     // roll rate while an arrow key is held (rad/s)
    minSink: 0.8,           // wings-level sink of the simplified polar (m/s)
  },

  // Gaussian core with a Gaussian ring of sink around it. Values are the
  // vertical velocity of the AIR, before the glider's own sink is subtracted.
  thermal: {
    x: 0,
    y: 0,
    coreStrength: 3.0,      // m/s at the core
    coreSigma: 100,         // m, standard deviation of the lift Gaussian
    ringStrength: 1.6,      // m/s of sink in the surrounding ring
    ringRadius: 240,        // m, distance from core to the sink maximum
    ringSigma: 85,          // m, width of the sink ring
    turbulence: 0.18,       // m/s, low-frequency roughness
  },

  vario: {
    tau: 1.5,               // first-order lag time constant (s)
    range: 5,               // full-scale deflection (m/s)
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
};

/* --------------------------------------------------------------- utilities */

const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

/** Exact discrete gain of a first-order lag over `dt`, so behaviour does not
 *  depend on the frame rate the way a naive Euler blend would. */
const lagAlpha = (dt, tau) => 1 - Math.exp(-dt / tau);

/* ----------------------------------------------------------- thermal model */

/**
 * Vertical velocity of the air at a world position, in m/s.
 *
 * Positive inside the core, negative in the compensating downdraught ring
 * that surrounds every real thermal. A plain Gaussian would only ever give
 * lift, so the ring is subtracted from it.
 */
function airVerticalSpeed(x, y) {
  const t = CFG.thermal;
  const dx = x - t.x;
  const dy = y - t.y;
  const r2 = dx * dx + dy * dy;

  const core = t.coreStrength * Math.exp(-r2 / (2 * t.coreSigma * t.coreSigma));

  const d = Math.sqrt(r2) - t.ringRadius;
  const ring = t.ringStrength * Math.exp(-(d * d) / (2 * t.ringSigma * t.ringSigma));

  return core - ring;
}

/** Slow, smooth roughness so the vario never sits perfectly still. */
function turbulence(t, x, y) {
  const a = Math.sin(0.70 * t + x * 0.013);
  const b = Math.sin(1.31 * t + y * 0.009 + 1.7);
  return CFG.thermal.turbulence * (0.6 * a + 0.4 * b);
}

/** Distance from the thermal core, in metres. */
function distanceToCore(x, y) {
  return Math.hypot(x - CFG.thermal.x, y - CFG.thermal.y);
}

/* ------------------------------------------------------------ glider model */

/**
 * Sink rate of the simplified polar at a given bank angle.
 *
 * In a steady turn the wing carries a load factor n = 1/cos(phi). Holding the
 * same lift coefficient, the required airspeed grows with sqrt(n) and the sink
 * rate with n^1.5 — the reason a tight turn costs so much more than a wide one.
 */
function polarSink(bank) {
  const loadFactor = 1 / Math.max(Math.cos(bank), 0.2);
  return CFG.physics.minSink * Math.pow(loadFactor, 1.5);
}

/** Rate of turn of a coordinated turn, rad/s. */
function turnRate(bank) {
  return (CFG.physics.g * Math.tan(bank)) / CFG.physics.airspeed;
}

/** Radius of a coordinated turn, metres. */
function turnRadius(bank) {
  const omega = Math.abs(turnRate(bank));
  return omega < 1e-4 ? Infinity : CFG.physics.airspeed / omega;
}

/* ------------------------------------------------------------------- state */

const glider = {
  x: 0,
  y: 0,
  altitude: 0,
  heading: 0,       // rad, 0 = north (+y), increasing clockwise
  bank: 0,          // rad, positive = right turn
  netClimb: 0,      // true instantaneous climb rate (m/s)
  airClimb: 0,      // vertical speed of the air alone (m/s)
  varioIndicated: 0 // what the lagged variometer shows (m/s)
};

const round = {
  phase: 'ready',   // 'ready' | 'flying' | 'finished'
  elapsed: 0,
  startAltitude: CFG.round.startAltitude,
  maxAltitude: CFG.round.startAltitude,
  timeInLift: 0,
  bestClimb: 0
};

const trace = [];          // ground track: { x, y, w }
let traceTimer = 0;

const input = { left: false, right: false };

const options = { blind: false, muted: false, showLagGhost: false };

let simTime = 0;

/* ------------------------------------------------------------------- round */

function resetRound() {
  const bearing = Math.random() * TWO_PI;
  const r = CFG.round.startOffset;

  glider.x = CFG.thermal.x + Math.sin(bearing) * r;
  glider.y = CFG.thermal.y + Math.cos(bearing) * r;
  glider.altitude = CFG.round.startAltitude;
  // Launch pointing roughly at the core, off by up to 40 degrees either way.
  glider.heading = bearing + Math.PI + (Math.random() - 0.5) * 80 * DEG;
  glider.bank = 0;
  glider.netClimb = 0;
  glider.airClimb = 0;
  glider.varioIndicated = 0;

  round.phase = 'ready';
  round.elapsed = 0;
  round.startAltitude = CFG.round.startAltitude;
  round.maxAltitude = CFG.round.startAltitude;
  round.timeInLift = 0;
  round.bestClimb = 0;

  trace.length = 0;
  traceTimer = 0;
  simTime = 0;

  camera.x = glider.x;
  camera.y = glider.y;
}

/* ---------------------------------------------------------------- integrate */

function stepPhysics(dt) {
  const p = CFG.physics;

  // --- roll: the glider holds whatever bank it is left at ------------------
  const command = (input.right ? 1 : 0) - (input.left ? 1 : 0);
  if (command !== 0) {
    glider.bank = clamp(glider.bank + command * p.rollRate * dt, -p.maxBank, p.maxBank);
  }

  // --- horizontal path: coordinated turn at constant speed -----------------
  glider.heading += turnRate(glider.bank) * dt;
  if (glider.heading > TWO_PI) glider.heading -= TWO_PI;
  else if (glider.heading < 0) glider.heading += TWO_PI;

  glider.x += p.airspeed * Math.sin(glider.heading) * dt;
  glider.y += p.airspeed * Math.cos(glider.heading) * dt;

  // --- vertical: air mass minus the glider's own sink ----------------------
  glider.airClimb =
    airVerticalSpeed(glider.x, glider.y) + turbulence(simTime, glider.x, glider.y);
  glider.netClimb = glider.airClimb - polarSink(glider.bank);
  glider.altitude += glider.netClimb * dt;

  // --- the variometer only finds out about it later ------------------------
  glider.varioIndicated +=
    (glider.netClimb - glider.varioIndicated) * lagAlpha(dt, CFG.vario.tau);

  simTime += dt;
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

  if (round.elapsed >= CFG.round.duration) {
    round.elapsed = CFG.round.duration;
    endRound();
  }
}

function startRound() {
  if (round.phase === 'flying') return;
  if (round.phase === 'finished') resetRound();
  round.phase = 'flying';
}

function endRound() {
  round.phase = 'finished';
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

  viewWidth = rect.width;
  viewHeight = rect.height;

  world.width = Math.round(rect.width * dpr);
  world.height = Math.round(rect.height * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  // Fit roughly 700 m across the shorter axis of the view.
  camera.scale = Math.min(viewWidth, viewHeight) / 700;
}

window.addEventListener('resize', resizeCanvas);

window.addEventListener('keydown', (e) => {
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

world.addEventListener('pointerdown', startRound);

/* -------------------------------------------------------------- world view */

function worldToScreen(wx, wy) {
  return {
    x: viewWidth / 2 + (wx - camera.x) * camera.scale,
    y: viewHeight / 2 - (wy - camera.y) * camera.scale
  };
}

/* ------------------------------------------------------------- render stub */

function render() {
  ctx.clearRect(0, 0, viewWidth, viewHeight);

  const p = worldToScreen(glider.x, glider.y);
  ctx.fillStyle = '#dce5f0';
  ctx.beginPath();
  ctx.arc(p.x, p.y, 4, 0, TWO_PI);
  ctx.fill();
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
  render();

  requestAnimationFrame(frame);
}

resizeCanvas();
resetRound();
requestAnimationFrame(frame);
