// Writes testdata/logs/fixture_v2.json: a sandbox-format flight log produced by
// the same physics.js and log helpers as the game, flown by a scripted
// bang-bang "pilot" on the arrow keys. analysis/tests replays it in Python.
//   node web/test/make_fixture_log.js
'use strict';

const fs = require('node:fs');
const path = require('node:path');
const P = require('../src/physics.js');
const params = require('../src/params.js');

const DT = 1 / 120;
const SEED = 2024;
const p = {
  thermal: params.thermal.mvp_gauss_ring,
  glider: params.glider.ls1f_360kg,
  turbulence: params.turbulence.frozen_light,
  vario: params.vario.classic_needle,
};
const f = P.createFlight(p, DT, SEED);
const start = P.gameStart(f, SEED, 190, 1000);

const events = [];
const samples = [];
let last = 0;
let logTimer = 0;
const steps = Math.round(120 / DT);
for (let k = 0; k < steps; k++) {
  // fly straight 7 s, then hold ~45 deg right; flatten briefly whenever the
  // needle has improved over the last 0.5 s (a crude human-like Reichmann rule)
  const t = f.t;
  let target = 0;
  if (t > 7) target = 45 * P.DEG;
  if (t > 7 && f.__prev !== undefined && f.display - f.__prev > 0.04) target = 30 * P.DEG;
  if (k % 60 === 0) f.__prev = f.display;
  const err = target - f.phi;
  const cmd = Math.abs(err) > 2 * P.DEG ? Math.sign(err) : 0;
  if (cmd !== last) { events.push([f.k, cmd]); last = cmd; }
  P.step(f, cmd * f.gd.roll_rate_max);
  logTimer += DT;
  if (logTimer >= 0.1 - 1e-9) { logTimer = 0; samples.push(P.logRow(f, cmd)); }
}
const doc = P.logDocument({
  exported: '2026-12-18T00:00:00.000Z', flight: f, logInterval: 0.1,
  round: { duration_s: 120, elapsed_s: 120, phase: 'finished' },
  start, startOffset: 190, rollEvents: events, samples,
});
const out = path.join(__dirname, '..', '..', 'testdata', 'logs', 'fixture_v2.json');
fs.writeFileSync(out, JSON.stringify(doc) + '\n');
console.log(`wrote ${out}: ${samples.length} samples, ${events.length} roll events, h ${f.h.toFixed(1)} m`);
