// Pilot family, centring run and theory: JS port against the Python reference
// (testdata/pilots, written by analysis/scripts/make_pilot_fixtures.py).
'use strict';
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const P = require('../src/pilots.js');

const dir = path.join(__dirname, '..', '..', 'testdata', 'pilots');
const files = fs.readdirSync(dir).filter((f) => f.endsWith('.json')).sort();

for (const file of files) {
  const doc = JSON.parse(fs.readFileSync(path.join(dir, file), 'utf8'));
  test(`pilot case ${doc.case}`, () => {
    let worst = 0;
    doc.seeds.forEach((seed, j) => {
      const run = P.centringRun(doc.params, doc.pilot, seed, { dt: doc.dt, duration: doc.duration, d0: doc.d0, entry: doc.entry || null, windRelative: doc.wind_relative });
      if (doc.entry) assert.ok(Math.abs(run.tEntry - doc.t_entry[j]) < 1e-9, `${doc.case} t_entry ${run.tEntry} vs ${doc.t_entry[j]}`);
      const every = Math.round(1 / run.dtRecord);
      doc.t.forEach((t, i) => {
        const k = i * every;
        assert.ok(Math.abs(run.t[k] - t) < 1e-9, `time base ${run.t[k]} vs ${t}`);
        for (const [key, ref] of [['h', doc.h], ['d', doc.d], ['phi', doc.phi]]) {
          if (ref[j][i] === null) { assert.ok(Number.isNaN(run[key][k]), `${doc.case} ${key} at t=${t}: expected NaN`); continue; }
          const e = Math.abs(run[key][k] - ref[j][i]);
          worst = Math.max(worst, e);
          assert.ok(e < 1e-7, `${doc.case} seed ${seed} ${key} at t=${t}: ${run[key][k]} vs ${ref[j][i]}`);
        }
      });
      assert.ok(Math.abs(run.wCentred - doc.w_centred[j]) < 1e-12);
      if (doc.n_rollins) {
        assert.strictEqual(run.nRollins, doc.n_rollins[j], `${doc.case} roll-ins`);
        const tf = doc.t_first_rollin[j];
        if (tf === null) assert.ok(Number.isNaN(run.tFirstRollin));
        else assert.ok(Math.abs(run.tFirstRollin - tf) < 1e-9, `${doc.case} first roll-in ${run.tFirstRollin} vs ${tf}`);
      }
    });
    const pr = P.predict(doc.params, doc.pilot, { dt: doc.dt, duration: doc.duration, d0: doc.d0 });
    for (const k of ['sigma', 'dpsi_deg', 'precession', 'laplacian', 'G', 'ratio_theory']) {
      const js = { sigma: pr.sigma, dpsi_deg: pr.dpsiDeg, precession: pr.precession, laplacian: pr.laplacian, G: pr.G, ratio_theory: pr.ratioTheory }[k];
      const py = doc.predict[k];
      if (py === null) assert.ok(Number.isNaN(js), `${k}: expected NaN, got ${js}`);
      else assert.ok(Math.abs(js - py) <= 1e-9 * Math.max(1, Math.abs(py)), `${doc.case} predict ${k}: ${js} vs ${py}`);
    }
    test.diagnostic?.(`worst ${worst.toExponential(2)}`);
  });
}

test('a session stepped one step at a time flies the recorded run (cockpit view)', () => {
  const doc = JSON.parse(fs.readFileSync(path.join(dir, 'wind_core_side_winter.json'), 'utf8'));
  const opts = { dt: doc.dt, duration: doc.duration, d0: doc.d0, entry: doc.entry || null, windRelative: doc.wind_relative, recordDt: doc.dt };
  const seed = doc.seeds[0];
  const run = P.centringRun(doc.params, doc.pilot, seed, opts);
  const ses = P.centringStart(doc.params, doc.pilot, seed, opts);
  for (let k = 1; k < run.h.length; k++) {
    P.centringStep(ses);
    assert.strictEqual(ses.f.h, run.h[k]);
    assert.strictEqual(ses.f.display, run.display[k]);
  }
});
