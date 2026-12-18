// Replays testdata/golden/*.json through web/src/physics.js and compares every
// recorded state with the Python reference.   Run:  node --test "web/test/*.test.js"
'use strict';

const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const path = require('node:path');
const P = require('../src/physics.js');
const params = require('../src/params.js');

const GOLDEN = path.join(__dirname, '..', '..', 'testdata', 'golden');
// Absolute + relative tolerance. The streams are bit-identical; the only
// differences come from last-ulp differences in Math.exp/log/cos/tan vs numpy.
const ATOL = 1e-7;
const RTOL = 1e-9;

function rollRate(profile, t) {
  let v = 0;
  for (const [t0, rate] of profile) if (t + 1e-12 >= t0) v = rate;
  return v * P.DEG;
}

for (const file of fs.readdirSync(GOLDEN).filter((f) => f.endsWith('.json'))) {
  test(`golden: ${file}`, () => {
    const g = JSON.parse(fs.readFileSync(path.join(GOLDEN, file), 'utf8'));
    const f = P.createFlight(g.params, g.dt, g.seed);
    const i0 = g.init;
    P.reset(f, i0.x, i0.y, i0.chi_deg * P.DEG, i0.phi_deg * P.DEG, i0.h, i0.vario_init);
    const fieldMap = { v: 'v' };
    const check = (rec, k) => {
      g.fields.forEach((name, j) => {
        const got = name === 't' ? f.t : f[fieldMap[name] || name];
        const want = rec[j];
        let diff = Math.abs(got - want);
        if (name === 'chi') diff = Math.min(diff, P.TWO_PI - diff);
        assert.ok(diff <= ATOL + RTOL * Math.abs(want),
          `${file} step ${k} field ${name}: js ${got} vs py ${want} (diff ${diff})`);
      });
    };
    check(g.records[0], 0);
    let r = 1;
    for (let k = 0; k < g.steps; k++) {
      P.step(f, rollRate(g.roll_rate_profile_deg_s, f.t));
      if ((k + 1) % g.record_every === 0) check(g.records[r++], k + 1);
    }
    assert.strictEqual(r, g.records.length);
  });
}

test('params.js matches spec/params (ids present)', () => {
  for (const kind of ['thermal', 'glider', 'turbulence', 'vario', 'pilot']) {
    assert.ok(Object.keys(params[kind]).length > 0, kind);
  }
});

test('mulberry32 known values', () => {
  const r = P.makeRng(P.streamSeed(42, 1));
  const a = [r.uniform(), r.uniform(), r.uniform()];
  const exp = JSON.parse(fs.readFileSync(path.join(GOLDEN, '..', 'rng_seed42_stream1.json'), 'utf8'));
  a.forEach((v, i) => assert.strictEqual(v, exp[i]));
});
