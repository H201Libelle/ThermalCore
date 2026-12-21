// Shared catalogue (src/catalog.js): every instrument and technique the pages offer
// builds a flight that the cockpit page can step in real time.
'use strict';
const test = require('node:test');
const assert = require('node:assert');

globalThis.TCParams = require('../src/params.js');
globalThis.TCPhysics = require('../src/physics.js');
const P = require('../src/pilots.js');
require('../src/catalog.js');
const CAT = globalThis.TCCatalog;

const scenario = (extra) => Object.assign({
  thermal: 'mvp_gauss_ring', turbulence: 'moderate', bank: 45, d0: 60, radial: 0, speedLaw: 'dyn', kappa: 0.5, tResp: 3, svBand: 5,
  shape: 'round', shapeSeed: 1, wind: 0, drift: 0.5, windDir: 'head', start: 'away', miss: 50, threshold: 1.0, lead: 300
}, extra);

for (const s of [scenario({}), scenario({ shape: 'evolving', wind: 6, windDir: 'core_side', thermal: 'narrow_strong', start: 'circling' })]) {
  test(`every catalogue vario and technique flies (${s.shape}, wind ${s.wind})`, () => {
    const env = { thermal: CAT.thermalFor(s), glider: CAT.gliderFor(s), turbulence: globalThis.TCParams.turbulence[s.turbulence] };
    const opts = { dt: 1 / 60, d0: s.d0, entry: CAT.entryFor(s), windRelative: s.wind > 0 ? s.windDir : null };
    const flights = [];
    for (const v of CAT.VARIOS) flights.push([v.id, 'reichmann_default', v.make()]);
    for (const t of CAT.TECHS) flights.push(['ilec_sn10_filtered', t.id, CAT.VARIOS.find((v) => v.id === 'ilec_sn10_filtered').make()]);
    for (const [vid, tid, vario] of flights) {
      const pilot = CAT.pilotFor(JSON.parse(JSON.stringify(globalThis.TCParams.pilot[tid])), s);
      const ses = P.centringStart(Object.assign({}, env, { vario }), pilot, 1, opts);
      for (let k = 0; k < 20 * 60; k++) P.centringStep(ses);
      for (const key of ['x', 'y', 'h', 'v', 'phi', 'chi', 'display', 'w_te']) {
        assert.ok(Number.isFinite(ses.f[key]), `${vid} / ${tid}: ${key} = ${ses.f[key]}`);
      }
    }
  });
}
