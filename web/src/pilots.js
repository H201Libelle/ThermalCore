/* ============================================================================
 * ThermalCore pilots — JavaScript port of analysis/thermalcore/pilot.py,
 * sim.centring_run, the centring metrics and the first-harmonic theory
 * (analytic.py), for one flight at a time. Python is the reference;
 * web/test/pilots.test.js checks this file against testdata/pilots/*.json.
 *
 * Needs TCPhysics (src/physics.js). No DOM access: runs in the browser
 * (window.TCPilots) and under Node (module.exports).
 * ========================================================================== */

(function (root) {
  'use strict';

  const PHYS = (typeof module !== 'undefined' && module.exports) ? require('./physics.js') : root.TCPhysics;
  const { G0, DEG, TWO_PI } = PHYS;

  const val = (o, k, d) => (o[k] === undefined || o[k] === null ? d : o[k]);
  const round = (x) => Math.floor(x + 0.5);

  /* ------------------------------------------------------------ the pilot */

  /** Technique pilot (pilot.TechniquePilot): Reichmann, asymmetric, level term, one-shot tighten, feel, switch. */
  function createPilot(p, dt, turnPeriod) {
    const tau = p.derivative_tau_s;
    if (!(tau > 0)) throw new Error('derivative_tau_s must be > 0');
    const tg = p.tighten || null;
    const sw = p.switch || null;
    if (sw) {
      const trig = val(sw, 'trigger', 'memory'), src = val(sw, 'source', 'vario');
      if (trig !== 'memory' && trig !== 'level') throw new Error(`unknown switch trigger ${trig}`);
      if (src !== 'vario' && src !== 'seat') throw new Error(`unknown switch source ${src}`);
      if (trig === 'level' && src !== 'vario') throw new Error('the level trigger needs source "vario"');
    }
    const kLev = val(p, 'level_gain_rad_per_ms', 0);
    const needMean = kLev !== 0 || (tg && tg.reference !== 'absolute') || !!sw;
    if (needMean && !(turnPeriod > 0)) throw new Error('turnPeriod is needed for the level term / relative trigger');
    const nd = round(p.reaction_delay_s / dt);
    const nw = round(val(p, 'level_wait_s', 0) / dt);
    const tauF = val(p, 'feel_tau_s', 0.5);
    if (!(tauF > 0)) throw new Error('feel_tau_s must be > 0');
    const kFeel = val(p, 'feel_gain_rad_per_ms2', 0);
    const pl = {
      dt,
      sign: p.turn_direction === 'right' ? 1 : -1,
      phi0: p.bank_nominal_deg * DEG,
      phiMin: p.bank_min_deg * DEG,
      phiMax: p.bank_max_deg * DEG,
      kOpen: val(p, 'gain_open_rad_per_ms2', p.gain_rad_per_ms2),
      kClose: val(p, 'gain_close_rad_per_ms2', p.gain_rad_per_ms2),
      kLev,
      tauD: tau,
      alphaD: 1 - Math.exp(-dt / tau),
      nd, nw,
      tauR: p.roll_tau_s,
      useTruth: p.uses === 'truth',
      kFeel,
      hasFeel: kFeel !== 0,
      tauF,
      alphaF: 1 - Math.exp(-dt / tauF),
      feelThr: val(p, 'feel_threshold_ms2', 0),
      hasTighten: !!tg,
      tThr: tg ? tg.threshold_ms : Infinity,
      tAbs: !!tg && tg.reference === 'absolute',
      tBank: tg ? tg.bank_deg * DEG : 0,
      tAfter: tg ? round(tg.after_s / dt) : 0,
      nm: needMean ? Math.max(1, round(turnPeriod / dt)) : 1,
      bufLen: nd + 1,
      levLen: nd + nw + 1,
      hasSwitch: !!sw
    };
    if (sw) {
      Object.assign(pl, {
        swAfter: val(sw, 'after_turns', 3) * 2 * Math.PI,
        swTbank: val(sw, 'tight_bank_deg', 60) * DEG,
        swTgain: val(sw, 'tight_gain_rad_per_ms2', 0.1),
        swTdv: val(sw, 'tight_speed_kmh', 0) / 3.6,
        swPbank: val(sw, 'probe_bank_deg', 40) * DEG,
        swPgain: val(sw, 'probe_gain_rad_per_ms2', 0.1),
        swPturns: val(sw, 'probe_turns', 2) * 2 * Math.PI,
        swAntic: val(sw, 'anticipation_s', 1.5),
        swMem: val(sw, 'trigger', 'memory') === 'memory',
        swThr: val(sw, 'level_threshold_ms', 0.8),
        swSeat: val(sw, 'source', 'vario') === 'seat',
        swLost: val(sw, 'lost_turns', 1.0)
      });
      // memory: the last two nominal turns
      pl.swN = Math.ceil(2 * pl.nm);
    }
    resetPilot(pl, 0);
    return pl;
  }

  /** w0: first perceived reading; seat0: first w_seat of the feel channel (default 0). */
  function resetPilot(pl, w0, seat0 = 0) {
    pl.z = w0;
    pl.zf = seat0;
    pl.feelBuf = new Float64Array(pl.bufLen);
    pl.lastFeel = 0;
    pl.buf = new Float64Array(pl.bufLen);
    pl.levBuf = new Float64Array(pl.levLen);
    pl.sigBuf = new Float64Array(pl.bufLen);
    pl.mbuf = new Float64Array(pl.nm).fill(w0);
    pl.msum = w0 * pl.nm;
    pl.i = 0;
    pl.phiBase = pl.phi0;
    pl.tightened = false;
    pl.tTighten = NaN;
    pl.lastRate = 0;
    pl.lastLev = 0;
    pl.cruising = false;
    pl.tEntry = NaN;
    pl.iTurn = 0;
    pl.entryThr = Infinity;
    pl.entryToward = true;
    pl.core = [0, 0];
    if (pl.hasSwitch) {
      pl.zs = pl.zf;
      pl.seatBuf = new Float64Array(pl.bufLen);
      pl.srcHist = new Float64Array(pl.swN);
      pl.chiHist = new Float64Array(pl.swN);
      pl.swPhase = 0;          // 0 Reichmann, 1 probe, 2 tight
      pl.swArmed = false;
      pl.swArmedAcc = 0;       // heading turned since armed (rad)
      pl.swAcc = 0;            // heading turned in the current phase (rad)
      pl.swChiPrev = NaN;
      pl.swTarget = 0;
      pl.swErrPrev = NaN;
      pl.swRef = 0;
      pl.swM = 1;              // samples in one tight turn
      pl.swSum = 0;            // running sum of the signal over the last swM samples
      pl.swTin = 0;            // time since the roll-in (s)
      pl.swCount = 0;          // roll-ins so far
      pl.swTfirst = NaN;       // first roll-in (s)
      pl.swTimeTight = 0;      // time in the tight phase (s)
    }
  }

  /** Fly wings level until the perceived reading exceeds thresholdMs, then turn toward/away from the core's side. */
  function beginEntry(pl, thresholdMs, direction, core) {
    if (direction !== 'toward' && direction !== 'away') throw new Error(`unknown entry direction ${direction}`);
    pl.cruising = true;
    pl.entryThr = thresholdMs;
    pl.entryToward = direction === 'toward';
    pl.core = [core[0], core[1]];
  }

  const mod = (a, n) => ((a % n) + n) % n;
  /** numpy's float remainder (np.mod): fmod, then + n when the signs differ. */
  const pyMod = (a, n) => { const r = a % n; return (r !== 0 && (r < 0) !== (n < 0)) ? r + n : r; };

  /** Mean of the perceived signal over the switch memory and the heading of its first harmonic
   * (TechniquePilot._memory): sequential sums, newest sample first. */
  function swMemory(pl, i) {
    const nwin = Math.min(i + 1, pl.swN);
    let sum = 0;
    for (let k = 0; k < nwin; k++) sum += pl.srcHist[mod(i - k, pl.swN)];
    const mean = sum / nwin;
    let sx = 0, cx = 0;
    for (let k = 0; k < nwin; k++) {
      const j = mod(i - k, pl.swN);
      const dev = pl.srcHist[j] - mean;
      sx += dev * Math.sin(pl.chiHist[j]);
      cx += dev * Math.cos(pl.chiHist[j]);
    }
    return [mean, Math.atan2(sx, cx)];
  }

  /** Pablo's switch technique, one step (TechniquePilot._switch_step); levR: level after the reaction delay. */
  function switchStep(pl, f, levR) {
    const i = pl.i;
    const seat = f.w_air + f.w_gust;
    pl.zs = pl.zs + (seat - pl.zs) * pl.alphaD;
    pl.seatBuf[i % pl.bufLen] = pl.zs;
    const seatD = pl.seatBuf[mod(i - pl.nd, pl.bufLen)];
    const sigD = pl.sigBuf[mod(i - pl.nd, pl.bufLen)];
    const src = pl.swSeat ? seatD : sigD;
    pl.srcHist[i % pl.swN] = src;
    pl.chiHist[i % pl.swN] = f.chi;

    const chi = f.chi;
    if (Number.isNaN(pl.swChiPrev)) pl.swChiPrev = chi;
    const dchi = pyMod(chi - pl.swChiPrev + Math.PI, 2 * Math.PI) - Math.PI;
    pl.swChiPrev = chi;
    const active = !pl.cruising;
    if (active) pl.swAcc = pl.swAcc + Math.abs(dchi);
    pl.swArmedAcc = active && pl.swArmed ? pl.swArmedAcc + Math.abs(dchi) : 0;
    pl.swTimeTight = pl.swTimeTight + (active && pl.swPhase === 2 ? pl.dt : 0);

    // arm after the Reichmann turns (phase 0) or the probe turns (phase 1)
    const need = pl.swPhase === 0 ? pl.swAfter : pl.swPturns;
    if (active && !pl.swArmed && pl.swPhase !== 2 && pl.swAcc >= need) {
      const [mean, chiPk] = swMemory(pl, i);
      const wTurn = Math.abs(G0 * Math.tan(f.phi) / f.v);
      pl.swTarget = chiPk - pl.sign * wTurn * pl.swAntic;
      pl.swRef = mean;
      pl.swArmed = true;
      pl.swErrPrev = NaN;
    }

    // roll-in
    const memErr = pyMod(pl.sign * (chi - pl.swTarget) + Math.PI, 2 * Math.PI) - Math.PI;
    const cross = pl.swErrPrev < 0 && memErr >= 0 && Math.abs(memErr) < 0.5 * Math.PI;
    const levelFire = levR > pl.swThr || (cross && pl.swArmedAcc >= 2 * Math.PI);
    const fire = active && pl.swArmed && (pl.swMem ? cross : levelFire);
    pl.swErrPrev = pl.swArmed ? memErr : NaN;
    if (fire) {
      if (!pl.swMem) pl.swRef = swMemory(pl, i)[0];
      pl.swPhase = 2;
      pl.swArmed = false;
      // one tight turn, from the steady airspeed at the tight bank
      const vT = PHYS.speedOf(f.gd, pl.swTbank) + pl.swTdv;
      const tTT = 2 * Math.PI * vT / (G0 * Math.tan(pl.swTbank));
      pl.swM = Math.min(Math.max(Math.floor(tTT / pl.dt + 0.5), 1), pl.swN - 1);
      let s = 0;
      for (let k = 0; k < pl.swM; k++) s += pl.srcHist[mod(i - k, pl.swN)];
      pl.swSum = s;
      pl.swTin = 0;
      pl.swCount += 1;
      if (Number.isNaN(pl.swTfirst)) pl.swTfirst = i * pl.dt;
    }

    // lost: averaged over the last tight turn, the signal is below the reference -> probe turns
    const tight = active && pl.swPhase === 2;
    const old = pl.srcHist[mod(i - pl.swM, pl.swN)];
    if (tight && !fire) pl.swSum = pl.swSum + src - old;
    if (tight) pl.swTin = pl.swTin + pl.dt;
    const tCheck = pl.swLost * pl.swM * pl.dt;
    if (tight && pl.swTin >= tCheck && pl.swSum / pl.swM < pl.swRef) {
      pl.swPhase = 1;
      pl.swAcc = 0;
    }
    // the turn count of phase 0 starts at the turn-in
    if (pl.cruising) pl.swAcc = 0;
  }

  /** Roll-rate command (rad/s) for flight f. Same operations as TechniquePilot.command. */
  function command(pl, f) {
    const wp = pl.useTruth ? f.w_te : f.display;
    pl.z = pl.z + (wp - pl.z) * pl.alphaD;
    const rate = (wp - pl.z) / pl.tauD;
    const j = pl.i % pl.nm;
    const old = pl.mbuf[j];
    pl.mbuf[j] = pl.z;
    pl.msum = pl.msum + (pl.z - old);
    const lev = pl.z - pl.msum / pl.nm;

    pl.buf[pl.i % pl.bufLen] = rate;
    pl.levBuf[pl.i % pl.levLen] = lev;
    pl.sigBuf[pl.i % pl.bufLen] = pl.z;
    const rateD = pl.buf[mod(pl.i - pl.nd, pl.bufLen)];
    const levW = pl.levBuf[mod(pl.i - pl.nd - pl.nw, pl.levLen)];
    if (pl.hasTighten) {
      const levR = pl.levBuf[mod(pl.i - pl.nd, pl.levLen)];
      const sigR = pl.sigBuf[mod(pl.i - pl.nd, pl.bufLen)];
      const probe = pl.tAbs ? sigR : levR;
      if (!pl.tightened && !pl.cruising && pl.i - pl.iTurn >= pl.tAfter && probe > pl.tThr) {
        pl.tightened = true;
        pl.tTighten = pl.i * pl.dt;
      }
      pl.phiBase = pl.tightened ? pl.tBank : pl.phi0;
    }
    if (pl.cruising) {
      const sigE = pl.sigBuf[mod(pl.i - pl.nd, pl.bufLen)];
      if (sigE > pl.entryThr) {
        const dx = pl.core[0] - f.x, dy = pl.core[1] - f.y;
        const toward = Math.sin(f.chi) * dy - Math.cos(f.chi) * dx < 0 ? 1 : -1;
        pl.sign = pl.entryToward ? toward : -toward;
        pl.tEntry = pl.i * pl.dt;
        pl.iTurn = pl.i;
        pl.cruising = false;
      }
    }
    let feelD = 0;
    if (pl.hasFeel) {
      const seat = f.w_air + f.w_gust;
      pl.zf = pl.zf + (seat - pl.zf) * pl.alphaF;
      let acc = (seat - pl.zf) / pl.tauF;
      acc = Math.sign(acc) * Math.max(Math.abs(acc) - pl.feelThr, 0);
      pl.feelBuf[pl.i % pl.bufLen] = acc;
      feelD = pl.feelBuf[mod(pl.i - pl.nd, pl.bufLen)];
      pl.lastFeel = feelD;
    }
    if (pl.hasSwitch) switchStep(pl, f, pl.levBuf[mod(pl.i - pl.nd, pl.levLen)]);
    pl.i += 1;
    pl.lastRate = rateD;
    pl.lastLev = levW;

    let kd = rateD > 0 ? pl.kOpen : pl.kClose;
    if (pl.hasSwitch) {
      if (pl.swPhase === 1) { kd = pl.swPgain; pl.phiBase = pl.swPbank; }
      else if (pl.swPhase === 2) { kd = pl.swTgain; pl.phiBase = pl.swTbank; }
      f.dvCmd = pl.swPhase === 2 ? pl.swTdv : 0;
    }
    const mag = pl.hasFeel
      ? Math.min(pl.phiMax, Math.max(pl.phiMin, pl.phiBase + pl.kLev * levW - kd * rateD - pl.kFeel * feelD))
      : Math.min(pl.phiMax, Math.max(pl.phiMin, pl.phiBase + pl.kLev * levW - kd * rateD));
    return ((pl.cruising ? 0 : pl.sign * mag) - f.phi) / pl.tauR;
  }

  /* ------------------------------------------------------- centring run */

  function circleCentre(f) {
    const omega = G0 * Math.tan(f.phi) / f.v;
    const r = Math.abs(omega) > 1e-6 ? f.v / omega : NaN;
    return [f.x + r * Math.cos(f.chi), f.y - r * Math.sin(f.chi)];
  }

  /**
   * sim.centring_run for one seed: start circling at nominal bank with the
   * circle centre d0 from the core (bearing and phase from stream 3).
   */
  /**
   * Start a centring flight that is advanced one step at a time (centringStep):
   * the same set-up as sim.centring_run, so a real-time page flies exactly the
   * flights that centringRun records. Returns the session {f, pl, th, ...}.
   */
  function centringStart(params, pilotP, seed, opts = {}) {
    const dt = val(opts, 'dt', 1 / 60);
    const d0 = val(opts, 'd0', 60);
    const f = PHYS.createFlight(params, dt, seed);
    const th = params.thermal;
    const sign = pilotP.turn_direction === 'right' ? 1 : -1;
    const phiNom = sign * pilotP.bank_nominal_deg * DEG;
    const vNom = PHYS.speedOf(f.gd, phiNom);
    const periodNom = TWO_PI * vNom / (G0 * Math.abs(Math.tan(phiNom)));
    const pl = createPilot(pilotP, dt, periodNom);

    const st = PHYS.makeRng(PHYS.streamSeed(seed, PHYS.STREAM_START));
    const beta = TWO_PI * st.uniform();
    const chi0 = TWO_PI * st.uniform();
    const cx0 = th.centre_m[0] + d0 * Math.sin(beta);
    const cy0 = th.centre_m[1] + d0 * Math.cos(beta);
    const phi0 = pl.sign * pl.phi0;
    const v = PHYS.speedOf(f.gd, phi0);
    const rSigned = v / (G0 * Math.tan(phi0) / v);
    const entry = opts.entry || null;
    const side = chi0 < Math.PI ? 1 : -1;              // core right (+1) or left (-1) of the track
    if (opts.windRelative !== undefined && opts.windRelative !== null) {
      // sim.centring_run wind_relative: the wind turns with the geometry
      const wr = opts.windRelative;
      const rel = typeof wr === 'string' ? { head: 0, tail: 180, core_side: 90 * side, far_side: -90 * side }[wr] : +wr;
      if (rel === undefined) throw new Error(`unknown windRelative ${wr}`);
      const deg = beta * (180 / Math.PI) + rel;
      f.windFrom = ((deg % 360) + 360) % 360;
    }
    if (!entry) {
      PHYS.reset(f, cx0 - rSigned * Math.cos(chi0), cy0 + rSigned * Math.sin(chi0), chi0, phi0, 0, null);
    } else {
      // straight-in approach (sim.centring_run entry): track bearing beta, core right (+1) or left (-1)
      const hx = Math.sin(beta), hy = Math.cos(beta), nx = Math.cos(beta), ny = -Math.sin(beta);
      PHYS.reset(f, th.centre_m[0] - side * entry.miss_m * nx - entry.lead_m * hx,
        th.centre_m[1] - side * entry.miss_m * ny - entry.lead_m * hy, beta, 0, 0, null);
    }
    resetPilot(pl, pl.useTruth ? f.w_te : f.display, f.w_air + f.w_gust);
    if (entry) beginEntry(pl, entry.threshold_ms, entry.direction, th.centre_m);

    const r0 = Math.abs(rSigned);
    const wCentred = PHYS.thermalW(th, th.centre_m[0] + r0, th.centre_m[1]) - PHYS.sinkOf(f.gd, v, phi0);
    const turnPeriod = TWO_PI * r0 / v;
    return { f, pl, th, entry, d0, wCentred, turnPeriod };
  }

  /** One step of a session from centringStart: the pilot commands, the flight moves. */
  function centringStep(s) {
    PHYS.step(s.f, command(s.pl, s.f));
  }

  function centringRun(params, pilotP, seed, opts = {}) {
    const dt = val(opts, 'dt', 1 / 60);
    const duration = val(opts, 'duration', 120);
    const recordDt = val(opts, 'recordDt', 0.1);
    const ses = centringStart(params, pilotP, seed, opts);
    const { f, pl, th, entry, d0, wCentred, turnPeriod } = ses;

    const steps = Math.round(duration / dt);
    const every = Math.max(1, Math.round(recordDt / dt));
    const rec = { t: [], cx: [], cy: [], d: [], h: [], phi: [], display: [], w_te: [], x: [], y: [], v: [], phase: [] };
    const record = () => {
      const [cx, cy] = circleCentre(f);
      const dx = cx - th.centre_m[0];
      const dy = cy - th.centre_m[1];
      rec.t.push(f.t); rec.cx.push(dx); rec.cy.push(dy); rec.d.push(Math.hypot(dx, dy));
      rec.h.push(f.h); rec.phi.push(f.phi); rec.display.push(f.display); rec.w_te.push(f.w_te);
      rec.x.push(f.x - th.centre_m[0]); rec.y.push(f.y - th.centre_m[1]);
      rec.v.push(f.v); rec.phase.push(pl.hasSwitch ? pl.swPhase : 0);
    };
    record();
    for (let i = 0; i < steps; i++) {
      centringStep(ses);
      if ((i + 1) % every === 0) record();
    }
    if (entry) {
      // no circle until the turn is established: |bank| first reaches 0.8 of nominal after the turn-in
      let k = 0;
      while (k < rec.t.length && !(rec.t[k] >= pl.tEntry && Math.abs(rec.phi[k]) >= 0.8 * pl.phi0)) {
        rec.cx[k] = NaN; rec.cy[k] = NaN; rec.d[k] = NaN; k++;
      }
    }
    return Object.assign(rec, {
      wCentred, turnPeriod, dtRecord: every * dt, windFrom: f.windFrom, tTighten: pl.tTighten, tEntry: pl.tEntry, d0: entry ? NaN : d0,
      nRollins: pl.hasSwitch ? pl.swCount : 0, tFirstRollin: pl.hasSwitch ? pl.swTfirst : NaN,
      tTight: pl.hasSwitch ? pl.swTimeTight : 0
    });
  }

  /* ----------------------------------------------------------- metrics */

  /** Trailing average over one turn (metrics.turn_average); NaN until the window holds a full turn of finite samples. */
  function turnAverage(x, dtRec, period) {
    const w = Math.max(1, Math.round(period / dtRec));
    const out = new Array(x.length).fill(NaN);
    let s = 0, c = 0;
    for (let i = 0; i < x.length; i++) {
      if (Number.isFinite(x[i])) { s += x[i]; c++; }
      if (i >= w && Number.isFinite(x[i - w])) { s -= x[i - w]; c--; }
      if (i >= w && c === w) out[i] = s / w;
    }
    return out;
  }

  function firstCrossing(t, y, level) {
    for (let i = 1; i < y.length; i++) {
      if (y[i] < level) {
        const y0 = y[i - 1];
        if (Number.isNaN(y0)) return t[i];
        return t[i - 1] + (t[i] - t[i - 1]) * (y0 - level) / (y0 - y[i]);
      }
    }
    return NaN;
  }

  /** Per-flight metrics (metrics.summarise). */
  function summarise(run, dTarget = 20, tail = 30) {
    const t = run.t;
    const n = t.length;
    const dbar = turnAverage(run.d, run.dtRecord, run.turnPeriod);
    const duration = t[n - 1] - t[0];
    const climb = (run.h[n - 1] - run.h[0]) / duration;
    // reference offset: d0, or for an entry run the first turn-averaged offset after the turn-in
    const ref = Number.isFinite(run.d0) ? run.d0 : (dbar.find(Number.isFinite) ?? NaN);
    const t07 = firstCrossing(t, dbar, 0.7 * ref);
    const t03 = firstCrossing(t, dbar, 0.3 * ref);
    let s = 0, c = 0;
    for (let i = 0; i < n; i++) if (t[i] >= t[n - 1] - tail && !Number.isNaN(dbar[i])) { s += dbar[i]; c++; }
    return {
      gain: run.h[n - 1] - run.h[0],
      climb,
      climbRatio: climb / run.wCentred,
      tTarget: firstCrossing(t, dbar, dTarget),
      dTail: c ? s / c : NaN,
      decayRate: Math.log(0.7 / 0.3) / (t03 - t07),
      dbar
    };
  }

  /* ------------------------------------------------ first-harmonic theory */

  const cx = (re, im = 0) => ({ re, im });
  const cmul = (a, b) => cx(a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re);
  const cdiv = (a, b) => { const d = b.re * b.re + b.im * b.im; return cx((a.re * b.re + a.im * b.im) / d, (a.im * b.re - a.re * b.im) / d); };
  const cadd = (a, b) => cx(a.re + b.re, a.im + b.im);
  const cexpj = (th) => cx(Math.cos(th), Math.sin(th));

  /** Describing-function gain of a dead zone of half-width x * A on a sinusoid of amplitude A. */
  function deadZoneGain(x) {
    if (x <= 0) return 1;
    if (x >= 1) return 0;
    return 1 - (2 / Math.PI) * (Math.asin(x) + x * Math.sqrt(1 - x * x));
  }

  function turnState(gd, phi) {
    const v = PHYS.speedOf(gd, phi);
    const omega = G0 * Math.tan(phi) / v;
    return { V: v, omega, R: v / omega, period: TWO_PI / omega };
  }

  function dkappaDphi(gd, phi) {
    if (gd.mode === 'constant_cl' && (gd.kappa ?? 1) !== 1) return speedTerms(gd, phi, 0, 1).kap.re;
    return gd.mode === 'constant_cl' ? G0 * Math.cos(phi) / (gd.v1 * gd.v1) : G0 / (Math.cos(phi) ** 2 * gd.v0 * gd.v0);
  }

  /**
   * Curvature, sink and TE slopes per radian of bank as complex gains at frequency w
   * (analytic.speed_terms): the airspeed relaxes to V*(phi) with time constant t_resp,
   * so its part of each slope passes through 1 / (1 + j w t_resp).
   */
  function speedTerms(gd, phi, w, kte) {
    const ds = 1e-5;
    const tr = gd.t_resp || 0;
    const kp = gd.kappa ?? 1;
    const dv = gd.mode === 'constant_cl' ? (PHYS.speedOf(gd, phi + ds) - PHYS.speedOf(gd, phi - ds)) / (2 * ds) : 0;
    const v = PHYS.speedOf(gd, phi);
    if (tr === 0 && kp === 1) {
      const cs = (sinkOfPhi(gd, phi + ds) - sinkOfPhi(gd, phi - ds)) / (2 * ds);
      return { kap: cx(dkappaDphi(gd, phi)), cs: cx(cs), cte: cx((1 - kte) * v * dv / G0) };
    }
    const n = 1 / Math.cos(phi);
    const t = Math.tan(phi);
    const lag = cdiv(cx(1), cx(1, w * tr));
    const kap = cadd(cx(G0 * n * n / (v * v)), cmul(lag, cx(-2 * G0 * t / (v * v * v) * dv)));
    const cs = cadd(cx(gd.B * 2 * n * n * t / v), cmul(lag, cx((3 * gd.A * v * v - gd.B * n * n / (v * v)) * dv)));
    const cte = cmul(lag, cx((1 - kte) * v * dv / G0));
    return { kap, cs, cte };
  }

  function sinkOfPhi(gd, phi) {
    const v = PHYS.speedOf(gd, phi);
    return PHYS.sinkOf(gd, v, phi);
  }

  function thermalProfile(th, r) { return PHYS.thermalW(th, th.centre_m[0] + r, th.centre_m[1]); }

  /** H(jw) of vario + pilot chain (analytic.chain_for), without gains and the ideal derivative. */
  function chainFreq(vario, pilotP, dt, omega, extraDelay = 0) {
    let td = round(pilotP.reaction_delay_s / dt) * dt + extraDelay;
    const lags = [pilotP.derivative_tau_s, pilotP.roll_tau_s].filter((x) => x > 0);
    let needle = null;
    if (vario) {
      const s = PHYS.varioSteps(vario, dt);
      td += s.nd * dt + 0.5 * s.m * dt;
      if (vario.tau_s > 0) lags.push(vario.tau_s);
      if (vario.needle) needle = [TWO_PI * vario.needle.natural_freq_hz, vario.needle.damping];
    }
    let h = cexpj(-omega * td);
    for (const tau of lags) h = cdiv(h, cx(1, omega * tau));
    if (needle) {
      const [wn, z] = needle;
      h = cmul(h, cdiv(cx(wn * wn), cx(wn * wn - omega * omega, 2 * z * wn * omega)));
    }
    return h;
  }

  /**
   * Linearised centring theory for the whole family (spec/centring-theory.md):
   * K = H (k_L e^{-jw T_w} - jw k_mean), K_F = -jw k_F H_F (feel),
   * sigma = -1/2 R V kappa_phi Im[(G_v K + G_F K_F) / (1 + K (c_s + jw c_te))] - D/2,
   * G_v = G - (1 - gust_rejection) g_te, G_F = G - g_te, g_te = -(V^2/g) d(u_r/r)/dr at R (the zoom of
   * holding airspeed while the air changes along the path, analytic.radial_gust), D the divergence of
   * the radial flow at R. Reduces to lambda0 |H_eff| cos(dpsi) for Reichmann.
   * Also returns the closed-form climb ratio of a round (centring theory 1.).
   */
  function predict(params, pilotP, opts = {}) {
    const dt = val(opts, 'dt', 1 / 60);
    const gd = PHYS.deriveGlider(params.glider);
    const phi0 = pilotP.bank_nominal_deg * DEG;
    const ts = turnState(gd, phi0);
    const w = ts.omega;
    const hh = 1e-3;
    const G = -(thermalProfile(params.thermal, ts.R + hh) - thermalProfile(params.thermal, ts.R - hh)) / (2 * hh);
    const h2 = 0.5;
    const w0 = thermalProfile(params.thermal, ts.R);
    const wp = thermalProfile(params.thermal, ts.R + h2);
    const wm = thermalProfile(params.thermal, ts.R - h2);
    const lap = (wp - 2 * w0 + wm) / (h2 * h2) + (wp - wm) / (2 * h2) / ts.R;
    const truth = pilotP.uses === 'truth';
    const vario = truth ? null : params.vario;
    const kMean = 0.5 * (val(pilotP, 'gain_open_rad_per_ms2', pilotP.gain_rad_per_ms2) + val(pilotP, 'gain_close_rad_per_ms2', pilotP.gain_rad_per_ms2));
    const kL = val(pilotP, 'level_gain_rad_per_ms', 0);
    const H = chainFreq(vario, pilotP, dt, w);
    const Hl = chainFreq(vario, pilotP, dt, w, round(val(pilotP, 'level_wait_s', 0) / dt) * dt);
    const K = cadd(cmul(Hl, cx(kL)), cmul(H, cx(0, -w * kMean)));
    const { kap, cs, cte } = speedTerms(gd, phi0, w, truth ? 1 : params.vario.te_compensation);
    // radial flow (analytic.radial_flow, radial_gust): steady zoom + zoom in phase with the lift harmonic + advection
    const th = params.thermal;
    const urPk = th.radial_flow_ms || 0;
    const urOf = (r) => {
      const sg = th.core_sigma_m;
      return urPk * sg * (1 - Math.exp(-r * r / (2 * sg * sg))) / (PHYS.RADIAL_PEAK * r);
    };
    let ur = 0, div = 0, gustBias = 0, gTe = 0;
    if (urPk !== 0) {
      const sg = th.core_sigma_m;
      const e = Math.exp(-ts.R * ts.R / (2 * sg * sg));
      ur = urOf(ts.R);
      div = urPk * e / (PHYS.RADIAL_PEAK * sg);
      const hr = 1e-3 * ts.R;
      const fR = ur / ts.R;
      const fp = (urOf(ts.R + hr) / (ts.R + hr) - urOf(ts.R - hr) / (ts.R - hr)) / (2 * hr);
      const kz = ts.V * ts.V / G0;
      gustBias = -kz * fR;
      gTe = -kz * fp;
    }
    const rej = truth ? 1 : val(params.vario, 'gust_rejection', 0);
    const gV = G - (1 - rej) * gTe;
    const gF = G - gTe;
    const kF = val(pilotP, 'feel_gain_rad_per_ms2', 0);
    let Kf = cx(0);
    let nDz = NaN, floor = NaN;
    const d0 = val(opts, 'd0', 60);
    if (kF) {
      const tauF = val(pilotP, 'feel_tau_s', 0.5);
      let hf = cexpj(-w * round(pilotP.reaction_delay_s / dt) * dt);
      for (const tau of [tauF, pilotP.roll_tau_s].filter((x) => x > 0)) hf = cdiv(hf, cx(1, w * tau));
      Kf = cmul(hf, cx(0, -w * kF));
      // perception dead zone: describing-function gain at the felt amplitude of an offset d0
      const thr = val(pilotP, 'feel_threshold_ms2', 0);
      const perM = w * Math.abs(gF) / Math.hypot(1, w * tauF);
      nDz = thr > 0 && perM > 0 ? deadZoneGain(thr / (perM * d0)) : 1;
      floor = perM > 0 ? thr / perM : Infinity;
      Kf = cmul(Kf, cx(nDz));
    }
    // kap is complex when the airspeed lags the bank (model.md 4.2): its phase is a lead
    let T = cdiv(cadd(cmul(K, cx(gV)), cmul(Kf, cx(gF))), cadd(cx(1), cmul(K, cadd(cs, cmul(cx(0, w), cte)))));
    let coef = 0.5 * ts.R * ts.V * kap.re;
    if (kap.im !== 0) { T = cmul(T, kap); coef = 0.5 * ts.R * ts.V; }
    const sigma = -coef * T.im - 0.5 * div;
    // angle of the equivalent Reichmann correction: T = |T| e^{j(-90deg - dpsi)}
    const dpsi = -Math.atan2(T.re, -T.im);
    const duration = val(opts, 'duration', 120);
    const wc = w0 - sinkOfPhi(gd, phi0);
    const loss = sigma > 0 ? d0 * d0 * Math.abs(lap) * (1 - Math.exp(-2 * sigma * duration)) / (8 * sigma) : NaN;
    return {
      V: ts.V, omega: w, R: ts.R, period: ts.period, G, laplacian: lap, wCentred: wc,
      sigma, dpsiDeg: dpsi / DEG, precession: -coef * T.re, uR: ur, divergence: div, gVario: gV, gustBias, gFeel: gF, feelGainFactor: nDz, feelFloorM: floor,
      lossM: lap < 0 ? loss : NaN,
      ratioTheory: lap < 0 && sigma > 0 ? 1 - loss / (wc * duration) + gustBias / wc : NaN
    };
  }

  const TCPilots = { createPilot, resetPilot, beginEntry, command, centringStart, centringStep, circleCentre, centringRun, turnAverage, summarise, predict, chainFreq, turnState };

  if (typeof module !== 'undefined' && module.exports) module.exports = TCPilots;
  else root.TCPilots = TCPilots;
})(typeof globalThis !== 'undefined' ? globalThis : this);
