# ThermalCore

How much does a variometer's lag, dead time, noise and total-energy error cost
a glider pilot trying to centre a thermal? ThermalCore attacks the question
three ways, all built on one shared model:

1. **Theory**: a first-harmonic model of centring with a lagged instrument
   ([spec/centring-theory.md](spec/centring-theory.md)).
2. **Simulation**: a Python reference model that runs thousands of seeded
   flights with a model pilot ([analysis/](analysis/)).
3. **Sandbox**: a browser game where a human flies the same physics with a
   choice of instruments, and every flight can be exported for analysis ([web/](web/)).

## Repository layout

| Path | Contents |
| --- | --- |
| `spec/model.md` | Equations, units, assumptions and the normative step order |
| `spec/centring-theory.md` | Derivation of the centring rate with a lagged instrument |
| `spec/params/` | Shared parameter files: thermal, glider, turbulence, vario, pilot |
| `spec/schemas/` | JSON Schemas for the parameter files |
| `analysis/thermalcore/` | Python reference model, pilot, simulation, metrics, theory |
| `analysis/scripts/` | Sweeps, golden-vector generator, params sync |
| `analysis/results/` | Output of the first lag sweep (figures, CSV, summary) |
| `web/` | The explorer (`explorer.html`: compare varios and centring techniques, no flying), the cockpit explorer (`cockpit.html`: the same flights in real time, seen and heard from the cockpit), `src/catalog.js` (presets both share), the game (`index.html`, `main.js`, `style.css`), `src/physics.js` and `src/pilots.js` (ports of the model and of the pilots, metrics and theory), `src/params.js` (generated) |
| `testdata/golden/` | Reference trajectories that the JS port must reproduce |
| `testdata/logs/` | A flight log written by the game's own log code, replayed by the Python tests |
| `testdata/pilots/` | Reference centring runs of every pilot technique, which `web/src/pilots.js` must reproduce |

The Python package is the reference. `web/src/physics.js` follows the same
step order line for line, and `node --test "web/test/*.test.js"` replays the golden
trajectories through it. The worst observed difference is 1.4e-12 m.
`web/src/pilots.js` reproduces the Python centring runs of every pilot
technique (`testdata/pilots`) to 3e-13.

## Quick start

**Explorer.** Open `web/explorer.html` in a browser (no build, no server).
Pick up to three variometer and technique combinations; it simulates 12
flights of each and plots altitude gained and offset from the core, with the
first-harmonic prediction beside the simulated numbers, and animates the
first flight of each combination in a loop, one panel each. The scenario
can add the thermal's radial flow (horizontal gusts a TE vario reads as
lift), each vario has a gust-rejection setting and an optional second-order
filter, and each pilot can also use the seat of the pants.

**Cockpit explorer.** Open `web/cockpit.html` (no build, no server). The same
flights as the explorer (same model, presets and seeds), stepped in real time
(x1 to x8) and seen from the cockpit: horizon, fields and cumulus that turn
and bank with the glider, a DG-style T panel (airspeed, the chosen vario,
altimeter, compass, a flight computer with a moving map), vario audio (panel
switch or button), an optional red needle of an ideal vario laid over the
cockpit vario (panel switch IDEAL; the ideal vario is a simulation reference,
also shown outside the cockpit), the other configurations' gliders flying the
same air with their height relative to yours, and a map of the lift and the
tracks, in the thermal's frame or over the ground.

**Game.** No build and no dependencies: open `web/index.html` in a browser, or
serve the `web/` folder over HTTP (better for the audio). On Cloudflare Pages,
set the build output directory to `web`.

URL options: `?seed=123` fixes the seed for every round (same launch, same
turbulence), `?vario=<id>` and `?turb=<id>` preselect presets by their file
name in `spec/params`.

**Analysis.**

```bash
cd analysis
pip install -e ".[plots,test]"
python scripts/sweep_lag.py          # ~10 s, writes analysis/results/
python scripts/sweep_frozen.py       # ~1 min, frozen-turbulence study
python scripts/sweep_switch.py       # ~3 min, narrow-thermal switch technique
python scripts/sweep_realistic.py    # ~3 min, amorphous / evolving thermals and wind (centring-theory section 20)
python -m pytest                     # model, theory, golden, log, schema tests

# one of your own flights (key E in the game):
python scripts/analyse_flight.py path/to/thermalcore_<vario>_seed<seed>.json --png flight.png
```

**After editing anything in `spec/params`**, regenerate the browser copy and
the golden vectors, then run both test suites:

```bash
python analysis/scripts/sync_params.py
python analysis/scripts/make_golden.py
node web/test/make_fixture_log.js
python analysis/scripts/make_pilot_fixtures.py
node --test "web/test/*.test.js" && (cd analysis && python -m pytest)
```

## First results

From `analysis/results/` (LS1-f at 360 kg, 45° bank, MVP thermal, model pilot
starting 60 m off-centre):

- The theory predicts the simulated centring rate to within about 10 %. The
  offset decays at σ = λ₀|H| cos Δψ, where Δψ is the total phase lag of the
  instrument and pilot at the turn frequency (17 s period).
- Centring fails once Δψ reaches 90°: for example τ = 3 s with 1 s of dead
  time, or τ = 4 s with 0.5 s.
- A filter only pays off when the raw rate signal is very noisy. Out-of-band
  noise is already averaged out by the circle itself. With 1–3 m/s of raw
  noise per 20 Hz sample, τ ≈ 0.5–1.5 s is best; at lower noise, less lag is
  always better.
- Without total-energy compensation, the pilot's own speed changes feed back
  into the vario. The model pilot then gets stuck cycling bank between about
  22° and 59°.
- **Frozen turbulence** (structure fixed in space, crossed on every lap)
  sets where the pilot ends up. The circle settles where the field's first
  harmonic cancels the thermal's: a median offset of 10 m at σ = 0.3 m/s
  and 20 m at σ = 0.6 m/s (L = 40 m), whatever the lag. The theory predicts
  it within 16 %. At that point the climb is as good as centred on the true
  core. With short-scale structure (L = 25 m), a vario with no lag makes the
  bank jitter and loses 0.08–0.14 m/s; τ ≈ 1–2 s is better. That is the lag
  optimum, and it comes from the air, not from sensor noise.

Pilot parameters, the turbulence levels and the vario presets are
assumptions, not measurements. See the **[assume]** marks in `spec/model.md`.

## The game

You fly an LS-1f with one control, bank angle, and you have 120 seconds to
climb as high as you can. The point is that your variometer is **late**:
learning to fly the lift rather than the needle is the whole skill of centring.

A perfectly centred circle at 45° climbs at about **1.0 m/s** in the default
thermal, which is about **120 m** over a full round. Realistically, the first
20–30 seconds go on finding and centring the core.

### Controls

| Key | Action |
| --- | --- |
| <kbd>←</kbd> | Roll left / steepen a left turn |
| <kbd>→</kbd> | Roll right / steepen a right turn |
| <kbd>Space</kbd> | Launch, or fly again after a round |
| <kbd>R</kbd> | Restart with a new starting position |
| <kbd>V</kbd> | Next variometer preset (between rounds) |
| <kbd>T</kbd> | Next turbulence level (between rounds): `calm`, `moderate`, `rough`, `frozen_light`, `frozen_strong`, `none` |
| <kbd>E</kbd> | Export the flight log as JSON |
| <kbd>M</kbd> | Mute or unmute the audio vario |
| <kbd>B</kbd> | Blind mode — hide the thermal entirely and fly on instruments |
| <kbd>L</kbd> | Overlay a second needle showing the *true* total-energy climb rate |

The glider holds whatever bank you leave it at, like a real one. Release both
keys and it keeps circling; press the opposite key to roll back out. It flies
at a fixed margin above the stall speed, so it speeds up as you steepen
(80 km/h wings level, 95 km/h at 45°).

### Variometer presets

| Id | What it is |
| --- | --- |
| `mvp_tau1p5` | The original MVP vario: first-order lag, τ = 1.5 s |
| `fast_digital` | τ = 0.5 s, 0.25 s dead time, light noise, 0.1 m/s display steps |
| `classic_needle` | τ = 1.5 s, 0.3 s dead time, 1 Hz needle dynamics |
| `slow_tau3_td1` | τ = 3 s, 1 s dead time: should be nearly impossible to centre with |
| `uncompensated_tau1` | τ = 1 s, no total-energy compensation: stick thermals |
| `ideal` | No lag and no noise, for reference |

These are illustrative instruments, not models of specific products.

The audio vario is synthesised with the Web Audio API. In lift it plays an
interrupted tone that rises in pitch and beep rate with the climb. Below
−1 m/s it plays a continuous low tone, and in between it is silent. That
silent band is what makes entering lift audible without looking down.

### Flight log

<kbd>E</kbd> downloads `thermalcore_<vario>_seed<seed>.json` (format
`thermalcore-flight-log` v2). It holds:

- the seed and the full parameter set;
- the launch state and every change of roll command, with its step number;
- 10 Hz samples of position, height, bank, heading, airspeed, air-mass
  vertical speed, true TE climb, vario reading and roll input.

`analysis/scripts/analyse_flight.py` re-flies it exactly at 120 Hz with the
Python model. It then reports the climb ratio, time to centre and residual
offset, plus a first fit of the Reichmann law to how you used the needle.

The `frozen_*` turbulence levels add a lift pattern that is fixed in space
and invisible on the map. You meet the same bumps on every lap, as in a
real thermal.

### Reading the display

The view is top-down and **north-up**, with the camera trailing the glider. A
track-up view would rotate your circles and make them impossible to judge.

- **Ground track** — coloured by the climb rate you actually flew, green in lift
  and red in sink, fading with age. When one side of your circle is green and the
  opposite side red, the core is towards the green side.
- **Dashed circle** — where your current bank angle will take you.
- **Thermal** — deliberately faint: a warm glow over the core, a cool halo over
  the sink ring, and dust circulating faster near the centre. Enough to hunt
  with, not enough to centre with. <kbd>B</kbd> hides it completely.
- **Wingtips** — the green tip marks the direction of bank.

## Centring, briefly

1. **Do not turn straight away.** Fly until the needle rises, then keep going a
   second or two more — the lift is ahead of the reading.
2. **Roll into 45°.** Shallow circles drift out of the core; very steep ones cost
   more in sink than they win in lift.
3. **Find where the needle peaks.** Note the point on the circle where it reads
   best. The real lift was about a quarter of a circle *before* that.
4. **Shift the circle that way.** Straighten briefly on the opposite side, or
   shallow the turn for a couple of seconds, then re-establish 45°.
5. **Repeat.** Each lap should show a smaller difference between the best and
   worst readings. When the needle stops changing round the circle, you are
   centred.

### Centring, briefly

1. **Do not turn straight away.** Fly until the needle rises, then keep going a
   second or two more — the lift is ahead of the reading.
2. **Roll into 45°.** Shallow circles drift out of the core; very steep ones cost
   more in sink than they win in lift.
3. **Find where the needle peaks.** The real lift was earlier on the circle,
   by the instrument's phase lag. For the MVP vario on a 17 s circle that is
   atan(ωτ) ≈ 29°, about a twelfth of a turn. Your own reaction time and roll
   response add to it.
4. **Shift the circle that way.** Straighten briefly on the opposite side, or
   shallow the turn for a couple of seconds, then re-establish 45°.
5. **Repeat.** Each lap should show a smaller difference between the best and
   worst readings. When the needle stops changing round the circle, you are
   centred.
