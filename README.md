# ThermalCore

A 2D, top-down thermal centring trainer. You fly an LS-1f, you have one control
— bank angle — and you have 120 seconds to climb as high as you can.

The point is not the score. The point is that your variometer is **late**. Every
reading it gives you describes air the glider was in a second and a half ago, and
learning to fly the lift rather than the needle is the whole skill of centring.

## Objective

Find the thermal, centre your circle on its core, and gain as much altitude as
possible before the 120-second round expires.

A perfectly centred circle climbs at about **0.9 m/s**, which is roughly **110 m**
if you could hold it for the whole round. Realistically you will spend the first
20–30 seconds finding and centring the core, so anything above **+60 m** is a
good round and **+90 m** is an excellent one.

## Controls

| Key | Action |
| --- | --- |
| <kbd>←</kbd> | Roll left / steepen a left turn |
| <kbd>→</kbd> | Roll right / steepen a right turn |
| <kbd>Space</kbd> | Launch, or fly again after a round |
| <kbd>R</kbd> | Restart with a new starting position |
| <kbd>M</kbd> | Mute or unmute the audio vario |
| <kbd>B</kbd> | Blind mode — hide the thermal entirely and fly on instruments |
| <kbd>L</kbd> | Overlay a second needle showing the *true*, unlagged climb rate |

The glider holds whatever bank you leave it at, like a real one. Release both
keys and it keeps circling; press the opposite key to roll back out.

Sound is only started by a keypress or a click, because browsers will not let a
page open an audio context on its own.

## Running it

There is no build step and there are no dependencies:

```bash
git clone https://github.com/H201Libelle/ThermalCore.git
```

Then open `index.html` in any modern browser. Serving the folder over HTTP works
too, and is worth doing if you want the audio vario to behave consistently.

## The simulation

### Thermal

The air mass is a Gaussian lift core with a Gaussian ring of sink around it —
a plain Gaussian would only ever give lift, and real thermals are fed by air
that has to come down somewhere.

| Distance from core | Vertical speed of the air |
| --- | --- |
| 0 m | **+2.97 m/s** |
| 100 m | +1.41 m/s |
| 190 m | −0.85 m/s |
| 240 m | **−1.43 m/s** (worst sink) |
| 400 m | −0.27 m/s |

The core sits at a fixed position for the whole round; only your circle moves.
A small amount of low-frequency turbulence is layered on top so the needle never
sits perfectly still.

### Glider

The LS-1f is modelled with a simplified polar: **0.8 m/s** of sink with the wings
level. In a steady turn the wing carries a load factor of `n = 1 / cos φ`, and
holding the same lift coefficient the sink rate grows as `n^1.5`:

```
sink(φ) = 0.8 · (1 / cos φ)^1.5
```

so a 45° turn costs 1.35 m/s and a 60° turn costs 2.26 m/s. The horizontal path
is a coordinated turn at a constant 25 m/s:

```
ω = g · tan φ / V          radius = V / ω
```

which gives a 64 m circle at 45° and a 37 m circle at 60°. Altitude is integrated
from the difference between the air and the glider's own sink, on a fixed
1/120 s step.

The two effects fight each other, and that fight is the game: banking steeper
puts you nearer the core but costs more sink. The optimum is **45–50°**, which is
what glider pilots are taught. Circling at 30° gains almost nothing, and 60°
throws away half the climb.

### Variometer

The needle follows the true climb rate through a first-order lag with
**τ = 1.5 s**:

```
indicated += (true − indicated) · (1 − e^(−Δt/τ))
```

After 1.5 seconds it has moved 63% of the way to a new value; after 4.5 seconds,
95%. At a 16-second circle that is most of a quarter turn — so the lift the vario
reports is lift you have already flown past.

This is why rolling in the moment the needle rises is a mistake. Measured against
an autopilot flying on the lagged needle alone:

| Technique | Result |
| --- | --- |
| Roll in as soon as the needle rises | **−17 m** |
| Hold straight ~2 s longer, then roll into 45–50° | **+43 to +55 m** |
| Wait too long (4 s+) and turn late | **−8 m** |
| A perfectly centred circle, for reference | **+110 m** |

Press <kbd>L</kbd> to put the true climb rate on the face as a second needle and
watch how far ahead of the white one it runs.

The audio vario is synthesised with the Web Audio API: an interrupted tone in
lift that rises from 480 Hz to 1.6 kHz and from 2 to 10 beeps per second, a
continuous 200–240 Hz tone below −1 m/s, and silence in the weak band between —
which is what makes entering lift audible without looking down.

## Reading the display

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

## Files

| File | Contents |
| --- | --- |
| `index.html` | Page structure, canvas and instrument panel markup |
| `style.css` | Dark-mode cockpit styling and responsive layout |
| `main.js` | Physics, thermal model, rendering, variometer, audio and game loop |
