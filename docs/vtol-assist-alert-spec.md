# Spec: VTOL conversion-corridor awareness for the Yaapu telemetry script

Target repo: `~/IdeaProjects/FrskyTelemetryScript` (Yaapu ArduPilot telemetry script).
Radio: **FrSky Tandem X20RS**, 800x480, Ethos -> the `ETHOS/c800x480` tree. Every line number
below is from that tree at `6a0bb43`.
Aircraft: VTOL Scout, MatekH7A3-Wing tilt-tricopter, ArduPlane 4.7.3 (`d9c5097c`).
Written 2026-12-28 from the two flights of that date.

Every figure below was read this session: from the raw logs
`/Users/evol/Downloads/2026_12_28-16_33_24.bin` and `...-16_46_34.bin`, from ArduPilot at
commit `d9c5097c` (the hash in those logs' own `MSG` line), or from this repo's Lua source at
`6a0bb43`. Nothing is quoted from memory.

---

## Acceptance

The owner's words, 2026-12-28:

> "What this would be is an alert given to us that we've reached our QAssist speed. Probably
> plus some safety margin. The idea here is if QAssist is enabled I could slow down until
> Qassist is about to kick in. When I hear the alert from the telemetry I could flip the switch
> to qloiter. This also gives a good alert that I'm slowing down to much and qassist is about to
> kick on."

**The outcome is that he hears the alert with enough time left to move the switch.** Not that an
alert exists, not that a threshold is configurable, not that the speed is displayed. He hears
it, and he still has time.

That makes **warning time the acceptance measurement**, and it has to be measured in flight
against the `Transition started airspeed` message in the log: the alert must fire, and he must
have acted, before that line appears. A spec that only proves "the sound plays when airspeed is
below N" has substituted a proxy and is not done.

**Verification is the owner's flight.** It cannot be ticked by an agent. One hover-circuit flight
with assist enabled, the alert armed, and the log read afterwards for the interval between the
alert condition becoming true and `Transition started airspeed`.

---

## 1. NOT BUILDABLE, and why — read this before scoping anything

### 1.1 Nacelle angle is not in the telemetry stream

The FrSky SPort passthrough protocol carries 17 frame types
(`AP_Frsky_SPort_Passthrough.h:62-80`): status text, attitude and range, GPS lat/lon, vel and
yaw, AP status, GPS status, home, two batteries, parameters, RPM, terrain, wind, waypoint, user
data. **None carries tilt, nacelle angle, or transition state.** There is no servo-output frame.

So anything that needs to know where the nacelles are — a corridor display, a "nacelle limit"
tone, a conversion-progress bar — **cannot be built in this repo alone.** It needs an ArduPilot
change first (a new passthrough frame, or `UDATA`), which is upstream work on a flight
controller, not a Lua change.

**Do not approximate it from flight mode.** The mode number *is* available
(`AP_Frsky_SPort_Passthrough.cpp:574`, 5 bits in 0x5001), and it is not the same thing: measured
on `16_33_24`, the nacelles moved through three complete transition cycles **inside one
continuous FBWA mode** with no mode change at all, because Q_ASSIST was driving them. A corridor
indicator derived from mode would have shown nothing during the exact events it exists to show.

### 1.2 What the V-22 actually has is a display, not a tone

The owner asked whether the V-22's nacelle/conversion limit alerts could be mimicked. Checked
rather than assumed, and the answer changes the design:

- The corridor is a **speed-versus-nacelle-angle schedule**, shown as a band on the PFD with the
  current nacelle angle positioned inside it. Approximate pairings reported by a pilot account:
  30° ≈ 130 KCAS, 60° ≈ 110 KCAS, 80° ≈ 80 KCAS.
- It is **enforced by the flight computer**, not advised. The computer will not let the nacelles
  come back up until airspeed is below a limit, and will not let them go fully down until
  airspeed is above one.
- **No documented list of cockpit tones tied to nacelle angle or corridor edges was found.** The
  one well-documented aural alert on this subject is "Sink Rate" — a simultaneous light and
  voice added after a 1992 crash, firing at about half the vortex-ring-vulnerable descent rate.

Sources are mixed quality: a pilot feature in Vertical, GlobalSecurity, Simple Flying, a
Smithsonian piece, and a FlightGear project. The corridor figures disagree between them (one
gives a ~100-knot-wide corridor, another 40–120 knots) and vary with configuration and altitude.
**Treat none of the numbers as authoritative** — they are here to establish the *shape* of the
thing, not its values.

So "mimic the V-22" means **build a display**, and the display needs §1.1's missing data.

### 1.3 ArduPlane already enforces this airframe's corridor

There is no corridor for the pilot to bust, which is why an *advisory* corridor would be
decoration. Measured on `16_46_34`, four of four forward transitions:

| | airspeed wait | 45°→90° ramp | total |
|---|---|---|---|
| 1 | 10.1 s | 3.0 s | 13.2 s |
| 2 | 9.0 | 3.0 | 12.0 |
| 3 | 7.6 | 3.0 | 10.6 |
| 4 | 7.7 | 3.0 | 10.7 |

The nacelles ramp to `Q_TILT_MAX` = 45° and **park there for 4–6 s** until airspeed reaches 12
m/s, then complete.

**The trailing 3.0 s is not a timer.** `Q_TRANSITION_MS` reads **5000** on this airframe and
never expired on any of the four: `Transition FW done` comes from the earlier `fully_fwd()`
branch (`ArduPlane/quadplane.cpp:1514-1527`), not from the TIMER state's own exit (`:1626-1633`).
`TILT.Tilt` goes 45.00 → 90.00 in that gap, and 45 / `Q_TILT_RATE_UP` = 45/15 = **3.000 s**,
matching to three decimals all four times. So `Q_TILT_RATE_UP` sets both ends of a transition
here and `Q_TRANSITION_MS` sets neither.

Going the other way, `Q_BACKTRANS_MS` = 3000 ms ramps a pitch *ceiling* from
`MAX(last_fw_nav_pitch_cd, 0)` to `min(Q_A_ANGLE_MAX 30°, PTCH_LIM_MAX_DEG 20°)` at 6.67 deg/s
(`ArduPlane/quadplane.cpp:4578-4595`); measured `ATT.DesPitch` at +1/+2/+3 s was **+4.7, +11.3,
+18.0** — 6.6 and 6.7 deg/s, identical on all four, which is a clip, not a response.

**The firmware is already the corridor.** What the pilot lacks is not a limit; it is *notice*.

---

## 2. BUILDABLE TODAY: the Q_ASSIST speed alert

### 2.1 Airspeed does reach the radio — but not where the script looks

`AP_Frsky_SPort_Passthrough.cpp:646-676`, frame 0x5005 (`VEL_YAW`):

```c
hspeed_m = _ahrs.groundspeed();                       // default
airspeed_estimate_true = AP::ahrs().airspeed_TAS(airspeed_m);
bool option_airspeed_enabled = (_frsky_parameters->_options & OPTION_AIRSPEED_AND_GROUNDSPEED) != 0;
if (airspeed_estimate_true && (!option_airspeed_enabled || _passthrough.send_airspeed)) {
    hspeed_m = airspeed_m;                            // airspeed wins
}
velandyaw |= prep_number(roundf(hspeed_m * 10), 2, 1) << VELANDYAW_XYVEL_OFFSET;   // bits 9..16, dm/s
if (airspeed_estimate_true && option_airspeed_enabled && _passthrough.send_airspeed) {
    velandyaw |= 1U << VELANDYAW_ARSPD_OFFSET;        // bit 28
}
```

**This is the defect that would make the feature silently never fire, so it is stated first.
It is a Lua defect, not a parameter gap.** Corrected 2026-12-28; the earlier text in this
section treated it as a parameter question and that framing was wrong. See §7.7.

At the shipped default the firmware **already puts airspeed in the speed field**, on every
frame, unconditionally: line `:663` above reads `if (airspeed_estimate_true &&
(!option_airspeed_enabled || _passthrough.send_airspeed)) hspeed_m = airspeed_m;`, so with the
option off, airspeed wins. The default is already the wanted behaviour, and it delivers the
field at the full 250 ms period, which is the feed §2.2's predictor depends on.

What the firmware does **not** do at that default is set bit 28: `:671` sets it only in the
alternating mode. So the field holds a correct airspeed and the flag that would name it is
absent. The script reads bit 28 to decide what the field is
(`ETHOS/c800x480/SD/scripts/yaaputelemetry/lib/utils.lua:156-163`):

```lua
if libs.utils.bitExtract(data,28,1) == 1 then
  status.telemetry.airspeed = libs.utils.bitExtract(data,10,7) * (10^libs.utils.bitExtract(data,9,1))
else
  status.telemetry.hSpeed   = libs.utils.bitExtract(data,10,7) * (10^libs.utils.bitExtract(data,9,1))
end
if status.airspeedEnabled == 0 then
  status.airspeedEnabled = libs.utils.bitExtract(data,28,1)
end
```

**Measured on this aircraft: `ARSPD_TYPE = 1.0`**, so the sensor is real and `airspeed_TAS`
returns true, and the speed field therefore carries airspeed on every frame. Therefore, as he
flies today:

- his true airspeed arrives in the **`hSpeed`** variable,
- `status.telemetry.airspeed` stays at its initialised **0**,
- `status.airspeedEnabled` stays **0**.

An alert written against `status.telemetry.airspeed` would compare against 0 forever and **never
sound**. An alert written against `hSpeed` is reading the right number, but the script has no
way to know that: a script cannot distinguish this aircraft from one with no airspeed sensor
sending genuine groundspeed in the same field. **That is why the owner tells the script, rather
than the script guessing.**

**Requirement A — the script must not infer the speed type from bit 28 alone.**

- Add a per-model config item meaning **"this aircraft reports airspeed in the 0x5005 speed
  field"**, default **off**.
- With it **on**, the 0x5005 speed field feeds the alert whether or not bit 28 is set, and the
  screen **labels it airspeed**.
- With it **off**, behaviour is **unchanged from today**.
- **Keep reading bit 28.** When it *is* set it still correctly identifies the field. Frame
  **0x50F2** (`utils.lua:287-291`) still sets `airspeedEnabled = 1` directly; that frame is
  **not sent by ArduPilot** — a grep of `libraries/AP_Frsky_Telem/` at `d9c5097c` finds no
  `0x50F2` — so it is some other firmware's extension. The config is an **additional source of
  truth, not a replacement** for either.
- **Whichever path resolves it, the screen says which number is guarding him.** One word next to
  the value is enough.

**No flight-controller parameter is in scope here.** Nothing in this feature requires changing
one, and none is recommended.

### 2.2 A fixed speed margin buys almost no time — measured

This is the part that decides the design, and it falsifies the obvious implementation.

`Q_ASSIST_SPEED = 11.176` m/s (read from both logs; `AIRSPEED_MIN = 12.0`). Measured decay rate
in the 4 s before each of the three assist triggers on `16_33_24`, with the warning time a fixed
speed margin would actually have bought:

| trigger | where | decay | +0.5 m/s | +1.0 | +1.5 | +2.0 m/s |
|---|---|---|---|---|---|---|
| t=360.1 | **airborne, 46.3 m** | **−2.63 m/s²** | 0.19 s | 0.38 s | 0.57 s | **0.76 s** |
| t=475.1 | on the ground, touch-and-go | −0.31 | 1.63 | 3.27 | 4.90 | 6.53 |
| t=530.9 | on the ground, final rollout | −0.92 | 0.54 | 1.09 | 1.63 | 2.18 |

**On the one airborne case — the only one that matters for the stated outcome — a 2 m/s margin
gives him 0.76 seconds.** That is not enough to hear a sound and move a switch. The two generous
rows are both ground rollouts, where he does not need the alert.

The frame rate compounds it: `set_scheduler_entry(VEL_YAW, 400, 250)`
(`AP_Frsky_SPort_Passthrough.cpp:132`), and the third argument is `min_period_ms`
(`AP_RCTelemetry.h:89-95`), so 0x5005 arrives **at best every 250 ms**. At −2.63 m/s² the
airspeed falls **0.66 m/s between consecutive frames** — a 2 m/s margin is three frames wide.

**Requirement B — alert on predicted time-to-threshold, not on a speed.**

Hold a short history of (timestamp, airspeed), estimate the decay rate, and fire when

```
(airspeed - Q_ASSIST_SPEED) / decay_rate  <  warning_seconds
```

with `warning_seconds` configurable. A fixed *time* is what he asked for in substance — "about to
kick in" is a time, not a speed.

**Requirement C — keep a floor, and say why.** A pure rate predictor goes silent in the case
where he is already slow and *not* decelerating, which is exactly the state he wants to hold
while he reaches for the switch. So the alert fires on **either** the predicted time **or** a
plain speed floor, whichever comes first. Both thresholds configurable; neither given a value
here.

**Requirement D — the rate estimate must be honest about its noise.** At 4 Hz, over 3 samples,
with speed quantised to 0.1 m/s by the frame format (`prep_number(..., 2, 1)`, dm/s), a rate
estimate is coarse. Specify the window, require a minimum sample count before the predictor is
allowed to fire at all, and fall back to Requirement C's floor until it has one. **A false alert
on this is not harmless** — it trains him to ignore the sound that is supposed to save the
airframe.

### 2.3 The threshold cannot be read from the aircraft

`Q_ASSIST_SPEED` is not in the passthrough stream. Frame 0x5007 (`PARAM`) exists but carries a
fixed small set, not arbitrary parameters. So the threshold is **configured on the radio and can
drift out of step with the aircraft.**

**Requirement E — show the configured threshold on screen** wherever the alert's state is shown,
so a mismatch is visible rather than silent. It is the pilot's job to keep them in step; the
script's job is to not hide which number it is using.

### 2.4 Reuse the existing alarm machinery — it already has these semantics

`utils.checkAlarm(level, value, idx, sign, sound, delay)`
(`lib/utils.lua:514`) already provides, for a type-0
(min) alarm:

- **self-arming**: it stays quiet until `value` has first risen above `level`
  (`utils.lua:535-537`), so it does not nag on the bench or during taxi — it arms when he gets
  up to speed and fires on the way back down. This is precisely the wanted behaviour and should
  not be reimplemented.
- **reset on landing**: all non-battery alarms reset when `status.timerRunning == 0`
  (`utils.lua:519-532`).
- **repeat with a period**: `status.conf.repeatAlertsPeriod`, default 10.

The min-altitude alert is the exact template:

```lua
libs.utils.checkAlarm(status.conf.minAltitudeAlert, alt, 1, -1, "minalt", status.conf.repeatAlertsPeriod)
```

**Requirement F — the speed floor (Requirement C) is a new type-0 alarm in that table**, not new
control flow. The predictor (Requirement B) needs its own path because `checkAlarm` compares a
value against a level, but it should feed the same sound and the same repeat period.

**Requirement G — gate on altitude, NOT on the script's existing airborne flag.** The obvious
gate does not work, and this was measured rather than assumed.

Two of the three assist firings on `16_33_24` happened **on the ground** — at `RelHomeAlt`
**-1.0 m** (the touch-and-go, 10-11 m/s groundspeed) and **-0.7 m** (the final rollout). Without
a gate the alert fires on every rollout and he learns to ignore it.

The script's own gate is `status.timerRunning`, set from `status.telemetry.landComplete`
(`main.lua:600`), which is bit 7 of 0x5001 — and in firmware that bit is
`AP_Notify::flags.flying` (`AP_Frsky_SPort_Passthrough.cpp:579`, `AP_FLYING_OFFSET` = 7 at `:49`),
so despite the Copter-era name it means *flying*, not *landed*.

**Measured from `STAT` on `16_33_24`: `isFlying` stayed 1 through both ground events.** Through
the whole touch-and-go (`isFlyProb` 1.00 at -2 s, 0 s, +2, +4, +6, +10, +20 s) and through the
final rollout for a further 6 s, only reaching 0 at about **+20 s** — roughly twenty seconds
after the wheels were down. It read 0 on just 130 of 1,879 rows for the entire flight.

So `timerRunning` would have suppressed **neither** ground firing. `checkAlarm`'s built-in reset
is still wanted for its landing reset, but it is not the airborne gate this alert needs.

Gate on **`status.telemetry.homeAlt`** instead — relative home altitude from 0x5004, signed, 0.1 m
resolution (`utils.lua:206`). This matches the standing rule for this airframe: classify by
relative altitude, never by current, speed or a flying flag. The threshold is configurable and no
value is proposed; note only that both suppressed events sat **below zero**, so the gate has real
margin to work with.

### 2.5 Assist state is not in telemetry either

The alert is only meaningful when assist is enabled, and **the script cannot tell.** On
`16_33_24` the switch was `RC10` at a constant 1495 µs across all 9,349 `RCIN` samples
(`RC10_OPTION = 82`, `ASSIST_ENABLED`); on `16_46_34` a constant 982 µs (`ASSIST_DISABLED`).
Neither the aux-function state nor `Q_ASSIST_SPEED` crosses the link.

**Requirement H — read the switch locally.** The radio owns that channel's position, so the
script can read the same source it transmits. Scope it as: the alert's enable is a configurable
radio source, defaulting to off. Do not infer it from telemetry.

---

## 3. Buildable, cheap, and most of the V-22 value: name the transition messages

He already hears something at transition completion. Measured, that is **not** a transition
sound — it is the generic message beep.

ArduPlane emits, all at `MAV_SEVERITY_INFO` (6):

| message | source |
|---|---|
| `Transition started airspeed %.1f` | `ArduPlane/quadplane.cpp:1500` |
| `Transition airspeed reached %.1f` | `ArduPlane/quadplane.cpp:1587` |
| `Transition FW done` | `ArduPlane/quadplane.cpp:1527` |

These arrive as 0x5000 status text and go through `utils.pushMessage(severity, msg)`
(`utils.lua:946-957`, the sound at `:954`), which plays `"../" .. status.mavSeverity[severity][1]` — for severity 6
that is the **`INF`** sound. Every informational message on the aircraft plays the same file. He
is hearing "a message arrived", not "transition complete".

Measured timings these messages would announce, on `16_46_34`: forward transition 10.6–13.2 s
(§1.3), back transition **6.04, 6.03, 6.01, 6.00 s** from the mode change to nacelles at 0°, over
55–67 m of ground track. The slope is a constant **−15.0 deg/s** and the ramp spans 89.95°, so
89.95/15 = **5.997 s** is the arithmetic those four match — `Q_TILT_RATE_UP` = 15 and nothing
else. (`Q_TILT_RATE_DN = 0` is a **sentinel**, not a setting: `tiltrotor.cpp:161-165` reads
`if (up || max_rate_down_dps <= 0) rate = max_rate_up_dps;`, so one number governs both
directions. No value proposed for either.)

**Requirement I — match those three strings and play distinct sounds.** Spoken transition state
is the part of the V-22 experience that is actually reachable without a firmware change, and it
is a string match plus three `.wav` files. It gives him "transition started", "airspeed
reached", "forward flight" as separate events instead of three identical dings.

**Requirement J — do not special-case by string matching alone without a fallback.** The text is
not an API; it changes between firmware releases. Unmatched text must keep today's behaviour
exactly.

---

## 4. Where the code goes

All in `ETHOS/c800x480/SD/scripts/yaaputelemetry/`, following `minAltitudeAlert` as the worked
example. Five touch points in `main.lua`:

| | line | what |
|---|---|---|
| 1 | `:156` | config default in the `conf` table (next to `repeatAlertsPeriod = 10` at `:155`) |
| 2 | `:401-413` | one new row in the `alarms` table, **type 0 (min)**, appended after `--TERRAIN` |
| 3 | `:622` | the `checkAlarm` call, in `checkEvents()` |
| 4 | `:1463` | `form.addNumberField` on the config page |
| 5 | `:1650-1651` and `:1707` | `storageToConfig` read and `storage.write` |

**The block at `:620-630` is not an airborne gate.** It is wrapped in
`if status.showMinMaxValues == false`, which only silences alarms while the min/max view is up.
See Requirement G: the airborne gate has to be added, not inherited.

Parsing and sound changes land in `lib/utils.lua` — 0x5005 at `:152-163`, `checkAlarm` at `:514`,
`playSound` at `:421`, `pushMessage` at `:946`.

Audio is shared across resolutions:
`ETHOS/common/SD/scripts/yaaputelemetry/audio/<lang>/`, with `en`, `de`, `fr` and `it` present. A
new sound needs at minimum an `en` file; a missing file fails quietly.

**Ship to the X20RS tree only, unless asked otherwise.** The other trees exist (`c480x320` is the
X18, `c480x272` the Horus X10s/X12s, plus seven OTX/EdgeTX resolutions) and the three Ethos
`utils.lua` copies are **not identical** — three different md5s at `6a0bb43` — so a change
backported to them must be diffed against each, never copy-pasted. Last commits: `ETHOS`
2026-06-09, `OTX_ETX` 2026-06-25.

## 5. What this spec deliberately does not do

- **Proposes no parameter value, and asks for no parameter change.** Not `Q_ASSIST_SPEED`, not
  `Q_TILT_RATE_UP`, not `Q_TRANS_DECEL`, not `Q_BACKTRANS_MS`. Two airframes in this fleet were
  destroyed by parameter advice. Where a parameter is named, the firmware behaviour and the
  measured log value are given and the number is left to the owner.
- **Proposes no manoeuvre.** Section 2.2's warning-time measurement comes from flights already
  flown.
- **Does not judge forward flight or the transitions themselves.** PR #724 holds that until at
  least five forward flights exist and trim is fixed. Sections 1.3 and 3 count and time them;
  they do not rate them.
- **Claims no figure not read this session.** Where a source is weak — the V-22 numbers in §1.2 —
  it says so rather than laundering a forum post into a requirement.

## 6. The one question to settle before any code

**Is the alert worth building if the best warning it can give on the case that matters is under
a second at a fixed margin, and a rate predictor on a 4 Hz quantised feed to beat that?**

Section 2.2 is the uncomfortable measurement. The honest options are: build it with the predictor
and accept tuning it against false alarms; build only the simple floor and accept that it mostly
confirms what already happened. **That is a judgement about his flying, not an engineering
choice, and it is his to make.**

**Answered 2026-12-28: build the predictor and the floor**, with the predictor switchable off by
config so a noisy first flight does not cost him the floor as well, and with Requirement D's
minimum sample count kept honest — a false alert trains him to ignore the sound, which is worse
than no alert. An earlier draft of this section offered changing a flight-controller parameter
or the frame rate as a third way out; that was never on the table and is struck. See §7.7.

---

## 7. Implementation notes, added 2026-12-28

Added when §2 and §3 were built on `typicalaimster/QAssist`. Every figure in this section was
read in that session from the same two logs, from ArduPilot at `d9c5097c`, from this repo, or
from a bench replay of the implemented code.

### 7.1 Re-verification of this spec

All of the repo-side and firmware-side figures above check out exactly:

- `ETHOS` `utils.lua` md5s at `6a0bb43`: `c800x480` `ee2d4cf1…`, `c480x320` `dd0a565b…`,
  `c480x272` `3a5940fe…` — three distinct values, as §4 states.
- `utils.lua:156-163`, `utils.lua:514`, `main.lua:155-156`, `main.lua:600`, `main.lua:622` all
  hold the lines §2 and §4 quote.
- At `d9c5097c`: the three transition strings sit at `quadplane.cpp:1500`, `:1527`, `:1587`
  exactly as §3 lists them; `AP_FLYING_OFFSET` is 7; `set_scheduler_entry(VEL_YAW, 400, 250)` is
  at `AP_Frsky_SPort_Passthrough.cpp:132` and `min_period_ms` is its third parameter;
  `tiltrotor.cpp:161-165` holds the `Q_TILT_RATE_DN` sentinel; a grep of
  `libraries/AP_Frsky_Telem/` still finds no `0x50F2`.
- From `16_33_24`'s `PARM`: `Q_ASSIST_SPEED` 11.175999…, `AIRSPEED_MIN` 12.0,
  `FRSKY_OPTIONS` 0.0 and `ARSPD_TYPE` 1.0 — recorded as the measured basis for Requirement A's
  config default, not as a parameter to change, `Q_TRANSITION_MS` 5000, `Q_TILT_MAX` 45,
  `Q_TILT_RATE_UP` 15, `Q_TILT_RATE_DN` 0, `Q_BACKTRANS_MS` 3000, `RC10_OPTION` 82,
  `PTCH_LIM_MAX_DEG` 20, `Q_A_ANGLE_MAX` 30. `STAT` holds 1,879 rows, as §2.4 states. The `MSG`
  line reads `ArduPlane V4.7.3 (d9c5097c)`.
- The three airspeed crossings of `Q_ASSIST_SPEED` group exactly as §2.2 describes: one at
  `RelHomeAlt` **+46.3 m** and two at **-1.0 m** and **-0.7 m**, reproducing §2.4's altitudes to
  the stated decimal.

**One discrepancy, stated rather than quietly corrected.** Re-measuring the decay over the 4 s
before each of the spec's own stated trigger times gives a least-squares slope of **-2.59,
-0.26 and -0.87 m/s²** against §2.2's **-2.63, -0.31 and -0.92**. The gap is about 0.05 m/s²
on each, consistently in one direction, so it is a difference of window or fit method rather
than of fact. It changes nothing: at -2.59 m/s² a 2 m/s margin buys 0.77 s against §2.2's 0.76 s,
and §2.2's conclusion stands. **§2.2's table is left as written**; this paragraph is the
correction of record.

### 7.2 What was built

Requirements **A, B, C, D, E, F, G, H, I and J** are implemented in
`ETHOS/c800x480/SD/scripts/yaaputelemetry/` only. Nothing was backported to `c480x320`,
`c480x272` or `OTX_ETX/`.

Five new config items, all defaulting to **off**, so the branch changes no behaviour until the
owner configures it: Requirement A's "this aircraft reports airspeed in the 0x5005 speed field",
a speed floor, a predictor warning time, an altitude gate and an assist-enable source. **No
value is proposed for any of them, and no flight-controller parameter is touched.**

### 7.3 The owner's two answers

Both open questions were put to the owner and both came back. They are his decisions, recorded
here because they changed the spec:

1. **§6 — predictor, floor, or neither. Answer: build both.** The predictor stays switchable
   off by config so a noisy first flight does not cost him the floor as well, and Requirement D's
   minimum sample count stays honest, because a false alert trains him to ignore the sound and
   that is worse than no alert. Setting only the floor still gives §6's second option; leaving
   both at zero leaves the script as it is today. The bench replay in §7.4 shows the predictor
   does beat a fixed margin on the measured airborne decay.
2. **§2.1 — Answer: the parameter was never the question.** Requirement A is rewritten to a
   per-model config item and §2.1's old framing is struck. See §7.7.

### 7.4 Bench replay — a mechanism measurement, NOT the acceptance measurement

The implemented `utils.checkAssistAlert` was replayed against a synthetic feed built to the
measured conditions: decay -2.63 m/s², frames every 250 ms, speed quantised to 0.1 m/s,
`Q_ASSIST_SPEED` 11.176 m/s. Warning time is measured from the first sound to the instant speed
crosses `Q_ASSIST_SPEED`:

| configuration | warning delivered |
|---|---|
| floor at 11.2 m/s, no predictor | **-0.50 s** (fires after the crossing) |
| floor at 13.2 m/s (+2.0 m/s margin), no predictor | 0.50 s |
| floor 11.2 + predictor 1.0 s | 0.75 s |
| floor 11.2 + predictor 2.0 s | **1.75 s** |
| floor 11.2 + predictor 3.0 s | 2.25 s |

The fixed-margin row reads 0.50 s where §2.2's arithmetic gives 0.76 s; the difference is the
250 ms frame grid, which §2.2 notes separately but does not apply to its own table. The
predictor rows deliver close to the configured time until the estimator's own warm-up clips
them.

**This is a replay of a synthetic feed, not a flight.** It proves the mechanism can produce the
interval; it does not prove the owner hears it and still has time, which is the Acceptance
section's outcome and is only measurable in his flight.

### 7.5 Two defects the implementation exposed, both in §2.4's and §2.5's assumptions

1. **`checkAlarm` cannot be used as the gated path.** §2.4 says to reuse it and §2.1's
   Requirement G says to gate on altitude. `checkAlarm` plays the sound itself, so calling it to
   keep its bookkeeping alive while the gate is shut fires on exactly the ground rollouts
   Requirement G exists to suppress — observed in the replay at `RelHomeAlt` -1.0 and -0.7 m.
   The implementation instead puts the alarm row back into its disarmed type-0 state while the
   gate is shut, which is the same shape `checkAlarm`'s own landing reset writes. The alarm then
   has to self-arm again each time the gate opens. **§2.4's "do not reimplement its self-arming"
   still holds for the armed path; it does not survive the gate.**

2. **A change-driven rate estimate latches.** Sampling only when the speed value changes freezes
   the slope whenever speed holds steady, and the replay showed the predictor stuck on at a
   stale rate for as long as the value held. Requirement D's "be honest about its noise" has to
   include this: the window is sampled on a timer, not on change, so a held speed actively
   flattens the slope toward zero instead of preserving the last decay.

Two further guards came out of the same replay and are not in §2.2-§2.4: the slope is refused
over a window narrower than 1.0 s, because at 0.1 m/s quantisation a short window holds a
staircase rather than a trend; and the predicted condition must hold for two consecutive passes
before sounding, which costs about 0.25 s of warning and removes single-frame artefacts.

### 7.6 Still not done

- **The flight verification.** Untouched, and not an agent's to tick. One hover circuit with
  assist enabled and the alert armed, then the log read for the interval between the alert
  condition going true and `Transition started airspeed`.
- **Audio in `de`, `fr` and `it`.** Only `en` files were added. A missing file fails quietly, so
  those languages fall back to silence for the four new sounds rather than breaking.

### 7.7 Correction of record: §2.1 was wrong about what the defect was

The first draft of §2.1 presented the speed-source problem as a flight-controller parameter
question and asked the owner to choose a `FRSKY_OPTIONS` setting. **That was wrong, and it was
wrong in the way §5 exists to prevent** — it turned a Lua defect into a request to change a
parameter on the aircraft.

Read this session at `d9c5097c`, `AP_Frsky_SPort_Passthrough.cpp`:

- `:663` — `if (airspeed_estimate_true && (!option_airspeed_enabled || _passthrough.send_airspeed)) { hspeed_m = airspeed_m; }`. With the option **off**, `option_airspeed_enabled` is false, so the condition short-circuits true and **airspeed wins unconditionally, on every frame.**
- `:671` — bit 28 is set only when `option_airspeed_enabled && _passthrough.send_airspeed`, i.e. only in the alternating mode.
- `:675` — `_passthrough.send_airspeed = !_passthrough.send_airspeed;`, the alternation that halves each speed's rate when the option is on.

So the shipped default already does the wanted thing *and* keeps the field at the full 250 ms
period, which is the feed §2.2's predictor needs. Enabling the option would have **halved the
rate of the very signal this feature differentiates**. The only fault is that the script infers
the field's type from a flag the firmware does not set in that mode, and so mislabels a correct
value.

What moved, all in this PR:

- **§2.1** — the "defect" paragraph now says Lua defect rather than parameter gap; the
  `FRSKY_OPTIONS` reasoning is replaced by the `:663` / `:671` reading above; Requirement A is
  rewritten to the per-model config item; the "Open question for the owner" paragraph is deleted.
- **§5** — the no-parameter-value bullet now also says no parameter *change* is asked for.
- **§6** — "change `FRSKY_OPTIONS` / the frame rate first" is struck as a third option; it was
  never on the table. §6's answer is recorded there.
- **§7.1** — `FRSKY_OPTIONS = 0.0` stays in the measured list, because it is the measured basis
  for Requirement A's config default, but is no longer framed as something to change.
- **§7.3** — rewritten from "decisions taken in the owner's absence" to his answers.
