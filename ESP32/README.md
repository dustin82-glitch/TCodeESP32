

In order to make changes to the web page files. The files must be minified somehow. 
You can use any minifyer you wish but please use the following for pull requests.

Install dependencies: nodejs and npm

In Linux Debian: 
sudo apt install nodejs npm
In Windows: 
Download nodejs and and npm and install them.

Run to install dependencies: 
npm install

### minify.js
Minify.js copies the base data in `dataEdit/www` to the `data/www` folder while minifying css, html, and javascript.
Make any edits in `dataEdit` 

Run from the ESP32 directory:
node minify.js 

Note: This may partially overwrite the data directory.

The `esp32doit-devkit-v1` servo build embeds the compressed main page, settings
script and SR6 dashboard in the application. After `node minify.js`, rebuild
and upload the application, **not** the filesystem, to update these controls
without replacing saved settings or calibration. Other assets still use LittleFS.

### SR6 full 3D inverse kinematics

T-Code v0.4 SR6 servo mode has two solvers, selected by the **SR6 advanced kinematics**
setting (main page, SR6 section):

* **off (default)** – TempestMAx's stock planar model, unchanged.
* **on** – a full six-leg rotary inverse kinematics solver
  (`lib/struct/sr6Kinematics.h`). Each servo angle is solved in closed form so that
  the 3D distance from its horn pin to the receiver joint equals the real link
  length. Translations move the orifice (TCP) and roll/pitch rotate about it
  (or about the receiver pivot, selectable). By default stroke follows the posed, tilted tool axis.
  Each leg uses its assembled root independently of the calibrated ZERO angle.
  Invalid reach, angle or pulse targets hold the complete previous arm output. Output
  steps are limited to 4 µs/ms (1 µs/ms during calibration and neutral handoff), with
  at most 10 ms of elapsed time per update. This is not collision detection.
  DSTOP interrupts pending output ramps. Positional twist holds and velocity
  drives receive neutral. Resume with fresh motion commands after releasing pause.

In advanced SR6 v0.4, `A40000` selects the original tool axes (boot default) and
`A49999` selects fixed global axes: increasing L0 moves +Y in the editor frame
(-Y for legacy mirrored geometry), L1 moves -Z and L2 moves -X, before inversion.
Use exactly four digits without timing modifiers. The selection commits at newline
with any motion on the same line and latches until changed or reset. It neither
enables advanced IK nor releases DSTOP. Switch at neutral: existing axis values
are reinterpreted and the arms slew toward the new target at up to 1 µs/ms.
With TCP rotation centre selected, pitch and roll rotate around the translated
tip in global mode. Spindle compensation is a separate option.

**All home** in advanced SR6 v0.4 sends the following six motion channels
instead of converting the centre slider tick to 5050. It does not change A4.
Stock and other device modes keep their existing slider behaviour.

```text
L05000I1000 L15000I1000 L25000I1000 R05000I1000 R15000I1000 R25000I1000
```

The [live dashboard](./dataEdit/www/sr6-calibration.html) is served at
`/sr6-calibration-min.html`. It reports the selected solver and frame, last
accepted modelled TCP target, commanded arm pulses, limits and the reason
for a hold. `atHome` means advanced neutral has settled with no hold or
pending reset; `atTarget` refers only to raw calibration. `lastUs` is the
last output after slew limiting, not the calibration target `us` or measured
position. The frame selector sends A4 only on request at settled advanced Home.

### Reading and editing SR6 geometry over T-Code v0.4

Use one command per line on the serial link (115200 baud) or in the web
terminal. The two read commands return one JSON line each. Wait for the
reply before sending the next command.

```text
#sr6-cal:status
#sr6-geo:get
```

To save one field, use `#sr6-geo:<field>:<compact JSON value>` without spaces
(maximum 191 bytes before newline). Stop streams, disconnect servo power,
exit calibration and wait for `atHome:true` first. Each successful write
validates and replaces the entire model, prints `SR6 geometry saved: <field>`
and requests a neutral handoff. Check status and read the model back before
restoring power. No `$save` is needed. Examples of syntax, **not presets**:

```text
#sr6-geo:tcpOffset:[0,0,60.13]
#sr6-geo:tcpTiltDeg:[180,0,0]
#sr6-geo:strokeHalfMm:60
#sr6-geo:rotationCenter:"tcp"
#sr6-geo:deadCentreMarginDeg:10
#sr6-geo:PL.pulseWindowUs:[1200,1800]
```

Use the field names returned by `#sr6-geo:get` from `servo`, `tcode` or
`receiver` (except `axes`). Prefix a leg field with its name, such as
`PL.hornZeroAngleDeg`. Use `null` to remove an optional `pulseWindowUs` or
`hornWindowDeg`. To change all six horn references in **one** write, use
`hornZeroAngleDeg` with a six-number array in LL, LR, UL, UR, PL, PR order.
The values are pin angles in degrees at ZERO, not pulse offsets. Use the
complete geometry upload for frame changes or recovery from an invalid model.

Geometry lives in `/sr6Kinematics.json` (`GET/POST /sr6Kinematics`) and is authored
with the desktop editor in the repository: `tools/sr6-editor` (`node build.mjs`
produces a single-file `dist/sr6-editor.html`; the STL assembly, draggable joint
markers, pose preview and stock comparison are all driven by the same solver,
`sr6-ik.js`, mirrored by the firmware header).

Advanced IK and calibration take `servo.maxServoRangeDeg` and six `servo.zeroUs`
values from this geometry, not the stock settings. Legacy on-device files inherit
the stock settings once. Upload a complete geometry outside calibration. Missing
geometry at advanced startup or invalid saved data inhibits both v0.4 SR6 solvers until
a valid upload. Stop streams and check settings before changing geometry or mode.

Each leg may include `hornWindowDeg: [min, max]` in **physical pin degrees**,
not servo shaft degrees relative to ZERO. Use one increasing interval up to 360°
wide, spanning ZERO, home and the currently commanded position. For example,
an interval crossing 180° continues above 180°, not back through −180°. Measure
each arm separately and leave clearance before contact. Omitted means **no
body window**; existing geometry is not assigned guessed limits. Verify them
after any change to range, ZERO pulses, horn installation or pulse polarity.

Each leg can also specify `pulseWindowUs: [min, max]` for **absolute** output pulses.
Use increasing whole numbers from 500 to 2500 µs, including ZERO, home and the
current output. Both endpoints are allowed. If both windows are set, both must
pass. Geometry with pulse limits is saved as version 2 to prevent older firmware
from silently ignoring them.

`servo.deadCentreMarginDeg` (default 10, 0 = off, at most 45) keeps every horn at
least that many degrees from dead centre, where it lines up with the line from its
shaft to the receiver joint (`|c/m|` must not exceed `cos(margin)` in `solveLeg`).
Near dead centre an arm can lock or flip, and its horn turns quickly for small receiver
moves. Home must also clear the margin. A file without the key gets the default.
A margin above 0 is also saved as version 2. Geometry with neither pulse limits nor
a margin remains version 1.

In SR6 v0.4, advanced IK checks both the ideal angle and the rounded pulse.
If any leg fails, all six hold; arms are never independently clipped to fit.
The windows also guard calibration and stock output pulses using the geometry's
calibrated pulse-to-angle mapping. Calibration status reports configured pairs.
These are commanded positions, not sensor measurements. They do not prove
link, receiver or inter-arm clearance, nor increase geometric reach.

Optional `tcode.compensateTwist` (default false) requires a positional R0 servo
without continuous rotation or feedback. `tcode.twistHalfDeg` is the signed
rotation toward high R0 after gearing and inversion. Measure it before enabling;
90° is only an example. The receiver moves by `R * (offset - Rz(twist) * offset)`
so an eccentric tool point remains centred; receiver Z is the physical spindle.
TCP tilt defines a receiver-fixed stroke reference. This corrects point position,
not the changing orientation of a tilted attachment spinning around receiver Z.
The editor models ideal positions, not transient following error or backlash.

The one thing the geometry cannot know is the horn angle at each servo's ZERO
pulse, so calibrate once: **SR6 kinematics calibration** page
(`/sr6-calibration-min.html`), or over any T-Code link:

```text
#sr6-cal:enable            ramp six arms to ZERO; pause normal arm and twist control
#sr6-cal:jog:PL:10         jog a servo (0-5 or LL LR UL UR PL PR) by +-us
#sr6-cal:servo:PL:1580     set a raw pulse
#sr6-cal:sethome:PL:90     the horn pin is now physically at 90 deg -> store horn-at-ZERO
#sr6-cal:sethornzero:PL:0  store a measured horn-at-ZERO angle directly
#sr6-cal:home              move to the solver's T-Code-neutral pose
#sr6-cal:status            print the calibration state as JSON
#sr6-cal:disable           clear buffered arm/twist commands and ramp to selected neutral
```

HTTP equivalent: `GET /sr6Calibration` (state) and
`POST /sr6Calibration {"action":"jog","leg":"PL","value":10}`.
Of the `#sr6-cal` commands, only enable, disable and status work outside calibration. Wait for `atTarget`
and physical settling before recording an angle. This flag indicates commanded
pulses, not measured position. Keep links disconnected when jogging individual
arms. Stock and advanced modes have different pitch offsets at neutral.
Angle convention: 0° = horn pin parallel to the base plate toward the orifice end,
90° = away from the base plate toward the receiver. See
`docs/SR6-horn-install-sheet.md` (generated by `tools/sr6-editor/install-sheet.mjs`).

Host tests for the solver: `node tools/sr6-editor/test/run-tests.mjs`
(compiles the firmware header with the portable clang in `tools/hostcc`).

The classic ESP32 Servo build applies an atomic WebSocket-frame hotfix to
ESPAsyncWebServer 3.11.0 (`scripts/patch_websocket_build.py`); validate with
`python -m unittest discover -s scripts -p "test_websocket_patch.py"`.