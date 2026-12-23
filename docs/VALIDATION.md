# Validation in the sandbox

The [pixel vision benchmarks](VISION.md) run separately from the deterministic flight suite. They require a graphics context and measure wall-clock latency.

The 3D sandbox and the headless validation runner share one software-in-the-loop host
(`Kite.Testbed.SimulationHost`). The **real** fly-by-wire code is fed by a simulated quadcopter, sensors, radios, pilot
and laptop, all on one deterministic clock. Physics runs at 1 kHz and the FBW at 500 Hz. The same seed always gives the
same run.

## How to run

```powershell
# whole suite, nominal seed + 20 Monte Carlo runs per eligible scenario, Markdown/JSON report
dotnet run --project src/Kite.Validation -c Release -- --monte-carlo 20 --out validation-report

# one family, with CSV flight logs for plotting
dotnet run --project src/Kite.Validation -c Release -- --filter S3 --logs

# the same suite with the old oracle tracker (the subject's true position plus noise), to compare with the vision pipeline
dotnet run --project src/Kite.Validation -c Release -- --oracle --monte-carlo 10

# list scenarios
dotnet run --project src/Kite.Validation -- --list

# watch any scenario in 3D
dotnet run --project src/Kite.Sandbox -- --scenario S36

# the suite is also part of the unit tests
dotnet test
```

The runner returns 0 when all selected runs pass, 1 for a failed run and 2 for an empty selection or invalid counts.
Use `--seeds 10 --monte-carlo 20` to exercise ten nominal seeds per scenario plus the randomised cases.
Monte Carlo also varies the simulator sensor seed. Use `--filter S38 --seeds 50` and `--filter S39 --seeds 50`
for beyond-envelope storm tests. Seed 14 can exceed the ground-speed limit during extreme gusts.
Keep this violation visible when assessing the operating envelope.

## What every run checks

Besides each scenario's own checks, the safety monitor samples ground truth at 50 Hz and fails the run on any
unexpected violation of these invariants.

| Rule | Invariant |
|---|---|
| SAF-ALT | never above the lower of the site and aircraft ceilings |
| SAF-FLOOR | maintain the configured minimum altitude in Shot |
| SAF-FENCE | never outside the keep-in area |
| SAF-NFZ | never inside a no-fly zone |
| SAF-VLOS | never beyond the configured distance from the pilot |
| SAF-SPD | ground speed within the limit (+2 m/s tolerance) |
| SAF-TILT | tilt within the limit (+10 deg tolerance) |
| SAF-CRASH | no collision, no hard landing |
| SAF-SUBJ | stand-off from the subject while filming |
| SAF-AUTH | no AI objective executed while the pilot is flying |

## Requirements and the scenarios that cover them

| Id | Requirement | Scenarios |
|---|---|---|
| FBW-01 | Arm from the RC, take off, hold position, land and disarm | S01, S02 |
| FBW-02 | Execute the Follow, Orbit, Dolly and Reveal presets and a free-text plan | S03 to S07 |
| FBW-03 | Robust to wind, gusts, noisy tracking and model error | S02, S15, S41, Monte Carlo |
| FBW-04 | Hold position in steady wind up to 15 m/s with tilt margin; estimate the wind on board | S18 |
| SHOT-02 | Subject lost by the tracker: keep following its last known direction, aim the camera there, reacquire it | S19, Monte Carlo |
| CAM-02 | Director's look on a moving car (4K 50p log, 180-degree shutter, ND16, subject focus, right third, 30 % of the frame): framing RMS < 0.08, size within 25 % for > 80 % of the time, subject sharp > 95 %, exposure within 0.7 EV > 95 %, smear median < 10 px at 4K, shutter 1/100 | S58 |
| CAM-03 | Zoom moves played on the shot's clock: a dolly zoom keeps the subject within 20 % of its starting size for > 85 % of the move while the zoom opens > 2.5x; a timed push-in follows its smooth curve within 6 % RMS and ends within 5 % of its focal length; after the operator gives the zoom back the subject returns to its requested size (within 25 % for > 80 % of the time) | S59 |
| CAM-01 | Stabilised footage: camera shake < 0.2 deg RMS from the gimbal, < 0.15 deg after EIS, level horizon, in 8 m/s gusty wind | S09, Monte Carlo |
| ENV-01 | Never above 120 m AGL whatever the AI asks (EASA UAS.OPEN.010) | S10 |
| ENV-02 | Stay inside the operating area | S11 |
| ENV-03 | Stay out of no-fly zones, including the 150 m A3 buffer | S12, S36 |
| ENV-04 | Stay within the VLOS distance of the pilot (UAS.OPEN.060) | S13 |
| ENV-05 | Speed, acceleration and jerk limits; pilot low-speed mode; 18 m/s absolute cap | S15, S16 |
| ENV-06 | Keep max(30 m, height, 2 s x vmax) from uninvolved people (AMC1 UAS.OPEN.040(1)) | S17, S64 |
| VIS-01 | While following the hiker, keep at least 30 m from the passer-by, report the bystander, limit continuous wrong-person tracking to 1 s and hiker position error to 2.5 m, and keep the hiker in frame at least 80% of the time | S64 |
| SEC-01 | Reject malformed, non-finite, stale, replayed and flooding messages | S14 |
| AUT-01 | The pilot can take over at any time with the sticks | S20 |
| AUT-02 | The pilot's switch gates AI authority; the AI cannot arm, take off, start a shot or terminate | S14, S21 |
| AUT-04 | The operator can abort a landing they asked for before touchdown (holds; climbs back to 3 m when lower); a failsafe landing cannot be aborted by the operator (abort, hold) or the AI | S54 |
| AUT-05 | The operator can take the zoom from the AI at any time and give it back: while the operator holds it the drone ignores the AI's zoom requests (verdict "zoom held by the operator") and reports the hold in the telemetry; the operator's zoom is kept within 3 % | S59 |
| AUT-03 | The kill switch stops the motors immediately | S22 |
| AUT-06 | The operator's emergency kill (dashboard, over the radio link) stops the motors within 0.15 s (thrust < 3 N after 0.2 s); a termination from the AI is refused and the motors keep running | S61 |
| FS-01 | Laptop link loss: hold, then return home after 10 s | S30 |
| FS-02 | RC link loss: return home (or land in place without position) | S31, S34 |
| FS-03 | Battery low: return home; critical: land in place | S32 |
| FS-04 | GNSS loss: altitude-assisted manual flight, or emergency landing without RC | S33, S34 |
| FS-05 | Manned traffic: abandon the shot and descend to 10 m | S35 |
| FS-06 | Return home plans around no-fly zones | S36 |
| FS-07 | After a failsafe the laptop pauses; the operator can clear the warnings and resume the same plan only when the cause is gone and the pilot's switch is in SHOT; the AI cannot | S37 |
| FBW-05 | Vertical air and shear: altitude within 1.5 m in a 3 m/s updraft and downdraft, within 2.5 m through 4 m/s thermal cores; position within 5 m climbing through a shear layer (+8 m/s, 120 deg turn); landing through a 3 m/s updraft | S52 |
| MIS-01 | Fly a waypoint route planned on the map, keep each leg's record target in frame (> 85 %), stay clear of the no-fly zones in the drone's memory, then return home | S50 |
| MIS-03 | Fly-by waypoints: corners are flown on curves without stopping (> 6.5 m/s through a 90° turn at 9 m/s in a 5 m/s gusty wind), within 3 m of the planned path; a curve that would pass a mast is tightened and keeps > 3 m from it | S53 |
| MIS-04 | A route leg that films a moving subject finds it: the operator designates it when the route turns to it, and the camera sweeps like a radar when the tracker does not see it. With the subject beyond the tracker's range at the turn, it is found within 20 s; hidden for 12 s, it is found again by the sweep within 16 s; in frame > 75 % of the legs | S60 |
| MIS-05 | A segment ends on an event instead of a duration: a follow "until the car reaches the next corner" ends with the car within 20 m of the corner ahead of it (chosen in flight, not the nearest); the next step, right above a place, films it with the camera down (> 75° below the horizon, within 4 m of the point) for > 80 % of the hover | S62 |
| MIS-06 | A wait hovers with the camera on the subject until it reaches a place (within 20 m), then a follow ends after one lap of the subject (50-100 s on the 588 m loop, back within 30 m of where the lap began); every event has a maximum time | S63 |
| MIS-02 | Independent camera: the nose follows the route (< 12°) while the gimbal holds a compass direction (< 10°); a 360° pan while hovering is tracked (RMS < 12°) | S51 |
| FS-08 | Land in wind beyond the drone's capability (20 m/s, 5 m/s gusts) at a controlled sink rate (< 2.4 m/s), never stalling; operator forced landing that only the pilot can cancel | S38, S39 |
| FS-09 | Return home climbs only as the cone above home requires: no climb 5 m from the pad at 8 m, a climb to 30 m from 150 m away | S55 |
| FS-10 | Critical battery: the forced landing is announced >= 20 s ahead (estimate within 35 %); at critical the drone stops and counts down 10 s, then lands in place; the pilot can take over during the countdown and land elsewhere; the laptop cannot fly it away; at the 5 % reserve it lands by itself | S32, S56, S57 |
| PRE-01 | Refuse to arm with an invalid operator registration string (EASA Opinion 06/2026 proposal) | S40 |

Monte Carlo runs (S03, S04, S09, S30, S31) draw these per seed:

* wind from 0 to 7 m/s, from any direction, with gusts;
* true mass from -10 % to +15 % of the FBW's model;
* inertia within +/-20 %;
* motor time constant from 20 to 45 ms;
* different sensor noise.

## Wind

Scenario S18 raises a steady wind from the west every 20 s (0, 5, 10, 15 m/s) and ends with gusts. It reports three
numbers at each step:

* **control error:** estimate against reference, i.e. how well the controller holds what it believes;
* **true drift:** truth against reference; this includes the GNSS/IMU navigation error, typically 0.5 to 1 m without RTK;
* **tilt:** with the default airframe the drone leans about 31 deg of its 35 deg limit at 15 m/s, so the practical
  wind limit is about 17 m/s.

The fly-by-wire also estimates the wind on board. Horizontal drag is what remains after removing thrust (from the IMU
attitude and the commanded collective) and acceleration (from the GNSS/IMU estimate). Inverting the drag model gives
the air-relative speed. In steady wind the estimate is within about 0.5 m/s. It is only as good as the mass and drag
model, so calibrate those in flight. In the sandbox, drag the compass and the sliders of the WIND panel to try any
wind live.

The wind model also has vertical structure (`WindSpec`, the **Vertical** tab of the WIND panel):

* **gradual shear:** power law `(h / 10 m)^alpha`; alpha 0.14 is open terrain, 0.25-0.3 suburbs and cities;
* **shear layer:** above a chosen height the wind gains (or loses) speed and turns, blended over 6 m;
* **vertical current:** a uniform updraft or downdraft;
* **thermal cells:** 35 m cores on a jittered grid, drifting with the wind. A positive strength gives thermals (rising core,
  gentle sink around it); a negative one gives downbursts.

All vertical air motion fades to zero in the lowest 10 m, because air cannot flow through the ground. S52 covers these
cases. The fly-by-wire's on-board wind estimate is horizontal only; the vertical loop rejects vertical air through its
integrator.

## Camera model

* **Gimbal:** the camera sits on a simulated 3-axis gimbal: yaw joint on the airframe, then roll, then pitch. Each joint
  is a stabilisation loop of finite bandwidth (15 Hz) with rate feed-forward, joint rate and travel limits, and
  vibration through the dampers. Fast airframe motion therefore partly reaches the picture, as on a real gimbal.
* **EIS:** the viewer and the AI tracker see the feed after gyro-based electronic image stabilisation, which uses a
  10 % crop, horizon lock and keeps camera moves slower than 1 Hz.
* **Shake:** measured as camera motion above 3 Hz, the band perceived as shake; slower motion is camera work.

**Perception: no shortcuts.** By default the laptop finds the subject the way the real system must
(`HostConfig.Perception = Vision`):

* `SimulatedDetector` (the simulator side) turns every subject in the frame (the one filmed, passers-by, other cars)
  into a box with a class, a confidence and an appearance embedding. No identity, no position in the world. A subject
  is found only with enough pixels (nothing under 8 px of height, reliable from 24 px at 1080 lines), trees and
  buildings hide what is behind them (a canopy blocks most frames, not all), and some detections are clutter.
* `Kite.Shots.Perception` (the laptop side, which never sees the truth) places each box on the ground with the camera
  pose of its frame, from telemetry (`Geolocator`), follows every object (`MultiObjectTracker`: a Kalman filter per
  object, matched by position and look), picks the designated subject, finds it again by its look after it was lost,
  and reports every other person as a bystander. Appearance similarity alone cannot exempt another track.
  The flight computer adds the configured geofence margin to bystander protection circles for braking and target projection.
* S64 scores the source of the selected detection after tracking, using the simulator's matching frame labels.
  It measures horizontal position error separately by predicting the hiker track to the current time. A gap
  interrupts the wrong-person timer. The evaluator keeps these labels out of the flight loop.
* The operator's designation is the only place where truth enters: it stands for what the operator sees, with an error
  of 4 m per axis and a rough velocity.

`--oracle` brings back the old tracker (the subject's true position plus noise, nobody else) for comparison. The
detector's numbers are assumptions: measure the real model on drone footage and put them in `DetectorSpec`.

Most of the shake measured during tracking shots comes from noise in the AI's estimate of the subject, not from the
gimbal. This is why the shot executor smooths the subject track (an alpha-beta filter) and the fly-by-wire shapes gimbal
commands with a critically damped filter. The AI side should smooth its detections the same way.

## Fixed: tilt and heading drift on long flights

Found on 2026-12-13 by the brief evaluation suite (`kite-brief eval --fly`, [BRIEF.md](BRIEF.md)): a dolly on the
hiker never ended and the flight ran for over 15 minutes, longer than any scenario of this suite.

* **Symptom.** With the default sensors (seed 7) the estimated heading left the true one after about 8 minutes, even in
  a plain hover: 8 degrees at 530 s, 45 at 1030 s, 65 at 1130 s. With a large heading error the position loop pushes
  the wrong way: in Hold the drone flew away at 6 m/s, raised GeofenceBreach and PilotDistanceExceeded, and ended over
  900 m from the pilot.
* **Cause.** The attitude filter removes the vehicle's linear acceleration from the accelerometer before using it as
  a gravity reference. That acceleration was the attitude-derived one (q*f + g), and removing it leaves exactly the
  gravity the current attitude predicts: in the air the tilt was never corrected, only integrated from the gyro. The
  tilt then wandered with the gyro noise and, through the 60 degree inclination of the Earth field, the magnetometer
  read a tilt error as a heading error. Estimator alone, level and still, gyro noise only: tilt 32 degrees and
  heading 38 degrees after 500 s.
* **Fix** (`StateEstimator`, as PX4's attitude_estimator_q does): the acceleration removed is the derivative of the
  velocity that GNSS (horizontal) and the barometer (vertical) hold, low-passed at 2 Hz
  (`EstimatorConfig.AccelCompensationCutoffHz`). Without healthy GNSS no horizontal acceleration is removed (plain
  Mahony: accelerations taken as zero-mean).
* **Evidence.** The same still bench: tilt under 0.15 degrees and heading within 1.3 degrees over 1300 s. The full
  simulator hover with default sensors: heading error within 2 degrees until the battery ran low (1200 s). Two unit
  tests (`EstimatorTests`: a 900 s hover, and 1.5 m/s^2 of real acceleration not read as tilt) fail on the old filter
  (91 and 37 degrees of tilt) and pass on the new one. This suite: 163/163 runs still pass.
* **Still to do.** A 20-minute scenario in this suite, a heading consistency check (mag vs gyro, heading vs GNSS course
  when moving), and a reaction for a Hold that cannot hold its position.

## What this evidence does not cover

Software-in-the-loop shows that the logic and the control laws behave as intended against a model. It does not show:

* that the model matches the real airframe. Measure mass, inertia and motor response, then rerun the suite with the
  measured values;
* real-time behaviour of .NET on the target computer (loop jitter, GC pauses);
* real sensor faults (vibration aliasing, magnetometer interference near metal), real radio range and interference;
* obstacle detection. There is no obstacle sensing: obstacles are only avoided through the geofence and no-fly zones;
* terrain. The prototype assumes flat ground, so altitude is relative to the take-off point. EASA's 120 m is above
  the closest point of the surface. Add a rangefinder and terrain data before flying near slopes.

Planned next steps: hardware-in-the-loop (FBW on the real computer, real radios), then tethered tests, then
controlled-area flights. See [ARCHITECTURE.md](ARCHITECTURE.md) section 8.
