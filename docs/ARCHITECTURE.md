# Kite fly-by-wire: architecture

The optional [pixel pipeline](VISION.md) runs on the laptop side of the sandbox. Its Shadow mode observes frames independently of the flight loop. Validated camera control can supply measurements to `CameraOperator` while the scenario tracker continues to supply route guidance and bystander reporting.

This document describes the prototype fly-by-wire (FBW) and the simulation sandbox used to validate it.
It complements the original design brief ("Drone per riprese cinematografiche assistite da AI").

## 1. Principles

1. **The AI proposes, the FBW disposes.** The laptop and the server never send motor, attitude or rate commands.
   They send *motion objectives* (where to be, how fast the target point moves, where to point the nose and the
   camera). The FBW validates every objective, clips it to the flight envelope or rejects it, and answers with a
   verdict.
2. **Strict authority order: pilot > failsafes > operator > AI.** The pilot's RC link is a separate radio. A stick
   movement during any automatic mode hands control to the pilot. A 3-position switch on the transmitter
   (Manual / Hold / Shot) is the hardware enable for AI authority: outside "Shot" no AI objective is executed.
   Only the pilot's kill switch and the operator's emergency kill on the dashboard (held 1 s, can be turned off with
   `AllowOperatorTerminate`) stop the motors in flight. The AI never can.
3. **Never trust the sender.** Objectives carry a sequence number and a short time-to-live. Stale, replayed,
   malformed, too-frequent or out-of-mode objectives are rejected. An objective that is not refreshed expires and the
   drone brakes to a hover.
4. **Fail safe, predictably.** Every degraded condition maps to one documented action (section 6), and every
   transition is logged with its reason.
5. **Same code in simulation and on the aircraft.** The FBW only sees the hardware abstraction types in
   `Kite.Core.Hal`. The simulator produces exactly those types, so what is validated in the sandbox is the code that
   will fly.

## 2. Components

```mermaid
flowchart TB
  subgraph Server["Central server (PC)"]
    LLM["Large model: prompt -> ShotPlan JSON"]
  end
  subgraph Laptop["Field laptop"]
    UI["Operator dashboard"]
    Tracker["Light tracking model"]
    Exec["Shot executor (Kite.Shots)"]
  end
  subgraph Drone["Drone"]
    Link["Link (Kite.Link)\nUDP + HMAC"]
    subgraph FBW["Fly-by-wire (Kite.FlightControl)"]
      Val["Objective validator\n+ command authority"]
      Env["Envelope protection\n(geofence, ceiling, VLOS,\nspeed, stand-off, braking)"]
      Modes["Mode manager\n+ failsafes"]
      Shaper["Trajectory shaper\n(jerk-limited reference)"]
      Pos["Position controller"]
      Att["Attitude controller"]
      Rate["Rate controller"]
      Alloc["Control allocator"]
      Est["State estimator"]
      Gimbal["Gimbal controller"]
    end
    HAL["HAL: IMU, baro, GNSS, mag,\nbattery, ESCs, gimbal"]
  end
  RC["Pilot RC transmitter"]
  LLM -- "ShotPlan" --> Exec
  UI --> Exec
  Tracker -- "SubjectTrack" --> Exec
  Exec -- "objectives 10-20 Hz" --> Link
  UI -- "commands" --> Link
  Link --> Val --> Env --> Shaper --> Pos --> Att --> Rate --> Alloc --> HAL
  RC -- "independent radio" --> Modes
  Modes --> Shaper
  HAL --> Est --> Pos
  Est --> Modes
  Gimbal --> HAL
  Link -- "telemetry, verdicts, events" --> UI
```

| Project | Role | Runs on |
|---|---|---|
| `Kite.Core` | Math (double precision), frame conventions, HAL types, message contract, limits, geofence geometry | everywhere |
| `Kite.FlightControl` | The FBW: estimator, control cascade, allocator, gimbal, supervision | drone |
| `Kite.Link` | Wire format (JSON + HMAC-SHA256) and UDP transport | drone + laptop |
| `Kite.Shots` | Reference shot executor (Follow, Orbit, Dolly, Reveal, Hold, Route), ShotPlan JSON, route checks | laptop |
| `Kite.Simulation` | 6-DOF physics, motors, battery, wind, sensors, faults, environments (test field, Milano CityLife), subjects, tracker emulation, radio links | PC |
| `Kite.Testbed` | Software-in-the-loop host, safety invariants, flight recorder, scenarios, report | PC |
| `Kite.Validation` | Command-line validation campaign (CI-friendly exit code) | PC |
| `Kite.Sandbox` | Interactive 3D sandbox (Raylib) | PC |

## 3. Conventions

All flight code uses the conventions in `src/Kite.Core/Frames.cs`, pinned by `tests/Kite.Core.Tests/ConventionTests.cs`:
world frame NED with the origin at the home pad, body frame FRD, attitude quaternion rotating body to world, ZYX
Euler angles, accelerometer measuring specific force, SI units, radians. Image framing offsets are normalised
(-1 left/top, +1 right/bottom).

## 4. Loop structure and rates

| Layer | Rate | Notes |
|---|---|---|
| Physics (simulator only) | 1000 Hz | RK4/semi-implicit 6-DOF |
| Estimator, attitude, rate, allocator | 500 Hz | `FlightControlConfig.BaseRateHz` |
| Guidance: modes, failsafes, objectives, envelope, shaper, position control, gimbal | 50 Hz | `OuterRateHz` |
| Telemetry snapshot | 20 Hz | `TelemetryRateHz` |
| Objectives from the laptop | 10-20 Hz | TTL 0.5 s typical, clamped to 1 s |
| Heartbeat from the laptop | 5 Hz | link lost after 1 s of silence |
| Pilot RC frames | 50 Hz | receiver failsafe after 0.2 s, FBW RC loss after 0.5 s |

## 5. Flight modes

```mermaid
stateDiagram-v2
  [*] --> Idle
  Idle --> Takeoff: armed (RC) + Takeoff command
  Takeoff --> Hold: altitude reached
  Hold --> Shot: RC switch in Shot + operator StartShot / ResumeShot (no blocking failsafe)
  Shot --> Hold: StopShot / switch out of Shot / laptop link lost / tracking lost
  Hold --> ReturnHome: command / return switch / failsafe
  Shot --> ReturnHome: RC lost / battery low / link lost > delay
  ReturnHome --> Land: above home
  Hold --> Land: command
  Land --> Idle: landed (auto-disarm)
  Shot --> Manual: stick override / RC switch Manual
  Hold --> Manual: stick override
  ReturnHome --> Manual: stick override
  Manual --> ManualAltitude: GNSS lost
  Shot --> EmergencyLand: battery critical / no position and no RC
  Hold --> EmergencyLand: operator ForceLand
  Land --> EmergencyLand: no descent progress for 6 s
  EmergencyLand --> Manual: pilot sticks / switch (only the pilot)
  EmergencyLand --> Idle: landed (auto-disarm)
  Manual --> Terminated: kill switch
  Shot --> Terminated: kill switch
  Shot --> Terminated: operator emergency kill
```

## 6. Failsafe matrix

A held kill switch blocks arming and cuts armed outputs at the base rate. Arm with centred sticks.
For manual launch, select Manual and raise throttle past half travel after arming.
Flight limits use the lower site and aircraft ceiling. When the planner finds no valid return route,
the aircraft holds and reports the problem. A normal landing may briefly brake near touchdown
for up to four seconds during excessive drift. Forced landings continue descending.
The controller cannot guarantee a ground-speed cap in winds beyond its available thrust and tilt.

At the end of a shot the laptop sends the selected action directly. Until confirmed by a verdict or telemetry,
it retries with the same sequence for up to one second. Pilot input or a failsafe cancels the retries.
The laptop logs missing confirmation. Camera setup and recording changes also have bounded retries.


| Condition | Detection | Action | Pilot can override |
|---|---|---|---|
| Laptop link lost | no valid message for 1 s | Shot: brake and hold; after 10 s return home. Manual: no change | yes |
| Objective stream stops | active objective TTL expired | brake to a hover, stay in Shot | yes |
| RC link lost | receiver failsafe or no frames for 0.5 s | return home (emergency land without position); arming blocked | n/a |
| Battery low | fuel gauge < 25 % | return home once | yes |
| Battery critical | fuel gauge < 12 % | stop and count down 10 s (`BatteryCriticalGraceS`; the laptop may land sooner but not fly away), then forced landing in place. No countdown without RC link or position. Telemetry `forcedLandingInS` announces it beforehand from the drain rate | yes: sticks, MANUAL or return switch during the countdown |
| Battery reserve | fuel gauge < 5 % | forced landing in place at once, also after a pilot takeover | yes |
| Operator forced landing | operator `forceLand` | forced landing in place, whatever the wind | yes (only the pilot) |
| Operator aborts a landing | operator `abortLanding` before touchdown | hold, at least 3 m up; refused for failsafe, pilot and forced landings | n/a |
| Landing stalled | normal landing has not descended 0.5 m in 6 s | forced landing in place | yes |
| Geofence / ceiling / VLOS breach | estimated position outside the envelope | hold at a point projected inside, descend below ceiling | Manual is fenced too |
| GNSS lost | no 3D fix for 1 s | with RC: altitude-assist manual; without RC: emergency land | yes |
| Tracking lost | > 15 m from reference for 3 s (the reference waits for the vehicle beyond 5 m, so this means the vehicle cannot reach it, e.g. wind beyond its capability) | Shot to Hold | yes |
| Subject lost by the tracker | no detection for 2 s (laptop side) | executor follows the subject's last known direction and speed for `lostSearchS` (10 s), camera aimed at the prediction; then holds and keeps looking | yes |
| Attitude upset | tilt > 60 deg for 0.5 s | critical event; crash on the ground disarms | - |
| Manned traffic | operator or AI `trafficAvoid` | leave the shot, descend to 10 m, hold | yes |
| Uninvolved person | `bystanders` in objectives | target and velocity kept max(30 m, height, 2 s x vmax) away | - |
| Pilot low-speed switch | RC switch | ground speed capped (3 m/s default) in every mode | - |
| Pilot kill switch | RC switch | motors off immediately | - |
| Operator emergency kill | dashboard KILL held 1 s (`terminate`, sent 3 times) | motors off immediately; refused from the AI and when `AllowOperatorTerminate` is off | - |

**Leaving and resuming a shot.** Whenever the drone leaves Shot mode on its own (failsafe, pilot, operator hold) the
laptop pauses the plan: it stops streaming objectives and keeps tracking. The operator's `resumeShot` command
acknowledges the warnings and continues the same plan where it stopped. The drone accepts it only in flight, from Hold
(or from a return home that the pilot's switch did not cause), with the pilot's switch in SHOT and none of these still
active: RC loss, battery low/critical, geofence/ceiling/VLOS breach, GNSS loss, estimator failure, tracking loss,
attitude upset. The AI cannot send it, and after a stick override the pilot must move the switch to HOLD and back to
SHOT first. `startShot` is refused under the same failsafes.

**Landing in wind beyond the drone's capability.** A landing never waits for the horizontal position:

* The trajectory shaper leashes horizontal and vertical lag separately, so a drone blown sideways still descends.
* The position controller gives vertical thrust priority over tilt.
* A normal `land` holds its spot, but when the wind pushes the drone more than 5 m away the spot follows it, so it
  never flies a long way back low over the ground.

The **forced landing** (`EmergencyLand`; operator `forceLand`, battery critical, stalled landing, or no position and
no RC):

* descends at the normal landing rates (2 m/s, then 0.7 m/s below 8 m);
* brakes against the drift (zero ground speed set point, full tilt available) but never flies back to a spot;
* refuses `land`, `hold`, `returnHome`, `startShot`, `resumeShot` and `trafficAvoid`; only the pilot can take over
  (sticks, mode switch, return switch, kill switch).

It never stops the motors in the air. Touchdown is also detected by ground contact (thrust held far below hover while
descending), because strong wind upsets the barometer and the velocity estimate.

Every automatic path (Hold, Shot, Manual position-assist, Return home) goes through the same envelope. Return home
climbs only as high as a cone above home requires (1 m of height per metre of distance, between 3 and 30 m, and never
below its current height): near the pad it comes straight back, far away it clears the trees and roofs it cannot see.
Then it flies a route planned around no-fly zones (visibility graph). The braking-distance limiter keeps the vehicle
from running into any boundary.

## 7. Objective processing pipeline

1. **Validator**: finite numbers, sane magnitudes, sequence strictly increasing per source, TTL > 0 (clamped),
   rate limit, Shot mode required, valid position estimate.
2. **Envelope protection** (pure function): speed caps, altitude floor and ceiling (120 m minus margin), keep-in
   polygon, no-fly zones (with altitude bands), VLOS radius around the pilot, stand-off from the subject,
   braking-distance speed limit towards every boundary. Produces the clipped target and constraint flags.
3. **Trajectory shaper**: turns the (possibly jumpy) target into a smooth reference with bounded velocity,
   acceleration and jerk: smooth footage and no aggressive manoeuvres even if the tracker is noisy.
4. **Position, attitude, rate control and allocation**.
5. **Verdict** back to the laptop: Accepted, Modified (with flags) or Rejected (with reason).

### 7.1 Environments and the drone's memory

An environment (`Kite.Simulation.Environments`) is a world (`WorldScene`: buildings, trees, roads, ground areas,
subjects) plus the **site configuration it loads into the drone** (`SiteConfig`: operating area, 120 m ceiling,
no-fly zones with optional height bands, pilot position, geographic origin). The fly-by-wire only knows the site
configuration; it has no obstacle sensing. So buildings must be covered by no-fly zones: in CityLife the three towers
are full-height zones, roofs below 120 m (CityOval, MiCo, the shopping district, offices) are no-fly *below* roof +
10-15 m, and the residences are full-height privacy zones.

The sandbox's map planner shows the two layers separately (map knowledge vs. drone memory), checks a route against
both, and flies it as a `route` ShotPlan through the laptop, after the same pilot steps as any shot (arm, take-off,
switch to SHOT).

### 7.2 Camera: director, camera operator, camera

Four roles, each with one job:

1. **The LLM (server, before the flight) is the director.** It writes the ShotPlan: the flight path, and the
   `cameraSetup` (settings and framing) for the plan, its segments and its legs.
2. **The camera operator (laptop, live) is the vision model.** It keeps the picture as the director asked: the gimbal's
   frame offsets for the position, the zoom for the size, the subject's distance for the focus, and recording on and
   off. It also plays the director's zoom moves (push-ins, pull-outs, the dolly zoom) on the shot's clock
   (`ShotExecutor.CameraClock*`). It uses only detections and telemetry: `Kite.Shots.Perception` places the
   detector's boxes on the ground with the camera pose of their frame, follows every object, picks the subject the
   operator designated (a rough point on the map or the video, never its true position), recognises it by its look
   after it was lost, and reports everyone else it has seen as a bystander. In the simulator the detector is
   `SimulatedDetector`: boxes only, no identities, no world positions (see [VALIDATION.md](VALIDATION.md)).
3. **The drone's camera controller** (`Kite.FlightControl.Payload.CameraController`, in the FBW):
   * accepts camera messages from the operator at any time, and from the AI only with AI authority;
   * clips them to the camera's capabilities (`CameraSpec`) and reports each change in the verdict;
   * lets the operator take the zoom from the AI and give it back (operator > AI), and reports who holds it;
   * gives the gimbal controller the current zoom, so frame offsets stay right at any focal length.
4. **The camera** does autofocus, auto exposure and drives its zoom and focus motors, and reports a `CameraStatus`.
   In the simulator this is `SimCamera`.

The pre-flight check (`CameraPlanning`) stops a plan the camera cannot deliver. In the simulator, `ShotCompliance`
measures the result against the request:
* framing error;
* subject size;
* focus blur, from focal length, aperture and focus distance;
* exposure error;
* smear of the subject during the exposure.

The operator can zoom by hand at any time (in the sandbox: hold Z or X; Shift+Z gives the zoom back to the AI).

Scenario S59 plays a dolly zoom (the hiker within 20 % of its size while the zoom opens about 4x), a 12-second push-in
to 100 mm (0.5 % RMS off its curve) and an operator zoom during a follow (kept exactly; the size is back after the
operator lets go).

Scenario S58 holds a car on the right third at 4K 50p, shutter 180 degrees:
* framing RMS about 0.04 of the half-frame;
* size within 25 % of the request all the time;
* sharp all the time;
* smear about 7 px at 4K.

The gimbal shapes its pan in world yaw, so the picture doesn't swing when the drone turns, and feeds forward the
target's rate, so it holds a turning line of sight without lag.

**Finding the subject on a route.** When a route turns to a moving subject, the operator designates it again, even one
designated earlier: an old track points where the subject was minutes ago. The camera looks where the subject should be.
If the tracker has not seen it for 5 s (2 s to call it lost, then 3 s of looking at the prediction), the camera sweeps
round like a radar at 25°/s until the tracker finds it. The sweep starts at the predicted bearing, turns the way the
subject was moving, and alternates its tilt each turn (-15° far, -35° near). The laptop shows "looking for ... (radar
sweep)". The sweep runs only when the subject should be within 80 % of the tracker's range (200 m). Farther away the
tracker could not see it anyway, so the camera keeps looking where it should be.

Scenario S60 replays a tester's plan: a lap of Torre Generali, then a zigzag over the park filming the jogger. The plan
starts when the jogger is 298 m away at the turn, beyond the tracker's 250 m. The camera looks where he should be and
the tracker finds him 6 s after the turn. Later, trees hide him for 12 s while he follows the curve of his path. The
radar sweep finds him 10.7 s after he is visible again. He is in frame for 82 % of the zigzag. Before the fix the camera
looked where the jogger had been at the start of the plan, and he was in frame about 1 % of the time.

**Segments that end on an event.** A segment can end on an event instead of a duration: "follow the car until it
reaches the next corner", "wait until it gets there", "for two laps". The event is `ShotSegment.Until`
(`SegmentTrigger`). The laptop's executor watches it on the tracker's estimate of the subject: the filtered position,
dead-reckoned for at most 3 s after the last detection, so a lost subject never fires an event by prediction. The
drone is never involved: the fly-by-wire only sees where the next segment sends it.
* **Reaching a point:** the subject comes within the point's radius (15 m for a corner).
* **"The next corner":** the executor picks, once, the first point ahead of the subject's direction of travel (the
  nearest within 60°, never the one it is at). The nearest corner is not used, because it may be behind.
* **Laps:** the subject's direction has turned a full circle per lap (20° of slack) and it is back within 25 m of
  where the segment began.
* **Maximum time:** every event has a mandatory `maxS`. When it runs out the plan moves on, so a car that stops cannot
  hold the plan, and the battery estimate counts it.

A `wait` is a route segment with one hovering waypoint that films the subject until the event. The laptop's status
line shows how far the event is ("until red car reaches the next corner: 40 m from loop north-west corner"), and the
map rings the point. S62 replays a tester's request, "segui la macchina fino alla prima curva e poi inquadra il centro
del boschetto dall'alto": the follow ends with the car 13.6 m from the corner ahead of it, then the drone hovers right
above the copse with the camera straight down for 100 % of the hover. S63 waits above the copse until the car
reaches the north-west corner (it ends 14 m from it), then follows it for one lap (59.6 s, ending 23 m from where the
lap began).

**Hardware note.** The real camera has to expose these controls. Use MAVLink Camera Protocol v2 (a camera definition
file with aperture, shutter, ISO, focus and zoom) or the vendor's SDK. Small fixed-lens gimbal cameras cannot set
aperture or focus and often zoom only digitally: describe the camera with `CameraSpec` (see `CameraSpec.FixedLens`)
and the pre-flight check says what it cannot do.

## 8. Path to hardware

The FBW is written against `IFlightComputer` and the HAL types, so moving to hardware means writing a HAL runtime,
not changing the FBW. Recommended staging:

1. **Software-in-the-loop** (this repository): all scenarios green, Monte Carlo campaign green.
2. **Hardware-in-the-loop**: run the FBW on the target computer, physics on the PC, over the real link radios.
   Measure loop jitter and end-to-end latency.
3. **Tethered tests**, then **controlled-area flights** with an experienced pilot, kill switch tested on the ground
   first, low altitude, far from people (EASA A3 conditions).

**Real-time caveat.** .NET has a garbage collector and is not a hard real-time runtime. The 500 Hz attitude/rate
loop needs bounded jitter. Two options:

* **Recommended for first flights:** keep a proven flight controller (PX4 v1.18 or ArduPilot 4.7 on an STM32
  board) for estimation, the attitude and rate loops (400 Hz), ESC output and the RC receiver. Run the Kite FBW on a
  companion computer (Raspberry Pi 5 / CM5 class) as the supervision and guidance layer: validator, envelope, modes,
  failsafes, shaper. It streams `SET_POSITION_TARGET_LOCAL_NED` (position, velocity, acceleration feed-forward, yaw)
  at 20-50 Hz in PX4 Offboard or ArduPilot Guided mode. A maintained .NET MAVLink library is Asv.Mavlink (MIT,
  targets .NET 10). The flight controller stays an independent safety net:
  * its offboard-loss timeout (`COM_OF_LOSS_T` 1 s) catches a crashed .NET process;
  * the RC receiver is wired to it, so pilot override works even if the companion computer hangs.

  Several PX4 defaults must be changed for this use:
  * `COM_LOW_BAT_ACT` is warning-only;
  * the geofence is off; set `GF_MAX_VER_DIST` <= 120 m and a horizontal limit;
  * `NAV_DLL_ACT` is disabled.

  In this layout `PositionController`, `AttitudeController`, `RateController`, `ControlAllocator` and `StateEstimator`
  run only in the simulator. The guidance output (`PositionReference`) maps directly to the MAVLink setpoint.
* **Later:** run the full Kite cascade on the companion computer, with the PX4/ArduPilot board demoted to I/O.
  Use Linux with PREEMPT_RT (mainline since 6.12), `SCHED_FIFO` on an isolated core, `mlockall`, and no allocations
  in the loop. Published Raspberry Pi 5 measurements with PREEMPT_RT show worst-case wake-up latency of about
  0.16-0.23 ms under stress: fine for 250 Hz, marginal for 1 kHz. No .NET-specific figures exist, so measure GC and
  jitter histograms in hardware-in-the-loop for hours before flying. Use workstation GC, not server GC, and consider
  NativeAOT.
* **Flight termination** must not depend on the .NET process. Use a separate receiver channel to an independent
  motor cut-off (and a parachute for Specific-category work). The operator's emergency kill travels on the data link
  and goes through the FBW: it is an extra way to stop, not the independent termination system.
