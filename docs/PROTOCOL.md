# Laptop to drone protocol (v1)

This is the contract between the AI side (tracker, shot executor, dashboard on the field laptop) and the drone's
fly-by-wire (FBW). The AI never sends motor or attitude commands. It sends **motion objectives**, and the FBW
answers each one with a **verdict**: accepted, modified (clipped to the envelope) or rejected.

A runnable example is in [tools/python/kite_client.py](../tools/python/kite_client.py) (standard library only).

## 1. Transport

| | |
|---|---|
| Transport | UDP, one message per datagram, keep datagrams under ~1200 bytes |
| Drone listens on | **127.0.0.1:14550** by default. Remote use requires an explicit IPv4 bind address and a key. |
| Laptop listens on | port **14551** (the drone replies to the address of the last valid sender) |
| Encoding | compact UTF-8 JSON |
| Authentication | required off loopback: `JSON + "\n" + base64(HMAC-SHA256(key, JSON bytes))` |

In the simulator, `--key HEX` authenticates AI requests and replies from the drone.
Use `--bind ADDRESS` to select another interface. The default local bridge accepts only the AI role.
Operator messages over UDP require both keys and a distinct `--operator-key HEX` for the operator role.
The operator key belongs only on the trusted dashboard. Keep it out of the tracker.
When a key is configured on the drone, unsigned or wrongly signed datagrams are dropped. The key is a shared secret
of at least 16 bytes, given as hex. HMAC gives authentication and integrity, not confidentiality. Use an encrypted
radio link or add AEAD encryption before real operations.

## 2. Envelope

```json
{"v":1,"type":"objective","src":"ai","seq":42,"t":12.5,"ttl":0.5,"body":{ ... }}
```

| Field | Meaning |
|---|---|
| `v` | protocol version, must be 1 |
| `type` | `objective`, `command`, `heartbeat` (laptop to drone); `telemetry`, `verdict`, `event` (drone to laptop) |
| `src` | `ai` or `operator` (laptop to drone), `drone` (drone to laptop) |
| `seq` | per-source counter. It must strictly increase, otherwise the message is rejected as a replay |
| `t` | sender clock in seconds, used only for statistics |
| `ttl` | how long, in seconds after reception, the content may be acted on. The drone clamps it to 1 s |

Enum values are written in camelCase (`"hold"`, `"lookAt"`, `"returnHome"`). The drone accepts any letter case on
input. Field names are camelCase.

## 3. Frames and units

* Positions: **NED** metres relative to the home point (take-off pad). `[north, east, down]`, so **altitude 15 m is
  `z = -15`**.
* Velocities: NED m/s. Angles: radians. Yaw 0 = north, +pi/2 = east.
* Image framing offsets: `frameOffsetX` -1 (left edge) to +1 (right edge); `frameOffsetY` -1 (top) to +1 (bottom).

## 4. Laptop to drone

### 4.1 Objective (`type: "objective"`, normally `src: "ai"`)

```json
{
  "position": [52.0, 31.5, -15.0],
  "velocity": [2.1, -0.4, 0.0],
  "heading":  {"mode": "lookAt", "lookAt": [60.0, 40.0, 0.0]},
  "gimbal":   {"mode": "lookAt", "lookAt": [60.0, 40.0, -1.0], "frameOffsetX": 0.33, "frameOffsetY": 0.0},
  "subjectPosition": [60.0, 40.0, 0.0],
  "bystanders": [[120.0, 80.0, 0.0]],
  "speedLimit": 8.0
}
```

| Field | Required | Meaning |
|---|---|---|
| `position` | one of position/velocity | where the drone should be |
| `velocity` | | feed-forward: how the target point is moving (e.g. the subject's velocity) |
| `heading` | | `hold`, `absolute` (`yawRad`), `lookAt` (`lookAt` point), `alongVelocity` |
| `gimbal` | | `angles` (`pitchRad`, `yawRelRad`) or `lookAt` with framing offsets |
| `subjectPosition` | recommended | lets the FBW enforce the minimum stand-off from the subject |
| `bystanders` | recommended | uninvolved people seen by the AI; the FBW keeps at least max(30 m, height, 2 s at max speed) from each. Keep reporting a person for a while after they leave the frame (the reference laptop: 20 s), and place them conservatively (the reference laptop moves each towards the drone by twice its position error) |
| `speedLimit` | | optional extra cap; it can only lower the FBW's limits |

Smooth the subject estimate before building objectives. For example, use an alpha-beta or Kalman filter of about 1 Hz
bandwidth, like `ShotExecutor`. Every centimetre of detection noise in `lookAt` becomes camera shake. In the sandbox,
unfiltered 0.3 m tracker noise produced about four times more shake than everything else combined.

Send objectives at **10 to 20 Hz** with `ttl` around 0.5 s. When the stream stops, the active objective expires and the
drone brakes to a hover. It stays in Shot mode, so the stream can resume.

### 4.2 Command (`type: "command"`)

```json
{"type": "startShot", "param": 0}
```

| Command | Operator | AI | Notes |
|---|---|---|---|
| `takeoff` | yes | no | vehicle armed on the ground, RC link up. `param` = altitude (m) |
| `startShot` | yes | no | only in flight, from Hold, with the pilot's RC switch in SHOT |
| `stopShot` | yes | yes | back to Hold |
| `resumeShot` | yes | no | clear warnings and go back to Shot after a failsafe, pilot or operator hold: in flight, from Hold (or a return home not caused by the pilot's switch), RC switch in SHOT, no blocking failsafe active. The laptop then continues its paused plan |
| `hold`, `land`, `returnHome` | yes | yes | Blocked in manual flight and forced landing. During a normal landing, `hold` and `returnHome` follow the `abortLanding` rule. |
| `abortLanding` | yes | no | call off a landing before touchdown and hold, at least 3 m above the ground. Only for a landing the operator or the AI asked for (`land`, or the end of a `returnHome` they asked for) while no failsafe that requires it (RC loss, battery low/critical, GNSS or estimator failure, attitude upset) is active. A failsafe, pilot or forced landing cannot be aborted from the laptop |
| `forceLand` | yes | no | forced landing in place whatever the wind: descends at the landing rates, accepts wind drift. Afterwards no laptop command can change the mode; only the pilot can take over |
| `trafficAvoid` | yes | yes | manned aircraft seen: abort the shot, descend to 10 m, hold |
| `arm`, `disarm` | only if `AllowOperatorArm` | no | arming is from the RC by default |
| `terminate` | yes | no | emergency kill: motors off at once, the drone falls. The dashboard sends it after the KILL button is held 1 s, three copies against a lost packet. Refused when `AllowOperatorTerminate` is off; the pilot's RC kill switch always works |

The AI may send the permitted flight commands only during an active shot with RC authority.
The operator cannot command motion from Manual or ManualAltitude. A pilot or failsafe return rejects
hold, ordinary landing and traffic-avoidance diversions. Traffic avoidance cannot interrupt a landing.

### 4.3 Heartbeat (`type: "heartbeat"`, `body: {}`)

Send at least **5 Hz**, also when idle. Any valid message keeps the link alive. After **1 s** of silence the drone
declares the laptop link lost. In Shot mode it brakes and holds, and after **10 s** more it returns home. Regaining the
link never resumes a shot automatically: the operator must send `resumeShot` (or `startShot`). While the drone is
not in Shot mode the laptop should stop streaming objectives (they are only rejected) and keep tracking.

### 4.4 Camera (`type: "camera"`)

Camera settings: every field is optional and only the fields present change.

```json
{"resolution":"3840x2160","frameRate":50,"exposure":"shutterPriority","shutterAngleDeg":180,"isoMax":800,
 "nd":16,"whiteBalanceK":5600,"focus":"subject","focusDistanceM":31.5,"focalLengthMm":49,"profile":"log","record":true}
```

| Field | Meaning |
|---|---|
| `resolution`, `frameRate`, `profile` | format: `"3840x2160"`, fps, `standard` / `flat` / `log` |
| `exposure` | `auto`; `shutterPriority` (shutter fixed, the camera adapts aperture then ISO); `aperturePriority` (depth of field fixed); `manual` (shutter and aperture fixed, ISO fixed or auto) |
| `shutterS` or `shutterAngleDeg` | shutter as a time, or as an angle at the frame rate (180 = 1/(2 x fps)) |
| `aperture`, `iso`, `isoMax` | f-number; fixed ISO; highest ISO the auto exposure may use |
| `nd` | ND filter factor (16 = ND16). Without a variable ND it is the filter fitted **before take-off**: in flight a change is refused |
| `exposureCompensationEv`, `whiteBalanceK` | +/- EV; colour temperature (omit for auto) |
| `focus`, `focusDistanceM` | `auto` (frame centre), `subject` (the vision model keeps sending the subject's distance), `manual`, `infinity` |
| `focalLengthMm` | zoom, 35 mm-equivalent |
| `zoomTimeS` | time to reach `focalLengthMm` at an even speed (never faster than the motor); omit = as fast as the motor goes. A stream of targets, each with the time to the next, gives a continuous zoom |
| `operatorZoom` | operator only: `true` takes the zoom from the AI, `false` gives it back. An operator message with a `focalLengthMm` also takes it |
| `record` | start / stop recording |

The operator may set the camera at any time. The AI may only set it while it has authority (Shot mode, pilot's
switch in SHOT). The drone clips every request to what the camera can do and answers with a verdict: `accepted`,
or `modified` with constraint `cameraLimit` and a `detail` saying what changed (e.g. `camera: fixed aperture f/2.0;
fixed-focus lens: focus cannot be set`). The camera is a payload: nothing here can change how the drone flies.

**Who has the zoom.** Operator over AI, as for everything else. Once the operator has taken the zoom, the drone drops
`focalLengthMm` and `zoomTimeS` from the AI's camera messages (verdict `modified`, detail `zoom held by the
operator`; the rest of the message still applies) until the operator sends `operatorZoom: false`. Telemetry carries
`operatorZoom: true` meanwhile, so the AI can stop asking.

## 5. Drone to laptop

* `telemetry` (10 Hz): mode, armed, landed, position, velocity, attitude `[w,x,y,z]`, altitude, distances from home and
  pilot, gimbal, battery, link states, active failsafes, estimator health, reference and active target, last verdict,
  pre-arm failures, status text, low-speed mode, current speed limit, `forcedLandingInS` (seconds until the battery
  forces a landing: the critical countdown, or an estimate from the drain rate when under 5 minutes), `camera` (the
  settings actually in use, `zoomRatio`, `focusDistanceM`, `recording`, and `exposureErrorEv`, the metered exposure
  error: + overexposed).
* `verdict` (one per objective or command):
  `{"time":..,"source":"ai","sequence":42,"kind":"modified","constraints":"altitudeCeiling, noFlyZone","reject":"none","detail":null}`
* `event`: mode changes, failsafes, rejections (rate-limited): `{"time":..,"severity":"warning","category":"mode","message":".."}`

### Verdicts

| `kind` | Meaning |
|---|---|
| `accepted` | flown as requested |
| `modified` | flown after clipping; `constraints` says why (`altitudeCeiling`, `altitudeFloor`, `geofenceKeepIn`, `noFlyZone`, `pilotDistance`, `horizontalSpeed`, `verticalSpeed`, `subjectStandoff`, `bystander`, `lowSpeedMode`, ...) |
| `rejected` | not flown; `reject` says why: `invalidNumber`, `malformed`, `outOfSequence`, `expired`, `wrongMode`, `notAuthorized`, `rateLimited`, `unsafe` |

## 6. Authority, in one paragraph

The pilot's RC is a separate radio and always wins. Any stick movement during an automatic mode hands control to the
pilot. The RC mode switch must be in **SHOT** for AI objectives to be executed. Moving it out of SHOT, or losing the
RC link, ends the shot immediately. Failsafes come next, then operator commands, then the AI.

## 7. Shot plans (server to laptop)

The server's large model turns a preset or a free-text prompt into a **ShotPlan** JSON. The laptop's shot executor
(`Kite.Shots.ShotExecutor`, or your own) turns that plan into objectives. Schema:
[samples/plans/shotplan.schema.json](../samples/plans/shotplan.schema.json). Examples, including the brief's Italian
prompt: [samples/plans/](../samples/plans/).

### 7.0 The director's look (`cameraSetup`)

A plan, a segment and a route waypoint can each carry a `cameraSetup`: camera `settings` (the fields of section 4.4)
and `framing`.

* `subjectX` and `subjectY` put the subject in the frame, -1..1 (+x right, +y down): 0.33 is the right third.
* `subjectHeight` is the height of the subject's box as a fraction of the frame height. The zoom keeps it there.
* `leadRoom` keeps the subject on the side opposite to its motion.

and a `zoom` move: a zoom that changes during the segment or route leg. Exactly one of:

* `toMm` (with optional `fromMm`): a focal-length move, a slow push-in on a detail or a pull-out that opens the view;
* `toSubjectHeight` (with optional `fromSubjectHeight`): the subject grows or shrinks in the frame;
* `keepSize: true`: the dolly zoom ("vertigo"). The subject keeps the size it has when the move starts while the drone
  flies towards or away from it; the zoom does the opposite of the distance.

`startS` delays it, `durationS` sets its length (omit: the whole segment or leg; 8 s when the segment has no end),
`ease` is `smooth` (default) or `linear`. The clock is the segment's (Dolly and Reveal: from the start of their move);
on a route, the leg's, or the hover's when the waypoint hovers (like a pan), and consecutive legs with the same
`cameraSetup` count as one leg. Example:

```json
"cameraSetup": { "zoom": { "toMm": 100, "startS": 3, "durationS": 12 } }
```

Inner levels refine outer ones field by field. Example:
[samples/plans/directors-look.json](../samples/plans/directors-look.json).

The flight path comes from the plan. The look is held live by the **camera operator** on the laptop, the job of the
small vision model (`Kite.Shots.CameraOperator`). It:

* sends the settings when a segment or leg starts, and records only while it should;
* places the subject with the gimbal's frame offset, corrected by what the detector sees;
* zooms to the requested size, but widens when the subject sweeps across the view or nears the edge, and zooms out to
  find it again when it is lost (then goes back to the director's zoom). The zoom for a size follows the distance at
  once (subject scale x distance), so the size holds while the drone moves;
* plays the `zoom` moves, sending each target 0.4 s ahead of the curve with `zoomTimeS`, so the lens moves evenly;
* leaves the zoom alone while the operator holds it;
* in `subject` focus, keeps sending the subject's distance.

Before take-off, `Kite.Shots.CameraPlanning.Check` compares every setup with the camera and the expected light. It
refuses an aperture the lens lacks, a shutter longer than a frame, focus on a fixed-focus lens, more light than any
ND filter can take (and says which ND to fit), or a zoom move beyond the lens or on a camera without zoom. It warns
about digital zoom, zoom moves faster than the motor, and shutters far from 180 degrees.

### 7.1 Routes and record targets

A `route` segment flies through `waypoints` in order (metres north/east of the home pad, height above the ground,
speed on the leg, optional hover). Each waypoint can name a `lookAt` target from the plan's `targets` list: either a
tracked subject (`subjectId`, the laptop's tracker follows it) or a fixed point (`north`, `east`, `heightM`, e.g. the
upper floors of a tower). Without `lookAt` the camera looks ahead, slightly down. `endAction` (`hold`, `returnHome`,
`land`) is what the laptop asks for when the plan ends.

A tracked target carries `"briefed": true` once the operator confirms the people filmed are involved persons who were
told the risks and agreed to take part (UAS.OPEN.050); the pre-flight check refuses a route that films an unconfirmed
subject. `category` (`openA3`, the default, or `specific`) says what the plan is meant for: in `openA3` the check also
refuses a route that comes within 150 m of a residential, commercial, industrial or recreational area on the map
(UAS.OPEN.040(2)). See [REGULATORY.md](REGULATORY.md).

Instead of a target, a waypoint can give a `camera` direction: `bearingDeg` (compass), `pitchDeg` (tilt) and an
optional `sweepDeg` pan (during the hover, or along the leg without one; `360` = a full clockwise turn). With
`"independentCamera": true` the gimbal aims the camera and the nose keeps following the route; the drone only turns as
much as the gimbal's pan range (±90°, kept 15° inside it) requires. Without it the whole drone turns to point the
camera. This lets the server model describe the shot ("film the tower while flying north, then pan the skyline")
without planning the vehicle's yaw. Example:
[samples/plans/citylife-tour.json](../samples/plans/citylife-tour.json).

Waypoints without a hover are **flown through on a curve** instead of being stopped at: `Kite.Shots.RoutePath` joins
the straight legs with circular turns sized for the speed (radius v² / 2 m/s², so 8 m/s gives 32 m), cut back so a turn
uses at most 45% of either leg, with the speed reduced to √(2·R) where a turn had to be tightened. The waypoint counts
as passed half way round its curve. `turnRadiusM` sets the radius by hand; `0` makes the drone stop at the waypoint and
then turn. Hovers, the last waypoint, hairpins (> 165°) and nearly vertical legs are always stops. The executor streams
a point moving along this path with the path velocity as feed-forward, and never more than about 6 m (or 1.5 s) ahead
of the drone, so a drone held back by wind is not pulled across a corner.

The path is computed from the waypoints alone, so it can be checked before flight: `RoutePlanning.Check` samples the
curves, not the straight lines, and `RoutePlanning.FitCorners` tightens a curve (down to a stop) that would come closer
to an obstacle, a no-fly zone or the edge of the area than the waypoint itself. The map planner flies the fitted
waypoints (S53).

Routes are still flown as ordinary objectives, so the fly-by-wire validates and clips every one of them. Check a route
before flight with `Kite.Shots.RoutePlanning.Check` (operating area, ceiling, no-fly zones with their height bands,
VLOS distance, unknown targets, optionally obstacles from a map): a leg that crosses a no-fly zone would otherwise
stop at its boundary.
