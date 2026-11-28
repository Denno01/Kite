# Kite fly-by-wire: architecture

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
   The kill switch is the only way to stop the motors in flight.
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
| `Kite.Shots` | Reference shot executor (Follow, Orbit, Dolly, Reveal, Hold) and ShotPlan JSON | laptop |
| `Kite.Simulation` | 6-DOF physics, motors, battery, wind, sensors, faults, world, subjects, tracker emulation, radio links | PC |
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
  Hold --> Shot: RC switch in Shot + operator StartShot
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
  Manual --> Terminated: kill switch
  Shot --> Terminated: kill switch
```

## 6. Failsafe matrix

| Condition | Detection | Action | Pilot can override |
|---|---|---|---|
| Laptop link lost | no valid message for 1 s | Shot: brake and hold; after 10 s return home. Manual: no change | yes |
| Objective stream stops | active objective TTL expired | brake to a hover, stay in Shot | yes |
| RC link lost | receiver failsafe or no frames for 0.5 s | return home (emergency land without position); arming blocked | n/a |
| Battery low | fuel gauge < 25 % | return home once | yes |
| Battery critical | fuel gauge < 12 % | land in place | yes |
| Geofence / ceiling / VLOS breach | estimated position outside the envelope | hold at a point projected inside, descend below ceiling | Manual is fenced too |
| GNSS lost | no 3D fix for 1 s | with RC: altitude-assist manual; without RC: emergency land | yes |
| Tracking lost | > 15 m from reference for 3 s | Shot to Hold | yes |
| Attitude upset | tilt > 60 deg for 0.5 s | critical event; crash on the ground disarms | - |
| Pilot kill switch | RC switch | motors off immediately | - |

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

* **Recommended for first flights:** keep a proven flight controller (PX4 or ArduPilot on an STM32 flight
  controller) for the inner loops, sensors and ESC output, and run the Kite FBW on a companion computer as the
  supervision and guidance layer: validator, envelope, modes, failsafes, shaper. It sends position/velocity setpoints
  through MAVLink offboard mode. The flight controller's own failsafes remain an independent safety net.
* **Later:** run the full Kite cascade on the companion computer (Linux with PREEMPT_RT, a pinned isolated CPU core,
  `GCSettings.LatencyMode = SustainedLowLatency`, no allocations in the loop, measured jitter), with the PX4/ArduPilot
  board demoted to I/O. Validate the jitter in hardware-in-the-loop before flying.
