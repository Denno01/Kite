# Kite

Prototype **fly-by-wire** for an AI-assisted cinematic drone, written in C#/.NET, plus a **3D sandbox** and a
**validation suite** to test it before any real flight.

The AI (a large model on the server and a light tracker on the field laptop) sends *motion objectives*. The
fly-by-wire validates each one against the flight envelope and the pilot's authority, clips or rejects it, and flies
it with its own estimator and control loops. The AI never touches the motors.

![sandbox](docs/sandbox.png)

## Quick start

**Testers**: double-click `Avvia Kite.cmd`. It checks for the .NET SDK, builds Kite and opens it on the written brief;
`Aggiorna Kite.cmd` fetches the latest version. The guide in Italian is [docs/GUIDA.md](docs/GUIDA.md).

Requirements: .NET SDK 9 or newer (see "Target framework" below), Windows/Linux/macOS with OpenGL 3.3.

```powershell
dotnet build
dotnet test                                                       # unit tests plus the full scenario suite
dotnet run --project src/Kite.Sandbox                             # interactive 3D sandbox, F1 = controls
dotnet run --project src/Kite.Validation -c Release -- --monte-carlo 20   # validation report in validation-report/
```

The sandbox opens on a **boot menu**: pick the environment (the flat **Test field**, or **Milano CityLife** with the
three towers of Parco Tre Torri), the wind and whether to start in 3D or in the **map planner**. **Esc** brings the menu
back during a flight.

A first flight in the sandbox:

1. Press **Enter** to arm (RC arm switch), or skip it: the take-off button arms for you.
2. Press **T**, or **TAKE OFF** on the laptop panel, to take off to the height shown next to it (**-**/**+**, Shift for
   5 m steps, or **PgUp**/**PgDn**; 12 m by default).
3. Press **3** to put the RC switch in SHOT, which enables AI authority.
4. Press **F5** to follow the red car, or **F9** for the brief's example: «segui l'auto rossa, tienila sulla destra
   dell'inquadratura e poi allontanati lentamente per mostrare il paesaggio».

Then try:

* moving a stick (arrows, W/S/A/D) to take over;
* **Ctrl+1** to cut the laptop link;
* **Ctrl+2** to cut the RC link;
* **Ctrl+3** to lose GNSS;
* **Ctrl+7** to make the AI ask for 200 m altitude;
* the **WIND** panel's **Vertical** tab: gradual shear, a shear layer (speed change and turn above a height), an
  updraft/downdraft and thermal or downburst cells (drawn as faint columns in 3D); the profile under the compass shows
  wind speed and vertical air from 0 to 100 m at the drone;
* the **WIND** panel: drag the compass and the speed/gust sliders to see the drift, the tilt margin and the drone's own
  wind estimate;
* **E** to toggle electronic image stabilisation in the camera view;
* **Ctrl+B** to hide the subject from the camera (trees, dust, glare): the drone keeps following the subject's last
  known direction and picks it up again when it reappears;
* **F11**, or the **CLEAR WARNINGS & RESUME** button in the LAPTOP panel, after a failsafe has paused the shot;
* **Ctrl+=** / **Ctrl+-** to make the whole interface bigger or smaller (it scales with the window height by default:
  1.6x on a 1440 p screen), **Alt+Enter** for borderless fullscreen;
* **Tab** (or **M**) for the full-screen **map planner**:
  * it shows the map and, separately, what the drone has in memory: operating area, no-fly zones (red, or orange when
    they only apply below a height) and the VLOS ring;
  * **W** adds waypoints (click on a leg to insert, drag to move, arrows for height and speed);
  * **T** adds targets to record: click a car or a person to track it, or a building or the ground for a fixed point;
  * each waypoint picks what the camera films on its leg: a target, a fixed compass direction with tilt and an
    optional pan (e.g. a 360° skyline pan while hovering), or straight ahead; plus a hover time and recording on/off;
  * waypoints without a hover are flown through on a curve sized for the speed (no stop-and-go); the map draws the
    curved path, **Curve through** off makes the drone stop there, and the check tightens a curve that would pass too
    close to a building;
  * **Independent camera** (toggle above the route): the nose follows the route and the gimbal aims the camera, the
    drone turning only when the gimbal's ±90° pan is not enough. Off: the whole drone turns to point the camera;
  * the pre-flight check flags legs through no-fly zones, points outside the area or the VLOS ring, and buildings in
    the way; it also estimates time and battery;
  * **Category**: *Open A3* (default) also keeps the route 150 m from residential, commercial, industrial and
    recreational areas (outlined on the map); *Specific (authorised)* is for flights under an ENAC authorisation. The
    boot menu marks CityLife "Specific category only";
  * a tracked person or vehicle must be marked **Briefed and agreed to take part** before a route can film it;
  * **FLY MISSION** (Enter) does the pilot's steps for you (arm, take off, switch to SHOT) and starts the route;
  * **Save/Load** use `missions/<environment>.json`, and **Example** loads a ready-made tour;
  * the camera view shows **REC** and the map counts the seconds each target was in frame;
* moving a stick or a switch during **FLY MISSION**'s automatic launch cancels it (the pilot always wins); if a
  pre-arm check keeps failing, the launch stops after 10 s and says why;
* **Ctrl+5** sets the battery to 20 %: the drone returns home, and the battery line shows **LANDS IN … s** as the time
  to the forced landing runs out. At critical (12 %) it stops and counts down 10 s: take over with the sticks, **1**
  (MANUAL) or **R** to land somewhere better, or let it land in place. At 5 % it lands in place anyway;
* **F4** flies the *director's look*: 4K 50p log, 180-degree shutter, focus on the car, the car on the right third at
  30 % of the frame. The camera view zooms, and the HUD shows the camera line (format, f/, shutter, ISO, ND, focal
  length, focus, exposure error, REC) and how close the picture is to the request (framing, size, focus blur, smear).
  Started in flight, the drone refuses the plan's ND16 (filters are fitted on the ground) and the picture comes out
  slightly overexposed. Missions launched from the planner fit the filter first;
* **G**, or **LAND**: an ordinary landing; **G** again (**ABORT LANDING**) before touchdown stops it and holds, at least
  3 m up. A landing started by a failsafe (low battery, lost RC link...) cannot be aborted from the laptop;
* **Shift+G**, or the red **FORCE LAND** button: the drone descends in place whatever the wind (try it with the wind
  sliders at maximum). Only the pilot's sticks or switches can take over.

Other ways to run the sandbox:

```powershell
dotnet run --project src/Kite.Sandbox -- --scenario S36           # watch a validation scenario in 3D
dotnet run --project src/Kite.Sandbox -c Release -- --scenario S03 --vision shadow   # pixel tracking, N hides the panel
dotnet run --project src/Kite.Sandbox -- --fullscreen            # borderless at the monitor's resolution (Alt+Enter toggles)
dotnet run --project src/Kite.Sandbox -- --size 3440x1440         # exact window size; the UI scales with the height
dotnet run --project src/Kite.Sandbox -- --env citylife           # skip the menu
dotnet run --project src/Kite.Sandbox -- --env citylife --mission example   # load the example tour and fly it
dotnet run --project src/Kite.Sandbox -- --scenario S50           # the CityLife tour as a validation scenario
dotnet run --project src/Kite.Sandbox -- --env default --open plan.json   # open a plan (e.g. from kite-brief) to edit and fly
dotnet run --project src/Kite.Sandbox -- --external-ai            # let an external AI process fly it over UDP
python tools/python/kite_client.py                               # then T, wait for Hold, 3 and F5 in the sandbox
```

## From a written brief (local model)

In the sandbox, **F3** opens the map with a request box. Type what to film in Italian or English. A model running on this
PC (LM Studio or Ollama, or a bundled llama.cpp server) draws the route step by step while it writes. Edit the route if
you like, confirm what only the operator can decide, and fly. After a fresh clone there is no model yet: the request
bar offers **Download the model (7.0 GB)**, and `kite-brief setup` does the same. It fetches llama.cpp and gemma-4 12B
at pinned versions and checks them with SHA-256, and after that it needs nothing else. `kite-brief` plans from the
command line too, and can fly the plan headless:

```powershell
dotnet run --project src/Kite.BriefCli -- plan --env default --model google/gemma-4-26b-a4b-qat --assume-briefed --fly `
    --text "Gira attorno al boschetto a 40 metri, poi segui l'auto rossa da destra per 30 secondi"
```

The model only names places and actions on the map. The software draws the route, keeps it clear of buildings and
zones, fills in the camera details the request states, and leaves consent and the operating category to the operator.
See [docs/BRIEF.md](docs/BRIEF.md).

## Layout

| Path | Content |
|---|---|
| `src/Kite.Core` | math (double precision), frame conventions, hardware abstraction types, message contract, limits, geofence |
| `src/Kite.FlightControl` | the fly-by-wire: estimator, position/attitude/rate control, allocation, gimbal, envelope protection, trajectory shaper, modes, failsafes |
| `src/Kite.Link` | wire protocol (JSON + HMAC-SHA256) and UDP transport |
| `src/Kite.Shots` | reference shot executor (Follow, Orbit, Dolly, Reveal, Hold) and ShotPlan JSON |
| `src/Kite.Brief` | written request to flight plan with a local model: map brief, intent schema, compiler, checks and repair ([docs/BRIEF.md](docs/BRIEF.md)) |
| `src/Kite.BriefCli` | `kite-brief`: map, prompt, plan (and fly in the simulator) from the command line |
| `src/Kite.Simulation` | 6-DOF physics, motors, battery, wind, sensors, faults, world, subjects, tracker emulation, radio links |
| `src/Kite.Vision` | [Gimbal pixels, ONNX detection, tracking and Shadow benchmarks](docs/VISION.md) |
| `src/Kite.Testbed` | software-in-the-loop host, safety monitor, flight recorder, scenarios, report, UDP bridge |
| `src/Kite.Validation` | command-line validation campaign |
| `src/Kite.Sandbox` | 3D sandbox (Raylib) |
| `tests/` | unit and integration tests per module |
| `tools/python` | example AI client for the friend's side |
| `samples/plans` | ShotPlan examples (including a CityLife route) and JSON schema for the server model |
| `assets/maps` | optional aerial images for the environments (not shipped, see its README) |
| `missions/` | routes saved from the map planner |
| `docs/` | [architecture](docs/ARCHITECTURE.md), [protocol](docs/PROTOCOL.md), [validation](docs/VALIDATION.md), [EASA/ENAC notes](docs/REGULATORY.md) |
| Flight analysis | [Recorder, feasibility and decision inspector](docs/FLIGHT_ANALYSIS.md) |

## Design decisions

* **Pilot first.** The pilot has a separate RC link. A three-position switch (MANUAL / HOLD / SHOT) is the hardware
  enable for AI authority, a stick movement takes over from any automatic mode, and only the RC kill switch or the
  operator's emergency kill (dashboard button held 1 s) stops the motors; the AI never can. This keeps the operation *automatic*, not *autonomous*, as the EASA Open category requires.
* **Envelope everywhere.** The same envelope applies to AI objectives, manual flight and automatic modes:
  * 120 m ceiling;
  * keep-in area and no-fly zones;
  * VLOS radius around the pilot;
  * stand-off from the subject and from uninvolved people;
  * speed, acceleration and jerk limits;
  * a braking-distance limit at every boundary.
* **Fail predictably.** Each degraded condition (laptop link, RC link, battery, GNSS, geofence, tracking, traffic) maps
  to one documented action, logged with its reason.
* **Same code in simulation and in flight.** The fly-by-wire only sees `Kite.Core.Hal` types. The validated code is
  the code that will fly.

## Before real flights

Read [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) section 8 and [docs/REGULATORY.md](docs/REGULATORY.md). In short:

* **.NET is not hard real-time.** For the first flights, keep PX4 or ArduPilot on a flight controller for the inner
  loops. Run Kite's guidance and supervision on a companion computer over MAVLink.
* Flight termination must be independent of the .NET process.
* The simulator model is generic. Measure your airframe (mass, inertia, motor response) and rerun the suite with
  those values.
* No terrain model and no obstacle sensing yet.
* In Italy you need D-Flight registration with the QR code, the A1/A3 attestato and insurance before the first flight.
  The flight must be in A3 conditions, far from people, on a site checked on D-Flight.

## Target framework

The projects target **net9.0** because that is the newest SDK installed on the development PC. **.NET 8 and 9 both
reached end of support on 10 November 2026.** Install the .NET 10 SDK (current LTS) and change `TargetFramework` in
`Directory.Build.props` to `net10.0`; nothing else needs to change.

## Notes for the AI side (RX 9070 XT)

* **Training:** AMD's ROCm PyTorch builds support the RX 9070 XT (gfx1201) on Linux, and on Windows 11 (natively,
  or through WSL2 as a preview). **Windows 10 is not supported.** The most reliable path is a Linux dual boot
  (Ubuntu 24.04) with the official ROCm PyTorch Docker image. Avoid DirectML for training.
* **Detector licensing:** Ultralytics YOLO is AGPL-3.0 unless you buy a licence. RF-DETR and D-FINE/DEIM are
  Apache-2.0. Add BoT-SORT (MIT, with camera-motion compensation) for tracking.
* **Deployment on the laptop:** export to ONNX and run it with ONNX Runtime from C# or Python. The DirectML provider
  works on any DX12 laptop; an NVIDIA laptop gives the most mature path.
* **Data:** pretrain on synthetic data if useful, but fine-tune and validate on real footage. Footage of identifiable
  people is personal data under the GDPR.

## Licence

MIT, see [LICENSE](LICENSE).
