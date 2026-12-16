# From a written brief to a flight plan (local model)

`Kite.Brief` turns a request such as *"Gira attorno al boschetto a 40 metri, poi segui l'auto rossa da destra per 30
secondi"* into a checked `ShotPlan`, using a model running on the local PC. The model never flies anything: it proposes,
the software draws and checks, the operator approves.

## Pipeline

1. **Map brief.** `MapKnowledge.FromScene` lists what the model may refer to, one line each, with ids:
   * named places (lawns, corners, meadows, squares, paths);
   * labelled buildings, with footprint and height;
   * named roads;
   * the participants (the people and vehicles taking part), each with the route the production gave them and roughly
     how fast: **never where they are now**, which nobody knows before the flight (in flight the tracker finds them).
     Passers-by are not on the map at all; the model is told it may film only the participants and must not put one
     of them in the place of someone else the request describes (a passer-by);
   * no-fly zones with their height bands;
   * the operating area, the ceiling, the distance limit from the pilot, and the land use.

   Places carry Italian aliases (chiesa, cascina, boschetto, prato nord, "lo storto"...).
2. **Model.** `BriefPipeline` sends the system prompt (`Prompts.System`: role, rules, actions, camera capabilities, two
   examples, the map brief) and the request. The answer is constrained to the `MissionIntent` JSON schema
   (`IntentJson.Schema`, sent as the OpenAI `response_format`), so it always parses.
3. **Intent.** A short list of steps (`goto`, `orbit`, `alongRoad`, `follow`, `reveal`, `dolly`, `hold`, `pan`)
   that refer to ids, plus a camera `look` and an end action. A step can carry a `zoom` that changes during it:
   `toMm` (a push-in or pull-out to a focal length), `toSize` (the subject's height in the frame) or `vertigo` (the
   dolly zoom, on a dolly only), with optional `durationS` and `startS`. One `orbit` step is one lap (`degrees` 720 for
   two). On an orbit of a place or an `alongRoad`, the heights and speeds can change from point to point:
   `heightRangeM` [low, high] and `speedRangeMps` [slow, fast] give each point its own value in the range (spread
   evenly, the same plan every time), and `toHeightM` climbs or descends steadily (a spiral). The model never writes
   raw waypoints for the whole flight.
   **Events instead of times.** A `follow`, an orbit of a subject, or a `wait` can carry an `until`; the step then
   ends when that happens:
   * `{"subjectReaches": "<place>"}` ends it when the subject reaches that place;
   * `{"subjectReaches": "next-corner"}` ends it at the first road corner ahead of the subject, "la prima / prossima
     curva", worked out in flight;
   * `{"laps": n}` ends it after the subject has gone round n times.

   A `wait` step hovers where the drone is, or at a `place`, with the camera on the subject, until its `until`
   happens; then the next step starts ("aspetta che la macchina arrivi alla curva, poi seguila"). `goto` with
   `overhead` flies right above the place, clear of what stands there by 15 m, and films it with the camera straight
   down ("dall'alto", "from above"). The compiler turns `until` into the plan's `ShotSegment.Until` (`SegmentTrigger`):
   * the points: one place, or every road corner of the map with `next`;
   * the subject;
   * a mandatory `maxS`. It is the one asked for, otherwise a generous guess from the subject's speed on the map: the
     distance to the place twice over, or a lap of its loop road half again. The battery check counts it.
4. **Compiler.** `IntentCompiler` draws the steps on the map:
   * orbits become arcs of waypoints: the smallest radius that keeps the whole circle clear of zones, inside the area
     and within sight of the pilot, otherwise the longest reachable stretch (a tower against the area edge gets a
     145-degree arc, with a note);
   * road runs follow the road between two places. An orbit of a road ("fai un giro sopra il loop": the 12B wrote
     `orbit` with `place: "road-loop"`) is flown as a lap along it, and `lookAt` a road is dropped (the camera looks
     ahead). Before, the first was refused with "unknown place 'road-loop' (did you mean road-loop...?)", and the
     model repaired it into an orbit of one straight of the loop. A goto to a road now says to use `alongRoad`;
   * named buildings are approached with a stand-off, and points are pushed clear of zones and pulled within sight;
   * the hop between steps goes round no-fly zones (the drone's own return-home planner);
   * subject shots become the follow/orbit/reveal/dolly presets. The step after one starts from an unknown position,
     so its route begins with a **transit**: the drone climbs straight up to the map's transit height (above every
     obstacle and height-limited zone), cruises to a point above the destination, and descends there;
   * trailing "go to the home pad" steps become the plan's end action;
   * heights and speeds are clamped to the limits; at most 12 steps.
5. **Request coverage.** The camera details a request states (4K, 25 fps, log, 180-degree shutter, left/right third,
   in focus, ND, white balance) are read from the text and filled in where the model dropped them. A focal length or a
   zoom move nobody asked for is removed (the request must mention a zoom, mm, tele, vertigo, "stringi su"...).
   Laps are counted as the request counts them: with "un giro" / "one lap" / "due giri" in the request, consecutive
   orbits of the same centre beyond that number become one orbit of that many laps, their heights and speeds kept as
   ranges (the small model split one lap into two or three circles to change height, a tangle on the map), and a lone
   orbit longer than asked is cut. "Altezze diverse" / "velocità diverse" / "different heights" with one value on the
   step fills the range: about ±30 % of the height (at least 10 m apart) and 0.6 to 1.4 times the speed. "Salendo da
   20 a 60 metri" / "climbing from 20 to 60 m" on the one orbit or road run sets heightM 20 and toHeightM 60 (the
   26B model kept one number, and the repair then asked it for heightM 60).
   The 12B also scatters a shot's numbers into extra steps. "Segui l'auto per 30 secondi" became a follow without
   a duration followed by a hold of 30 s; "a 25 metri" became a goto without a place at 25 m; after a dolly it wrote
   ten holds of 1 s, up to the step limit. A bare hold or a placeless goto right after a follow or dolly gives the
   shot its missing duration and height and is removed. Repeated holds and pans are removed, and so are hovers of 2 s
   or less that the request did not ask for ("fermo", "resta", "hover"... keep them). A height no step carries goes
   to the step the sentence around it describes ("segui il jogger ... a 25 metri": the follow).
   A condition on the subject is not a move of the drone. On "segui la macchina fino alla prima curva e poi inquadra
   il centro del boschetto dall'alto", the 12B wrote three steps: a 30 s follow, a goto of the drone to the corner,
   and an orbit of the copse. With "fino a" / "finché" / "until" in the request, a follow or wait followed by a goto
   to a place ends when the subject reaches that place, and the goto is removed. With "prima / prossima curva" or
   "next corner" it ends at the next corner. A duration the request did not state is dropped. "Per un giro" / "for
   two laps" on a follow, with no orbit or road run in the plan, becomes the subject's laps. With "dall'alto" /
   "from above" and one goto or orbit of a place, that step becomes an overhead goto (an orbit only when the request
   does not ask to go round). A `wait` without an event is a hover. A hover that repeats the one before goes; so do
   hovers of lengths the request never says, once the hover it asked for is in the plan (the 12B followed "resta
   fermo 45 secondi" with another 45 s and ten of 10 s). With events in the suite, gemma-4 12B on the built-in server
   passes 24 of 24 cases: it-follow-to-next-corner, it-wait-then-laps and en-follow-until-place are new. When this changes
   the steps, the repair message carries the tidied plan, so its step numbers match. On the 12B these rules, the
   road-lap fix and a second try on a server's empty answer took the suite from 14 to 20 of 21 cases.
6. **Checks.** Waypoints are raised over height-limited zones (a low roof's zone plus the drone's margin), corners
   are fitted, then the route check runs: obstacles, zones, the area, unreachable points, line of sight, Open A3 land
   use. Then the plan validation, a battery check (about 15 minutes of plan), and the camera check. If the light needs
   an ND filter, the software sets it and the crew is asked to fit it.
7. **Repair.** What the model can fix goes back to it (up to 2 rounds): unknown places, legs through zones, impossible
   camera settings, a plan longer than the battery, an answer cut off because it ran away (the schema also caps the
   steps at 12).
8. **Decided by the operator, not the model:**
   * consent of the filmed subjects;
   * the Specific category on restricted sites;
   * flying over places noted as crowded;
   * fitting the ND filter.

   These are listed as operator checks.

## In the sandbox (the tester's way)

The request box sits at the bottom of the map planner. Press **F3** in the 3D view (or pick *Written brief* in the start
menu, or press B there) and the map opens with the cursor in it. `Avvia Kite.cmd` (repository root) builds the sandbox
and opens the start menu with *Written brief* chosen; the testers' guide in Italian is [GUIDA.md](GUIDA.md).

An empty planner shows the three steps (ask, check, fly) and **Try one**: requests that pass the evaluation suite with
the built-in model, one click puts them in the box.

1. **Ask**: type or paste (Ctrl+V) what to film, in Italian or English. Enter (or *PLAN IT*) sends it; Shift+Enter
   starts a new line; *try an example* fills one in. The box selects like any text field (drag, double click for a
   word, triple click for all, Shift with the arrows, Ctrl+A), Ctrl+C/X/V work on the selection, Ctrl+Z/Ctrl+Y undo
   and redo. The dot next to the model's name is green when the server answers
   (`kite-llm.json`; without it, the built-in model once downloaded, else LM Studio on port 1234); a click on the name
   picks another model the server offers. On a PC without a model the bar offers **Download the model (7.0 GB)** (see
   *The built-in model* below).
2. **Watch it draw**: while the model writes, every step it closes is compiled and drawn on the map at once, each step
   in its own colour, with a pulsing ring where the pen is. Above the box: the summary as it is being written, and the
   step being written now.
3. **The result**:
   * a single route becomes the planner's route: waypoints you can drag, add and delete, with the usual pre-flight
     check; *FLY MISSION*.
   * a plan with shots of a moving subject (follow, orbit a person...) or several routes keeps its steps (*Plan · N
     steps* in the sidebar, each in its colour on the map): *FLY THE PLAN*.
   The sidebar's *From the written brief* card has the summary, the camera settings, what the model could not fix and
   the software's adjustments. *Answer in the request box* is for the model's questions.
4. **Edit it** (optional): a click on a step selects it, and the other steps fade on the map.
   * A route step (an orbit of a place, a goto, a road) opens on the map with *Edit on the map*, or as soon as one of
     its waypoints is dragged. It is then an ordinary route: drag, insert (click a leg with the Waypoint tool),
     delete, height, speed, hover and camera per waypoint. It is checked from where the step before it ends. *Done*
     (or Enter) puts it back in the plan; a step left without waypoints is removed.
   * A shot of a subject gets steppers: distance and height (follow), radius and height (orbit), start and end
     (dolly, reveal), the duration, or the longest wait for its event (*until*).
   * *Move up*, *Move down* and *Delete step* reorder and remove steps; Ctrl+Z takes back any change.

   Once edited, the model's verdict no longer applies: the planner checks the whole plan itself (each route fitted to
   the map from where its step starts, the route check, the plan's rules, the camera, one battery) and shows *Your
   edits check out* or *To fix before flying*. A problem the model could not fix can be fixed by moving a waypoint.
   The plan flown is the one checked, with the curves fitted.
5. **Only you can confirm these**: consent, Specific category, crowded places, ND filter. Tick each one before flying.
   Ticking a consent check also marks that subject as briefed in the route.

**Errors on the map**:
* **red** is a problem with the route itself (a no-fly zone, a building, the operating area, line of sight): drag the
  waypoint;
* **orange** is the Open A3 rule (150 m from residential, commercial and recreational areas). On a site that is
  Specific category only (CityLife) no route can satisfy it, so it is one grouped entry with *I have the authorisation:
  fly as Specific*. Ticking the brief's "needs the Specific category" check does the same.

Hovering a red or orange waypoint or leg shows what is wrong with it. A click on the error chip at the top of the
sidebar scrolls to the pre-flight check. `kite-brief check --env citylife --plan logs/brief/.../plan.json
[--category specific]` prints the same check for a saved plan.

Ctrl+Z goes back to the route you had before the request. Every request is logged to `logs/brief/<time>-<environment>/`
(`request.txt`, `result.txt`, `transcript.txt`, `intent.json`, `plan.json`, `system-prompt.txt`); *open log* shows the
folder. It is git-ignored, so testers zip it and send it back.

```powershell
# the map with a request already sent to the model
dotnet run --project src/Kite.Sandbox -- --env citylife --brief "Gira attorno a Torre Generali, poi segui il jogger"
# a saved plan (kite-brief plan --out, or logs/brief/.../plan.json) opened to edit; it flies only from FLY THE PLAN
dotnet run --project src/Kite.Sandbox -- --env citylife --open logs/brief/<time>-citylife/plan.json
```

## Running it from the command line

```powershell
# a model server: LM Studio (lms server start, with a model loaded) or Ollama
dotnet run --project src/Kite.BriefCli -- map --env citylife                 # what the model reads
dotnet run --project src/Kite.BriefCli -- plan --env default --model google/gemma-4-12b-qat `
    --text "Gira attorno al boschetto a 40 metri, poi segui l'auto rossa da destra per 30 secondi" `
    --assume-briefed --fly --log runs/1                                       # plan, check, fly in the simulator
dotnet run --project src/Kite.BriefCli -- fly --env default --plan runs/1/plan.json
```

Settings live in `kite-llm.json` (sample: [samples/kite-llm.json](../samples/kite-llm.json)): endpoint, model,
temperature, seed, `reasoningEffort`, and optionally `server`, a bundled llama.cpp server (`LlamaServerHost`) for a
self-contained install; its relative paths start at the settings file's folder.

`reasoningEffort` is `none` by default. gemma-4 12B is a thinking model: with the 4,500-token prompt it reasoned for
49 s, spent 2,497 of the 2,500 tokens on it and sent an empty answer. With reasoning off it answers in 4-11 s. The
request carries `reasoning_effort`, and the bundled server is started with `--reasoning off`. A server that
refuses the field is asked again without it, and an answer lost to reasoning is reported as such.

## The built-in model (a fresh clone)

The model is not in git (7 GB; GitHub refuses files over 100 MB). After a clone, the sandbox's request bar shows
**Download the model (7.0 GB)**; `kite-brief setup` does the same from the command line. `BuiltInModel` pins what is
fetched and its SHA-256:

| File | From | Size |
|---|---|---|
| llama.cpp b13171 server, Vulkan build (+ its MIT licence) | github.com/ggml-org/llama.cpp releases | 39 MB |
| gemma-4-12B-it-QAT-Q4_0.gguf (Apache-2.0) | huggingface.co/lmstudio-community/gemma-4-12B-it-QAT-GGUF | 7.0 GB |

They go where the settings' `server` block points: without a `kite-llm.json`, `vendor/llama/` and `models/` in the
repository (both git-ignored), and from then on the app uses them by itself. With a `kite-llm.json` whose `server` block
names the built-in model file (the tester package), the missing files are fetched to its paths; another model file is
left to the user. Downloads go through a `.part` file. *Pause* (or a closed app) resumes from it with a Range request, a
stalled connection reconnects, and a file whose SHA-256 differs is deleted and refused. Before starting, the app checks
the free disk space.

## The tester package (model built in)

```powershell
# once, if vendor\llama is missing: dotnet run --project src\Kite.BriefCli -- setup   (without a kite-llm.json)
powershell -ExecutionPolicy Bypass -File tools\package-tester.ps1 -Zip              # model included (7 GB)
powershell -ExecutionPolicy Bypass -File tools\package-tester.ps1 -NoModel -Zip     # about 80 MB: the app downloads it
```

`dist\Kite-tester` (and `.zip`): the sandbox and `kite-brief.exe`, self-contained (no .NET to install, about 80 MB),
`llama\` (the Vulkan build runs on AMD, NVIDIA and Intel GPUs, on the CPU without one), `models\` (by default the
gemma-4 12B QAT Q4_0 from LM Studio's folder, 7 GB), `kite-llm.json` with the `server` block, `Kite.cmd` to start it,
`LEGGIMI.txt`, the evaluation suite, the licences. Aerial images are not included. The app starts the server when the
written brief is first used and stops it on exit.
`--log DIR` keeps the intent, the full transcript and the system prompt.

## First results (gemma-4-E4B Q4_K_M on LM Studio, RX 9070 XT)

| Request | Model | Plan | Simulated flight |
|---|---|---|---|
| Italian: orbit the copse at 40 m, follow the red car from the right for 30 s | 7 s, 1 round | 13-point orbit + 30 s follow | completed, landed |
| English, cinematic: farmhouse reveal to 60 m, road loop with the car on the left third, 4K 25p log, 180-degree shutter | 12 s, 1 round | camera settings filled from the request, ND4 asked of the crew | completed, framing RMS 0.11, 100 % sharp, exposure right |
| Italian, CityLife: orbit Torre Generali at 80 m, jogger along the jogging loop, 360-degree pan over the park | 15-18 s, 1 round | orbit, follow, pan; Specific category, consent and crowded square for the operator | completed, landed, 6 m from the nearest zone |
| Italian, CityLife: tour of every lawn, then round all three towers | 24 s, 1 round | 12 steps, 7.6 min; two tower orbits cut to the reachable arc; waypoints raised over the shopping district's zone | completed in 442 s, landed, 2 clipped objectives |

What a 4B model gets wrong, and how the software deals with it:
* **Camera details dropped:** filled from the request.
* **Unrequested 50 mm focal lengths:** removed.
* **A request's numbers dropped** (a follow without its "per 30 secondi", a height missed), measured by the
  evaluation suite: a single duration for a single timed step without one is placed by the software; any other height
  or duration no step carries is sent back to the model once, and never blocks the plan (it stays as a note).
* **"1080p" or "4K" in the look:** read as 1920x1080 and 3840x2160 (they used to cost a repair round).
* **A dolly without a duration:** it lasts its move plus 5 s (it used to never end on a moving subject).
* **The summary language:** fixed with an explicit hint.
* **"Torna a casa" as six extra steps** (goto home at 5 m, pans): trailing home steps become the end action, and the
  prompt says so. The low hop across the field after the follow is what the transit height now prevents.
* **Runaway answers** (30 orbit steps, cut off at the token limit): the schema caps the steps and a cut-off answer gets
  a precise repair message.
* **Plans longer than a battery** (slow orbits of every lawn): sent back with the time budget.

## Evaluation suite

[samples/eval/brief-suite.json](../samples/eval/brief-suite.json) holds written requests and what a good plan must
contain: the steps (action, place or subject, and the numbers the request gave), the end action, the camera settings, the
operator confirmations it must raise, what it must never do (follow a participant when asked to film a passer-by, orbit a place in a no-fly zone), and
whether the model should ask instead of planning. `kite-brief eval` runs every case through the real pipeline, model and
software together, and scores it check by check:

```powershell
dotnet run --project src/Kite.BriefCli -- eval                              # the model in kite-llm.json, every case
dotnet run --project src/Kite.BriefCli -- eval --fly                        # ...and fly every ready plan in the simulator
dotnet run --project src/Kite.BriefCli -- eval --models google/gemma-4-e4b,qwen/qwen3-8b --runs 3   # compare, 3 seeds each
dotnet run --project src/Kite.BriefCli -- eval --cases it-road-run,ask-when-unclear                 # some cases only
```

How a case is scored:
* **Steps** are matched by action and target (map ids; the model's names and aliases are resolved first; a place is also
  satisfied by a `lookAt`), in order unless `inOrder` is false, then by the numbers: heights within 10 % (at least 3 m),
  durations within 20 % (5 s), speeds within 20 %, degrees within 15 %. A failed step says why: *missing*, *out of
  order*, or *height 70 m, expected 40*.
* **The summary** must be in the request's language.
* **The camera look** is compared after the software filled in what the request stated: the question is what the
  operator gets, not whether the model wrote it.
* **With `--fly`**, every ready plan is flown (the operator having confirmed what it asked) and scored on completion,
  safety violations and landing.

Alongside the checks the report counts what costs time even when the end result is right: repair rounds, plans ready at
the first answer, ids the model invented and later fixed, camera settings the software had to fill in, tokens and seconds.
Each run writes `report.md`, `report.json` and one transcript per case to `logs/eval/<time>-<model>/` (not in git: the
reports are local measurements; copy one into `docs/` when it matters).

First scores (gemma-4-E4B on LM Studio, seed 7, ready plans flown):

| Run | Cases | Checks | Ready | First round | What changed |
|---|---|---|---|---|---|
| baseline | 10/15 | 98/106 (92 %) | 80 % | 73 % | |
| after the fixes | 12/15 | 102/106 (96 %) | 80 % | 60 % | durations placed or asked for, "1080p"/"4K" read, dolly duration, prompt rules for numbers and "panoramica" |

What the first run found:
* **A dolly that never ended** (no duration on a moving subject). Its flight then ran past 15 minutes and showed a heading
  drift of the FBW's estimator on long flights, since fixed (see [VALIDATION.md](VALIDATION.md), "Fixed: tilt and heading drift").
* **Durations dropped by the model** in three follow steps, even when the summary repeated them.
* **"Panoramica completa" planned as an orbit.** Still the case after the prompt rule.
* **Heights dropped** on a follow and a dolly. The model is asked once, but does not always add them.

The first-round rate fell because the model is now asked about the numbers it dropped. The checks the plan passes went
up. Two answers of the second run came back empty from the server; the runner counts them as failed cases ("model
errors" in the totals) without stopping.

## Next

* packaging: try the package (and the Download button) on a machine without LM Studio.
* events: "until" on route steps ("orbit the copse until the car reaches the corner"), and conditions on the drone
  rather than the subject.
