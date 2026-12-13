# From a written brief to a flight plan (local model)

`Kite.Brief` turns a request such as *"Gira attorno al boschetto a 40 metri, poi segui l'auto rossa da destra per 30
secondi"* into a checked `ShotPlan`, using a model running on the local PC. The model never flies anything: it proposes,
the software draws and checks, the operator approves.

## Pipeline

1. **Map brief.** `MapKnowledge.FromScene` lists what the model may refer to, one line each, with ids:
   * named places (lawns, corners, meadows, squares, paths);
   * labelled buildings, with footprint and height;
   * named roads;
   * subjects, marked as part of the shoot or never to be filmed;
   * no-fly zones with their height bands;
   * the operating area, the ceiling, the distance limit from the pilot, and the land use.

   Places carry Italian aliases (chiesa, cascina, boschetto, prato nord, "lo storto"...).
2. **Model.** `BriefPipeline` sends the system prompt (`Prompts.System`: role, rules, actions, camera capabilities, two
   examples, the map brief) and the request. The answer is constrained to the `MissionIntent` JSON schema
   (`IntentJson.Schema`, sent as the OpenAI `response_format`), so it always parses.
3. **Intent.** A short list of steps (`goto`, `orbit`, `alongRoad`, `follow`, `reveal`, `dolly`, `hold`, `pan`)
   that refer to ids, plus a camera `look` and an end action. The model never writes raw waypoints for the whole flight.
4. **Compiler.** `IntentCompiler` draws the steps on the map:
   * orbits become arcs of waypoints: the smallest radius that keeps the whole circle clear of zones, inside the area
     and within sight of the pilot, otherwise the longest reachable stretch (a tower against the area edge gets a
     145-degree arc, with a note);
   * road runs follow the road between two places;
   * named buildings are approached with a stand-off, and points are pushed clear of zones and pulled within sight;
   * the hop between steps goes round no-fly zones (the drone's own return-home planner);
   * subject shots become the follow/orbit/reveal/dolly presets. The step after one starts from an unknown position,
     so its route begins with a **transit**: the drone climbs straight up to the map's transit height (above every
     obstacle and height-limited zone), cruises to a point above the destination, and descends there;
   * trailing "go to the home pad" steps become the plan's end action;
   * heights and speeds are clamped to the limits; at most 12 steps.
5. **Request coverage.** The camera details a request states (4K, 25 fps, log, 180-degree shutter, left/right third,
   in focus, ND, white balance) are read from the text and filled in where the model dropped them. A focal length
   nobody asked for is removed.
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

## Running it

```powershell
# a model server: LM Studio (lms server start, with a model loaded) or Ollama
dotnet run --project src/Kite.BriefCli -- map --env citylife                 # what the model reads
dotnet run --project src/Kite.BriefCli -- plan --env default --model google/gemma-4-e4b `
    --text "Gira attorno al boschetto a 40 metri, poi segui l'auto rossa da destra per 30 secondi" `
    --assume-briefed --fly --log runs/1                                       # plan, check, fly in the simulator
dotnet run --project src/Kite.BriefCli -- fly --env default --plan runs/1/plan.json
```

Settings live in `kite-llm.json` (sample: [samples/kite-llm.json](../samples/kite-llm.json)): endpoint, model,
temperature, seed, and optionally `server`, a bundled llama.cpp server (`LlamaServerHost`) for a self-contained install.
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
* **A request's numbers sometimes ignored** ("a 80 metri" became the height in one run and was missed in another):
  for the evaluation suite to measure.
* **The summary language:** fixed with an explicit hint.
* **"Torna a casa" as six extra steps** (goto home at 5 m, pans): trailing home steps become the end action, and the
  prompt says so. The low hop across the field after the follow is what the transit height now prevents.
* **Runaway answers** (30 orbit steps, cut off at the token limit): the schema caps the steps and a cut-off answer gets
  a precise repair message.
* **Plans longer than a battery** (slow orbits of every lawn): sent back with the time budget.

## Next

* the in-app brief screen (text box, plan on the map, approve and fly);
* the evaluation suite: a set of requests scored automatically, to compare models and prompts;
* packaging (bundled llama.cpp server and model).
