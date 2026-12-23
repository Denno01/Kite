# Pixel vision in the Windows sandbox

Run from the repository root with .NET 9 on 64-bit Windows 10 or 11. The model runs on the first DirectX 12 adapter and falls back to the CPU when that fails (see `--adapter`). The small synthetic model ships with the sandbox. N hides or restores diagnostics in flight. C toggles the ordinary camera panel independently. The blue boxes, gold simulator labels and image in the diagnostic panel share one capture timestamp.

```powershell
dotnet run -c Release --project src/Kite.Sandbox -- --scenario S03 --vision shadow
dotnet run -c Release --project src/Kite.Sandbox -- --scenario S04 --vision shadow --at 40 --vision-seconds 7 --vision-fps 40 --vision-size 1280x720 --vision-report artifacts/hiker.json
```

## Modes and data flow

* `--vision simulated` is the default. The branch includes the boxes-only simulated detector, laptop tracker and operator designation from `fcc69ae`. Add `--oracle` for the older `SimulatedTracker` baseline. Both can run under Shadow.
* `--vision shadow` analyzes pixels while the existing simulation drives the shot. The Windows OpenGL 3.3 capture draws the gimbal into a separate 16:9 target at 1280×720 and 40 samples per simulation second by default. It shares gimbal orientation, EIS crop, zoom, sky, exposure and scenery with the preview. Grid, markers, UI, aircraft and guides stay outside the capture. A three-buffer ring polls GPU fences with zero timeout. The render thread submits and copies completed buffers. It still pays rendering and transfer costs. Inference runs on one worker with one replaceable pending frame. Its tracker runs once per processed frame.
* `--vision control --validated-shadow PATH` opts into camera feedback in the sandbox. Run a timed Shadow benchmark first. Reports from older builds lack target scores and must be regenerated. Match the model hash, adapter, detector and event settings, capture rate, dimensions, scenario, seed, start time, stress setting and launch configuration. Use the same duration for timed control. Interactive control uses feedback only for the measured subjects and time window. The camera operator can use a confirmed subject's image coordinates, size and estimated range for framing, zoom and focus. A missing, ambiguous or stale sample falls back to the scenario tracker after at most 100 ms of simulation time. The plan determines recording and transitions. Guidance, bystander reporting and the flight computer continue through the existing testbed.

The Shadow report must meet all of these experimental checks.

* Overall precision and recall at least 90%, zero ID switches and P95 end-to-end latency at most 100 ms.
* At least 90% of the requested frame count and rate, with at most 10% of samples dropped.
* Each requested subject acquired correctly, at least 60 correct selections and coverage of at least 90% of its visible frames. A single wrong or unmatched selection disqualifies the run. The scorer uses the same one-to-one IoU matches as the detection report.

For example, the following commands first measure S58 and then request feedback during the same window.

```powershell
dotnet run -c Release --project src/Kite.Sandbox -- --scenario S58 --seed 1 --at 45 --vision-seconds 7 --vision shadow --vision-report artifacts/s58.json
dotnet run -c Release --project src/Kite.Sandbox -- --scenario S58 --seed 1 --at 45 --vision-seconds 7 --vision control --validated-shadow artifacts/s58.json
```

The detector consumes just the RGBA image. The visual tracker reuses `CameraPoseHistory`, `Geolocator` and `MultiObjectTracker` with received telemetry, known calibration, stabilization crop and a hue histogram. It estimates ground position on a flat plane. Attitude lag, a shallow view, height assumptions and EIS residuals can bias range. Sigma is a heuristic estimate. The evaluation callback receives separately projected, clipped 3D boxes with IDs and positions. The reference rejects obstacles blocking a centre ray and approximates partial occlusion. It can include subpixel subjects. The model never receives these labels.

The current plan provides the requested subject through the public brief catalogue, framing via the camera operator and a zone via the active trigger. The laptop supplies its latest visible detection for the designated subject, with a maximum age of 300 ms. The event engine predicts its ground position at capture time and requires one confirmed same-class candidate within twice the configured sigma limit. A missing designation, stale measurement or ambiguous crossing withholds feedback. Framing coordinates measure composition only. An ID recovered across a long gap is tentative evidence of identity. Identical cars and visual attributes specified only in free text remain challenging. Events are logged and displayed as observations of the plan. They do not rewrite it or issue flight commands. Pass `--vision-events file.json` to override defaults.

```json
{"PersistS":0.2,"LostS":0.5,"MinConfidence":0.55,"MaxSigmaM":3,"FramingTolerance":0.05,"StopMps":0.35,"TurnDegrees":18}
```

Acquisition requires three tracker hits. Loss, reacquisition, uncertainty, framing, stopping, entering a zone and turning are evaluated on capture time. The turn detector uses a 0.6 s heading history above 1 m/s. Framing error is Euclidean distance from the desired centre, with each axis normalized by its own frame dimension.

## Reproduce the experiments

```powershell
./tools/vision-bench.ps1
./tools/vision-bench.ps1 -CameraControl
./tools/vision-bench.ps1 -Compare
./tools/vision-bench.ps1 -Replay
```

The first command runs seven Shadow windows and saves JSON, screenshots and logs in `artifacts/vision`. The second explicitly adds S58 camera feedback after checking the matching Shadow run. Use `-Seed N` to vary scenario noise. The last two commands fetch checksum-pinned ONNX Community exports into `models/`. Replay also fetches the [TUD-Campus video](https://motchallenge.net/sequenceVideos/TUD-Campus-raw.webm) and [MOT annotations](https://github.com/cheind/py-motmetrics/blob/develop/motmetrics/data/TUD-Campus/gt.txt). Keep third-party weights and recordings local. For Replay install FFmpeg on PATH or set `KITE_FFMPEG` to its executable, e.g. with Python's imageio-ffmpeg.

```powershell
$env:KITE_FFMPEG = python -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())"
dotnet run -c Release --project src/Kite.Sandbox -- --video artifacts/TUD-Campus.webm --vision-size 640x480 --vision-fps 25 --mot artifacts/TUD-Campus.txt --model models/rfdetr_nano.onnx --confidence 0.6
```

Replay is offline. Linux x64 builds use ONNX Runtime on the CPU for replay and headless tests. The live GPU capture path requires Windows. Supply the recording's resolution and constant frame rate, and optionally a MOT15 person-only CSV with one-based frame, ID, x, y, width, height and valid flag. The image-plane tracker uses IoU with a 0.5 s memory. The timing starts when a decoded frame is available. The file throughput includes reading subsequent frames. Video without labels can be profiled for speed. For custom exports keep the profile basename and tensor contract. The COCO profiles expect float RGB NCHW, `pixel_values`, `pred_boxes` (normalized centre and size) and `logits`. RF-DETR uses ImageNet normalization and one-based COCO IDs. The other exports use [0,1] and contiguous IDs. A native Ultralytics export with a single six-column output requires a different decoder.

In sandbox benchmark mode `--at` sets the simulation start (default 40 s) and `--vision-seconds` sets the measured window. The hidden Raylib window renders the main view and diagnostics at a paced 60 Hz with ordinary PiP hidden. Five warm-up inferences precede measurement. `--vision-stress` blacks out the sensor during seconds 2–3.5 and varies exposure from second 4. The clean ground-truth stream excludes subjects during the blackout. Dropped samples include missed capture periods, full GPU rings and replaced worker inputs. A capture clock faster than rendering or an accelerated simulation increases drops.

Reports give mean, median, P95 and P99 in milliseconds. Inference times measure synchronous ORT Run including transfers and any CPU partitions. End-to-end spans gimbal draw submission through tracking and event generation. Presentation and metric computation follow it. `--adapter auto` (default) runs a blank inference on DirectML adapter 0 and uses the CPU if it fails. The panel title shows the device and the report stores it with the reason for a fallback. `--adapter N` forces a DirectML adapter and `--adapter cpu` (or `-1`) the CPU, without fallback. Control mode uses the device of its Shadow report. DirectML ships next to the program, so the copy in Windows is not used. Optional NVML peaks are device-wide on NVIDIA device 0 at 250 ms intervals. Compare scores using one-to-one same-class greedy matches by descending confidence at IoU ≥0.5. IoU and centre residual use matched boxes. Jitter is the consecutive change in centre residual. ID switches compare successive matched IDs for each reference. Reacquisition measures the interval from first missing match through recovery, including hidden time. Null means no applicable samples.

## Measurements on the RTX 5070

Release, seed 1, DirectML adapter 0, 1280×720, 40 Hz requested, 16 December 2026. Each latency cell gives mean / median / P95 / P99 in milliseconds. One processed frame corresponds to one tracking update. The short windows below were used in development. They are regression checks, with no claim of generalization to new scenery.

| Window (s) | Frames / dropped | Hz | Precision / recall | IoU | ORT | End-to-end | Position P95 (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| S03 car, blackout and exposure 40–47 | 279 / 1 | 39.84 | 1.000 / 1.000 | .867 | 1.39 / 1.26 / 2.00 / 2.98 | 22.20 / 21.92 / 23.87 / 25.84 | 1.26 |
| S04 orbit, blackout and exposure 40–47 | 279 / 1 | 39.91 | .991 / .991 | .693 | 1.74 / 1.59 / 2.74 / 3.89 | 22.78 / 22.36 / 23.63 / 39.06 | 1.42 |
| S64 two people 47–53 | 239 / 1 | 39.90 | 1.000 / 1.000 | .852 | 1.22 / 1.16 / 1.56 / 2.01 | 22.18 / 21.96 / 23.32 / 24.93 | 2.11 |
| S58 right third 45–52 | 279 / 1 | 39.91 | 1.000 / 1.000 | .839 | 1.31 / 1.27 / 1.65 / 2.08 | 22.21 / 22.09 / 23.68 / 25.19 | 1.40 |
| S58 camera feedback 45–52 | 279 / 1 | 39.91 | 1.000 / 1.000 | .837 | 1.28 / 1.19 / 1.71 / 2.43 | 21.98 / 21.77 / 23.34 / 24.35 | 1.40 |
| S59 zoom 42–49 | 279 / 1 | 39.91 | 1.000 / 1.000 | .756 | 1.29 / 1.17 / 1.68 / 2.18 | 22.28 / 21.68 / 23.26 / 43.59 | 4.89 |
| S51 distant subjects during pan 74–80 | 240 / 0 | 40.06 | .945 / .361 | .711 | 1.29 / 1.17 / 2.01 / 2.24 | 21.91 / 21.77 / 23.47 / 24.66 | 5.17 |

Zero ID changes were counted on matched objects. S03 recovered on the first frame after the 1.50 s blackout. In S58 the selected centre's mean error went from 1.87% to 0.79% over 137 camera updates. The S51 window missed 92 of 144 reference boxes and raised IdentityUncertain. At long range the nominal sigma understates observed error. The S51 result fails the control gate. Device-wide peak memory ranged from 3354 to 3367 MiB. At 30 Hz requested, a few startup drops had reduced the observed rate below 30 Hz, motivating the 40 Hz default.

The four pretrained graphs returned zero true positives in 3 s S03 and S04 windows at confidence .30. The sandbox profile uses a local network trained on 132 pairs and fine-tuned with 48 additional background-rich pairs. It is intentionally specific to this renderer.

On the 71-frame 640×480 TUD-Campus replay at confidence .60, the evaluation included 359 pedestrian boxes. These are plain box metrics without MOTChallenge's ignore handling. Throughput is unpaced. The fixed camera and short sequence leave aerial motion, long occlusions and real car tracking unvalidated.

| Model | Precision / recall | IoU | ID changes | ORT | Decoded frame to tracks | Device peak MiB |
| --- | --- | --- | --- | --- | --- | --- |
| RF-DETR Nano | .804 / .855 | .764 | 8 | 6.10 / 5.85 / 8.10 / 8.48 | 9.66 / 9.45 / 11.68 / 12.66 | 3620 |
| RF-DETR Small | .800 / .858 | .764 | 7 | 9.92 / 9.96 / 11.45 / 11.73 | 14.63 / 14.68 / 16.60 / 19.22 | 3569 |
| YOLO26n | .945 / .674 | .749 | 6 | 2.63 / 2.39 / 3.99 / 4.31 | 8.99 / 8.78 / 10.59 / 12.42 | 3410 |
| D-FINE-S | — / 0 | — | — | 6.60 / 6.35 / 8.83 / 8.94 | 12.78 / 12.53 / 15.03 / 16.36 | 3509 |

## Synthetic training

The included 1280×720 segmentation network learns background, person and car from paired renders. Subtraction identifies silhouettes within projected labels. The C# decoder groups adjacent foreground pixels and joins separated head and body components. Its score is mean pixel probability. Retrain on a separate seed and reserve distinct validation windows. The following recipe uses PyTorch 2.10, NumPy, OpenCV and ONNX in Python 3.12. Training uses CUDA when available.

```powershell
$kite = 'src/Kite.Sandbox/bin/Release/net9.0/Kite.Sandbox.exe'
$views = @('S50',90), @('S03',60), @('S53',30)   # CityLife, test field, field with a mast
foreach ($v in $views) {
    & $kite --scenario $v[0] --seed 7 --at 10 --vision-dataset artifacts/train --vision-random-views --vision-fps 10 --vision-seconds $v[1]
}
python tools/python/train_sandbox.py artifacts/train --output artifacts/trained
& $kite --scenario S50 --at 60 --vision shadow --model artifacts/trained/sandbox.onnx
```

`--vision-random-views` replaces the flown camera with random positions, zooms and directions around the subjects, and often moves the subjects off their paths. Apparent heights are drawn evenly on a log scale from 6 to 260 pixels, so distant people are as frequent as close ones. Training then repeats on the false alarms that the model raises on the empty renders (`--mining`). The detector reads the input size from the model file. The exporter never draws the local aerial photo: those images are licensed per user and must not be used for training.

Results on 400 random views kept out of training (seed 11, S50 and S03), by apparent height of the subject at 1280×720, recall at IoU ≥0.5:

| Model | <6 px | 6–8 | 8–10 | 10–14 | 14–20 | ≥20 | False alarms |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Previous, 640×360 input | 0/37 | 1/14 | 6/26 | 23/30 | 35/39 | 339/342 | 100 |
| Current, 1280×720 input | 10/37 | 6/14 | 26/26 | 30/30 | 39/39 | 338/342 | 4 |

A person is 10 pixels tall at about 120 m without zoom. Below 8 pixels the subject is about 2 pixels wide: the model usually sees it, but the box is too coarse for IoU 0.5 and counts as both a miss and a false alarm in the reports (S50 from 40 to 55 s, S60). The network takes about 60 ms on a Ryzen 7 5800X CPU against 17 ms before, so the CPU fallback runs below 40 Hz. The RTX 5070 measurements above were taken with the previous model.

Current model on a Radeon RX 9070 XT (Windows 10, DirectML adapter 0, seed 1, same windows, 16 December 2026):

| Window | Frames / dropped | Precision / recall | ORT median ms | End-to-end median / P95 ms | Position P95 m |
| --- | --- | --- | --- | --- | --- |
| S03 | 279 / 1 | 1.000 / 1.000 | 4.4 | 26.2 / 29.1 | 1.2 |
| S04 | 280 / 0 | 1.000 / 1.000 | 4.2 | 25.6 / 28.6 | 1.4 |
| S64 | 240 / 0 | 1.000 / 1.000 | 4.3 | 25.8 / 27.8 | 2.1 |
| S58 | 280 / 0 | 1.000 / 1.000 | 4.2 | 26.1 / 28.1 | 1.4 |
| S58 camera feedback | 280 / 0 | 1.000 / 1.000 | 4.1 | 25.7 / 27.3 | 1.4 |
| S59 | 280 / 0 | 1.000 / 1.000 | 4.0 | 25.8 / 27.1 | 4.9 |
| S51 distant subjects | 240 / 0 | .644 / .528 | 4.2 | 25.7 / 27.0 | 18.3 |
| S50 CityLife 60-66 s | 240 / 0 | .992 / .992 | 4.5 | 25.7 / 27.4 | 4.1 |
| S58 on the CPU | 131 / 149 | 1.000 / 1.000 | 48.2 | 83.3 / 101.4 | 1.4 |

Camera feedback reduced the mean framing error in S58 from 1.9 % to 0.8 % over 138 updates. The CPU run narrowly misses the 100 ms limit, so it does not qualify for control mode. In S50 the subject stays `IdentityUncertain`: it is detected, but its estimated position is above the 3 m sigma limit. Shadow reports made with it no longer qualify for control mode: run Shadow again.

Export is an offline operation. Use fresh output directories for different runs. The small model is specific to the renderer palette and shapes. Similar backgrounds, touching objects and people less than about 8 pixels tall are failure cases.

## Stack selection

[ONNX Runtime DirectML](https://onnxruntime.ai/docs/execution-providers/DirectML-ExecutionProvider.html) supports a single sequential C# session without a separate CUDA toolkit. It is in sustained engineering. The tested host had Windows x64, Ryzen 5 7600X, .NET SDK 9.0.321, RTX 5070 with 12227 MiB, driver 610.88 and PyTorch CUDA 12.8. The local Ollama endpoint was offline. The sandbox already supports an embedded brief model. Vision consumes the resulting plan independently of the LLM server.

| Candidate | Engineering decision |
| --- | --- |
| [RF-DETR Nano and Small](https://github.com/roboflow/rf-detr) | Apache-2.0 for these sizes. Python fine-tuning and 384/512 exports. Nano is the initial replay profile. Small's extra pixels cost more inference time and did not give a clear gain on this clip. |
| [YOLO26n](https://github.com/ultralytics/ultralytics/blob/main/docs/en/models/yolo26.md) | Fast 640 inference and convenient training. AGPL-3.0 or enterprise terms. Compared as a separately downloaded model. |
| [D-FINE-S](https://github.com/Peterande/D-FINE) | COCO training configs and 640 export. Check checkpoint provenance separately, especially Objects365 terms. The tested graph produced no usable detections on DirectML despite positive CPU results. Excluded pending provider parity. |
| [DEIMv2](https://github.com/Intellindust-AI-Lab/DEIMv2) | Compact HGNetv2 variants and COCO training, separate commercial terms. No local benchmark. |
| [ByteTrack](https://github.com/FoundationVision/ByteTrack) and [BoT-SORT](https://github.com/NirAharon/BoT-SORT) | MIT reference implementations. Low-score association helps partial occlusion. Camera motion compensation and optional learned ReID add processing, dependencies and potentially another set of weights. The sandbox already supplies motion estimates through telemetry. Compare these on longer moving-camera footage before replacing the C# tracker. |
| [Depth Anything V2](https://github.com/DepthAnything/Depth-Anything-V2) | Small is Apache-2.0. Larger checkpoints have separate restrictions. Relative depth needs scale calibration. A hybrid could compare depth with reliable ground intersections at reduced rate. No local latency or memory measurement. |
| [SmolVLM2 500M](https://huggingface.co/HuggingFaceTB/SmolVLM2-500M-Video-Instruct) | Apache-2.0 video candidate for later semantic event review. Its memory and latency alongside the director remain unmeasured. |
