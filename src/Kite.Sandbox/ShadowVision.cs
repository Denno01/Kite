using System.Buffers;
using System.Diagnostics;
using System.Numerics;
using Kite.Brief.Map;
using Kite.Core.Vision;
using Kite.Core.Messages;
using Kite.Simulation;
using Kite.Vision;
using Kite.Vision.Capture;
using Kite.Vision.Detection;
using Kite.Vision.Diagnostics;
using Raylib_cs;

namespace Kite.Sandbox;

internal sealed partial class SandboxApp
{
    private sealed record Reference(int Epoch, Label[] Labels);
    private sealed record Preview(byte[] Pixels, Reference Truth, VisionResult Result, double Time);

    private GimbalReadback<Reference>? _capture;
    private VisionPipeline<Reference>? _vision;
    private readonly VisionMetrics _metrics = new();
    private double _nextFrame;
    private int _epoch, _skipped;
    private volatile bool _visionDebug = true;
    private Preview? _pendingPreview;
    private (Reference Truth, VisionResult Result, double Time)? _display;
    private Texture2D _previewTexture;
    private readonly GpuMonitor _gpu = new();
    private Dictionary<string, ObjectClass> _briefClasses = new();
    private volatile string? _latestEvent;
    private sealed record CameraSample(int Epoch, SubjectTrack Track);
    private volatile CameraSample? _sample;
    private int _cameraUpdates;
    private VisionOptions Settings => _opt.Vision;

    private void ResetVision()
    {
        if (Settings.Mode == VisionMode.Simulated) return;
        Interlocked.Increment(ref _epoch);
        _sample = null;
        if (Settings.Mode == VisionMode.Control)
            _host.Laptop.CameraMeasurement = (time, id) =>
            {
                var sample = _sample;
                if (sample == null || sample.Epoch != _epoch || sample.Track.SubjectId != id ||
                    time - sample.Track.Time is < 0 or > .1) return null;
                _cameraUpdates++;
                return sample.Track;
            };
        var config = _host.FlightControlConfig;
        _briefClasses = MapKnowledge.FromScene(_host.Scene, config.Site, config.Limits).Subjects
            .ToDictionary(s => s.Id, s => Enum.Parse<ObjectClass>(s.Kind, true));
        _latestEvent = null;
        _nextFrame = double.NaN;
        _display = null;
        if (_vision != null) return;
        _capture = new(Settings.Width, Settings.Height);
        var image = Raylib.GenImageColor(Settings.Width, Settings.Height, Color.Black);
        _previewTexture = Raylib.LoadTextureFromImage(image);
        Raylib.UnloadImage(image);
        Raylib.SetTextureFilter(_previewTexture, TextureFilter.Bilinear);
        _vision = new VisionPipeline<Reference>(() =>
        {
            var detector = new OnnxDetector(Settings.Model, Settings.Threshold, Settings.Adapter);
            using var warmup = new VideoFrame(0, 0, Settings.Width, Settings.Height, false);
            warmup.Pixels.Clear();
            try
            {
                for (int i = 0; i < 5; i++) detector.Detect(warmup, out _);
                return detector;
            }
            catch { detector.Dispose(); throw; }
        }, OnPrediction, Settings.Events);
    }

    private Reference GroundTruth(bool hidden)
    {
        var world = _host.World;
        var eis = _host.Stabilizer;
        var attitude = eis.Enabled ? eis.Output : world.CameraAttitude;
        var camera = world.Config.Camera;
        if (eis.Enabled) camera = camera with { HorizontalFovDeg = eis.OutputHorizontalFovDeg };
        camera = camera.Zoomed(world.Camera.ZoomRatio);
        List<Label> labels = new();
        if (!hidden)
        {
            foreach (var subject in world.Subjects)
            {
                if (!subject.ImageBox(world.CameraPosition, attitude, camera, out var x, out var y, out var w, out var h)) continue;
                if (Boxes.Clip(SimulatedDetector.ClassOf(subject.Kind), x, y, w, h) is not { } box) continue;
                if (SimulatedDetector.Blocked(world.CameraPosition, subject.Centre, _host.Scene.Obstacles) != SimulatedDetector.Block.None) continue;
                labels.Add(new Label(subject.Id, box, subject.Position));
            }
        }
        return new(_epoch, labels.ToArray());
    }

    private void TickVision()
    {
        if (_capture == null || _vision == null || !_vision.Ready.IsCompletedSuccessfully || _vision.Error != null) return;
        _capture.Poll(_vision.Offer);
        if (double.IsNaN(_nextFrame)) _nextFrame = _host.Time;
        if (_host.Time + 1e-8 < _nextFrame) return;
        double period = 1 / Settings.Fps;
        _nextFrame += period;
        while (_nextFrame <= _host.Time + 1e-8)
        {
            _nextFrame += period;
            _skipped++;
        }
        if (_capture.Full) { _skipped++; return; }

        var shot = _host.Laptop.Shot;
        var op = _host.Laptop.CameraOp;
        var id = shot?.ActiveSubjectId;
        ObjectClass? target = id != null && _briefClasses.TryGetValue(id, out var cls) ? cls : null;
        var frame = new VideoFrame(_host.Time, Stopwatch.GetTimestamp(), Settings.Width, Settings.Height, true)
        {
            Request = new(id, target, op?.DesiredX ?? 0, op?.DesiredY ?? 0, shot?.UntilPoint),
            Telemetry = _host.Laptop.LastTelemetry,
            Epoch = _epoch,
            Camera = _host.World.Config.Camera,
            Mount = _host.World.Config.Gimbal.MountOffsetBody,
            Crop = _host.Stabilizer.Enabled ? 1 - _host.Stabilizer.CropFraction : 1
        };
        double elapsed = _host.Time - _opt.ScreenshotAtS;
        bool hidden = Settings.Stress && elapsed is >= 2 and < 3.5;
        double ev = Settings.Stress && elapsed >= 4 ? 2 * Math.Sin(elapsed * 3) : 0;
        Raylib.BeginTextureMode(_capture.Target);
        DrawGimbalImage(frame.Width, frame.Height, ev);
        if (hidden) Raylib.ClearBackground(Color.Black);
        _capture.Submit(frame, GroundTruth(hidden));
        Raylib.EndTextureMode();
    }

    private void OnPrediction(VideoFrame frame, VisionResult result, Reference truth)
    {
        if (frame.Epoch != Volatile.Read(ref _epoch)) return;
        if (Settings.Mode == VisionMode.Control)
        {
            var subject = result.Observation.Subject;
            if (subject?.Position is { } position && subject.Velocity is { } velocity &&
                frame.Request.SubjectId is string id && frame.Request.Class != null && result.TotalMs <= 100)
            {
                var box = subject.Box;
                _sample = new CameraSample(frame.Epoch, new SubjectTrack(frame.Time, id, position, velocity,
                    box.Confidence, true, box.X, box.Y, box.HalfHeight));
            }
            else _sample = null;
        }
        _gpu.Sample();
        _metrics.Add(frame.Time, frame.Started, result.InferenceMs, result.TotalMs, result.Predictions, truth.Labels, result.Observation);
        if (result.Observation.Events.Length > 0) _latestEvent = string.Join(", ", result.Observation.Events);
        if (!_visionDebug) return;
        byte[] copy = ArrayPool<byte>.Shared.Rent(frame.Pixels.Length);
        frame.Pixels.CopyTo(copy);
        var old = Interlocked.Exchange(ref _pendingPreview, new Preview(copy, truth, result, frame.Time));
        if (old != null) ArrayPool<byte>.Shared.Return(old.Pixels);
    }

    private void SeekVisionStart()
    {
        _pip = false;
        while (_host.Time < _opt.ScreenshotAtS && _scenario?.Finished != true)
        {
            AutoArm();
            UpdateLaunch();
            Advance(Math.Clamp(_opt.ScreenshotAtS - _host.Time, _host.PhysicsDt, .05));
        }
        if (_scenario?.Finished == true) throw new ArgumentException("Start falls after scenario end.");
    }

    // Synchronous paired renders only for offline training. Neither stream feeds live inference.
    private void ExportDataset()
    {
        SeekVisionStart();
        var target = Raylib.LoadRenderTexture(Settings.Width, Settings.Height);
        string directory = Directory.CreateDirectory(Settings.Dataset!).FullName;
        string prefix = $"{_opt.ScenarioId}-{_opt.Seed}-{_opt.ScreenshotAtS}";
        using var labels = new StreamWriter(Path.Combine(directory, prefix + ".jsonl"));
        for (int i = 0; i < Settings.Duration * Settings.Fps && _scenario?.Finished != true; i++)
        {
            string name = $"{prefix}-{i:D5}";
            foreach (bool background in new[] { false, true })
            {
                Raylib.BeginTextureMode(target);
                DrawGimbalImage(Settings.Width, Settings.Height, backgroundOnly: background);
                Raylib.EndTextureMode();
                var image = Raylib.LoadImageFromTexture(target.Texture);
                Raylib.ImageFlipVertical(ref image);
                string path = Path.Combine(directory, name + (background ? "-bg.png" : ".png"));
                bool ok = Raylib.ExportImage(image, path);
                Raylib.UnloadImage(image);
                if (!ok) throw new IOException(path);
            }
            labels.WriteLine(System.Text.Json.JsonSerializer.Serialize(new { name, time = _host.Time, labels = GroundTruth(false).Labels }));
            Advance(1 / Settings.Fps);
        }
        Raylib.UnloadRenderTexture(target);
    }

    private void RunVisionBenchmark()
    {
        _vision!.Ready.GetAwaiter().GetResult();
        SeekVisionStart();
        double start = _host.Time;
        _nextFrame = start;
        // Fixed simulation samples, paced in wall time. Render the main view too so polling
        // and readback see the normal frame interval and GPU load with the PiP hidden.
        double renderRate = Math.Max(60, Settings.Fps);
        Raylib.SetTargetFPS(0);
        Raylib.BeginDrawing();
        DrawFrame();
        Raylib.EndDrawing();
        var clock = Stopwatch.StartNew();
        for (int tick = 0; tick < Settings.Duration * renderRate && _scenario?.Finished != true; tick++)
        {
            double offset = tick / renderRate;
            double delay = offset - clock.Elapsed.TotalSeconds;
            if (delay > .001) Thread.Sleep((int)(delay * 1000));
            if (tick > 0) Advance(start + offset - _host.Time);
            TickVision();
            Raylib.BeginDrawing();
            DrawFrame();
            Raylib.EndDrawing();
            if (_vision.Error is { } error) throw error;
        }
        DrainVision();
    }

    private void DrainVision()
    {
        while (_capture!.Pending > 0) _capture.Poll(_vision!.Offer);
        _vision!.Finish();
        if (_vision.Error is { } failure) throw failure;
    }

    private void CloseVision()
    {
        if (_vision == null) return;
        _vision.Dispose();
        _skipped += _capture!.Pending;
        _capture.Dispose();
        _gpu.Dispose();
        Raylib.UnloadTexture(_previewTexture);
        if (_pendingPreview is { } preview) ArrayPool<byte>.Shared.Return(preview.Pixels);
        Settings.WriteReport(_metrics, _skipped + _vision.Dropped, _gpu, _cameraUpdates);
    }

    private unsafe void DrawVision()
    {
        if (_vision == null || !_visionDebug) return;
        if (Interlocked.Exchange(ref _pendingPreview, null) is { } preview)
        {
            if (preview.Truth.Epoch == _epoch)
            {
                fixed (byte* pixels = preview.Pixels) Raylib.UpdateTexture(_previewTexture, pixels);
                _display = (preview.Truth, preview.Result, preview.Time);
            }
            ArrayPool<byte>.Shared.Return(preview.Pixels);
        }
        int width = Math.Min(720, UiW - 60), height = width * 9 / 16;
        int x = (UiW - width) / 2, y = Math.Max(38, (UiH - height - 90) / 2);
        Raylib.DrawRectangle(x - 8, y - 32, width + 16, height + 100, new Color(12, 19, 28, 245));
        Ui.Text($"{Settings.Mode.ToString().ToUpperInvariant()}    {Path.GetFileNameWithoutExtension(Settings.Model)}     F12 hide", x, y - 24, 16, Color.White);
        if (_vision.Error != null || _display == null)
        {
            Ui.Text(_vision.Error?.Message ?? "Waiting for camera and model...", x, y + 16, 15, Color.Orange);
            return;
        }
        var (truth, r, time) = _display.Value;
        Raylib.DrawTexturePro(_previewTexture, new Rectangle(0, 0, Settings.Width, -Settings.Height),
            new Rectangle(x, y, width, height), Vector2.Zero, 0, Color.White);
        void DrawBox(Detection d, string label, Color color, bool above)
        {
            float left = x + (float)(1 + d.X - d.HalfWidth) * width / 2;
            float top = y + (float)(1 + d.Y - d.HalfHeight) * height / 2;
            float h = (float)d.HalfHeight * height;
            Raylib.DrawRectangleLinesEx(new Rectangle(left, top, (float)d.HalfWidth * width, h), 2, color);
            float ty = Math.Clamp(above ? top - 18 : top + h, y, y + height - 18);
            int labelWidth = Math.Min(width, Ui.Measure(label, 14) + 8);
            // Put labels on opposite sides when nearby subjects share the frame.
            bool neighbourRight = r.Predictions.Any(p => p.Box.X > d.X + d.HalfWidth &&
                (p.Box.X - d.X) * width / 2 < labelWidth && Math.Abs(p.Box.Y - d.Y) < .3);
            float tx = neighbourRight ? left + (float)d.HalfWidth * width - labelWidth : left;
            tx = Math.Clamp(tx, x, x + width - labelWidth);
            Raylib.DrawRectangle((int)tx, (int)ty, labelWidth, 18, new Color(8, 12, 18, 210));
            Ui.Text(label, tx + 2, ty + 1, 14, color);
        }
        foreach (var label in truth.Labels) DrawBox(label.Box, "GT  " + label.Id, Color.Gold, false);
        foreach (var p in r.Predictions)
        {
            string id = p.TrackId.HasValue ? $"#{p.TrackId}" : "unplaced";
            DrawBox(p.Box, $"{id} {p.Box.Class} {p.Box.Confidence:P0}", Color.SkyBlue, true);
        }
        Ui.Text($"t {time:F2}s    {r.Fps:F1} fps    ORT {r.InferenceMs:F1} ms    total {r.TotalMs:F1} ms    dropped {_skipped + _vision.Dropped}", x, y + height + 5, 15, Color.White);
        string framing = r.Observation.Error is double error ? $"framing {error:P1}" : "";
        Ui.Text($"{r.Observation.Status}    {_latestEvent}    {framing}", x, y + height + 25, 15, Color.SkyBlue);
        Ui.Text(_gpu.Text, x, y + height + 45, 15, Color.LightGray);
    }
}
