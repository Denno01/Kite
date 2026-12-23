using System.Diagnostics;
using System.Text.Json;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Sandbox;
using Kite.Core.Vision;
using Kite.Vision;
using Kite.Vision.Capture;
using Kite.Vision.Detection;
using Kite.Vision.Diagnostics;
using Kite.Vision.Events;

namespace Kite.Testbed.Tests;

public sealed class VisionTests
{
    private static readonly Detection Box = new(ObjectClass.Car, 0, 0, .1, .2, .95);
    private static FramingRequest PlanAt(double time) => new("car", ObjectClass.Car, 0, 0, null,
        new SubjectTrack(time, "car", Vec3.Zero, Vec3.Zero, .95, true, .6, 0, .2));

    [Fact]
    public void ReadbackRowsStartAtTheBottom()
    {
        using var frame = new VideoFrame(0, 0, 2, 2, true);
        frame.Pixels[0] = 9;
        frame.Pixels[8] = 4;
        Assert.Equal(4, frame.Row(0)[0]);
        Assert.Equal(9, frame.Row(1)[0]);
    }

    private sealed class SlowDetector(ManualResetEventSlim entered, ManualResetEventSlim resume) : IObjectDetector
    {
        public DetectionFrame Detect(VideoFrame frame, out double inferenceMs)
        {
            entered.Set();
            if (!resume.Wait(TimeSpan.FromSeconds(5))) throw new TimeoutException();
            inferenceMs = 0;
            return new(frame.Time, []);
        }
        public void Dispose() { }
    }

    [Fact]
    public void BusyDetectorKeepsOnlyTheNewestPendingFrameAndMatchingTag()
    {
        using var entered = new ManualResetEventSlim();
        using var resume = new ManualResetEventSlim();
        List<(double, int)> delivered = new();
        var pipeline = new VisionPipeline<int>(() => new SlowDetector(entered, resume),
            (f, _, tag) => delivered.Add((f.Time, tag)), new());
        using (pipeline)
        {
            pipeline.Offer(new(1, Stopwatch.GetTimestamp(), 2, 2, false), 10);
            Assert.True(entered.Wait(TimeSpan.FromSeconds(3)));
            pipeline.Offer(new(2, Stopwatch.GetTimestamp(), 2, 2, false), 20);
            pipeline.Offer(new(3, Stopwatch.GetTimestamp(), 2, 2, false), 30);
            resume.Set();
        }
        Assert.Null(pipeline.Error);
        Assert.Equal(1, pipeline.Dropped);
        Assert.Equal([(1d, 10), (3d, 30)], delivered);
    }

    [Fact]
    public void UnusableGpuFallsBackToCpuOnlyWhenSelectionIsAutomatic()
    {
        string root = AppContext.BaseDirectory;
        while (!File.Exists(Path.Combine(root, "Kite.sln"))) root = Path.GetDirectoryName(root.TrimEnd(Path.DirectorySeparatorChar))!;
        string model = Path.Combine(root, "assets", "vision", "sandbox.onnx");
        using var detector = OnnxDetector.Open(model, .3, [99, OnnxDetector.Cpu]);
        Assert.Equal(OnnxDetector.Cpu, detector.Adapter);
        Assert.NotNull(detector.FallbackReason);
        Assert.ThrowsAny<Exception>(() => OnnxDetector.Open(model, .3, 99));
    }

    [Fact]
    public void MatchOncePerLabelAndMeasureResidualJitterAndIdentityChanges()
    {
        var metrics = new VisionMetrics();
        Label[] truth = [new("car", Box)];
        metrics.Add(0, Stopwatch.GetTimestamp(), 1, 5, [new(Box, 3), new(Box, 4)], truth);
        metrics.Add(.1, Stopwatch.GetTimestamp(), 3, 10, [new(Box, 4)], truth);
        var report = JsonSerializer.SerializeToElement(metrics.Report(0));
        Assert.Equal(1, report.GetProperty("fp").GetInt32());
        Assert.Equal(1, report.GetProperty("idSwitches").GetInt32());
        Assert.Equal(0, report.GetProperty("jitter").GetDouble());
        Assert.Equal(2, report.GetProperty("inferenceMs").GetProperty("Median").GetDouble());
    }

    [Fact]
    public void UncertaintySuppressesSelectionAndEventsUseCaptureTime()
    {
        var engine = new VisionEventEngine(new());
        var car = new Prediction(Box, 1, .5, Vec3.Zero, Vec3.UnitX, true);
        Assert.Contains("SubjectAcquired", engine.Update(0, PlanAt(0), [car]).Events);
        Assert.Contains("FramingAchieved", engine.Update(.3, PlanAt(.3), [car]).Events);
        Assert.Null(engine.Update(.4, PlanAt(.4), [car with { SigmaM = 5 }]).Subject);
        Assert.Contains("SubjectLost", engine.Update(.9, PlanAt(.9), []).Events);
        Assert.Null(engine.Update(1, PlanAt(1), [car with { TrackId = 2 }, car with { TrackId = 3 }]).Subject);
        Assert.Contains("SubjectReacquired", engine.Update(1.2, PlanAt(1.2), [car]).Events);
    }

    [Fact]
    public void DesignationOutweighsCompositionAndMissingEvidenceWithholdsFeedback()
    {
        var requested = new Prediction(Box with { X = .6 }, 2, .5, Vec3.Zero, Vec3.Zero, true);
        var other = new Prediction(Box, 1, .5, new Vec3(20, 0, 0), Vec3.Zero, true);
        var engine = new VisionEventEngine(new());
        var none = engine.Update(0, new(null, null, 0, 0, null), [other]);
        Assert.Null(none.Subject);
        Assert.Empty(none.Events);
        Assert.Null(engine.Update(0, PlanAt(0), [other]).Subject);
        Assert.Same(requested, engine.Update(.1, PlanAt(.1), [other, requested]).Subject);
        Assert.Null(engine.Update(.2, PlanAt(.2), [other with { Position = Vec3.UnitX }, requested]).Subject);
        Assert.Null(engine.Update(.6, PlanAt(0), [requested]).Subject);
        Assert.Null(engine.Update(.7, PlanAt(.7) with { SubjectId = "other" }, [requested]).Subject);
    }

    [Fact]
    public void ControlRequiresCorrectTargetAndMatchingMeasuredWindow()
    {
        var sandbox = new SandboxOptions { ScenarioId = "S58", ScreenshotAtS = 45 };
        var shadow = new VisionOptions { Mode = VisionMode.Shadow, Duration = 2, Adapter = -1 };
        shadow.Validate(sandbox);
        string file = Path.GetTempFileName();
        var control = new VisionOptions { Mode = VisionMode.Control, Duration = 2, ValidatedShadow = file };
        void Report(bool wrong = false, int dropped = 0, int elapsedSeconds = 1)
        {
            var metrics = new VisionMetrics();
            var a = new Prediction(Box with { X = .6 }, 2, .5, Vec3.Zero, Vec3.Zero, true);
            var b = new Prediction(Box, 1, .5, new Vec3(20, 0, 0), Vec3.Zero, true);
            long start = Stopwatch.GetTimestamp() - elapsedSeconds * Stopwatch.Frequency;
            for (int i = 0; i < 80; i++)
            {
                var observation = new Observation("track", wrong ? b : a, 0, i == 0 ? ["SubjectAcquired"] : []);
                metrics.Add(45 + i / 40d, start, 2, 20, [a, b], [new("car", a.Box), new("other", b.Box)], observation, "car");
            }
            File.WriteAllText(file, JsonSerializer.Serialize(new { options = shadow, metrics = metrics.Report(dropped) }));
        }
        try
        {
            Report(wrong: true); // Both boxes match perfectly but every selection is wrong.
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox));
            Report(dropped: 20);
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox));
            Report(elapsedSeconds: 4);
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox));
            Report();
            control.Validate(sandbox);
            Assert.True(control.QualifiedAt("car", 45));
            Assert.False(control.QualifiedAt("other", 45));
            Assert.False(control.QualifiedAt("car", 47));
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox with { Seed = 2 }));
            Assert.False(control.QualifiedAt("car", 45));
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox with { ScreenshotAtS = 46 }));
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox with { Env = "citylife" }));
            control.Duration = 3;
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox));
            control.Duration = 2;
            control.Stress = true;
            Assert.Throws<ArgumentException>(() => control.Validate(sandbox));
        }
        finally { File.Delete(file); }
    }
}
