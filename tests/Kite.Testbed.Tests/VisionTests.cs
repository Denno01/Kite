using System.Diagnostics;
using System.Text.Json;
using Kite.Core.Math;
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
    private static readonly FramingRequest Plan = new("car", ObjectClass.Car, 0, 0, null);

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
        Assert.Contains("SubjectAcquired", engine.Update(0, Plan, [car]).Events);
        Assert.Contains("FramingAchieved", engine.Update(.3, Plan, [car]).Events);
        Assert.Null(engine.Update(.4, Plan, [car with { SigmaM = 5 }]).Subject);
        Assert.Contains("SubjectLost", engine.Update(.9, Plan, []).Events);
        Assert.Null(engine.Update(1, Plan, [car with { TrackId = 2 }, car with { TrackId = 3 }]).Subject);
        Assert.Contains("SubjectReacquired", engine.Update(1.2, Plan, [car]).Events);
    }
}
