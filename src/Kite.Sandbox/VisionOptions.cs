using System.Diagnostics;
using System.Text.Json;
using System.Security.Cryptography;
using Kite.Core.Vision;
using Kite.Vision;
using Kite.Vision.Capture;
using Kite.Vision.Detection;
using Kite.Vision.Diagnostics;
using Kite.Vision.Tracking;
using Kite.Vision.Events;

namespace Kite.Sandbox;

public enum VisionMode { Simulated, Shadow, Control }

public sealed class VisionOptions
{
    public VisionMode Mode { get; set; }
    public string Model { get; set; } = "";
    /// <summary>DirectML adapter, -1 for the CPU, null to select automatically. Holds the device in use once the model is open.</summary>
    public int? Adapter { get; set; }
    /// <summary>Why the automatic selection did not use the GPU.</summary>
    public string? AdapterFallback { get; private set; }
    internal volatile string Provider = "";
    public double Threshold { get; set; } = 0.3;
    public int Width { get; set; } = 1280;
    public int Height { get; set; } = 720;
    public double Fps { get; set; } = 40;
    public double Duration { get; set; }
    public bool Stress { get; set; }
    public bool Oracle { get; set; }
    public EventThresholds Events { get; set; } = new();
    public string? Video { get; set; }
    public string? Mot { get; set; }
    public string? Report { get; set; }
    public string? Dataset { get; set; }
    /// <summary>Export views from random camera positions instead of the flown ones (training only).</summary>
    public bool RandomViews { get; set; }

    public string? ValidatedShadow { get; set; }
    public string? ModelHash { get; private set; }
    public string? Scenario { get; private set; }
    public int Seed { get; private set; }
    public double Start { get; private set; }
    public string? RunProfile { get; private set; }
    private readonly HashSet<string> _qualifiedSubjects = new();
    private double _qualifiedUntil;
    public bool QualifiedAt(string id, double time) =>
        Mode == VisionMode.Control && time >= Start && time < _qualifiedUntil && _qualifiedSubjects.Contains(id);

    public void Validate(SandboxOptions sandbox)
    {
        _qualifiedSubjects.Clear();
        _qualifiedUntil = 0;
        Scenario = sandbox.ScenarioId;
        Seed = sandbox.Seed;
        Start = sandbox.ScreenshotAtS;
        if (Model.Length == 0)
            Model = Video == null ? Path.Combine(AppContext.BaseDirectory, "assets", "vision", "sandbox.onnx")
                : Path.Combine(SandboxApp.RepoRoot, "models", "rfdetr_nano.onnx");
        if (Video != null && !File.Exists(Video)) throw new FileNotFoundException($"Missing recording: {Video}");
        if (Scenario != null && (Mode != VisionMode.Simulated || Dataset != null) &&
            Kite.Testbed.Scenarios.ScenarioLibrary.Find(Scenario) == null)
            throw new ArgumentException($"Unknown scenario: {Scenario}");
        double[] thresholds = [Events.PersistS, Events.LostS, Events.MinConfidence, Events.MaxSigmaM,
            Events.StopMps, Events.TurnDegrees, Events.FramingTolerance];
        if (!thresholds.All(double.IsFinite) || Events.PersistS < 0 || Events.LostS <= 0 || Events.MinConfidence is < 0 or > 1 || Events.MaxSigmaM <= 0 ||
            Events.StopMps < 0 || Events.TurnDegrees is <= 0 or > 180 || Events.FramingTolerance <= 0)
            throw new ArgumentException("Invalid event thresholds.");
        if (!Enum.IsDefined(Mode)) throw new ArgumentException("Unknown vision mode.");
        if (Width is < 16 or > 4096 || Height is < 16 or > 4096 || Fps is not (> 0 and <= 240)
            || Threshold is not (> 0 and <= 1) || Duration is not (>= 0 and <= 86400) || !double.IsFinite(Start) || Start < 0)
            throw new ArgumentException("Invalid vision dimensions, rate, confidence or duration.");
        if ((Mode != VisionMode.Simulated || Dataset != null) && Video == null && Width * 9 != Height * 16)
            throw new ArgumentException("The gimbal uses a 16:9 sensor.");
        if (Mode != VisionMode.Simulated || Video != null)
        {
            using var stream = File.OpenRead(Model);
            ModelHash = Convert.ToHexString(SHA256.HashData(stream));
        }
        if (Dataset != null && (Duration <= 0 || Mode != VisionMode.Simulated || Video != null))
            throw new ArgumentException("Offline export requires simulated mode and --vision-seconds.");
        if (RandomViews && Dataset == null) throw new ArgumentException("--vision-random-views needs --vision-dataset.");
        if (Duration > 0 && Mode == VisionMode.Simulated && Dataset == null) throw new ArgumentException("Use --vision shadow with --vision-seconds.");
        if (Mode != VisionMode.Simulated && Video == null)
        {
            // Include custom mission contents, not just a filename that can be reused.
            string? mission = sandbox.Mission;
            if (mission != null && mission != "example" && File.Exists(mission))
            {
                using var file = File.OpenRead(mission);
                mission = Convert.ToHexString(SHA256.HashData(file));
            }
            RunProfile = Convert.ToHexString(SHA256.HashData(JsonSerializer.SerializeToUtf8Bytes(new
            {
                sandbox.Env, sandbox.WindMps, sandbox.AutoArmMode, sandbox.ExternalAi, mission,
                sandbox.Brief, sandbox.Open
            })));
        }
        if (Mode == VisionMode.Control)
        {
            if (sandbox.ExternalAi || Video != null || Oracle || ValidatedShadow == null)
                throw new ArgumentException("Local camera control requires --validated-shadow REPORT and the standard simulator.");
            CheckShadow();
        }
    }

    internal OnnxDetector OpenDetector()
    {
        var detector = OnnxDetector.Open(Model, Threshold, Adapter);
        Adapter = detector.Adapter;
        AdapterFallback = detector.FallbackReason;
        Provider = detector.FallbackReason == null ? detector.Provider : "CPU (GPU not usable)";
        Console.Error.WriteLine($"Vision model on {Provider}. {detector.FallbackReason}");
        return detector;
    }

    private void CheckShadow()
    {
        using var report = JsonDocument.Parse(File.ReadAllText(ValidatedShadow!));
        var options = report.RootElement.GetProperty("options");
        var metrics = report.RootElement.GetProperty("metrics");
        if (!metrics.TryGetProperty("targets", out var targets))
            throw new ArgumentException("Repeat Shadow with target scoring before using camera control.");
        double window = options.GetProperty("Duration").GetDouble();
        int frames = metrics.GetProperty("frames").GetInt32();
        int dropped = metrics.GetProperty("dropped").GetInt32();
        // Pin control to the measured device. Interactive use stays inside the measured window.
        Adapter ??= options.GetProperty("Adapter").GetInt32();
        if (options.GetProperty("Mode").GetInt32() != (int)VisionMode.Shadow ||
            options.GetProperty("ModelHash").GetString() != ModelHash ||
            options.GetProperty("Scenario").GetString() != Scenario ||
            options.GetProperty("Seed").GetInt32() != Seed || options.GetProperty("Start").GetDouble() != Start ||
            options.GetProperty("Stress").GetBoolean() != Stress || options.GetProperty("RunProfile").GetString() != RunProfile ||
            window is not (> 0 and <= 86400) || (Duration > 0 && window != Duration) ||
            frames < .9 * Fps * window || dropped < 0 || frames < .9 * (frames + (double)dropped) ||
            metrics.GetProperty("fps").GetDouble() < .9 * Fps ||
            options.GetProperty("Adapter").GetInt32() != Adapter ||
            options.GetProperty("Width").GetInt32() != Width || options.GetProperty("Height").GetInt32() != Height ||
            options.GetProperty("Threshold").GetDouble() != Threshold || options.GetProperty("Fps").GetDouble() != Fps ||
            options.GetProperty("Video").ValueKind != JsonValueKind.Null || options.GetProperty("Oracle").GetBoolean() ||
            options.GetProperty("Events").Deserialize<EventThresholds>() != Events ||
            metrics.GetProperty("tp").GetInt32() < 60 || metrics.GetProperty("idSwitches").GetInt32() != 0 ||
            metrics.GetProperty("precision").GetDouble() < .9 || metrics.GetProperty("recall").GetDouble() < .9 ||
            metrics.GetProperty("endToEndMs").GetProperty("P95").GetDouble() > 100 ||
            !metrics.GetProperty("events").EnumerateArray().Any(e => e.GetProperty("Name").GetString() == "SubjectAcquired"))
            throw new ArgumentException("Shadow report does not qualify for this scenario and configuration.");

        foreach (var target in targets.EnumerateArray())
        {
            var id = target.GetProperty("id").GetString();
            int correct = target.GetProperty("Correct").GetInt32();
            int visible = target.GetProperty("Visible").GetInt32();
            if (string.IsNullOrWhiteSpace(id) || !target.GetProperty("Acquired").GetBoolean() ||
                target.GetProperty("Wrong").GetInt32() != 0 || correct < 60 || correct < .9 * visible ||
                correct > visible || visible > frames)
                throw new ArgumentException($"Shadow did not reliably identify the requested subject '{id}'.");
            _qualifiedSubjects.Add(id);
        }
        if (_qualifiedSubjects.Count == 0) throw new ArgumentException("Shadow did not measure a designated subject.");
        _qualifiedUntil = Start + window;
    }

    internal void WriteReport(VisionMetrics metrics, int dropped, GpuMonitor gpu, int cameraUpdates = 0)
    {
        var json = JsonSerializer.Serialize(new { options = this, metrics = metrics.Report(dropped), gpu.PeakMiB, gpu.PeakUtilization, cameraUpdates },
            new JsonSerializerOptions { WriteIndented = true });
        Console.WriteLine(json);
        if (Report != null)
        {
            Directory.CreateDirectory(Path.GetDirectoryName(Path.GetFullPath(Report))!);
            File.WriteAllText(Report, json);
        }
    }

    // MOTChallenge rows have one-based frame numbers and top-left coordinates in native pixels.
    private ILookup<int, Label>? Labels()
    {
        if (Mot == null) return null;
        return File.ReadLines(Mot).Where(s => !string.IsNullOrWhiteSpace(s)).Select(s => s.Split(','))
            .Where(a => double.Parse(a[6]) > 0)
            .Select(a =>
            {
                double w = double.Parse(a[4]) / Width, h = double.Parse(a[5]) / Height;
                var box = Boxes.Clip(ObjectClass.Person, 2 * (double.Parse(a[2]) - 1) / Width + w - 1,
                    2 * (double.Parse(a[3]) - 1) / Height + h - 1, w, h);
                return (Number: int.Parse(a[0]), Id: a[1], Box: box);
            })
            .Where(x => x.Box.HasValue).ToLookup(x => x.Number, x => new Label(x.Id, x.Box!.Value));
    }

    public int Replay()
    {
        var labels = Labels();
        using var detector = OpenDetector();
        var metrics = new VisionMetrics();
        var tracker = new ReplayTracker();
        using var gpu = new GpuMonitor();
        var info = new ProcessStartInfo(Environment.GetEnvironmentVariable("KITE_FFMPEG") ?? "ffmpeg")
        {
            RedirectStandardOutput = true, UseShellExecute = false, CreateNoWindow = true,
            ArgumentList = { "-v", "error", "-i", Video!, "-an", "-vf", $"scale={Width}:{Height}", "-fps_mode", "passthrough",
                "-pix_fmt", "rgba", "-f", "rawvideo", "pipe:1" }
        };
        using var decoder = Process.Start(info)!;
        try
        {
            var stream = decoder.StandardOutput.BaseStream;
            int number = 0;
            while (true)
            {
                using var frame = new VideoFrame(number / Fps, Stopwatch.GetTimestamp(), Width, Height, false);
                int count = stream.Read(frame.Pixels);
                if (count == 0) break;
                stream.ReadExactly(frame.Pixels[count..]);
                if (++number == 1) for (int i = 0; i < 5; i++) detector.Detect(frame, out _);
                long start = Stopwatch.GetTimestamp();
                var result = detector.Detect(frame, out double ms);
                var predictions = tracker.Update(result).Where(d => labels == null || d.Box.Class == ObjectClass.Person).ToArray();
                metrics.Add(frame.Time, start, ms, Stopwatch.GetElapsedTime(start).TotalMilliseconds, predictions, labels?[number].ToArray());
                gpu.Sample();
            }
            decoder.WaitForExit();
            if (decoder.ExitCode != 0 || number == 0) throw new InvalidDataException("Video decoding failed.");
            WriteReport(metrics, 0, gpu);
            return 0;
        }
        finally
        {
            if (!decoder.HasExited) decoder.Kill();
        }
    }
}
