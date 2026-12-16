using System.Globalization;
using System.Numerics;
using System.Text;
using Kite.Brief;
using Kite.Brief.Intent;
using Kite.Brief.Llm;
using Kite.Brief.Map;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed;
using Raylib_cs;

namespace Kite.Sandbox;

/// <summary>
/// The local model, shared by every environment: the settings (kite-llm.json in the repository or next to the program;
/// without one, the built-in model once downloaded, else LM Studio's default port), the models the server offers, and a
/// bundled llama.cpp server when the settings ask for one (started on the first check, stopped when the sandbox closes).
/// The built-in model can be downloaded from here (<see cref="Download"/>): a fresh clone needs nothing else.
/// </summary>
internal sealed class BriefModel : IDisposable
{
    public LlmConfig Config { get; private set; }
    public string ConfigSource { get; private set; }
    public string[] Models { get; private set; } = [];
    public int Selected { get; set; }
    public volatile bool Checking;
    public bool Ready { get; private set; }
    public bool Checked { get; private set; }
    public string Status { get; private set; } = "not checked yet";
    private LlamaServerHost? _server;
    private readonly bool _hasFile;

    public BriefModel()
    {
        string? path = new[] { Path.Combine(SandboxApp.RepoRoot, "kite-llm.json"), Path.Combine(AppContext.BaseDirectory, "kite-llm.json") }.FirstOrDefault(File.Exists);
        _hasFile = path is not null;
        Config = LlmConfig.Load(path);
        ConfigSource = path is null ? "default settings (LM Studio on port 1234)" : Path.GetFileName(path);
        if (path is null && BuiltInModel.Installed(BuiltInModel.Config(SandboxApp.RepoRoot))) UseBuiltIn();
    }

    private void UseBuiltIn()
    {
        Config = BuiltInModel.Config(SandboxApp.RepoRoot);
        ConfigSource = "built-in model";
    }

    /// <summary>What a download would fetch for these settings (null or empty: nothing to offer).</summary>
    public ModelDownloadPlan? DownloadPlan => Downloading ? null
        : Config.Server is not null ? BuiltInModel.Missing(Config)
        : !_hasFile ? BuiltInModel.Missing(BuiltInModel.Config(SandboxApp.RepoRoot))
        : null;
    public bool CanDownload => DownloadPlan is { Nothing: false };

    public volatile bool Downloading;
    public DownloadProgress DownloadState { get; private set; }
    public string? DownloadError { get; private set; }
    private CancellationTokenSource? _downloadCts;

    /// <summary>Fetches the built-in server and model in the background, then starts them.</summary>
    public void Download()
    {
        if (Downloading || DownloadPlan is not { Nothing: false } plan) return;
        DownloadState = new DownloadProgress("starting the download...", 0, plan.Bytes, 0);
        Downloading = true;
        DownloadError = null;
        _downloadCts = new CancellationTokenSource();
        var cancel = _downloadCts.Token;
        _ = Task.Run(async () =>
        {
            try
            {
                await BuiltInModel.InstallAsync(plan, p => DownloadState = p, cancel);
                if (Config.Server is null) UseBuiltIn();
                Downloading = false;
                Check();
            }
            catch (OperationCanceledException) when (cancel.IsCancellationRequested) { DownloadError = "download paused: press it again to resume"; }
            catch (Exception e) { DownloadError = "download failed: " + e.Message; }
            finally { Downloading = false; }
        });
    }

    public void CancelDownload() => _downloadCts?.Cancel();

    public string? Model => Models.Length > 0 ? Models[System.Math.Clamp(Selected, 0, Models.Length - 1)] : string.IsNullOrEmpty(Config.Model) ? null : Config.Model;

    /// <summary>Asks the server for its models in the background (and starts the bundled server first, if configured).</summary>
    public void Check()
    {
        if (Checking) return;
        Checking = true;
        Status = Config.Server is not null && _server is null ? "starting the bundled model server..." : $"connecting to {Config.Endpoint}...";
        _ = Task.Run(async () =>
        {
            try
            {
                if (Config.Server is { } sc && _server is null)
                {
                    if (CanDownload) { Ready = false; Status = "the built-in model is not downloaded yet"; return; }
                    _server = await LlamaServerHost.StartAsync(Config);
                    Config = Config with { Endpoint = _server.Endpoint };
                }
                using var client = new OpenAiCompatibleClient(Config with { TimeoutS = 5 });
                var models = await client.ListModelsAsync();
                if (models is null)
                {
                    Ready = false;
                    Status = $"no model server at {Config.Endpoint}";
                }
                else
                {
                    string? keep = Model;
                    Models = models;
                    int pick = Array.FindIndex(models, m => m == keep);
                    if (pick < 0 && !string.IsNullOrEmpty(Config.Model)) pick = Array.FindIndex(models, m => m == Config.Model);
                    if (pick < 0) pick = Array.FindIndex(models, m => m.Contains("gemma", StringComparison.OrdinalIgnoreCase));
                    Selected = System.Math.Max(0, pick);
                    Ready = models.Length > 0 || _server is not null;
                    Status = models.Length == 0 && _server is null ? "the server has no model: load one" : "ready";
                }
            }
            catch (Exception e)
            {
                Ready = false;
                Status = "model server error: " + e.Message;
            }
            finally
            {
                Checked = true;
                Checking = false;
            }
        });
    }

    public OpenAiCompatibleClient NewClient() => new(Config with { Model = Model ?? "" });

    public void Dispose()
    {
        _downloadCts?.Cancel();
        _server?.Dispose();
    }
}

/// <summary>One request to the model: its live preview while the answer streams in, then the checked result.</summary>
internal sealed class BriefRun
{
    public required string Request { get; init; }
    public required DateTime At { get; init; }
    public required BriefPipeline Pipeline { get; init; }
    public required OperatingCategory Category { get; init; }
    public string? Model { get; init; }
    public double StartedAt { get; init; }
    public Task<BriefResult>? Task { get; set; }
    public CancellationTokenSource Cts { get; } = new();
    public volatile string Progress = "asking the model...";
    /// <summary>The route as far as the model has written it (compiled from the closed steps), for drawing only.</summary>
    public volatile ShotPlan? Preview;
    public volatile int PreviewSteps;
    public volatile string? PreviewSummary;
    public volatile string? WritingStep;
    public BriefResult? Result { get; set; }
    public string? Error { get; set; }
    public string? LogDir { get; set; }
    /// <summary>Operator checks ticked (by index in <see cref="BriefResult.OperatorChecks"/>).</summary>
    public HashSet<int> Confirmed { get; } = new();
    public bool Busy => Result is null && Error is null;
    public bool AllConfirmed => Result is null || Confirmed.Count >= Result.OperatorChecks.Count;
}

/// <summary>
/// The written brief of one environment: sends a request to the local model with this map, keeps the live preview
/// while the answer streams in, collects the checked result, and logs every run to logs/brief/ (request, model
/// transcript, intent, plan) so a tester can send it back.
/// </summary>
internal sealed class BriefSession
{
    private readonly SandboxApp _app;
    private readonly List<BriefRun> _history = new();

    public BriefModel Model { get; }
    public string EnvironmentId { get; }
    public BriefRun? Current { get; private set; }
    public IReadOnlyList<BriefRun> History => _history;
    /// <summary>Subjects the operator has confirmed as briefed in this session.</summary>
    public HashSet<string> Briefed { get; } = new(StringComparer.OrdinalIgnoreCase);
    public bool Busy => Current?.Busy == true;

    public BriefSession(SandboxApp app, BriefModel model, string environmentId)
    {
        _app = app;
        Model = model;
        EnvironmentId = environmentId;
        if (!model.Checked && !model.Checking) model.Check();
    }

    public static string[] Examples(string env) => env switch
    {
        "citylife" =>
        [
            "Fai un giro panoramico intorno alle tre torri a 80 metri e poi torna alla base.",
            "Orbit Torre Generali, then follow the jogger for 30 seconds, then a slow pan of the skyline.",
        ],
        _ =>
        [
            "Gira attorno al boschetto a 40 metri, poi segui la macchina rossa da destra e torna a casa.",
            "A slow cinematic reveal of the farmhouse, then follow the red car around the road loop for 30 seconds. 4K 24 fps.",
        ],
    };

    /// <summary>
    /// Requests for the empty planner's "try one" list, one per kind of shot. Each passes the brief eval with the
    /// built-in model (samples/eval/brief-suite.json), so a first try plans right.
    /// </summary>
    public static (string Title, string Request)[] Guided(string env) => env switch
    {
        "citylife" =>
        [
            ("Tour", "Fai un giro panoramico intorno alle tre torri a 80 metri e poi torna alla base."),
            ("Follow, then orbit", "Segui il jogger da destra per 30 secondi a 25 metri, poi fai un'orbita attorno alla Torre Generali e torna alla base."),
            ("Heights along a lap", "Fai un singolo giro attorno alla torre generali, velocità ed altezza diverse per ogni waypoint."),
            ("Panorama", "Vola sopra il prato ovest a 30 metri e fai una panoramica completa."),
        ],
        _ =>
        [
            ("Orbit, then follow", "Fai un giro attorno al boschetto a 40 metri, poi segui l'auto rossa da dietro per 30 secondi e torna a casa."),
            ("Until something happens", "Segui la macchina fino alla prima curva e poi inquadra il centro del boschetto dall'alto."),
            ("Wait, then laps", "Aspetta sopra il boschetto che l'auto rossa arrivi all'angolo nord-ovest del circuito, poi seguila da dietro per due giri."),
            ("Camera settings", "Do a slow reveal of the farmhouse, then hold on it for 10 seconds. Shoot 4K at 24 fps, log profile, 180 degree shutter. Land at the end."),
        ],
    };

    /// <summary>Sends a request to the model; returns why it could not, or null when it is on its way.</summary>
    public string? Start(string request, OperatingCategory category, IEnumerable<string> briefedNow)
    {
        string text = request.Trim();
        if (text.Length == 0) return "Write a request first";
        if (Busy) return "The model is still working on the last request";
        if (!Model.Ready)
        {
            if (Model.CanDownload || Model.Downloading) return "No model yet: download the built-in one (button above the request box)";
            Model.Check();
            return "The model server is not ready: start LM Studio's server, then Retry";
        }
        var host = _app.Host;
        var briefed = new HashSet<string>(Briefed, StringComparer.OrdinalIgnoreCase);
        briefed.UnionWith(briefedNow);
        var ctx = new PlanningContext
        {
            Scene = host.Scene,
            Site = host.FlightControlConfig.Site,
            Limits = host.FlightControlConfig.Limits,
            Camera = host.FlightControlConfig.Camera,
            LightEv100 = host.World.Config.LightEv100,
            Start = StartPosition(host),
            Category = category,
            BriefedSubjects = briefed,
        };
        // the map brief is built here, on the main thread, while the simulation is not stepping
        var client = Model.NewClient();
        var pipeline = new BriefPipeline(client, ctx);
        var run = new BriefRun { Request = text, At = DateTime.Now, Pipeline = pipeline, Category = category, Model = Model.Model, StartedAt = Raylib.GetTime() };

        // live preview: each time the model closes a step, compile what it has written so far and draw it
        int lastLen = 0, lastSteps = 0;
        client.OnContent = t =>
        {
            if (t.Length < lastLen) lastSteps = 0;                  // a repair round starts a new answer
            lastLen = t.Length;
            if (IntentJson.PartialSummary(t) is string sum && sum.Length > 0) run.PreviewSummary = sum;
            run.WritingStep = WritingStep(t);
            var partial = IntentJson.ParsePartial(t, out int n);
            if (partial is null || n == lastSteps) return;
            lastSteps = n;
            run.PreviewSteps = n;
            if (pipeline.Preview(partial) is { } plan) run.Preview = plan;
        };

        string logDir = Path.Combine(SandboxApp.RepoRoot, "logs", "brief", $"{run.At:yyyyMMdd-HHmmss}-{EnvironmentId}");
        string scene = host.Scene.Title;
        run.Task = Task.Run(async () =>
        {
            try
            {
                var r = await pipeline.RunAsync(text, p => run.Progress = p, run.Cts.Token);
                WriteLog(logDir, scene, run, r, null);
                run.LogDir = logDir;
                return r;
            }
            catch (Exception e)
            {
                WriteLog(logDir, scene, run, null, e.Message);
                run.LogDir = logDir;
                throw;
            }
            finally { client.Dispose(); }
        });
        Current = run;
        _history.Insert(0, run);
        if (_history.Count > 20) _history.RemoveAt(_history.Count - 1);
        return null;
    }

    public static Vec3 StartPosition(SimulationHost host) => host.Airborne ? host.World.Truth.Position : new Vec3(0, 0, -IntentCompiler.DefaultHeightM);

    /// <summary>"orbit copse" for the step the model is writing now (the last "action" in the text), or null.</summary>
    private static string? WritingStep(string t)
    {
        int s = t.IndexOf("\"steps\"", StringComparison.Ordinal);
        if (s < 0) return null;
        var m = System.Text.RegularExpressions.Regex.Matches(t[s..], "\"action\"\\s*:\\s*\"([a-zA-Z]+)\"(?:[^{}]*?\"(?:place|subject|road)\"\\s*:\\s*\"([^\"]+)\")?");
        if (m.Count == 0) return null;
        var last = m[^1];
        return last.Groups[2].Success ? $"{last.Groups[1].Value} {last.Groups[2].Value}" : last.Groups[1].Value;
    }

    /// <summary>Collects finished requests; returns the current one once, when it has just finished.</summary>
    public BriefRun? Update()
    {
        BriefRun? finished = null;
        foreach (var r in _history)
        {
            if (!r.Busy || r.Task is not { IsCompleted: true } t) continue;
            if (t.IsCompletedSuccessfully) r.Result = t.Result;
            else if (r.Cts.IsCancellationRequested) r.Error = "cancelled";
            else
            {
                var e = t.Exception?.GetBaseException();
                r.Error = e switch
                {
                    TaskCanceledException => $"the model took longer than {Model.Config.TimeoutS:F0} s (timeout)",
                    HttpRequestException h => $"cannot reach the model server: {h.Message}",
                    LlmException l => l.Message,
                    _ => e?.Message ?? "unknown error",
                };
                Model.Check();
            }
            if (r == Current) finished = r;
        }
        return finished;
    }

    public void Cancel() => Current?.Cts.Cancel();

    /// <summary>The subject an operator check is about (consent checks), or null.</summary>
    public static string? SubjectOf(BriefRun run, int check)
    {
        if (run.Result is not { Plan: { } plan } r || check < 0 || check >= r.OperatorChecks.Count) return null;
        var ids = (plan.Targets ?? []).Where(t => t.SubjectId is not null).Select(t => t.SubjectId!).Append(plan.SubjectId).OfType<string>().Distinct();
        return ids.FirstOrDefault(id => r.OperatorChecks[check].Contains($"'{run.Pipeline.Map.FindSubject(id)?.Name ?? id}'", StringComparison.OrdinalIgnoreCase));
    }

    /// <summary>The plan with the operator's confirmations applied (subjects confirmed as briefed).</summary>
    public static ShotPlan Confirmed(BriefRun run) => Confirmed(run, run.Result!.Plan!);

    /// <summary><paramref name="plan"/> (the run's plan, possibly edited by hand) with the run's confirmations applied.</summary>
    public static ShotPlan Confirmed(BriefRun run, ShotPlan plan)
    {
        var ids = run.Confirmed.Select(i => SubjectOf(run, i)).OfType<string>().ToHashSet(StringComparer.OrdinalIgnoreCase);
        if (ids.Count == 0 || plan.Targets is null) return plan;
        return plan with { Targets = plan.Targets.Select(t => t.SubjectId is string id && ids.Contains(id) ? t with { Briefed = true } : t).ToArray() };
    }

    // ---- words -------------------------------------------------------------------------------------------------------

    public static string StepText(ShotPlan p, ShotSegment s, MapKnowledge map)
    {
        var inv = CultureInfo.InvariantCulture;
        string what = s.Preset switch
        {
            ShotPreset.Route => $"{s.Waypoints?.Length ?? 0} waypoints" + Spread(s.Waypoints ?? [], inv),
            ShotPreset.Hold => $"hold {s.DurationS.ToString("0", inv)} s",
            _ => $"{s.Preset.ToString().ToLowerInvariant()} {map.FindSubject(p.SubjectId)?.Name ?? p.SubjectId}" + (s.DurationS > 0 ? $", {s.DurationS.ToString("0", inv)} s" : ""),
        };
        if (s.Until is { } u) what += ", " + u.Describe(map.FindSubject(u.SubjectId ?? p.SubjectId)?.Name);
        var zooms = new[] { s.CameraSetup?.Zoom }.Concat((s.Waypoints ?? []).Select(w => w.CameraSetup?.Zoom)).OfType<ZoomMove>().Distinct().ToList();
        if (zooms.Count > 0) what += ", " + string.Join(", ", zooms);
        return string.IsNullOrWhiteSpace(s.Description) ? what : $"{s.Description} · {what}";
    }

    /// <summary>The heights and speeds of a route when they change (", 28-52 m, 3-7 m/s"), empty when they do not.</summary>
    private static string Spread(Waypoint[] wps, IFormatProvider inv)
    {
        if (wps.Length < 2) return "";
        double h0 = wps.Min(w => w.HeightM), h1 = wps.Max(w => w.HeightM), v0 = wps.Min(w => w.SpeedMps), v1 = wps.Max(w => w.SpeedMps);
        return (h1 - h0 >= 1 ? $", {h0.ToString("0", inv)}-{h1.ToString("0", inv)} m" : "") + (v1 - v0 >= 0.5 ? $", {v0.ToString("0.#", inv)}-{v1.ToString("0.#", inv)} m/s" : "");
    }

    /// <summary>The plan's camera settings in a line ("3840x2160 24 fps, 1/48 s, ND8, log"), or null without any.</summary>
    public static string? CameraText(ShotPlan plan)
    {
        if (plan.CameraSetup?.Settings is not { } c) return null;
        var inv = CultureInfo.InvariantCulture;
        var parts = new List<string>();
        if (c.Resolution is string res) parts.Add(res + (c.FrameRate is double f0 ? $" {f0.ToString("0.##", inv)} fps" : ""));
        else if (c.FrameRate is double f) parts.Add($"{f.ToString("0.##", inv)} fps");
        if (c.ShutterS is double sh && sh > 0) parts.Add($"1/{(1 / sh).ToString("0", inv)} s");
        else if (c.ShutterAngleDeg is double ang) parts.Add($"{ang.ToString("0", inv)}° shutter");
        if (c.Aperture is double ap) parts.Add($"f/{ap.ToString("0.#", inv)}");
        if (c.Nd is double nd && nd > 1) parts.Add($"ND{nd.ToString("0", inv)}");
        if (c.WhiteBalanceK is double wb) parts.Add($"{wb.ToString("0", inv)} K");
        if (c.FocalLengthMm is double fl) parts.Add($"{fl.ToString("0", inv)} mm");
        if (c.Profile is { } pr) parts.Add(pr.ToString().ToLowerInvariant());
        if (c.Focus is { } fm) parts.Add($"focus {fm.ToString().ToLowerInvariant()}");
        if (plan.CameraSetup.Framing is { } fr && fr.SubjectHeight is double sz) parts.Add($"subject {sz * 100:0} % of the frame");
        return parts.Count == 0 ? null : string.Join(", ", parts);
    }

    private static void WriteLog(string dir, string scene, BriefRun run, BriefResult? r, string? error)
    {
        try
        {
            Directory.CreateDirectory(dir);
            File.WriteAllText(Path.Combine(dir, "request.txt"), run.Request);
            File.WriteAllText(Path.Combine(dir, "system-prompt.txt"), run.Pipeline.SystemPrompt);
            var sb = new StringBuilder();
            sb.AppendLine($"environment: {scene}").AppendLine($"model: {run.Model ?? "(server default)"}").AppendLine($"category: {run.Category}")
              .AppendLine($"time: {run.At:yyyy-MM-dd HH:mm:ss}");
            if (error is not null) sb.AppendLine($"ERROR: {error}");
            if (r is not null) sb.Append(Describe(r, run.Pipeline.Map));
            File.WriteAllText(Path.Combine(dir, "result.txt"), sb.ToString());
            if (r is null) return;
            var tr = new StringBuilder();
            foreach (var x in r.Exchanges)
                tr.AppendLine($"===== round {x.Round} ({x.Elapsed.TotalSeconds.ToString("0.0", CultureInfo.InvariantCulture)} s, {x.PromptTokens} prompt / {x.CompletionTokens} completion tokens)")
                  .AppendLine("--- asked:").AppendLine(x.Asked).AppendLine("--- reply:").AppendLine(x.Reply);
            File.WriteAllText(Path.Combine(dir, "transcript.txt"), tr.ToString());
            if (r.Intent is not null) File.WriteAllText(Path.Combine(dir, "intent.json"), IntentJson.Serialize(r.Intent));
            if (r.Plan is not null) File.WriteAllText(Path.Combine(dir, "plan.json"), ShotPlanJson.Serialize(r.Plan));
        }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
    }

    private static string Describe(BriefResult r, MapKnowledge map)
    {
        var inv = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.AppendLine($"model: {r.Rounds} round(s), {r.Elapsed.TotalSeconds.ToString("0.0", inv)} s");
        if (r.Summary is not null) sb.AppendLine($"summary: {r.Summary}");
        foreach (var q in r.Questions) sb.AppendLine($"QUESTION: {q}");
        if (r.Plan is { } p)
        {
            sb.AppendLine($"plan: {p.Segments.Length} segment(s), end {p.EndAction}, ~{(r.EstimatedDurationS / 60).ToString("0.0", inv)} min");
            for (int i = 0; i < p.Segments.Length; i++) sb.AppendLine($"  {i + 1}. {StepText(p, p.Segments[i], map)}");
            if (CameraText(p) is string cam) sb.AppendLine($"  camera: {cam}");
        }
        foreach (var n in r.Notes) sb.AppendLine($"  note: {n}");
        foreach (var c in r.OperatorChecks) sb.AppendLine($"  OPERATOR: {c}");
        foreach (var e in r.Problems) sb.AppendLine($"  PROBLEM: {e}");
        sb.AppendLine(r.Ok ? (r.OperatorChecks.Count == 0 ? "RESULT: plan ready" : "RESULT: plan ready once the operator confirms") : "RESULT: the plan still has problems");
        return sb.ToString();
    }
}

/// <summary>Draws a plan on the map: each segment in its own colour, routes as the curves that are flown, numbered waypoints.</summary>
internal static class PlanOverlay
{
    private static readonly Color[] Palette =
    [
        new(92, 172, 255, 255), new(80, 220, 200, 255), new(255, 190, 80, 255), new(190, 140, 255, 255), new(130, 225, 120, 255), new(255, 130, 150, 255),
    ];

    public static Color SegmentColor(int i) => Palette[i % Palette.Length];

    /// <param name="pen">While the model is writing: a pulsing ring on the last waypoint drawn so far.</param>
    /// <param name="skip">A route step not to draw (the planner draws it as the route being edited).</param>
    /// <param name="focus">The step selected in the sidebar: the others are drawn fainter.</param>
    public static void Draw(MapView view, ShotPlan plan, SimulationHost host, bool labels, bool pen = false, int skip = -1, int focus = -1)
    {
        var limits = host.FlightControlConfig.Limits;
        Vec3? end = BriefSession.StartPosition(host);
        Vector2? last = null;
        int n = 0;
        var tags = new List<(Vector2 At, string Text, Color C)>();
        for (int i = 0; i < plan.Segments.Length; i++)
        {
            var seg = plan.Segments[i];
            var c = focus >= 0 && focus != i ? Ui.A(SegmentColor(i), 0.45f) : SegmentColor(i);
            if (i == skip && seg.Waypoints is { Length: > 0 } skipped)
            {
                n += skipped.Length;
                tags.Add((view.S(RoutePlanning.Pos(skipped[0]).Horizontal) + new Vector2(12, -24), $"{i + 1} editing", c));
                end = RoutePlanning.Pos(skipped[^1]);
                continue;
            }
            if (seg.Preset == ShotPreset.Route && seg.Waypoints is { Length: > 0 } wps)
            {
                var first = RoutePlanning.Pos(wps[0]);
                var path = RoutePath.Build(end ?? first, wps, limits);
                var pts = path.Samples(1.5).Select(q => view.S(q.Point.Horizontal)).ToList();
                for (int k = 1; k < pts.Count; k++) Raylib.DrawLineEx(pts[k - 1], pts[k], 6, new Color(0, 0, 0, 90));
                for (int k = 1; k < pts.Count; k++) Raylib.DrawLineEx(pts[k - 1], pts[k], 3.5f, c);
                double? lastH = null;
                foreach (var wp in wps)
                {
                    var p = view.S(new Vec2(wp.North, wp.East));
                    n++;
                    Raylib.DrawCircleV(p, 9, new Color(0, 0, 0, 110));
                    Raylib.DrawCircleV(p, 8, c);
                    Ui.TextCentered(n.ToString(CultureInfo.InvariantCulture), new Rectangle(p.X - 8, p.Y - 8, 16, 16), 10, new Color(12, 16, 24, 255));
                    if (labels && (lastH is null || System.Math.Abs(wp.HeightM - lastH.Value) > 0.5))
                    {
                        Ui.Text($"{wp.HeightM:F0} m", p.X + 12, p.Y + 2, 11, new Color(0, 0, 0, 200));
                        Ui.Text($"{wp.HeightM:F0} m", p.X + 11, p.Y + 1, 11, new Color(210, 226, 255, 240));
                    }
                    lastH = wp.HeightM;
                    last = p;
                }
                tags.Add((view.S(first.Horizontal) + new Vector2(12, -24), $"{i + 1}", c));
                end = RoutePlanning.Pos(wps[^1]);
            }
            else if (seg.Preset != ShotPreset.Hold && plan.SubjectId is string sid && OperatorView.Where(host, sid) is Vec2 subjAt)
            {
                // a shot of a moving subject: somewhere on its route, or where the tracker sees it (the drone finds it in flight)
                var p = view.S(subjAt);
                Raylib.DrawRing(p, 16, 19, 0, 360, 36, c);
                tags.Add((p + new Vector2(18, -26), $"{i + 1} {seg.Preset.ToString().ToLowerInvariant()}", c));
                end = null;
                last = p;
            }
            else if (seg.Preset == ShotPreset.Hold && end is Vec3 e)
                tags.Add((view.S(e.Horizontal) + new Vector2(12, 8), $"{i + 1} hold {seg.DurationS:F0} s", c));

            // where the step's end event happens: a ring per point (the one chosen in flight drawn bold)
            if (seg.Until is { Points: { Length: > 0 } ends } u)
            {
                var shot = host.Laptop.Shot;
                var chosen = shot is not null && shot.SegmentIndex == i ? shot.UntilPoint : null;
                foreach (var tp in ends)
                {
                    var q = view.S(new Vec2(tp.North, tp.East));
                    float rr = System.Math.Max(8, view.L(tp.RadiusM));
                    bool on = chosen == tp;
                    if (chosen is not null && !on) continue;
                    for (int k = 0; k < 24; k += 2)
                        Raylib.DrawRingLines(q, rr, rr, k * 15, k * 15 + 15, 4, on ? Ui.Warn : c);
                    if (on || !u.Next) Raylib.DrawCircleLines((int)q.X, (int)q.Y, rr + 2, on ? Ui.Warn : c);
                }
                var first = view.S(new Vec2(ends[0].North, ends[0].East));
                if (chosen is not null) first = view.S(new Vec2(chosen.North, chosen.East));
                tags.Add((first + new Vector2(14, 10), $"{i + 1} ends here{(u.Next && chosen is null ? " (next corner)" : "")}", chosen is not null ? Ui.Warn : c));
            }
        }
        foreach (var t in plan.Targets ?? [])
        {
            if (t.SubjectId is not null) continue;
            var p = view.S(new Vec2(t.North, t.East));
            Raylib.DrawTriangle(p + new Vector2(0, -9), p + new Vector2(-9, 0), p + new Vector2(0, 9), Ui.Magenta);
            Raylib.DrawTriangle(p + new Vector2(0, -9), p + new Vector2(0, 9), p + new Vector2(9, 0), Ui.Magenta);
            Ui.Text(t.Name ?? t.Id, p.X + 12, p.Y - 20, 12, new Color(250, 190, 245, 255));
        }
        foreach (var (at, text, c) in tags)
        {
            int tw = Ui.Measure(text, 12) + 12;
            var r = new Rectangle(at.X, at.Y, tw, 18);
            Ui.Box(r, new Color(12, 14, 19, 230), 0.4f);
            Ui.Outline(r, c, 1.2f, 0.4f);
            Ui.Text(text, r.X + 6, r.Y + 2, 12, c);
        }
        if (pen && last is Vector2 lp)
        {
            float k = 0.5f + 0.5f * MathF.Sin((float)Raylib.GetTime() * 7);
            Raylib.DrawRing(lp, 13 + 4 * k, 15 + 4 * k, 0, 360, 36, Ui.A(Color.White, 0.5f + 0.4f * k));
        }
    }
}
