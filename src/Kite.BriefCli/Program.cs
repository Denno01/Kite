using System.Globalization;
using System.Text;
using Kite.Brief;
using Kite.Brief.Intent;
using Kite.Brief.Llm;
using Kite.Core.Vehicle;
using Kite.Shots;
using Kite.Simulation;
using Kite.Testbed;

// kite-brief: from a written request to a flight plan with a local model, and optionally a simulated flight.
//
//   kite-brief map    --env citylife                       the map as the model reads it
//   kite-brief prompt --env default                        the full system prompt
//   kite-brief plan   --env default --text "..." [--fly]   ask the model, check the plan, optionally fly it
//   kite-brief fly    --env default --plan plan.json       fly a saved plan in the simulator
//
// Options: --config kite-llm.json (endpoint, model, temperature, seed, or a bundled llama.cpp server), --endpoint URL,
// --model NAME, --category openA3|specific, --briefed red-car,hiker | --assume-briefed, --out plan.json,
// --log DIR (intent, transcript), --rounds N (repair rounds), --seed N (simulation seed).

Console.OutputEncoding = Encoding.UTF8;
var opts = Options.Parse(args);
if (opts.Command is null || opts.Command is "help" or "--help" or "-h") { Console.WriteLine(Options.Usage); return 0; }

var env = Environments.Find(opts.Get("env") ?? "default");
if (env is null) { Console.Error.WriteLine($"unknown environment (use {string.Join(", ", Environments.All.Select(e => e.Id))})"); return 2; }
var scene = env.Create();
var fcc = SimulationHost.DefaultFlightControl(scene);

PlanningContext Context()
{
    var briefed = new HashSet<string>(StringComparer.OrdinalIgnoreCase);
    if (opts.Has("assume-briefed")) foreach (var s in scene.Subjects.Where(s => s.Involved)) briefed.Add(s.Id);
    foreach (var s in (opts.Get("briefed") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries)) briefed.Add(s);
    return new PlanningContext
    {
        Scene = scene,
        Site = fcc.Site,
        Limits = fcc.Limits,
        Camera = fcc.Camera,
        Category = (opts.Get("category") ?? "openA3").StartsWith("spec", StringComparison.OrdinalIgnoreCase) ? OperatingCategory.Specific : OperatingCategory.OpenA3,
        BriefedSubjects = briefed,
    };
}

switch (opts.Command)
{
    case "map":
        Console.WriteLine(new BriefPipeline(new ScriptedLlmClient(), Context()).Map.Describe());
        return 0;
    case "prompt":
        Console.WriteLine(new BriefPipeline(new ScriptedLlmClient(), Context()).SystemPrompt);
        return 0;
    case "check":
    {
        // the map planner's pre-flight check of every route in a saved plan (what the sandbox shows as errors)
        string? file = opts.Get("plan");
        if (file is null || !File.Exists(file)) { Console.Error.WriteLine("--plan FILE (a ShotPlan JSON) is required"); return 2; }
        var plan = ShotPlanJson.Deserialize(File.ReadAllText(file));
        var ctx = Context();
        string? ObstacleAt(Kite.Core.Math.Vec3 p) => scene.ObstacleNear(p);
        int errors = 0;
        foreach (var (seg, k) in plan.Segments.Select((sg, k) => (sg, k)).Where(x => x.sg.Waypoints is { Length: > 0 }))
        {
            var start = new Kite.Core.Math.Vec3(0, 0, -System.Math.Min(seg.Waypoints![0].HeightM, 30));
            foreach (var i in RoutePlanning.Check(seg.Waypoints, plan.Targets, ctx.Site, ctx.Limits, start, ObstacleAt, scene.LandUse, ctx.Category))
            {
                if (i.Level == RouteIssueLevel.Error) errors++;
                Console.WriteLine($"  segment {k + 1} {i.Level.ToString().ToUpperInvariant()} {(i.IsLeg ? "leg to " : "")}WP{i.Waypoint + 1}: {i.Message}");
            }
        }
        Console.WriteLine(errors == 0 ? "no errors" : $"{errors} error(s)");
        return errors == 0 ? 0 : 1;
    }
    case "fly":
    {
        string? file = opts.Get("plan");
        if (file is null || !File.Exists(file)) { Console.Error.WriteLine("--plan FILE (a ShotPlan JSON) is required"); return 2; }
        var plan = ShotPlanJson.Deserialize(File.ReadAllText(file));
        PrintFlight(MissionFlight.Fly(scene, plan, opts.Int("seed", 1), progress: s => Console.WriteLine($"  .. {s}")));
        return 0;
    }
    case "plan":
    {
        string? text = opts.Get("text") ?? (opts.Get("text-file") is string tf ? File.ReadAllText(tf) : null);
        if (string.IsNullOrWhiteSpace(text)) { Console.Error.WriteLine("--text \"...\" (or --text-file) is required"); return 2; }
        var cfg = LlmConfig.Load(opts.Get("config") ?? (File.Exists("kite-llm.json") ? "kite-llm.json" : null));
        if (opts.Get("endpoint") is string ep) cfg = cfg with { Endpoint = ep };
        if (opts.Get("model") is string m) cfg = cfg with { Model = m };

        LlamaServerHost? server = null;
        try
        {
            if (cfg.Server is { } sc)
            {
                Console.WriteLine($"starting the bundled model server ({sc.ModelPath})...");
                server = await LlamaServerHost.StartAsync(sc, AppContext.BaseDirectory);
                cfg = cfg with { Endpoint = server.Endpoint };
            }
            using var client = new OpenAiCompatibleClient(cfg);
            if (!await client.IsReadyAsync())
            {
                Console.Error.WriteLine($"no model server at {cfg.Endpoint}. Start LM Studio's server (or Ollama, or set \"server\" in the config) and load a model.");
                return 3;
            }
            var pipeline = new BriefPipeline(client, Context()) { MaxRepairRounds = opts.Int("rounds", 2) };
            Console.WriteLine($"[{env.Title}] {text.Trim()}");
            // progress: the phase, then every 200 characters of the answer as it streams in
            string lastPhase = "";
            int lastChars = 0;
            var result = await pipeline.RunAsync(text, p =>
            {
                string phase = p.Split(':')[0];
                int chars = p.Contains(':') && int.TryParse(p.Split(':')[1].Trim().Split(' ')[0], out int n) ? n : 0;
                if (phase == lastPhase && chars - lastChars < 200) return;
                if (phase != lastPhase) lastChars = 0;
                lastPhase = phase;
                if (chars > 0) lastChars = chars;
                Console.WriteLine($"  .. {p}");
            });
            PrintResult(result);

            if (opts.Get("log") is string dir)
            {
                Directory.CreateDirectory(dir);
                if (result.Intent is not null) File.WriteAllText(Path.Combine(dir, "intent.json"), IntentJson.Serialize(result.Intent));
                var sb = new StringBuilder();
                foreach (var x in result.Exchanges)
                    sb.AppendLine($"===== round {x.Round} ({x.Elapsed.TotalSeconds:0.0} s, {x.PromptTokens} prompt / {x.CompletionTokens} completion tokens)")
                      .AppendLine("--- asked:").AppendLine(x.Asked).AppendLine("--- reply:").AppendLine(x.Reply);
                File.WriteAllText(Path.Combine(dir, "transcript.txt"), sb.ToString());
                File.WriteAllText(Path.Combine(dir, "system-prompt.txt"), pipeline.SystemPrompt);
            }
            if (result.Plan is not null && opts.Get("out") is string outFile)
            {
                File.WriteAllText(outFile, ShotPlanJson.Serialize(result.Plan));
                Console.WriteLine($"plan written to {outFile}");
            }
            if (opts.Has("fly"))
            {
                if (result.Plan is null || !result.Ok) { Console.WriteLine("not flown: the plan still has problems"); return 1; }
                if (result.OperatorChecks.Count > 0 && !opts.Has("force"))
                {
                    Console.WriteLine("not flown: the operator must confirm the points above (use --assume-briefed / --category specific, or --force)");
                    return 1;
                }
                Console.WriteLine("flying in the simulator...");
                // the flight may take up to twice the estimate, and at least 15 minutes
                PrintFlight(MissionFlight.Fly(scene, result.Plan, opts.Int("seed", 1), timeoutS: System.Math.Max(900, 2 * result.EstimatedDurationS), progress: s => Console.WriteLine($"  .. {s}")));
            }
            return result.Ok ? 0 : 1;
        }
        catch (Exception e) when (e is LlmException or HttpRequestException or TaskCanceledException)
        {
            Console.Error.WriteLine("model error: " + e.Message);
            return 3;
        }
        finally
        {
            server?.Dispose();
        }
    }
    default:
        Console.Error.WriteLine($"unknown command '{opts.Command}'");
        Console.WriteLine(Options.Usage);
        return 2;
}

static void PrintResult(BriefResult r)
{
    var inv = CultureInfo.InvariantCulture;
    Console.WriteLine($"model: {r.Rounds} round(s), {r.Elapsed.TotalSeconds.ToString("0.0", inv)} s" +
                      (r.Exchanges.LastOrDefault()?.CompletionTokens is int ct ? $", {ct} tokens in the last answer" : ""));
    if (r.Summary is not null) Console.WriteLine($"summary: {r.Summary}");
    foreach (var q in r.Questions) Console.WriteLine($"QUESTION: {q}");
    if (r.Plan is { } p)
    {
        Console.WriteLine($"plan: {p.Segments.Length} segment(s), end {p.EndAction}, ~{(r.EstimatedDurationS / 60).ToString("0.0", inv)} min");
        for (int i = 0; i < p.Segments.Length; i++)
        {
            var s = p.Segments[i];
            string what = s.Preset == ShotPreset.Route
                ? $"route, {s.Waypoints!.Length} waypoints: " + string.Join(" -> ", s.Waypoints.Take(8).Select(w => $"({w.North.ToString("0", inv)}, {w.East.ToString("0", inv)}, {w.HeightM.ToString("0", inv)} m{(w.LookAt is null ? "" : " look " + w.LookAt)})")) + (s.Waypoints.Length > 8 ? " ..." : "")
                : s.Preset is ShotPreset.Hold ? $"hold {s.DurationS.ToString("0", inv)} s"
                : $"{s.Preset} {p.SubjectId}, {(s.DurationS > 0 ? s.DurationS.ToString("0", inv) + " s" : "until done")}";
            Console.WriteLine($"  {i + 1}. {what}");
        }
    }
    foreach (var n in r.Notes) Console.WriteLine($"  note: {n}");
    foreach (var c in r.OperatorChecks) Console.WriteLine($"  OPERATOR: {c}");
    foreach (var e in r.Problems) Console.WriteLine($"  PROBLEM: {e}");
    Console.WriteLine(r.Ok ? (r.OperatorChecks.Count == 0 ? "RESULT: plan ready" : "RESULT: plan ready once the operator confirms") : "RESULT: the plan still has problems");
}

static void PrintFlight(FlightReport f)
{
    var inv = CultureInfo.InvariantCulture;
    Console.WriteLine($"flight: {(f.Crashed ? "CRASHED: " + f.CrashReason : f.Completed ? "plan completed" : f.Started ? "plan NOT completed" : "plan not started")}, " +
                      $"{f.ShotDurationS.ToString("0", inv)} s of shot, {(f.Landed ? "landed and disarmed" : "final mode " + f.FinalMode)}");
    Console.WriteLine($"  max height {f.MaxHeightM.ToString("0", inv)} m, max distance from the pilot {f.MaxPilotDistanceM.ToString("0", inv)} m, " +
                      $"closest no-fly zone {(double.IsInfinity(f.MinNoFlyMarginM) ? "-" : f.MinNoFlyMarginM.ToString("0", inv) + " m")}, " +
                      $"{f.ClippedObjectives} clipped / {f.RejectedObjectives} rejected objectives");
    if (!double.IsNaN(f.FramingRms))
        Console.WriteLine($"  camera: framing RMS {f.FramingRms.ToString("0.00", inv)}, sharp {(100 * f.SharpFraction).ToString("0", inv)} %, exposure ok {(100 * f.ExposureOkFraction).ToString("0", inv)} %");
    if (f.LastShotStatus is not null) Console.WriteLine($"  stopped at: {f.LastShotStatus}");
    if (f.ClipReasons.Count > 0) Console.WriteLine($"  objectives clipped by: {string.Join(", ", f.ClipReasons)}");
    if (f.UnreachableWaypoints > 0) Console.WriteLine($"  {f.UnreachableWaypoints} waypoint(s) could not be reached and were skipped");
    foreach (var v in f.SafetyViolations) Console.WriteLine($"  SAFETY: {v}");
    foreach (var e in f.Events.Take(12)) Console.WriteLine($"  event {e}");
}

sealed class Options
{
    public string? Command { get; private set; }
    private readonly Dictionary<string, string?> _v = new(StringComparer.OrdinalIgnoreCase);

    public static Options Parse(string[] args)
    {
        var o = new Options();
        for (int i = 0; i < args.Length; i++)
        {
            if (args[i].StartsWith("--"))
            {
                string k = args[i][2..];
                string? v = i + 1 < args.Length && !args[i + 1].StartsWith("--") ? args[++i] : null;
                o._v[k] = v;
            }
            else o.Command ??= args[i];
        }
        return o;
    }

    public string? Get(string k) => _v.TryGetValue(k, out var v) ? v : null;
    public bool Has(string k) => _v.ContainsKey(k);
    public int Int(string k, int def) => Get(k) is string s && int.TryParse(s, NumberStyles.Integer, CultureInfo.InvariantCulture, out int v) ? v : def;

    public const string Usage = """
        kite-brief: from a written request to a flight plan, with a local model.

          kite-brief map    --env citylife                        the map as the model reads it
          kite-brief prompt --env default                         the full system prompt
          kite-brief plan   --env default --text "..." [--fly]    ask the model, check the plan, optionally fly it
          kite-brief fly    --env default --plan plan.json        fly a saved plan in the simulator
          kite-brief check  --env default --plan plan.json        the map planner's pre-flight check of a saved plan

        options:
          --config FILE        model settings (default kite-llm.json if present): endpoint, model, temperature, seed,
                               or "server": a bundled llama.cpp server and model file to start
          --endpoint URL       OpenAI-compatible server (LM Studio http://127.0.0.1:1234, Ollama http://127.0.0.1:11434)
          --model NAME         model name on that server
          --category C         openA3 (default) or specific: the operator's decision
          --briefed IDS        subjects the operator confirmed as briefed (comma-separated); --assume-briefed for all involved
          --out FILE           write the plan (ShotPlan JSON)        --log DIR   write intent, transcript and prompt
          --rounds N           repair rounds (default 2)             --seed N    simulation seed
          --force              fly even with operator confirmations pending
        """;
}
