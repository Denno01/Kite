using System.Globalization;
using System.Text;
using Kite.Brief;
using Kite.Brief.Eval;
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
//   kite-brief eval   [--suite FILE] [--models a,b] [--runs N] [--fly]   the evaluation suite (docs/BRIEF.md)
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

// --config, else kite-llm.json here or next to the program, else the built-in model if downloaded, else LM Studio
static string? ConfigPath(Options opts) => opts.Get("config") ?? new[] { "kite-llm.json", Path.Combine(AppContext.BaseDirectory, "kite-llm.json") }.FirstOrDefault(File.Exists);
static LlmConfig LoadConfig(Options opts)
{
    if (ConfigPath(opts) is string path) return LlmConfig.Load(path);
    var builtIn = BuiltInModel.Config(Directory.GetCurrentDirectory());
    return BuiltInModel.Installed(builtIn) ? builtIn : new LlmConfig();
}

switch (opts.Command)
{
    case "setup":
    {
        // the built-in model: llama.cpp server and gemma-4 12B, where the settings' server block points (or vendor/llama
        // and models/ here, without settings); pinned versions, checked with SHA-256, resumed if interrupted
        string? path = ConfigPath(opts);
        var cfg = path is not null ? LlmConfig.Load(path) : BuiltInModel.Config(Directory.GetCurrentDirectory());
        var need = BuiltInModel.Missing(cfg);
        if (need is null) { Console.Error.WriteLine($"{path} uses no bundled server (no \"server\" block): nothing to download"); return 2; }
        if (need.Nothing) { Console.WriteLine("the built-in model is already here: nothing to download"); return 0; }
        if (need.ServerDir is string sd) Console.WriteLine($"{BuiltInModel.ServerZip.Name}, {BuiltInModel.ServerZip.Size / 1e6:0} MB -> {sd}");
        if (need.ModelPath is string mp) Console.WriteLine($"{BuiltInModel.Model.Name}, {BuiltInModel.Model.Size / 1e9:0.0} GB -> {mp}");
        using var stop = new CancellationTokenSource();
        Console.CancelKeyPress += (_, e) => { e.Cancel = true; stop.Cancel(); };
        var last = System.Diagnostics.Stopwatch.StartNew();
        try
        {
            await BuiltInModel.InstallAsync(need, p =>
            {
                if (last.ElapsedMilliseconds < 500 && p.Stage != "done") return;
                last.Restart();
                Console.Write($"\r{p.Stage,-48} {p.Fraction * 100,5:0.0} %  {p.Done / 1e9,5:0.00}/{p.Total / 1e9:0.00} GB  {p.BytesPerS / 1e6,4:0} MB/s   ");
            }, stop.Token);
        }
        catch (OperationCanceledException) { Console.WriteLine("\nstopped: run setup again to resume"); return 1; }
        catch (Exception e) { Console.Error.WriteLine("\n" + e.Message); return 1; }
        Console.WriteLine(path is null ? "\nready: kite-brief and the sandbox use it when there is no kite-llm.json" : $"\nready: {path} starts it");
        return 0;
    }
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
        var cfg = LoadConfig(opts);
        if (opts.Get("endpoint") is string ep) cfg = cfg with { Endpoint = ep };
        if (opts.Get("model") is string m) cfg = cfg with { Model = m };

        LlamaServerHost? server = null;
        try
        {
            if (cfg.Server is { } sc)
            {
                Console.WriteLine($"starting the bundled model server ({sc.ModelPath})...");
                server = await LlamaServerHost.StartAsync(cfg);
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
    case "eval":
        return await RunEval(opts);
    default:
        Console.Error.WriteLine($"unknown command '{opts.Command}'");
        Console.WriteLine(Options.Usage);
        return 2;
}

// the evaluation suite: every case against one or more models, scored, with a report per model
static async Task<int> RunEval(Options opts)
{
    var inv = CultureInfo.InvariantCulture;
    string suitePath = opts.Get("suite") ?? Path.Combine("samples", "eval", "brief-suite.json");
    if (!File.Exists(suitePath)) { Console.Error.WriteLine($"no suite at {suitePath} (use --suite FILE)"); return 2; }
    var suite = EvalSuite.Load(suitePath);
    var only = (opts.Get("cases") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries).ToHashSet(StringComparer.OrdinalIgnoreCase);
    var cases = suite.Cases.Where(c => only.Count == 0 || only.Contains(c.Id)).ToArray();
    if (cases.Length == 0) { Console.Error.WriteLine("no cases to run"); return 2; }
    foreach (var c in cases.Where(c => Environments.Find(c.Env) is null)) { Console.Error.WriteLine($"case {c.Id}: unknown environment '{c.Env}'"); return 2; }

    var cfg = LoadConfig(opts);
    if (opts.Get("endpoint") is string ep) cfg = cfg with { Endpoint = ep };
    var models = (opts.Get("models") ?? opts.Get("model") ?? cfg.Model).Split(',', StringSplitOptions.TrimEntries);
    int runs = System.Math.Max(1, opts.Int("runs", 1));
    bool fly = opts.Has("fly");

    // one scene per environment for planning (read only); every flight gets a fresh one
    var scenes = new Dictionary<string, (WorldScene Scene, Kite.FlightControl.FlightControlConfig Fcc)>(StringComparer.OrdinalIgnoreCase);
    PlanningContext ContextFor(EvalCase c)
    {
        if (!scenes.TryGetValue(c.Env, out var s))
        {
            var sc = Environments.Find(c.Env)!.Create();
            scenes[c.Env] = s = (sc, SimulationHost.DefaultFlightControl(sc));
        }
        return new PlanningContext
        {
            Scene = s.Scene, Site = s.Fcc.Site, Limits = s.Fcc.Limits, Camera = s.Fcc.Camera,
            Category = (c.Category ?? "openA3").StartsWith("spec", StringComparison.OrdinalIgnoreCase) ? OperatingCategory.Specific : OperatingCategory.OpenA3,
            BriefedSubjects = new HashSet<string>(c.Briefed ?? [], StringComparer.OrdinalIgnoreCase),
        };
    }

    LlamaServerHost? server = null;
    var reports = new List<EvalReport>();
    try
    {
        if (cfg.Server is { } sc)
        {
            Console.WriteLine($"starting the bundled model server ({sc.ModelPath})...");
            server = await LlamaServerHost.StartAsync(cfg);
            cfg = cfg with { Endpoint = server.Endpoint };
        }
        foreach (string model in models)
        {
            var mcfg = cfg with { Model = model };
            string stamp = DateTime.Now.ToString("yyyyMMdd-HHmmss", inv);
            string safe = string.Concat((model.Length == 0 ? "loaded-model" : model).Select(ch => char.IsLetterOrDigit(ch) || ch is '-' or '.' ? ch : '-'));
            string dir = opts.Get("out") is string o ? (models.Length > 1 ? Path.Combine(o, safe) : o) : Path.Combine("logs", "eval", $"{stamp}-{safe}");
            Directory.CreateDirectory(Path.Combine(dir, "transcripts"));
            var report = new EvalReport { Model = model.Length == 0 ? "(loaded model)" : model, Endpoint = mcfg.Endpoint, Suite = suitePath, StartedAt = DateTime.Now, Runs = runs, Flown = fly };
            Console.WriteLine($"== {report.Model}: {cases.Length} case(s) x {runs} run(s){(fly ? ", flying ready plans" : "")} -> {dir}");

            using (var probe = new OpenAiCompatibleClient(mcfg))
                if (!await probe.IsReadyAsync())
                {
                    Console.Error.WriteLine($"no model server at {mcfg.Endpoint}. Start LM Studio's server (or Ollama) and load a model.");
                    return 3;
                }

            foreach (var c in cases)
                for (int run = 0; run < runs; run++)
                {
                    int seed = mcfg.Seed + run;
                    using var client = new OpenAiCompatibleClient(mcfg with { Seed = seed });
                    var ctx = ContextFor(c);
                    Func<BriefResult, EvalFlight?>? flyIt = !fly ? null : r =>
                    {
                        // the operator has confirmed everything the plan asks: subjects briefed, the category it needs
                        var plan = r.Plan! with { Targets = r.Plan!.Targets?.Select(t => t with { Briefed = true }).ToArray() };
                        if (r.OperatorChecks.Any(x => x.Contains("Specific"))) plan = plan with { Category = OperatingCategory.Specific };
                        var f = MissionFlight.Fly(Environments.Find(c.Env)!.Create(), plan, seed, timeoutS: System.Math.Max(900, 2 * r.EstimatedDurationS));
                        return new EvalFlight
                        {
                            Completed = f.Completed, Landed = f.Landed, Crashed = f.Crashed, CrashReason = f.CrashReason,
                            ShotDurationS = f.ShotDurationS, SafetyViolations = f.SafetyViolations,
                        };
                    };
                    Console.Write($"  {c.Id}{(runs > 1 ? $" (seed {seed})" : "")} ... ");
                    var res = await EvalRunner.RunCaseAsync(c, client, ctx, seed, opts.Int("rounds", 2), flyIt);
                    report.Cases.Add(res);
                    var failed = res.Checks.Where(x => !x.Pass).ToList();
                    Console.WriteLine($"{(res.Passed ? "PASS" : "FAIL")} {res.ChecksPassed}/{res.Checks.Count}, {res.Rounds} round(s), {res.ElapsedS.ToString("0", inv)} s" +
                                      (failed.Count == 0 ? "" : " | " + string.Join("; ", failed.Select(x => x.Detail is null ? x.Name : $"{x.Name}: {Clip(x.Detail, 80)}"))));
                    WriteTranscript(Path.Combine(dir, "transcripts", $"{c.Id}-s{seed}.txt"), c, res);
                }

            File.WriteAllText(Path.Combine(dir, "report.json"), report.ToJson());
            File.WriteAllText(Path.Combine(dir, "report.md"), report.ToMarkdown());
            Console.WriteLine($"   {report.Totals()}");
            Console.WriteLine($"   report: {Path.Combine(dir, "report.md")}");
            reports.Add(report);
        }
    }
    catch (Exception e) when (e is LlmException or HttpRequestException)
    {
        Console.Error.WriteLine("model error: " + e.Message);
        return 3;
    }
    finally
    {
        server?.Dispose();
    }

    if (reports.Count > 1)
    {
        Console.WriteLine();
        Console.WriteLine("model comparison:");
        foreach (var r in reports.OrderByDescending(r => r.ChecksPassed))
            Console.WriteLine($"  {r.Model,-32} {r.Totals()}");
    }
    return reports.All(r => r.CasesPassed == r.Cases.Count) ? 0 : 1;
}

static string Clip(string s, int n) => s.Length <= n ? s : s[..(n - 3)] + "...";

static void WriteTranscript(string path, EvalCase c, EvalCaseResult res)
{
    var sb = new StringBuilder();
    sb.AppendLine($"case {c.Id} [{c.Env}] seed {res.Seed}: {(res.Passed ? "PASS" : "FAIL")}").AppendLine(c.Request).AppendLine();
    foreach (var x in res.Checks) sb.AppendLine($"{(x.Pass ? "ok  " : "FAIL")} {x.Name}{(x.Detail is null ? "" : ": " + x.Detail)}");
    if (res.Error is not null) sb.AppendLine("error: " + res.Error);
    foreach (var x in res.Result?.Exchanges ?? [])
        sb.AppendLine().AppendLine($"===== round {x.Round} ({x.Elapsed.TotalSeconds:0.0} s, {x.PromptTokens} prompt / {x.CompletionTokens} completion tokens)")
          .AppendLine("--- asked:").AppendLine(x.Round == 1 ? c.Request : x.Asked).AppendLine("--- reply:").AppendLine(x.Reply);
    File.WriteAllText(path, sb.ToString());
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

          kite-brief setup                                        download the built-in model (llama.cpp + gemma-4 12B, 7 GB)
          kite-brief map    --env citylife                        the map as the model reads it
          kite-brief prompt --env default                         the full system prompt
          kite-brief plan   --env default --text "..." [--fly]    ask the model, check the plan, optionally fly it
          kite-brief fly    --env default --plan plan.json        fly a saved plan in the simulator
          kite-brief check  --env default --plan plan.json        the map planner's pre-flight check of a saved plan
          kite-brief eval   [--suite samples/eval/brief-suite.json] [--models a,b] [--runs N] [--fly] [--cases id,id]
                                                                  score a model on the evaluation suite; report in logs/eval/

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
