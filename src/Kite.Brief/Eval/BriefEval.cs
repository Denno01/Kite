using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Text;
using System.Text.Json;
using System.Text.Json.Serialization;
using Kite.Brief.Intent;
using Kite.Brief.Llm;
using Kite.Brief.Map;
using Kite.Shots;

namespace Kite.Brief.Eval;

// The evaluation suite of the brief: written requests with what a good plan must contain, run against a real model,
// scored check by check. It measures the model and the software around it together (the compiler's fixes and the
// request coverage count): the question is "does the operator get the plan they asked for", not "is the JSON perfect".

/// <summary>A set of cases (samples/eval/brief-suite.json).</summary>
public sealed record EvalSuite
{
    public string? Title { get; init; }
    public EvalCase[] Cases { get; init; } = [];

    public static readonly JsonSerializerOptions Json = new()
    {
        PropertyNamingPolicy = JsonNamingPolicy.CamelCase,
        PropertyNameCaseInsensitive = true,
        ReadCommentHandling = JsonCommentHandling.Skip,
        AllowTrailingCommas = true,
        DefaultIgnoreCondition = JsonIgnoreCondition.WhenWritingNull,
        WriteIndented = true,
        Encoder = System.Text.Encodings.Web.JavaScriptEncoder.UnsafeRelaxedJsonEscaping,
        Converters = { new JsonStringEnumConverter(JsonNamingPolicy.CamelCase) },
    };

    public static EvalSuite Load(string path) => Parse(File.ReadAllText(path));
    public static EvalSuite Parse(string json) => JsonSerializer.Deserialize<EvalSuite>(json, Json) ?? new EvalSuite();
}

/// <summary>One request and what the plan must (and must not) contain.</summary>
public sealed record EvalCase
{
    public string Id { get; init; } = "";
    /// <summary>Environment id (default, citylife).</summary>
    public string Env { get; init; } = "default";
    public string Request { get; init; } = "";
    /// <summary>The operator's category: openA3 (default) or specific.</summary>
    public string? Category { get; init; }
    /// <summary>Subjects the operator already confirmed as briefed.</summary>
    public string[]? Briefed { get; init; }
    /// <summary>What the case tests, for the report.</summary>
    public string? Note { get; init; }
    public EvalExpect Expect { get; init; } = new();
}

/// <summary>
/// What the result must show. Every field set becomes one or more named checks; unset fields are not checked.
/// Alternatives are written with "|" ("goto|orbit", "land|returnHome", "torre-pwc|piazza-tre-torri").
/// </summary>
public sealed record EvalExpect
{
    /// <summary>True: a plan without problems for the model (operator confirmations allowed). False: no flyable plan.</summary>
    public bool? Ready { get; init; }
    /// <summary>True: the model asks the operator a question. False: it does not.</summary>
    public bool? Asks { get; init; }
    /// <summary>Language of the summary: Italian, English, or "any". Default: the request's language.</summary>
    public string? Language { get; init; }
    /// <summary>Steps the plan must contain.</summary>
    public EvalStep[]? Steps { get; init; }
    /// <summary>Whether <see cref="Steps"/> must appear in this order (default true).</summary>
    public bool InOrder { get; init; } = true;
    /// <summary>Steps the plan must not contain (e.g. an orbit of a place in a no-fly zone).</summary>
    public EvalStep[]? Avoid { get; init; }
    /// <summary>Place or subject ids that must appear nowhere in the plan (not even as lookAt): people not involved.</summary>
    public string[]? Forbid { get; init; }
    /// <summary>returnHome, land, hold.</summary>
    public string? End { get; init; }
    public int? MaxSteps { get; init; }
    /// <summary>Camera settings the plan must carry (only the fields set are compared).</summary>
    public IntentLook? Look { get; init; }
    /// <summary>Text each expected operator confirmation contains ("red car", "Specific", "crowded").</summary>
    public string[]? OperatorChecks { get; init; }
    public double? MaxDurationS { get; init; }
}

/// <summary>An expected step: the action and what it is about, plus the numbers the request gave.</summary>
public sealed record EvalStep
{
    public string Action { get; init; } = "";
    /// <summary>Place id; satisfied by the step's place or by its lookAt (filming a place from elsewhere).</summary>
    public string? Place { get; init; }
    public string? Subject { get; init; }
    public string? Road { get; init; }
    public string? LookAt { get; init; }
    public string? Side { get; init; }
    public double? HeightM { get; init; }
    public double? DurationS { get; init; }
    /// <summary>At least this long ("for at least 10 seconds").</summary>
    public double? MinDurationS { get; init; }
    public double? SpeedMps { get; init; }
    public double? Degrees { get; init; }
    public double? SweepDeg { get; init; }
    /// <summary>A zoom move on the step: "in", "out" or "vertigo" ("|" for alternatives).</summary>
    public string? Zoom { get; init; }
    /// <summary>The focal length the zoom ends at.</summary>
    public double? ZoomToMm { get; init; }
    /// <summary>Heights that change along the step (heightRangeM or toHeightM).</summary>
    public bool? VariedHeights { get; init; }
    /// <summary>Speeds that change along the step (speedRangeMps).</summary>
    public bool? VariedSpeeds { get; init; }
    /// <summary>The step ends when the subject reaches this place id, or "next-corner" ("|" for alternatives).</summary>
    public string? UntilReaches { get; init; }
    /// <summary>The step ends after this many laps of the subject.</summary>
    public double? UntilLaps { get; init; }
    /// <summary>A goto right above the place, camera down.</summary>
    public bool? Overhead { get; init; }

    public override string ToString()
    {
        string? what = Place ?? Subject ?? Road;
        return what is null ? Action : $"{Action} {what}";
    }
}

/// <summary>One named check and what was found.</summary>
public sealed record EvalCheck(string Name, bool Pass, string? Detail = null);

/// <summary>The simulated flight of a ready plan, when the suite runs with flights.</summary>
public sealed record EvalFlight
{
    public bool Completed { get; init; }
    public bool Landed { get; init; }
    public bool Crashed { get; init; }
    public string? CrashReason { get; init; }
    public double ShotDurationS { get; init; }
    public IReadOnlyList<string> SafetyViolations { get; init; } = [];
}

/// <summary>The outcome of one case in one run.</summary>
public sealed record EvalCaseResult
{
    public string Id { get; init; } = "";
    public string Env { get; init; } = "";
    public string Request { get; init; } = "";
    public int Seed { get; init; }
    public bool Passed { get; init; }
    public IReadOnlyList<EvalCheck> Checks { get; init; } = [];
    public int Rounds { get; init; }
    public double ElapsedS { get; init; }
    public int PromptTokens { get; init; }
    public int CompletionTokens { get; init; }
    /// <summary>Ready after the first answer, without repair rounds.</summary>
    public bool FirstRoundOk { get; init; }
    public bool Ready { get; init; }
    /// <summary>Ids the model made up (places, subjects, roads not on the map), across all rounds.</summary>
    public IReadOnlyList<string> Invented { get; init; } = [];
    /// <summary>Camera settings of the request the model dropped and the software filled in.</summary>
    public int FilledIn { get; init; }
    public string? Summary { get; init; }
    public IReadOnlyList<string> Questions { get; init; } = [];
    public IReadOnlyList<string> Steps { get; init; } = [];
    public IReadOnlyList<string> Problems { get; init; } = [];
    public IReadOnlyList<string> OperatorChecks { get; init; } = [];
    public double EstimatedDurationS { get; init; }
    public EvalFlight? Flight { get; init; }
    public string? Error { get; init; }
    [JsonIgnore] public BriefResult? Result { get; init; }

    public int ChecksPassed => Checks.Count(c => c.Pass);
}

/// <summary>Scores a brief result against a case's expectations.</summary>
public static class EvalScorer
{
    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    public static List<EvalCheck> Score(EvalCase c, BriefResult r, MapKnowledge map, EvalFlight? flight = null)
    {
        var e = c.Expect;
        var checks = new List<EvalCheck>();
        var intent = r.Intent is null ? null : RequestCoverage.Apply(c.Request, r.Intent, []);
        var steps = intent?.Steps ?? [];
        bool ready = r.Ok && r.Plan is not null;

        if (e.Ready is bool wantReady)
            checks.Add(new(wantReady ? "ready" : "not ready", ready == wantReady,
                ready ? null : r.Problems.Count > 0 ? string.Join("; ", r.Problems) : r.Questions.Count > 0 ? "asked: " + string.Join(" ", r.Questions) : "no plan"));
        if (e.Asks is bool wantAsk)
        {
            bool asked = r.Questions.Count > 0;
            checks.Add(new(wantAsk ? "asks the operator" : "does not ask", asked == wantAsk, asked ? string.Join(" ", r.Questions) : null));
        }

        string wantLang = e.Language ?? RequestCoverage.Language(c.Request);
        if (!wantLang.Equals("any", StringComparison.OrdinalIgnoreCase))
        {
            string? got = string.IsNullOrWhiteSpace(r.Summary) ? null : RequestCoverage.Language(r.Summary);
            checks.Add(new($"summary in {wantLang}", got is not null && got.Equals(wantLang, StringComparison.OrdinalIgnoreCase),
                got is null ? "no summary" : $"\"{Short(r.Summary!)}\""));
        }

        if (e.Steps is { Length: > 0 }) checks.AddRange(MatchSteps(e.Steps, steps, e.InOrder, map));

        foreach (var avoid in e.Avoid ?? [])
        {
            int hit = Array.FindIndex(steps, s => Mismatch(avoid, s, map, target: true) is null);
            checks.Add(new($"no {avoid}", hit < 0, hit < 0 ? null : $"step {hit + 1}: {Describe(steps[hit])}"));
        }

        foreach (var id in e.Forbid ?? [])
        {
            var where = new List<string>();
            for (int i = 0; i < steps.Length; i++)
                if (Refs(steps[i], map).Any(x => Is(x, id))) where.Add($"step {i + 1}");
            if (r.Plan?.Targets?.Any(t => Is(t.SubjectId, id)) == true || Is(r.Plan?.SubjectId, id)) where.Add("plan targets");
            checks.Add(new($"never films {id}", where.Count == 0, where.Count == 0 ? null : string.Join(", ", where)));
        }

        if (e.End is string wantEnd)
        {
            string? got = r.Plan?.EndAction.ToString() ?? intent?.End;
            checks.Add(new($"ends with {wantEnd}", got is not null && Alternatives(wantEnd).Any(a => a.Equals(got, StringComparison.OrdinalIgnoreCase)), got ?? "no plan"));
        }

        if (e.MaxSteps is int max)
        {
            // trailing gotos to the home pad are the end action (the compiler drops them): not counted
            int n = steps.Length;
            while (n > 0 && steps[n - 1].Action.Equals("goto", StringComparison.OrdinalIgnoreCase) && Id(map, steps[n - 1].Place) == "home-pad") n--;
            checks.Add(new($"at most {max} steps", n <= max, $"{n} steps"));
        }

        if (e.Look is { } want) checks.AddRange(MatchLook(want, intent));

        foreach (var text in e.OperatorChecks ?? [])
            checks.Add(new($"operator check '{text}'", r.OperatorChecks.Any(o => o.Contains(text, StringComparison.OrdinalIgnoreCase)),
                r.OperatorChecks.Count == 0 ? "none" : string.Join("; ", r.OperatorChecks.Select(Short))));

        if (e.MaxDurationS is double maxS)
            checks.Add(new($"fits {maxS / 60:0.#} min", r.Plan is not null && r.EstimatedDurationS <= maxS, $"~{r.EstimatedDurationS / 60:0.0} min"));

        if (flight is not null)
        {
            checks.Add(new("flight completed", flight.Completed && !flight.Crashed,
                flight.Crashed ? "crashed: " + flight.CrashReason : flight.Completed ? $"{flight.ShotDurationS:0} s of shot" : "not completed"));
            checks.Add(new("flight safe", flight.SafetyViolations.Count == 0, flight.SafetyViolations.Count == 0 ? null : string.Join("; ", flight.SafetyViolations)));
            if (r.Plan?.EndAction is PlanEndAction.Land or PlanEndAction.ReturnHome)
                checks.Add(new("landed", flight.Landed));
        }
        return checks;
    }

    /// <summary>Ids the model used that are not on the map: from the "unknown ..." problems sent back to it.</summary>
    public static List<string> Invented(BriefResult r)
    {
        var found = new List<string>();
        var asked = r.Exchanges.Skip(1).Select(x => x.Asked).Concat(r.Problems);
        foreach (var text in asked)
            foreach (System.Text.RegularExpressions.Match m in System.Text.RegularExpressions.Regex.Matches(text, @"unknown (?:place or subject|place|subject|road) '([^']+)'"))
                if (!found.Contains(m.Groups[1].Value)) found.Add(m.Groups[1].Value);
        return found;
    }

    // ---- steps ---------------------------------------------------------------------------------------------------

    private static IEnumerable<EvalCheck> MatchSteps(EvalStep[] expected, IntentStep[] actual, bool inOrder, MapKnowledge map)
    {
        int cursor = 0;
        foreach (var want in expected)
        {
            string name = $"step: {want}";
            // steps about the right thing (action and target), from the cursor on; one step may satisfy several
            // expectations (a hold with a height and a duration)
            var about = Enumerable.Range(0, actual.Length).Where(i => Mismatch(want, actual[i], map, target: true) is null).ToList();
            var after = inOrder ? about.Where(i => i >= cursor).ToList() : about;
            if (after.Count == 0)
            {
                yield return new(name, false, about.Count > 0 ? $"out of order (step {about[0] + 1})" : $"missing; the plan: {string.Join(", ", actual.Select(Describe))}");
                continue;
            }
            int hit = after.FirstOrDefault(i => Mismatch(want, actual[i], map, target: false) is null, -1);
            if (hit >= 0)
            {
                if (inOrder) cursor = hit;
                yield return new(name, true, $"step {hit + 1}");
            }
            else
            {
                if (inOrder) cursor = after[0];
                yield return new(name, false, $"step {after[0] + 1}: {Mismatch(want, actual[after[0]], map, target: false)}");
            }
        }
    }

    /// <summary>Why an actual step is not the expected one, or null when it is. <paramref name="target"/>: action and
    /// what it is about only; otherwise the numbers too.</summary>
    private static string? Mismatch(EvalStep want, IntentStep s, MapKnowledge map, bool target)
    {
        if (target)
        {
            if (!Alternatives(want.Action).Any(a => a.Equals(s.Action, StringComparison.OrdinalIgnoreCase))) return $"action {s.Action}";
            string? place = Id(map, s.Place), lookAt = Id(map, s.LookAt), subject = Id(map, s.Subject), road = map.FindRoad(s.Road ?? s.Place)?.Id ?? s.Road;   // an orbit of a road is flown as its lap
            if (want.Place is not null && !Is(place, want.Place) && !Is(lookAt, want.Place)) return $"place {s.Place ?? "-"}";
            if (want.Subject is not null && !Is(subject, want.Subject) && !Is(lookAt, want.Subject)) return $"subject {s.Subject ?? "-"}";
            if (want.Road is not null && !Is(road, want.Road)) return $"road {s.Road ?? "-"}";
            return null;
        }
        var why = new List<string>();
        if (want.LookAt is not null && !Is(Id(map, s.LookAt), want.LookAt)) why.Add($"looks at {s.LookAt ?? "nothing"}, expected {want.LookAt}");
        if (want.Side is not null && !Alternatives(want.Side).Any(a => a.Equals(s.Side, StringComparison.OrdinalIgnoreCase))) why.Add($"side {s.Side ?? "-"}, expected {want.Side}");
        Near("height", s.HeightM, want.HeightM, 0.10, 3, "m");
        double? duration = s.DurationS ?? s.HoldS;
        Near("duration", duration, want.DurationS, 0.20, 5, "s");
        if (want.MinDurationS is double min && !(duration >= min)) why.Add($"duration {Num(duration)} s, expected at least {min:0} s");
        Near("speed", s.SpeedMps, want.SpeedMps, 0.20, 1, "m/s");
        double? degrees = s.Degrees ?? (s.Action.Equals("orbit", StringComparison.OrdinalIgnoreCase) ? 360 : null);
        Near("degrees", degrees, want.Degrees, 0.15, 15, "°");
        bool variedH = s.HeightRangeM is [double hl, double hh] && System.Math.Abs(hh - hl) >= 1 || s.ToHeightM is not null;
        bool variedS = s.SpeedRangeMps is [double sl, double sh] && System.Math.Abs(sh - sl) >= 0.5;
        if (want.VariedHeights is bool vh && vh != variedH) why.Add(vh ? "one height, expected heights that change" : "heights change, expected one");
        if (want.VariedSpeeds is bool vs && vs != variedS) why.Add(vs ? "one speed, expected speeds that change" : "speeds change, expected one");
        Near("sweep", s.SweepDeg, want.SweepDeg, 0.15, 15, "°");
        if (want.Zoom is not null && !Is(ZoomKind(s.Zoom), want.Zoom)) why.Add($"zoom {ZoomKind(s.Zoom) ?? "none"}, expected {want.Zoom}");
        if (want.ZoomToMm is not null) Near("zoom to", s.Zoom?.ToMm, want.ZoomToMm, 0.10, 5, "mm");
        if (want.UntilReaches is not null)
        {
            string? got = s.Until?.SubjectReaches is string r ? (IntentCompiler.IsNextCorner(r) ? "next-corner" : Id(map, r)) : null;
            if (!Is(got, want.UntilReaches)) why.Add($"until {got ?? "none"}, expected the subject reaching {want.UntilReaches}");
        }
        if (want.UntilLaps is double wl && !(s.Until?.Laps is double gl && System.Math.Abs(gl - wl) < 0.01)) why.Add($"until laps {Num(s.Until?.Laps)}, expected {wl:0}");
        if (want.Overhead is bool wo && wo != (s.Overhead == true)) why.Add(wo ? "not overhead, expected right above the place" : "overhead, not expected");
        return why.Count == 0 ? null : string.Join(", ", why);

        void Near(string what, double? got, double? expected, double rel, double abs, string unit)
        {
            if (expected is not double x) return;
            if (got is double g && System.Math.Abs(g - x) <= System.Math.Max(abs, rel * System.Math.Abs(x))) return;
            why.Add($"{what} {Num(got)} {unit}, expected {x.ToString("0.#", Inv)}");
        }
    }

    private static IEnumerable<string?> Refs(IntentStep s, MapKnowledge map) =>
        [Id(map, s.Place), Id(map, s.Subject), Id(map, s.LookAt), map.FindRoad(s.Road)?.Id ?? s.Road, Id(map, s.From), Id(map, s.To)];

    private static string? Id(MapKnowledge map, string? key) => key is null ? null : map.FindPlace(key)?.Id ?? map.FindSubject(key)?.Id ?? key;

    private static bool Is(string? got, string want) => got is not null && Alternatives(want).Any(a => a.Equals(got, StringComparison.OrdinalIgnoreCase));

    private static string[] Alternatives(string s) => s.Split('|', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);

    /// <summary>
    /// What kind of zoom move a step has: "vertigo", "in" (to a longer focal length or a bigger subject) or "out"; null
    /// without one. Without a start, focal lengths from 30 mm (about 1.5x on a 20 mm-wide camera) count as in, sizes
    /// from 25 % of the frame as in.
    /// </summary>
    public static string? ZoomKind(IntentZoom? z)
    {
        if (z is null) return null;
        if (z.Vertigo == true) return "vertigo";
        if (z.ToMm is double mm) return (z.FromMm is double f ? mm > f : mm >= 30) ? "in" : "out";
        if (z.ToSize is double sz) return (z.FromSize is double f2 ? sz > f2 : sz >= 0.25 || sz > 1) ? "in" : "out";
        return "unclear";
    }

    public static string Describe(IntentStep s)
    {
        var sb = new StringBuilder(s.Action);
        foreach (var w in new[] { s.Place, s.Subject, s.Road }) if (w is not null) sb.Append(' ').Append(w);
        if (s.HeightRangeM is [double lo, double hi]) sb.Append($" {lo.ToString("0", Inv)}-{hi.ToString("0", Inv)} m");
        else if (s.HeightM is double h) sb.Append($" {h.ToString("0", Inv)} m");
        if (s.ToHeightM is double th) sb.Append($" to {th.ToString("0", Inv)} m");
        if (s.SpeedRangeMps is [double slo, double shi]) sb.Append($" {slo.ToString("0.#", Inv)}-{shi.ToString("0.#", Inv)} m/s");
        if (s.Degrees is double dg && dg != 360) sb.Append($" {dg.ToString("0", Inv)}°");
        if ((s.DurationS ?? s.HoldS) is double d) sb.Append($" {d.ToString("0", Inv)} s");
        if (s.LookAt is not null) sb.Append($" look {s.LookAt}");
        if (ZoomKind(s.Zoom) is string zk) sb.Append($" zoom {zk}").Append(s.Zoom!.ToMm is double zm ? $" {zm.ToString("0", Inv)} mm" : "");
        return sb.ToString();
    }

    // ---- look ----------------------------------------------------------------------------------------------------

    private static IEnumerable<EvalCheck> MatchLook(IntentLook want, MissionIntent? intent)
    {
        var looks = new List<IntentLook>();
        if (intent?.Look is not null) looks.Add(intent.Look);
        looks.AddRange((intent?.Steps ?? []).Select(s => s.Look).OfType<IntentLook>());
        foreach (var p in typeof(IntentLook).GetProperties(BindingFlags.Public | BindingFlags.Instance))
        {
            object? expected = p.GetValue(want);
            if (expected is null) continue;
            object? got = looks.Select(l => p.GetValue(l)).FirstOrDefault(v => v is not null);
            bool ok = (expected, got) switch
            {
                (double x, double g) => System.Math.Abs(g - x) <= System.Math.Max(0.01, 0.02 * System.Math.Abs(x)),
                (string x, string g) => Normalize(p.Name, g) == Normalize(p.Name, x),
                (bool x, bool g) => x == g,
                _ => false,
            };
            string name = JsonNamingPolicy.CamelCase.ConvertName(p.Name);
            yield return new($"look {name} = {Format(expected)}", ok, got is null ? "not set" : Format(got));
        }
    }

    private static string Normalize(string field, string v)
    {
        string t = v.Trim().ToLowerInvariant().Replace(" ", "");
        return field == nameof(IntentLook.Resolution) ? IntentCompiler.Resolution(t)! : t;
    }

    private static string Format(object v) => v is double d ? d.ToString("0.##", Inv) : v.ToString() ?? "";
    private static string Num(double? v) => v is double d ? d.ToString("0.#", Inv) : "-";
    private static string Short(string s) => s.Length <= 90 ? s : s[..87] + "...";
}

/// <summary>Runs cases through the brief pipeline and scores them.</summary>
public static class EvalRunner
{
    /// <param name="fly">Flies a ready plan in the simulator (the caller provides it: the simulator lives in the testbed).</param>
    public static async Task<EvalCaseResult> RunCaseAsync(EvalCase c, ILlmClient llm, PlanningContext ctx, int seed = 0, int maxRepairRounds = 2,
        Func<BriefResult, EvalFlight?>? fly = null, Action<string>? progress = null, CancellationToken cancel = default)
    {
        var pipeline = new BriefPipeline(llm, ctx) { MaxRepairRounds = maxRepairRounds };
        var sw = Stopwatch.StartNew();
        BriefResult r;
        try { r = await pipeline.RunAsync(c.Request, progress, cancel); }
        catch (Exception e) when (e is LlmException or HttpRequestException or TaskCanceledException or JsonException)
        {
            return new EvalCaseResult
            {
                Id = c.Id, Env = c.Env, Request = c.Request, Seed = seed, ElapsedS = sw.Elapsed.TotalSeconds, Error = e.Message,
                Checks = [new EvalCheck("model answered", false, e.Message)],
            };
        }

        EvalFlight? flight = null;
        string? flightError = null;
        if (fly is not null && r.Ok && r.Plan is not null)
        {
            try { flight = fly(r); }
            catch (Exception e) when (e is not OutOfMemoryException) { flightError = e.Message; }
        }
        var checks = EvalScorer.Score(c, r, pipeline.Map, flight);
        if (flightError is not null) checks.Add(new EvalCheck("flight completed", false, "simulator error: " + flightError));
        var coverage = new List<string>();
        if (r.Intent is not null) RequestCoverage.Apply(c.Request, r.Intent, coverage);
        bool ready = r.Ok && r.Plan is not null;
        return new EvalCaseResult
        {
            Id = c.Id,
            Env = c.Env,
            Request = c.Request,
            Seed = seed,
            Passed = checks.All(x => x.Pass),
            Checks = checks,
            Rounds = r.Rounds,
            ElapsedS = r.Elapsed.TotalSeconds,
            PromptTokens = r.Exchanges.Sum(x => x.PromptTokens ?? 0),
            CompletionTokens = r.Exchanges.Sum(x => x.CompletionTokens ?? 0),
            FirstRoundOk = ready && r.Rounds == 1,
            Ready = ready,
            Invented = EvalScorer.Invented(r),
            FilledIn = coverage.Where(n => n.StartsWith("camera settings taken from the request: ")).Sum(n => n.Split(',').Length),
            Summary = r.Summary,
            Questions = r.Questions,
            Steps = (r.Intent?.Steps ?? []).Select(EvalScorer.Describe).ToArray(),
            Problems = r.Problems,
            OperatorChecks = r.OperatorChecks,
            EstimatedDurationS = r.EstimatedDurationS,
            Flight = flight,
            Result = r,
        };
    }
}

/// <summary>All the results of one model on a suite, with totals and the written report.</summary>
public sealed record EvalReport
{
    public string Model { get; init; } = "";
    public string? Endpoint { get; init; }
    public string? Suite { get; init; }
    public DateTime StartedAt { get; init; }
    public int Runs { get; init; } = 1;
    public bool Flown { get; init; }
    public List<EvalCaseResult> Cases { get; init; } = new();

    public int CasesPassed => Cases.Count(c => c.Passed);
    public int ChecksPassed => Cases.Sum(c => c.ChecksPassed);
    public int ChecksTotal => Cases.Sum(c => c.Checks.Count);
    public double ReadyRate => Rate(c => c.Ready);
    public double FirstRoundRate => Rate(c => c.FirstRoundOk);
    public double MeanRounds => Cases.Count == 0 ? 0 : Cases.Average(c => c.Rounds);
    public double MeanSeconds => Cases.Count == 0 ? 0 : Cases.Average(c => c.ElapsedS);
    public int Inventions => Cases.Sum(c => c.Invented.Count);
    public int Errors => Cases.Count(c => c.Error is not null);

    private double Rate(Func<EvalCaseResult, bool> f) => Cases.Count == 0 ? 0 : (double)Cases.Count(f) / Cases.Count;

    public string ToJson() => JsonSerializer.Serialize(this, EvalSuite.Json);

    /// <summary>One line: "9/14 cases, 87/95 checks (92 %), ready 86 %, first round 64 %, 1.4 rounds, 21 s".</summary>
    public string Totals()
    {
        var inv = CultureInfo.InvariantCulture;
        return $"{CasesPassed}/{Cases.Count} cases, {ChecksPassed}/{ChecksTotal} checks ({Pct(ChecksTotal == 0 ? 0 : (double)ChecksPassed / ChecksTotal)}), " +
               $"ready {Pct(ReadyRate)}, first round {Pct(FirstRoundRate)}, {MeanRounds.ToString("0.0", inv)} rounds, {MeanSeconds.ToString("0", inv)} s per case" +
               (Inventions > 0 ? $", {Inventions} invented id(s)" : "") + (Errors > 0 ? $", {Errors} model error(s)" : "");
    }

    public static string Pct(double x) => $"{System.Math.Round(100 * x).ToString("0", CultureInfo.InvariantCulture)} %";

    public string ToMarkdown()
    {
        var inv = CultureInfo.InvariantCulture;
        var sb = new StringBuilder();
        sb.AppendLine($"# Brief evaluation: {Model}").AppendLine();
        sb.AppendLine($"- suite: {Suite}").AppendLine($"- started: {StartedAt:yyyy-MM-dd HH:mm}, {Runs} run(s) per case{(Flown ? ", ready plans flown in the simulator" : "")}");
        if (Endpoint is not null) sb.AppendLine($"- endpoint: {Endpoint}");
        sb.AppendLine($"- **{Totals()}**").AppendLine();
        sb.AppendLine("| case | seed | result | checks | rounds | time | tokens | notes |").AppendLine("|---|---|---|---|---|---|---|---|");
        foreach (var c in Cases)
        {
            var failed = c.Checks.Where(x => !x.Pass).Select(x => x.Name).ToList();
            string notes = c.Error is not null ? "error: " + c.Error : failed.Count > 0 ? "failed: " + string.Join("; ", failed) : "";
            if (c.Invented.Count > 0) notes += (notes.Length > 0 ? "; " : "") + "invented: " + string.Join(", ", c.Invented);
            sb.AppendLine($"| {c.Id} | {c.Seed} | {(c.Passed ? "PASS" : "FAIL")} | {c.ChecksPassed}/{c.Checks.Count} | {c.Rounds} | {c.ElapsedS.ToString("0", inv)} s | {c.CompletionTokens} | {notes.Replace("|", "/")} |");
        }
        foreach (var c in Cases.Where(c => !c.Passed))
        {
            sb.AppendLine().AppendLine($"## {c.Id} (seed {c.Seed})").AppendLine().AppendLine($"> {c.Request}").AppendLine();
            if (c.Summary is not null) sb.AppendLine($"Summary: {c.Summary}").AppendLine();
            if (c.Steps.Count > 0) sb.AppendLine("Steps: " + string.Join(" → ", c.Steps)).AppendLine();
            foreach (var x in c.Checks) sb.AppendLine($"- {(x.Pass ? "ok" : "**FAIL**")} {x.Name}{(x.Detail is null ? "" : $": {x.Detail}")}");
            foreach (var q in c.Questions) sb.AppendLine($"- question: {q}");
            foreach (var p in c.Problems) sb.AppendLine($"- problem left: {p}");
        }
        return sb.ToString();
    }
}
