using System.Diagnostics;
using Kite.Brief.Intent;
using Kite.Brief.Llm;
using Kite.Brief.Map;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Shots;
using Kite.Simulation;

namespace Kite.Brief;

/// <summary>
/// Everything the planner needs to know about the flight: the scene (map and obstacles), the site (zones, pilot), the
/// limits, the camera and the light, where the drone starts, and the operator's own decisions (category, and which
/// subjects they confirmed as briefed).
/// </summary>
public sealed record PlanningContext
{
    public required WorldScene Scene { get; init; }
    public required SiteConfig Site { get; init; }
    public OperationalLimits Limits { get; init; } = OperationalLimits.Default;
    public CameraSpec Camera { get; init; } = CameraSpec.Default;
    public double LightEv100 { get; init; } = 14;
    /// <summary>Where the drone is when the plan starts (default: above the home pad).</summary>
    public Vec3 Start { get; init; } = new(0, 0, -IntentCompiler.DefaultHeightM);
    /// <summary>The operator's choice; the model never sets it.</summary>
    public OperatingCategory Category { get; init; } = OperatingCategory.OpenA3;
    /// <summary>Subjects the operator confirmed as briefed and agreeing; the model never sets this.</summary>
    public IReadOnlySet<string> BriefedSubjects { get; init; } = new HashSet<string>();
}

/// <summary>One question and answer with the model.</summary>
public sealed record LlmExchange(int Round, string Asked, string Reply, TimeSpan Elapsed, int? PromptTokens, int? CompletionTokens);

/// <summary>What came out of a brief.</summary>
public sealed record BriefResult
{
    /// <summary>A plan without problems the model had to fix (it may still need the operator's confirmations).</summary>
    public bool Ok { get; init; }
    public ShotPlan? Plan { get; init; }
    public MissionIntent? Intent { get; init; }
    public string? Summary { get; init; }
    /// <summary>The model's questions when the request was unclear.</summary>
    public IReadOnlyList<string> Questions { get; init; } = [];
    /// <summary>What only the operator can confirm or decide (consent, category).</summary>
    public IReadOnlyList<string> OperatorChecks { get; init; } = [];
    /// <summary>Problems left after the repair rounds.</summary>
    public IReadOnlyList<string> Problems { get; init; } = [];
    /// <summary>Adjustments the software made (heights clamped, curves tightened, stand-off from buildings) and warnings.</summary>
    public IReadOnlyList<string> Notes { get; init; } = [];
    public int Rounds { get; init; }
    public IReadOnlyList<LlmExchange> Exchanges { get; init; } = [];
    public TimeSpan Elapsed { get; init; }
    /// <summary>Estimated flight time of the plan (s), routes plus timed shots.</summary>
    public double EstimatedDurationS { get; init; }
}

/// <summary>
/// From a written request to a checked flight plan: the model reads the map brief and the rules and answers with a
/// <see cref="MissionIntent"/>; the compiler draws it on the map; the route, camera and plan checks run; problems the
/// model can fix go back to it (up to <see cref="MaxRepairRounds"/> times); what only the operator can decide is
/// reported, not sent to the model. The model never flies anything: the result is a plan to show and approve.
/// </summary>
public sealed class BriefPipeline(ILlmClient llm, PlanningContext ctx)
{
    public int MaxRepairRounds { get; init; } = 2;
    /// <summary>Longest plan the battery allows (s): about 25 minutes of flight, minus take-off, return and reserve.</summary>
    public double MaxPlanDurationS { get; init; } = 15 * 60;

    public MapKnowledge Map { get; } = MapKnowledge.FromScene(ctx.Scene, ctx.Site, ctx.Limits);

    public string SystemPrompt => Prompts.System(Map, ctx.Camera);

    /// <summary>
    /// The plan for an intent as far as the model has written it (<see cref="IntentJson.ParsePartial"/>), compiled
    /// without the checks: for drawing the route while the answer streams in, never for flying. Null if it does not compile.
    /// </summary>
    public ShotPlan? Preview(MissionIntent partial)
    {
        try { return new IntentCompiler(Map, ctx.Limits, ctx.Site).Compile(partial, ctx.Start, ctx.Category).Plan; }
        catch (Exception e) when (e is not OutOfMemoryException) { return null; }
    }

    public async Task<BriefResult> RunAsync(string request, Action<string>? progress = null, CancellationToken cancel = default)
    {
        var sw = Stopwatch.StartNew();
        // the request, plus which language the summary must be in (small models copy the examples' language otherwise)
        string asked = $"{request.Trim()}\n\n(Write the summary in {RequestCoverage.Language(request)}.)";
        var messages = new List<ChatMessage> { ChatMessage.System(SystemPrompt), ChatMessage.User(asked) };
        var exchanges = new List<LlmExchange>();
        MissionIntent? intent = null;
        Checked? last = null;
        string? unreadable = null;
        bool askedNumbers = false;
        List<string> missingNumbers = [];

        for (int round = 0; round <= MaxRepairRounds; round++)
        {
            progress?.Invoke(round == 0 ? "planning..." : $"fixing the plan (round {round + 1})...");
            var reply = await llm.CompleteAsync(messages, IntentJson.Schema, n => progress?.Invoke($"{(round == 0 ? "planning" : "fixing")}: {n} characters"), cancel);
            exchanges.Add(new LlmExchange(round + 1, messages[^1].Content, reply.Content, reply.Elapsed, reply.PromptTokens, reply.CompletionTokens));
            messages.Add(ChatMessage.Assistant(reply.Content));

            intent = reply.Truncated ? null : IntentJson.Parse(reply.Content, out var parseError);
            if (intent is null)
            {
                // cut off at the token limit (a model repeating itself), or not JSON at all
                bool cut = reply.Truncated || IntentJson.LooksCutOff(reply.Content);
                unreadable = cut ? "the answer was cut off: too long" : IntentJson.LastError;
                messages.Add(ChatMessage.User(cut ? Prompts.TooLong(IntentJson.MaxSteps) : Prompts.Unreadable(unreadable!)));
                continue;
            }
            unreadable = null;
            var questions = intent.Questions?.Where(q => !string.IsNullOrWhiteSpace(q)).ToArray() ?? [];
            if (questions.Length > 0 && (intent.Steps?.Length ?? 0) == 0)
                return new BriefResult { Intent = intent, Summary = intent.Summary, Questions = questions, Rounds = round + 1, Exchanges = exchanges, Elapsed = sw.Elapsed };

            last = Check(intent, request);
            // numbers of the request no step carries: asked once, and never a reason to refuse the plan
            missingNumbers = RequestCoverage.MissingNumbers(request, RequestCoverage.Apply(request, intent, []));
            var numbers = askedNumbers ? [] : missingNumbers;
            if (last.ForModel.Count == 0 && numbers.Count == 0) break;
            if (round < MaxRepairRounds)
            {
                // steps merged or dropped by the software: the step numbers in the problems count the tidied plan, so
                // the model gets that plan to fix (otherwise "step 3 (goto)" points at its own step 3, an orbit)
                messages.Add(ChatMessage.User(Prompts.Repair(last.ForModel.Concat(numbers), last.Tidied is { } t ? IntentJson.Serialize(t) : null)));
                askedNumbers |= numbers.Count > 0;
            }
        }

        if (intent is null || last is null)
            return new BriefResult { Problems = [$"the model's answer could not be read: {unreadable}"], Rounds = exchanges.Count, Exchanges = exchanges, Elapsed = sw.Elapsed };
        return new BriefResult
        {
            Ok = last.ForModel.Count == 0,
            Plan = last.Plan,
            Intent = intent,
            Summary = intent.Summary,
            Questions = intent.Questions ?? [],
            OperatorChecks = last.ForOperator,
            Problems = last.ForModel,
            Notes = last.Notes.Concat(missingNumbers.Select(m => "not in the plan: " + m.Split(", but")[0].Replace("the request says ", ""))).ToList(),
            Rounds = exchanges.Count,
            Exchanges = exchanges,
            Elapsed = sw.Elapsed,
            EstimatedDurationS = last.DurationS,
        };
    }

    /// <param name="Tidied">The intent as the software rewrote it, when that changed its steps (the repair then starts from it).</param>
    private sealed record Checked(ShotPlan Plan, List<string> ForModel, List<string> ForOperator, List<string> Notes, double DurationS, MissionIntent? Tidied = null);

    /// <summary>Compiles an intent and runs every check; sorts the problems by who can fix them.</summary>
    private Checked Check(MissionIntent intent, string request)
    {
        // the camera details the request states, filled in where the model dropped them
        var coverageNotes = new List<string>();
        var original = intent;
        intent = RequestCoverage.Apply(request, intent, coverageNotes);
        var compiled = new IntentCompiler(Map, ctx.Limits, ctx.Site).Compile(intent, ctx.Start, ctx.Category, request);
        var forModel = new List<string>();
        var forOperator = new List<string>();
        var notes = new List<string>(coverageNotes.Concat(compiled.Notes));
        var steps = intent.Steps ?? [];
        string StepLabel(int i)
        {
            if (i < 0 || i >= steps.Length) return "plan";
            string? what = steps[i].Place ?? steps[i].Subject ?? steps[i].Road;
            return $"step {i + 1} ({steps[i].Action}{(what is null ? "" : " " + what)})";
        }

        foreach (var p in compiled.Problems) (p.ForModel ? forModel : forOperator).Add(p.Step >= 0 ? $"{StepLabel(p.Step)}: {p.Message}" : p.Message);

        // consent: the operator's confirmation decides; the model is never asked
        var targets = compiled.Plan.Targets?.Select(t => t.SubjectId is string sid && ctx.BriefedSubjects.Contains(sid) ? t with { Briefed = true } : t).ToArray();
        var plan = compiled.Plan with { Targets = targets };
        var filmed = new HashSet<string>((targets ?? []).Where(t => t.SubjectId is not null).Select(t => t.SubjectId!));
        if (plan.SubjectId is string ps) filmed.Add(ps);
        foreach (var s in filmed.Where(s => !ctx.BriefedSubjects.Contains(s)))
            forOperator.Add($"confirm that '{Map.FindSubject(s)?.Name ?? s}' is briefed and agrees to be filmed (involved person, UAS.OPEN.050)");

        // routes: fit the curves to the map, then the full route check
        bool siteNeedsSpecific = ctx.Scene.CategoryNote is not null;
        var segments = plan.Segments.ToArray();
        double duration = 0;
        string? ObstacleAt(Vec3 p) => ctx.Scene.ObstacleNear(p);
        foreach (var r in compiled.Routes)
        {
            if (!r.StartKnown) notes.Add($"the route after the subject shot is checked from the point of the subject's route nearest the drone (where the subject will be is not known before the flight); the hop itself is flown at {Map.TransitHeightM:0} m");
            // a route with a transit height starts with a straight climb to it (ShotExecutor): the legs start up there
            var start = segments[r.Segment].TransitHeightM is double th && -r.Start.Z < th ? new Vec3(r.Start.X, r.Start.Y, -th) : r.Start;
            var wps = RoutePlanning.ClearHeightBands(segments[r.Segment].Waypoints!, ctx.Site, ctx.Limits, start, out var raised);
            notes.AddRange(raised.Select(n => $"{n}"));
            var fitted = RoutePlanning.FitCorners(wps, ctx.Site, ctx.Limits, start, ObstacleAt);
            segments[r.Segment] = segments[r.Segment] with { Waypoints = fitted };
            duration += RoutePlanning.Estimate(fitted, ctx.Limits, start).DurationS + (start.Z - r.Start.Z) / ctx.Limits.MaxClimbRate;
            foreach (var issue in RoutePlanning.Check(fitted, targets, ctx.Site, ctx.Limits, start, ObstacleAt, ctx.Scene.LandUse, ctx.Category))
            {
                int step = issue.Waypoint >= 0 && issue.Waypoint < r.WaypointStep.Length ? r.WaypointStep[issue.Waypoint] : -1;
                string msg = $"{StepLabel(step)}: {issue.Message}";
                if (issue.Message.Contains("briefed")) continue;                         // reported above, for the operator
                if (issue.Message.StartsWith("Open A3") && siteNeedsSpecific)
                {
                    string note = $"this site needs the Specific category: {ctx.Scene.CategoryNote}";
                    if (!forOperator.Contains(note)) forOperator.Add(note);
                    continue;
                }
                if (issue.Level == RouteIssueLevel.Error) { if (!forModel.Contains(msg)) forModel.Add(msg); }
                else notes.Add(msg);
            }
        }
        // a segment that ends on an event counts its maximum: the battery must last if the event never comes
        foreach (var s in segments.Where(s => s.Preset != ShotPreset.Route)) duration += s.Until?.MaxS ?? (s.DurationS > 0 ? s.DurationS : 30);
        plan = plan with { Segments = segments };
        if (duration > MaxPlanDurationS)
            forModel.Add($"the plan takes about {duration / 60:0} minutes; one battery allows {MaxPlanDurationS / 60:0}. Shorten it: fewer steps, faster speeds (5-8 m/s), smaller or partial orbits (degrees: 180), or drop what the request did not ask for");

        // an empty plan because a step was refused: the step's own problem says why ("no segments" only misleads the model)
        bool stepRefused = compiled.Problems.Any(p => p.Step >= 0);
        foreach (var e in ShotPlanJson.Validate(plan))
            if (!forModel.Contains(e) && !(stepRefused && segments.Length == 0)) forModel.Add(e);

        // places that are often crowded: the drone must never fly over an assembly of people; the operator checks
        foreach (var crowded in Map.Places.Where(p => p.Note?.Contains("crowd", StringComparison.OrdinalIgnoreCase) == true))
        {
            bool over = segments.Where(s => s.Waypoints is not null).SelectMany(s => s.Waypoints!)
                .Any(w => (new Vec2(w.North, w.East) - crowded.At).Length <= crowded.RadiusM + 10);
            if (over) forOperator.Add($"the plan flies over {crowded.Name}, which is often crowded: check it is empty, or move that part of the plan");
        }
        // the light decides the ND filter: when the camera check names one, the software sets it and the crew fits it
        var camIssues = CameraPlanning.Check(plan, ctx.Camera, ctx.LightEv100);
        if (camIssues.Select(c => System.Text.RegularExpressions.Regex.Match(c.Message, @"set nd: (\d+)")).FirstOrDefault(m => m.Success) is { } nd)
        {
            double filter = double.Parse(nd.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
            var setup = plan.CameraSetup ?? new CameraSetup();
            plan = plan with { CameraSetup = setup with { Settings = (setup.Settings ?? new Kite.Core.Camera.CameraSettings()) with { Nd = filter } } };
            forOperator.Add($"fit an ND{filter:0} filter on the camera before take-off (the light is too bright for the requested shutter)");
            camIssues = CameraPlanning.Check(plan, ctx.Camera, ctx.LightEv100);
        }
        foreach (var c in camIssues)
            if (c.Level == RouteIssueLevel.Error) forModel.Add(c.Message); else notes.Add(c.Message);
        return new Checked(plan, forModel, forOperator, notes, duration, (original.Steps?.Length ?? 0) != (intent.Steps?.Length ?? 0) ? intent : null);
    }
}
