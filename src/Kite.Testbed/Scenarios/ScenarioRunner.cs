using System.Diagnostics;
using Kite.Core.Messages;
using Kite.Testbed.Safety;

namespace Kite.Testbed.Scenarios;

/// <summary>Outcome of one scenario run.</summary>
public sealed record ScenarioResult(
    string ScenarioId,
    string Title,
    string Category,
    string[] Requirements,
    int Seed,
    bool Passed,
    IReadOnlyList<CheckResult> Checks,
    IReadOnlyList<SafetyViolation> Violations,
    IReadOnlyList<SafetyViolation> ExpectedViolations,
    SafetyStats Stats,
    double SimulatedSeconds,
    double WallSeconds,
    string? Error,
    IReadOnlyDictionary<string, double> Metrics);

public sealed record RunOptions
{
    /// <summary>Directory for per-run CSV/JSONL flight logs. Null = no logs.</summary>
    public string? LogDirectory { get; init; }
    /// <summary>Apply Monte Carlo randomisation (wind, mass error, noise) derived from the seed.</summary>
    public bool Randomise { get; init; }
    /// <summary>Use the old oracle tracker instead of the vision pipeline (to compare the two).</summary>
    public bool Oracle { get; init; }
}

/// <summary>Executes scenarios headless, as fast as the CPU allows, fully deterministic per seed.</summary>
public static class ScenarioRunner
{
    /// <summary>Builds a host for the scenario (also used by the sandbox to watch a scenario in 3D).</summary>
    public static (SimulationHost Host, ScenarioRun Run, ScenarioExecutor Executor) Prepare(Scenario scenario, int seed, RunOptions? options = null)
    {
        options ??= new RunOptions();
        var config = new HostConfig { Seed = seed };
        if (options.Randomise) config = MonteCarlo.Randomise(config, seed);
        if (scenario.Configure is not null) config = scenario.Configure(config);
        if (options.Oracle) config = config with { Perception = PerceptionMode.Oracle };
        var host = new SimulationHost(config);
        foreach (var r in scenario.ExpectedViolations) host.Safety.ExpectedViolations.Add(r);
        var run = new ScenarioRun(scenario, seed, host);
        var exec = new ScenarioExecutor(scenario, run);
        return (host, run, exec);
    }

    public static ScenarioResult Run(Scenario scenario, int seed, RunOptions? options = null)
    {
        options ??= new RunOptions();
        var sw = Stopwatch.StartNew();
        SimulationHost? host = null;
        ScenarioRun? run = null;
        string? error = null;
        var checks = new List<CheckResult>();
        try
        {
            (host, run, var exec) = Prepare(scenario, seed, options);
            while (!exec.Finished) exec.Advance(0.02);
            checks.AddRange(exec.EvaluateChecks());
        }
        catch (Exception ex)
        {
            error = ex.GetType().Name + ": " + ex.Message + Environment.NewLine + ex.StackTrace;
        }
        sw.Stop();

        if (host is not null && options.LogDirectory is not null)
        {
            string stem = Path.Combine(options.LogDirectory, $"{scenario.Id}_seed{seed}");
            host.Recorder.WriteCsv(stem + ".csv");
            host.Recorder.WriteEventsJsonl(stem + "_events.jsonl");
        }

        var unexpected = host?.Safety.UnexpectedViolations.ToList() ?? new List<SafetyViolation>();
        var expected = host?.Safety.Violations.Where(v => host.Safety.ExpectedViolations.Contains(v.RuleId)).ToList() ?? new List<SafetyViolation>();
        bool passed = error is null && unexpected.Count == 0 && checks.All(c => c.Passed);
        return new ScenarioResult(scenario.Id, scenario.Title, scenario.Category, scenario.Requirements, seed, passed, checks,
            unexpected, expected, host?.Safety.Stats ?? new SafetyStats(), host?.Time ?? 0, sw.Elapsed.TotalSeconds, error,
            run?.Metrics ?? new Dictionary<string, double>());
    }
}

/// <summary>Drives a scenario timeline step by step. The headless runner calls it in a loop; the sandbox calls it once per frame.</summary>
public sealed class ScenarioExecutor
{
    private readonly Scenario _scenario;
    private readonly ScenarioRun _run;
    private readonly ScenarioScript _script = new();
    private int _nextAction;
    private readonly bool[] _triggerFired;
    private readonly double[] _triggerDueTime;
    private readonly double[] _periodicNext;
    private FlightMode _lastMode = (FlightMode)(-1);
    private double _nextTriggerCheck;

    public ScenarioExecutor(Scenario scenario, ScenarioRun run)
    {
        _scenario = scenario;
        _run = run;
        _script.Metrics = run.Metrics;
        scenario.Script(_script);
        _script.Actions.Sort((a, b) => a.TimeS.CompareTo(b.TimeS));
        _triggerFired = new bool[_script.Triggers.Count];
        _triggerDueTime = Enumerable.Repeat(double.NaN, _script.Triggers.Count).ToArray();
        _periodicNext = _script.Periodics.Select(p => p.FromS).ToArray();
        run.Host.AfterFbwStep += OnFbwStep;
    }

    public ScenarioRun Run => _run;
    public bool Finished { get; private set; }
    /// <summary>Label of the most recent timeline action (for the sandbox HUD).</summary>
    public string? LastActionLabel { get; private set; }

    private void OnFbwStep(SimulationHost host)
    {
        var mode = host.Fbw.Mode;
        if (mode != _lastMode)
        {
            _run.ModeChanges.Add((host.Time, mode));
            _lastMode = mode;
        }
    }

    /// <summary>Advances by up to <paramref name="seconds"/>, firing timeline actions at the exact physics step they are due.</summary>
    public void Advance(double seconds)
    {
        if (Finished) return;
        var host = _run.Host;
        double end = System.Math.Min(host.Time + seconds, _scenario.DurationS);
        while (host.Time < end - 1e-9)
        {
            FireDue(host);
            host.Step();
        }
        FireDue(host);
        if (host.Time >= _scenario.DurationS - 1e-9 || (_scenario.EndWhen?.Invoke(_run) ?? false))
            Finished = true;
    }

    private void FireDue(SimulationHost host)
    {
        double now = host.Time;
        while (_nextAction < _script.Actions.Count && _script.Actions[_nextAction].TimeS <= now + 1e-9)
        {
            var a = _script.Actions[_nextAction++];
            _run.Marks[a.Label] = now;
            LastActionLabel = a.Label;
            a.Action(host);
        }

        if (now >= _nextTriggerCheck)
        {
            _nextTriggerCheck = now + 0.02;
            for (int i = 0; i < _script.Triggers.Count; i++)
            {
                if (_triggerFired[i]) continue;
                var t = _script.Triggers[i];
                if (double.IsNaN(_triggerDueTime[i]))
                {
                    if (t.Condition(host)) _triggerDueTime[i] = now + t.DelayS;
                }
                if (!double.IsNaN(_triggerDueTime[i]) && now >= _triggerDueTime[i])
                {
                    _triggerFired[i] = true;
                    _run.Marks[t.Label] = now;
                    LastActionLabel = t.Label;
                    t.Action(host);
                }
            }
        }

        for (int i = 0; i < _script.Periodics.Count; i++)
        {
            var p = _script.Periodics[i];
            if (now >= _periodicNext[i] && now <= p.ToS)
            {
                _periodicNext[i] += p.PeriodS;
                p.Action(host);
            }
        }
    }

    public IReadOnlyList<CheckResult> EvaluateChecks()
    {
        var results = new List<CheckResult>();
        foreach (var c in _scenario.Checks)
        {
            try { results.Add(c.Evaluate(_run)); }
            catch (Exception ex) { results.Add(new CheckResult(c.Name, false, "exception: " + ex.Message, "no exception")); }
        }
        return results;
    }
}
