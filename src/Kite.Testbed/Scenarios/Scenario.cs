using Kite.Core.Messages;
using Kite.Testbed.Recording;
using Kite.Testbed.Safety;

namespace Kite.Testbed.Scenarios;

/// <summary>
/// A repeatable validation test: a world/vehicle configuration, a scripted timeline of pilot, operator, AI and
/// fault-injection actions, and pass/fail checks. Every scenario also runs the continuous safety invariants
/// (<see cref="SafetyMonitor"/>); any unexpected violation fails it.
/// </summary>
public sealed class Scenario
{
    public required string Id { get; init; }
    public required string Title { get; init; }
    public required string Category { get; init; }
    public string Description { get; init; } = "";
    /// <summary>Requirements this scenario provides evidence for (traceability matrix).</summary>
    public string[] Requirements { get; init; } = [];
    public double DurationS { get; init; } = 60.0;
    /// <summary>Modifies the default host configuration (seed already applied).</summary>
    public Func<HostConfig, HostConfig>? Configure { get; init; }
    /// <summary>Builds the timeline.</summary>
    public required Action<ScenarioScript> Script { get; init; }
    public List<ScenarioCheck> Checks { get; init; } = new();
    /// <summary>Safety rules this scenario intentionally breaks (e.g. the crash after a kill-switch test).</summary>
    public string[] ExpectedViolations { get; init; } = [];
    /// <summary>Include in Monte Carlo campaigns (randomised wind, mass and sensor noise per seed).</summary>
    public bool MonteCarlo { get; init; }
    /// <summary>Stop early when this returns true (e.g. landed and disarmed after the final step).</summary>
    public Func<ScenarioRun, bool>? EndWhen { get; init; }
}

/// <summary>A pass/fail check evaluated at the end of a run.</summary>
public sealed record ScenarioCheck(string Name, Func<ScenarioRun, CheckResult> Evaluate);

public sealed record CheckResult(string Name, bool Passed, string Measured, string Expected)
{
    public static CheckResult Of(string name, bool passed, string measured, string expected) => new(name, passed, measured, expected);
}

/// <summary>Timeline builder handed to <see cref="Scenario.Script"/>.</summary>
public sealed class ScenarioScript
{
    /// <summary>Metrics of the current run (probes write here; checks read <see cref="ScenarioRun.Metrics"/>).</summary>
    public Dictionary<string, double> Metrics { get; internal set; } = new();

    internal readonly List<TimelineAction> Actions = new();
    internal readonly List<TriggerAction> Triggers = new();
    internal readonly List<PeriodicAction> Periodics = new();

    /// <summary>Runs <paramref name="action"/> once at simulated time <paramref name="timeS"/>.</summary>
    public ScenarioScript At(double timeS, string label, Action<SimulationHost> action)
    {
        Actions.Add(new TimelineAction(timeS, label, action));
        return this;
    }

    /// <summary>Runs <paramref name="action"/> once, the first time <paramref name="condition"/> becomes true (checked at 50 Hz).</summary>
    public ScenarioScript When(string label, Func<SimulationHost, bool> condition, Action<SimulationHost> action, double delayS = 0)
    {
        Triggers.Add(new TriggerAction(label, condition, action, delayS));
        return this;
    }

    /// <summary>Runs <paramref name="action"/> every <paramref name="periodS"/> seconds between <paramref name="fromS"/> and <paramref name="toS"/>.</summary>
    public ScenarioScript Every(double periodS, double fromS, double toS, string label, Action<SimulationHost> action)
    {
        Periodics.Add(new PeriodicAction(periodS, fromS, toS, label, action));
        return this;
    }

    internal sealed record TimelineAction(double TimeS, string Label, Action<SimulationHost> Action);
    internal sealed record TriggerAction(string Label, Func<SimulationHost, bool> Condition, Action<SimulationHost> Action, double DelayS);
    internal sealed record PeriodicAction(double PeriodS, double FromS, double ToS, string Label, Action<SimulationHost> Action);
}

/// <summary>State of one scenario run, available to checks.</summary>
public sealed class ScenarioRun
{
    internal ScenarioRun(Scenario scenario, int seed, SimulationHost host)
    {
        Scenario = scenario;
        Seed = seed;
        Host = host;
    }

    public Scenario Scenario { get; }
    public int Seed { get; }
    public SimulationHost Host { get; }
    public FlightRecorder Recorder => Host.Recorder;
    public SafetyMonitor Safety => Host.Safety;

    /// <summary>Time each labelled timeline action / trigger actually fired.</summary>
    public Dictionary<string, double> Marks { get; } = new();

    /// <summary>Mode timeline: (time, mode) at every change.</summary>
    public List<(double Time, FlightMode Mode)> ModeChanges { get; } = new();

    /// <summary>Free-form metrics recorded by probes.</summary>
    public Dictionary<string, double> Metrics { get; } = new();

    public double Mark(string label) => Marks.TryGetValue(label, out var t) ? t : double.NaN;

    /// <summary>First time at or after <paramref name="fromS"/> the mode was one of <paramref name="modes"/>; NaN if never.</summary>
    public double FirstModeTime(double fromS, params FlightMode[] modes)
    {
        FlightMode? atStart = null;
        foreach (var (t, m) in ModeChanges)
        {
            if (t <= fromS) atStart = m;
            else break;
        }
        if (atStart is FlightMode s && modes.Contains(s)) return fromS;
        foreach (var (t, m) in ModeChanges)
            if (t > fromS && modes.Contains(m)) return t;
        return double.NaN;
    }

    /// <summary>Mode active at time <paramref name="timeS"/> (Idle before the first change).</summary>
    public FlightMode ModeAt(double timeS)
    {
        var mode = FlightMode.Idle;
        foreach (var (t, m) in ModeChanges)
        {
            if (t > timeS) break;
            mode = m;
        }
        return mode;
    }

    /// <summary>Rows of the flight log within [fromS, toS].</summary>
    public IEnumerable<FlightLogRow> Rows(double fromS = 0, double toS = double.PositiveInfinity) =>
        Recorder.Rows.Where(r => r.Time >= fromS && r.Time <= toS);
}
