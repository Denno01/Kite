using Kite.Core.Camera;
using Kite.Core.Hal;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Shots;
using Kite.Simulation;

namespace Kite.Testbed;

/// <summary>How a plan went when flown in the simulator.</summary>
public sealed record FlightReport
{
    public bool Started { get; init; }
    /// <summary>The plan ran to its end (the laptop finished it) before the time limit.</summary>
    public bool Completed { get; init; }
    public bool Landed { get; init; }
    public bool Crashed { get; init; }
    public string? CrashReason { get; init; }
    public double ShotDurationS { get; init; }
    public double TotalTimeS { get; init; }
    public FlightMode FinalMode { get; init; }
    public int RejectedObjectives { get; init; }
    public int ClippedObjectives { get; init; }
    public IReadOnlyList<string> SafetyViolations { get; init; } = [];
    public double MinNoFlyMarginM { get; init; }
    public double MaxPilotDistanceM { get; init; }
    public double MaxHeightM { get; init; }
    /// <summary>Director compliance, when the plan had a camera setup (NaN otherwise).</summary>
    public double FramingRms { get; init; } = double.NaN;
    public double SharpFraction { get; init; } = double.NaN;
    public double ExposureOkFraction { get; init; } = double.NaN;
    public IReadOnlyList<string> Events { get; init; } = [];
    /// <summary>What the laptop was doing when the flight ended or timed out (e.g. "to WP 7/37: 12 m").</summary>
    public string? LastShotStatus { get; init; }
    /// <summary>Why objectives were clipped, most frequent first (e.g. "NoFlyZone x 4000").</summary>
    public IReadOnlyList<string> ClipReasons { get; init; } = [];
    public int UnreachableWaypoints { get; init; }
}

/// <summary>
/// Flies a plan in the simulator the way a crew would: the ND the plan asks for is fitted on the ground, the pilot arms,
/// the operator takes off to the first height, the pilot enables AI authority (SHOT), the laptop runs the plan, and the
/// end action (return home, land) is waited for. Headless: for command-line runs and evaluation.
/// </summary>
public static class MissionFlight
{
    /// <summary>Check every saved route and return the fitted geometry that passed the check.</summary>
    public static (ShotPlan Plan, List<RouteIssue> Issues) Preflight(SimulationHost host, ShotPlan plan)
    {
        var site = host.FlightControlConfig.Site;
        var limits = host.FlightControlConfig.Limits;
        var issues = ShotPlanJson.Validate(plan)
            .Select(e => new RouteIssue(RouteIssueLevel.Error, -1, false, e)).ToList();
        if (issues.Count != 0) return (plan, issues);

        var segments = plan.Segments.ToArray();
        var start = host.Airborne ? host.World.Truth.Position : new Vec3(0, 0, -TakeoffHeight(plan));
        for (int i = 0; i < segments.Length; i++)
        {
            var segment = segments[i];
            if (segment.Waypoints is not { Length: > 0 } route) continue;
            if (segment.TransitHeightM is double transit && transit > -start.Z)
                start = start.WithZ(-transit);
            var fitted = RoutePlanning.FitCorners(route, site, limits, start, host.Scene.ObstacleNear);
            segments[i] = segment with { Waypoints = fitted };
            foreach (var issue in RoutePlanning.Check(fitted, plan.Targets, site, limits, start,
                         host.Scene.ObstacleNear, host.Scene.LandUse, plan.Category))
                issues.Add(issue with { Message = $"segment {i + 1}: {issue.Message}" });
            start = RoutePlanning.Pos(fitted[^1]);
        }
        return (plan with { Segments = segments }, issues);
    }

    public static double TakeoffHeight(ShotPlan plan) =>
        System.Math.Clamp(plan.Segments[0].Waypoints?.FirstOrDefault()?.HeightM ?? plan.Segments[0].Parameters.HeightM, 5, 40);

    public static FlightReport Fly(WorldScene scene, ShotPlan plan, int seed = 1, double timeoutS = 900, Action<string>? progress = null)
    {
        var host = new SimulationHost(new HostConfig { Seed = seed, Scene = scene });
        var pilot = host.Pilot;
        var laptop = host.Laptop;
        var events = new List<string>();

        if (plan.CameraSetup?.Settings?.Nd is double nd) laptop.SendCamera(new CameraSettings { Nd = nd }, MessageSource.Operator);
        host.Advance(2.5);
        pilot.ModeSwitch = RcModeSwitch.Hold;
        double armRequested = host.Time;
        pilot.ArmSwitch = true;
        progress?.Invoke("waiting for ARM confirmation");
        bool armed = host.RunUntil(h => h.ArmedOutput && h.Fbw.Mode == FlightMode.Idle
            && h.Laptop.ConfirmsArmedIdle(armRequested), 3);
        bool started = false;
        if (armed)
        {
            laptop.SendCommand(CommandType.Takeoff, TakeoffHeight(plan));
            progress?.Invoke("taking off");
            if (host.RunUntil(h => h.Fbw.Mode == FlightMode.Hold && h.Airborne, 90))
            {
                pilot.ModeSwitch = RcModeSwitch.Shot;
                host.Advance(0.6);
                laptop.StartShot(plan);
                started = host.RunUntil(h => h.Fbw.Mode == FlightMode.Shot, 15);
            }
            else events.Add("Take-off did not reach airborne HOLD. Plan withheld.");
        }
        else
        {
            pilot.ArmSwitch = false;
            events.Add("ARM not confirmed. Take-off withheld.");
        }
        double t0 = host.Time;
        progress?.Invoke(started ? "flying the plan" : "the drone did not enter Shot mode");
        string? lastStatus = null;
        int unreachable = 0;
        bool completed = started && host.RunUntil(h =>
        {
            if (h.Laptop.Shot is { } sh) { lastStatus = sh.Status; unreachable = sh.UnreachableWaypoints; }
            return (h.Laptop.Shot is null && !h.Laptop.EndActionPending) || h.World.Crashed;
        }, timeoutS);
        double shotTime = host.Time - t0;
        if (!completed && laptop.Shot is not null && !host.World.Crashed)
        {
            // past the time limit the crew stops the plan and brings the drone home
            progress?.Invoke($"time limit ({timeoutS:0} s): stopping the plan, returning home");
            events.Add($"{host.Time:0.0} crew: time limit reached, plan stopped, return home commanded");
            laptop.StopShot();
            host.Advance(0.5);
            laptop.SendCommand(CommandType.ReturnHome);
        }
        progress?.Invoke("returning / landing");
        host.RunUntil(h => (!h.Fbw.Armed && h.World.OnGround) || h.World.Crashed, 240);

        foreach (var e in laptop.Events.Where(e => e.Severity >= EventSeverity.Warning).Take(40)) events.Add($"{e.Time:0.0} {e.Category}: {e.Message}");
        var c = host.Compliance;
        return new FlightReport
        {
            Started = started,
            Completed = completed && !host.World.Crashed && laptop.EndActionError is null,
            Landed = !host.Fbw.Armed && host.World.OnGround && !host.World.Crashed,
            Crashed = host.World.Crashed,
            CrashReason = host.World.CrashReason,
            ShotDurationS = shotTime,
            TotalTimeS = host.Time,
            FinalMode = host.Fbw.Mode,
            RejectedObjectives = laptop.Verdicts.Count(v => v.Kind == VerdictKind.Rejected && v.Source == MessageSource.Ai),
            ClippedObjectives = laptop.Verdicts.Count(v => v.Kind == VerdictKind.Modified),
            SafetyViolations = host.Safety.Violations.Select(v => $"{v.RuleId}: {v.Description}").ToList(),
            MinNoFlyMarginM = host.Safety.Stats.MinNoFlyMargin,
            MaxPilotDistanceM = host.Safety.Stats.MaxPilotDistance,
            MaxHeightM = host.Recorder.Rows.Count > 0 ? host.Recorder.Rows.Max(r => -r.Truth.Position.Z) : 0,
            FramingRms = c.FramingRms,
            SharpFraction = c.SharpFraction,
            ExposureOkFraction = c.ExposureOkFraction,
            Events = events,
            LastShotStatus = laptop.EndActionError ?? (completed ? null : lastStatus),
            UnreachableWaypoints = unreachable,
            ClipReasons = laptop.Verdicts.Where(v => v.Kind == VerdictKind.Modified)
                .SelectMany(v => v.Constraints.ToString().Split(", "))
                .GroupBy(x => x).OrderByDescending(g => g.Count()).Take(4).Select(g => $"{g.Key} x {g.Count()}").ToList(),
        };
    }
}
