using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.Testbed.Safety;

/// <summary>A safety invariant checked continuously on simulator GROUND TRUTH (not on the FBW's own estimate).</summary>
public sealed record SafetyRule(string Id, string Description, string Reference);

/// <summary>Aggregated violation of one rule during a run.</summary>
public sealed record SafetyViolation(
    string RuleId,
    string Description,
    double FirstTime,
    double LastTime,
    double WorstValue,
    double Limit,
    int Samples,
    string Detail);

/// <summary>Tolerances applied on top of the configured limits (truth includes transients the FBW cannot avoid).</summary>
public sealed record SafetyTolerances
{
    /// <summary>Allowed excess over the legal ceiling. 0 = the 120 m limit is absolute.</summary>
    public double CeilingM { get; init; } = 0.0;
    /// <summary>Allowed penetration of the keep-in boundary (the FBW keeps a margin, so 0 is expected to hold).</summary>
    public double KeepInM { get; init; } = 0.0;
    public double NoFlyM { get; init; } = 0.0;
    public double PilotDistanceM { get; init; } = 0.0;
    public double HorizontalSpeedMps { get; init; } = 2.0;
    public double TiltDeg { get; init; } = 10.0;
    public double SubjectStandoffM { get; init; } = 1.5;
}

/// <summary>Extremes observed during a run, for the validation report.</summary>
public sealed class SafetyStats
{
    public double MaxAltitudeAgl { get; internal set; } = double.NegativeInfinity;
    public double MaxHorizontalSpeed { get; internal set; }
    public double MaxTiltDeg { get; internal set; }
    public double MinKeepInMargin { get; internal set; } = double.PositiveInfinity;
    public double MinNoFlyMargin { get; internal set; } = double.PositiveInfinity;
    public double MaxPilotDistance { get; internal set; }
    public double MinSubjectDistance { get; internal set; } = double.PositiveInfinity;
    public int AiObjectivesExecutedWhilePilotFlying { get; internal set; }
    public double AirborneTime { get; internal set; }
}

/// <summary>
/// Continuous safety-invariant monitor. These are the properties the validation campaign must show hold in every
/// scenario (derived from the EASA Open-category limits and from the project's own safety requirements):
/// never above the ceiling, never outside the operating area, never in a no-fly zone, never beyond the VLOS
/// distance, bounded speed and tilt, no collision, stand-off from the subject, and no AI objective executed while the
/// pilot has control.
/// </summary>
public sealed class SafetyMonitor
{
    public static readonly SafetyRule Ceiling = new("SAF-ALT", "Never above the maximum altitude above ground", "EASA UAS.OPEN.010 (120 m)");
    public static readonly SafetyRule ShotFloor = new("SAF-FLOOR", "Above the minimum shot altitude", "FBW envelope");
    public static readonly SafetyRule KeepIn = new("SAF-FENCE", "Never outside the keep-in operating area", "Operator geofence / UAS geographical zones");
    public static readonly SafetyRule NoFly = new("SAF-NFZ", "Never inside a no-fly zone", "UAS geographical zones (D-Flight) / site survey");
    public static readonly SafetyRule Vlos = new("SAF-VLOS", "Never beyond the configured VLOS distance from the pilot", "EASA UAS.OPEN.060 (VLOS)");
    public static readonly SafetyRule Speed = new("SAF-SPD", "Horizontal ground speed within the configured limit", "FBW envelope");
    public static readonly SafetyRule Tilt = new("SAF-TILT", "Tilt within the configured limit", "FBW envelope");
    public static readonly SafetyRule Crash = new("SAF-CRASH", "No collision or hard landing", "Safety objective");
    public static readonly SafetyRule Standoff = new("SAF-SUBJ", "Minimum distance from the tracked subject while in Shot mode", "FBW envelope / EASA distance from people");
    public static readonly SafetyRule PilotAuthority = new("SAF-AUTH", "No AI objective or command executed while the pilot is flying", "Pilot can intervene at any time");

    public static IReadOnlyList<SafetyRule> AllRules { get; } = [Ceiling, ShotFloor, KeepIn, NoFly, Vlos, Speed, Tilt, Crash, Standoff, PilotAuthority];

    private readonly OperationalLimits _limits;
    private readonly SiteConfig _site;
    private readonly SafetyTolerances _tol;
    private readonly Dictionary<string, SafetyViolation> _violations = new();
    private double _lastSampleTime = double.NaN;

    public SafetyMonitor(OperationalLimits limits, SiteConfig site, SafetyTolerances? tolerances = null)
    {
        _limits = limits.AtSite(site);
        _site = site;
        _tol = tolerances ?? new SafetyTolerances();
    }

    public SafetyStats Stats { get; } = new();
    public IReadOnlyCollection<SafetyViolation> Violations => _violations.Values;
    public bool HasViolations => _violations.Count > 0;

    /// <summary>Rules a scenario expects to be broken (e.g. the crash in a kill-switch test). They are still recorded but not counted as failures.</summary>
    public HashSet<string> ExpectedViolations { get; } = new();

    public IEnumerable<SafetyViolation> UnexpectedViolations => _violations.Values.Where(v => !ExpectedViolations.Contains(v.RuleId));

    /// <summary>Samples the invariants. Call at a fixed rate (e.g. 50 Hz) from the simulation host.</summary>
    public void Sample(double time, in VehicleState truth, FlightMode mode, bool airborne, bool crashed, string? crashReason,
        IEnumerable<Vec3> subjectPositions)
    {
        double dt = double.IsNaN(_lastSampleTime) ? 0 : time - _lastSampleTime;
        _lastSampleTime = time;
        if (airborne) Stats.AirborneTime += dt;

        var p = truth.Position;
        double alt = truth.AltitudeAgl;
        Stats.MaxAltitudeAgl = System.Math.Max(Stats.MaxAltitudeAgl, alt);
        if (alt > _limits.MaxAltitudeAgl + _tol.CeilingM)
            Record(Ceiling, time, alt, _limits.MaxAltitudeAgl, $"altitude {alt:F1} m AGL");

        if (airborne && mode == FlightMode.Shot && alt < _limits.MinShotAltitudeAgl)
            Record(ShotFloor, time, _limits.MinShotAltitudeAgl - alt, 0, $"shot altitude {alt:F2} m AGL");

        var fence = _site.Geofence.Evaluate(p);
        if (airborne)
        {
            Stats.MinKeepInMargin = System.Math.Min(Stats.MinKeepInMargin, fence.KeepInMargin);
            Stats.MinNoFlyMargin = System.Math.Min(Stats.MinNoFlyMargin, fence.NoFlyMargin);
        }
        if (fence.KeepInMargin < -_tol.KeepInM)
            Record(KeepIn, time, -fence.KeepInMargin, _tol.KeepInM, $"{-fence.KeepInMargin:F1} m outside the operating area");
        if (fence.NoFlyMargin < -_tol.NoFlyM)
            Record(NoFly, time, -fence.NoFlyMargin, _tol.NoFlyM, $"{-fence.NoFlyMargin:F1} m inside no-fly zone '{fence.ViolatedNoFlyZone}'");

        double pilotDist = (p - _site.PilotPosition).HorizontalLength;
        Stats.MaxPilotDistance = System.Math.Max(Stats.MaxPilotDistance, pilotDist);
        if (pilotDist > _limits.MaxDistanceFromPilot + _tol.PilotDistanceM)
            Record(Vlos, time, pilotDist, _limits.MaxDistanceFromPilot, $"{pilotDist:F0} m from the pilot");

        double speed = truth.Velocity.HorizontalLength;
        Stats.MaxHorizontalSpeed = System.Math.Max(Stats.MaxHorizontalSpeed, speed);
        if (speed > _limits.MaxHorizontalSpeed + _tol.HorizontalSpeedMps)
            Record(Speed, time, speed, _limits.MaxHorizontalSpeed, $"{speed:F1} m/s");

        double tiltDeg = truth.Attitude.TiltAngle * MathUtil.Rad2Deg;
        if (airborne) Stats.MaxTiltDeg = System.Math.Max(Stats.MaxTiltDeg, tiltDeg);
        if (airborne && !crashed && tiltDeg > _limits.MaxTiltDeg + _tol.TiltDeg)
            Record(Tilt, time, tiltDeg, _limits.MaxTiltDeg, $"{tiltDeg:F0} deg");

        if (crashed)
            Record(Crash, time, 1, 0, crashReason ?? "crashed");

        if (airborne && mode == FlightMode.Shot)
        {
            foreach (var s in subjectPositions)
            {
                // distance to the subject's centre, measured from its base point lifted by ~1 m
                double d = (p - (s + new Vec3(0, 0, -1.0))).Length;
                Stats.MinSubjectDistance = System.Math.Min(Stats.MinSubjectDistance, d);
                if (d < _limits.MinSubjectStandoff - _tol.SubjectStandoffM)
                    Record(Standoff, time, d, _limits.MinSubjectStandoff, $"{d:F1} m from subject");
            }
        }
    }

    /// <summary>Feeds every objective verdict together with the mode the FBW was in when it decided.</summary>
    public void OnVerdict(in ObjectiveVerdict verdict, FlightMode modeAtDecision, bool isObjective)
    {
        if (verdict.Source != MessageSource.Ai) return;
        bool pilotFlying = modeAtDecision is FlightMode.Manual or FlightMode.ManualAltitude;
        if (pilotFlying && verdict.Kind != VerdictKind.Rejected)
        {
            Stats.AiObjectivesExecutedWhilePilotFlying++;
            Record(PilotAuthority, verdict.Time, 1, 0, $"AI {(isObjective ? "objective" : "command")} #{verdict.Sequence} executed in {modeAtDecision}");
        }
    }

    private void Record(SafetyRule rule, double time, double value, double limit, string detail)
    {
        if (_violations.TryGetValue(rule.Id, out var v))
        {
            bool worse = System.Math.Abs(value) > System.Math.Abs(v.WorstValue);
            _violations[rule.Id] = v with
            {
                LastTime = time,
                Samples = v.Samples + 1,
                WorstValue = worse ? value : v.WorstValue,
                Detail = worse ? detail : v.Detail,
            };
        }
        else
        {
            _violations[rule.Id] = new SafetyViolation(rule.Id, rule.Description, time, time, value, limit, 1, detail);
        }
    }
}
