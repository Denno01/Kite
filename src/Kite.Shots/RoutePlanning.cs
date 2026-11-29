using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Shots;

public enum RouteIssueLevel { Error, Warning }

/// <summary>A problem found in a route before flight. <see cref="Waypoint"/> is the 0-based waypoint (or the end of the leg), -1 for the whole route.</summary>
public sealed record RouteIssue(RouteIssueLevel Level, int Waypoint, bool IsLeg, string Message);

/// <summary>Route length and time, and the share of a battery it needs.</summary>
public sealed record RouteEstimate(double DistanceM, double DurationS, double BatteryFraction, double MaxHeightM);

/// <summary>
/// Pre-flight route checks against the drone's memory (operating area, ceiling, no-fly zones, VLOS distance) and,
/// optionally, a map of obstacles the drone itself does not know about. The fly-by-wire enforces the same envelope in
/// flight; checking before take-off avoids a route that gets stuck at a boundary.
/// </summary>
public static class RoutePlanning
{
    /// <summary>Spacing of the samples along each leg (m).</summary>
    public const double SampleM = 2.0;

    /// <param name="start">Where the route begins (the drone, or the home pad at the first waypoint's height).</param>
    /// <param name="obstacleAt">Returns the name of an obstacle too close to a point, or null (map knowledge).</param>
    public static List<RouteIssue> Check(IReadOnlyList<Waypoint> waypoints, IReadOnlyList<RecordTarget>? targets, SiteConfig site,
        OperationalLimits limits, Vec3 start, Func<Vec3, string?>? obstacleAt = null)
    {
        var issues = new List<RouteIssue>();
        if (waypoints.Count == 0) { issues.Add(new(RouteIssueLevel.Error, -1, false, "the route has no waypoints")); return issues; }
        var fence = site.Geofence;
        double margin = limits.GeofenceMargin;

        for (int i = 0; i < waypoints.Count; i++)
        {
            var w = waypoints[i];
            var p = Pos(w);
            var e = fence.Evaluate(p);
            string at = $"WP{i + 1}";
            if (e.KeepInMargin < 0) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is outside the operating area"));
            else if (e.KeepInMargin < margin) issues.Add(new(RouteIssueLevel.Warning, i, false, $"{at} is {e.KeepInMargin:F0} m from the edge of the area (the drone keeps {margin:F0} m)"));
            if (e.CeilingMargin < 0) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is above the {fence.MaxAltitudeAgl:F0} m ceiling"));
            if (e.ViolatedNoFlyZone is string z) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is inside no-fly zone '{z}'"));
            else if (e.NoFlyMargin < margin) issues.Add(new(RouteIssueLevel.Warning, i, false, $"{at} is {e.NoFlyMargin:F0} m from a no-fly zone (the drone keeps {margin:F0} m)"));
            double dp = (p.Horizontal - site.PilotPosition.Horizontal).Length;
            if (dp > limits.MaxDistanceFromPilot) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is {dp:F0} m from the pilot (VLOS limit {limits.MaxDistanceFromPilot:F0} m)"));
            if (w.SpeedMps > limits.MaxHorizontalSpeed) issues.Add(new(RouteIssueLevel.Warning, i, true, $"leg to {at}: {w.SpeedMps:F0} m/s will be capped to {limits.MaxHorizontalSpeed:F0} m/s"));
            if (obstacleAt?.Invoke(p) is string ob) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is inside or too close to {ob}"));
            if (w.LookAt is string id && targets?.Any(t => t.Id == id) != true) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} looks at an unknown target '{id}'"));
        }

        var from = start;
        for (int i = 0; i < waypoints.Count; i++)
        {
            var to = Pos(waypoints[i]);
            string leg = i == 0 ? "the leg to WP1" : $"leg WP{i}-WP{i + 1}";
            int n = System.Math.Max(1, (int)System.Math.Ceiling((to - from).Length / SampleM));
            bool fenceIssue = false, obstacleIssue = false;
            for (int k = 1; k < n; k++)
            {
                var p = Vec3.Lerp(from, to, (double)k / n);
                var e = fence.Evaluate(p);
                if (!fenceIssue && (e.ViolatedNoFlyZone is not null || e.KeepInMargin < 0 || e.CeilingMargin < 0))
                {
                    fenceIssue = true;
                    string why = e.ViolatedNoFlyZone is string z ? $"crosses no-fly zone '{z}'" : e.CeilingMargin < 0 ? "goes above the ceiling" : "leaves the operating area";
                    issues.Add(new(i == 0 ? RouteIssueLevel.Warning : RouteIssueLevel.Error, i, true, $"{leg} {why}"));
                }
                if (!obstacleIssue && obstacleAt?.Invoke(p) is string ob)
                {
                    obstacleIssue = true;
                    issues.Add(new(RouteIssueLevel.Error, i, true, $"{leg} passes too close to {ob}"));
                }
            }
            from = to;
        }
        return issues;
    }

    /// <summary>Length, flight time (legs, holds, climbs, a few seconds per turn) and battery share for an endurance in seconds.</summary>
    public static RouteEstimate Estimate(IReadOnlyList<Waypoint> waypoints, OperationalLimits limits, Vec3 start, PlanEndAction end = PlanEndAction.Hold, double enduranceS = 1500)
    {
        double dist = 0, time = 0, maxH = 0;
        var from = start;
        foreach (var w in waypoints)
        {
            var to = Pos(w);
            double h = (to - from).HorizontalLength, v = to.Z - from.Z;
            double speed = System.Math.Min(w.SpeedMps, limits.MaxHorizontalSpeed);
            double tv = v < 0 ? -v / limits.MaxClimbRate : v / limits.MaxDescentRate;
            time += System.Math.Max(h / System.Math.Max(speed, 0.1), tv) + 3 + w.HoldS;
            dist += System.Math.Sqrt(h * h + v * v);
            maxH = System.Math.Max(maxH, w.HeightM);
            from = to;
        }
        if (end == PlanEndAction.ReturnHome && waypoints.Count > 0)
        {
            double back = from.HorizontalLength;
            dist += back;
            time += back / limits.ReturnSpeed + System.Math.Max(-from.Z, 0) / limits.MaxDescentRate + 10;
        }
        else if (end == PlanEndAction.Land) time += System.Math.Max(-from.Z, 0) / limits.MaxDescentRate + 8;
        return new RouteEstimate(dist, time, time / enduranceS, maxH);
    }

    public static Vec3 Pos(Waypoint w) => new(w.North, w.East, -w.HeightM);
}
