using Kite.Core;
using Kite.Core.Geo;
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
    /// <param name="landUse">Residential, commercial, industrial and recreational areas on the map: with
    /// <paramref name="category"/> Open A3 the flown path must stay 150 m from them (UAS.OPEN.040(2)).</param>
    public static List<RouteIssue> Check(IReadOnlyList<Waypoint> waypoints, IReadOnlyList<RecordTarget>? targets, SiteConfig site,
        OperationalLimits limits, Vec3 start, Func<Vec3, string?>? obstacleAt = null,
        IReadOnlyList<LandUseArea>? landUse = null, OperatingCategory category = OperatingCategory.OpenA3)
    {
        var issues = new List<RouteIssue>();
        if (waypoints.Count == 0) { issues.Add(new(RouteIssueLevel.Error, -1, false, "the route has no waypoints")); return issues; }
        var fence = site.Geofence;
        double margin = limits.GeofenceMargin;
        double top = limits.AtSite(site).EffectiveCeilingAgl;

        for (int i = 0; i < waypoints.Count; i++)
        {
            var w = waypoints[i];
            var p = Pos(w);
            var e = fence.Evaluate(p);
            string at = $"WP{i + 1}";
            if (e.KeepInMargin < 0) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is outside the operating area"));
            else if (e.KeepInMargin < margin) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is {e.KeepInMargin:F0} m from the edge of the area: the drone keeps {margin:F0} m, so it cannot reach it (move it inwards)"));
            if (w.HeightM > top)
                issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} exceeds the usable ceiling after the altitude margin"));
            if (w.HeightM < limits.MinShotAltitudeAgl)
                issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is below the shot floor"));
            if (e.ViolatedNoFlyZone is string z) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is inside no-fly zone '{z}'"));
            else if (e.NoFlyMargin < margin) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is {e.NoFlyMargin:F0} m from a no-fly zone: the drone keeps {margin:F0} m, so it cannot reach it (move it away)"));
            double dp = (p.Horizontal - site.PilotPosition.Horizontal).Length;
            if (dp > limits.MaxDistanceFromPilot) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is {dp:F0} m from the pilot (VLOS limit {limits.MaxDistanceFromPilot:F0} m)"));
            if (w.SpeedMps > limits.MaxHorizontalSpeed) issues.Add(new(RouteIssueLevel.Warning, i, true, $"leg to {at}: {w.SpeedMps:F0} m/s will be capped to {limits.MaxHorizontalSpeed:F0} m/s"));
            if (obstacleAt?.Invoke(p) is string ob) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} is inside or too close to {ob}"));
            if (w.LookAt is string id && targets?.Any(t => t.Id == id) != true) issues.Add(new(RouteIssueLevel.Error, i, false, $"{at} looks at an unknown target '{id}'"));
        }

        // people being filmed must be involved persons who were briefed and agreed (UAS.OPEN.050); a vehicle has people in it
        foreach (var t in targets ?? [])
        {
            if (t.SubjectId is null || t.Briefed) continue;
            int first = waypoints.ToList().FindIndex(w => w.LookAt == t.Id);
            if (first < 0) continue;
            issues.Add(new(RouteIssueLevel.Error, first, false,
                $"'{t.Name ?? t.Id}' is filmed from WP{first + 1}: confirm they are briefed and agreed to take part (involved person, UAS.OPEN.050)"));
        }

        // the legs as they will be flown: straight lines joined by curves, each curve tightened (or turned into a stop)
        // where it would pass closer to an obstacle, a no-fly zone or the edge of the area than the waypoint itself
        var fitted = FitCorners(waypoints, site, limits, start, obstacleAt, out var notes);
        foreach (var (i, r, why) in notes)
            issues.Add(new(RouteIssueLevel.Warning, i, false, r > 0
                ? $"WP{i + 1}: curve tightened to {r:F0} m to keep clear of {why} (slower turn)"
                : $"WP{i + 1}: no room to curve past {why}: the drone stops here, then turns"));
        var path = RoutePath.Build(start, fitted, limits);
        var fenceLegs = new HashSet<int>();
        var obstacleLegs = new HashSet<int>();
        foreach (var (p, i, _) in path.Samples(SampleM))
        {
            string leg = i == 0 ? "the leg to WP1" : $"leg WP{i}-WP{i + 1}";
            var e = fence.Evaluate(p);
            if (!fenceLegs.Contains(i) && (e.ViolatedNoFlyZone is not null || e.KeepInMargin < 0 || e.CeilingMargin < 0))
            {
                fenceLegs.Add(i);
                string why = e.ViolatedNoFlyZone is string z ? $"crosses no-fly zone '{z}'" : e.CeilingMargin < 0 ? "goes above the ceiling" : "leaves the operating area";
                issues.Add(new(RouteIssueLevel.Error, i, true, $"{leg} {why}"));
            }
            if (!obstacleLegs.Contains(i) && obstacleAt?.Invoke(p) is string ob)
            {
                obstacleLegs.Add(i);
                issues.Add(new(RouteIssueLevel.Error, i, true, $"{leg} passes too close to {ob}"));
            }
        }
        if (category == OperatingCategory.OpenA3 && landUse is { Count: > 0 }) CheckA3Distance(path, landUse, issues);

        // over a zone that only applies below a height, the drone keeps its margin above that height too: lower than that
        // it is pushed sideways out of the zone's footprint, and the route stalls
        var low = new HashSet<int>();
        foreach (var (p, i, _) in path.Samples(SampleM))
        {
            if (low.Contains(i) || HeightNeededOver(p.Horizontal, fence, margin) is not (double need, string zone) || -p.Z >= need - 0.5) continue;
            low.Add(i);
            issues.Add(new(RouteIssueLevel.Error, i, true, $"{(i == 0 ? "the leg to WP1" : $"leg WP{i}-WP{i + 1}")} passes over '{zone}' at {-p.Z:0} m: fly at {need:0} m or more there (the zone ends at {need - margin - ClearanceAboveZoneM:0} m and the drone keeps {margin:0} m above it), or go round"));
        }
        return issues;
    }

    /// <summary>
    /// Open A3: the flown path (take-off point included) must stay <see cref="LandUseArea.A3DistanceM"/> horizontally from
    /// residential, commercial, industrial and recreational areas. One error per area that is too close (the closest
    /// three, then a count), on the leg that comes closest.
    /// </summary>
    private static void CheckA3Distance(RoutePath path, IReadOnlyList<LandUseArea> areas, List<RouteIssue> issues)
    {
        const double d0 = LandUseArea.A3DistanceM;
        var pts = path.Samples(SampleM).Select(q => (P: q.Point.Horizontal, q.Leg)).Prepend((P: path.Start.Horizontal, Leg: 0)).ToList();
        double minN = pts.Min(q => q.P.X) - d0, maxN = pts.Max(q => q.P.X) + d0, minE = pts.Min(q => q.P.Y) - d0, maxE = pts.Max(q => q.P.Y) + d0;
        var close = new List<(LandUseArea Area, double D, int Leg)>();
        foreach (var a in areas)
        {
            var v = a.Area.Vertices;
            if (v.Length == 0 || v.Max(p => p.X) < minN || v.Min(p => p.X) > maxN || v.Max(p => p.Y) < minE || v.Min(p => p.Y) > maxE) continue;
            double best = double.PositiveInfinity; int leg = 0;
            foreach (var (p, l) in pts)
            {
                double d = a.DistanceTo(p);
                if (d < best) { best = d; leg = l; }
            }
            if (best < d0) close.Add((a, best, leg));
        }
        if (close.Count == 0) return;
        // the same name can cover several pieces (a park made of convex parts): report each name once
        var byName = close.GroupBy(c => c.Area.Name).Select(g => g.MinBy(c => c.D)).OrderBy(c => c.D).ToList();
        foreach (var (a, d, leg) in byName.Take(3))
            issues.Add(new(RouteIssueLevel.Error, leg, true,
                $"Open A3: the route comes {(d < 0.5 ? "over" : $"{d:F0} m from")} {a.Kind.ToString().ToLowerInvariant()} area '{a.Name}' (A3 keeps 150 m). Plan it elsewhere, or fly it as Specific category with an authorisation"));
        if (byName.Count > 3)
            issues.Add(new(RouteIssueLevel.Error, -1, false, $"Open A3: {byName.Count - 3} more residential, commercial or recreational areas within 150 m"));
    }

    /// <summary>Extra height above a zone's ceiling plus the margin, for the altitude the drone wanders by (m).</summary>
    public const double ClearanceAboveZoneM = 3;

    /// <summary>
    /// The height needed to pass over the height-limited zones at a point (their ceiling + margin + a little), and the
    /// zone that needs most; null when no height-limited zone is there.
    /// </summary>
    public static (double Need, string Zone)? HeightNeededOver(Kite.Core.Math.Vec2 p, Kite.Core.Geo.Geofence fence, double margin)
    {
        (double, string)? best = null;
        foreach (var z in fence.NoFlyZones)
        {
            if (double.IsPositiveInfinity(z.CeilingAgl) || z.HorizontalClearance(p) >= margin + 2) continue;
            double need = z.CeilingAgl + margin + ClearanceAboveZoneM;
            if (best is null || need > best.Value.Item1) best = (need, z.Name);
        }
        return best;
    }

    /// <summary>
    /// Raises waypoints so that every stretch of the flown path over a height-limited zone (a low roof, a building
    /// protected below some height) is at least <see cref="HeightNeededOver"/>. Both ends of such a leg are raised; never
    /// above the ceiling. Returns the waypoints and, in <paramref name="notes"/>, each raise.
    /// </summary>
    public static Waypoint[] ClearHeightBands(IReadOnlyList<Waypoint> waypoints, SiteConfig site, OperationalLimits limits, Vec3 start, out List<string> notes)
    {
        var w = waypoints.ToArray();
        notes = new();
        double top = System.Math.Min(site.Geofence.MaxAltitudeAgl, limits.MaxAltitudeAgl) - limits.CeilingMargin;
        for (int pass = 0; pass < 6; pass++)
        {
            bool changed = false;
            var path = RoutePath.Build(start, w, limits);
            foreach (var (p, i, _) in path.Samples(SampleM))
            {
                if (HeightNeededOver(p.Horizontal, site.Geofence, limits.GeofenceMargin) is not (double need, string zone) || -p.Z >= need - 0.5) continue;
                need = System.Math.Min(need, top);
                foreach (int k in new[] { i - 1, i })
                {
                    if (k < 0 || k >= w.Length || w[k].HeightM >= need) continue;
                    notes.Add($"WP{k + 1} raised from {w[k].HeightM:0} to {need:0} m to pass over '{zone}'");
                    w[k] = w[k] with { HeightM = need };
                    changed = true;
                }
            }
            if (!changed) break;
        }
        return w;
    }

    /// <summary>
    /// Fits the curve at each fly-by waypoint to the map: a curve that would pass closer to an obstacle, a no-fly zone or the
    /// edge of the operating area than the waypoint itself is tightened step by step, down to a stop at the waypoint.
    /// Returns the waypoints with <see cref="Waypoint.TurnRadiusM"/> set where a curve was tightened (what to fly), and
    /// in <paramref name="notes"/> each tightened waypoint, its new radius (0 = stop) and what it keeps clear of.
    /// </summary>
    public static Waypoint[] FitCorners(IReadOnlyList<Waypoint> waypoints, SiteConfig site, OperationalLimits limits, Vec3 start,
        Func<Vec3, string?>? obstacleAt, out List<(int Waypoint, double RadiusM, string Reason)> notes)
    {
        var w = waypoints.ToArray();
        notes = new();
        var fence = site.Geofence;
        double margin = limits.GeofenceMargin;
        var reasons = new Dictionary<int, string>();
        for (int iter = 0; iter < 40; iter++)
        {
            var path = RoutePath.Build(start, w, limits);
            bool changed = false;
            for (int i = 0; i < w.Length && !changed; i++)
            {
                if (path.Radius[i] <= 0) continue;
                var c = fence.Evaluate(Pos(w[i]));
                double keepIn = System.Math.Min(margin, c.KeepInMargin) - 0.5, noFly = System.Math.Min(margin, c.NoFlyMargin) - 0.5;
                var (from, to) = path.Turn[i];
                foreach (var (p, _, _) in path.Samples(1.0, from, to))
                {
                    var e = fence.Evaluate(p);
                    string? why = obstacleAt?.Invoke(p)
                        ?? (e.ViolatedNoFlyZone is string z ? $"no-fly zone '{z}'" : null)
                        ?? (e.NoFlyMargin < noFly ? "a no-fly zone" : null)
                        ?? (e.KeepInMargin < keepIn ? "the edge of the operating area" : null)
                        ?? (e.CeilingMargin < 0 ? "the ceiling" : null);
                    if (why is null) continue;
                    double r = path.Radius[i] * 0.75;
                    w[i] = w[i] with { TurnRadiusM = r < RoutePath.MinRadiusM ? 0 : r };
                    reasons[i] = why;
                    changed = true;
                    break;
                }
            }
            if (!changed) break;
        }
        var final = RoutePath.Build(start, w, limits);
        foreach (var (i, why) in reasons.OrderBy(k => k.Key)) notes.Add((i, final.Stop[i] ? 0 : final.Radius[i], why));
        return w;
    }

    /// <summary>The fitted waypoints only (see <see cref="FitCorners(IReadOnlyList{Waypoint}, SiteConfig, OperationalLimits, Vec3, Func{Vec3, string?}?, out List{ValueTuple{int, double, string}})"/>).</summary>
    public static Waypoint[] FitCorners(IReadOnlyList<Waypoint> waypoints, SiteConfig site, OperationalLimits limits, Vec3 start, Func<Vec3, string?>? obstacleAt)
        => FitCorners(waypoints, site, limits, start, obstacleAt, out _);

    /// <summary>Length, flight time (the flown path with its speed profile, holds, a moment to settle at each stop) and battery share for an endurance in seconds.</summary>
    public static RouteEstimate Estimate(IReadOnlyList<Waypoint> waypoints, OperationalLimits limits, Vec3 start, PlanEndAction end = PlanEndAction.Hold, double enduranceS = 1500)
    {
        var path = RoutePath.Build(start, waypoints, limits);
        double dist = path.Length, time = path.FlightTime(), maxH = 0;
        var from = start;
        for (int i = 0; i < waypoints.Count; i++)
        {
            var w = waypoints[i];
            time += w.HoldS + (path.Stop[i] ? 1.5 : 0);
            maxH = System.Math.Max(maxH, w.HeightM);
            from = Pos(w);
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
