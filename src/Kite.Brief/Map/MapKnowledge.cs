using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Vehicle;
using Kite.Simulation;

namespace Kite.Brief.Map;

/// <summary>
/// A place the planner can refer to by id: an open-air place, or a labelled building (with its footprint and height).
/// Positions are metres north/east of the home pad.
/// </summary>
public sealed record MapPlace(string Id, string Name, string Kind, Vec2 At, double RadiusM, double HeightM, string? Note, string[] Aliases, Polygon2? Footprint = null)
{
    public bool IsBuilding => Footprint is not null && HeightM > 0;
    /// <summary>Height the camera aims at when filming the place: high on a building, low on open ground.</summary>
    public double AimHeightM => HeightM > 0 ? HeightM * (IsBuilding ? 0.8 : 0.6) : 1.5;
}

public sealed record MapRoad(string Id, string Name, Vec2[] Points, bool Closed, double WidthM, string[] Aliases)
{
    public double LengthM
    {
        get
        {
            double l = 0;
            for (int i = 1; i < Points.Length; i++) l += (Points[i] - Points[i - 1]).Length;
            if (Closed && Points.Length > 2) l += (Points[0] - Points[^1]).Length;
            return l;
        }
    }
}

/// <summary>
/// A participant of the shoot, as the production briefed it before the flight: the route they were asked to take and
/// roughly how fast (<paramref name="RoadId"/>: the named road that route follows, if any). Where they are now is not
/// known before the flight: in flight the tracker finds them. Passers-by are not on the map at all: nobody knows about
/// them in advance, and the drone keeps its distance from the people it sees who are not the subject.
/// </summary>
public sealed record MapSubject(string Id, string Name, string Kind, bool Involved, Vec2[] Route, bool RouteClosed, double SpeedMps, string? RoadId = null)
{
    public double RouteLengthM
    {
        get
        {
            double l = 0;
            for (int i = 1; i < Route.Length; i++) l += (Route[i] - Route[i - 1]).Length;
            if (RouteClosed && Route.Length > 2) l += (Route[0] - Route[^1]).Length;
            return l;
        }
    }

    /// <summary>The point of the subject's route nearest <paramref name="p"/> (where the subject may well be met).</summary>
    public Vec2 NearestOnRoute(Vec2 p)
    {
        if (Route.Length == 0) return p;
        Vec2 best = Route[0];
        int n = RouteClosed ? Route.Length : Route.Length - 1;
        for (int i = 0; i < n; i++)
        {
            var a = Route[i];
            var b = Route[(i + 1) % Route.Length];
            var d = b - a;
            double t = d.LengthSquared > 1e-9 ? System.Math.Clamp(Vec2.Dot(p - a, d) / d.LengthSquared, 0, 1) : 0;
            var q = a + d * t;
            if ((q - p).Length < (best - p).Length) best = q;
        }
        return best;
    }

    /// <summary>The farthest the subject can be from <paramref name="p"/> along its route.</summary>
    public double FarthestFrom(Vec2 p) => Route.Length == 0 ? 0 : Route.Max(q => (q - p).Length);
}

public sealed record MapZone(string Name, Vec2 Centre, double RadiusM, bool Circle, double FloorM, double CeilingM);

/// <summary>
/// What the planning model knows about the map: the places, buildings, roads and subjects it may name, the no-fly zones,
/// the operating area and the limits. Built from the scene (in the field: from the site survey and the drone's memory);
/// <see cref="Describe"/> turns it into the compact text the model reads.
/// </summary>
public sealed class MapKnowledge
{
    public required string Title { get; init; }
    public Vec2 Pilot { get; init; }
    public Polygon2? KeepIn { get; init; }
    public double CeilingM { get; init; }
    public double MaxDistanceFromPilotM { get; init; }
    public double MaxSpeedMps { get; init; }
    public string? CategoryNote { get; init; }
    public List<MapPlace> Places { get; } = new();
    public List<MapRoad> Roads { get; } = new();
    public List<MapSubject> Subjects { get; } = new();
    public List<MapZone> Zones { get; } = new();
    /// <summary>Land-use names (residential, commercial, recreational) for the Open A3 150 m rule.</summary>
    public List<string> LandUse { get; } = new();
    /// <summary>
    /// Height at which the drone can cross the whole map safely (m): above every obstacle that is not inside a full-height
    /// no-fly zone (those it avoids sideways), and above every height-limited zone with the drone's margin.
    /// </summary>
    public double TransitHeightM { get; init; } = 30;

    public static MapKnowledge FromScene(WorldScene scene, SiteConfig site, OperationalLimits limits)
    {
        double ceiling = System.Math.Min(site.Geofence.MaxAltitudeAgl, limits.MaxAltitudeAgl) - limits.CeilingMargin;
        bool InFullZone(Vec2 p) => site.Geofence.NoFlyZones.Any(z => double.IsPositiveInfinity(z.CeilingAgl) && z.HorizontalClearance(p) < 0);
        double tallest = scene.Obstacles.Where(o => !InFullZone(o.CentreNE)).Select(o => o.Height).DefaultIfEmpty(0).Max();
        double bands = site.Geofence.NoFlyZones.Where(z => !double.IsPositiveInfinity(z.CeilingAgl)).Select(z => z.CeilingAgl + limits.GeofenceMargin + 3).DefaultIfEmpty(0).Max();
        double transit = System.Math.Clamp(System.Math.Max(tallest + 8, bands), 20, ceiling);
        var m = new MapKnowledge
        {
            TransitHeightM = transit,
            Title = scene.Title,
            Pilot = site.PilotPosition.Horizontal,
            KeepIn = site.Geofence.KeepIn,
            CeilingM = ceiling,
            MaxDistanceFromPilotM = limits.MaxDistanceFromPilot,
            MaxSpeedMps = limits.MaxHorizontalSpeed,
            CategoryNote = scene.CategoryNote,
        };
        var ids = new HashSet<string>();
        string Id(string name)
        {
            string b = Slug(name);
            string id = b;
            for (int k = 2; !ids.Add(id); k++) id = $"{b}-{k}";
            return id;
        }

        foreach (var p in scene.Places)
            m.Places.Add(new MapPlace(Id(p.Name), p.Name, p.Kind, p.At, p.RadiusM, p.HeightM, p.Note, p.Aliases ?? []));
        foreach (var o in scene.Obstacles.Where(o => o.Label is not null))
        {
            var fp = new Polygon2 { Vertices = o.Footprint() };
            double r = fp.Vertices.Max(v => (v - o.CentreNE).Length);
            string name = CleanName(o.Label!);
            string[] aliases = [o.Label!, .. scene.Aliases.GetValueOrDefault(o.Label!) ?? scene.Aliases.GetValueOrDefault(name) ?? []];
            m.Places.Add(new MapPlace(Id(name), name, o.Kind == ObstacleKind.Tree ? "tree" : "building", o.CentreNE, r, o.Height,
                o.Label != name ? o.Label : null, aliases, fp));
        }
        foreach (var r in scene.Roads.Where(r => r.Name is not null))
        {
            // a road can be drawn in pieces with the same name: keep each piece
            m.Roads.Add(new MapRoad(Id(r.Name!), r.Name!, r.Points, r.Closed, r.WidthM, scene.Aliases.GetValueOrDefault(r.Name!) ?? []));
        }
        // the participants, from the production's brief (passers-by are not known in advance)
        foreach (var s in scene.Subjects)
        {
            if (!s.Involved || s.Brief is not { } b) continue;
            var road = m.Roads.FirstOrDefault(r => r.Closed == b.Closed && SameLine(r.Points, b.Route));
            m.Subjects.Add(new MapSubject(s.Id, s.DisplayName, s.Kind.ToString().ToLowerInvariant(), true, b.Route, b.Closed, System.Math.Round(b.SpeedMps, 1), road?.Id));
        }
        foreach (var z in site.Geofence.NoFlyZones)
        {
            if (z.Polygon is { } poly)
            {
                var c = new Vec2(poly.Vertices.Average(v => v.X), poly.Vertices.Average(v => v.Y));
                m.Zones.Add(new MapZone(z.Name, c, poly.Vertices.Max(v => (v - c).Length), false, z.FloorAgl, z.CeilingAgl));
            }
            else m.Zones.Add(new MapZone(z.Name, z.Centre, z.Radius, true, z.FloorAgl, z.CeilingAgl));
        }
        foreach (var g in scene.LandUse.GroupBy(l => (l.Kind, l.Name)).Select(g => g.Key))
        {
            string entry = $"{CleanName(g.Name)} ({g.Kind.ToString().ToLowerInvariant()})";
            if (!m.LandUse.Contains(entry)) m.LandUse.Add(entry);
        }
        return m;
    }

    /// <summary>Two polylines trace the same line (every point of each within 3 m of the other's points).</summary>
    private static bool SameLine(Vec2[] a, Vec2[] b) =>
        a.Length > 0 && b.Length > 0 && a.All(p => b.Min(q => (q - p).Length) < 3) && b.All(p => a.Min(q => (q - p).Length) < 3);

    /// <summary>"Torre Generali (Hadid) 177 m" becomes "Torre Generali".</summary>
    public static string CleanName(string label)
    {
        string s = Regex.Replace(label, @"\s*\([^)]*\)", "");
        s = Regex.Replace(s, @"\s+\d+(\.\d+)?\s*m$", "");
        s = Regex.Replace(s, @"\s+-\s+.*$", "");
        return s.Trim();
    }

    public static string Slug(string name)
    {
        var sb = new StringBuilder();
        foreach (char ch in name.Normalize(NormalizationForm.FormD).ToLowerInvariant())
        {
            if (CharUnicodeInfo.GetUnicodeCategory(ch) == UnicodeCategory.NonSpacingMark) continue;
            if (char.IsAsciiLetterOrDigit(ch)) sb.Append(ch);
            else if (sb.Length > 0 && sb[^1] != '-') sb.Append('-');
        }
        return sb.ToString().Trim('-');
    }

    private static bool Matches(string key, string id, string name, IEnumerable<string> aliases) =>
        string.Equals(key, id, StringComparison.OrdinalIgnoreCase) || string.Equals(key, name, StringComparison.OrdinalIgnoreCase)
        || Slug(key) == id || aliases.Any(a => string.Equals(key, a, StringComparison.OrdinalIgnoreCase) || Slug(a) == Slug(key));

    public MapPlace? FindPlace(string? key) => key is null ? null : Places.FirstOrDefault(p => Matches(key, p.Id, p.Name, p.Aliases));
    public MapRoad? FindRoad(string? key) => key is null ? null : Roads.FirstOrDefault(r => Matches(key, r.Id, r.Name, r.Aliases));
    public MapSubject? FindSubject(string? key) => key is null ? null : Subjects.FirstOrDefault(s => Matches(key, s.Id, s.Name, []));

    /// <summary>The closest ids to an unknown name (for "did you mean").</summary>
    public IEnumerable<string> Suggest(string key, int n = 4)
    {
        string k = Slug(key);
        return Places.Select(p => p.Id).Concat(Roads.Select(r => r.Id)).Concat(Subjects.Select(s => s.Id)).Distinct()
            .OrderBy(id => Distance(k, id) - (id.Contains(k) || k.Contains(id) ? 5 : 0)).Take(n);
    }

    private static int Distance(string a, string b)
    {
        var d = new int[a.Length + 1, b.Length + 1];
        for (int i = 0; i <= a.Length; i++) d[i, 0] = i;
        for (int j = 0; j <= b.Length; j++) d[0, j] = j;
        for (int i = 1; i <= a.Length; i++)
            for (int j = 1; j <= b.Length; j++)
                d[i, j] = System.Math.Min(System.Math.Min(d[i - 1, j] + 1, d[i, j - 1] + 1), d[i - 1, j - 1] + (a[i - 1] == b[j - 1] ? 0 : 1));
        return d[a.Length, b.Length];
    }

    public bool InArea(Vec2 p) => KeepIn is null || KeepIn.Contains(p);

    private static string F(double v) => v.ToString("0", CultureInfo.InvariantCulture);
    private static string Pos(Vec2 p) => $"N {F(p.X)} E {F(p.Y)}";

    /// <summary>The map as the model reads it: compact, one line per item, ids first.</summary>
    public string Describe()
    {
        var sb = new StringBuilder();
        sb.AppendLine($"MAP: {Title}. Positions are metres north (N) and east (E) of the home pad (N 0 E 0). Heights are metres above the ground.");
        if (KeepIn is { } k)
            sb.AppendLine($"Operating area: N {F(k.Vertices.Min(v => v.X))}..{F(k.Vertices.Max(v => v.X))}, E {F(k.Vertices.Min(v => v.Y))}..{F(k.Vertices.Max(v => v.Y))} (stay inside).");
        sb.AppendLine($"Pilot stands at {Pos(Pilot)}; stay within {F(MaxDistanceFromPilotM)} m of the pilot. Fly between 5 and {F(CeilingM)} m. Top speed {F(MaxSpeedMps)} m/s.");
        sb.AppendLine();
        sb.AppendLine("PLACES (id: name, kind, position, radius, height):");
        foreach (var p in Places)
        {
            string h = p.HeightM > 0 ? $", {F(p.HeightM)} m tall" : "";
            string where = InArea(p.At) ? "" : ", OUTSIDE the operating area";
            string note = p.Note is null ? "" : $" - {p.Note}";
            var other = p.Aliases.Where(a => !string.Equals(a, p.Name, StringComparison.OrdinalIgnoreCase) && a != p.Note).ToList();
            string aka = other.Count > 0 ? $" (also: {string.Join(", ", other)})" : "";
            sb.AppendLine($"- {p.Id}: {p.Name}{aka}, {p.Kind}, {Pos(p.At)}, r {F(System.Math.Max(1, p.RadiusM))} m{h}{where}{note}");
        }
        if (Roads.Count > 0)
        {
            sb.AppendLine();
            sb.AppendLine("ROADS AND PATHS (id: name, start -> end, length):");
            foreach (var r in Roads)
            {
                // start, a point half way (only when the road bends) and the end; a loop goes back to its start
                var mid = r.Points[r.Points.Length / 2];
                string path = r.Closed ? $"loop through {Pos(r.Points[0])} and {Pos(mid)}"
                    : r.Points.Length > 2 ? $"{Pos(r.Points[0])} -> {Pos(mid)} -> {Pos(r.Points[^1])}" : $"{Pos(r.Points[0])} -> {Pos(r.Points[^1])}";
                string aka = r.Aliases.Length > 0 ? $" (also: {string.Join(", ", r.Aliases)})" : "";
                sb.AppendLine($"- {r.Id}: {r.Name}{aka}, {path}, {F(r.LengthM)} m");
            }
        }
        if (Subjects.Count > 0)
        {
            sb.AppendLine();
            sb.AppendLine("SUBJECTS (part of the shoot, may be filmed; id: name, kind, the route they were asked to take). Where they are now is not known: in flight the drone finds them.");
            foreach (var s in Subjects)
            {
                string route = s.RoadId is string rid ? $"on {rid}"
                    : s.RouteClosed ? $"laps a {F(s.RouteLengthM)} m loop through {Pos(s.Route[0])} and {Pos(s.Route[s.Route.Length / 2])}"
                    : $"goes {Pos(s.Route[0])} -> {Pos(s.Route[^1])}";
                sb.AppendLine($"- {s.Id}: {s.Name}, {s.Kind}, {route}, about {s.SpeedMps.ToString("0.#", CultureInfo.InvariantCulture)} m/s");
            }
        }
        sb.AppendLine("Anyone else (passers-by) is never filmed: the drone keeps 30 m from people it sees who are not the subject.");
        if (Zones.Count > 0)
        {
            sb.AppendLine();
            sb.AppendLine("NO-FLY ZONES (never enter; the drone refuses):");
            foreach (var z in Zones)
            {
                string band = double.IsPositiveInfinity(z.CeilingM) ? "all heights" : $"below {F(z.CeilingM)} m";
                sb.AppendLine($"- {z.Name}: around {Pos(z.Centre)}, radius about {F(z.RadiusM)} m, {band}");
            }
        }
        if (LandUse.Count > 0)
        {
            sb.AppendLine();
            sb.AppendLine("BUILT-UP AND RECREATIONAL AREAS (Open category A3 keeps 150 m from them): " + string.Join(", ", LandUse.Distinct().Take(12)) + (LandUse.Count > 12 ? ", ..." : ""));
        }
        if (CategoryNote is not null) sb.AppendLine("NOTE: " + CategoryNote);
        return sb.ToString();
    }
}
