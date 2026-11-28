using Kite.Core.Math;

namespace Kite.Core.Geo;

/// <summary>Simple polygon in the horizontal plane (X = north, Y = east). Vertices in order, closed implicitly.</summary>
public sealed record Polygon2
{
    public required Vec2[] Vertices { get; init; }

    public static Polygon2 Rectangle(double north0, double east0, double north1, double east1) => new()
    {
        Vertices =
        [
            new Vec2(System.Math.Min(north0, north1), System.Math.Min(east0, east1)),
            new Vec2(System.Math.Max(north0, north1), System.Math.Min(east0, east1)),
            new Vec2(System.Math.Max(north0, north1), System.Math.Max(east0, east1)),
            new Vec2(System.Math.Min(north0, north1), System.Math.Max(east0, east1)),
        ],
    };

    /// <summary>Regular polygon approximating a circle.</summary>
    public static Polygon2 Circle(Vec2 centre, double radius, int segments = 32)
    {
        var v = new Vec2[segments];
        for (int i = 0; i < segments; i++)
        {
            double a = MathUtil.TwoPi * i / segments;
            v[i] = centre + new Vec2(System.Math.Cos(a), System.Math.Sin(a)) * radius;
        }
        return new Polygon2 { Vertices = v };
    }

    public bool IsValid => Vertices is { Length: >= 3 } && Vertices.All(p => p.IsFinite);

    /// <summary>Even-odd ray casting point-in-polygon test.</summary>
    public bool Contains(Vec2 p)
    {
        bool inside = false;
        var v = Vertices;
        for (int i = 0, j = v.Length - 1; i < v.Length; j = i++)
        {
            if ((v[i].Y > p.Y) != (v[j].Y > p.Y))
            {
                double xCross = v[j].X + (p.Y - v[j].Y) * (v[i].X - v[j].X) / (v[i].Y - v[j].Y);
                if (p.X < xCross) inside = !inside;
            }
        }
        return inside;
    }

    /// <summary>Closest point on the polygon boundary to <paramref name="p"/> and its distance.</summary>
    public Vec2 ClosestPointOnBoundary(Vec2 p, out double distance)
    {
        var v = Vertices;
        double best = double.PositiveInfinity;
        Vec2 bestPoint = v[0];
        for (int i = 0, j = v.Length - 1; i < v.Length; j = i++)
        {
            var c = ClosestPointOnSegment(v[j], v[i], p);
            double d = (c - p).LengthSquared;
            if (d < best) { best = d; bestPoint = c; }
        }
        distance = System.Math.Sqrt(best);
        return bestPoint;
    }

    /// <summary>Signed distance to the boundary: positive inside, negative outside.</summary>
    public double SignedDistance(Vec2 p)
    {
        ClosestPointOnBoundary(p, out double d);
        return Contains(p) ? d : -d;
    }

    /// <summary>Signed area (positive when vertices are counter-clockwise in the X-Y plane).</summary>
    public double SignedArea
    {
        get
        {
            double a = 0;
            var v = Vertices;
            for (int i = 0, j = v.Length - 1; i < v.Length; j = i++) a += Vec2.Cross(v[j], v[i]);
            return 0.5 * a;
        }
    }

    public Vec2 Centroid
    {
        get
        {
            double sx = 0, sy = 0;
            foreach (var p in Vertices) { sx += p.X; sy += p.Y; }
            return new Vec2(sx / Vertices.Length, sy / Vertices.Length);
        }
    }

    public static Vec2 ClosestPointOnSegment(Vec2 a, Vec2 b, Vec2 p)
    {
        var ab = b - a;
        double l2 = ab.LengthSquared;
        if (l2 < 1e-18) return a;
        double t = MathUtil.Clamp(Vec2.Dot(p - a, ab) / l2, 0, 1);
        return a + ab * t;
    }

    /// <summary>
    /// First intersection parameter t in [0,1] of segment p0-&gt;p1 with the polygon boundary, or null if none.
    /// </summary>
    public double? FirstBoundaryCrossing(Vec2 p0, Vec2 p1)
    {
        double? best = null;
        var v = Vertices;
        var r = p1 - p0;
        for (int i = 0, j = v.Length - 1; i < v.Length; j = i++)
        {
            var q = v[j];
            var s = v[i] - v[j];
            double denom = Vec2.Cross(r, s);
            if (System.Math.Abs(denom) < 1e-15) continue;
            var qp = q - p0;
            double t = Vec2.Cross(qp, s) / denom;
            double u = Vec2.Cross(qp, r) / denom;
            if (t >= 0 && t <= 1 && u >= 0 && u <= 1 && (best is null || t < best)) best = t;
        }
        return best;
    }
}

/// <summary>Geographic point (WGS-84).</summary>
public readonly record struct GeoPoint(double LatitudeDeg, double LongitudeDeg, double AltitudeAmslM);

/// <summary>
/// Local tangent-plane conversion between WGS-84 and the Kite NED frame (equirectangular approximation,
/// accurate to well under a metre within a few kilometres of the origin).
/// </summary>
public sealed record GeoReference(GeoPoint Origin)
{
    private const double EarthRadius = 6378137.0;

    public Vec3 ToNed(GeoPoint p)
    {
        double lat0 = Origin.LatitudeDeg * MathUtil.Deg2Rad;
        double dLat = (p.LatitudeDeg - Origin.LatitudeDeg) * MathUtil.Deg2Rad;
        double dLon = (p.LongitudeDeg - Origin.LongitudeDeg) * MathUtil.Deg2Rad;
        return new Vec3(dLat * EarthRadius, dLon * EarthRadius * System.Math.Cos(lat0), -(p.AltitudeAmslM - Origin.AltitudeAmslM));
    }

    public GeoPoint ToGeo(Vec3 ned)
    {
        double lat0 = Origin.LatitudeDeg * MathUtil.Deg2Rad;
        double lat = Origin.LatitudeDeg + ned.X / EarthRadius * MathUtil.Rad2Deg;
        double lon = Origin.LongitudeDeg + ned.Y / (EarthRadius * System.Math.Cos(lat0)) * MathUtil.Rad2Deg;
        return new GeoPoint(lat, lon, Origin.AltitudeAmslM - ned.Z);
    }
}
