using Kite.Core.Math;

namespace Kite.Core.Geo;

/// <summary>A no-fly (keep-out) volume: a horizontal shape extruded between two altitudes above ground.</summary>
public sealed record NoFlyZone
{
    public required string Name { get; init; }
    /// <summary>Polygon footprint. If null, the zone is a vertical cylinder defined by Centre and Radius.</summary>
    public Polygon2? Polygon { get; init; }
    public Vec2 Centre { get; init; }
    public double Radius { get; init; }
    public double FloorAgl { get; init; } = 0.0;
    public double CeilingAgl { get; init; } = double.PositiveInfinity;

    /// <summary>Horizontal signed distance: positive OUTSIDE the footprint, negative inside.</summary>
    public double HorizontalClearance(Vec2 p)
    {
        if (Polygon is not null) return -Polygon.SignedDistance(p);
        return (p - Centre).Length - Radius;
    }

    public bool ContainsAltitude(double altitudeAgl) => altitudeAgl >= FloorAgl && altitudeAgl <= CeilingAgl;

    public bool Contains(Vec3 positionNed) =>
        ContainsAltitude(Frames.AltitudeAgl(positionNed)) && HorizontalClearance(positionNed.Horizontal) < 0;

    /// <summary>Closest point on the zone's horizontal boundary.</summary>
    public Vec2 ClosestBoundaryPoint(Vec2 p)
    {
        if (Polygon is not null) return Polygon.ClosestPointOnBoundary(p, out _);
        var d = p - Centre;
        double l = d.Length;
        var dir = l > 1e-9 ? d / l : new Vec2(1, 0);
        return Centre + dir * Radius;
    }
}

/// <summary>
/// Operating volume for a flight. Horizontal keep-in area (polygon and/or radius from home), altitude ceiling,
/// and any number of no-fly zones (e.g. UAS geographical zones downloaded from D-Flight, buildings, people areas).
/// </summary>
public sealed record Geofence
{
    /// <summary>Horizontal keep-in polygon. Null = no polygon (only <see cref="MaxDistanceFromHome"/> applies).</summary>
    public Polygon2? KeepIn { get; init; }
    /// <summary>Maximum horizontal distance from home in metres. Null = unlimited.</summary>
    public double? MaxDistanceFromHome { get; init; }
    /// <summary>Hard altitude ceiling above ground (EASA Open category: 120 m).</summary>
    public double MaxAltitudeAgl { get; init; } = 120.0;
    public NoFlyZone[] NoFlyZones { get; init; } = [];

    /// <summary>Evaluates all fence margins at a position. Positive margins mean "inside the allowed volume".</summary>
    public GeofenceEvaluation Evaluate(Vec3 positionNed)
    {
        var h = positionNed.Horizontal;
        double alt = Frames.AltitudeAgl(positionNed);

        double keepIn = double.PositiveInfinity;
        if (KeepIn is not null) keepIn = KeepIn.SignedDistance(h);
        if (MaxDistanceFromHome is double r) keepIn = System.Math.Min(keepIn, r - h.Length);

        double noFly = double.PositiveInfinity;
        string? violated = null;
        foreach (var z in NoFlyZones)
        {
            if (!z.ContainsAltitude(alt)) continue;
            double c = z.HorizontalClearance(h);
            if (c < noFly) noFly = c;
            if (c < 0) violated ??= z.Name;
        }

        return new GeofenceEvaluation(keepIn, MaxAltitudeAgl - alt, noFly, violated);
    }

    /// <summary>True if the position is inside the keep-in area, below the ceiling and outside every no-fly zone.</summary>
    public bool IsAllowed(Vec3 positionNed)
    {
        var e = Evaluate(positionNed);
        return e.KeepInMargin >= 0 && e.CeilingMargin >= 0 && e.NoFlyMargin >= 0;
    }
}

/// <summary>Result of <see cref="Geofence.Evaluate"/>. Distances in metres; positive = inside the allowed volume.</summary>
public readonly record struct GeofenceEvaluation(
    double KeepInMargin,
    double CeilingMargin,
    double NoFlyMargin,
    string? ViolatedNoFlyZone)
{
    public bool Inside => KeepInMargin >= 0 && CeilingMargin >= 0 && NoFlyMargin >= 0;
    /// <summary>Smallest of all margins.</summary>
    public double MinMargin => System.Math.Min(KeepInMargin, System.Math.Min(CeilingMargin, NoFlyMargin));
}
