using Kite.Core.Math;

namespace Kite.Core.Geo;

/// <summary>
/// Land use that limits the Open category: in subcategory A3 the drone must stay at least 150 m horizontally from
/// residential, commercial, industrial and recreational areas (Reg. (EU) 2019/947, UAS.OPEN.040(2)).
/// </summary>
public enum LandUseKind { Residential, Commercial, Industrial, Recreational }

/// <summary>An area of a given land use on the map (map knowledge for planning; the drone itself does not know it).</summary>
public sealed record LandUseArea(LandUseKind Kind, string Name, Polygon2 Area)
{
    /// <summary>Minimum horizontal distance from these areas in subcategory A3 (m).</summary>
    public const double A3DistanceM = 150;

    /// <summary>Horizontal distance from <paramref name="p"/> to the area (0 inside).</summary>
    public double DistanceTo(Vec2 p) => System.Math.Max(0, -Area.SignedDistance(p));   // SignedDistance is positive inside
}
