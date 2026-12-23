using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;

namespace Kite.FlightControl.Supervisor;

/// <summary>An objective after envelope protection: what the FBW will actually fly.</summary>
public sealed record ConstrainedTarget(
    Vec3 Position,
    Vec3 Velocity,
    bool VelocityOnly,
    double SpeedLimit,
    HeadingTarget Heading,
    GimbalTarget? Gimbal,
    ConstraintFlags Constraints);

/// <summary>
/// Envelope protection: deterministic, side-effect-free clipping of targets and velocities to the operating volume
/// (altitude ceiling and floor, keep-in polygon, distance from home, VLOS radius around the pilot, no-fly zones with
/// altitude bands, stand-off from the subject and from uninvolved people) and braking-distance speed limiting so the
/// vehicle can always stop before a boundary. The same rules apply to AI objectives, manual flight and automatic modes.
/// </summary>
public sealed class EnvelopeProtection
{
    private readonly OperationalLimits _lim;
    private readonly SiteConfig _site;
    private readonly List<(Vec2 Centre, double Radius, double Expiry)> _dynamicZones = new();

    public EnvelopeProtection(OperationalLimits limits, SiteConfig site)
    {
        _lim = limits.AtSite(site);
        _site = site;
    }

    public OperationalLimits Limits => _lim;
    public SiteConfig Site => _site;

    /// <summary>Effective horizontal speed limit given the pilot's low-speed switch and an optional request.</summary>
    public double SpeedLimit(bool lowSpeed, double? requested = null)
    {
        double v = System.Math.Min(_lim.MaxHorizontalSpeed, _lim.AbsoluteMaxGroundSpeed);
        if (lowSpeed) v = System.Math.Min(v, _lim.LowSpeedLimit);
        if (requested is double r && double.IsFinite(r) && r > 0) v = System.Math.Min(v, r);
        return v;
    }

    /// <summary>Minimum horizontal distance from an uninvolved person (EASA AMC1 UAS.OPEN.040(1)).</summary>
    public double BystanderDistance(double altitudeAgl, double speedLimit) =>
        System.Math.Max(_lim.MinBystanderDistance, System.Math.Max(altitudeAgl, _lim.BystanderTimeHorizonS * speedLimit));

    /// <summary>Registers uninvolved people as temporary keep-out circles (they expire unless refreshed).</summary>
    public void UpdateBystanders(Vec3[]? bystanders, double time, double altitudeAgl, double speedLimit)
    {
        ExpireBystanders(time);
        if (bystanders is null) return;
        // Include the same position margin used for static boundaries in projection and braking.
        double r = BystanderDistance(altitudeAgl, speedLimit) + _lim.GeofenceMargin;
        foreach (var b in bystanders)
            if (b.IsFinite) _dynamicZones.Add((b.Horizontal, r, time + 2.0));
    }

    public void ExpireBystanders(double time) => _dynamicZones.RemoveAll(z => z.Expiry <= time);

    public int ActiveBystanderZones => _dynamicZones.Count;

    /// <summary>Applies the full envelope to an AI objective.</summary>
    public ConstrainedTarget Constrain(MotionObjective o, in VehicleState state, bool lowSpeed, double time)
    {
        var flags = ConstraintFlags.None;
        double speed = SpeedLimit(lowSpeed, o.SpeedLimit);
        if (lowSpeed) flags |= ConstraintFlags.LowSpeedMode;

        // feed-forward velocity caps
        var ff = o.Velocity ?? Vec3.Zero;
        if (ff.HorizontalLength > speed + 1e-9) { ff = ff.ClampHorizontal(speed); flags |= ConstraintFlags.HorizontalSpeed; }
        double vz = MathUtil.Clamp(ff.Z, -_lim.MaxClimbRate, _lim.MaxDescentRate);
        if (vz != ff.Z) { ff = ff.WithZ(vz); flags |= ConstraintFlags.VerticalSpeed; }

        bool velocityOnly = o.Position is null;
        var target = o.Position ?? state.Position;

        // stand-off from the subject (3D, around a point 1 m above its base)
        if (o.SubjectPosition is Vec3 subj && subj.IsFinite)
        {
            var centre = subj + new Vec3(0, 0, -1.0);
            var d = target - centre;
            double min = _lim.MinSubjectStandoff;
            if (d.Length < min)
            {
                var dir = d.Length > 1e-3 ? d.Normalized() : new Vec3(0, 0, -1);
                target = centre + dir * min;
                flags |= ConstraintFlags.SubjectStandoff;
            }
        }

        // uninvolved people: push the target out of their protection circle
        UpdateBystanders(o.Bystanders, time, System.Math.Max(-target.Z, state.AltitudeAgl), speed);
        foreach (var z in _dynamicZones)
        {
            var dh = target.Horizontal - z.Centre;
            if (dh.Length < z.Radius)
            {
                var dir = dh.Length > 1e-3 ? dh.Normalized() : (state.Position.Horizontal - z.Centre).Normalized();
                if (dir.LengthSquared < 0.5) dir = new Vec2(1, 0);
                var p = z.Centre + dir * (z.Radius + 1);
                target = new Vec3(p.X, p.Y, target.Z);
                flags |= ConstraintFlags.Bystander;
            }
        }

        target = ProjectInside(target, _lim.MinShotAltitudeAgl, ref flags, state.Position);
        if (velocityOnly) target = state.Position;
        return new ConstrainedTarget(target, ff, velocityOnly, speed, o.Heading ?? HeadingTarget.Hold, o.Gimbal, flags);
    }

    /// <summary>
    /// Moves <paramref name="p"/> inside the allowed volume with the geofence margin. <paramref name="fallback"/> is
    /// returned (also clamped vertically) when no valid point can be found.
    /// </summary>
    public Vec3 ProjectInside(Vec3 p, double floorAgl, ref ConstraintFlags flags, Vec3 fallback)
    {
        double margin = _lim.GeofenceMargin;
        double ceiling = _lim.EffectiveCeilingAgl;
        for (int iter = 0; iter < 4; iter++)
        {
            double alt = -p.Z;
            if (alt > ceiling) { p = p.WithZ(-ceiling); flags |= ConstraintFlags.AltitudeCeiling; }
            else if (alt < floorAgl) { p = p.WithZ(-floorAgl); flags |= ConstraintFlags.AltitudeFloor; }

            var h = p.Horizontal;
            var fence = _site.Geofence;
            if (fence.KeepIn is Polygon2 poly)
            {
                double sd = poly.SignedDistance(h);
                if (sd < margin)
                {
                    var c = poly.ClosestPointOnBoundary(h, out _);
                    var inward = sd >= 0 ? (h - c).Normalized() : (c - h).Normalized();
                    if (inward.LengthSquared < 0.5) inward = (poly.Centroid - c).Normalized();
                    h = c + inward * (margin + 0.1);
                    flags |= ConstraintFlags.GeofenceKeepIn;
                }
            }
            if (fence.MaxDistanceFromHome is double rHome && h.Length > rHome - margin)
            {
                h = h.Normalized() * (rHome - margin);
                flags |= ConstraintFlags.GeofenceKeepIn;
            }
            var pilot = _site.PilotPosition.Horizontal;
            double vlos = _lim.MaxDistanceFromPilot - margin;
            if ((h - pilot).Length > vlos)
            {
                h = pilot + (h - pilot).Normalized() * vlos;
                flags |= ConstraintFlags.PilotDistance;
            }
            foreach (var z in fence.NoFlyZones)
            {
                if (!z.ContainsAltitude(-p.Z) && !z.ContainsAltitude(-p.Z + margin) && !z.ContainsAltitude(-p.Z - margin)) continue;
                double clr = z.HorizontalClearance(h);
                if (clr < margin)
                {
                    h = PushOut(z, h, margin + 0.1);
                    flags |= ConstraintFlags.NoFlyZone;
                }
            }
            p = new Vec3(h.X, h.Y, p.Z);
            if (IsInside(p, margin * 0.95, floorAgl)) return p;
        }
        flags |= ConstraintFlags.GeofenceKeepIn;
        var fb = fallback;
        double fa = MathUtil.Clamp(-fb.Z, floorAgl, ceiling);
        return fb.WithZ(-fa);
    }

    private static Vec2 PushOut(NoFlyZone z, Vec2 h, double margin)
    {
        if (z.Polygon is null)
        {
            var d = h - z.Centre;
            var dir = d.Length > 1e-6 ? d.Normalized() : new Vec2(1, 0);
            return z.Centre + dir * (z.Radius + margin);
        }
        var c = z.Polygon.ClosestPointOnBoundary(h, out _);
        bool inside = z.Polygon.Contains(h);
        var outward = inside ? (c - h).Normalized() : (h - c).Normalized();
        if (outward.LengthSquared < 0.5) outward = (c - z.Polygon.Centroid).Normalized();
        return c + outward * margin;
    }

    /// <summary>True when p satisfies every horizontal and vertical constraint with the given margin.</summary>
    public bool IsInside(Vec3 p, double margin, double floorAgl = double.NegativeInfinity)
    {
        double alt = -p.Z;
        if (alt > _lim.MaxAltitudeAgl - _lim.CeilingMargin + 1e-6 || alt < floorAgl - 1e-6) return false;
        var e = _site.Geofence.Evaluate(p);
        if (e.KeepInMargin < margin || e.NoFlyMargin < margin) return false;
        if ((p.Horizontal - _site.PilotPosition.Horizontal).Length > _lim.MaxDistanceFromPilot - margin) return false;
        return true;
    }

    /// <summary>
    /// Breach status of the actual (estimated) position, against the real boundaries (no margin).
    /// </summary>
    public FailsafeFlags BreachFlags(Vec3 p)
    {
        var f = FailsafeFlags.None;
        var e = _site.Geofence.Evaluate(p);
        if (e.KeepInMargin < 0 || e.NoFlyMargin < 0) f |= FailsafeFlags.GeofenceBreach;
        if (-p.Z > _lim.MaxAltitudeAgl - 1.0) f |= FailsafeFlags.AltitudeCeilingBreach;
        if ((p.Horizontal - _site.PilotPosition.Horizontal).Length > _lim.MaxDistanceFromPilot) f |= FailsafeFlags.PilotDistanceExceeded;
        return f;
    }

    /// <summary>
    /// Limits a velocity command so that, braking at <paramref name="brakeAccel"/>, the vehicle stops before every
    /// boundary (keeping the geofence margin). Only the component towards a boundary is reduced.
    /// </summary>
    public Vec3 LimitVelocity(Vec3 position, Vec3 velocity, double brakeAccel, double verticalBrakeAccel, bool applyNoFly = true)
    {
        double margin = _lim.GeofenceMargin;
        var h = position.Horizontal;
        var v = velocity.Horizontal;

        void Limit(Vec2 outward, double distance)
        {
            if (outward.LengthSquared < 0.5) return;
            double toward = Vec2.Dot(v, outward);
            double max = MathUtil.SafeSqrt(2 * brakeAccel * System.Math.Max(0, distance));
            if (toward > max) v -= outward * (toward - max);
        }

        var fence = _site.Geofence;
        if (fence.KeepIn is Polygon2 poly)
        {
            var c = poly.ClosestPointOnBoundary(h, out double d);
            bool inside = poly.Contains(h);
            var outward = inside ? (c - h).Normalized() : (h - c).Normalized();
            Limit(outward, (inside ? d : -d) - margin);
        }
        if (fence.MaxDistanceFromHome is double rHome) Limit(h.Normalized(), rHome - margin - h.Length);
        var pilot = _site.PilotPosition.Horizontal;
        Limit((h - pilot).Normalized(), _lim.MaxDistanceFromPilot - margin - (h - pilot).Length);
        if (applyNoFly)
        {
            foreach (var z in fence.NoFlyZones)
            {
                if (!z.ContainsAltitude(-position.Z)) continue;
                double clr = z.HorizontalClearance(h);
                if (clr < 0) continue; // already inside: let the projection logic lead the way out
                var c = z.ClosestBoundaryPoint(h);
                Limit((c - h).Normalized(), clr - margin);
            }
            foreach (var zz in _dynamicZones)
            {
                double clr = (h - zz.Centre).Length - zz.Radius;
                Limit((zz.Centre - h).Normalized(), clr);
            }
        }

        double vz = velocity.Z;
        double ceilingDist = _lim.EffectiveCeilingAgl + position.Z;
        double maxUp = MathUtil.SafeSqrt(2 * verticalBrakeAccel * System.Math.Max(0, ceilingDist));
        if (-vz > maxUp) vz = -maxUp;
        return new Vec3(v.X, v.Y, vz);
    }
}
