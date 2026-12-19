using Kite.Core;
using Kite.Core.Geo;
using Kite.Core.Math;
using Kite.Core.Messages;
using Kite.Core.Vehicle;
using Kite.FlightControl.Control;

namespace Kite.FlightControl.Supervisor;

/// <summary>What the trajectory shaper should fly towards on this tick.</summary>
public struct ShaperInput
{
    public Vec3 Target;
    public Vec3 FeedForward;
    public bool HorizontalVelocityOnly;
    public bool VerticalVelocityOnly;
    public double MaxHorizontalSpeed;
    public double MaxClimbRate;
    public double MaxDescentRate;
    public double YawTarget;
    /// <summary>When set, the yaw reference moves at this rate instead of tracking <see cref="YawTarget"/>.</summary>
    public double? YawRateCommand;
    public bool ApplyEnvelope;
    public double? FloorAgl;
}

/// <summary>
/// Turns a (possibly jumpy) target into a smooth reference with bounded velocity, acceleration and jerk, using a
/// square-root controller towards the target (bounded deceleration, no overshoot), braking-distance limiting
/// towards every envelope boundary, and a leash that slows the reference when the vehicle lags behind.
/// </summary>
public sealed class TrajectoryShaper
{
    private readonly OperationalLimits _lim;
    private Vec3 _p, _v, _a;
    private double _yaw, _yawRate;
    private const double VelocityTimeConstant = 0.4;
    private const double LeashM = 5.0;
    private const double YawAccel = 2.0;

    public TrajectoryShaper(OperationalLimits limits) => _lim = limits;

    public Vec3 Position => _p;
    public Vec3 Velocity => _v;
    public double Yaw => _yaw;

    public void Reset(in VehicleState state)
    {
        _p = state.Position;
        _v = state.Velocity.ClampHorizontal(_lim.AbsoluteMaxGroundSpeed);
        _a = Vec3.Zero;
        _yaw = state.Yaw;
        _yawRate = 0;
    }

    public PositionReference Update(in ShaperInput input, in VehicleState actual, EnvelopeProtection env, double dt)
    {
        double aH = _lim.MaxHorizontalAccel, aV = _lim.MaxVerticalAccel;
        var ff = input.FeedForward.IsFinite ? input.FeedForward : Vec3.Zero;

        // horizontal velocity command
        Vec2 vH;
        if (input.HorizontalVelocityOnly) vH = ff.Horizontal;
        else
        {
            var err = (input.Target - _p).Horizontal;
            double d = err.Length;
            double s = MathUtil.SqrtController(d, 1.0, aH * 0.5, dt);
            vH = ff.Horizontal + (d > 1e-6 ? err / d * s : Vec2.Zero);
        }
        double maxH = System.Math.Min(input.MaxHorizontalSpeed, _lim.AbsoluteMaxGroundSpeed);
        vH = vH.ClampLength(System.Math.Max(0, maxH));

        double vZ = input.VerticalVelocityOnly ? ff.Z : ff.Z + MathUtil.SqrtController(input.Target.Z - _p.Z, 1.0, aV * 0.5, dt);
        vZ = MathUtil.Clamp(vZ, -input.MaxClimbRate, input.MaxDescentRate);
        if (input.FloorAgl is double floor)
        {
            // Reserve a metre for tracking and height uncertainty. Slow before the floor,
            // even when a downward feed-forward accompanies a valid position target.
            double available = System.Math.Min(-_p.Z, actual.AltitudeAgl) - floor - 1.0;
            vZ = System.Math.Min(vZ, MathUtil.Clamp(available * 0.7, -input.MaxClimbRate, input.MaxDescentRate));
        }
        var vCmd = new Vec3(vH.X, vH.Y, vZ);

        if (input.ApplyEnvelope) vCmd = env.LimitVelocity(_p, vCmd, aH * 0.6, aV * 0.6);

        // leash: do not run away from the vehicle. Beyond LeashM the reference slows down, and it stops at 3 x LeashM, so a
        // vehicle that cannot keep up (strong headwind, fast subject) falls behind gracefully instead of tripping the
        // tracking-loss failsafe. That failsafe now means "cannot even reach a reference that waits for it".
        // Horizontal and vertical lag are leashed separately: a drone blown sideways by the wind must still be able to
        // climb or descend (a landing must never stall because the wind pushed the vehicle off its spot).
        var lagV = _p - actual.Position;
        double kH = Leash(lagV.HorizontalLength), kV = Leash(System.Math.Abs(lagV.Z));
        vCmd = new Vec3(vCmd.X * kH, vCmd.Y * kH, vCmd.Z * kV);

        // first-order velocity tracking with acceleration and jerk limits
        var aDes = (vCmd - _v) / VelocityTimeConstant;
        aDes = aDes.ClampHorizontal(aH).WithZ(MathUtil.Clamp(aDes.Z, -aV, aV));
        _a = MathUtil.MoveTowards(_a, aDes, _lim.MaxJerk * dt);
        _v += _a * dt;
        _p += _v * dt;

        // yaw
        double maxYawRate = _lim.MaxYawRateRad;
        double rateCmd = input.YawRateCommand is double yr
            ? MathUtil.Clamp(yr, -maxYawRate, maxYawRate)
            : MathUtil.Clamp(MathUtil.SqrtController(MathUtil.WrapPi(input.YawTarget - _yaw), 2.0, YawAccel, dt), -maxYawRate, maxYawRate);
        if (!double.IsFinite(rateCmd)) rateCmd = 0;
        _yawRate = MathUtil.MoveTowards(_yawRate, rateCmd, YawAccel * dt);
        _yaw = MathUtil.WrapPi(_yaw + _yawRate * dt);

        return new PositionReference(_p, _v, _a, _yaw, _yawRate);
    }

    private static double Leash(double lag) => lag <= LeashM ? 1 : System.Math.Max(0, System.Math.Min(LeashM / lag, (3 * LeashM - lag) / (2 * LeashM)));

    /// <summary>
    /// Pulls the horizontal reference to within <paramref name="maxLag"/> of the vehicle (0 = on the vehicle), dropping
    /// the velocity component that points away from it. Used by the landing modes: when the wind has pushed the drone
    /// off its spot, the landing continues where the drone is instead of flying back low over the ground.
    /// </summary>
    public void KeepNear(in VehicleState actual, double maxLag)
    {
        var d = (_p - actual.Position).Horizontal;
        double l = d.Length;
        if (l <= maxLag) return;
        var u = d / l;
        var p = actual.Position.Horizontal + u * maxLag;
        _p = new Vec3(p.X, p.Y, _p.Z);
        double away = _v.X * u.X + _v.Y * u.Y;
        if (away > 0) _v = new Vec3(_v.X - away * u.X, _v.Y - away * u.Y, _v.Z);
    }
}

/// <summary>Structural, freshness, sequence and rate checks for incoming objectives.</summary>
public sealed class ObjectiveValidator
{
    private readonly OperationalLimits _lim;
    private readonly Dictionary<MessageSource, uint> _lastSeq = new();
    private double _tokens;
    private double _lastRefill = double.NaN;

    public ObjectiveValidator(OperationalLimits limits)
    {
        _lim = limits;
        _tokens = Capacity;
    }

    private double Capacity => System.Math.Max(2, _lim.MaxObjectiveRateHz * 0.2);

    /// <summary>Returns <see cref="RejectReason.None"/> when the message may proceed; <paramref name="ttl"/> is the clamped TTL.</summary>
    public RejectReason Check(ObjectiveMessage? msg, double receivedAt, out double ttl, out string? detail)
    {
        ttl = 0;
        detail = null;
        if (msg?.Objective is null) { detail = "missing objective"; return RejectReason.Malformed; }
        var o = msg.Objective;
        var h = msg.Header;
        if (o.Position is null && o.Velocity is null) { detail = "neither position nor velocity"; return RejectReason.Malformed; }
        if (!SaneVec(o.Position, 10_000) || !SaneVec(o.Velocity, 50) || !SaneVec(o.SubjectPosition, 10_000))
        { detail = "non-finite or absurd vector"; return RejectReason.InvalidNumber; }
        if (o.SpeedLimit is double sl && (!double.IsFinite(sl) || sl <= 0)) { detail = "bad speed limit"; return RejectReason.InvalidNumber; }
        if (o.Heading is { } hd && (!double.IsFinite(hd.YawRad) || !hd.LookAt.IsFinite)) { detail = "bad heading"; return RejectReason.InvalidNumber; }
        if (o.Gimbal is { } g && (!double.IsFinite(g.PitchRad) || !double.IsFinite(g.YawRelRad) || !g.LookAt.IsFinite
                                  || !(System.Math.Abs(g.FrameOffsetX) <= 1) || !(System.Math.Abs(g.FrameOffsetY) <= 1)))
        { detail = "bad gimbal target"; return RejectReason.InvalidNumber; }
        if (o.Bystanders is { } bs && bs.Any(b => !b.IsFinite || b.Length > 10_000)) { detail = "bad bystander"; return RejectReason.InvalidNumber; }
        if (!double.IsFinite(h.TimeToLive) || h.TimeToLive <= 0) { detail = "TTL must be positive"; return RejectReason.Expired; }
        if (_lastSeq.TryGetValue(h.Source, out var last) && h.Sequence <= last) { detail = $"seq {h.Sequence} <= {last}"; return RejectReason.OutOfSequence; }
        _lastSeq[h.Source] = h.Sequence;

        if (double.IsNaN(_lastRefill)) _lastRefill = receivedAt;
        _tokens = System.Math.Min(Capacity, _tokens + (receivedAt - _lastRefill) * _lim.MaxObjectiveRateHz);
        _lastRefill = receivedAt;
        if (_tokens < 1) { detail = "objective rate too high"; return RejectReason.RateLimited; }
        _tokens -= 1;

        ttl = System.Math.Min(h.TimeToLive, _lim.MaxObjectiveTtl);
        return RejectReason.None;
    }

    private static bool SaneVec(Vec3? v, double max) => v is not Vec3 x || (x.IsFinite && x.Length <= max);
}

/// <summary>Return-home route planner: straight line, or a detour around no-fly zones (visibility graph + Dijkstra).</summary>
public static class PathPlanner
{
    public static List<Vec2> Plan(Vec2 start, Vec2 goal, double altitudeAgl, EnvelopeProtection env)
    {
        double margin = env.Limits.GeofenceMargin;
        bool Clear(Vec2 a, Vec2 b)
        {
            double len = (b - a).Length;
            int n = System.Math.Max(1, (int)(len / 2));
            for (int i = 0; i <= n; i++)
            {
                var p = a + (b - a) * ((double)i / n);
                if (!env.IsInside(Frames.FromAltitude(p, altitudeAgl), margin * 0.8)) return false;
            }
            return true;
        }

        if (Clear(start, goal)) return [goal];

        var nodes = new List<Vec2> { start, goal };
        foreach (var z in env.Site.Geofence.NoFlyZones)
        {
            if (!z.ContainsAltitude(altitudeAgl)) continue;
            double clearance = margin + 6;
            if (z.Polygon is null)
            {
                const int k = 16;
                double r = (z.Radius + clearance) / System.Math.Cos(System.Math.PI / k);
                for (int i = 0; i < k; i++)
                {
                    double a = MathUtil.TwoPi * i / k;
                    nodes.Add(z.Centre + new Vec2(System.Math.Cos(a), System.Math.Sin(a)) * r);
                }
            }
            else
            {
                var c = z.Polygon.Centroid;
                int k = z.Polygon.Vertices.Length;
                foreach (var v in z.Polygon.Vertices)
                {
                    var d = v - c;
                    double l = d.Length;
                    nodes.Add(c + d.Normalized() * ((l + clearance) / System.Math.Cos(System.Math.PI / System.Math.Max(k, 3))));
                }
            }
        }
        // keep only nodes inside the allowed horizontal area
        var valid = nodes.Where((p, i) => i < 2 || env.IsInside(Frames.FromAltitude(p, altitudeAgl), margin)).ToList();

        int nn = valid.Count;
        var dist = Enumerable.Repeat(double.PositiveInfinity, nn).ToArray();
        var prev = Enumerable.Repeat(-1, nn).ToArray();
        var done = new bool[nn];
        dist[0] = 0;
        for (int iter = 0; iter < nn; iter++)
        {
            int u = -1;
            for (int i = 0; i < nn; i++) if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
            if (u < 0 || double.IsInfinity(dist[u])) break;
            done[u] = true;
            if (u == 1) break;
            for (int w = 0; w < nn; w++)
            {
                if (done[w]) continue;
                double d = dist[u] + (valid[w] - valid[u]).Length;
                if (d < dist[w] && Clear(valid[u], valid[w])) { dist[w] = d; prev[w] = u; }
            }
        }
        if (prev[1] < 0) return []; // No route. Never return the edge that failed Clear.
        var path = new List<Vec2>();
        for (int at = 1; at != 0; at = prev[at]) path.Add(valid[at]);
        path.Reverse();
        return path;
    }
}

/// <summary>Decides whether the vehicle is resting on the ground.</summary>
public sealed class LandDetector
{
    private double _candidateSince = double.NaN;
    private double _contactSince = double.NaN;

    public bool Landed { get; private set; } = true;

    public void Force(bool landed)
    {
        Landed = landed;
        _candidateSince = double.NaN;
        _contactSince = double.NaN;
    }

    public void Update(double time, in VehicleState s, double thrustN, double hoverThrustN, bool descentCommanded, bool armed)
    {
        if (!armed) { Force(true); return; }
        double alt = s.AltitudeAgl;
        if (Landed)
        {
            if (thrustN > 0.9 * hoverThrustN && (s.Velocity.Z < -0.3 || alt > 1.0)) Force(false);
            return;
        }
        bool cond = alt < 0.8 && System.Math.Abs(s.Velocity.Z) < 0.35 && s.Velocity.HorizontalLength < 0.6
                    && (thrustN < 0.8 * hoverThrustN || descentCommanded);
        if (!cond) _candidateSince = double.NaN;
        else
        {
            if (double.IsNaN(_candidateSince)) _candidateSince = time;
            if (time - _candidateSince > 0.8) { Force(true); return; }
        }

        // Ground contact: a descent is commanded and the controller has held the thrust far below hover for a while.
        // A vehicle in the air at that thrust would be falling fast, so this test still works when strong wind upsets
        // the barometer and the velocity estimate (which then shows a slow phantom descent on the ground).
        bool contact = descentCommanded && alt < 2.0 && thrustN < 0.5 * hoverThrustN && System.Math.Abs(s.Velocity.Z) < 1.0;
        if (!contact) { _contactSince = double.NaN; return; }
        if (double.IsNaN(_contactSince)) _contactSince = time;
        if (time - _contactSince > 1.5) Force(true);
    }
}
