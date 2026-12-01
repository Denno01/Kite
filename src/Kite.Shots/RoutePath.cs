using Kite.Core;
using Kite.Core.Math;
using Kite.Core.Vehicle;

namespace Kite.Shots;

/// <summary>
/// The path a route is actually flown along: straight legs joined by circular turns at fly-by waypoints, so the drone
/// keeps its speed through a waypoint instead of stopping at it. A waypoint is a <b>stop</b> (the path goes through it
/// and the speed drops to zero there) when it has a hover, is the last one, has <c>turnRadiusM = 0</c>, when a leg next
/// to it is (nearly) vertical, or when the turn is a hairpin.
/// <para>
/// The turn radius comes from the speed (v² / <see cref="LateralAccel"/>) unless the waypoint sets one, and is cut back
/// so that a turn never uses more than <see cref="MaxTangentFraction"/> of either leg. Speed through a turn is limited
/// to √(a·R), and the speed profile brakes ahead of every slow turn and every stop.
/// </para>
/// <para>
/// The path depends only on the start point and the waypoints, so what the planner checks (obstacles, no-fly zones,
/// the operating area) is exactly what the drone is asked to fly. A blended look-ahead ("aim between this waypoint and
/// the next") cuts corners too, but by an amount that depends on speed, wind and timing, so it could not be checked
/// before take-off.
/// </para>
/// </summary>
public sealed class RoutePath
{
    /// <summary>Sideways acceleration used to size a turn (m/s²): gentle for the footage, leaves authority for wind.</summary>
    public const double LateralAccel = 2.0;
    /// <summary>Deceleration along the path when slowing for a turn or a stop (m/s²).</summary>
    public const double BrakeAccel = 1.6;
    /// <summary>Acceleration along the path when speeding up (m/s²).</summary>
    public const double SpeedUpAccel = 2.0;
    /// <summary>Largest share of a leg a turn may use at each end.</summary>
    public const double MaxTangentFraction = 0.45;
    /// <summary>Turns tighter than this become a stop at the waypoint (m).</summary>
    public const double MinRadiusM = 2.0;
    /// <summary>Turns sharper than this (a hairpin) become a stop (deg).</summary>
    public const double MaxTurnDeg = 165;

    private readonly struct Piece
    {
        public readonly bool IsArc;
        public readonly Vec3 A, B;              // line ends
        public readonly Vec2 C;                 // arc centre
        public readonly double R, Ang0, Sweep, Z0, Z1;
        public readonly double S0, Len, Speed;
        public readonly int Leg;

        public Piece(Vec3 a, Vec3 b, double s0, double speed, int leg)
        {
            IsArc = false; A = a; B = b; C = default; R = Ang0 = Sweep = Z0 = Z1 = 0;
            S0 = s0; Len = (b - a).Length; Speed = speed; Leg = leg;
        }

        public Piece(Vec2 c, double r, double ang0, double sweep, double z0, double z1, double s0, double speed, int leg)
        {
            IsArc = true; A = B = default; C = c; R = r; Ang0 = ang0; Sweep = sweep; Z0 = z0; Z1 = z1;
            double h = r * System.Math.Abs(sweep);
            S0 = s0; Len = System.Math.Sqrt(h * h + (z1 - z0) * (z1 - z0)); Speed = speed; Leg = leg;
        }

        public double S1 => S0 + Len;

        public Vec3 At(double s)
        {
            double u = Len > 1e-9 ? MathUtil.Clamp01((s - S0) / Len) : 0;
            if (!IsArc) return Vec3.Lerp(A, B, u);
            double a = Ang0 + Sweep * u;
            return new Vec3(C.X + R * System.Math.Cos(a), C.Y + R * System.Math.Sin(a), Z0 + (Z1 - Z0) * u);
        }

        /// <summary>Unit tangent (d position / d s).</summary>
        public Vec3 Tangent(double s)
        {
            if (Len < 1e-9) return Vec3.Zero;
            if (!IsArc) return (B - A) / Len;
            double u = MathUtil.Clamp01((s - S0) / Len), a = Ang0 + Sweep * u, k = R * Sweep / Len;
            return new Vec3(-System.Math.Sin(a) * k, System.Math.Cos(a) * k, (Z1 - Z0) / Len);
        }

        /// <summary>Arc length of the point of this piece nearest to <paramref name="p"/>.</summary>
        public double Nearest(Vec3 p)
        {
            if (Len < 1e-9) return S0;
            if (!IsArc)
            {
                var d = B - A;
                return S0 + Len * MathUtil.Clamp01(Vec3.Dot(p - A, d) / d.LengthSquared);
            }
            double rel = MathUtil.WrapPi(System.Math.Atan2(p.Y - C.Y, p.X - C.X) - (Ang0 + Sweep / 2)) * System.Math.Sign(Sweep);
            double u = MathUtil.Clamp01(rel / System.Math.Abs(Sweep) + 0.5);
            return S0 + Len * u;
        }
    }

    private readonly List<Piece> _pieces = new();
    private readonly List<double> _stops = new();

    /// <summary>Where the path starts.</summary>
    public Vec3 Start { get; }
    /// <summary>Total 3D length (m).</summary>
    public double Length { get; private set; }
    /// <summary>Per waypoint: true when the drone stops there (hover, last waypoint, hairpin, vertical leg, or asked to).</summary>
    public bool[] Stop { get; }
    /// <summary>Per waypoint: radius of the turn flown there (m); 0 = a stop, or no turn (the legs are in line).</summary>
    public double[] Radius { get; }
    /// <summary>Per waypoint: distance along the path where the leg that ends at it ends (the middle of its turn).</summary>
    public double[] LegEnd { get; }
    /// <summary>Per waypoint: the start and end of its turn along the path (equal when there is no turn).</summary>
    public (double From, double To)[] Turn { get; }

    private RoutePath(Vec3 start, int n)
    {
        Start = start;
        Stop = new bool[n];
        Radius = new double[n];
        LegEnd = new double[n];
        Turn = new (double, double)[n];
    }

    /// <summary>Builds the path flown from <paramref name="start"/> through <paramref name="waypoints"/>.</summary>
    public static RoutePath Build(Vec3 start, IReadOnlyList<Waypoint> waypoints, OperationalLimits limits)
    {
        int n = waypoints.Count;
        var path = new RoutePath(start, n);
        if (n == 0) return path;
        var pts = waypoints.Select(RoutePlanning.Pos).ToArray();
        double LegSpeed(int i) => System.Math.Max(0.1, System.Math.Min(waypoints[i].SpeedMps, limits.MaxHorizontalSpeed));
        Vec3 Prev(int i) => i == 0 ? start : pts[i - 1];

        double s = 0;
        var cur = start;
        void Line(Vec3 to, int leg)
        {
            if ((to - cur).Length < 1e-6) { cur = to; return; }
            var p = new Piece(cur, to, s, 0, leg);
            p = new Piece(cur, to, s, Speed3(LegSpeed(leg), (to - cur).HorizontalLength, to.Z - cur.Z, p.Len, limits), leg);
            path._pieces.Add(p);
            s += p.Len;
            cur = to;
        }

        for (int i = 0; i < n; i++)
        {
            var w = waypoints[i];
            var c = pts[i];
            var legIn = c - Prev(i);
            bool stop = i == n - 1 || w.HoldS > 0 || w.TurnRadiusM == 0;
            double hIn = legIn.HorizontalLength, hOut = 0, theta = 0, r = 0, t = 0;
            Vec2 u1 = default, u2 = default;
            if (!stop)
            {
                var legOut = pts[i + 1] - c;
                hOut = legOut.HorizontalLength;
                if (hIn < 2 || hOut < 2) stop = true;
                else
                {
                    u1 = legIn.Horizontal / hIn;
                    u2 = legOut.Horizontal / hOut;
                    theta = System.Math.Acos(MathUtil.Clamp(Vec2.Dot(u1, u2), -1, 1));
                    if (theta * MathUtil.Rad2Deg > MaxTurnDeg) stop = true;
                    else if (theta * MathUtil.Rad2Deg >= 1)
                    {
                        double v = System.Math.Min(LegSpeed(i), LegSpeed(i + 1));
                        r = w.TurnRadiusM is double wr && wr > 0 ? wr : v * v / LateralAccel;
                        r = System.Math.Max(r, MinRadiusM);
                        double tan = System.Math.Tan(theta / 2);
                        t = r * tan;
                        double tMax = MaxTangentFraction * System.Math.Min(hIn, hOut);
                        if (t > tMax) { t = tMax; r = t / tan; }
                        if (r < MinRadiusM) stop = true;
                    }
                }
            }
            path.Stop[i] = stop;

            if (stop || r <= 0)
            {
                // a stop, or legs in line: the path goes through the waypoint
                Line(c, i);
                path.LegEnd[i] = s;
                path.Turn[i] = (s, s);
                if (stop) path._stops.Add(s);
                continue;
            }

            // fillet: tangent points on both legs, centre on the bisector
            var a = c + (Prev(i) - c) * (t / hIn);
            var b = c + (pts[i + 1] - c) * (t / hOut);
            var bis = (u2 - u1).Normalized();
            var centre = c.Horizontal + bis * (r / System.Math.Cos(theta / 2));
            double ang0 = System.Math.Atan2(a.Y - centre.Y, a.X - centre.X);
            double sweep = System.Math.Sign(Vec2.Cross(u1, u2)) * theta;
            double zm = (a.Z + b.Z) / 2;
            double vTurn = System.Math.Min(System.Math.Min(LegSpeed(i), LegSpeed(i + 1)), System.Math.Sqrt(LateralAccel * r));

            Line(a, i);
            path.Radius[i] = r;
            double turnFrom = s;
            var first = new Piece(centre, r, ang0, sweep / 2, a.Z, zm, s, 0, i);
            first = new Piece(centre, r, ang0, sweep / 2, a.Z, zm, s, Speed3(vTurn, r * theta / 2, zm - a.Z, first.Len, limits), i);
            path._pieces.Add(first);
            s += first.Len;
            path.LegEnd[i] = s;
            var second = new Piece(centre, r, ang0 + sweep / 2, sweep / 2, zm, b.Z, s, 0, i + 1);
            second = new Piece(centre, r, ang0 + sweep / 2, sweep / 2, zm, b.Z, s, Speed3(vTurn, r * theta / 2, b.Z - zm, second.Len, limits), i + 1);
            path._pieces.Add(second);
            s += second.Len;
            path.Turn[i] = (turnFrom, s);
            cur = b;
        }
        path.Length = s;
        return path;
    }

    /// <summary>Speed along a 3D piece so that the ground speed stays at <paramref name="vh"/> and the climb/descent rate within limits.</summary>
    private static double Speed3(double vh, double horizontal, double dz, double len, OperationalLimits lim)
    {
        if (len < 1e-9) return vh;
        double v = double.PositiveInfinity;
        double hf = horizontal / len, vf = System.Math.Abs(dz) / len;
        if (hf > 1e-6) v = vh / hf;
        if (vf > 1e-6) v = System.Math.Min(v, (dz < 0 ? lim.MaxClimbRate : lim.MaxDescentRate) * 0.9 / vf);
        return double.IsFinite(v) ? v : vh;
    }

    private int PieceAt(double s)
    {
        if (_pieces.Count == 0) return -1;
        int lo = 0, hi = _pieces.Count - 1;
        while (lo < hi)
        {
            int mid = (lo + hi + 1) / 2;
            if (_pieces[mid].S0 <= s) lo = mid; else hi = mid - 1;
        }
        return lo;
    }

    /// <summary>Point at distance <paramref name="s"/> along the path.</summary>
    public Vec3 PositionAt(double s)
    {
        int k = PieceAt(s);
        return k < 0 ? Start : _pieces[k].At(s);
    }

    /// <summary>Unit direction of travel at <paramref name="s"/> (zero on an empty path).</summary>
    public Vec3 TangentAt(double s)
    {
        int k = PieceAt(s);
        return k < 0 ? Vec3.Zero : _pieces[k].Tangent(s);
    }

    /// <summary>Waypoint index of the leg at <paramref name="s"/>.</summary>
    public int LegAt(double s)
    {
        int k = PieceAt(s);
        return k < 0 ? 0 : _pieces[k].Leg;
    }

    /// <summary>
    /// Highest speed along the path at <paramref name="s"/>: the piece's own speed, and low enough to brake at
    /// <see cref="BrakeAccel"/> for every slower piece and every stop ahead.
    /// </summary>
    public double SpeedAt(double s)
    {
        int k = PieceAt(s);
        if (k < 0) return 0;
        double v = _pieces[k].Speed;
        for (int j = k + 1; j < _pieces.Count; j++)
        {
            var p = _pieces[j];
            if (p.Speed < v) v = System.Math.Min(v, System.Math.Sqrt(p.Speed * p.Speed + 2 * BrakeAccel * System.Math.Max(0, p.S0 - s)));
        }
        foreach (double st in _stops)
            if (st > s + 1e-9) { v = System.Math.Min(v, System.Math.Sqrt(2 * BrakeAccel * (st - s))); break; }
        return v;
    }

    /// <summary>The next stop at or after <paramref name="s"/> (the end of the path if none).</summary>
    public double NextStop(double s)
    {
        foreach (double st in _stops) if (st >= s - 1e-9) return st;
        return Length;
    }

    /// <summary>Distance along the path of the point nearest to <paramref name="p"/>, searched within [from, to].</summary>
    public double Project(Vec3 p, double from, double to)
    {
        from = MathUtil.Clamp(from, 0, Length);
        to = MathUtil.Clamp(to, from, Length);
        double best = from, bestD = double.PositiveInfinity;
        foreach (var pc in _pieces)
        {
            if (pc.S1 < from || pc.S0 > to) continue;
            double s = MathUtil.Clamp(pc.Nearest(p), from, to);
            double d = (pc.At(s) - p).LengthSquared;
            if (d < bestD) { bestD = d; best = s; }
        }
        return best;
    }

    /// <summary>Points along the path every <paramref name="stepM"/> metres (ends included), with the leg each belongs to.</summary>
    public IEnumerable<(Vec3 Point, int Leg, double S)> Samples(double stepM, double from = 0, double to = double.PositiveInfinity)
    {
        to = System.Math.Min(to, Length);
        if (_pieces.Count == 0) { yield return (Start, 0, 0); yield break; }
        foreach (var pc in _pieces)
        {
            if (pc.S1 < from || pc.S0 > to) continue;
            double a = System.Math.Max(pc.S0, from), b = System.Math.Min(pc.S1, to);
            int m = System.Math.Max(1, (int)System.Math.Ceiling((b - a) / stepM));
            for (int i = 0; i <= m; i++)
            {
                double s = a + (b - a) * i / m;
                yield return (pc.At(s), pc.Leg, s);
            }
        }
    }

    /// <summary>Time to fly the path with the speed profile (no hovers), starting and ending at rest (s).</summary>
    public double FlightTime()
    {
        const double dt = 0.05;
        double s = 0, v = 0, t = 0;
        for (int guard = 0; s < Length - 1e-6 && guard < 2_000_000; guard++)
        {
            v = System.Math.Min(SpeedAt(s), v + SpeedUpAccel * dt);
            double stop = NextStop(s + 1e-6);
            double next = System.Math.Min(s + System.Math.Max(v, 0.05) * dt, stop);
            if (next >= stop - 1e-9 && stop < Length) v = 0;
            s = next;
            t += dt;
        }
        return t;
    }
}
