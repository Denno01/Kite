namespace Kite.Core.Math;

/// <summary>Scalar helpers shared across Kite.</summary>
public static class MathUtil
{
    public const double Deg2Rad = System.Math.PI / 180.0;
    public const double Rad2Deg = 180.0 / System.Math.PI;
    public const double TwoPi = 2.0 * System.Math.PI;

    public static double Clamp(double v, double min, double max) => v < min ? min : (v > max ? max : v);
    public static double Clamp01(double v) => Clamp(v, 0.0, 1.0);

    /// <summary>Wraps an angle to (-pi, pi].</summary>
    public static double WrapPi(double a)
    {
        if (!double.IsFinite(a)) return a;
        a = System.Math.IEEERemainder(a, TwoPi);
        if (a <= -System.Math.PI) a += TwoPi;
        return a;
    }

    /// <summary>Wraps an angle to [0, 2pi).</summary>
    public static double Wrap2Pi(double a)
    {
        a %= TwoPi;
        return a < 0 ? a + TwoPi : a;
    }

    /// <summary>Signed smallest difference a - b between two angles, in (-pi, pi].</summary>
    public static double AngleDiff(double a, double b) => WrapPi(a - b);

    public static double Lerp(double a, double b, double t) => a + (b - a) * t;

    /// <summary>Removes values within +/- band around zero and rescales the remainder to keep the full range.</summary>
    public static double Deadband(double v, double band)
    {
        if (System.Math.Abs(v) <= band) return 0.0;
        double s = System.Math.Sign(v);
        return s * (System.Math.Abs(v) - band) / (1.0 - band);
    }

    /// <summary>Stick exponential curve: expo in [0,1], 0 = linear.</summary>
    public static double Expo(double v, double expo)
    {
        v = Clamp(v, -1, 1);
        return (1.0 - expo) * v + expo * v * v * v;
    }

    /// <summary>Moves <paramref name="current"/> towards <paramref name="target"/> by at most maxStep.</summary>
    public static double MoveTowards(double current, double target, double maxStep)
    {
        double d = target - current;
        if (System.Math.Abs(d) <= maxStep) return target;
        return current + System.Math.Sign(d) * maxStep;
    }

    public static Vec3 MoveTowards(Vec3 current, Vec3 target, double maxStep)
    {
        var d = target - current;
        double l = d.Length;
        if (l <= maxStep || l < 1e-12) return target;
        return current + d * (maxStep / l);
    }

    /// <summary>sqrt that returns 0 for negative input.</summary>
    public static double SafeSqrt(double v) => v > 0 ? System.Math.Sqrt(v) : 0.0;

    /// <summary>Square-root controller: proportional near zero, sqrt-shaped far away so the deceleration stays bounded.
    /// Returns the velocity command for error e given gain kp and maximum deceleration a (same as ArduPilot sqrt_controller).</summary>
    public static double SqrtController(double error, double kp, double maxAccel, double dt)
    {
        if (maxAccel <= 0 || kp <= 0) return error * kp;
        double linearDist = maxAccel / (kp * kp);
        double correction;
        if (error > linearDist) correction = SafeSqrt(2.0 * maxAccel * (error - linearDist / 2.0));
        else if (error < -linearDist) correction = -SafeSqrt(2.0 * maxAccel * (-error - linearDist / 2.0));
        else correction = error * kp;
        // never overshoot within one step
        if (dt > 0)
        {
            double max = System.Math.Abs(error) / dt;
            correction = Clamp(correction, -max, max);
        }
        return correction;
    }

    /// <summary>Inverts a small dense square matrix in place (Gauss-Jordan with partial pivoting). Returns false if singular.</summary>
    public static bool TryInvert(double[,] a, out double[,] inverse)
    {
        int n = a.GetLength(0);
        if (a.GetLength(1) != n) throw new ArgumentException("matrix must be square");
        var m = (double[,])a.Clone();
        inverse = new double[n, n];
        for (int i = 0; i < n; i++) inverse[i, i] = 1.0;
        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            double best = System.Math.Abs(m[col, col]);
            for (int r = col + 1; r < n; r++)
            {
                double v = System.Math.Abs(m[r, col]);
                if (v > best) { best = v; pivot = r; }
            }
            if (best < 1e-14) return false;
            if (pivot != col)
            {
                for (int c = 0; c < n; c++)
                {
                    (m[col, c], m[pivot, c]) = (m[pivot, c], m[col, c]);
                    (inverse[col, c], inverse[pivot, c]) = (inverse[pivot, c], inverse[col, c]);
                }
            }
            double d = m[col, col];
            for (int c = 0; c < n; c++) { m[col, c] /= d; inverse[col, c] /= d; }
            for (int r = 0; r < n; r++)
            {
                if (r == col) continue;
                double f = m[r, col];
                if (f == 0) continue;
                for (int c = 0; c < n; c++) { m[r, c] -= f * m[col, c]; inverse[r, c] -= f * inverse[col, c]; }
            }
        }
        return true;
    }
}
