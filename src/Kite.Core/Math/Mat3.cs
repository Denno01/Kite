namespace Kite.Core.Math;

/// <summary>Row-major 3x3 double matrix (Mrc = row r, column c).</summary>
public readonly struct Mat3
{
    public readonly double M00, M01, M02;
    public readonly double M10, M11, M12;
    public readonly double M20, M21, M22;

    public Mat3(double m00, double m01, double m02,
                double m10, double m11, double m12,
                double m20, double m21, double m22)
    {
        M00 = m00; M01 = m01; M02 = m02;
        M10 = m10; M11 = m11; M12 = m12;
        M20 = m20; M21 = m21; M22 = m22;
    }

    public static readonly Mat3 Identity = new(1, 0, 0, 0, 1, 0, 0, 0, 1);
    public static readonly Mat3 ZeroMatrix = new(0, 0, 0, 0, 0, 0, 0, 0, 0);

    public static Mat3 Diagonal(double a, double b, double c) => new(a, 0, 0, 0, b, 0, 0, 0, c);
    public static Mat3 Diagonal(Vec3 d) => Diagonal(d.X, d.Y, d.Z);

    public static Mat3 FromColumns(Vec3 c0, Vec3 c1, Vec3 c2) => new(
        c0.X, c1.X, c2.X,
        c0.Y, c1.Y, c2.Y,
        c0.Z, c1.Z, c2.Z);

    public static Mat3 FromRows(Vec3 r0, Vec3 r1, Vec3 r2) => new(
        r0.X, r0.Y, r0.Z,
        r1.X, r1.Y, r1.Z,
        r2.X, r2.Y, r2.Z);

    public Vec3 Row0 => new(M00, M01, M02);
    public Vec3 Row1 => new(M10, M11, M12);
    public Vec3 Row2 => new(M20, M21, M22);
    public Vec3 Col0 => new(M00, M10, M20);
    public Vec3 Col1 => new(M01, M11, M21);
    public Vec3 Col2 => new(M02, M12, M22);

    public static Vec3 operator *(Mat3 m, Vec3 v) => new(
        m.M00 * v.X + m.M01 * v.Y + m.M02 * v.Z,
        m.M10 * v.X + m.M11 * v.Y + m.M12 * v.Z,
        m.M20 * v.X + m.M21 * v.Y + m.M22 * v.Z);

    public static Mat3 operator *(Mat3 a, Mat3 b) => FromColumns(a * b.Col0, a * b.Col1, a * b.Col2);

    public static Mat3 operator *(Mat3 a, double s) => new(
        a.M00 * s, a.M01 * s, a.M02 * s,
        a.M10 * s, a.M11 * s, a.M12 * s,
        a.M20 * s, a.M21 * s, a.M22 * s);

    public static Mat3 operator +(Mat3 a, Mat3 b) => new(
        a.M00 + b.M00, a.M01 + b.M01, a.M02 + b.M02,
        a.M10 + b.M10, a.M11 + b.M11, a.M12 + b.M12,
        a.M20 + b.M20, a.M21 + b.M21, a.M22 + b.M22);

    public Mat3 Transpose() => new(M00, M10, M20, M01, M11, M21, M02, M12, M22);

    public double Determinant =>
        M00 * (M11 * M22 - M12 * M21) - M01 * (M10 * M22 - M12 * M20) + M02 * (M10 * M21 - M11 * M20);

    public Mat3 Inverse()
    {
        double det = Determinant;
        if (System.Math.Abs(det) < 1e-15) throw new InvalidOperationException("Mat3 is singular");
        double inv = 1.0 / det;
        return new Mat3(
            (M11 * M22 - M12 * M21) * inv, (M02 * M21 - M01 * M22) * inv, (M01 * M12 - M02 * M11) * inv,
            (M12 * M20 - M10 * M22) * inv, (M00 * M22 - M02 * M20) * inv, (M02 * M10 - M00 * M12) * inv,
            (M10 * M21 - M11 * M20) * inv, (M01 * M20 - M00 * M21) * inv, (M00 * M11 - M01 * M10) * inv);
    }

    /// <summary>Skew-symmetric matrix [v]x such that [v]x * w = v x w.</summary>
    public static Mat3 Skew(Vec3 v) => new(0, -v.Z, v.Y, v.Z, 0, -v.X, -v.Y, v.X, 0);
}
