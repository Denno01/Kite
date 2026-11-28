using System.Text.Json;
using System.Text.Json.Serialization;

namespace Kite.Core.Math;

/// <summary>
/// Double-precision unit quaternion, Hamilton convention, components (W, X, Y, Z).
///
/// KITE CONVENTION: an attitude quaternion q rotates vectors from the BODY frame (FRD) to the
/// WORLD frame (NED):  v_world = q.Rotate(v_body),  v_body = q.InverseRotate(v_world).
/// Euler angles use the aerospace ZYX sequence: yaw (psi) about down, then pitch (theta) about the
/// new right axis, then roll (phi) about the new forward axis. Positive roll = right side down,
/// positive pitch = nose up, positive yaw = nose turns clockwise seen from above (towards east from north).
/// Serialized to JSON as [w, x, y, z].
/// </summary>
[JsonConverter(typeof(QuatJsonConverter))]
public readonly struct Quat : IEquatable<Quat>
{
    public readonly double W;
    public readonly double X;
    public readonly double Y;
    public readonly double Z;

    public Quat(double w, double x, double y, double z) { W = w; X = x; Y = y; Z = z; }

    public static readonly Quat Identity = new(1, 0, 0, 0);

    public double Norm => System.Math.Sqrt(W * W + X * X + Y * Y + Z * Z);
    public bool IsFinite => double.IsFinite(W) && double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);
    public Vec3 Vector => new(X, Y, Z);

    public Quat Normalized()
    {
        double n = Norm;
        return n > 1e-12 ? new Quat(W / n, X / n, Y / n, Z / n) : Identity;
    }

    /// <summary>Same rotation with W &gt;= 0 (the short way round).</summary>
    public Quat Canonical() => W < 0 ? new Quat(-W, -X, -Y, -Z) : this;

    public Quat Conjugate() => new(W, -X, -Y, -Z);
    /// <summary>Inverse of a unit quaternion (equal to the conjugate).</summary>
    public Quat Inverse() => Conjugate();

    /// <summary>Hamilton product a*b: first rotate by b, then by a (when used as body-to-world chains: a = parent, b = child).</summary>
    public static Quat operator *(Quat a, Quat b) => new(
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

    /// <summary>Rotates v by this quaternion (body to world for an attitude quaternion).</summary>
    public Vec3 Rotate(Vec3 v)
    {
        // t = 2 * (u x v); v' = v + w*t + u x t
        var u = new Vec3(X, Y, Z);
        var t = 2.0 * Vec3.Cross(u, v);
        return v + W * t + Vec3.Cross(u, t);
    }

    /// <summary>Rotates v by the inverse of this quaternion (world to body for an attitude quaternion).</summary>
    public Vec3 InverseRotate(Vec3 v) => Conjugate().Rotate(v);

    public static Quat FromAxisAngle(Vec3 axis, double angle)
    {
        var n = axis.Normalized();
        double h = 0.5 * angle;
        double s = System.Math.Sin(h);
        return new Quat(System.Math.Cos(h), n.X * s, n.Y * s, n.Z * s);
    }

    /// <summary>Quaternion from a rotation vector (axis * angle, radians). Exact exponential map.</summary>
    public static Quat FromRotationVector(Vec3 r)
    {
        double angle = r.Length;
        if (angle < 1e-9)
        {
            // second-order small angle approximation, then normalise
            return new Quat(1.0 - angle * angle / 8.0, 0.5 * r.X, 0.5 * r.Y, 0.5 * r.Z).Normalized();
        }
        double h = 0.5 * angle;
        double s = System.Math.Sin(h) / angle;
        return new Quat(System.Math.Cos(h), r.X * s, r.Y * s, r.Z * s);
    }

    /// <summary>Rotation vector (axis * angle) of the shortest equivalent rotation. Angle in [0, pi].</summary>
    public Vec3 ToRotationVector()
    {
        var q = Canonical();
        var v = new Vec3(q.X, q.Y, q.Z);
        double s = v.Length;
        if (s < 1e-9) return 2.0 * v / System.Math.Max(q.W, 1e-12);
        double angle = 2.0 * System.Math.Atan2(s, q.W);
        return v * (angle / s);
    }

    /// <summary>
    /// Integrates a BODY-frame angular velocity over dt: q_next = q * exp(0.5 * omega * dt).
    /// </summary>
    public Quat IntegrateBodyRate(Vec3 omegaBody, double dt) => (this * FromRotationVector(omegaBody * dt)).Normalized();

    /// <summary>Builds an attitude from aerospace ZYX Euler angles (radians).</summary>
    public static Quat FromEuler(double roll, double pitch, double yaw)
    {
        double cr = System.Math.Cos(roll * 0.5), sr = System.Math.Sin(roll * 0.5);
        double cp = System.Math.Cos(pitch * 0.5), sp = System.Math.Sin(pitch * 0.5);
        double cy = System.Math.Cos(yaw * 0.5), sy = System.Math.Sin(yaw * 0.5);
        return new Quat(
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy);
    }

    /// <summary>Euler angles (roll, pitch, yaw) in radians, ZYX sequence. Returned as Vec3(roll, pitch, yaw).</summary>
    public Vec3 ToEuler()
    {
        double roll = System.Math.Atan2(2.0 * (W * X + Y * Z), 1.0 - 2.0 * (X * X + Y * Y));
        double sinp = System.Math.Clamp(2.0 * (W * Y - Z * X), -1.0, 1.0);
        double pitch = System.Math.Asin(sinp);
        double yaw = System.Math.Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));
        return new Vec3(roll, pitch, yaw);
    }

    /// <summary>Yaw (heading) angle in radians, (-pi, pi], 0 = north, +pi/2 = east.</summary>
    public double Yaw => System.Math.Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));

    /// <summary>Pure yaw rotation about the world down axis.</summary>
    public static Quat FromYaw(double yaw) => new(System.Math.Cos(0.5 * yaw), 0, 0, System.Math.Sin(0.5 * yaw));

    /// <summary>
    /// Tilt angle: angle between the body down axis and the world down axis (radians, 0 = level).
    /// </summary>
    public double TiltAngle
    {
        get
        {
            // body z axis expressed in world: third column of R
            double zz = 1.0 - 2.0 * (X * X + Y * Y);
            return System.Math.Acos(System.Math.Clamp(zz, -1.0, 1.0));
        }
    }

    /// <summary>
    /// Shortest-arc rotation that takes unit vector <paramref name="from"/> to unit vector <paramref name="to"/>.
    /// </summary>
    public static Quat FromTwoVectors(Vec3 from, Vec3 to)
    {
        var a = from.Normalized();
        var b = to.Normalized();
        double d = Vec3.Dot(a, b);
        if (d < -1.0 + 1e-9)
        {
            // opposite vectors: rotate 180 deg about any axis orthogonal to a
            var axis = Vec3.Cross(Vec3.UnitX, a);
            if (axis.LengthSquared < 1e-12) axis = Vec3.Cross(Vec3.UnitY, a);
            return FromAxisAngle(axis, System.Math.PI);
        }
        var c = Vec3.Cross(a, b);
        return new Quat(1.0 + d, c.X, c.Y, c.Z).Normalized();
    }

    /// <summary>Rotation matrix R such that R * v = Rotate(v).</summary>
    public Mat3 ToMatrix()
    {
        double xx = X * X, yy = Y * Y, zz = Z * Z;
        double xy = X * Y, xz = X * Z, yz = Y * Z;
        double wx = W * X, wy = W * Y, wz = W * Z;
        return new Mat3(
            1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy),
            2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx),
            2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy));
    }

    /// <summary>Quaternion from a proper rotation matrix (Shepperd's method).</summary>
    public static Quat FromMatrix(Mat3 m)
    {
        double tr = m.M00 + m.M11 + m.M22;
        Quat q;
        if (tr > 0)
        {
            double s = System.Math.Sqrt(tr + 1.0) * 2.0;
            q = new Quat(0.25 * s, (m.M21 - m.M12) / s, (m.M02 - m.M20) / s, (m.M10 - m.M01) / s);
        }
        else if (m.M00 > m.M11 && m.M00 > m.M22)
        {
            double s = System.Math.Sqrt(1.0 + m.M00 - m.M11 - m.M22) * 2.0;
            q = new Quat((m.M21 - m.M12) / s, 0.25 * s, (m.M01 + m.M10) / s, (m.M02 + m.M20) / s);
        }
        else if (m.M11 > m.M22)
        {
            double s = System.Math.Sqrt(1.0 + m.M11 - m.M00 - m.M22) * 2.0;
            q = new Quat((m.M02 - m.M20) / s, (m.M01 + m.M10) / s, 0.25 * s, (m.M12 + m.M21) / s);
        }
        else
        {
            double s = System.Math.Sqrt(1.0 + m.M22 - m.M00 - m.M11) * 2.0;
            q = new Quat((m.M10 - m.M01) / s, (m.M02 + m.M20) / s, (m.M12 + m.M21) / s, 0.25 * s);
        }
        return q.Normalized();
    }

    /// <summary>Angle (radians, [0, pi]) of the rotation between two attitudes.</summary>
    public static double AngleBetween(Quat a, Quat b) => (a.Conjugate() * b).ToRotationVector().Length;

    public static double Dot(Quat a, Quat b) => a.W * b.W + a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    /// <summary>Spherical linear interpolation.</summary>
    public static Quat Slerp(Quat a, Quat b, double t)
    {
        double d = Dot(a, b);
        if (d < 0) { b = new Quat(-b.W, -b.X, -b.Y, -b.Z); d = -d; }
        if (d > 0.9995)
            return new Quat(a.W + t * (b.W - a.W), a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y), a.Z + t * (b.Z - a.Z)).Normalized();
        double theta0 = System.Math.Acos(d);
        double theta = theta0 * t;
        double s0 = System.Math.Cos(theta) - d * System.Math.Sin(theta) / System.Math.Sin(theta0);
        double s1 = System.Math.Sin(theta) / System.Math.Sin(theta0);
        return new Quat(s0 * a.W + s1 * b.W, s0 * a.X + s1 * b.X, s0 * a.Y + s1 * b.Y, s0 * a.Z + s1 * b.Z);
    }

    public bool Equals(Quat other) => W.Equals(other.W) && X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);
    public override bool Equals(object? obj) => obj is Quat q && Equals(q);
    public override int GetHashCode() => HashCode.Combine(W, X, Y, Z);
    public static bool operator ==(Quat a, Quat b) => a.Equals(b);
    public static bool operator !=(Quat a, Quat b) => !a.Equals(b);
    public override string ToString() => FormattableString.Invariant($"[{W:F4}, {X:F4}, {Y:F4}, {Z:F4}]");
}

/// <summary>JSON converter: Quat to and from [w, x, y, z].</summary>
public sealed class QuatJsonConverter : JsonConverter<Quat>
{
    public override Quat Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
    {
        if (reader.TokenType != JsonTokenType.StartArray) throw new JsonException("Quat must be an array [w,x,y,z]");
        Span<double> v = stackalloc double[4];
        int i = 0;
        while (reader.Read() && reader.TokenType != JsonTokenType.EndArray)
        {
            if (i >= 4) throw new JsonException("Quat array has more than 4 elements");
            v[i++] = reader.GetDouble();
        }
        if (i != 4) throw new JsonException("Quat array must have exactly 4 elements");
        return new Quat(v[0], v[1], v[2], v[3]);
    }

    public override void Write(Utf8JsonWriter writer, Quat value, JsonSerializerOptions options)
    {
        writer.WriteStartArray();
        writer.WriteNumberValue(value.W);
        writer.WriteNumberValue(value.X);
        writer.WriteNumberValue(value.Y);
        writer.WriteNumberValue(value.Z);
        writer.WriteEndArray();
    }
}
