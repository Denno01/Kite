using System.Runtime.CompilerServices;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace Kite.Core.Math;

/// <summary>
/// Double-precision 3D vector. Meaning of the components depends on the frame:
/// world frame = NED (X north, Y east, Z down); body frame = FRD (X forward, Y right, Z down).
/// Serialized to JSON as a 3-element array [x, y, z].
/// </summary>
[JsonConverter(typeof(Vec3JsonConverter))]
public readonly struct Vec3 : IEquatable<Vec3>
{
    public readonly double X;
    public readonly double Y;
    public readonly double Z;

    public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }

    public static readonly Vec3 Zero = new(0, 0, 0);
    public static readonly Vec3 UnitX = new(1, 0, 0);
    public static readonly Vec3 UnitY = new(0, 1, 0);
    public static readonly Vec3 UnitZ = new(0, 0, 1);

    /// <summary>NED aliases.</summary>
    public double North => X;
    public double East => Y;
    public double Down => Z;

    public double this[int i] => i switch { 0 => X, 1 => Y, 2 => Z, _ => throw new ArgumentOutOfRangeException(nameof(i)) };

    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator -(Vec3 a) => new(-a.X, -a.Y, -a.Z);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator *(Vec3 a, double s) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator *(double s, Vec3 a) => new(a.X * s, a.Y * s, a.Z * s);
    [MethodImpl(MethodImplOptions.AggressiveInlining)] public static Vec3 operator /(Vec3 a, double s) => new(a.X / s, a.Y / s, a.Z / s);
    public static bool operator ==(Vec3 a, Vec3 b) => a.Equals(b);
    public static bool operator !=(Vec3 a, Vec3 b) => !a.Equals(b);

    /// <summary>Component-wise product.</summary>
    public static Vec3 Mul(Vec3 a, Vec3 b) => new(a.X * b.X, a.Y * b.Y, a.Z * b.Z);
    /// <summary>Component-wise division.</summary>
    public static Vec3 Div(Vec3 a, Vec3 b) => new(a.X / b.X, a.Y / b.Y, a.Z / b.Z);

    public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static Vec3 Cross(Vec3 a, Vec3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    public double LengthSquared => X * X + Y * Y + Z * Z;
    public double Length => System.Math.Sqrt(LengthSquared);
    /// <summary>Length of the horizontal (X,Y) part. In NED this is the horizontal distance/speed.</summary>
    public double HorizontalLength => System.Math.Sqrt(X * X + Y * Y);
    /// <summary>Horizontal (X,Y) part as a 2D vector.</summary>
    public Vec2 Horizontal => new(X, Y);

    /// <summary>Unit vector, or Zero if the length is (nearly) zero.</summary>
    public Vec3 Normalized()
    {
        double l = Length;
        return l > 1e-12 ? this / l : Zero;
    }

    /// <summary>Returns this vector scaled so its length is at most <paramref name="maxLength"/>.</summary>
    public Vec3 ClampLength(double maxLength)
    {
        double l = Length;
        return l > maxLength && l > 1e-12 ? this * (maxLength / l) : this;
    }

    /// <summary>Clamps only the horizontal (X,Y) magnitude, keeping Z untouched.</summary>
    public Vec3 ClampHorizontal(double maxLength)
    {
        double l = HorizontalLength;
        if (l <= maxLength || l < 1e-12) return this;
        double s = maxLength / l;
        return new Vec3(X * s, Y * s, Z);
    }

    public Vec3 WithX(double x) => new(x, Y, Z);
    public Vec3 WithY(double y) => new(X, y, Z);
    public Vec3 WithZ(double z) => new(X, Y, z);

    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);

    public static Vec3 Lerp(Vec3 a, Vec3 b, double t) => a + (b - a) * t;
    public static double Distance(Vec3 a, Vec3 b) => (a - b).Length;

    public bool Equals(Vec3 other) => X.Equals(other.X) && Y.Equals(other.Y) && Z.Equals(other.Z);
    public override bool Equals(object? obj) => obj is Vec3 v && Equals(v);
    public override int GetHashCode() => HashCode.Combine(X, Y, Z);
    public override string ToString() => FormattableString.Invariant($"({X:F3}, {Y:F3}, {Z:F3})");
}

/// <summary>JSON converter: Vec3 to and from [x, y, z].</summary>
public sealed class Vec3JsonConverter : JsonConverter<Vec3>
{
    public override Vec3 Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
    {
        if (reader.TokenType != JsonTokenType.StartArray) throw new JsonException("Vec3 must be an array [x,y,z]");
        Span<double> v = stackalloc double[3];
        int i = 0;
        while (reader.Read() && reader.TokenType != JsonTokenType.EndArray)
        {
            if (i >= 3) throw new JsonException("Vec3 array has more than 3 elements");
            v[i++] = reader.GetDouble();
        }
        if (i != 3) throw new JsonException("Vec3 array must have exactly 3 elements");
        return new Vec3(v[0], v[1], v[2]);
    }

    public override void Write(Utf8JsonWriter writer, Vec3 value, JsonSerializerOptions options)
    {
        writer.WriteStartArray();
        writer.WriteNumberValue(value.X);
        writer.WriteNumberValue(value.Y);
        writer.WriteNumberValue(value.Z);
        writer.WriteEndArray();
    }
}
