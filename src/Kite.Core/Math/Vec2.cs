using System.Text.Json;
using System.Text.Json.Serialization;

namespace Kite.Core.Math;

/// <summary>
/// Double-precision 2D vector, used for horizontal geometry. In the world frame X = north, Y = east.
/// Serialized to JSON as [x, y].
/// </summary>
[JsonConverter(typeof(Vec2JsonConverter))]
public readonly struct Vec2 : IEquatable<Vec2>
{
    public readonly double X;
    public readonly double Y;

    public Vec2(double x, double y) { X = x; Y = y; }

    public static readonly Vec2 Zero = new(0, 0);

    public static Vec2 operator +(Vec2 a, Vec2 b) => new(a.X + b.X, a.Y + b.Y);
    public static Vec2 operator -(Vec2 a, Vec2 b) => new(a.X - b.X, a.Y - b.Y);
    public static Vec2 operator -(Vec2 a) => new(-a.X, -a.Y);
    public static Vec2 operator *(Vec2 a, double s) => new(a.X * s, a.Y * s);
    public static Vec2 operator *(double s, Vec2 a) => new(a.X * s, a.Y * s);
    public static Vec2 operator /(Vec2 a, double s) => new(a.X / s, a.Y / s);
    public static bool operator ==(Vec2 a, Vec2 b) => a.Equals(b);
    public static bool operator !=(Vec2 a, Vec2 b) => !a.Equals(b);

    public static double Dot(Vec2 a, Vec2 b) => a.X * b.X + a.Y * b.Y;
    /// <summary>2D cross product (z component of the 3D cross product).</summary>
    public static double Cross(Vec2 a, Vec2 b) => a.X * b.Y - a.Y * b.X;

    public double LengthSquared => X * X + Y * Y;
    public double Length => System.Math.Sqrt(LengthSquared);
    public Vec2 Normalized() { double l = Length; return l > 1e-12 ? this / l : Zero; }
    public Vec2 ClampLength(double max) { double l = Length; return l > max && l > 1e-12 ? this * (max / l) : this; }
    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y);

    /// <summary>Lifts to 3D with the given Z (down) component.</summary>
    public Vec3 ToVec3(double z = 0) => new(X, Y, z);

    public static double Distance(Vec2 a, Vec2 b) => (a - b).Length;

    public bool Equals(Vec2 other) => X.Equals(other.X) && Y.Equals(other.Y);
    public override bool Equals(object? obj) => obj is Vec2 v && Equals(v);
    public override int GetHashCode() => HashCode.Combine(X, Y);
    public override string ToString() => FormattableString.Invariant($"({X:F3}, {Y:F3})");
}

/// <summary>JSON converter: Vec2 to and from [x, y].</summary>
public sealed class Vec2JsonConverter : JsonConverter<Vec2>
{
    public override Vec2 Read(ref Utf8JsonReader reader, Type typeToConvert, JsonSerializerOptions options)
    {
        if (reader.TokenType != JsonTokenType.StartArray) throw new JsonException("Vec2 must be an array [x,y]");
        Span<double> v = stackalloc double[2];
        int i = 0;
        while (reader.Read() && reader.TokenType != JsonTokenType.EndArray)
        {
            if (i >= 2) throw new JsonException("Vec2 array has more than 2 elements");
            v[i++] = reader.GetDouble();
        }
        if (i != 2) throw new JsonException("Vec2 array must have exactly 2 elements");
        return new Vec2(v[0], v[1]);
    }

    public override void Write(Utf8JsonWriter writer, Vec2 value, JsonSerializerOptions options)
    {
        writer.WriteStartArray();
        writer.WriteNumberValue(value.X);
        writer.WriteNumberValue(value.Y);
        writer.WriteEndArray();
    }
}
