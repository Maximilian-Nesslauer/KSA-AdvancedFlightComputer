using System.Numerics;

// The part of Brutal.Numerics that the linked sources use.
namespace Brutal.Numerics;

public struct float2(float x, float y)
{
    public float X = x, Y = y;

    public static float2 Zero => default;

    public static float2 operator +(float2 a, float2 b) => new(a.X + b.X, a.Y + b.Y);
    public static float2 operator -(float2 a, float2 b) => new(a.X - b.X, a.Y - b.Y);
    public static float2 operator *(float2 a, float k) => new(a.X * k, a.Y * k);
    public static float2 operator *(float k, float2 a) => a * k;
    public static float2 operator /(float2 a, float k) => new(a.X / k, a.Y / k);
    public static implicit operator Vector2(float2 a) => new(a.X, a.Y);
    public static implicit operator float2(Vector2 a) => new(a.X, a.Y);
}

public struct float4(float x, float y, float z, float w)
{
    public float X = x, Y = y, Z = z, W = w;

    public static implicit operator Vector4(float4 a) => new(a.X, a.Y, a.Z, a.W);
    public static implicit operator float4(Vector4 a) => new(a.X, a.Y, a.Z, a.W);
}

public struct double3(double x, double y, double z)
{
    public double X = x, Y = y, Z = z;

    public static double3 Zero => default;
    public static double3 UnitX => new(1.0, 0.0, 0.0);
    public static double3 UnitY => new(0.0, 1.0, 0.0);
    public static double3 UnitZ => new(0.0, 0.0, 1.0);

    public readonly double LengthSquared() => Dot(this, this);
    public readonly double Length() => Math.Sqrt(LengthSquared());
    public static double Dot(double3 a, double3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    public static double3 Cross(double3 a, double3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    public static double3 Normalize(double3 a) => a / a.Length();

    /// <summary>Turns the vector by <paramref name="q"/>.</summary>
    public readonly double3 Transform(doubleQuat q)
    {
        var u = new double3(q.X, q.Y, q.Z);
        double3 t = Cross(u, this) * 2.0;
        return this + t * q.W + Cross(u, t);
    }

    public static double3 operator +(double3 a, double3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static double3 operator -(double3 a, double3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static double3 operator -(double3 a) => new(-a.X, -a.Y, -a.Z);
    public static double3 operator *(double3 a, double k) => new(a.X * k, a.Y * k, a.Z * k);
    public static double3 operator *(double k, double3 a) => a * k;
    public static double3 operator /(double3 a, double k) => a * (1.0 / k);
    public static bool operator ==(double3 a, double3 b) => a.Equals(b);
    public static bool operator !=(double3 a, double3 b) => !a.Equals(b);
    public override readonly bool Equals(object? o) => o is double3 b && X == b.X && Y == b.Y && Z == b.Z;
    public override readonly int GetHashCode() => HashCode.Combine(X, Y, Z);
}

public struct doubleQuat(double x, double y, double z, double w)
{
    public double X = x, Y = y, Z = z, W = w;

    public static doubleQuat Identity => new(0.0, 0.0, 0.0, 1.0);

    public readonly doubleQuat Inverse() => new(-X, -Y, -Z, W);

    /// <summary>Turns the unit vectors into <paramref name="a"/>, <paramref name="b"/> and <paramref name="c"/>, which are at right angles.</summary>
    public static doubleQuat FromAxes(double3 a, double3 b, double3 c)
    {
        double w = 1.0 + a.X + b.Y + c.Z, x = 1.0 + a.X - b.Y - c.Z, y = 1.0 - a.X + b.Y - c.Z, z = 1.0 - a.X - b.Y + c.Z;
        double most = Math.Max(Math.Max(w, x), Math.Max(y, z));
        doubleQuat q = most == w ? new(b.Z - c.Y, c.X - a.Z, a.Y - b.X, w) : most == x ? new(x, a.Y + b.X, a.Z + c.X, b.Z - c.Y) : most == y ? new(a.Y + b.X, y, b.Z + c.Y, c.X - a.Z) : new(a.Z + c.X, b.Z + c.Y, z, a.Y - b.X);
        double k = 1.0 / Math.Sqrt(q.X * q.X + q.Y * q.Y + q.Z * q.Z + q.W * q.W);
        return new(q.X * k, q.Y * k, q.Z * k, q.W * k);
    }
}

public static class NumericsExtensions
{
    public static doubleQuat OrIdentity(this doubleQuat? q) => q ?? doubleQuat.Identity;
    public static double3 NormalizeOrZero(this double3 v) => v.Length() is > 0.0 and var l ? v / l : default;
}
