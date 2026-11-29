namespace AdvancedFlightComputer.Features.LaunchTower;

/// <summary>
/// A point or direction in a tower part's assembly frame, in metres. The pure tower code has its own small vector so
/// that it builds without the game's maths library; the game side copies it into a double3 component by component.
/// </summary>
internal readonly record struct TowerVec3(double X, double Y, double Z)
{
    public static readonly TowerVec3 Zero = new(0.0, 0.0, 0.0);

    public double Length() => Math.Sqrt(X * X + Y * Y + Z * Z);

    public static double Dot(TowerVec3 a, TowerVec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    public static TowerVec3 Cross(TowerVec3 a, TowerVec3 b) => new(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);

    public static TowerVec3 operator +(TowerVec3 a, TowerVec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static TowerVec3 operator -(TowerVec3 a, TowerVec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static TowerVec3 operator -(TowerVec3 v) => new(-v.X, -v.Y, -v.Z);
    public static TowerVec3 operator *(TowerVec3 v, double s) => new(v.X * s, v.Y * s, v.Z * s);
    public static TowerVec3 operator *(double s, TowerVec3 v) => new(v.X * s, v.Y * s, v.Z * s);
}

/// <summary>
/// A unit rotation quaternion with the component order and conventions of the game's doubleQuat, checked against
/// Brutal.Numerics and KSA's Double3Ex.Transform: <see cref="AxisAngle"/> turns right-handed about the axis,
/// <see cref="Rotate"/> is the active rotation that double3.Transform(doubleQuat) applies, and
/// <see cref="Then"/>(a, b) is doubleQuat.Concatenate(a, b), which turns by a and then by b. The game side copies
/// X, Y, Z and W across unchanged.
/// </summary>
internal readonly record struct TowerQuat(double X, double Y, double Z, double W)
{
    public static readonly TowerQuat Identity = new(0.0, 0.0, 0.0, 1.0);

    /// <summary>A turn of <paramref name="radians"/> right-handed about the unit <paramref name="axis"/>.</summary>
    public static TowerQuat AxisAngle(TowerVec3 axis, double radians)
    {
        double s = Math.Sin(radians * 0.5);
        return new TowerQuat(axis.X * s, axis.Y * s, axis.Z * s, Math.Cos(radians * 0.5));
    }

    public TowerVec3 Rotate(TowerVec3 v)
    {
        double x2 = X + X, y2 = Y + Y, z2 = Z + Z;
        double wx = W * x2, wy = W * y2, wz = W * z2;
        double xx = X * x2, xy = X * y2, xz = X * z2;
        double yy = Y * y2, yz = Y * z2, zz = Z * z2;
        return new TowerVec3(
            v.X * (1.0 - yy - zz) + v.Y * (xy - wz) + v.Z * (xz + wy),
            v.X * (xy + wz) + v.Y * (1.0 - xx - zz) + v.Z * (yz - wx),
            v.X * (xz - wy) + v.Y * (yz + wx) + v.Z * (1.0 - xx - yy));
    }

    /// <summary>The rotation that turns by <paramref name="first"/> and then by <paramref name="second"/>: the product second * first.</summary>
    public static TowerQuat Then(TowerQuat first, TowerQuat second)
    {
        TowerQuat a = second, b = first;
        return new TowerQuat(
            a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
            a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
            a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W,
            a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z);
    }
}

/// <summary>A rigid displacement of the part frame: rotate by <see cref="R"/> about the origin, then move by <see cref="T"/>.</summary>
internal readonly record struct TowerRigid(TowerQuat R, TowerVec3 T)
{
    public static readonly TowerRigid Identity = new(TowerQuat.Identity, TowerVec3.Zero);

    public TowerVec3 Apply(TowerVec3 point) => R.Rotate(point) + T;

    /// <summary>The displacement that applies <paramref name="first"/> and then <paramref name="second"/>: x' = second(first(x)).</summary>
    public static TowerRigid Then(in TowerRigid first, in TowerRigid second)
        => new(TowerQuat.Then(first.R, second.R), second.R.Rotate(first.T) + second.T);
}

/// <summary>
/// Where the tower's subparts go for a set of actuator values. Each subpart's pose is its rest pose moved by one rigid
/// displacement of the part frame. That displacement is the actuator's own move at its rest geometry, followed by the
/// displacement of the actuator it rides on, so an arm on the carriage swings about a pivot that rides with the
/// carriage. A subpart at rest position p and rest orientation q goes to D.Apply(p) and Then(q, D.R).
/// </summary>
internal static class TowerKinematics
{
    public const double DegToRad = Math.PI / 180.0;

    /// <summary>The actuator's own displacement at <paramref name="value"/>, about <paramref name="pivot"/> for a hinge.</summary>
    public static TowerRigid Own(ActuatorSpec actuator, TowerVec3 pivot, double value)
        => actuator.Kind == ActuatorKind.Translate
            ? new TowerRigid(TowerQuat.Identity, actuator.Axis * value)
            : Hinge(actuator.Axis, pivot, value * DegToRad);

    /// <summary>A turn of <paramref name="radians"/> about the unit <paramref name="axis"/> through <paramref name="pivot"/>: x' = pivot + R(x - pivot).</summary>
    public static TowerRigid Hinge(TowerVec3 axis, TowerVec3 pivot, double radians)
    {
        TowerQuat q = TowerQuat.AxisAngle(axis, radians);
        return new TowerRigid(q, pivot - q.Rotate(pivot));
    }

    /// <summary>The pivot of each actuator: the declared one, or else the subpart's rest position that <paramref name="restPosition"/> gives.</summary>
    public static TowerVec3[] Pivots(IReadOnlyList<ActuatorSpec> actuators, Func<int, TowerVec3> restPosition)
    {
        var pivots = new TowerVec3[actuators.Count];
        for (int i = 0; i < pivots.Length; i++)
            pivots[i] = actuators[i].Pivot ?? restPosition(i);
        return pivots;
    }

    /// <summary>
    /// The displacement of every actuator's subpart. The actuators hold parents before the actuators that ride on
    /// them, which the declaration parser makes sure of, so one pass in order composes each with its parent's.
    /// </summary>
    public static void Compose(ReadOnlySpan<ActuatorSpec> actuators, ReadOnlySpan<TowerVec3> pivots, ReadOnlySpan<double> values, Span<TowerRigid> displacement)
    {
        for (int i = 0; i < actuators.Length; i++)
        {
            TowerRigid own = Own(actuators[i], pivots[i], values[i]);
            int parent = actuators[i].Parent;
            displacement[i] = parent >= 0 && parent < i ? TowerRigid.Then(own, displacement[parent]) : own;
        }
    }
}
