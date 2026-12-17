namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>
/// BANK TO TURN IN A BOOSTER'S GLIDE (2026-12-12), kept game-free so the offline checks build it. The held wing (body +Y, the lateral fin pair and the catch pins)
/// is laid square to the plane the angle of attack is in - the commanded axis and the airflow - not level to the horizon: with the lift tilted sideways a level
/// wing leaves the airflow across the fins at a slant.
///  WHY. Super Heavy's three grid fins (a lateral pair, A and B, and C on the back) are symmetric about one plane only, the one through C and the axis. In that
///  plane the air rolls the booster not at all; across it the fins roll it hard. On 2026-12-12 16:31 entry guidance tilted the glide's lift sideways from 42 km
///  (onto the catch's approach line), the level wing put ~5 deg of the 7 deg angle of attack across the fins, and the air rolled the booster with 1.5 MN m at
///  25 km and 3.4 MN m at 12 km against an RCS of 0.27: it spun at 130 deg/s. The 15:27 flight, whose lift stayed in the plane, held its roll to 9 km.
///  The wing keeps the side of the level wing (the bank stays within 90 deg of level), so the lift stays on the side the glide already flies it; under
///  <see cref="StartDeg"/> of angle of attack there is no plane to bank to and the level wing stands, blended in up to <see cref="FullDeg"/>.
/// </summary>
internal static class GlideBankRules
{
    /// <summary>Angle of attack, deg, under which the wing stays level, and from which it banks fully.</summary>
    public const double StartDeg = 0.5, FullDeg = 2.0;

    /// <summary>The fastest the banked wing turns about the axis, deg/s.</summary>
    public const double RateDegS = 10.0;

    /// <summary>
    /// The wing for a commanded <paramref name="axis"/> (unit) in an airflow along <paramref name="air"/> (the air's velocity relative to the craft, any length),
    /// from the <paramref name="level"/> wing: unit and square to the axis, or the level wing (laid square to the axis) where the bank is undefined.
    /// </summary>
    public static (double X, double Y, double Z) Wing((double X, double Y, double Z) axis, (double X, double Y, double Z) air, (double X, double Y, double Z) level)
    {
        var levelPerp = Normalize(Sub(level, Scale(axis, Dot(level, axis))));
        if (Length(levelPerp) < 0.5)
            return level;
        double airLen = Length(air);
        if (!(airLen > 1e-9))
            return levelPerp;
        // The plane of the angle of attack holds the axis and the airflow; its normal, axis x air, has length sin(angle between them), the angle of attack's sine whether the axis points into the air or away from it.
        var n = Cross(axis, Scale(air, 1.0 / airLen));
        double s = Length(n);
        double aoaDeg = Math.Asin(Math.Min(s, 1.0)) * 180.0 / Math.PI;
        double w = Math.Clamp((aoaDeg - StartDeg) / (FullDeg - StartDeg), 0.0, 1.0);
        if (w <= 0.0)
            return levelPerp;
        var nh = Scale(n, 1.0 / s);
        if (Dot(nh, levelPerp) < 0.0)
            nh = Scale(nh, -1.0);
        var wing = Normalize(Add(Scale(levelPerp, 1.0 - w), Scale(nh, w)));
        return Length(wing) > 0.5 ? wing : levelPerp;
    }

    /// <summary>
    /// The roll's weight in the glide's fin and RCS allocation (AttitudeController.Settings.RollPriority) for a roll error of <paramref name="rollErrDeg"/> from the
    /// steered wing: <see cref="RollPriorityCalm"/> within <see cref="RollPriorityRampFromDeg"/>, rising linearly to <see cref="RollPriorityFirst"/> at
    /// <see cref="RollPriorityRampToDeg"/>.
    ///  WHY BOTH (2026-12-12). At a fixed 0.3-4 the fins' pitch pair on its stops gave about 6.5 N m of pitch for each N m of roll the wrong way and the roll went
    ///  (15:27, 16:31). At a fixed 25 (16:46, banked, roll held to the ground) the fins' small modelled pitch-roll coupling froze the pitch pair on its stops: the
    ///  plan asked 2 deg of angle of attack and the booster flew 8 for 20 s, and the glide left its plan. Roll first only while the roll is actually going.
    /// </summary>
    public static double RollPriority(double rollErrDeg)
    {
        double e = Math.Abs(rollErrDeg);
        if (!double.IsFinite(e))
            return RollPriorityCalm;
        double t = Math.Clamp((e - RollPriorityRampFromDeg) / (RollPriorityRampToDeg - RollPriorityRampFromDeg), 0.0, 1.0);
        return RollPriorityCalm + t * (RollPriorityFirst - RollPriorityCalm);
    }

    public const double RollPriorityCalm = 4.0, RollPriorityFirst = 25.0, RollPriorityRampFromDeg = 5.0, RollPriorityRampToDeg = 15.0;

    /// <summary>The wing turned from <paramref name="last"/> towards <paramref name="want"/> about <paramref name="axis"/> by at most <paramref name="maxRad"/>, both laid square to the axis first.</summary>
    public static (double X, double Y, double Z) Slew((double X, double Y, double Z) axis, (double X, double Y, double Z) last, (double X, double Y, double Z) want, double maxRad)
    {
        var l = Normalize(Sub(last, Scale(axis, Dot(last, axis))));
        var g = Normalize(Sub(want, Scale(axis, Dot(want, axis))));
        if (Length(g) < 0.5)
            return l;
        if (Length(l) < 0.5)
            return g;
        double turn = Math.Atan2(Dot(Cross(l, g), axis), Dot(l, g));
        double a = Math.Clamp(turn, -maxRad, maxRad);
        double c = Math.Cos(a), sn = Math.Sin(a);
        // Rodrigues about the unit axis; l is square to it.
        return Normalize(Add(Scale(l, c), Scale(Cross(axis, l), sn)));
    }

    /// <summary>The angle, deg, of the airflow across the fins' plane of symmetry: the air's part along the body's +Y (the wing laid square to the axis, as the steering lays it). Zero when the angle of attack lies in the plane square to the wing.</summary>
    public static double CrossFinDeg((double X, double Y, double Z) axis, (double X, double Y, double Z) air, (double X, double Y, double Z) wing)
    {
        double airLen = Length(air);
        var y = Normalize(Sub(wing, Scale(axis, Dot(wing, axis))));
        if (!(airLen > 1e-9) || Length(y) < 0.5)
            return 0.0;
        var a = Scale(air, 1.0 / airLen);
        return Math.Asin(Math.Clamp(Dot(a, y), -1.0, 1.0)) * 180.0 / Math.PI;
    }

    private static (double X, double Y, double Z) Add((double X, double Y, double Z) a, (double X, double Y, double Z) b) => (a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    private static (double X, double Y, double Z) Sub((double X, double Y, double Z) a, (double X, double Y, double Z) b) => (a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    private static (double X, double Y, double Z) Scale((double X, double Y, double Z) a, double k) => (a.X * k, a.Y * k, a.Z * k);
    private static double Dot((double X, double Y, double Z) a, (double X, double Y, double Z) b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
    private static (double X, double Y, double Z) Cross((double X, double Y, double Z) a, (double X, double Y, double Z) b)
        => (a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
    private static double Length((double X, double Y, double Z) a) => Math.Sqrt(Dot(a, a));
    private static (double X, double Y, double Z) Normalize((double X, double Y, double Z) a)
    {
        double l = Length(a);
        return l > 1e-12 ? Scale(a, 1.0 / l) : (0.0, 0.0, 0.0);
    }
}
