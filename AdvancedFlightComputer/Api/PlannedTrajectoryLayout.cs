using System;

namespace AdvancedFlightComputer.Api;

/// <summary>
/// The layout of the buffer <see cref="PlannedTrajectories"/> hands out, and the packing of it. Game-free, so the offline checks build it.
/// <para>
/// One flat array of doubles per plan: a header of <see cref="HeaderLength"/> values, then Count samples of <see cref="Stride"/> values each, sample k starting at
/// HeaderLength + Stride * k. A reader indexes by the lengths the buffer itself gives (header values 1 and 2) and checks only the minimums, because fields are only ever
/// appended within a schema version: new header fields go in before HeaderLength grows, new sample fields before Stride grows.
/// </para>
/// <para>
/// Frame: east-north-up at the site the plan was solved for, origin on the site at its landing height (<see cref="HOriginHeight"/> above the body's mean radius). The
/// axes are given in the body-fixed frame (CCF) in the header, so a reader fixed to the ground maps samples with constant rotations. Velocity is relative to the
/// rotating surface, and acceleration is the total in that rotating frame, gravity included. Times are absolute sim seconds (Universe.GetElapsedSeconds).
/// </para>
/// </summary>
public static class PlannedTrajectoryLayout
{
    /// <summary>The schema version, header value 0. A breaking change bumps it.</summary>
    public const int SchemaVersion = 1;

    /// <summary>A plan not confirmed for this long of sim time is no longer handed out, s (<see cref="PlannedTrajectories.Get"/>).</summary>
    public const double StaleAfterS = 0.5;

    /// <summary>Whether a plan confirmed at <paramref name="confirmedAt"/> is still handed out at <paramref name="now"/>: within <see cref="StaleAfterS"/>, and not from a clock that has since gone back (a save load).</summary>
    internal static bool Fresh(double confirmedAt, double now)
        => double.IsFinite(confirmedAt) && now - confirmedAt <= StaleAfterS && now >= confirmedAt - 1.0;

    /// <summary>Doubles in the v1 header; samples start here. A later v1 buffer may have a longer header.</summary>
    public const int HeaderLength = 32;

    /// <summary>Doubles per sample in v1. A later v1 buffer may have longer samples.</summary>
    public const int Stride = 17;

    // ----- Header, index: meaning -----
    public const int HSchemaVersion = 0;
    public const int HHeaderLength = 1;
    public const int HStride = 2;
    /// <summary>Samples, at least 2.</summary>
    public const int HCount = 3;
    /// <summary>Process-unique id, strictly increasing with each new plan. A new id does not mean a discontinuity: consecutive plans of a model-predictive solver are close.</summary>
    public const int HPlanId = 4;
    /// <summary>Which planner made the plan: <see cref="SourceTouchdown"/>, <see cref="SourceEntry"/>, <see cref="SourceGfold"/>.</summary>
    public const int HSource = 5;
    /// <summary>Bit flags, <see cref="FlagNose"/> and on.</summary>
    public const int HFlags = 6;
    /// <summary>Sim time at which the plan began to be flown.</summary>
    public const int HAdoptedAt = 7;
    /// <summary>Time of sample 0.</summary>
    public const int HValidFrom = 8;
    /// <summary>Time of the last sample. The plan says nothing past it.</summary>
    public const int HValidUntil = 9;
    /// <summary>Sim time of ignition, NaN for none in the plan. Accelerations jump here, so a reader does not blend across it.</summary>
    public const int HIgnitionTime = 10;
    /// <summary>The body's mean radius, m, to check against the reader's own body.</summary>
    public const int HBodyMeanRadius = 11;
    /// <summary>Latitude and longitude of the site the plan was solved for, degrees.</summary>
    public const int HSiteLatDeg = 12;
    public const int HSiteLonDeg = 13;
    /// <summary>Height of the frame's origin above the body's mean radius, m: the terrain, a fixed deck, or a catch point.</summary>
    public const int HOriginHeight = 14;
    /// <summary>The origin in CCF, m, three values.</summary>
    public const int HOriginCcf = 15;
    /// <summary>The frame's east axis in CCF, a unit vector of three values.</summary>
    public const int HEastCcf = 18;
    /// <summary>The frame's north axis in CCF.</summary>
    public const int HNorthCcf = 21;
    /// <summary>The frame's up axis in CCF.</summary>
    public const int HUpCcf = 24;
    /// <summary>The point the plan steers the centre of mass to, in the frame, three values, NaN when the planner has none.</summary>
    public const int HAimEnu = 27;
    // 30 and 31 are reserved (NaN).

    // ----- Sample, offset: meaning -----
    /// <summary>Absolute sim time, s, strictly increasing along the samples.</summary>
    public const int SimTime = 0;
    /// <summary>Centre of mass from the origin, m, three values.</summary>
    public const int SPosition = 1;
    /// <summary>Velocity relative to the surface, m/s, three values.</summary>
    public const int SVelocity = 4;
    /// <summary>Total acceleration in the rotating frame, gravity included, m/s^2, three values.</summary>
    public const int SAcceleration = 7;
    /// <summary>The craft's body +X (its long axis) as a unit vector, three values, NaN without <see cref="FlagNose"/>.</summary>
    public const int SNose = 10;
    /// <summary>The craft's body +Y as a unit vector, three values, NaN without <see cref="FlagBodyY"/>. Body Z is nose x bodyY.</summary>
    public const int SBodyY = 13;
    /// <summary>Mass, kg.</summary>
    public const int SMass = 16;

    // ----- Sources -----
    /// <summary>The touchdown planner (6-DOF SCvx).</summary>
    public const int SourceTouchdown = 1;
    /// <summary>The entry glide and burn planner (3-DOF SCvx). Not published in v1.</summary>
    public const int SourceEntry = 2;
    /// <summary>The G-FOLD descent planner.</summary>
    public const int SourceGfold = 3;

    // ----- Flags -----
    /// <summary>The samples carry the nose axis.</summary>
    public const int FlagNose = 1 << 0;
    /// <summary>The samples carry body +Y as well, so the full attitude.</summary>
    public const int FlagBodyY = 1 << 1;
    /// <summary>The acceleration is the planner's own; without it, it is a finite difference of the sampled velocities.</summary>
    public const int FlagPlannerAcceleration = 1 << 2;
    /// <summary>The plan is an old one flown open loop while the planner starts again; expect a jump at the next plan.</summary>
    public const int FlagOpenLoop = 1 << 3;
    /// <summary>The plan ends on its aim point, nearly at rest.</summary>
    public const int FlagEndsOnAim = 1 << 4;

    /// <summary>The fields of a header that the planner fills, in the layout's order. Vectors are three values each, in CCF (origin and axes) or in the frame (aim).</summary>
    internal readonly record struct Header(
        long PlanId,
        int Source,
        int Flags,
        double AdoptedAt,
        double IgnitionTime,
        double BodyMeanRadius,
        double SiteLatDeg,
        double SiteLonDeg,
        double OriginHeight,
        (double X, double Y, double Z) OriginCcf,
        (double X, double Y, double Z) EastCcf,
        (double X, double Y, double Z) NorthCcf,
        (double X, double Y, double Z) UpCcf,
        (double X, double Y, double Z) AimEnu);

    /// <summary>
    /// The buffer for a plan of <c>t.Length</c> samples, or null when the plan is malformed: fewer than 2 samples, arrays too short, a value that is not finite where
    /// one is required, or times that do not strictly increase.
    /// </summary>
    /// <param name="t">Absolute sim time of each sample.</param>
    /// <param name="r">Positions, three per sample, in the frame.</param>
    /// <param name="v">Velocities, three per sample.</param>
    /// <param name="a">Accelerations, three per sample, or null to take them from the velocities (<see cref="FiniteDifference"/>).</param>
    /// <param name="nose">Nose axes, three per sample, or null.</param>
    /// <param name="bodyY">Body +Y axes, three per sample, or null.</param>
    /// <param name="mass">Mass of each sample.</param>
    /// <param name="phaseStart">The first sample of a second phase that the acceleration is not blended across (the ignition), or 0 for none.</param>
    internal static double[]? Pack(in Header header, double[] t, double[] r, double[] v, double[]? a, double[]? nose, double[]? bodyY, double[] mass, int phaseStart = 0)
    {
        int n = t?.Length ?? 0;
        if (n < 2 || r == null || v == null || mass == null || r.Length < 3 * n || v.Length < 3 * n || mass.Length < n
            || (a != null && a.Length < 3 * n) || (nose != null && nose.Length < 3 * n) || (bodyY != null && bodyY.Length < 3 * n))
            return null;
        for (int k = 0; k < n; k++)
        {
            if (!double.IsFinite(t![k]) || (k > 0 && !(t[k] > t[k - 1])) || !(mass[k] > 0.0) || !double.IsFinite(mass[k]))
                return null;
            for (int i = 0; i < 3; i++)
                if (!double.IsFinite(r[3 * k + i]) || !double.IsFinite(v[3 * k + i]))
                    return null;
        }
        double[] acc = a ?? FiniteDifference(t!, v, phaseStart);
        int flags = header.Flags & ~(FlagNose | FlagBodyY | FlagPlannerAcceleration);
        if (nose != null) flags |= FlagNose;
        if (nose != null && bodyY != null) flags |= FlagBodyY;
        if (a != null) flags |= FlagPlannerAcceleration;

        var b = new double[HeaderLength + Stride * n];
        b[HSchemaVersion] = SchemaVersion;
        b[HHeaderLength] = HeaderLength;
        b[HStride] = Stride;
        b[HCount] = n;
        b[HPlanId] = header.PlanId;
        b[HSource] = header.Source;
        b[HFlags] = flags;
        b[HAdoptedAt] = header.AdoptedAt;
        b[HValidFrom] = t![0];
        b[HValidUntil] = t[n - 1];
        b[HIgnitionTime] = header.IgnitionTime;
        b[HBodyMeanRadius] = header.BodyMeanRadius;
        b[HSiteLatDeg] = header.SiteLatDeg;
        b[HSiteLonDeg] = header.SiteLonDeg;
        b[HOriginHeight] = header.OriginHeight;
        Put(b, HOriginCcf, header.OriginCcf);
        Put(b, HEastCcf, header.EastCcf);
        Put(b, HNorthCcf, header.NorthCcf);
        Put(b, HUpCcf, header.UpCcf);
        Put(b, HAimEnu, header.AimEnu);
        b[30] = b[31] = double.NaN;

        for (int k = 0; k < n; k++)
        {
            int o = HeaderLength + Stride * k;
            b[o + SimTime] = t[k];
            for (int i = 0; i < 3; i++)
            {
                b[o + SPosition + i] = r[3 * k + i];
                b[o + SVelocity + i] = v[3 * k + i];
                b[o + SAcceleration + i] = acc[3 * k + i];
                b[o + SNose + i] = nose != null ? nose[3 * k + i] : double.NaN;
                b[o + SBodyY + i] = nose != null && bodyY != null ? bodyY[3 * k + i] : double.NaN;
            }
            b[o + SMass] = mass[k];
        }
        return b;
    }

    /// <summary>
    /// The acceleration at each sample from the sampled velocities: the weighted central difference inside a phase, which is exact for a quadratic velocity on uneven
    /// spacing, and the one-sided difference at a phase's ends. With <paramref name="phaseStart"/> &gt; 0, samples before it are one phase and the rest another, the
    /// boundary sample taking the second's side, so nothing is blended across the jump in thrust at ignition.
    /// </summary>
    internal static double[] FiniteDifference(double[] t, double[] v, int phaseStart = 0)
    {
        int n = t.Length;
        var a = new double[3 * n];
        if (phaseStart > 0 && phaseStart < n - 1)
        {
            // The first phase is samples 0..phaseStart, whose last value is its own end; the boundary sample then gets the second phase's value.
            Phase(t, v, a, 0, phaseStart);
            Phase(t, v, a, phaseStart, n - 1);
        }
        else
            Phase(t, v, a, 0, n - 1);
        return a;
    }

    // Samples first..last inclusive.
    private static void Phase(double[] t, double[] v, double[] a, int first, int last)
    {
        if (last <= first)
        {
            for (int i = 0; i < 3; i++)
                a[3 * first + i] = 0.0;
            return;
        }
        for (int k = first; k <= last; k++)
        {
            for (int i = 0; i < 3; i++)
            {
                double value;
                if (k == first)
                    value = (v[3 * (k + 1) + i] - v[3 * k + i]) / (t[k + 1] - t[k]);
                else if (k == last)
                    value = (v[3 * k + i] - v[3 * (k - 1) + i]) / (t[k] - t[k - 1]);
                else
                {
                    double h1 = t[k] - t[k - 1], h2 = t[k + 1] - t[k];
                    double back = (v[3 * k + i] - v[3 * (k - 1) + i]) / h1;
                    double ahead = (v[3 * (k + 1) + i] - v[3 * k + i]) / h2;
                    value = (back * h2 + ahead * h1) / (h1 + h2);
                }
                a[3 * k + i] = value;
            }
        }
    }

    private static void Put(double[] b, int at, (double X, double Y, double Z) value)
    {
        b[at] = value.X;
        b[at + 1] = value.Y;
        b[at + 2] = value.Z;
    }

    /// <summary>Whether <paramref name="buffer"/> is a v1 buffer whose lengths agree with its size: what a reader checks before it reads samples.</summary>
    public static bool IsReadable(ReadOnlySpan<double> buffer)
    {
        if (buffer.Length < HeaderLength || buffer[HSchemaVersion] != SchemaVersion)
            return false;
        double h = buffer[HHeaderLength], s = buffer[HStride], n = buffer[HCount];
        return h >= HeaderLength && s >= Stride && n >= 2 && h + s * n <= buffer.Length;
    }
}
