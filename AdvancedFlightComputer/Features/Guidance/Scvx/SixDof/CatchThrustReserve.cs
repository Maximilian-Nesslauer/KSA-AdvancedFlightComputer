namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// A CATCH'S THRUST RESERVE (2026-11-30): the share r of the lit group's thrust a catch's plan may not use, a hard bound on every burning node
/// (Scvx6DofConfig.PlanThrustShare = 1 - r), so a ship that falls behind its plan has thrust left to catch up.
///  WHY (the 11:27 catch, 2026-11-30). The landing group was one engine (~2.44 MN, ~2.4 g); MAX BURN ACCEL (3 g) was above it and soft, so it left nothing: the plan
///  at ignition ran the throttle floor through the flip and then 100 % for the last 50 m. The ship lagged its plan by about 0.5 s and arrived at 25 m at 40 m/s.
///  THE RULE. The final braking at the plan's ceiling, a_n = (1 - r) a - g, from v_b (the speed where it starts) stops in v_b^2 / (2 a_n). Started tau late, the ship
///  has v_b tau less of that distance, and full thrust (a - g) must still stop it: v_b^2 / (2 (a - g)) &lt;= v_b^2 / (2 a_n) - v_b tau, so
///  1 / a_n = 1 / (a - g) + 2 tau / v_b and r = 1 - (a_n + g) / a. On the 11:27 numbers (a 23.5 m/s^2, v_b 37 m/s from 50 m, tau 0.5 s): r = 0.16; with the 1.5 s the user set after the 12:01 flight (lit 169 m, still too optimistic), r = 0.31.
/// </summary>
public static class CatchThrustReserve
{
    // The state and control offsets (Dynamics6Dof.NX, IV, IM, IT) written out, so the pure checks build without the dynamics: 14 states, velocity at 3, mass at 13, thrust at 2.
    /// <summary>The tracking lag the reserve is sized for, s: the 11:27 catch's, measured, and the floor on any other.</summary>
    public const double LagS = 1.5;

    /// <summary>
    /// THE RESERVE SHAPES THE IGNITION ONLY (2026-11-30, the user's): the 1 - r ceiling holds until the engine is lit (standby, search, hand-over, coast); from
    /// ignition on, the catch's re-solves may plan up to this share of the lit group's thrust, never more, the last 10 % kept as headroom for the feedback.
    ///  WHY (12:15 and 12:17 catches). Every re-solve after ignition stayed capped at 1 - r (~0.69): the ship fell behind, the throttle never passed ~0.77, and it
    ///  reached the rails at 8 m/s instead of ~0.3. The reserve's job is to light the engine early enough; once lit, the plan must be free to catch up.
    ///  Never under 1 - r (MinShare is 0.10), so lighting never lowers the ceiling.
    /// </summary>
    public const double LitShare = 0.90;

    /// <summary>The plan's thrust ceiling, a share of full thrust: 1 - <paramref name="reserve"/> before ignition, LitShare once lit.</summary>
    public static double Ceiling(double reserve, bool engineLit)
        => engineLit ? LitShare : 1.0 - Math.Clamp(double.IsFinite(reserve) ? reserve : DefaultShare, MinShare, MaxShare);

    /// <summary>
    /// ONE CEILING FOR A PLAN AND THE SEARCHES FOR IT: what a catch's problem is built with, a share of full thrust. <paramref name="shared"/>, the ceiling of the
    /// guidance the problem's plan is for (an ignition search's, a catch probe's), where there is one; else Ceiling, a guidance's own.
    ///  WHY (2026-12-10 23:55, the 123.5 t payload ship). A standby is built with no plan to read v_b off, so it holds its re-solves to the default 0.70; each search
    ///  sized its own off the last plan's braking, and a later, shorter burn brakes from faster, so its ceiling rose to 0.83. The ceiling is a hard row and a warm
    ///  re-solve starts in a trust region of 0.05 of full thrust, so the search's plan, put in, had no first step: every re-solve refused, the standby restarted at
    ///  1579 m and again at 880 m, and it had no plan when the ship was handed over at 597 m. In the flights since 2026-11-30, 14 of the 17 plans put in at 0.75 or
    ///  more ended so and none of the 259 under it. The ~100 t ship's searches stay under about 0.76, so the same standby held nearly all their plans.
    ///  NOT THE OTHER WAY ROUND (the guidance taking the search's ceiling with its plan): the searches' ceiling falls as well as rises (0.83 to 0.70 between two
    ///  searches that night), and the plan flown is each search's seed, so it would be the search with no first step.
    /// </summary>
    public static double BuildCeiling(double reserve, bool engineLit, double shared = double.NaN)
        => double.IsFinite(shared) && shared > 0.0 ? Math.Min(shared, 1.0) : Ceiling(reserve, engineLit);

    /// <summary>
    /// How far over its ceiling, as a share of full thrust, a plan put in on a guidance may be: the solve's own tolerance, well inside the 0.05 a warm re-solve's
    /// first step may move the thrust (Ksa6DofGuidance.WarmTrustRegion).
    /// </summary>
    public const double HoldTolerance = 0.01;

    /// <summary>
    /// Whether a guidance whose ceiling is <paramref name="ceilingShare"/> of <paramref name="fullThrustN"/> can carry on from a plan: no burning node of its controls
    /// <paramref name="u"/> over the ceiling by more than HoldTolerance. <paramref name="firstBurn"/> is its first burning node.
    /// </summary>
    public static bool Holds(double[] u, int nodes, int firstBurn, double fullThrustN, double ceilingShare)
        => !(PeakShare(u, nodes, firstBurn, fullThrustN) > ceilingShare + HoldTolerance);

    /// <summary>A plan's largest thrust over its burning nodes, a share of <paramref name="fullThrustN"/>; NaN for no plan to read.</summary>
    public static double PeakShare(double[] u, int nodes, int firstBurn, double fullThrustN)
    {
        int nu = nodes > 0 && u != null ? u.Length / nodes : 0;
        if (u == null || nu <= 2 || !(fullThrustN > 0.0))
            return double.NaN;
        double top = 0.0;
        for (int k = Math.Max(firstBurn, 0); k < nodes; k++)
            top = Math.Max(top, u[k * nu + 2]);
        return top / fullThrustN;
    }

    /// <summary>The reserve's bounds, and its value when there is no plan to read v_b off yet.</summary>
    public const double MinShare = 0.10, MaxShare = 0.45, DefaultShare = 0.30;

    /// <summary>
    /// The reserve for full-thrust acceleration <paramref name="aMaxMs2"/> (thrust over mass), gravity <paramref name="gMs2"/>, a lag of <paramref name="lagS"/> (no
    /// less than LagS) and the final braking starting at <paramref name="vBrakeMs"/>; DefaultShare when the speed is unknown, MaxShare when the craft cannot brake.
    /// </summary>
    public static double Share(double aMaxMs2, double gMs2, double vBrakeMs, double lagS = LagS)
    {
        if (!double.IsFinite(aMaxMs2) || !double.IsFinite(gMs2) || !(vBrakeMs > 1.0) || !double.IsFinite(vBrakeMs))
            return DefaultShare;
        double spare = aMaxMs2 - gMs2;
        if (!(spare > 0.0))
            return MaxShare;
        double tau = Math.Max(double.IsFinite(lagS) ? lagS : LagS, LagS);
        double aNet = 1.0 / (1.0 / spare + 2.0 * tau / vBrakeMs);
        return Math.Clamp(1.0 - (aNet + gMs2) / aMaxMs2, MinShare, MaxShare);
    }

    /// <summary>
    /// Where a plan's final braking starts: the speed, m/s, and mass, kg, at the first node of its last run of burning nodes at 90 % or more of its largest thrust.
    /// (NaN, NaN) for no burn. <paramref name="x"/> and <paramref name="u"/> are the plan's states and controls, <paramref name="firstBurn"/> its first burning node.
    /// </summary>
    public static (double SpeedMs, double MassKg) FinalBraking(double[] x, double[] u, int nodes, int firstBurn)
    {
        int nx = 14, nu = nodes > 0 && u != null ? u.Length / nodes : 0;
        if (x == null || u == null || nodes < 2 || nu <= 2 || x.Length < nodes * nx || firstBurn >= nodes)
            return (double.NaN, double.NaN);
        double top = 0.0;
        for (int k = Math.Max(firstBurn, 0); k < nodes; k++)
            top = Math.Max(top, u[k * nu + 2]);
        if (!(top > 0.0))
            return (double.NaN, double.NaN);
        int start = nodes - 1;
        while (start > Math.Max(firstBurn, 0) && u[(start - 1) * nu + 2] >= 0.9 * top)
            start--;
        int o = start * nx;
        double vx = x[o + 3], vy = x[o + 3 + 1], vz = x[o + 3 + 2];
        return (Math.Sqrt(vx * vx + vy * vy + vz * vz), x[o + 13]);
    }
}
