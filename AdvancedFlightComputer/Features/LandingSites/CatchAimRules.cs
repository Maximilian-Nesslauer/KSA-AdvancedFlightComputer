namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// The numbers and choices of a landing aimed at a catch point (AFC menu > TARGETS > CATCHES), kept game-free so the offline checks build them.
/// A catch is flown as a touchdown whose "ground" is the catch point and whose "legs" are the craft's fitting: the plan ends with the fitting
/// <see cref="ApproachClearanceM"/> above the catch point, sinking at the touchdown rate, with the fitting line along the catch's line, and its
/// last seconds brake near hover so that whatever catches has time to close.
/// </summary>
internal static class CatchAimRules
{
    /// <summary>
    /// The plan ends with the fitting this far above the catch point, m: 0, zero/zero as a ground landing ends with its legs on the pad, so the pins
    /// meet the rails at the touchdown sink under thrust. At 0.3 m the plan ended above the rails, the to-contact rule cut the engine there, and the
    /// ship fell the last 0.3 m onto the rigid pins at about 2.3 m/s and broke up (2026-11-29 07:31, five of five).
    /// </summary>
    public const double ApproachClearanceM = 0.0;

    /// <summary>The largest deceleration of the plan's final braking, m/s^2 above gravity.</summary>
    public const double FinalDecelMs2 = 5.0;

    /// <summary>The final braking the deceleration limit holds, s before the plan's end.</summary>
    public const double FinalWindowS = 4.0;

    /// <summary>The farthest a wave-off diverts to the nearest pad, m. Beyond it the craft lands under the catch point instead.</summary>
    public const double MaxDivertM = 3000.0;

    /// <summary>
    /// The touchdown's "vehicle height" for a catch: the centre of mass above the catch point at the plan's end, m. Negative for a fitting above the centre
    /// of mass, which is the usual case for pins near a nose. <paramref name="fittingAboveComM"/> is the fitting's height above the centre of mass along
    /// the thrust axis.
    /// </summary>
    public static double VehicleHeightM(double fittingAboveComM) => -fittingAboveComM + ApproachClearanceM;

    /// <summary>The thrust acceleration limit of the final braking, m/s^2: gravity plus <see cref="FinalDecelMs2"/>.</summary>
    public static double FinalThrustAccelMs2(double gravityMs2) => gravityMs2 + FinalDecelMs2;

    /// <summary>
    /// How many of a plan's last nodes the final braking limit holds, so they cover <paramref name="windowS"/> of the burn: the burn's intervals are
    /// <paramref name="burnS"/> over <c>nodes - 1 - coastIntervals</c>. At least 2 and at most the burn's nodes; 0 for a plan that cannot be sized.
    /// </summary>
    public static int FinalWindowNodes(int nodes, int coastIntervals, double burnS, double windowS = FinalWindowS)
    {
        int burnIntervals = nodes - 1 - Math.Max(coastIntervals, 0);
        if (burnIntervals < 1 || !(burnS > 0.0) || !double.IsFinite(burnS) || !(windowS > 0.0))
            return 0;
        double dt = burnS / burnIntervals;
        int count = (int)Math.Ceiling(windowS / dt - 1e-9) + 1;
        return Math.Clamp(count, 2, burnIntervals + 1);
    }

    /// <summary>
    /// The heading (yaw about up, radians, counterclockwise from the landing frame's +X) that lays a craft's fitting line along the catch's line, modulo pi,
    /// since a line has no direction. The craft's line is given in its own model axes and the catch's in the landing frame, by their horizontal parts. False
    /// when either line is too near vertical to say.
    /// </summary>
    public static bool LineBaseYaw(double craftLineX, double craftLineY, double catchLineX, double catchLineY, out double baseYaw)
    {
        baseYaw = double.NaN;
        double craft = Math.Sqrt(craftLineX * craftLineX + craftLineY * craftLineY);
        double catcher = Math.Sqrt(catchLineX * catchLineX + catchLineY * catchLineY);
        if (!(craft > 0.2) || !(catcher > 0.2))
            return false;
        baseYaw = Wrap(Math.Atan2(catchLineY, catchLineX) - Math.Atan2(craftLineY, craftLineX));
        return true;
    }

    /// <summary>Of the two headings <paramref name="baseYaw"/> and <paramref name="baseYaw"/> + pi, the one the shorter turn from <paramref name="currentYaw"/> reaches.</summary>
    public static double NearestLineYaw(double currentYaw, double baseYaw)
    {
        if (!double.IsFinite(currentYaw) || !double.IsFinite(baseYaw))
            return double.NaN;
        double turn = Wrap(baseYaw - currentYaw);
        if (turn > Math.PI / 2)
            turn -= Math.PI;
        else if (turn <= -Math.PI / 2)
            turn += Math.PI;
        return Wrap(currentYaw + turn);
    }

    /// <summary>An angle in (-pi, pi].</summary>
    public static double Wrap(double a)
    {
        a = Math.IEEERemainder(a, 2.0 * Math.PI);
        return a <= -Math.PI ? a + 2.0 * Math.PI : a;
    }

    /// <summary>
    /// Where a wave-off goes: the site <paramref name="preferredId"/> when the body has it, else the nearest pad (<paramref name="isPad"/>) within
    /// <paramref name="maxM"/> of the catch, else null, and the craft then lands under the catch point.
    /// </summary>
    public static LandingSite? DivertSite(IReadOnlyList<LandingSite> sites, string preferredId, Func<LandingSite, bool> isPad,
        double fromLatDeg, double fromLonDeg, double radiusM, double maxM = MaxDivertM)
    {
        if (sites == null || sites.Count == 0)
            return null;
        if (!string.IsNullOrEmpty(preferredId))
            foreach (LandingSite site in sites)
                if (string.Equals(site.Id, preferredId, StringComparison.Ordinal))
                    return site;
        LandingSite? best = null;
        double bestM = double.PositiveInfinity;
        foreach (LandingSite site in sites)
        {
            if (!isPad(site))
                continue;
            double m = LandingSiteRules.DistanceM(fromLatDeg, fromLonDeg, site.LatDeg, site.LonDeg, radiusM);
            if (m <= maxM && (m < bestM || (m == bestM && best != null && string.CompareOrdinal(site.Id, best.Id) < 0)))
            {
                best = site;
                bestM = m;
            }
        }
        return best;
    }
}
