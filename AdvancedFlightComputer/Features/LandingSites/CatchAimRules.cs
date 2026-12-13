namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// The numbers and choices of a landing aimed at a catch point (AFC menu > TARGETS > CATCHES), kept game-free so the offline checks build them.
/// A catch is flown as a touchdown whose "ground" is the catch point and whose "legs" are the craft's fitting: the plan ends with the fitting
/// <see cref="ApproachClearanceM"/> above the catch point, sinking at the touchdown rate, with the fitting line along the catch's line: a ground landing at
/// the catch point's height, with a soft price on leaning in its last metres (<see cref="WithLateTilt"/>) and no braking limit of its own.
/// </summary>
internal static class CatchAimRules
{
    /// <summary>
    /// The plan ends with the fitting this far above the catch point, m: 0, zero/zero as a ground landing ends with its legs on the pad, so the pins
    /// meet the rails at the touchdown sink under thrust. At 0.3 m the plan ended above the rails, the to-contact rule cut the engine there, and the
    /// ship fell the last 0.3 m onto the rigid pins at about 2.3 m/s and broke up (2026-11-29 07:31, five of five).
    /// </summary>
    public const double ApproachClearanceM = 0.0;

    /// <summary>
    /// The touchdown plan's price on the fitting line's twist off the catch's line, per degree squared second on the burn (Scvx6DofConfig.CatchTwistWeight, set by
    /// Ksa6DofSetup for a catch; a quarter of it on the coast): 2 deg held 10 s costs 400, a metre of terminal miss; 10 deg held 3 s 3000; 20 deg held 5 s (the
    /// 2026-11-29 13:24 plan's) 20000, fifty metres. The user's "high weighting on the roll" (2026-11-29), across the whole plan where the last seconds' tilt (30 at
    /// the default LAST SECONDS SMOOTH) is ramped in over 3 s.
    ///  WHY 10 (Scvx --catch-twist, the four 13:20-13:36 hand-overs and two states in their flips). From 10 up to 50 the plans took a 17 deg twist out at the same
    ///  pace, about 2 s, which the roll authority sets; above 10 the price bought only tenths of a degree, for a longer burn: from 13:24's flip 0.2 t more propellant at
    ///  10, 0.6 t at 20, 1.2 t at 50, where 13:28's flip also left the funnel by 0.3 m. From the hand-overs every price held the twist under 1 deg on the burn.
    /// </summary>
    public const double TwistPricePerDeg2S = 10.0;

    /// <summary>
    /// The largest deceleration of the plan's final braking, m/s^2 above gravity. NOT FLOWN since 2026-11-29: a catch's touchdown plan has no braking limit of its
    /// own, as a ground landing has none (Scvx --catch-approach, c2 against today's 5 m/s^2 over 4 s, the four 13:20-13:36 hand-overs: pins 30 m to 1 m in 2.5 s, not
    /// 5.1; 1.1 t less propellant; no hold and creep over the arms, 4.7 s of it with 30 kN m of roll; the flip done at 125 m, not 114). The cap was the largest single
    /// lever on the creep. Kept, with <see cref="FinalWindowS"/> and <see cref="FinalWindowNodes"/>, for the offline checks' braking variants.
    /// </summary>
    public const double FinalDecelMs2 = 5.0;

    /// <summary>The final braking the deceleration limit holds, s before the plan's end (not flown: <see cref="FinalDecelMs2"/>).</summary>
    public const double FinalWindowS = 4.0;

    /// <summary>
    /// THE LATE TILT PRICE: a catch's touchdown plan pays for leaning more than <see cref="LateTiltDeg"/> with its centre of mass under <see cref="LateTiltBelowM"/> above
    /// the plan's end, the allowance opening over <see cref="LateTiltRampM"/> above that, at <see cref="LateTiltWeight"/> per unit of the half-angle sine per node (about
    /// 87 per degree per node; L1, so a degree costs the same wherever it is). A PRICE, not a limit (CatchCorridorSpec.UprightSoft): an earlier HARD 3 deg upright
    /// window with a 0.5 m funnel made plans carry phantom velocity and slide the ship at the tower. The user's "less attitude wiggle room in the lateral direction"
    /// (2026-11-29), so the plan sorts its sideways motion higher and flips earlier.
    ///  WHY THESE (Scvx --catch-approach, c2 with the arms at 10.5 m, the funnel 3 m and no final braking). On the four 13:20-13:36 hand-overs it changes little; from
    ///  the late, off-axis states it centres the pins before the rails: from 13:36's pins 10 / 5 m, pins 1 m 0.1 / 0.5 m off the axis against 2.2 / 2.1 m today, and
    ///  over the six mid-flight states with 30 kN m of roll 0.25 m against 1.13 m on average. Weights from 3e3 to 3e4 behaved alike; at 3e4 the worst re-solve took
    ///  618 ms. A 50 m band flipped higher (131 m against 125 m) but crept longer in its late recoveries (61 s against 35 s, summed over the six).
    /// </summary>
    public const double LateTiltDeg = 1.0, LateTiltBelowM = 30.0, LateTiltRampM = 20.0, LateTiltWeight = 1.0e4;

    /// <summary>THE CATCH SINK FUNNEL, 1/s (Scvx6DofConfig.SinkPerM on a catch's plans, Ksa6DofSetup): speed down at most SinkFloorMs (2 m/s) + this x the height over the plan's end. 2026-12-13 harness: 0.5 against 0.3 - 0.3 arrived at 2-3 m/s but hovered 1-5 s, 0.5 at 3.3-3.9 m/s and 0.5 s.</summary>
    public const double CatchSinkPerM = 0.5;

    /// <summary>
    /// A catch's corridor spec with AFC's late tilt price (<see cref="LateTiltDeg"/>) as its upright window, soft: the spec itself when the catch file declares an
    /// upright window of its own (uprightTiltDeg), which is the catcher's statement of where the hull can reach a box and keeps its old meaning.
    /// </summary>
    public static AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchCorridorSpec WithLateTilt(AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchCorridorSpec spec)
        => double.IsFinite(spec.UprightTiltDeg) || AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltWeight == 0.0 ? spec
            : spec with
            {
                UprightTiltDeg = AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltDeg > 0.0 ? AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltDeg : LateTiltDeg,
                UprightAboveM = double.IsNaN(AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltBelowM) ? LateTiltBelowM : AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltBelowM,
                UprightRampM = LateTiltRampM,
                UprightSoft = true,
                UprightWeight = double.IsNaN(AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltWeight) ? LateTiltWeight : AdvancedFlightComputer.Features.Guidance.TouchdownSwitches.LateTiltWeight,
            };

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

    /// <summary>
    /// THE WINGS ALONG THE CATCH'S LINE IN BELLYFLOP: the nose heading (radians, counterclockwise from the landing frame's +X) a belly-first craft falling vertically
    /// flies so that its fitting line lies along the catch's line, modulo pi; of the two, the one nearest <paramref name="preferHeading"/>. The fitting line is given by its
    /// parts along the craft's nose and span (bellyflop's span, belly x nose), the catch's by its horizontal part. Falling belly down, the span points 90 deg clockwise
    /// of the nose, so a line at phi = atan2(span, nose) in the craft lies at the nose heading less phi: the nose heading is the catch line's heading plus phi.
    /// False when either line is too near the belly normal or the vertical to say.
    /// </summary>
    public static bool BellyflopNoseHeading(double lineNose, double lineSpan, double catchLineX, double catchLineY, double preferHeading, out double noseHeading)
    {
        noseHeading = double.NaN;
        double craft = Math.Sqrt(lineNose * lineNose + lineSpan * lineSpan);
        double catcher = Math.Sqrt(catchLineX * catchLineX + catchLineY * catchLineY);
        if (!(craft > 0.2) || !(catcher > 0.2) || !double.IsFinite(preferHeading))
            return false;
        noseHeading = NearestLineYaw(preferHeading, Wrap(Math.Atan2(catchLineY, catchLineX) + Math.Atan2(lineSpan, lineNose)));
        return double.IsFinite(noseHeading);
    }

    /// <summary>
    /// Bellyflop's yaw reference for a nose heading, radians: its yaw turns the nose about the airflow from the bearing it holds, and falling vertically the nose heading
    /// is the bearing's less the yaw, so the yaw is the bearing less the nose heading, within +-<paramref name="maxYaw"/> (the plan's own yaw limit). 0 for a heading not given.
    /// </summary>
    public static double BellyflopYawRef(double bearingHeading, double noseHeading, double maxYaw)
    {
        if (!double.IsFinite(bearingHeading) || !double.IsFinite(noseHeading) || !(maxYaw >= 0.0))
            return 0.0;
        return Math.Clamp(Wrap(bearingHeading - noseHeading), -maxYaw, maxYaw);
    }

    /// <summary>
    /// The heading (as the touchdown plan's end yaw is read, 2 atan2(qz, qw)) the craft will have once bellyflop's turn to <paramref name="noseTarget"/> is done:
    /// its heading now, turned on by what is left of the nose's turn. A turn about the vertical moves both by the same angle, whatever the attitude. NaN for an input not given.
    /// </summary>
    public static double TurnedHeading(double headingNow, double noseNow, double noseTarget)
    {
        if (!double.IsFinite(headingNow) || !double.IsFinite(noseNow) || !double.IsFinite(noseTarget))
            return double.NaN;
        return Wrap(headingNow + Wrap(noseTarget - noseNow));
    }

    /// <summary>
    /// The heading of the touchdown model's body +X (a Starship's pins, KSA body +Y) over the ground, radians counterclockwise from the site frame's +X, from its
    /// model-body-to-site quaternion (scalar first, Hamilton): what the touchdown plan's end yaw 2 atan2(qz, qw) reads once upright, read here off the axis itself so a
    /// belly-first craft's bank (a turn about its nose, model z) does not come into it, as it does into 2 atan2(qz, qw) in full. Unchanged by the quaternion's sign; moved
    /// by exactly a turn about the vertical. NaN when the axis is within about 78 deg of the vertical (its horizontal part under 0.2).
    /// </summary>
    public static double BodyXHeading(double qw, double qx, double qy, double qz)
    {
        // The first column of the rotation: model body +X in the site frame.
        double hx = qw * qw + qx * qx - qy * qy - qz * qz, hy = 2.0 * (qx * qy + qw * qz);
        double m = qw * qw + qx * qx + qy * qy + qz * qz;
        if (!(m > 0.0) || !(Math.Sqrt(hx * hx + hy * hy) > 0.2 * m))
            return double.NaN;
        return Math.Atan2(hy, hx);
    }

    /// <summary>
    /// How far the tower's sprung strips stand above the rails' top, the catch point, m (KSAStarship's CatchStrips: a 0.40 m stroke). AFC's own number, not a catch-file
    /// key, so an AFC older or newer than the tower never reads a key it does not know (catch-shock-strips-design.md). The stall rule's band is measured from it
    /// (GuidanceModeGuards.CatchStallState).
    /// </summary>
    public const double StripStrokeM = 0.40;

    /// <summary>
    /// The twist of a fitting line at heading <paramref name="heading"/> off a catch's line at <paramref name="baseYaw"/> (radians, as YawBase), degrees, 0 to 90: a line
    /// has no direction, so the two are compared modulo pi. NaN for a heading or line not given.
    /// </summary>
    public static double LineTwistDeg(double heading, double baseYaw)
    {
        if (!double.IsFinite(heading) || !double.IsFinite(baseYaw))
            return double.NaN;
        return Math.Abs(Wrap(2.0 * Wrap(heading - baseYaw)) / 2.0) * 180.0 / Math.PI;
    }

    /// <summary>
    /// Where a craft's fitting is against the catch point: its height above it and its distance off the catch's vertical, m, from the centre of mass at
    /// (<paramref name="rx"/>, <paramref name="ry"/>, <paramref name="rz"/>) in the site frame (the catch point its origin, z up), the model-body-to-site quaternion
    /// (scalar first) and the fitting's height above the centre of mass along the thrust axis (model body +Z), <paramref name="fittingAboveComM"/>.
    /// </summary>
    public static void FittingOffsets(double rx, double ry, double rz, double qw, double qx, double qy, double qz, double fittingAboveComM,
                                      out double aboveM, out double offAxisM)
    {
        if (!FittingAt(rx, ry, rz, qw, qx, qy, qz, fittingAboveComM, out double px, out double py, out aboveM))
        {
            aboveM = offAxisM = double.NaN;
            return;
        }
        offAxisM = Math.Sqrt(px * px + py * py);
    }

    /// <summary>
    /// The fitting's place in the site frame, m: <paramref name="fittingAboveComM"/> along the thrust axis (model body +Z) from the centre of mass at
    /// (<paramref name="rx"/>, <paramref name="ry"/>, <paramref name="rz"/>), with the model-body-to-site quaternion (scalar first). False, and NaN, without a
    /// quaternion or a fitting height. Leaning by theta, the fitting stands fittingAboveComM * sin(theta) across from the centre of mass: 0.22 m per degree on a
    /// 12.8 m Starship, where the pads meet the hull (THE CRADLE: CatchAim.CradleAt latches this, not the centre of mass).
    /// </summary>
    public static bool FittingAt(double rx, double ry, double rz, double qw, double qx, double qy, double qz, double fittingAboveComM,
                                 out double px, out double py, out double pz)
    {
        double m = qw * qw + qx * qx + qy * qy + qz * qz;
        if (!(m > 0.0) || !double.IsFinite(m) || !double.IsFinite(fittingAboveComM))
        {
            px = py = pz = double.NaN;
            return false;
        }
        // The third column of the rotation: model body +Z in the site frame.
        double bx = 2.0 * (qx * qz + qw * qy) / m, by = 2.0 * (qy * qz - qw * qx) / m, bz = (qw * qw - qx * qx - qy * qy + qz * qz) / m;
        px = rx + fittingAboveComM * bx;
        py = ry + fittingAboveComM * by;
        pz = rz + fittingAboveComM * bz;
        return true;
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
