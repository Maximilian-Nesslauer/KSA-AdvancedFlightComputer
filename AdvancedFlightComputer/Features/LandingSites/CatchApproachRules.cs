using AdvancedFlightComputer.Guidance.Scvx.SixDof;

namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>Why a hand-over to touchdown guidance is due (CatchApproachRules.HandoverDue).</summary>
internal enum HandoverReason
{
    /// <summary>Not due yet.</summary>
    None,
    /// <summary>Touchdown's plan is about to turn away from the attitude flown (SixDofTurnAwayDue).</summary>
    TurnAway,
    /// <summary>Touchdown's plan lights its engine within the lead (THREE-DOF TAKEOVER BEFORE IGNITION).</summary>
    Ignition,
    /// <summary>The handing-over mode's plan reaches its ground within the lead (THREE-DOF TAKEOVER BEFORE IMPACT): the backstop.</summary>
    Impact,
    /// <summary>A catch whose standby plan has used up half its corridor margin, and more of it than before (CatchMarginTracker).</summary>
    CatchMargin,
}

/// <summary>
/// The catch approach's rules that do not need the game (CatchCorridor.cs has the solver's side): where bellyflop aims a catch's fall, when touchdown guidance takes
/// the craft, whether a wave-off climbs first, and where it climbs and lands. NO FIXED GATE: a catch is handed over when the standby's own plan says so, its ignition
/// (which the corridor moves earlier) less the lead, or when its margin in the corridor runs low.
/// </summary>
internal static class CatchApproachRules
{
    /// <summary>
    /// The horizontal offset, site frame, added to the craft's position to give bellyflop's planner its state about the aim point. A landing aims BELLYFLOP AIM SHORT
    /// short of the site along the bearing to it (+aimShort * bearing: the craft is that much farther from the aim point); a catch with an open side and an overfly
    /// aims that far PAST the catch point along the open side (-overfly * open), so a fall with no ignition lands away from the structure and the flip and burn come
    /// back into the funnel from the open side. AIM SHORT is not read for such a catch.
    /// </summary>
    public static (double X, double Y) BellyflopAimOffset(double aimShortM, double bearingX, double bearingY, bool catchOverfly, double overflyM, double openX, double openY)
        => catchOverfly && double.IsFinite(openX) && double.IsFinite(openY)
            ? (-Math.Max(overflyM, 0.0) * openX, -Math.Max(overflyM, 0.0) * openY)
            : (Math.Max(aimShortM, 0.0) * bearingX, Math.Max(aimShortM, 0.0) * bearingY);

    /// <summary>The offset's part along the bearing, m: what the entry's range target adds (bellyflop takes the crossrange).</summary>
    public static double AlongTrack((double X, double Y) offset, double bearingX, double bearingY) => offset.X * bearingX + offset.Y * bearingY;

    /// <summary>
    /// A CATCH'S HAND-OVER LEAD, s before the standby plan's ignition: a catch is handed to touchdown guidance at least this long before its plan lights, so its coast
    /// has the time to turn the hull off the belly before the burn (<see cref="HandoverLeadS"/>; Bellyflop's THREE-DOF TAKEOVER BEFORE IGNITION where that is longer).
    ///  WHY (2026-11-29, f92f3d55's catches, and --catch-flip on the thrusters' delivered torque). With the upright window on the trim lean the standby's plans no
    ///  longer held long early burns, their ignition crept down to about 300 m, and the 5 s rule handed over at 520 m: 6 s of coast from a flat hull on thrusters that
    ///  give about 186 kN m on pitch and yaw together, so the craft lit at 238-304 m still 72-79 deg over and the flip at the engines' floor threw it 9-14 m/s
    ///  sideways with no height left to take it out: 18-130 m beside the arms. d305b9f4's standby, held on 22 s burns, had handed over at 790-830 m by the same rule,
    ///  its coast 9.7 s: lit at 365-416 m at 66-69 deg, on the axis within 3.4 m. Offline (--catch-flip: the standby tracked from 2 km down the flights' fall, the craft
    ///  integrated on that torque) 5 s hands over at 480 m, lights at 257 m at 85 deg and is 55 m off at 100 m, as the flights were; 9 s hands over at 784 m, lights
    ///  at 383 m at 74 deg, is under 10 deg by 180 m and has the pins on the axis at the tower's TRACK (0.02 m, 3.5 m/s) with 1.4 t over the mass floor, and holds
    ///  with the thrusters at 300 kN m, the plans' RCS box at the flights' 390 kN m, 0.3 m/s^2 more down than the bias. Both sides are near: 8 s hands over at 694 m and
    ///  is thrown 25 m off; 10 s takes the standby's plan while it still lights high (1021 m, lit at 559 m on 18 s) and ends 0.1 t under the floor, much as the
    ///  harness worktree's 15 s lead (3e6bddae, with its catch pricing) lit at 520-710 m in flight and ran the header tank dry. So the lead stays at d305b9f4's own.
    /// </summary>
    public const double CatchHandoverLeadS = 9.0;

    /// <summary>The hand-over lead before the standby's ignition, s, from the setting (THREE-DOF TAKEOVER BEFORE IGNITION): a catch's at least <paramref name="catchLeadS"/>, every other landing's the setting.</summary>
    public static double HandoverLeadS(double settingS, bool isCatch, double catchLeadS = CatchHandoverLeadS)
        => isCatch && double.IsFinite(catchLeadS) ? Math.Max(settingS, catchLeadS) : settingS;

    /// <summary>
    /// When the hand-over to touchdown guidance is due, and why: the earliest of the standby plan's ignition less <paramref name="leadS"/>, the handing-over mode's ground
    /// less <paramref name="impactLeadS"/> (relative to that mode's own plan, so never a fixed height) and <paramref name="turnAway"/>; for a catch whose corridor margin
    /// runs low (<paramref name="marginLow"/>), now. Without a catch this is today's rule exactly.
    /// </summary>
    public static (double Due, HandoverReason Reason) HandoverDue(double now, double ignition, double leadS, double modeEnd, double impactLeadS, double turnAway,
                                                                bool isCatch, bool marginLow)
    {
        double byIgnition = ignition - Math.Max(leadS, 0.0), byImpact = modeEnd - Math.Max(impactLeadS, 0.0);
        double due = Math.Min(Math.Min(byIgnition, byImpact), turnAway);
        if (isCatch && marginLow && now < due)
            return (now, HandoverReason.CatchMargin);
        if (!(now >= due))
            return (due, HandoverReason.None);
        HandoverReason why = now >= turnAway && turnAway <= Math.Min(byIgnition, byImpact) ? HandoverReason.TurnAway
            : byIgnition <= byImpact ? HandoverReason.Ignition : HandoverReason.Impact;
        return (due, why);
    }

    // ---------------------------------------------------------------- the wave-off

    /// <summary>A wave-off is LATE, and climbs to a hover first, when touchdown guidance flies the craft with its engine lit or its CoM under <paramref name="lateM"/> above the catch point.</summary>
    public static bool WaveOffIsLate(bool touchdownFlies, bool engineLit, double comAboveCatchM, double lateM)
        => touchdownFlies && (engineLit || !(comAboveCatchM >= lateM));

    /// <summary>The point a late wave-off climbs to, site frame relative to the catch point (+z up): out along the open side and up.</summary>
    public static (double X, double Y, double Z) HoverPoint(double openX, double openY, double outM, double upM)
        => (Math.Max(outM, 0.0) * openX, Math.Max(outM, 0.0) * openY, Math.Max(upM, 0.0));

    /// <summary>Where a waved-off craft lands, horizontally from the catch point as it stands: along the open side and across it (up x open).</summary>
    public static (double X, double Y) ApronPoint(double openX, double openY, double alongM, double acrossM)
        => (alongM * openX - acrossM * openY, alongM * openY + acrossM * openX);

    /// <summary>
    /// The climb's height above the catch point: the wanted one, clipped to what the propellant pays for after the divert's landing (with 20 % on it), never under
    /// <paramref name="leastM"/> (the tail clear of every box). <paramref name="climbKgPerM"/> is the propellant a metre of climb at the minimum throttle costs. Unaffordable when
    /// even the least height is not paid for: the craft then goes straight to the divert.
    /// </summary>
    public static double ClimbHeightM(double wantedM, double leastM, double nowM, double propellantKg, double climbKgPerM, double divertKg,
                                      out bool clipped, out bool unaffordable)
    {
        clipped = false;
        unaffordable = false;
        double spare = propellantKg - 1.2 * Math.Max(divertKg, 0.0);
        double perM = Math.Max(climbKgPerM, 0.0);
        double reach = perM > 0.0 ? nowM + spare / perM : double.PositiveInfinity;
        double height = Math.Max(wantedM, leastM);
        if (reach < height)
        {
            clipped = true;
            height = reach;
        }
        if (height < leastM || spare <= 0.0)
        {
            unaffordable = true;
            return Math.Max(leastM, nowM);
        }
        return height;
    }

    /// <summary>
    /// The first of <paramref name="candidates"/> (ground points, site frame relative to the catch point) where an upright landing hull, radius <paramref name="radiusM"/> from
    /// the ground to <paramref name="heightM"/>, stands at least <paramref name="clearM"/> clear of every raw box; -1 for none.
    /// </summary>
    public static int FirstClearCandidate(IReadOnlyList<(double X, double Y, double GroundZ)> candidates, IReadOnlyList<CatchSiteBox> boxes,
                                          double radiusM, double heightM, double clearM)
    {
        for (int i = 0; i < candidates.Count; i++)
        {
            (double x, double y, double g) = candidates[i];
            if (!double.IsFinite(x) || !double.IsFinite(y) || !double.IsFinite(g))
                continue;
            bool clear = true;
            foreach (CatchSiteBox b in boxes)
            {
                for (double h = 0.0; h <= Math.Max(heightM, 0.0) + 1e-9 && clear; h += Math.Max(heightM / 8.0, 0.5))
                    if (BoxDistance(b, x, y, g + h) < radiusM + clearM)
                        clear = false;
                if (!clear)
                    break;
            }
            if (clear)
                return i;
        }
        return -1;
    }

    /// <summary>The distance from a point to a raw oriented box, m (0 inside).</summary>
    public static double BoxDistance(CatchSiteBox b, double x, double y, double z)
    {
        double dx = x - b.Center[0], dy = y - b.Center[1], dz = z - b.Center[2];
        double[] across = b.Across;
        double a = Math.Max(Math.Abs(dx * b.Along[0] + dy * b.Along[1] + dz * b.Along[2]) - b.HalfAlong, 0.0);
        double c = Math.Max(Math.Abs(dx * across[0] + dy * across[1] + dz * across[2]) - b.HalfAcross, 0.0);
        double u = Math.Max(Math.Abs(dx * b.Up[0] + dy * b.Up[1] + dz * b.Up[2]) - b.HalfUp, 0.0);
        return Math.Sqrt(a * a + c * c + u * u);
    }

    /// <summary>The height above the catch point at which a hull hanging <paramref name="belowComM"/> under its CoM has its tail above every raw box's top plus its margin, m.</summary>
    public static double TailClearHeightM(IReadOnlyList<CatchSiteBox> boxes, double belowComM)
    {
        double top = double.NegativeInfinity;
        foreach (CatchSiteBox b in boxes)
        {
            double z = b.Center[2] + Math.Abs(b.Along[2]) * b.HalfAlong + Math.Abs(b.Across[2]) * b.HalfAcross + Math.Abs(b.Up[2]) * b.HalfUp + b.MarginM;
            top = Math.Max(top, z);
        }
        return double.IsFinite(top) ? top + Math.Max(belowComM, 0.0) : 0.0;
    }

    /// <summary>
    /// The heading bellyflop's yaw reference takes for a catch it overflies: over its plan's last <paramref name="windowS"/> s it turns from the bearing it holds toward the
    /// bearing from the aim point back to the catch point (-open), at most <paramref name="rateDegS"/> * <paramref name="dtS"/> a step, so the nose points at the catch when the
    /// flip comes and the flip's thrust pushes back toward it. Unit horizontal vectors; the held bearing unchanged outside the window or without an open side.
    /// </summary>
    public static (double X, double Y) CatchFlipBearing(double heldX, double heldY, double openX, double openY, double timeToEndS, double windowS, double rateDegS, double dtS)
    {
        if (!double.IsFinite(openX) || !double.IsFinite(openY) || !(windowS > 0.0) || !(timeToEndS <= windowS))
            return (heldX, heldY);
        double from = Math.Atan2(heldY, heldX), to = Math.Atan2(-openY, -openX);
        double turn = CatchAimRules.Wrap(to - from);
        double step = Math.Max(rateDegS, 0.0) * Math.PI / 180.0 * Math.Max(dtS, 0.0);
        double a = from + Math.Clamp(turn, -step, step);
        return (Math.Cos(a), Math.Sin(a));
    }
}

/// <summary>
/// The catch corridor's margin through a standby (CatchCorridorValues tightened, Scvx6DofSolver.CatchExcessOf): low once the worst normalised excess is at least
/// <see cref="LowAt"/> on two plans in a row AND more than <see cref="GrowthAtLeast"/> above the least seen since the standby began. So it fires as the margin erodes
/// while the handing-over mode flies on, and not on a corridor that was never met from here (a structural excess, said once instead).
/// </summary>
internal sealed class CatchMarginTracker
{
    public const double LowAt = 0.5, GrowthAtLeast = 0.25, NotMetAt = 1.0;
    private int _runs;
    private double _least = double.PositiveInfinity;
    private bool _structural;

    /// <summary>Whether the margin is low now.</summary>
    public bool Low { get; private set; }

    /// <summary>The last plan's worst normalised excess.</summary>
    public double Last { get; private set; }

    /// <summary>Starts again: a new standby, or a refused hand-over that restarts it.</summary>
    public void Reset()
    {
        _runs = 0;
        _least = double.PositiveInfinity;
        _structural = false;
        Low = false;
        Last = 0.0;
    }

    /// <summary>One published standby plan's worst normalised excess. True once, for the first plan, when the corridor is not met from here at all (the note to log).</summary>
    public bool Note(double worst)
    {
        if (!double.IsFinite(worst))
            return false;
        bool first = double.IsPositiveInfinity(_least);
        Last = worst;
        _least = Math.Min(_least, worst);
        bool eroding = worst >= LowAt && worst - _least >= GrowthAtLeast;
        _runs = eroding ? _runs + 1 : 0;
        Low = _runs >= 2;
        if (first && worst >= NotMetAt && !_structural)
        {
            _structural = true;
            return true;
        }
        return false;
    }
}
