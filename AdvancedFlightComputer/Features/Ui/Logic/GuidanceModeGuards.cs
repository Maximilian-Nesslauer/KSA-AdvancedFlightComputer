using System;

namespace AdvancedFlightComputer.Features.Ui.Logic;

/// <summary>
/// Pure decision guards for guidance mode transitions, vacuum climb attitude, aero error retries, and emergency braking.
/// </summary>
public static class GuidanceModeGuards
{
    /// <summary>Dynamic pressure ceiling below which a climbing glide holds a descending-entry attitude instead of pointing engines upward, Pa.</summary>
    public const double VacuumClimbHoldMaxQPa = 10.0;

    /// <summary>Stopping-distance margin factor for the entry emergency braking backstop.</summary>
    public const double EmergencyBrakeMargin = 1.35;

    /// <summary>Reaction and spool lead time added to the emergency braking trigger altitude, s.</summary>
    public const double EmergencyBrakeLeadS = 0.5;

    /// <summary>Minimum downward speed required before the emergency braking backstop can trigger, m/s.</summary>
    public const double EmergencyBrakeMinSinkMs = 5.0;

    /// <summary>Target gentle sink rate for hoverable craft during emergency braking near zero vertical speed, m/s.</summary>
    public const double EmergencyBrakeTargetSinkMs = 0.5;

    /// <summary>
    /// Decides whether touchdown guidance cuts a lit engine on a positive vertical speed.
    /// Non-hoverable vehicles cut as soon as descent stops. Hoverable vehicles only cut when no live plan is active. Never while a climb is intended (a catch wave-off's climb leg, CatchWaveOff): the 2026-11-28 20:56 wave-off was cut 80 m under its new plan end.
    /// </summary>
    public static bool ShouldCutSixDofOnClimb(double verticalSpeedMs, double minTwr, bool hasLivePlan,
                                              double climbCutMs, double hoverMaxMinTwr, bool climbIntended = false)
    {
        if (climbIntended)
            return false;
        if (minTwr > hoverMaxMinTwr && verticalSpeedMs >= 0.0)
            return true;
        return !hasLivePlan && verticalSpeedMs > climbCutMs;
    }

    /// <summary>A catch's ship slower than this vertically, m/s, may be stopped over the rails (CatchStallState): two thirds of the plan's 0.3 m/s end sink, so a plan
    /// flying its end is never stalled. Only a first sieve: a stall is what the pins' height did over CatchStallForS (CatchStallMoveM), not one step's speed.</summary>
    public const double CatchStallMs = 0.2;

    /// <summary>The most the pins may move up or down over CatchStallForS and still be stopped, m (CatchStallState): an average 0.05 m/s, the tower's own stall speed
    /// (KSAStarbase CatchCore.Stall). A ship picking its sink back up after its plan's end leaves this band within the window and is not a stall (2026-11-29 13:24).</summary>
    public const double CatchStallMoveM = 0.05;

    /// <summary>How long a catch's ship sits stopped over the rails, lit and without the tower's hold, before its engine is cut, s (CatchStallState): time for an arm
    /// still closing to reach its floor. 13:24's starboard pin came over its strip 0.76 s after the plan's end; 0.5 s would have dropped it off that rail.</summary>
    public const double CatchStallForS = 1.0;

    /// <summary>The highest the pins may stop above the strips' top and still be cut, m (CatchStallState): a fall from there meets the strips at 3 m/s at most, which the shock absorbers take.</summary>
    public const double CatchStallDropM = 0.45;

    /// <summary>The farthest the pins may stop off the catch's vertical and still be cut, m (CatchStallState): the arms close on a hull 1.5-1.8 m off, so a pin this far off is over its rail.</summary>
    public const double CatchStallOffAxisM = 0.8;

    /// <summary>The largest twist of the pins off the catch's line that is still cut, deg (CatchStallState): a rail overlaps its pin by under 5 cm from 7.6 deg on, and loses it at 10.</summary>
    public const double CatchStallTwistDeg = 8.0;

    /// <summary>What the stall rule makes of a catch's ship this step (CatchStallState).</summary>
    public enum CatchStall
    {
        /// <summary>Not stopped over the rails (or not a catch, held, waved off, or the engine off).</summary>
        No,
        /// <summary>Stopped over the rails, not yet for CatchStallForS.</summary>
        Waiting,
        /// <summary>Stopped over the rails for CatchStallForS: cut the engine.</summary>
        Cut,
        /// <summary>Stopped low enough, but the pins are more than CatchStallOffAxisM off the catch's vertical: not cut, a pin may not be over its rail.</summary>
        OffAxis,
        /// <summary>Stopped low enough, but the pins are twisted more than CatchStallTwistDeg off the catch's line: not cut.</summary>
        Twisted,
    }

    /// <summary>
    /// STOPPED JUST ABOVE THE RAILS WITHOUT THE TOWER'S HOLD (the user's, 2026-11-29: "a detection when a pin has stalled just above the rail ... a small fall onto
    /// the shock absorber won't matter too much"): a catch aim, not held, not in a wave-off, the engine lit, the pins no more than <see cref="CatchStallDropM"/> above
    /// the strips' top (<paramref name="stripTopM"/> above the catch point, the rails' top), the vertical speed under <see cref="CatchStallMs"/> and the pins within
    /// <see cref="CatchStallMoveM"/> of their height when the clock started, for <see cref="CatchStallForS"/> on end, with the pins within
    /// <see cref="CatchStallOffAxisM"/> of the catch's vertical and <see cref="CatchStallTwistDeg"/> of its line; then <see cref="CatchStall.Cut"/>.
    /// <paramref name="stalledSinceS"/> keeps when that began (NaN while it does not hold: any gate that fails resets it) and <paramref name="stalledFromM"/> the pins'
    /// height then; pins that leave that band restart the clock from where they are, so only a ship that has really stopped is cut.
    /// Called on every step of touchdown guidance for a catch, under its plan and flying to contact after it, whatever the floor thrust.
    /// WHY (2026-11-29 13:24). The plan ended with the pins about 0.1 m over the strips, stopped (-0.05 m/s), on a ship whose floor thrust was 0.995 of its weight. The
    /// rule before this one ran only for a floor thrust under 0.9 of the weight and asked for under 0.05 m/s for 1 s: neither held, and the ship hung lit at its floor
    /// for 1.1 s until the drop rule's 3 m/s fall came within reach, and the tower held it 0.11 s after that cut. That ship was not stalled: its sink grew from 0.05 to
    /// 0.27 m/s, and its starboard pin came over its strip only 0.76 s after the plan's end. A first version of this rule (under 0.2 m/s for 0.5 s) cut it 0.28 s
    /// before that, off one rail; this one, by the pins' height over 1 s, leaves it to the drop rule. The off-axis and twist gates keep it from dropping a ship whose
    /// pins may not be over their rails (13:36 hung 2.5-2.8 m off the axis for 6 s): only the tower knows the arms, and it says only Held or a wave-off.
    /// </summary>
    public static CatchStall CatchStallState(bool catchAim, bool held, bool waveOff, bool engineLit,
                                             double verticalSpeedMs, double pinsAboveCatchM, double stripTopM,
                                             double pinsOffAxisM, double twistDeg, double now, ref double stalledSinceS, ref double stalledFromM)
    {
        bool stopped = catchAim && !held && !waveOff && engineLit
                       && double.IsFinite(verticalSpeedMs) && Math.Abs(verticalSpeedMs) < CatchStallMs
                       && double.IsFinite(pinsAboveCatchM) && double.IsFinite(stripTopM) && pinsAboveCatchM <= stripTopM + CatchStallDropM
                       && double.IsFinite(now);
        if (!stopped)
        {
            stalledSinceS = double.NaN;
            return CatchStall.No;
        }
        CatchPins pins = CatchPinsState(pinsOffAxisM, twistDeg);
        if (pins != CatchPins.OverRails)
        {
            stalledSinceS = double.NaN;
            return pins == CatchPins.OffAxis ? CatchStall.OffAxis : CatchStall.Twisted;
        }
        // Moved more than CatchStallMoveM since the clock started (or no clock yet): restart it here.
        if (!double.IsFinite(stalledSinceS) || !double.IsFinite(stalledFromM) || Math.Abs(pinsAboveCatchM - stalledFromM) > CatchStallMoveM)
        {
            stalledSinceS = now;
            stalledFromM = pinsAboveCatchM;
        }
        return now - stalledSinceS >= CatchStallForS ? CatchStall.Cut : CatchStall.Waiting;
    }

    /// <summary>Where a catch's pins are against what the arms can hold (CatchPinsState).</summary>
    public enum CatchPins
    {
        /// <summary>Within CatchStallOffAxisM of the catch's vertical and CatchStallTwistDeg of its line: a rail under each pin.</summary>
        OverRails,
        /// <summary>More than CatchStallOffAxisM off the catch's vertical (or not known).</summary>
        OffAxis,
        /// <summary>Twisted more than CatchStallTwistDeg off the catch's line (or not known).</summary>
        Twisted,
    }

    /// <summary>
    /// THE ARMS' GATE: whether the pins are where the arms can hold them, a rail under each pin: within <see cref="CatchStallOffAxisM"/> of the catch's vertical (the
    /// catcher's centre, or where it re-centred on the hull once it reported Cradled) and <see cref="CatchStallTwistDeg"/> of its line. One gate for every engine cut a
    /// catch makes after (or at the end of) its plan: the stall rule (CatchStallState) and the post-plan cuts (CatchHoldsPostPlanCut). Not known is outside it.
    /// </summary>
    public static CatchPins CatchPinsState(double pinsOffAxisM, double twistDeg)
    {
        if (!(double.IsFinite(pinsOffAxisM) && pinsOffAxisM <= CatchStallOffAxisM))
            return CatchPins.OffAxis;
        if (!(double.IsFinite(twistDeg) && Math.Abs(twistDeg) <= CatchStallTwistDeg))
            return CatchPins.Twisted;
        return CatchPins.OverRails;
    }

    /// <summary>
    /// NEVER DROP THE SHIP BESIDE THE ARMS: whether a post-plan engine cut of a catch (the climb cut, the plan end's hand-over to the flight to contact, the drop rule,
    /// the no-plan law's cut, the last relight's) is held because the pins are outside the arms' gate (CatchPinsState): a catch aim, not held by the tower, not in a
    /// wave-off, the engine lit, the pins off the axis or twisted. The engine stays lit and the plan is solved again toward the axis, or the catch is waved off when it
    /// cannot get there (GuidanceWindow.CatchOffTheArms).
    ///  WHY (2026-11-29 20:50 p4). The plan ended 0.4 m short with the pins 4.3 m across the arms (ey -4.28); the climb cut took the engine off at 0.03 m/s up, and the
    ///  ship fell past the arms and was destroyed. The stall rule's gates held its own cut there; the climb cut had none.
    /// </summary>
    public static bool CatchHoldsPostPlanCut(bool catchAim, bool held, bool waveOff, bool engineLit, double pinsOffAxisM, double twistDeg)
        => catchAim && !held && !waveOff && engineLit && CatchPinsState(pinsOffAxisM, twistDeg) != CatchPins.OverRails;

    /// <summary>What a catch does about a post-plan cut held by the arms' gate (CatchHoldsPostPlanCut).</summary>
    public enum CatchOffArms
    {
        /// <summary>Nothing held: the cut rules run as before.</summary>
        None,
        /// <summary>A re-solve toward the axis is under way: no post-plan cut rule runs until its plan lands.</summary>
        Solving,
        /// <summary>Solve again toward the axis, the engine kept lit.</summary>
        ReSolve,
        /// <summary>The re-solve has had its go and the pins ended outside the gate again: wave the catch off.</summary>
        WaveOff,
    }

    /// <summary>
    /// The plan's re-solves toward the axis a catch gets after a post-plan cut is held by the arms' gate, before it is waved off: one. A plan from where the ship stopped
    /// ends on the axis by construction; one that ends outside the gate again shows the flight cannot follow it there, and every further try burns the propellant the
    /// wave-off's climb and divert are sized on.
    /// </summary>
    public const int CatchOffArmsReSolves = 1;

    /// <summary>
    /// How far under the rails' top the pins may be and still count as at the rails for the off-arms re-solve with guidance's wave-offs off
    /// (CatchOffArmsActionNoWaveOff), m. A catch's plan ends with the pins at the rails' top (CatchAimRules.ApproachClearanceM 0) and the plan-end rule takes the ship
    /// once its centre of mass is at or under that end, so there the pins are a step's sink (about 5 mm) and the lean's drop (12.8 m fitting: 0.05 m at 5 deg) under
    /// the rails: "above the rails" alone never held that cut. Deeper, the pins are beside the rails, where a plan up and across into the arms is no way back (the
    /// 2026-11-29 review's finding 4). Not the strips' stroke (CatchAimRules.StripStrokeM), which stands above the rails.
    ///  WHY (2026-12-12, w3 nf-fixT p1-005653): the plan ended 0.8 mm under its end with the pins 1.96 m off the axis; this rule left it to the drop rule, which cut
    ///  the engine silently, the no-plan law's one relight lasted a step, and the ship fell past the arms.
    /// </summary>
    public const double CatchAtRailsBelowM = 0.10;

    /// <summary>
    /// WHETHER GUIDANCE WAVES A CATCH OFF BY ITSELF. Off since 2026-12-10 (the user: "disable wave offs, they cause more trouble than good"); AFC_CATCH_WAVE_OFF=1
    /// puts every rule back. Off, a catch is flown to the arms whatever its plan, budget or propellant: with no plan touchdown still takes the craft before the ground
    /// (NoPlanBackstop's forced hand-over), a cold solve goes on until it lands, and pins beside the arms solve again toward the axis for as long as they are at or above
    /// the rails (CatchAtRailsBelowM). The wave-offs asked for from outside stay: the catcher's report (Api.ExternalContact.WaveOff, the ABORT button), and a catch point or fitting that is gone.
    /// </summary>
    public static readonly bool CatchWavesOff = Environment.GetEnvironmentVariable("AFC_CATCH_WAVE_OFF") == "1";

    /// <summary>
    /// CatchOffArmsAction with guidance's wave-offs off (CatchWavesOff): solve again toward the axis while the pins are at or above the rails, however often and whatever it
    /// costs. Past the first re-solve, pins the arms can still take (<paramref name="inReach"/>: off the axis by no more than the catcher's reach, and not twisted) are
    /// set down rather than solved again and again at the hover. Nothing with the pins more than CatchAtRailsBelowM under the rails (or not known): the post-plan rule
    /// that asked runs as for a landing.
    /// </summary>
    public static CatchOffArms CatchOffArmsActionNoWaveOff(bool cutHeld, bool reSolving, int reSolvesTried, double pinsAboveCatchM, bool inReach)
    {
        if (reSolving)
            return CatchOffArms.Solving;
        if (!cutHeld || !(pinsAboveCatchM > -CatchAtRailsBelowM) || (inReach && reSolvesTried >= CatchOffArmsReSolves))
            return CatchOffArms.None;
        return CatchOffArms.ReSolve;
    }

    /// <summary>
    /// The off-arms rule's choice (CatchHoldsPostPlanCut, CatchOffArmsReSolves): nothing when the cut is not held; while a re-solve toward the axis is under way
    /// (<paramref name="reSolving"/>), keep flying it; otherwise solve again toward the axis while <paramref name="reSolvesTried"/> is under CatchOffArmsReSolves
    /// and the pins are above the rails (<paramref name="pinsAboveCatchM"/> over the catch point, the rails' top), and wave off after that, or at once with the pins
    /// at or below the rails (or not known): the catch's end is above them there, and a plan up into the arms from beside or under them is no way back to the axis
    /// (the 2026-11-29 review's finding 4: the no-plan law's relight after a drop past the arms). The re-solve's own time limit (no plan after SixDofGfoldAfterS)
    /// waves off too (GuidanceWindow).
    /// </summary>
    public static CatchOffArms CatchOffArmsAction(bool cutHeld, bool reSolving, int reSolvesTried, double pinsAboveCatchM)
    {
        if (reSolving)
            return CatchOffArms.Solving;
        if (!cutHeld)
            return CatchOffArms.None;
        return reSolvesTried < CatchOffArmsReSolves && pinsAboveCatchM > 0.0 ? CatchOffArms.ReSolve : CatchOffArms.WaveOff;
    }

    // ---------------------------------------------------------------- the wave-off's budget (r4 p4 and p5, 2026-11-29)

    /// <summary>
    /// THE WAVE-OFF'S BUDGET, s: how long the craft can go on hovering, solving or flying back to the axis and still pay for the wave-off it would fly now, from the same
    /// physics the late wave-off sizes its climb on (CatchApproachRules.ClimbHeightM): the propellant, less the climb to the least height (the tail clear of every box,
    /// <paramref name="leastClimbM"/> above the catch point, from <paramref name="comAboveCatchM"/>) at <paramref name="climbKgPerM"/>, less the divert's landing with
    /// 20 % on it, over the flow that holds the craft (<paramref name="holdKgS"/>, never under the floor's). Negative: the climb is already not paid for. No flow: unbounded
    /// while anything is spare.
    ///  WHY (r4 p4): with the pins 5.3 m off the arms at the plan's end, the re-solve to the axis hung the ship at the floor (TWR about 1) for 2.5 s, failed, and the
    ///  wave-off it then chose found no propellant for the climb, diverted from 14 m under the catch beside the tower, and ran dry. Every second of trying is propellant
    ///  the wave-off needs; the budget says how many seconds there are.
    /// </summary>
    public static double CatchWaveOffBudgetS(double propellantKg, double comAboveCatchM, double leastClimbM, double climbKgPerM, double divertKg, double holdKgS)
    {
        double climbM = double.IsFinite(leastClimbM) && double.IsFinite(comAboveCatchM) ? Math.Max(leastClimbM - comAboveCatchM, 0.0) : 0.0;
        double spare = propellantKg - climbM * Math.Max(double.IsFinite(climbKgPerM) ? climbKgPerM : 0.0, 0.0) - 1.2 * Math.Max(double.IsFinite(divertKg) ? divertKg : 0.0, 0.0);
        if (!double.IsFinite(spare))
            return double.NaN;
        if (holdKgS > 0.0 && double.IsFinite(holdKgS))
            return spare / holdKgS;
        return spare > 0.0 ? double.PositiveInfinity : double.NegativeInfinity;
    }

    /// <summary>
    /// The time to bring the pins <paramref name="offAxisM"/> back to the axis at <paramref name="lateralAccelMs2"/>, from rest to rest (half the way speeding up, half
    /// braking): 2 sqrt(d / a), s. Infinite without lateral authority.
    /// </summary>
    public static double CatchBackToAxisS(double offAxisM, double lateralAccelMs2)
        => lateralAccelMs2 > 0.0 && double.IsFinite(lateralAccelMs2)
            ? 2.0 * Math.Sqrt(Math.Max(double.IsFinite(offAxisM) ? offAxisM : 0.0, 0.0) / lateralAccelMs2)
            : double.PositiveInfinity;

    /// <summary>
    /// The lateral acceleration a catch beside the arms can count on to get back to the axis, m/s^2: the thrust (never under the weight: it holds its height on the way)
    /// over the mass, at <paramref name="tiltDeg"/> of tilt.
    /// </summary>
    public static double CatchLateralAccelMs2(double thrustN, double massKg, double gravityMs2, double tiltDeg)
    {
        if (!(massKg > 0.0) || !double.IsFinite(tiltDeg))
            return double.NaN;
        double accel = Math.Max(double.IsFinite(thrustN) ? thrustN / massKg : 0.0, Math.Max(gravityMs2, 0.0));
        return accel * Math.Sin(Math.Clamp(tiltDeg, 0.0, 90.0) * Math.PI / 180.0);
    }

    /// <summary>
    /// Whether the off-arms re-solve to the axis may start (CatchOffArmsAction's ReSolve): the budget covers the solve's own allowance (<paramref name="solveS"/>) and the
    /// way back (<paramref name="backS"/>). Not known: no, the wave-off is the safe side.
    /// </summary>
    public static bool CatchReSolveAffordable(double budgetS, double solveS, double backS)
        => !double.IsNaN(budgetS) && budgetS > Math.Max(solveS, 0.0) + Math.Max(backS, 0.0);

    /// <summary>Whether a try at the axis under way (solving, or flying its plan back) must wave off now: the budget is down to the way back, so the climb is still paid for.</summary>
    public static bool CatchWaveOffDue(double budgetS, double backS)
        => !(budgetS > Math.Max(backS, 0.0));

    /// <summary>
    /// Whether the pins miss the arms' gate at the plan's end, from the flight now: <paramref name="offAxisM"/> off the axis, opening at <paramref name="openingMs"/>
    /// (negative closing), <paramref name="leftS"/> of the plan left, and at most <paramref name="lateralAccelMs2"/> to turn it round: off + opening t - a t^2 / 2 past
    /// <paramref name="gateM"/>. Used before the plan's end to wave off while the climb is still paid for, when the re-solve would not be (r4 p4: visible from 271.6 s).
    /// THE TURN-ROUND IS CREDITED whether the pins close or not: crediting none to pins not closing (2026-11-30, for phys1wb) waved off phys4f 11.6 m over the rails,
    /// 1.18 m off and steady with 3.6 s left, a catch its plan was bringing in, and its climb then found no plan and was lost. A plan that holds the pins off the axis
    /// is what the live plan's last line is for (CatchLivePlanWaveOffDue, phys1wb). Pins INSIDE the gate now are left to the plan's end: a plan swinging them across the
    /// axis predicts a miss from the crossing's speed alone (phys3wa, 0.13 s frames: 0.19 m off, crossing at 1.5 m/s, 0.6 s left, waved off below the rails' top).
    /// </summary>
    public static bool CatchPinsMissPredicted(double offAxisM, double openingMs, double leftS, double lateralAccelMs2, double gateM)
    {
        if (!double.IsFinite(offAxisM) || !double.IsFinite(leftS) || leftS < 0.0 || !(offAxisM > gateM))
            return false;
        double open = double.IsFinite(openingMs) ? openingMs : 0.0;
        double a = lateralAccelMs2 > 0.0 && double.IsFinite(lateralAccelMs2) ? lateralAccelMs2 : 0.0;
        return offAxisM + open * leftS - 0.5 * a * leftS * leftS > gateM;
    }

    /// <summary>
    /// Whether a catch FLYING ITS PLAN must wave off now on its budget alone: the pins outside the arms' gate (<paramref name="offAxisM"/> past <paramref name="gateM"/>),
    /// the budget down to the way back (CatchWaveOffDue), and the pins not closing fast enough to reach the gate within the plan's <paramref name="leftS"/> on their own
    /// motion (<paramref name="openingMs"/>, negative closing). The predicted-miss rule waves off only where no re-solve is paid for; this is the last line, while the
    /// climb still is (phys1wb, 2026-11-30: 25 s at the floor from 60 m, the climb unpaid 12 s before the miss rule fired).
    /// </summary>
    public static bool CatchLivePlanWaveOffDue(double budgetS, double backS, double offAxisM, double openingMs, double leftS, double gateM)
    {
        if (!double.IsFinite(offAxisM) || !(offAxisM > gateM) || !CatchWaveOffDue(budgetS, backS))
            return false;
        double open = double.IsFinite(openingMs) ? openingMs : 0.0;
        bool closingInTime = open < 0.0 && double.IsFinite(leftS) && leftS >= 0.0 && offAxisM + open * leftS <= gateM;
        return !closingInTime;
    }

    /// <summary>
    /// THE CATCHER'S REACH, m off the axis: how far off the pins may come into the capture band and still be taken by the arms, as the catch file declares it - the
    /// funnel's radius at the rails (<paramref name="funnelRadiusM"/>; KSAStarship's is 3 m, its tower's own capture box along the arms (the open side), 5 m across them) and the
    /// capture box's half-width where one is declared (<paramref name="captureM"/>, the smaller of along and across), the smaller of the two; never under the rails'
    /// gate CatchStallOffAxisM, which is where a pin is over its rail with the arms still open (the stall rule's cut), not where the arms can take the hull.
    /// Neither declared: the rails' gate.
    /// </summary>
    public static double CatchReachM(double funnelRadiusM, double captureM)
    {
        double reach = double.PositiveInfinity;
        if (funnelRadiusM > 0.0 && double.IsFinite(funnelRadiusM))
            reach = funnelRadiusM;
        if (captureM > 0.0 && double.IsFinite(captureM))
            reach = Math.Min(reach, captureM);
        return double.IsFinite(reach) ? Math.Max(reach, CatchStallOffAxisM) : CatchStallOffAxisM;
    }

    /// <summary>
    /// ARRIVING INSIDE THE CATCHER'S REACH: the pins <paramref name="pinsAboveM"/> over the rails reach them within the plan's <paramref name="leftS"/> at their sink
    /// (<paramref name="sinkMs"/>, down positive; at or under the rails already counts), inside the catcher's reach at the rails <paramref name="reachM"/> off the axis
    /// now, and still inside it when they get there on the miss rule's own prediction (off + opening t - a t^2 / 2, the turn-round at
    /// <paramref name="lateralAccelMs2"/> credited as CatchPinsMissPredicted credits it). The budget's wave-offs on a live plan (CatchLivePlanWaveOffDue, and the predicted miss with no re-solve paid for) are for a miss of the catcher and
    /// a craft hanging off it; a wave-off never catches, so neither may take an arrival the arms can still take.
    ///  WHY (2026-11-30 harness A/B, profiles 3 and 4): the live plan's last line, on the rails' 0.8 m gate, waved off q4br4 with the pins 1.50 m off, 4.8 m over the
    ///  rails, sinking 1.1 m/s with 5.2 s of plan left, and the ship was lost; and q4brB6 at 0.84 m off, 2.5 m over, 1.0 s left (the wave-off cut the engine and the
    ///  ship fell into the arms, caught by luck). The base flies such arrivals on: q4baseB4 entered the capture band 1.5 m off at 2.1 m/s and the arms took it.
    /// </summary>
    public static bool CatchArrivingInReach(double offAxisM, double openingMs, double pinsAboveM, double sinkMs, double leftS, double lateralAccelMs2, double reachM)
    {
        if (!double.IsFinite(offAxisM) || !double.IsFinite(pinsAboveM) || !(reachM > 0.0) || !(offAxisM <= reachM) || !double.IsFinite(leftS) || leftS < 0.0)
            return false;
        double toRails;
        if (pinsAboveM <= 0.0)
            toRails = 0.0;
        else if (sinkMs > 0.0 && double.IsFinite(sinkMs))
            toRails = pinsAboveM / sinkMs;
        else
            return false;
        if (!(toRails <= leftS))
            return false;
        double open = double.IsFinite(openingMs) ? openingMs : 0.0;
        double a = lateralAccelMs2 > 0.0 && double.IsFinite(lateralAccelMs2) ? lateralAccelMs2 : 0.0;
        return offAxisM + open * toRails - 0.5 * a * toRails * toRails <= reachM;
    }

    /// <summary>Which of the budget's wave-offs a catch flying its plan takes now (CatchLivePlanWaveOff).</summary>
    public enum CatchLiveWaveOff
    {
        /// <summary>None: flown on.</summary>
        None,
        /// <summary>The live plan's last line (CatchLivePlanWaveOffDue).</summary>
        LastLine,
        /// <summary>The pins will end off the arms' gate with no re-solve paid for (CatchPinsMissPredicted, CatchReSolveAffordable).</summary>
        PredictedMiss,
    }

    /// <summary>
    /// The budget's wave-offs on a live catch plan, in order (SixDof.CatchMissWithoutBudget): an arrival inside the catcher's reach (CatchArrivingInReach,
    /// <paramref name="reachM"/>) is flown on; otherwise the last line (CatchLivePlanWaveOffDue) on the rails' gate CatchStallOffAxisM; otherwise a miss predicted
    /// on that gate (CatchPinsMissPredicted) waves off when no re-solve is paid for (CatchReSolveAffordable, <paramref name="solveS"/> and <paramref name="backS"/>).
    /// <paramref name="sinkMs"/> is down positive.
    /// </summary>
    public static CatchLiveWaveOff CatchLivePlanWaveOff(double budgetS, double backS, double solveS, double offAxisM, double openingMs, double leftS,
                                                       double lateralAccelMs2, double pinsAboveM, double sinkMs, double reachM)
    {
        if (CatchArrivingInReach(offAxisM, openingMs, pinsAboveM, sinkMs, leftS, lateralAccelMs2, reachM))
            return CatchLiveWaveOff.None;
        if (CatchLivePlanWaveOffDue(budgetS, backS, offAxisM, openingMs, leftS, CatchStallOffAxisM))
            return CatchLiveWaveOff.LastLine;
        if (CatchPinsMissPredicted(offAxisM, openingMs, leftS, lateralAccelMs2, CatchStallOffAxisM) && !CatchReSolveAffordable(budgetS, solveS, backS))
            return CatchLiveWaveOff.PredictedMiss;
        return CatchLiveWaveOff.None;
    }

    /// <summary>
    /// A catch with NO PLAN in its burn (touchdown converging on a restart, no live plan): wave off now when the budget is down to the way back
    /// (<paramref name="budgetS"/>, <paramref name="backS"/>), when the solve has had its allowance (<paramref name="convergingS"/> past <paramref name="allowanceS"/>: a
    /// catch has no G-FOLD to fall back to, and only flew on toward the tower before), or when the time left to the catch height, falling at
    /// <paramref name="sinkMs"/> and braking evenly to it (2 h / v), is under the way back: a plan landing then could no longer bring the pins to the axis.
    /// WHY (r4 p5): its re-solves were refused from 240.6 s, the cold restart from 243.7 s to 250.5 s accepted no step, and the craft reached the catch height 38 m off
    /// the axis, where the lost plan was handed to the ground's terminal hover, which flew it down past the tower to the ground; at 300-180 m a wave-off had both
    /// height and propellant.
    /// </summary>
    public static bool CatchNoPlanWaveOff(double budgetS, double backS, double convergingS, double allowanceS, double comAboveCatchM, double sinkMs)
    {
        if (CatchWaveOffDue(budgetS, backS))
            return true;
        if (double.IsFinite(convergingS) && double.IsFinite(allowanceS) && convergingS >= allowanceS)
            return true;
        if (!(comAboveCatchM > 0.0) || !(sinkMs > 0.0))
            return false;
        return 2.0 * comAboveCatchM / sinkMs < backS;
    }

    /// <summary>Whether the stall rule cuts the engine this step: CatchStallState is Cut.</summary>
    public static bool ShouldCutStalledOnCatch(bool catchAim, bool held, bool waveOff, bool engineLit,
                                               double verticalSpeedMs, double pinsAboveCatchM, double stripTopM,
                                               double pinsOffAxisM, double twistDeg, double now, ref double stalledSinceS, ref double stalledFromM)
        => CatchStallState(catchAim, held, waveOff, engineLit, verticalSpeedMs, pinsAboveCatchM, stripTopM, pinsOffAxisM, twistDeg, now, ref stalledSinceS, ref stalledFromM) == CatchStall.Cut;

    /// <summary>
    /// Returns true when dynamic pressure is negligible and the booster is still climbing, so pointing along -vAir would flip engines upward.
    /// </summary>
    public static bool ShouldHoldVacuumClimbAttitude(double dynamicPressurePa, double verticalSpeedMs)
        => double.IsFinite(dynamicPressurePa) && dynamicPressurePa < VacuumClimbHoldMaxQPa
           && double.IsFinite(verticalSpeedMs) && verticalSpeedMs > 0.0;

    /// <summary>
    /// Computes the unit thrust-axis direction for a climbing booster above the atmosphere.
    /// Mirrors the surface-relative velocity across the local horizon so engines stay downward and join retrograde continuously at apogee.
    /// </summary>
    public static bool VacuumClimbHoldDirection(double vx, double vy, double vz,
                                                double rx, double ry, double rz,
                                                out double ux, out double uy, out double uz)
    {
        ux = uy = uz = 0.0;
        double rNorm = Math.Sqrt(rx * rx + ry * ry + rz * rz);
        if (!(rNorm > 1e-9))
            return false;
        double hx = rx / rNorm, hy = ry / rNorm, hz = rz / rNorm;
        double vUp = vx * hx + vy * hy + vz * hz;
        // Reflect v across the local horizontal plane: vMirror = v - 2 * vUp * rHat, then point thrust axis along -vMirror.
        double dx = -(vx - 2.0 * vUp * hx);
        double dy = -(vy - 2.0 * vUp * hy);
        double dz = -(vz - 2.0 * vUp * hz);
        double dNorm = Math.Sqrt(dx * dx + dy * dy + dz * dz);
        if (!(dNorm > 1e-9))
            return false;
        ux = dx / dNorm;
        uy = dy / dNorm;
        uz = dz / dNorm;
        return true;
    }

    /// <summary>
    /// Decides whether the boostback aero resampler starts a sweep.
    /// Retries after retryAt when a previous error is present on a non-stale table, unless the mesh is actively rebuilding.
    /// </summary>
    public static bool ShouldStartAeroSweep(bool force, double now, double retryAt,
                                            bool hasError, bool meshActivelyRebuilding,
                                            bool wrongKind, bool isStale)
    {
        if (force)
            return true;
        if (now < retryAt)
            return false;
        if (wrongKind || isStale)
            return true;
        return hasError && !meshActivelyRebuilding;
    }

    /// <summary>
    /// Returns true when an unpowered entry glide without a live plan has descended to the emergency braking altitude.
    /// </summary>
    /// <summary>Seconds to the ground at this sink, ignoring gravity and drag; infinity when not descending.</summary>
    public static double SecondsToGround(double legsAltM, double verticalSpeedMs)
        => verticalSpeedMs < 0.0 && double.IsFinite(legsAltM) ? Math.Max(legsAltM, 0.0) / -verticalSpeedMs : double.PositiveInfinity;

    public static bool ShouldTriggerEmergencyBrake(double legsAltM, double verticalSpeedMs,
                                                   double maxThrustN, double massKg, double gravityMs2)
    {
        if (!double.IsFinite(legsAltM) || !double.IsFinite(verticalSpeedMs)
            || !double.IsFinite(maxThrustN) || !double.IsFinite(massKg) || !double.IsFinite(gravityMs2))
            return false;
        if (!(massKg > 0.0) || !(maxThrustN > 0.0) || !(gravityMs2 >= 0.0))
            return false;
        if (!(verticalSpeedMs < -EmergencyBrakeMinSinkMs))
            return false;
        double sink = -verticalSpeedMs;
        double aNet = maxThrustN / massKg - gravityMs2;
        if (aNet <= 0.5)
            return legsAltM <= sink * 10.0;
        double hStop = sink * sink / (2.0 * aNet);
        double hTrigger = EmergencyBrakeMargin * hStop + sink * EmergencyBrakeLeadS;
        return legsAltM <= hTrigger;
    }

    /// <summary>
    /// Computes the thrust magnitude required by the emergency braking backstop, N.
    /// Returns zero to cut a non-hoverable engine once descent stops, or modulates hoverable craft down to a gentle sink.
    /// </summary>
    public static double ComputeEmergencyBrakeDemandN(double legsAltM, double verticalSpeedMs,
                                                      double massKg, double gravityMs2,
                                                      double verticalCos, double minTwr, double hoverMaxMinTwr)
    {
        if (!(massKg > 0.0) || !(gravityMs2 >= 0.0))
            return 0.0;
        double cos = Math.Max(verticalCos, 0.5);
        if (verticalSpeedMs >= 0.0)
        {
            if (minTwr > hoverMaxMinTwr)
                return 0.0;
            // Hoverable craft: throttle slightly below weight to resume gentle descent.
            return Math.Max(0.0, massKg * Math.Max(gravityMs2 - 1.0, 0.0) / cos);
        }
        double legs = Math.Max(legsAltM, 0.5);
        double sink = -verticalSpeedMs;
        if (sink <= EmergencyBrakeTargetSinkMs && !(minTwr > hoverMaxMinTwr))
            return massKg * gravityMs2 / cos;
        double decel = sink * sink / (2.0 * legs);
        return massKg * (decel + gravityMs2) / cos;
    }
}
