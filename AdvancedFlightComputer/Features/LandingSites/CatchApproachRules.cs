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

/// <summary>What holds a catch's hand-over on its standby plan's own rules, the ignition and the turn-away (CatchApproachRules.CatchPlanHoldWhy).</summary>
[Flags]
internal enum CatchPlanHold
{
    /// <summary>Nothing holds it.</summary>
    None = 0,
    /// <summary>
    /// Its ignition is more than CatchIgnitionAgreeS from the one CatchIgnitionLookbackS before it, or there is no plan that far back yet: its ignition rule waits
    /// for CatchSwungHandoverLeadS before the ignition, not THREE-DOF TAKEOVER BEFORE IGNITION.
    /// </summary>
    Swung = 1,
    /// <summary>It is more than CatchPlanHandoverEarliestS before the handing-over mode's ground.</summary>
    TooEarly = 2,
}

/// <summary>What a catch does when its standby has no plan for the hand-over (CatchApproachRules.NoPlanBackstop).</summary>
internal enum NoPlanAction
{
    /// <summary>Nothing yet, or a plan is ready.</summary>
    None,
    /// <summary>Wave the catch off ("NO TOUCHDOWN PLAN"): the standby starts again for the ground off the structure.</summary>
    WaveOff,
    /// <summary>Hand over to touchdown guidance with its cold solve still running.</summary>
    ForceHandover,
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
    /// THE EARLIEST A CATCH'S MARGIN HAND-OVER COMES, s before the standby plan's ignition (HandoverDue's marginLeadMaxS): a corridor margin that runs low further out
    /// waits until then; the hand-over by ignition (THREE-DOF TAKEOVER BEFORE IGNITION) comes after it.
    ///  WHY (harness 2026-11-29 03:31-04:08). Right after the standby's cold solve converged near 2 km its warm plans swung their burn while they settled, and the
    ///  margin rule handed catches over there, 23-27 s before the ignition, on two plans in a row under the mass floor or a 0.5 m funnel excess. Handing over early
    ///  wins nothing back: those ships planned 32-34 s burns and ran dry, where the ones handed over at the latest (5 s before the ignition, 740-840 m) did not. The
    ///  margin is the standby's tightening, so a hand-over 10 s out still has the flown corridor to meet.
    ///  10 s, not the catch-harness line's 20 (18308542, on a line whose catch hand-over by ignition came 15 s before it; here it comes 5 s before): the
    ///  flights handed over 23-27 s out (03:31:50, 03:32:14, 03:39:09, 03:51:58, 03:52:10, 03:52:22) planned their burns up from about 23 s to 28-33 s some 13-17 s
    ///  before the ignition and lit at 847-917 m, so a hand-over 20 s out would still come before that growth; the one handed over 9.1 s out (03:58:20) planned
    ///  14-17 s burns and lit at 449 m, as the ones handed over at the latest did (310-580 m). AFC_XBF_CatchMarginHandoverLeadMaxS overrides it for an A/B.
    /// </summary>
    public const double CatchMarginHandoverLeadMaxS = 10.0;

    /// <summary>
    /// THE EARLIEST A CATCH IS HANDED OVER ON ITS STANDBY PLAN'S OWN RULES (the ignition less THREE-DOF TAKEOVER BEFORE IGNITION, and the turn-away), s before the
    /// handing-over mode's ground (HandoverDue's planEarliestS). The backstops are not held to it: the corridor margin (CatchMarginHandoverLeadMaxS before the
    /// ignition), the mode's ground less THREE-DOF TAKEOVER BEFORE IMPACT, and the no-plan backstop (NoPlanBackstop).
    ///  WHY (2026-11-29 15:01, 15:09, 15:11). Bellyflop handed the Starship over at 1773, 1793 and 1559 m, 36, 37 and 33 s before its ground, on standby plans whose
    ///  burns had grown to 59-63, 55 and 43 s and which lit about 5 s out. The catch probe then found plans lit 29 s and 25.5 s later (15:01, 15:11), which left
    ///  touchdown a 26-30 s coast from 1.5-1.7 km (15:01 swung 224 m west past the tower and lit 68 m off), or found none and the 55 s burn lit at 1537 m (15:09).
    ///  Every catch handed over by bellyflop's rules earlier that day (sixteen, 09:02-13:36) came 12-21 s before bellyflop's ground, at 517-981 m, on 12-18 s burns.
    ///  25 s leaves those 4 s, and holds the three above 8-12 s.
    /// </summary>
    public const double CatchPlanHandoverEarliestS = 25.0;

    /// <summary>
    /// A SWUNG catch standby plan's ignition rule (CatchPlanHold.Swung): its hand-over waits for this long before its ignition, s, not THREE-DOF TAKEOVER BEFORE
    /// IGNITION (whichever is shorter), so the standby has a second more to settle, and never longer: the catch probe runs only with CatchProbeMinCoastS (3 s,
    /// CatchProbe.cs) left to the ignition, and its dispatch comes a step or two after the hand-over (0.1-0.2 s in the 2026-11-29 flights), so held to the ignition
    /// itself the hand-over would skip the probe and fly the swung plan unprobed. The turn-away rule is not held by a swing.
    ///  NO WHOLE-PLAN DEFECT BAR: standby plans at the hand-over are routinely not physical over the whole plan, which is what the probe replaces (its "its end no
    ///  bar"): 09:08 2.04x, 09:12 1.34x, 09:32-09:38 1.36-5.31x, 10:51 1.42x, 13:29 1.02x, 13:36 1.05x, all handed over 12-21 s before bellyflop's ground and the
    ///  probe's plan flown; a defect bar held those to bellyflop's ground less 12 s, past their ignition or inside the probe's 3 s (2026-11-29 review).
    /// </summary>
    public const double CatchSwungHandoverLeadS = 4.0;

    /// <summary>
    /// A catch's standby plan has SWUNG (CatchIgnitionSwing.Settled) when its ignition is more than this many seconds from the ignition of the plan published at
    /// least CatchIgnitionLookbackS before it. Settled plans move theirs about a second a second or less: 13:20's standby lit at 74169.5-74175.6 over 34 s, each
    /// logged plan within 1.3 s of the one a second before; in the thirteen catches logged that were handed over 12-21 s before bellyflop's ground (09:08-13:36), the logged plans of the
    /// last 8 s before the hand-over moved theirs 1.9 s at most. 15:01's plan handed over lit 18.6 s before the plan a second earlier's; 15:11's lit 9 s and then
    /// 4.2 s earlier than the plan a second before (the logged plans, one a second).
    /// </summary>
    public const double CatchIgnitionAgreeS = 3.0;

    /// <summary>How far back, s of plan time, a catch standby plan's ignition is compared (CatchIgnitionAgreeS): about the logged plans' spacing, and ten re-solves.</summary>
    public const double CatchIgnitionLookbackS = 1.0;

    /// <summary>
    /// What holds a catch's standby plan's own hand-over rules now (the ignition less the lead, the turn-away): a swung ignition (<paramref name="settled"/> false:
    /// CatchIgnitionSwing.Settled; the ignition rule waits for CatchSwungHandoverLeadS), or earlier than <paramref name="earliestS"/> before the handing-over mode's
    /// ground <paramref name="modeEnd"/> (both rules wait for it).
    /// </summary>
    public static CatchPlanHold CatchPlanHoldWhy(double now, double modeEnd, bool settled, double earliestS = CatchPlanHandoverEarliestS)
    {
        CatchPlanHold why = CatchPlanHold.None;
        if (!settled)
            why |= CatchPlanHold.Swung;
        if (double.IsFinite(modeEnd) && now < modeEnd - Math.Max(earliestS, 0.0))
            why |= CatchPlanHold.TooEarly;
        return why;
    }

    /// <summary>The hold's reasons for the log, e.g. "ITS IGNITION SWUNG 18.6 s EARLIER IN 1.0 s, 36 s FROM BELLYFLOP'S GROUND (EARLIEST 25 s)".</summary>
    public static string CatchPlanHoldText(CatchPlanHold why, double swingS, double swingOverS, double toEndS, double earliestS, string modeGround)
    {
        var parts = new List<string>();
        if ((why & CatchPlanHold.Swung) != 0)
            parts.Add(double.IsFinite(swingS)
                ? FormattableString.Invariant($"ITS IGNITION SWUNG {Math.Abs(swingS):F1} s {(swingS < 0 ? "EARLIER" : "LATER")} IN {swingOverS:F1} s")
                : "NO EARLIER PLAN TO CHECK ITS IGNITION AGAINST");
        if ((why & CatchPlanHold.TooEarly) != 0)
            parts.Add(FormattableString.Invariant($"{toEndS:F0} s FROM {modeGround} (EARLIEST {earliestS:F0} s)"));
        return string.Join(", ", parts);
    }

    /// <summary>
    /// When the hand-over to touchdown guidance is due, and why: the earliest of the standby plan's ignition less <paramref name="leadS"/>, the handing-over mode's ground
    /// less <paramref name="impactLeadS"/> (relative to that mode's own plan, so never a fixed height) and <paramref name="turnAway"/>; for a catch whose corridor margin
    /// runs low (<paramref name="marginLow"/>), now, but no earlier than <paramref name="marginLeadMaxS"/> before the ignition (CatchMarginHandoverLeadMaxS). Without a
    /// catch this is today's rule exactly.
    /// A CATCH'S PLAN RULES (the ignition less the lead, the turn-away) come no earlier than <paramref name="planEarliestS"/> before <paramref name="modeEnd"/>
    /// (CatchPlanHandoverEarliestS), and on a plan whose ignition has swung (<paramref name="planSettled"/> false, CatchIgnitionSwing.Settled) the ignition rule's
    /// lead is <paramref name="swungLeadS"/> where that is shorter (CatchSwungHandoverLeadS); the margin and the mode's ground less the lead are backstops and are
    /// not held. The defaults (settled, no earliest) are the rule as it was before 2026-11-29 15:11 exactly.
    /// </summary>
    public static (double Due, HandoverReason Reason) HandoverDue(double now, double ignition, double leadS, double modeEnd, double impactLeadS, double turnAway,
                                                                bool isCatch, bool marginLow, double marginLeadMaxS = CatchMarginHandoverLeadMaxS,
                                                                bool planSettled = true, double planEarliestS = double.PositiveInfinity,
                                                                double swungLeadS = CatchSwungHandoverLeadS)
    {
        double byIgnition = ignition - Math.Max(leadS, 0.0), byImpact = modeEnd - Math.Max(impactLeadS, 0.0);
        if (isCatch)
        {
            if (!planSettled)
                byIgnition = ignition - Math.Max(Math.Min(leadS, swungLeadS), 0.0);
            double earliest = modeEnd - Math.Max(planEarliestS, 0.0);
            if (double.IsFinite(earliest))
            {
                byIgnition = Math.Max(byIgnition, earliest);
                turnAway = Math.Max(turnAway, earliest);
            }
        }
        double due = Math.Min(Math.Min(byIgnition, byImpact), turnAway);
        if (isCatch && marginLow && now < due && !(now < ignition - marginLeadMaxS))
            return (now, HandoverReason.CatchMargin);
        if (!(now >= due))
            return (due, HandoverReason.None);
        HandoverReason why = now >= turnAway && turnAway <= Math.Min(byIgnition, byImpact) ? HandoverReason.TurnAway
            : byIgnition <= byImpact ? HandoverReason.Ignition : HandoverReason.Impact;
        return (due, why);
    }

    /// <summary>What the margin rule reads off a standby plan's excess (CatchMarginTracker.Note): the geometry alone, never the mass floor's PROPELLANT flag.</summary>
    public static double MarginReading(CatchExcess excess) => excess?.GeometryWorst ?? 0.0;

    // ---------------------------------------------------------------- no standby plan

    /// <summary>
    /// A catch's backstop when its standby has published no plan the hand-over can take (NoPlanBackstop): the catch is waved off this long before the handing-over mode's
    /// ground, s, so the standby starts again for a ground landing off the structure while there is height to plan it.
    /// </summary>
    public const double NoPlanWaveOffLeadS = 20.0;

    /// <summary>
    /// How long a standby must have gone without a plan the hand-over can take before the backstop acts, s, the wave-off and the forced hand-over alike: the standby's
    /// own restart after a stale plan (SixDofStandbyStaleRestartS), so a standby between a restart and its next plan, or one a refused re-solve has left a moment
    /// past the hand-over's plan age, is not waved off or taken for it.
    /// </summary>
    public const double NoPlanWaveOffAfterS = 3.0;

    /// <summary>
    /// What a catch does with no standby plan ready at <paramref name="now"/>, once the standby has had none for NoPlanWaveOffAfterS (<paramref name="noPlanForS"/>):
    /// from <paramref name="modeEnd"/> less <paramref name="impactLeadS"/> (THREE-DOF TAKEOVER BEFORE IMPACT, the published plan's own backstop) with a standby running
    /// (<paramref name="standbyRunning"/>), hand over anyway, so touchdown guidance flies on with its cold solve rather than the handing-over mode flying the craft into
    /// the structure; before that, from <paramref name="modeEnd"/> less <paramref name="waveOffLeadS"/>, wave the catch off, once (<paramref name="wavedOff"/>), unless
    /// the standby's cold solve is worth waiting for (<paramref name="coldSolveWorthWaiting"/>: ColdSolveWorthWaiting, its gate falling or near), which the forced
    /// hand-over then takes on. Nothing with a plan ready: the hand-over rule (HandoverDue) has it.
    ///  WHY (harness 2026-11-29 03:58 p6 and 04:08 p2). Every hand-over rule, the impact backstop included, read the published plan, and those standbys never published
    ///  one: their cold solves were restarted eleven times from 2 km down to 63 m, and bellyflop flew the ship into the tower belly first at 41 m/s.
    /// </summary>
    public static NoPlanAction NoPlanBackstop(double now, double modeEnd, bool planReady, double noPlanForS, bool standbyRunning, bool wavedOff,
                                              double waveOffLeadS = NoPlanWaveOffLeadS, double impactLeadS = 12.0, bool coldSolveWorthWaiting = false)
    {
        if (planReady || !double.IsFinite(modeEnd) || noPlanForS < NoPlanWaveOffAfterS)
            return NoPlanAction.None;
        if (standbyRunning && now >= modeEnd - Math.Max(impactLeadS, 0.0))
            return NoPlanAction.ForceHandover;
        if (!wavedOff && now >= modeEnd - Math.Max(waveOffLeadS, 0.0) && !coldSolveWorthWaiting)
            return NoPlanAction.WaveOff;
        return NoPlanAction.None;
    }

    /// <summary>
    /// Whether a catch standby's cold solve is worth waiting for rather than waving the catch off (NoPlanBackstop): more than ColdGateWindow iterations run, and its
    /// gate still falling fast enough to get through within <paramref name="iterationsLeft"/> (ColdGateStillFalling) or near it (the last window's best within
    /// ColdGateNearRatio). A solve too new to judge is not: a wave-off holds for evidence, not for hope.
    /// </summary>
    public static bool ColdSolveWorthWaiting(IReadOnlyList<double> gates, int iterationsLeft)
    {
        if (gates == null || gates.Count <= ColdGateWindow)
            return false;
        if (ColdGateStillFalling(gates, iterationsLeft))
            return true;
        double best = double.PositiveInfinity;
        for (int i = gates.Count - ColdGateWindow; i < gates.Count; i++)
            if (double.IsFinite(gates[i]))
                best = Math.Min(best, gates[i]);
        return best <= ColdGateNearRatio;
    }

    // ---------------------------------------------------------------- the standby's cold solve

    /// <summary>The iterations over which a catch standby's cold-solve gate is judged to be falling (ColdGateStillFalling).</summary>
    public const int ColdGateWindow = 4;

    /// <summary>A cold solve whose latest gate is more than this many times its best in the window has run off, and is not falling (ColdGateStillFalling).</summary>
    public const double ColdGateRunOffShare = 2.0;

    /// <summary>A stalled iterate seeds the restart only while its own gate is under this many times the tolerances; past it, the formula's seed does.</summary>
    public const double ColdIterateSeedMaxGate = 5.0;

    /// <summary>
    /// A cold solve whose best gate in the last ColdGateWindow iterations is within this many times the tolerances is NEAR (CatchColdStalled): it runs on
    /// ColdGateNearExtraIterations past the guidance's stall count before a flat gate restarts it.
    ///  WHY (harness 2026-11-29). The 50-node solves that published sat flat at 1.46-1.47 and then dropped straight through: 04:24:08 went 1.47, 1.46, then 0.63
    ///  at its tenth; 04:24:44 1.47 three times, 1.46, then 0.633 at its twelfth. The never flights' 50-node solves were restarted at their twelfth after five
    ///  iterations at 1.44-1.48, which the fall alone (ColdGateStillFalling) restarts the same.
    /// </summary>
    public const double ColdGateNearRatio = 1.5;

    /// <summary>The iterations a NEAR cold solve (ColdGateNearRatio) runs on past the guidance's stall count.</summary>
    public const int ColdGateNearExtraIterations = 4;

    /// <summary>
    /// The restart of a catch standby's run of stalled cold solves from which the stalled iterate seeds the next (CatchColdRestart's iterateSeeds), 1-based: the first
    /// restart is the formula's seed as flown, which converged the 2026-11-29 03:52:22 p5 and 03:57:56 p2 restarts in 8-10 iterations; the iterate's seed, there for
    /// the never flights' eleven formula restarts, is not flown. AFC_XBF_CatchIterateSeedFromRestart overrides it (1: every restart).
    /// </summary>
    public const int CatchIterateSeedFromRestart = 2;

    /// <summary>
    /// Whether a cold solve's gate (the warm gate's ratio after each iteration, in order; one not finite counts as +infinity) is still falling fast enough to be worth
    /// running on: the best within the last <paramref name="window"/> iterations under the best before them, by a ratio that, kept up, brings it through the gate (1.0)
    /// within <paramref name="iterationsLeft"/> more iterations, its latest iterate not run off from that best (ColdGateRunOffShare). True while there are no more
    /// iterations than the window.
    ///  The 2026-11-29 04:08 p2 standby's first cold solve went 2.59, 2.61, 2.36, 2.27, 2.28, 1.59, 1.60, 1.62, 1.25 from its fourth iteration and was restarted at the
    ///  twelfth as stalled (Ksa6DofGuidance.NeedsMoreNodes asks only that twelve have run); its 50-node restart sat at 1.47-1.44 for five, which at that rate needs some
    ///  seventy more: a stall. The 04:06 p6 standby's first went 1.55, 1.58, 1.20, 1.19, 1.17, 1.16 to its twelfth: falling, and near.
    /// </summary>
    public static bool ColdGateStillFalling(IReadOnlyList<double> gates, int iterationsLeft, int window = ColdGateWindow)
    {
        if (gates == null || gates.Count <= window)
            return true;
        int n = gates.Count;
        double before = double.PositiveInfinity, best = double.PositiveInfinity;
        for (int i = 0; i < n; i++)
        {
            double g = double.IsFinite(gates[i]) && gates[i] >= 0.0 ? gates[i] : double.PositiveInfinity;
            if (i < n - window)
                before = Math.Min(before, g);
            best = Math.Min(best, g);
        }
        if (!double.IsFinite(best))
            return false;
        // Not one whose latest iterate has run off from its best (the 03:58 p6 standby's from 685 m: 10.6 to 50.5 in two).
        double last = gates[n - 1];
        if (double.IsFinite(last) && last > ColdGateRunOffShare * best)
            return false;
        if (best <= 1.0 || !double.IsFinite(before))
            return true;
        if (!(best < before))
            return false;
        // Windows still to go at this window's ratio: ln(1 / best) / ln(best / before).
        double windows = Math.Log(best) / Math.Log(before / best);
        return windows * window <= Math.Max(iterationsLeft, 0);
    }

    /// <summary>
    /// Whether a catch's cold solve (the standby's, or touchdown guidance's after it took the standby) has stalled: the guidance's own flag
    /// (<paramref name="needsMoreNodes"/>: its stall count of iterations run, the gate not met), its gate no longer falling fast enough to get through within
    /// <paramref name="iterationsLeft"/> (ColdGateStillFalling), and not NEAR the gate (ColdGateNearRatio) within ColdGateNearExtraIterations past
    /// <paramref name="stallIterations"/>.
    /// </summary>
    public static bool CatchColdStalled(bool needsMoreNodes, IReadOnlyList<double> gates, int iterationsLeft, int stallIterations = 12)
    {
        if (!needsMoreNodes || ColdGateStillFalling(gates, iterationsLeft))
            return false;
        if (gates != null && gates.Count < stallIterations + ColdGateNearExtraIterations)
        {
            double best = double.PositiveInfinity;
            for (int i = Math.Max(gates.Count - ColdGateWindow, 0); i < gates.Count; i++)
                if (double.IsFinite(gates[i]))
                    best = Math.Min(best, gates[i]);
            if (best <= ColdGateNearRatio)
                return false;
        }
        return true;
    }

    /// <summary>
    /// A catch standby's cold solve after an iteration that did not reach the gate: whether to restart it, and from what. <paramref name="needsMoreNodes"/> is the
    /// guidance's own stall flag (twelve iterations run, the gate not met), which restarts it only once it has stalled (CatchColdStalled: the gate no longer falling
    /// fast enough to get through it by the limit, and not near it); <paramref name="coldLimit"/> iterations restart it whatever. A restart is seeded with the stalled
    /// iterate's burn and coast (<paramref name="iterSigma"/>, <paramref name="iterCoast"/>) when <paramref name="iterateSeeds"/> (CatchIterateSeedFromRestart) and
    /// the gate its last iteration reached (<paramref name="gates"/>' last) is under ColdIterateSeedMaxGate, else with the formula's (<paramref name="seedSigma"/>,
    /// <paramref name="seedCoast"/>).
    ///  WHY (2026-11-29 04:08 p2). Every restart went back to bellyflop's 15 s seed, and the burn the solve had grown from it, about 1.5 s an iteration toward the 23-29 s
    ///  its iterates reached, was thrown away each time: eleven restarts from 2 km to 63 m, and no plan.
    /// </summary>
    public static (bool Restart, double Sigma, double Coast, bool FromIterate) CatchColdRestart(bool needsMoreNodes, int coldIterations, int coldLimit,
                                                                                        IReadOnlyList<double> gates, double iterSigma, double iterCoast,
                                                                                        double seedSigma, double seedCoast, bool iterateSeeds = true,
                                                                                        int stallIterations = 12)
    {
        bool stalled = CatchColdStalled(needsMoreNodes, gates, coldLimit - coldIterations, stallIterations);
        if (!stalled && coldIterations < coldLimit)
            return (false, seedSigma, seedCoast, false);
        // The gate of the iteration just run, not the guidance's last gated ratio, which an iteration refused before the gate leaves at an earlier one's.
        double lastGate = gates is { Count: > 0 } ? gates[^1] : double.PositiveInfinity;
        bool usable = iterateSeeds && double.IsFinite(lastGate) && lastGate <= ColdIterateSeedMaxGate && double.IsFinite(iterSigma) && iterSigma > 0.0
                      && double.IsFinite(iterCoast) && iterCoast >= 0.0;
        return usable ? (true, iterSigma, iterCoast, true) : (true, seedSigma, seedCoast, false);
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

    /// <summary>No plan noted since the last Reset: the next Note is the first.</summary>
    public bool Fresh => double.IsPositiveInfinity(_least);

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

/// <summary>
/// A catch standby's plans' ignitions, for the hand-over (CatchApproachRules.CatchPlanHoldWhy): each published plan noted once, by its node 0's time and its
/// ignition, and SETTLED while the newest's ignition is within CatchIgnitionAgreeS of the ignition of the newest plan at least CatchIgnitionLookbackS older than
/// it. With no plan that far back it is not settled: one plan alone says nothing about a swing.
///  WHY (2026-11-29 15:01): the standby plans' burns went 17.5, 7.3, 9.5, 20.9, 19.1 s and then 59.3 and 62.9 s lit 5-6 s out, while bellyflop yawed 25 deg and
///  pitched 26 deg in 6 s, and the hand-over took the last of them at its ignition less the lead.
/// </summary>
internal sealed class CatchIgnitionSwing
{
    /// <summary>Plans kept, s of plan time behind the newest: well past the lookback.</summary>
    public const double KeepS = 10.0;

    private readonly List<(double At, double Ignition)> _plans = new();
    private object? _last;

    /// <summary>Plans noted since the last Reset.</summary>
    public int Count => _plans.Count;

    /// <summary>The newest plan's ignition less the reference's (CatchIgnitionLookbackS back), s; NaN with no reference. Negative: the ignition came earlier.</summary>
    public double Shift { get; private set; } = double.NaN;

    /// <summary>The plan time between the newest plan and its reference, s; NaN with none.</summary>
    public double ShiftOverS { get; private set; } = double.NaN;

    /// <summary>Whether the newest plan's ignition agrees with its reference's (CatchIgnitionAgreeS).</summary>
    public bool Settled { get; private set; }

    /// <summary>Starts again: a new standby, or a refused hand-over that restarts it.</summary>
    public void Reset()
    {
        _plans.Clear();
        _last = null;
        Shift = ShiftOverS = double.NaN;
        Settled = false;
    }

    /// <summary>
    /// One published standby plan (<paramref name="plan"/>, compared by reference so a plan read on every step counts once), its node 0 at <paramref name="at"/> and
    /// its ignition at <paramref name="ignition"/>, sim s. False when it was noted already.
    /// </summary>
    public bool Note(object? plan, double at, double ignition, double agreeS = CatchApproachRules.CatchIgnitionAgreeS, double lookbackS = CatchApproachRules.CatchIgnitionLookbackS)
    {
        if (plan != null && ReferenceEquals(plan, _last))
            return false;
        _last = plan;
        if (!double.IsFinite(at) || !double.IsFinite(ignition))
        {
            Settled = false;
            Shift = ShiftOverS = double.NaN;
            return true;
        }
        // A plan older than the newest (a restart's) starts the history again.
        if (_plans.Count > 0 && at < _plans[^1].At)
            _plans.Clear();
        _plans.Add((at, ignition));
        _plans.RemoveAll(p => p.At < at - KeepS);
        int reference = -1;
        for (int i = _plans.Count - 2; i >= 0; i--)
            if (_plans[i].At <= at - lookbackS)
            {
                reference = i;
                break;
            }
        if (reference < 0)
        {
            Shift = ShiftOverS = double.NaN;
            Settled = false;
            return true;
        }
        Shift = ignition - _plans[reference].Ignition;
        ShiftOverS = at - _plans[reference].At;
        Settled = Math.Abs(Shift) <= Math.Max(agreeS, 0.0);
        return true;
    }
}
