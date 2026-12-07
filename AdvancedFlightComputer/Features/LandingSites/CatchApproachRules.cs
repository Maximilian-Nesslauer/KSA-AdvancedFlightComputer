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
    /// <summary>A catch from a retro glide: the glide's own ignition comes within the lead (CatchApproachRules.RetroCatchHandoverDue), the backstop that never leaves a catch to entry guidance's burn.</summary>
    GlideIgnition,
}

/// <summary>What holds a catch's hand-over on its standby plan's own rules, the ignition and the turn-away (CatchApproachRules.CatchPlanHoldWhy).</summary>
[Flags]
internal enum CatchPlanHold
{
    /// <summary>Nothing holds it.</summary>
    None = 0,
    /// <summary>
    /// Its plans do not show a COMMITTED IGNITION (CatchIgnitionCommit.Committed): over the window, the time to their ignition has not been falling at about a second
    /// a second, or there are not yet enough plans to tell. Both plan rules wait for one.
    /// </summary>
    Uncommitted = 1,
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
    /// <remarks>The planner flies the craft's position plus this offset to zero, so the aim point is the site MINUS the offset: +aimShort * bearing is short of
    /// the site, -overfly * open and -aimShort * open are out on the open side.
    /// A catch that declares an open side but no overfly takes BELLYFLOP AIM SHORT along that open side, out from the catch point away from
    /// the tower (<paramref name="catchOpen"/>, -aimShort * open; 43866a3a had +, which aimed the fall 50 m into the tower side), not along the bearing: along the bearing the short point sat off the arms' centreline by the aim short
    /// times the sine of the angle between the approach and the arms (the user, 2026-11-30: "consistently off to the side, but still aligned with the
    /// target"). On the open side every approach ends on the arms' centreline, short of the arms and drifting back toward them.</remarks>
    public static (double X, double Y) BellyflopAimOffset(double aimShortM, double bearingX, double bearingY, bool catchOverfly, double overflyM, double openX, double openY,
        bool catchOpen = false)
        => catchOverfly && double.IsFinite(openX) && double.IsFinite(openY)
            ? (-Math.Max(overflyM, 0.0) * openX, -Math.Max(overflyM, 0.0) * openY)
            : catchOpen && double.IsFinite(openX) && double.IsFinite(openY) && (openX * openX + openY * openY) > 0.25
                ? (-Math.Max(aimShortM, 0.0) * openX, -Math.Max(aimShortM, 0.0) * openY)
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
    /// A COMMITTED IGNITION (CatchIgnitionCommit): the window of standby plans its rate is measured over, in hand-over leads (THREE-DOF TAKEOVER BEFORE IGNITION):
    /// twice the lead, so a plan handed over at its ignition less the lead has shown that ignition holding from three leads out.
    ///  WHY (2026-11-29 17:29-18:44). The 25 s floor (CatchPlanHandoverEarliestS, gone) held six of nine catches to 23-25 s before bellyflop's ground on plans that
    ///  lit about 5 s ahead with 35-56 s burns, their ignition sliding along with the clock; three crashed. Over one lead, 17:32:25's plans looked committed at
    ///  74144-74148 (the ignition held at 74152-74153 while the time to it fell from 8.8 s to 5 s) and then slid on; over two the window takes in the 4.6 s jump
    ///  before that, and every replay in CatchHandoverGuardChecks comes out as below.
    /// </summary>
    public const double CommitWindowLeads = 2.0;

    /// <summary>
    /// A COMMITTED IGNITION's rate tolerance (CatchIgnitionCommit), s of ignition drift per s of plan time: the midpoint between a committed ignition (it stays put,
    /// the time to it falls a second a second) and a sliding one (it moves with the clock, the time to it holds). The measured drift must be inside it by
    /// CommitSigmas of its uncertainty.
    /// </summary>
    public const double CommitRateTolerance = 0.5;

    /// <summary>
    /// How many of the measured drift's uncertainties (CatchIgnitionCommit.RateUncertainty) must fit inside CommitRateTolerance: the larger of the fit's own standard
    /// error (the scatter of the plans' ignitions about it) and the window's sampling resolution, one re-solve spacing over the window.
    /// </summary>
    public const double CommitSigmas = 2.0;

    /// <summary>What holds a catch's standby plan's own hand-over rules now (the ignition less the lead, the turn-away): an ignition not committed (CatchIgnitionCommit.Committed).</summary>
    public static CatchPlanHold CatchPlanHoldWhy(bool committed) => committed ? CatchPlanHold.None : CatchPlanHold.Uncommitted;

    /// <summary>The hold's reasons for the log, e.g. "ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL 0.04 s A SECOND (+-0.12) OVER 9.8 s OF 48 PLANS, NOT ABOUT 1".</summary>
    public static string CatchPlanHoldText(CatchPlanHold why, CatchIgnitionCommit commit)
    {
        if ((why & CatchPlanHold.Uncommitted) == 0)
            return "";
        if (commit == null || !double.IsFinite(commit.Rate))
            return FormattableString.Invariant(
                $"ITS IGNITION NOT COMMITTED: {commit?.WindowCount ?? 0} PLANS OVER {(commit != null && double.IsFinite(commit.WindowSpanS) ? commit.WindowSpanS : 0.0):F1} s, TOO FEW TO TELL");
        string text = FormattableString.Invariant(
            $"ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL {1.0 - commit.Rate:F2} s A SECOND (+-{commit.RateUncertainty:F2}) OVER {commit.WindowSpanS:F1} s OF {commit.WindowCount} PLANS");
        if (!commit.Steady && double.IsFinite(commit.OlderRate) && double.IsFinite(commit.NewerRate))
            return text + FormattableString.Invariant(
                $", NOT STEADY: {1.0 - commit.OlderRate:F2} (+-{commit.OlderRateUncertainty:F2}) OVER THE OLDER HALF, {1.0 - commit.NewerRate:F2} (+-{commit.NewerRateUncertainty:F2}) OVER THE NEWER");
        return text + ", NOT ABOUT 1";
    }

    /// <summary>
    /// When the hand-over to touchdown guidance is due, and why: the earliest of the standby plan's ignition less <paramref name="leadS"/>, the handing-over mode's ground
    /// less <paramref name="impactLeadS"/> (relative to that mode's own plan, so never a fixed height) and <paramref name="turnAway"/>; for a catch whose corridor margin
    /// runs low (<paramref name="marginLow"/>), now, but no earlier than <paramref name="marginLeadMaxS"/> before the ignition (CatchMarginHandoverLeadMaxS). Without a
    /// catch this is today's rule exactly.
    /// A CATCH'S PLAN RULES (the ignition less the lead, the turn-away) only on a COMMITTED IGNITION (<paramref name="planCommitted"/>: CatchIgnitionCommit.Committed);
    /// the margin and the mode's ground less the lead are backstops and are never held. The default (committed) is the rule as it was before 2026-11-29 15:11 exactly.
    /// </summary>
    public static (double Due, HandoverReason Reason) HandoverDue(double now, double ignition, double leadS, double modeEnd, double impactLeadS, double turnAway,
                                                                bool isCatch, bool marginLow, double marginLeadMaxS = CatchMarginHandoverLeadMaxS,
                                                                bool planCommitted = true)
    {
        double byIgnition = ignition - Math.Max(leadS, 0.0), byImpact = modeEnd - Math.Max(impactLeadS, 0.0);
        if (isCatch && !planCommitted)
        {
            byIgnition = double.PositiveInfinity;
            turnAway = double.PositiveInfinity;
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

    // ---------------------------------------------------------------- a catch from a retro burn

    // A CATCH FROM A RETRO BURN. Entry guidance's glide (3-DOF: RETRO BURN after an orbital entry, a booster's glide after its boostback, LAND NOW's RETRO BURN) ends in
    // touchdown guidance as bellyflop does, so a catch flies through it on the SAME machinery as through bellyflop, not a copy of it: touchdown guidance takes the
    // craft in the glide, before any engine lights, owns the ignition (its standby plans the coast and the burn, and the catch's ignition search locks the ignition),
    // and plans inside the catch's corridor and keep-outs, at chopstick height, as a ground landing's touchdown with its site raised. The hand-over waits for a committed
    // ignition with the same backstops as bellyflop's (HandoverDue, NoPlanBackstop). Only three things differ, below: the switches that let entry guidance fly its own
    // burn are overridden for a catch, the standby starts as early as bellyflop's (TOUCHDOWN FROM before the glide's ground), and the glide's own ignition is one more
    // backstop, since unlike bellyflop the glide lights an engine itself.
    //  WHY (the user, 2026-12-07): "we also need a path for a catch from a retro burn ... as a start, this should use existing catch machinery." Through entry
    //  guidance's own burn, the catch would have been flown on a point-mass plan that knows neither the corridor nor the keep-outs, and handed to touchdown guidance
    //  mid-burn, 5 s from the catch point (ThreeDofSixDofTimeS).

    /// <summary>
    /// Whether touchdown guidance owns the ignition of entry guidance's glide (takes the craft before the engine lights, VehicleAutopilotState.SixDofOwnsIgnition), and
    /// whether entry guidance hands over to it and prepares it at all (ThreeDofSixDofHandover, ThreeDofTouchdownPrepare): the switch as set, or always for a catch
    /// (<paramref name="isCatch"/>), which is never left to entry guidance's own burn.
    /// </summary>
    public static bool RetroTouchdownTakes(bool setting, bool isCatch) => setting || isCatch;

    /// <summary>
    /// Whether touchdown guidance's standby runs in entry guidance's glide at <paramref name="now"/>: <paramref name="prepareS"/> (TOUCHDOWN PREPARES, 15 s) before the
    /// glide's ignition, as before; for a catch also from <paramref name="touchdownFromS"/> (TOUCHDOWN FROM, bellyflop's, 45 s) before the glide's ground, whichever
    /// is earlier, so the catch's ignition search has as long to find and lock an ignition as it has under bellyflop. A plan with no ignition or ground starts nothing.
    /// </summary>
    public static bool RetroStandbyDue(double now, double glideIgnition, double glideEnd, double prepareS, bool isCatch, double touchdownFromS)
        => glideIgnition - now <= prepareS || (isCatch && glideEnd - now <= touchdownFromS);

    /// <summary>
    /// A CATCH'S HAND-OVER FROM A RETRO GLIDE: the catch's own rule (HandoverDue with <paramref name="isCatch"/>: the touchdown plan's ignition less
    /// <paramref name="leadS"/> and the turn-away only on a committed ignition, the margin, the glide's ground less <paramref name="impactLeadS"/>), and the glide's
    /// OWN ignition less the lead (<paramref name="glideIgnition"/>) as one more backstop, never held: unlike bellyflop, the glide lights an engine itself, and a catch
    /// left to that burn is flown on a plan without its corridor or keep-outs. A glide whose burn is shorter than THREE-DOF TAKEOVER BEFORE IMPACT (a booster's 5-7 s)
    /// never reaches it, the ground's backstop comes first; a longer burn (a ship's, after an orbital entry) can. NaN for no glide ignition: HandoverDue's rule alone.
    /// </summary>
    public static (double Due, HandoverReason Reason) RetroCatchHandoverDue(double now, double touchdownIgnition, double leadS, double glideIgnition, double glideEnd,
                                                                          double impactLeadS, double turnAway, bool marginLow, double marginLeadMaxS, bool committed)
    {
        (double due, HandoverReason why) = HandoverDue(now, touchdownIgnition, leadS, glideEnd, impactLeadS, turnAway, true, marginLow, marginLeadMaxS, committed);
        double byGlide = glideIgnition - Math.Max(leadS, 0.0);
        if (why == HandoverReason.CatchMargin || !(byGlide < due))
            return (due, why);
        return (byGlide, now >= byGlide ? HandoverReason.GlideIgnition : HandoverReason.None);
    }

    /// <summary>
    /// The "ground" a retro glide's catch with no standby plan is backstopped on (NoPlanBackstop's modeEnd): the glide's own ground <paramref name="glideEnd"/>, or,
    /// earlier, its ignition less <paramref name="leadS"/> plus <paramref name="impactLeadS"/>, so the forced hand-over (impactLeadS before modeEnd) is due
    /// <paramref name="leadS"/> before the glide lights its own burn, as RetroCatchHandoverDue's glide backstop is with a plan, and the wave-off
    /// (NoPlanWaveOffLeadS before modeEnd) before that. The glide's ground alone for no ignition.
    ///  WHY (review, 2026-12-07). The backstop runs only in the glide, before its ignition (StepEntryTouchdownPrepare). On the glide's ground, a glide burn longer
    ///  than its leads (12 s, 20 s; a booster's after a boostback is 15-20 s) lit with neither due, and entry guidance flew its own burn at the catch with no
    ///  corridor or keep-outs, which is what a catch from a retro burn is there to stop.
    /// </summary>
    public static double RetroNoPlanEnd(double glideIgnition, double glideEnd, double leadS, double impactLeadS)
        => double.IsFinite(glideIgnition) ? Math.Min(glideEnd, glideIgnition - Math.Max(leadS, 0.0) + Math.Max(impactLeadS, 0.0)) : glideEnd;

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
/// ignition, and COMMITTED while, over the plans of the last window (CatchApproachRules.CommitWindowLeads hand-over leads of plan time, filled to within one re-solve
/// spacing), the time to their ignition falls at about a second a second: the least-squares drift of the ignition against plan time (Rate: 0 committed, 1 sliding
/// with the clock) inside CatchApproachRules.CommitRateTolerance by CatchApproachRules.CommitSigmas of its uncertainty (RateUncertainty: the larger of the fit's
/// standard error and one re-solve spacing over the window), and STEADY: the drift over the window's older half and over its newer half apart by no more than
/// CatchApproachRules.CommitRateTolerance beyond CatchApproachRules.CommitSigmas of their combined uncertainty (each measured as the window's is), so a window-wide drift that only averages a jump and a slide is
/// not taken for one that holds (2026-11-29 20:50 p4). A rate on plan time, so it reads the same under time warp; fewer than three plans (in either half) say nothing.
///  WHY (2026-11-29 18:19:47, 18:43:58): the standby's plans lit about 5 s ahead for 15-20 s, the ignition moving with the clock (74143.5, 146.4, 147.4, 150.6,
///  153.5, 155.7), and the hand-over took them at the 25 s floor; 18:21:39's plans moved theirs 0.5-1 s a second and were handed over by bellyflop's ground less the
///  lead; 17:32:25's probe plan held its ignition at 74172.48 to the second.
/// </summary>
internal sealed class CatchIgnitionCommit
{
    private readonly List<(double At, double Ignition)> _plans = new();
    private object? _last;

    /// <summary>Plans noted since the last Reset, within the window.</summary>
    public int Count => _plans.Count;

    /// <summary>The ignition's least-squares drift against plan time over the window, s per s (1 less the rate the time to it falls); NaN with too few plans.</summary>
    public double Rate { get; private set; } = double.NaN;

    /// <summary>The drift's uncertainty: the larger of the fit's standard error and the mean re-solve spacing over the window; NaN with too few plans.</summary>
    public double RateUncertainty { get; private set; } = double.NaN;

    /// <summary>The plans in the window.</summary>
    public int WindowCount { get; private set; }

    /// <summary>The plan time the window's plans span, s.</summary>
    public double WindowSpanS { get; private set; } = double.NaN;

    /// <summary>Whether the newest plans show a committed ignition.</summary>
    public bool Committed { get; private set; }

    /// <summary>Starts again: a new standby, a plan the catch probe put in (CatchProbe.cs), or a refused hand-over that restarts it.</summary>
    public void Reset()
    {
        _plans.Clear();
        _last = null;
        Rate = RateUncertainty = WindowSpanS = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
        WindowCount = 0;
        Committed = Steady = false;
    }

    /// <summary>
    /// One published standby plan (<paramref name="plan"/>, compared by reference so a plan read on every step counts once), its node 0 at <paramref name="at"/> and
    /// its ignition at <paramref name="ignition"/>, sim s, judged over the last <paramref name="windowS"/> s of plan time. False when it was noted already.
    /// </summary>
    public bool Note(object? plan, double at, double ignition, double windowS)
    {
        if (plan != null && ReferenceEquals(plan, _last))
            return false;
        _last = plan;
        if (!double.IsFinite(at) || !double.IsFinite(ignition))
        {
            Committed = Steady = false;
            Rate = RateUncertainty = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
            return true;
        }
        // A plan older than the newest (a restart's) starts the history again.
        if (_plans.Count > 0 && at < _plans[^1].At)
            _plans.Clear();
        _plans.Add((at, ignition));
        double window = Math.Max(windowS, 0.0);
        _plans.RemoveAll(p => p.At < at - window - 1e-9);
        Judge(window);
        return true;
    }

    /// <summary>The ignition's drift over the older half of the window and over the newer half (CatchApproachRules.CommitWindowLeads leads: a lead each), s per s; NaN with too few plans in either.</summary>
    public double OlderRate { get; private set; } = double.NaN;

    /// <inheritdoc cref="OlderRate"/>
    public double NewerRate { get; private set; } = double.NaN;

    /// <summary>Their uncertainties, each as RateUncertainty is for the window (its fit's standard error, or its own sampling resolution: one spacing over the half).</summary>
    public double OlderRateUncertainty { get; private set; } = double.NaN;

    /// <inheritdoc cref="OlderRateUncertainty"/>
    public double NewerRateUncertainty { get; private set; } = double.NaN;

    /// <summary>
    /// The window's two halves drift alike: their rates differ by no more than CatchApproachRules.CommitRateTolerance beyond CatchApproachRules.CommitSigmas of their
    /// combined uncertainty. False with too few plans
    /// in a half to fit (three).
    /// </summary>
    public bool Steady { get; private set; }

    private void Judge(double window)
    {
        int n = _plans.Count;
        WindowCount = n;
        WindowSpanS = n > 0 ? _plans[^1].At - _plans[0].At : double.NaN;
        Committed = Steady = false;
        Rate = RateUncertainty = OlderRate = NewerRate = OlderRateUncertainty = NewerRateUncertainty = double.NaN;
        if (n < 3 || !(WindowSpanS > 0.0))
            return;
        if (!Fit(0, n, out double rate, out double se))
            return;
        double spacing = WindowSpanS / (n - 1);
        Rate = rate;
        RateUncertainty = Math.Max(se, window > 0.0 ? spacing / window : double.PositiveInfinity);
        // Filled: the oldest plan kept within one re-solve spacing of the window's start.
        bool filled = WindowSpanS + spacing >= window - 1e-9;

        // STEADY: one straight line describes the window, the drift over its older half the drift over its newer half within their uncertainties. A drift through
        // zero is not a committed ignition when it is the average of a jump and a slide: at 2026-11-29 20:50 p4 the plans' ignitions fell 14 s in 2 s and then slid
        // along with the clock at 0.8 s a second, and as the jump left the window the whole window's fit passed through a fall of 1.2 s a second (+-0.14), inside the
        // tolerance by its uncertainty; each half's drift was nothing of the kind.
        double mid = _plans[0].At + WindowSpanS / 2.0;
        int split = _plans.FindIndex(p => p.At > mid);
        double half = window / 2.0;
        if (split >= 3 && n - split >= 3 && Fit(0, split, out double ro, out double so) && Fit(split, n, out double rn, out double sn))
        {
            OlderRate = ro;
            NewerRate = rn;
            OlderRateUncertainty = Math.Max(so, half > 0.0 ? spacing / half : double.PositiveInfinity);
            NewerRateUncertainty = Math.Max(sn, half > 0.0 ? spacing / half : double.PositiveInfinity);
            // Unsteady when the halves are apart by more than the tolerance the window's drift is judged against, beyond their uncertainty; not by their precision
            // alone: re-solved every 0.12 s in flight a half's sampling floor is 0.024, and 09:12's halves (0.07 and 0.16, both well inside the tolerance) read as
            // unsteady on a gentle curve, its as-flown hand-over lost (2026-11-29 review). p4's (about -3.1 and +0.8) are nothing like it.
            Steady = Math.Abs(ro - rn) <= CatchApproachRules.CommitRateTolerance + CatchApproachRules.CommitSigmas
                     * Math.Sqrt(OlderRateUncertainty * OlderRateUncertainty + NewerRateUncertainty * NewerRateUncertainty);
        }
        Committed = filled && Steady && Math.Abs(rate) + CatchApproachRules.CommitSigmas * RateUncertainty <= CatchApproachRules.CommitRateTolerance;
    }

    // The least-squares drift of the ignition against plan time over plans [from, to), and its standard error (the scatter about it); false when it cannot be fitted.
    private bool Fit(int from, int to, out double rate, out double se)
    {
        rate = se = double.NaN;
        int n = to - from;
        if (n < 3)
            return false;
        double tm = 0.0, ym = 0.0;
        for (int i = from; i < to; i++)
        {
            tm += _plans[i].At;
            ym += _plans[i].Ignition;
        }
        tm /= n;
        ym /= n;
        double sxx = 0.0, sxy = 0.0;
        for (int i = from; i < to; i++)
        {
            sxx += (_plans[i].At - tm) * (_plans[i].At - tm);
            sxy += (_plans[i].At - tm) * (_plans[i].Ignition - ym);
        }
        if (!(sxx > 0.0))
            return false;
        rate = sxy / sxx;
        double sse = 0.0;
        for (int i = from; i < to; i++)
        {
            double e = _plans[i].Ignition - (ym + rate * (_plans[i].At - tm));
            sse += e * e;
        }
        se = Math.Sqrt(sse / (n - 2) / sxx);
        return true;
    }
}
