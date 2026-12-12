namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// THE FEASIBILITY-FIRST IGNITION's rules for a catch (GuidanceWindow.StepIgnitionSearch, IgnitionSearch.Run), as pure rules for the checks: when a search is due, how
/// long it may take and how early a candidate may light (both from measured solve time), what a landed answer does, and when a plan counts as committed.
/// <para>
/// For a catch in its coast, with FFI on (the default; AFC_X_FFI=0 gives the old rules back for an A/B), it replaces the standby catch probe, NO LATER IGNITION, NO LATER
/// TOUCHDOWN, NO LIGHT ON A POOR PLAN (the ignition hold) and the probe's commitment shortcut (Ksa6DofGuidance.IgnitionCapArmed). Between searches the ignition is
/// LOCKED in both directions (Ksa6DofGuidance.SetSearchedIgnition): only the next search moves it. A plan is committed, for the hand-over's own rules, while a search's
/// ignition is locked on it.
/// </para>
/// <para>
/// CATCH-ONLY AT FIRST: a ground landing with a coast (a booster's, a Starship's flip to the pad) keeps NO LATER IGNITION. The search itself is general - any plan with
/// a coast has an ignition to find - but its tests read the catcher's numbers (IgnitionSearch.Limits: the envelope's end speed, the funnel's radius, the mass floor),
/// and offline it was checked on the catch tracks alone (--ignition-alt); the booster's --6dof-coast plans never carried the phantom it removes.
/// </para>
/// </summary>
internal static class IgnitionSearchRules
{
    /// <summary>AFC_X_FFI=0: the catch's old ignition rules (the probe, NO LATER IGNITION and TOUCHDOWN, the hold, the commitment shortcut). On otherwise.</summary>
    public static readonly bool On = Environment.GetEnvironmentVariable("AFC_X_FFI") != "0";

    /// <summary>NO LATER IGNITION's cap, s (Scvx6DofConfig.CoastGrowthCapS, Ksa6DofSetup): how much later than the earliest ignition promised a re-solve may light.</summary>
    public const double NoLaterIgnitionS = 0.2;

    /// <summary>
    /// NO LATER IGNITION for a plan built now (Ksa6DofSetup.TryBuild), s, or -1 for none: none only where the search replaces it - FFI <paramref name="on"/>, a catch's
    /// corridor (<paramref name="catchLayout"/>) and the search running for this plan (<paramref name="searchRuns"/>: a catch aim set, in its coast). A wave-off's
    /// legs keep the structure's boxes, so a corridor, but no aim and no search: they keep the cap (2026-12-06 review, B2: a Starship's divert, coast then relight,
    /// had neither and its ignition slid later on every re-solve).
    /// </summary>
    public static double CoastGrowthCapS(bool on, bool catchLayout, bool searchRuns) => on && catchLayout && searchRuns ? -1.0 : NoLaterIgnitionS;

    /// <summary>
    /// The least sim time between two searches' dispatches, s: about once a second, as designed. AFC_X_FFI_PERIOD overrides it for an A/B. Offline a 2.5 s period caught
    /// 3 of 3 at no truth error but 1 of 3 at +0.3 m/s^2, so a search too slow for its period is made smaller (fewer tests, IgnitionSearch.Options), not rarer.
    /// </summary>
    public static readonly double PeriodS = double.TryParse(Environment.GetEnvironmentVariable("AFC_X_FFI_PERIOD"), System.Globalization.NumberStyles.Float,
        System.Globalization.CultureInfo.InvariantCulture, out double p) && p > 0.0 ? p : 1.0;

    /// <summary>The search's resolution, s: the bisection stops when the latest physical coast and the earliest refused are this close.</summary>
    public const double ToleranceS = 0.25;

    /// <summary>SCvx iterations a candidate is solved with, from the candidate before it, at the refined price over the whole plan (--ignition-alt's).</summary>
    public const int IterationsPerTest = 8;

    /// <summary>Tests a search takes before any is measured (--ignition-alt: 4.7 on average).</summary>
    public const double TestsPrior = 5.0;

    /// <summary>A measured average's new sample weight (the wall time an SCvx iteration took, the tests a search took).</summary>
    public const double MeasuredWeight = 0.3;

    /// <summary>A measured average moved on by <paramref name="sample"/>: the sample itself when there is no average yet.</summary>
    public static double Average(double average, double sample)
        => !double.IsFinite(sample) ? average : !double.IsFinite(average) || !(average > 0.0) ? sample : (1.0 - MeasuredWeight) * average + MeasuredWeight * sample;

    /// <summary>The wall time a search is expected to take, s: its tests, each <paramref name="iterationsPerTest"/> SCvx iterations at the measured <paramref name="msPerIteration"/>.</summary>
    public static double ExpectedWallS(double msPerIteration, double testsPerSearch, int iterationsPerTest = IterationsPerTest)
        => Math.Max(msPerIteration, 0.0) * Math.Max(testsPerSearch, 1.0) * Math.Max(iterationsPerTest, 1) / 1000.0;

    /// <summary>
    /// The wall time a search may take, s: twice what it is expected to, so a slower one still lands, but no more than lands before its answer is too old to put in
    /// (HandoverPlanAgeS less LandingS, at <paramref name="simPerWall"/>); past it, no further candidate is started and the latest found so far is the answer.
    ///  WHY THE SECOND: a search takes longest when it has the ignition furthest to move. Offline (2026-12-11, the plain ship, a standby restarted at 1579 and 950 m) two
    ///  of those ran 2.5-3.2 s, were refused as too old and left the ignition where it had been, and the ship missed by 31 and 14 m; held to the limit, both were caught.
    /// </summary>
    public static double WallBudgetS(double expectedWallS, double simPerWall)
        => Math.Min(2.0 * Math.Max(expectedWallS, 0.0), (HandoverPlanAgeS - LandingS) / Math.Max(simPerWall, 1e-3));

    /// <summary>
    /// The earliest coast a candidate may have, s from the search's dispatch: the wall budget at the speed the game runs, then one ignition lock. A candidate that
    /// lights sooner would be inside the lock (or past) by the time its answer lands, and could not be locked.
    /// </summary>
    public static double MinCandidateCoastS(double wallBudgetS, double simPerWall, double lockS)
        => Math.Max(wallBudgetS, 0.0) * Math.Max(simPerWall, 1e-3) + Math.Max(lockS, 0.0);

    /// <summary>
    /// The oldest plan bellyflop's hand-over takes, s from the craft's state it was solved from (Bellyflop's BellyflopHandoverPlanAgeS), and so the oldest answer a
    /// search may put in (Answer): an older one would replace a plan 0.1 s old with one the hand-over refuses. Under the 3 s after which a standby with no newer plan
    /// starts again (SixDofStandbyStaleRestartS), counted from the same time. In the logs to 2026-12-10, 59 of 651 searches on a standby took longer, and none of the
    /// 104 flying. The retro glide's own hand-over takes 0.5 s, which no search meets: there the next re-solve is handed over.
    /// </summary>
    public const double HandoverPlanAgeS = 2.5;

    /// <summary>
    /// What a search's answer may wait between its end and being put in, s of HandoverPlanAgeS (WallBudgetS): the worker of the plan flown has to be idle. In the logs to
    /// 2026-12-10, 0.05 s at the median and 0.11 s at the 90th percentile of 651; the longest waited on a cold solve.
    /// </summary>
    public const double LandingS = 0.3;

    /// <summary>Why a search is not dispatched now, or None.</summary>
    public enum Skip
    {
        None,
        /// <summary>FFI is off (AFC_X_FFI=0).</summary>
        Off,
        /// <summary>Not a catch in its coast with a plan to start from (the engine lit, no coast, a wave-off, converging).</summary>
        NotApplicable,
        /// <summary>A search is still out, or its answer is still to be put in.</summary>
        Running,
        /// <summary>Less than the period since the last dispatch.</summary>
        NotDue,
        /// <summary>The coast left is under the earliest coast a candidate may have: nothing found could be locked before it lights.</summary>
        CoastTooShort,
    }

    /// <summary>Whether a search is due now (Skip.None), and if not, why.</summary>
    public static Skip Due(bool on, bool applicable, bool running, double now, double lastDispatchAt, bool dueNow, double coastLeftS, double minCandidateCoastS,
                           double periodS)
    {
        if (!on)
            return Skip.Off;
        if (!applicable)
            return Skip.NotApplicable;
        if (running)
            return Skip.Running;
        if (!dueNow && double.IsFinite(lastDispatchAt) && now - lastDispatchAt < periodS)
            return Skip.NotDue;
        if (!(coastLeftS > minCandidateCoastS))
            return Skip.CoastTooShort;
        return Skip.None;
    }

    /// <summary>What a landed search's answer does.</summary>
    public enum Action
    {
        /// <summary>Nothing: none was found, or it lights too soon to lock; the lock in force (if any) stands.</summary>
        Keep,
        /// <summary>The ignition locked there alone (the mode's fallback when the search's plan does not fit the guidance flying).</summary>
        Lock,
        /// <summary>The ignition locked there and the search's plan put in as the plan flown.</summary>
        LockAndAdopt,
    }

    /// <summary>
    /// A landed search's answer at <paramref name="now"/>: the ignition it found (<paramref name="foundAt"/>, sim time, NaN for none) against the plan flown's
    /// (<paramref name="planIgnitionAt"/>). Locked and put in with the search's plan, wherever the plan flown lights, or refused, plan and ignition:
    ///  - <paramref name="samePlan"/> false, it was asked (<paramref name="askedAt"/>) before a restart: its plan starts seconds before the restart's, and its ignition is
    ///    that plan's. On 2026-12-10 the ignition alone, put on new plans lit in 4.0, 12.9 and 5.6 s, moved them to 17.2, 25.7 and 18.6 s and their re-solves were refused;
    ///  - <paramref name="underCeiling"/> false, its plan is over the thrust ceiling of the guidance it is for (CatchThrustReserve.Holds), which cannot re-solve from it;
    ///  - it is older than HandoverPlanAgeS;
    ///  - it lights within <paramref name="lockS"/>, or the plan flown's own ignition lock has engaged (<paramref name="lockEngaged"/>: the lock takes it from there).
    /// </summary>
    public static (Action Action, string Why) Answer(double foundAt, double askedAt, double now, double planIgnitionAt, double lockS, bool samePlan, bool underCeiling,
                                                     bool lockEngaged, double toleranceS = ToleranceS)
    {
        if (!double.IsFinite(foundAt))
            return (Action.Keep, "no physical ignition found");
        if (!samePlan)
            return (Action.Keep, "it was asked before a restart");
        if (!underCeiling)
            return (Action.Keep, "its plan is over the thrust ceiling of the guidance flying");
        if (!(now - askedAt <= HandoverPlanAgeS))
            return (Action.Keep, FormattableString.Invariant($"its plan is {now - askedAt:F1} s old by now, over the {HandoverPlanAgeS:F1} s the hand-over takes"));
        // The plan flown's own ignition lock (a second out) has the ignition already: nothing moves it now.
        if (lockEngaged)
            return (Action.Keep, "the ignition lock has the ignition already");
        if (!(foundAt - now > Math.Max(lockS, 0.0)))
            return (Action.Keep, FormattableString.Invariant($"its ignition is {foundAt - now:F2} s away by now, inside the lock"));
        // ALWAYS PUT IN, wherever the plan flown lights: the search's plan is physical over the whole of it at the refined price, and the plan flown is a warm re-solve
        // that may carry phantom in its far tail (its gate loosens to 25x there). --ignition-alt (2026-11-30, the flight's rules ported): with the search's plan put in
        // only when its ignition was more than the resolution off, the plans flown between searches carried up to 1.4-1.8 m/s of integrated phantom before ignition
        // and 2 of 3 tracks were caught; put in every time (as the prototype did), see the changelog for the numbers.
        return (Action.LockAndAdopt, FormattableString.Invariant(
            $"the plan flown lit {(double.IsFinite(planIgnitionAt) ? planIgnitionAt - now : double.NaN):F2} s from now{(double.IsFinite(planIgnitionAt) && Math.Abs(foundAt - planIgnitionAt) <= Math.Max(toleranceS, 0.0) ? ", within the search's resolution" : "")}"));
    }

    /// <summary>
    /// A catch's plan is COMMITTED for the hand-over's own rules (the ignition less the lead, the turn-away) while a search's ignition is locked on it. A standby restart
    /// drops the lock (GuidanceWindow.DropIgnitionLock), so its new plan is not committed until a search of that plan has locked one: with no lock a catch's ignition is
    /// free (CoastGrowthCapS), before the hand-over and after it. An uncommitted plan is still handed over at bellyflop's ground less the lead, on a low corridor margin, and
    /// at a retro glide's own ignition.
    /// </summary>
    public static bool Committed(double searchedIgnitionAt) => double.IsFinite(searchedIgnitionAt);

    /// <summary>
    /// A catch standby's plan age for its STALE RESTART, s: from the latest of the state it was solved from (<paramref name="solveTime"/>), a catch probe's landing
    /// (<paramref name="probeDoneAt"/>) and, with AFC_X_ADOPT_AGE (<paramref name="adoptAge"/>), the moment an ignition search's plan was put in
    /// (<paramref name="adoptedAt"/>, NaN for none); +infinity with no plan. Unset, the age as it was (GuidanceWindow.StandbyStaleAge), to the bit. For the restart
    /// alone: the node gates and the hand-over's readiness still age the plan by its solve time.
    ///  WHY (2026-12-11 night harness, mode A, about 1 flight in 5): a search's plan is solved from a state 1.8-2.3 s old and put in with that solve time, so the 3 s
    ///  stale restart came 0.9-1.3 s after it, sooner than the next search (about 1.9 s); a few refused re-solves then restarted the standby, dropped the lock and
    ///  seeded a cold solve that never converged, and the ship was handed over with no plan. The probe's landing already had this exemption; the search's did not.
    /// </summary>
    public static double RestartAge(double now, double solveTime, double probeDoneAt, double adoptedAt, bool adoptAge)
    {
        if (!double.IsFinite(solveTime))
            return double.PositiveInfinity;
        double from = Math.Max(solveTime, probeDoneAt);
        if (adoptAge && double.IsFinite(adoptedAt))
            from = Math.Max(from, adoptedAt);
        return now - from;
    }

    /// <summary>AFC_X_LOCK_SETTLE: the earlier move of the lock, s, from which it is unsettled (LockSettleHolds).</summary>
    public const double LockSettleMoveS = 2.0;

    /// <summary>AFC_X_LOCK_SETTLE: how long after its move an unsettled lock settles by itself if no search lands, s.</summary>
    public const double LockSettleS = 2.5;

    /// <summary>AFC_X_LOCK_SETTLE: an unsettled lock holds nothing once its ignition is this close, s.</summary>
    public const double LockSettleSafetyS = 3.0;

    /// <summary>
    /// AFC_X_LOCK_SETTLE: an unsettled lock holds nothing once the plan to hand over has this little time left before it is too old to be handed over, s (LandingS).
    /// Without it a hold could outlast the plan's readiness: with Track re-solves refused (mode A's condition) nothing fresher is published, the 3 s stale restart drops
    /// the lock and cold-seeds, and the ship is handed over with no plan (2026-12-11 review, S11 F1).
    /// </summary>
    public const double LockSettleReadyMarginS = LandingS;

    /// <summary>
    /// AFC_X_LOCK_SETTLE (S11, an experiment): whether a catch's ignition-lead hand-over rule (CatchApproachRules.HandoverDue's ignition less the lead) is held at
    /// <paramref name="now"/> because the lock is UNSETTLED: the last search moved it EARLIER by LockSettleMoveS or more (<paramref name="movedS"/> at or under
    /// -LockSettleMoveS, made at <paramref name="movedAt"/>), no search has landed since (<paramref name="nextSearchLanded"/>, whatever its answer) and under LockSettleS
    /// has passed since the move; never once the ignition (<paramref name="ignitionAt"/>) is LockSettleSafetyS or less ahead, nor once the plan to hand over has
    /// LockSettleReadyMarginS or less left before it is too old to hand over (<paramref name="planReadyLeftS"/>; +inf, the default, for no such limit), nor for a NaN
    /// move (the first lock) or a NaN time left. Only that rule: the turn-away, the margin and the mode's ground less the lead are not held.
    ///  WHY (2026-12-11 night harness, about 1 flight in 4): out of time, a search's down steps took the lock -8 s at about 1000 m to a hat-feasible but far too early
    ///  ignition; the ignition-lead rule came due 1.7-2.3 s later, before the next search (+2.1 s) moved it back +4 s, and the ship was handed over at about 815 m
    ///  instead of 600 m and burned 17-23 s instead of about 16 s. Two flights whose next search landed first were handed over at 610 m.
    /// </summary>
    public static bool LockSettleHolds(double movedS, double movedAt, double now, double ignitionAt, bool nextSearchLanded,
                                       double planReadyLeftS = double.PositiveInfinity)
        => movedS <= -LockSettleMoveS && !nextSearchLanded && now - movedAt < LockSettleS && ignitionAt - now > LockSettleSafetyS
           && planReadyLeftS > LockSettleReadyMarginS;

    /// <summary>The two thrust ceilings a standby's search runs on, for the log: the guidance's, the search's, and what the search's own braking would have sized (CatchThrustReserve).</summary>
    public static string CeilingsText(double guidanceShare, double searchShare, double ownReserve)
        => FormattableString.Invariant($"THRUST CEILINGS: THE PLAN'S {guidanceShare:F3} OF FULL THRUST, ITS IGNITION SEARCH'S {searchShare:F3}{(Math.Abs(guidanceShare - searchShare) > 0.0005 ? " (NOT THE SAME)" : "")}; SIZED ON ITS OWN THE SEARCH'S WOULD BE {1.0 - ownReserve:F3}");

    /// <summary>The hand-over's hold, said: no search has found the ignition yet.</summary>
    public static string UncommittedText(int searches, string lastAnswer)
        => FormattableString.Invariant($"ITS IGNITION NOT FOUND BY THE SEARCH YET ({searches} SEARCHES{(string.IsNullOrEmpty(lastAnswer) ? "" : ", THE LAST: " + lastAnswer.ToUpperInvariant())})");
}
