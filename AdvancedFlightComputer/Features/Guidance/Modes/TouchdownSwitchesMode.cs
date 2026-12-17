#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.Bellyflop;
using KSA;

// The mode's side of the touchdown harness experiments (TouchdownSwitches, 2026-12-11 night hunt): their notes said in the game log, bellyflop's plan as the coast's
// path reference (AFC_X_COAST_ON_PATH), the standby's kept plan (AFC_X_STANDBY_KEEP under bellyflop, AFC_X_RETRO_KEEP in a retro glide), the restart's age from a
// search's adoption (AFC_X_ADOPT_AGE) and the unsettled lock's hand-over hold (AFC_X_LOCK_SETTLE). With every switch unset none of this does anything.
public static partial class GuidanceWindow
{
    /// <summary>Each note the touchdown experiments queued (TouchdownSwitches: a switch's first act in a flight, a TF RECOMMIT), in the game log and the 6-DOF events.</summary>
    private static void SayTouchdownSwitchNotes(Vehicle vehicle, double now)
    {
        while (TouchdownSwitches.TryTake(out string note))
        {
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + note + ".");
            if (_s.SixDofLogging)
                SixDofLog.Event(_s, now, note.ToUpperInvariant());
        }
    }

    /// <summary>
    /// AFC_X_COAST_ON_PATH: the path a catch standby's coast is priced against, bellyflop's plan as it is now, while touchdown guidance stands by under it (not Active);
    /// null otherwise, and always while no touchdown config can carry the price (TouchdownSwitches.CoastPathAny). A catch only: the evidence is the catches' open-side
    /// glides (2026-12-11 hunt P1/P3), and a ground landing under bellyflop is not what is being tested (2026-12-11 review, S9-4).
    /// </summary>
    private static CoastPathSampler StandbyCoastReference()
        => TouchdownSwitches.CoastPathAny && !_s.Active && _s.SixDofCoastPending && _s.Catch != null ? BellyflopCoastReference() : null;

    /// <summary>
    /// Bellyflop's plan as the coast path reference (Ksa6DofGuidance.CoastReferencePath): its position across at a sim time, the aim offset taken off, as its cold seed
    /// samples it (BellyflopSeedPath); held at the plan's ends. Null while bellyflop has no plan. The plan is immutable, so the worker can sample it.
    ///  THE OFFSET THE PLAN WAS SOLVED FOR (BellyflopState.PlanAimOffset), not AimOffsetLocal, which the next solve's dispatch has moved on since: with BELLYFLOP FOLLOWS
    ///  TOUCHDOWN moving the aim up to 4 m/s and re-solving every 1 s, that put the reference about 4 m off (2026-12-11 review, S9-2/F9). AimOffsetLocal only for a plan
    ///  collected before the offset was kept with it.
    /// </summary>
    private static CoastPathSampler BellyflopCoastReference()
    {
        var st = _s.OrbitalEntry;
        var bf = st.Bellyflop;
        BellyflopPlan plan = bf.Plan;
        if (st.Phase != OrbitalEntryPhase.Bellyflop || plan == null)
            return null;
        Brutal.Numerics.double3 offset = double.IsFinite(bf.PlanAimOffset.X) && double.IsFinite(bf.PlanAimOffset.Y) ? bf.PlanAimOffset : bf.AimOffsetLocal;
        return (double t, out double x, out double y) =>
        {
            Span<double> s = stackalloc double[BellyflopModel.NX];
            plan.StateAt(Math.Clamp(t, plan.StartTime, plan.EndTime), s);
            x = s[0] - offset.X;
            y = s[1] - offset.Y;
            return double.IsFinite(x) && double.IsFinite(y);
        };
    }

    /// <summary>AFC_X_STANDBY_KEEP: the oldest standby plan kept past the stale restart, and the oldest bellyflop's hand-over then takes, s.</summary>
    private const double StandbyKeepMaxAgeS = CatchApproachRules.StandbyKeepMaxAgeS;

    /// <summary>
    /// AFC_X_STANDBY_KEEP: the least time to the kept plan's ignition, s. Under it the plan is no longer kept but restarted from (WarmRestartStandbyFromPlan), so the
    /// restart comes before the ignition it would otherwise run past (2026-12-11 review, F2/S1-1). Under the hand-over's lead before the ignition (THREE-DOF TAKEOVER
    /// BEFORE IGNITION, 5 s), so a kept plan is normally handed over first.
    /// </summary>
    private const double StandbyKeepIgnitionLeadS = CatchApproachRules.StandbyKeepIgnitionLeadS;

    // The plan kept last (KeepStandbyPlan): bellyflop's hand-over takes it up to StandbyKeepMaxAgeS old while it is still the one published (BellyflopHandoverAgeS),
    // and its hand-over runs the first re-solve as a recovery cycle (PromoteSixDofStandby). Each is said once.
    private static Ksa6DofPlan _standbyKeptPlan;

    /// <summary>
    /// The oldest standby plan bellyflop's hand-over and its backstops take, s: BellyflopHandoverPlanAgeS, or StandbyKeepMaxAgeS for the plan AFC_X_STANDBY_KEEP kept
    /// while it is still the one published. Without it a kept plan, stale at 3 s, was past the 2.5 s the hand-over takes for the whole keep, and only the no-plan
    /// backstop's forced hand-over could take the craft (2026-12-11 review, F2/S1-1). Unset, BellyflopHandoverPlanAgeS.
    /// </summary>
    private static double BellyflopHandoverAgeS()
        => TouchdownSwitches.StandbyKeep && _standbyKeptPlan != null && ReferenceEquals(_s.Guidance?.Published, _standbyKeptPlan)
            ? StandbyKeepMaxAgeS
            : BellyflopHandoverPlanAgeS;

    /// <summary>
    /// Whether a keep applies to this standby: AFC_X_STANDBY_KEEP for a catch's under bellyflop, where its evidence is (2026-12-11 review, S1-4), or AFC_X_RETRO_KEEP
    /// for a catch's in a retro glide (RetroKeepApplies).
    /// </summary>
    private static bool StandbyKeepApplies()
        => (TouchdownSwitches.StandbyKeep && _s.Catch != null && _s.OrbitalEntry.Phase == OrbitalEntryPhase.Bellyflop && _s.OrbitalEntry.Bellyflop.TouchdownStandby)
           || RetroKeepApplies();

    /// <summary>
    /// AFC_X_RETRO_KEEP (an experiment, 2026-12-13): this standby is a catch's in entry guidance's glide, the one StepEntryTouchdownOwn steps before the engine lights
    /// (RetroCatch, SixDofCoastPending), not bellyflop's. WHY (harness 2026-12-12 night, shfix r6, Super Heavy): its stale restart threw away a converged plan locked
    /// 13.5 s from its ignition at 4.9 km, and the cold solves from there never converged before the hand-over.
    /// </summary>
    private static bool RetroKeepApplies()
        => TouchdownSwitches.RetroKeep && RetroCatch && _s.SixDofCoastPending && !_s.Active && _s.ThreeDofPhase == ThreeDofPhase.Glide
           && !(_s.OrbitalEntry.Phase == OrbitalEntryPhase.Bellyflop && _s.OrbitalEntry.Bellyflop.TouchdownStandby);

    /// <summary>The switch a keep on this standby is under, for its log lines.</summary>
    private static string StandbyKeepSwitch => RetroKeepApplies() ? "AFC_X_RETRO_KEEP" : "AFC_X_STANDBY_KEEP";

    /// <summary>
    /// The oldest standby plan a retro glide's hand-over takes, s, in StepEntryTouchdownOwn and in its claim on the next step (CheckPendingEntryTouchdownHandoff)
    /// alike, and for a catch probe's room before it: SixDofStandbyMaxPlanAgeS as always; with AFC_X_RETRO_KEEP on, for a catch, bellyflop's 2.5 s, or
    /// StandbyKeepMaxAgeS for the plan the keep holds while it is still the one published (CatchApproachRules.RetroHandoverAgeS).
    /// </summary>
    private static double RetroCatchHandoverAgeS()
        => CatchApproachRules.RetroHandoverAgeS(TouchdownSwitches.RetroKeep, RetroCatch,
            _standbyKeptPlan != null && ReferenceEquals(_s.Guidance?.Published, _standbyKeptPlan), SixDofStandbyMaxPlanAgeS, StandbyKeepMaxAgeS);

    /// <summary>
    /// AFC_X_STANDBY_KEEP (S1, an experiment; AFC_X_RETRO_KEEP the same in a retro glide, RetroKeepApplies): a catch standby under bellyflop whose STALE restart is
    /// due keeps its published plan, and with it the ignition lock, while that plan is under StandbyKeepMaxAgeS old and its ignition more than
    /// StandbyKeepIgnitionLeadS ahead (CatchApproachRules.StandbyKeep); bellyflop's hand-over takes it meanwhile (BellyflopHandoverAgeS; the glide's,
    /// RetroCatchHandoverAgeS), and the first re-solve after it runs as a recovery cycle. True when it kept it, said once a plan.
    ///  NEVER A DRIFTED PLAN (<paramref name="drifted"/>): the hand-over's ready test has no drift check, so a kept drifted plan could be handed over, and the flying loop
    ///  then restarted cold and flew it open loop from the wrong place (2026-12-11 review, F1/S1-2). The evidence is the stale restart only.
    ///  WHY (2026-12-11 night harness, mode A, 2 of 12 flights): after 3 s without publishing the standby restarted, dropped the ignition lock with its plan and
    ///  re-seeded cold from the formula at about 640 m, which never converged in time; the forced hand-over took a cold solve that never lit the engine.
    /// </summary>
    private static bool KeepStandbyPlan(Vehicle vehicle, Ksa6DofPlan published, double[] x, double now, bool stale, bool drifted)
    {
        if (StandbyKeepRule(published, now, stale, drifted) != StandbyKeepAction.Keep)
            return false;
        double age = now - published.SolveTime;
        if (!ReferenceEquals(_standbyKeptPlan, published))
        {
            _standbyKeptPlan = published;
            string line = FormattableString.Invariant(
                $"STANDBY KEPT ITS PLAN ({age:F1} s old) at {x[2]:F0} m ({StandbyKeepSwitch}): lit in {published.IgnitionTime - now:F1} s, {_s.SixDofStandbyRefusals} re-solves refused; no restart, the ignition lock stands, the hand-over takes it up to {StandbyKeepMaxAgeS:F0} s old");
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + line + ".");
            if (_s.SixDofLogging)
                SixDofLog.Event(_s, now, line.ToUpperInvariant());
        }
        return true;
    }

    /// <summary>
    /// AFC_X_STANDBY_KEEP, AFC_X_RETRO_KEEP: a catch standby's restart that is still due, for a plan gone stale (not drifted) whose ignition is still ahead, seeded
    /// from that plan shifted to now (Ksa6DofGuidance.BeginWarmRestartFromPlan) instead of the formula, on the same guidance, as a spread solve. The ignition lock goes as with any restart, and the
    /// guidance publishes nothing until it converges, as a fresh standby (the stale plan is not flown or capped by a forced hand-over meanwhile: 2026-12-11 review, F3).
    /// True when it restarted so; false leaves the restart as it was. The standby's own "converged" line says how it went.
    /// </summary>
    private static bool WarmRestartStandbyFromPlan(Vehicle vehicle, Ksa6DofPlan published, double[] x, double now, bool stale, bool drifted)
    {
        if (StandbyKeepRule(published, now, stale, drifted) != StandbyKeepAction.RestartFromPlan || !GuidanceIdle)
            return false;
        double age = now - published.SolveTime;
        // The lock first, so the seed's coast is the plan's own and free from there (a failed start leaves the cold restart, which drops it too).
        DropIgnitionLock(now);
        _s.Guidance.SetSearchedIgnition(double.NaN);
        if (!_s.Guidance.BeginWarmRestartFromPlan(x, now))
            return false;
        // As StartSixDofStandby leaves a fresh standby: no plan published, no cold-solve verdict from an earlier solve of this same guidance.
        _s.SixDofLastPublishedPlan = null;
        _s.CatchColdWaitOf = null;
        _s.CatchColdWait = false;
        _s.RefusalRun = 0;
        _standbyKeptPlan = null;
        _s.SixDofRestartGeneration++;
        _s.Converging = true;
        _s.ColdFrames = 0;
        _s.SixDofStandbyStart = now;
        _s.SixDofStandbyRefusals = 0;
        string line = FormattableString.Invariant(
            $"STANDBY RESTARTED FROM ITS PLAN ({age:F1} s old) at {x[2]:F0} m ({StandbyKeepSwitch}): seeded from the plan shifted to now, its ignition {published.IgnitionTime - now:F1} s ahead, not from the formula; nothing published until it converges");
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + line + ".");
        if (_s.SixDofLogging)
            SixDofLog.Event(_s, now, line.ToUpperInvariant());
        return true;
    }

    /// <summary>
    /// The keep's rule (CatchApproachRules.StandbyKeep) on this standby's published plan: kept while StandbyKeepMaxAgeS old or less and lit more than
    /// StandbyKeepIgnitionLeadS ahead, restarted from past that while its ignition is ahead, the cold restart where no keep applies (StandbyKeepApplies).
    /// </summary>
    private static StandbyKeepAction StandbyKeepRule(Ksa6DofPlan published, double now, bool stale, bool drifted)
        => CatchApproachRules.StandbyKeep(StandbyKeepApplies(), stale, drifted, published is { HasCoast: true },
            published != null ? now - published.SolveTime : double.NaN, published != null ? published.IgnitionTime - now : double.NaN,
            StandbyKeepMaxAgeS, StandbyKeepIgnitionLeadS);

    /// <summary>AFC_X_STANDBY_KEEP, AFC_X_RETRO_KEEP: at the hand-over, a kept plan's first re-solve runs as a recovery cycle (Ksa6DofGuidance.TreatNextUpdateAsRecovery). Nothing unset.</summary>
    private static void NoteKeptPlanHandedOver(Ksa6DofPlan plan)
    {
        if ((TouchdownSwitches.StandbyKeep || TouchdownSwitches.RetroKeep) && plan != null && ReferenceEquals(plan, _standbyKeptPlan))
            _s.Guidance.TreatNextUpdateAsRecovery();
        _standbyKeptPlan = null;
    }

    /// <summary>AFC_X_COAST_ON_PATH: touchdown guidance flies the craft, so nothing prices its coast against bellyflop's plan, also on a guidance a node rebuild dispatched on
    /// the standby carried across the hand-over (Ksa6DofGuidance.SeedFrom keeps the path; 2026-12-11 review, S9-3). Nothing while the price is off.</summary>
    private static void ClearFlyingCoastReference()
    {
        if (TouchdownSwitches.CoastPathAny && _s.Active && _s.Guidance is { } g && g.CoastReferencePath != null)
            g.CoastReferencePath = null;
    }

    /// <summary>
    /// The standby plan's age for the stale restart alone, s: <paramref name="staleAge"/> (StandbyStaleAge) unset; with AFC_X_ADOPT_AGE (S10, an experiment) counted from
    /// when an ignition search's plan was last put in where that is later (IgnitionSearchRules.RestartAge, IgnitionSearchAdoptedAt), so an adopted plan, solved from a
    /// state about 2 s old, gets the full SixDofStandbyStaleRestartS from its adoption. The node gates and the hand-over's readiness keep the plan's own age. Each
    /// adoption it holds a restart off for is said once in the 6-DOF events, the first in a flight in the game log too.
    /// </summary>
    private static double StandbyRestartAge(Ksa6DofPlan published, double[] x, double now, double staleAge)
    {
        if (!TouchdownSwitches.AdoptAge || published == null)
            return staleAge;
        double age = IgnitionSearchRules.RestartAge(now, published.SolveTime, _s.CatchStandbyProbeDoneAt, _s.IgnitionSearchAdoptedAt, adoptAge: true);
        if (staleAge > SixDofStandbyStaleRestartS && !(age > SixDofStandbyStaleRestartS) && !SameTime(_s.IgnitionSearchAdoptAgeSaidFor, _s.IgnitionSearchAdoptedAt))
        {
            _s.IgnitionSearchAdoptAgeSaidFor = _s.IgnitionSearchAdoptedAt;
            string line = FormattableString.Invariant(
                $"STANDBY RESTART HELD (AFC_X_ADOPT_AGE) at {x[2]:F0} m: the plan is {staleAge:F1} s old from its state but the search put it in {age:F1} s ago, under the {SixDofStandbyStaleRestartS:F1} s restart; {_s.SixDofStandbyRefusals} re-solves refused");
            if (!TouchdownSwitches.FirstAct(TouchdownSwitches.Act.AdoptAge, line) && _s.SixDofLogging)
                SixDofLog.Event(_s, now, line.ToUpperInvariant());
        }
        return age;
    }

    /// <summary>
    /// AFC_X_LOCK_SETTLE (S11, an experiment): whether a catch's ignition-lead hand-over rule is held now because the last search moved the lock earlier by
    /// IgnitionSearchRules.LockSettleMoveS or more and has not settled (IgnitionSearchRules.LockSettleHolds: until the next search lands or LockSettleS passes, never
    /// within LockSettleSafetyS of the earlier of the lock and <paramref name="planIgnition"/>, never once <paramref name="plan"/> has LockSettleReadyMarginS or less
    /// left before it is too old for bellyflop's hand-over, SixDofStandbyReady at BellyflopHandoverAgeS: a hold must end while there is still a plan to hand over).
    /// False unset, with no lock, or for a ground landing.
    /// </summary>
    private static bool LockSettleHoldsHandover(double now, double planIgnition, Ksa6DofPlan plan)
    {
        if (!TouchdownSwitches.LockSettle || !IgnitionSearchRules.On || _s.Catch == null || !double.IsFinite(_s.IgnitionSearchLockedAt) || plan == null)
            return false;
        double readyLeft = Math.Min(BellyflopHandoverAgeS(), plan.Duration) - (now - plan.SolveTime);
        return IgnitionSearchRules.LockSettleHolds(_s.IgnitionLockMovedS, _s.IgnitionLockMovedAt, now, Math.Min(_s.IgnitionSearchLockedAt, planIgnition),
            nextSearchLanded: _s.IgnitionSearchesAnswered > _s.IgnitionLockMovedSearch, planReadyLeftS: readyLeft);
    }

    /// <summary>AFC_X_LOCK_SETTLE: said once a lock move, in the game log and the 6-DOF events, when its hold kept back a hand-over the ignition-lead rule had made due.</summary>
    private static void SayLockSettleHeld(Vehicle vehicle, double now, double heightM, double planIgnition)
    {
        if (SameTime(_s.IgnitionLockSettleSaidFor, _s.IgnitionLockMovedAt))
            return;
        _s.IgnitionLockSettleSaidFor = _s.IgnitionLockMovedAt;
        string line = FormattableString.Invariant(
            $"LOCK UNSETTLED: hand-over held (moved {_s.IgnitionLockMovedS:+0.00;-0.00} s) at {heightM:F0} m (AFC_X_LOCK_SETTLE): the lock moved {now - _s.IgnitionLockMovedAt:F2} s ago, ignition in {planIgnition - now:F1} s; held until the next search lands, {IgnitionSearchRules.LockSettleS:F1} s after the move, {IgnitionSearchRules.LockSettleSafetyS:F1} s before the ignition or {IgnitionSearchRules.LockSettleReadyMarginS:F1} s before the plan is too old to hand over");
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + line + ".");
        if (_s.SixDofLogging)
            SixDofLog.Event(_s, now, line);
    }
}
