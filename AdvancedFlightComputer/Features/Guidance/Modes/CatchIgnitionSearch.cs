#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Threading;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Brutal.Numerics;
using KSA;

// THE FEASIBILITY-FIRST IGNITION (FFI) for a catch in its coast, on the standby and after the hand-over: about once a second, on a worker of its own (never in place of
// a re-solve of the plan flown), a search over the coast on the plan's own problem for the LATEST ignition whose plan is physical (IgnitionSearch: through the gate,
// every interval within it, its integrated phantom velocity within what the catcher takes at the end, inside the corridor, over the mass floor, at the catch). The
// ignition it finds is LOCKED in both directions until the next search moves it (Ksa6DofGuidance.SetSearchedIgnition), and its plan is put in where the plan flown
// lights elsewhere (AdoptPlan). A plan is COMMITTED, for the hand-over's own rules, while a search's ignition is locked on it (IgnitionSearchRules.Committed).
//
// It replaces, for a catch (IgnitionSearchRules.On; AFC_X_FFI=0 gives back the old rules for an A/B): the standby catch probe (TryDispatchStandbyCatchProbe), NO LATER
// IGNITION (Ksa6DofSetup: no CoastGrowthCapS for a catch), NO LATER TOUCHDOWN (the probe's), NO LIGHT ON A POOR PLAN (StepCatchIgnitionHold) and the probe's
// commitment shortcut (Bellyflop's IgnitionCapArmed).
//
// WHY (2026-11-30, design:alternatives, Q2, Q3). Every one of those rules let the catch light on plans that brake on phantom force: the probe's anchors pinned the
// plan's end while the ship fell behind its plan (the coast did not see the learnt bias), the ignition hold ratcheted the ignition later on each turn of its loop, and
// the commitment shortcut handed the ship over on a plan 6-22x over the whole-plan gate. Offline (--ignition-alt), closed loop on the 2026-11-29 tracks: base arrived
// 0 of 9; the coast fix with this search 9 of 9, lit 200-218 m on 10.6-13.2 s burns, 3.6-4.0 t left.
//
// THE SEARCH'S TIME IS MEASURED: a search is expected to take its tests (measured, TestsPrior before the first) at the wall time an SCvx iteration took (measured on
// the searches, the plan flown's own re-solves before the first); it may take twice that, no longer than its answer stays fresh (IgnitionSearchRules.WallBudgetS), and its candidates light no sooner than that
// budget at the game's speed and one ignition lock (MinCandidateCoastS), so whatever it finds can still be locked when it lands.
public static partial class GuidanceWindow
{
    /// <summary>One ignition search: what it was dispatched on, and what the worker left (written there before its result is collected, read here after).</summary>
    internal sealed class IgnitionSearchJob
    {
        public double DispatchedAt;
        /// <summary>The time its plans start (Ksa6DofPlan.SolveTime) and its candidates' coasts count from: DispatchedAt, or later from a forecast start (BellyflopForecastOrigin).</summary>
        public double OriginAt;
        /// <summary>The plan generation it was dispatched in (VehicleAutopilotState.SixDofRestartGeneration).</summary>
        public int Generation;
        public double HeightM;
        public bool Standby;
        public double CoastLeftS, PlanBurnS, WallBudgetS, MinCoastS;
        public IgnitionSearch.Result Result;
        public Ksa6DofPlan Plan;
        public double Ms;
        public int Iterations;
        public string Error;
        /// <summary>Collected from the worker; its answer waits for the plan flown's worker to be idle.</summary>
        public bool Landed;
    }

    /// <summary>A catch in its coast, FFI on, not waving off: what the search is for.</summary>
    private static bool IgnitionSearchApplies => IgnitionSearchRules.On && _s.Catch != null && !CatchWaveOffClimbing && _s.SixDofCoastPending;

    /// <summary>
    /// Each standby and flying step of a catch: a landed search collected and said; its answer put in while the plan flown's worker is idle (ApplyIgnitionSearch); the
    /// lock pushed into whatever guidance flies (a rebuild's); the next search dispatched when it is due (DispatchIgnitionSearch). For anything that is not a catch in its
    /// coast, nothing, and no lock left on the guidance. A standby started again starts without the lock (DropIgnitionLock).
    /// </summary>
    private static void StepIgnitionSearch(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, double[] xOrigin = null, double origin = double.NaN)
    {
        if (!IgnitionSearchRules.On)
            return;
        CollectIgnitionSearch(now);
        Ksa6DofGuidance g = _s.Guidance;
        if (_s.Catch == null || CatchWaveOffClimbing)
            _s.IgnitionSearchLockedAt = double.NaN;
        if (!IgnitionSearchApplies || g == null || !g.HasCoast || g.EngineLit)
        {
            if (g != null && GuidanceIdle && double.IsFinite(g.SearchedIgnitionAt) && !double.IsFinite(_s.IgnitionSearchLockedAt))
                g.SetSearchedIgnition(double.NaN);
            return;
        }
        if (_s.IgnitionSearchOut is { Landed: true } landed && GuidanceIdle && !_s.Converging)
            ApplyIgnitionSearch(vehicle, landed, now);
        if (GuidanceIdle && !_s.Converging && !SameTime(g.SearchedIgnitionAt, _s.IgnitionSearchLockedAt))
            g.SetSearchedIgnition(_s.IgnitionSearchLockedAt);
        // THE HAND-OVER START (BellyflopForecastOrigin): the search starts where the standby's solves do.
        DispatchIgnitionSearch(vehicle, parent, siteCci, x, now, xOrigin ?? x, double.IsFinite(origin) && xOrigin != null ? origin : now);
    }

    /// <summary>
    /// THE LOCK GOES WITH THE PLAN IT WAS FOUND FOR: dropped when the standby starts again (StartSixDofStandby), whose new guidance solves cold with its ignition free and
    /// so lights where its own seed leads. The next search locks the new plan's; until then the catch is not committed (IgnitionSearchRules.Committed).
    ///  WHY (2026-12-10 23:56:05). The standby restarted at 1579 m converged on a plan lit in 14.3 s and was then pinned to the lock it had carried over, 26.6 s out: 18.7 m
    ///  off at interval 0, 24 re-solves refused and another restart at 1400 m. Since 2026-11-30, 9 of the 15 cold plans a standing lock was put on were refused at once,
    ///  against 6 of the 53 without one. A flying restart keeps its lock: it solves on the same guidance, with the ignition pinned there from its first iteration.
    /// </summary>
    private static void DropIgnitionLock(double now)
    {
        // What the last search found was the old plan's: the hand-over's hold does not quote it for the new one.
        if (_s.IgnitionSearches > 0)
            _s.IgnitionSearchLast = "before the restart";
        ForgetLockMoveAndAdoption();
        if (!double.IsFinite(_s.IgnitionSearchLockedAt))
            return;
        SixDofLog.Event(_s, now, FormattableString.Invariant($"IGNITION LOCK DROPPED with the standby's plan: it stood {_s.IgnitionSearchLockedAt - now:F2} s from now"));
        _s.IgnitionSearchLockedAt = double.NaN;
    }

    private static bool SameTime(double a, double b) => (double.IsNaN(a) && double.IsNaN(b)) || a == b;

    /// <summary>The last adoption (AFC_X_ADOPT_AGE) and lock move (AFC_X_LOCK_SETTLE) belong to the plan and lock they were made on: gone with them.</summary>
    private static void ForgetLockMoveAndAdoption()
    {
        _s.IgnitionSearchAdoptedAt = double.NaN;
        _s.IgnitionLockMovedS = double.NaN;
        _s.IgnitionLockMovedAt = double.NaN;
        _s.IgnitionLockMovedSearch = -1;
    }

    /// <summary>A new approach's searches start afresh: no lock, nothing measured carried from another craft's state. The worker stays.</summary>
    private static void ResetIgnitionSearch()
    {
        _s.IgnitionSearchOut = null;
        _s.IgnitionSearchLockedAt = double.NaN;
        _s.IgnitionSearchDispatchedAt = double.NaN;
        _s.IgnitionSearchDueNow = false;
        _s.IgnitionSearches = 0;
        _s.IgnitionSearchesFound = 0;
        _s.IgnitionSearchesAnswered = 0;
        _s.IgnitionSearchLast = "";
        _s.IgnitionSearchSkip = IgnitionSearchRules.Skip.None;
        ForgetLockMoveAndAdoption();
    }

    /// <summary>Touchdown guidance let go: the search's worker abandons what it runs (its guidance is its own) and the state goes.</summary>
    private static void StopIgnitionSearch()
    {
        Ksa6DofSolveWorker worker = _s.IgnitionSearchWorker;
        _s.IgnitionSearchWorker = null;
        try { worker?.Dispose(); } catch { /* stopping must always succeed */ }
        ResetIgnitionSearch();
    }

    private static void CollectIgnitionSearch(double now)
    {
        IgnitionSearchJob job = _s.IgnitionSearchOut;
        // Collected whatever it is: a search a new approach let go of (ResetIgnitionSearch) still holds the worker until its result is taken, and is dropped here.
        if (_s.IgnitionSearchWorker == null || !_s.IgnitionSearchWorker.TryCollect(out Ksa6DofSolveResult result) || job == null || job.Landed)
            return;
        job.Landed = true;
        if (result.Faulted)
            job.Error = result.Error;
        if (job.Iterations > 0 && job.Ms > 0.0)
            _s.IgnitionSearchMsPerIteration = IgnitionSearchRules.Average(_s.IgnitionSearchMsPerIteration, job.Ms / job.Iterations);
        if (job.Result is { Tests: > 0 } r)
            _s.IgnitionSearchTests = IgnitionSearchRules.Average(_s.IgnitionSearchTests, r.Tests);
        _s.IgnitionSearches++;
        bool found = job.Result is { Found: true };
        if (found)
            _s.IgnitionSearchesFound++;
        _s.IgnitionSearchLast = job.Error != null ? "faulted"
            : found ? FormattableString.Invariant($"lit in {job.Result.Coast:F1} s{(job.Result.Fallback ? " (search fallback)" : "")}")
            : job.Result?.Note is { Length: > 0 } note ? note : "no physical ignition";
        string head = FormattableString.Invariant(
            $"IGNITION SEARCH {(job.Standby ? "ON THE STANDBY" : "FLYING")} from {job.HeightM:F0} m{(job.OriginAt > job.DispatchedAt ? FormattableString.Invariant($" (its plans start at the hand-over start, {job.OriginAt - job.DispatchedAt:F1} s after the dispatch; coasts below count from there)") : "")}, dispatched {now - job.DispatchedAt:F2} s ago: {job.Ms:F0} ms, {job.Iterations} SCvx iterations (budget {job.WallBudgetS * 1000.0:F0} ms; candidates from {job.MinCoastS:F2} s; the plan flown lit in {job.CoastLeftS:F2} s on a {job.PlanBurnS:F1} s burn): ");
        SixDofLog.Event(_s, now, head + (job.Error != null ? "FAULTED: " + job.Error : job.Result?.Text() ?? "no result"));
        // AFC_X_SEARCH_BRACKET: its first act in a flight in the game log too (the search's own line above says it every time).
        if (job.Result is { Bracket.Length: > 0 } bracketed)
            TouchdownSwitches.FirstAct(TouchdownSwitches.Act.SearchBracket, FormattableString.Invariant(
                $"search bracket (AFC_X_SEARCH_BRACKET) at {job.HeightM:F0} m's search: {bracketed.Bracket}; {(bracketed.Found ? FormattableString.Invariant($"found {bracketed.Coast:F2} s") : "nothing found")}"));
    }

    /// <summary>A landed search's answer, with the plan flown's worker idle: its ignition locked and its plan put in, or neither (IgnitionSearchRules.Answer); the ignition alone where the plan's shape does not fit the guidance flying.</summary>
    private static void ApplyIgnitionSearch(Vehicle vehicle, IgnitionSearchJob job, double now)
    {
        _s.IgnitionSearchOut = null;
        _s.IgnitionSearchesAnswered++;
        Ksa6DofGuidance g = _s.Guidance;
        Ksa6DofPlan flown = g.Published;
        IgnitionSearch.Candidate best = job.Result?.Best;
        double found = best != null ? job.OriginAt + best.Coast : double.NaN;
        double flownIgnition = flown != null && flown.HasCoast ? flown.IgnitionTime : double.NaN;
        (IgnitionSearchRules.Action action, string why) = IgnitionSearchRules.Answer(found, job.DispatchedAt, now, flownIgnition, g.IgnitionLockS,
            samePlan: job.Generation == _s.SixDofRestartGeneration, underCeiling: job.Plan == null || g.HoldsThrust(job.Plan), lockEngaged: double.IsFinite(g.LockedIgnition));
        double before = _s.IgnitionSearchLockedAt;
        string lockText = double.IsFinite(before) ? FormattableString.Invariant($"the lock stands at {before - now:F2} s from now") : "the ignition stays free";
        if (action == IgnitionSearchRules.Action.Keep)
        {
            if (double.IsFinite(found))
            {
                _s.IgnitionSearchLast += ", not put in: " + why;
                SixDofLog.Event(_s, now, $"IGNITION SEARCH ANSWER NOT PUT IN: {why}; {lockText}");
            }
            return;
        }
        // A plan from a forecast start (Ksa6DofPlan.ForecastLeadS) is the standby's alone: once touchdown flies the craft, the lock without it.
        bool adopted = action == IgnitionSearchRules.Action.LockAndAdopt && !(_s.Active && job.Plan is { ForecastLeadS: > 0.0 }) && g.AdoptPlan(job.Plan);
        // Recorded whatever the switches (read only with them): AFC_X_ADOPT_AGE's restart age from the adoption, AFC_X_LOCK_SETTLE's move, settled by the next search.
        if (adopted)
            _s.IgnitionSearchAdoptedAt = now;
        _s.IgnitionLockMovedS = double.IsFinite(before) ? found - before : double.NaN;
        _s.IgnitionLockMovedAt = now;
        _s.IgnitionLockMovedSearch = _s.IgnitionSearchesAnswered;
        _s.IgnitionSearchLockedAt = found;
        g.SetSearchedIgnition(found);
        string moved = double.IsFinite(before) ? FormattableString.Invariant($"moved {found - before:+0.00;-0.00} s") : "the first found";
        // AFC_X_SEARCH_FALLBACK: nothing was physical, and the candidate refused on the corridor alone was locked as a find is; said every time.
        if (job.Result.Fallback)
        {
            IgnitionSearch.Candidate lockCoast = job.Result.Tried.Count > 0 ? job.Result.Tried[0] : null;
            string fallbackLine = FormattableString.Invariant(
                $"SEARCH FALLBACK: locked {found - now:F2} s (corridor {best.Excess?.Worst ?? double.NaN:F2}, nothing physical; the lock's coast was {(lockCoast != null ? FormattableString.Invariant($"{lockCoast.Coast:F2} s, {lockCoast.Why}") : "untested")}) at {job.HeightM:F0} m's search, lit at {best.IgnitionHeightM:F0} m on a {best.Burn:F1} s burn, {moved} (AFC_X_SEARCH_FALLBACK)");
            if (!TouchdownSwitches.FirstAct(TouchdownSwitches.Act.SearchFallback, fallbackLine))
            {
                SixDofLog.Event(_s, now, fallbackLine);
                GuidanceLog.Info(vehicle, "Touchdown guidance: " + fallbackLine + ".");
            }
        }
        string text = FormattableString.Invariant(
            $"IGNITION LOCKED {found - now:F2} s from now at {job.HeightM:F0} m's search (lit at {best.IgnitionHeightM:F0} m on a {best.Burn:F1} s burn, phantom {best.Phantom.VelMs:F2} m/s, whole {best.Whole:F2}x), {moved}; ")
            + (adopted ? "the search's plan put in (" + why + ")"
               : "its plan does not fit the guidance flying, so the lock alone (" + why + ")");
        SixDofLog.Event(_s, now, text);
        if (adopted)
            SixDofLog.PlanSnapshot(_s, now, job.Plan, "ignition search");
        // In the game log too when it is first found or moves by more than the search's resolution: once a second would drown it.
        if (!double.IsFinite(before) || Math.Abs(found - before) > IgnitionSearchRules.ToleranceS)
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + text.ToLowerInvariant() + ".");
    }

    /// <summary>
    /// The next search, when it is due (IgnitionSearchRules.Due): from the craft's state now and the plan flown, on a guidance built for it (PrepareRebuild sized on
    /// the plan flown's), with the plan flown's inputs, sized on measured solve time; each reason it is not dispatched said once a change.
    /// </summary>
    private static void DispatchIgnitionSearch(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, double[] xo, double origin)
    {
        Ksa6DofGuidance g = _s.Guidance;
        Ksa6DofPlan plan = g.Published;
        double simPerWall = Math.Max(Universe.GetSimulationSpeed(), 1e-3);
        // Measured: an SCvx iteration's wall time on the searches, else on the plan flown's last re-solve.
        double msPerIteration = double.IsFinite(_s.IgnitionSearchMsPerIteration) && _s.IgnitionSearchMsPerIteration > 0.0
            ? _s.IgnitionSearchMsPerIteration
            : g.LastSolveMs / Math.Max(g.LastIterations, 1);
        double tests = double.IsFinite(_s.IgnitionSearchTests) ? _s.IgnitionSearchTests : IgnitionSearchRules.TestsPrior;
        double budget = IgnitionSearchRules.WallBudgetS(IgnitionSearchRules.ExpectedWallS(msPerIteration, tests), simPerWall);
        double minCoast = IgnitionSearchRules.MinCandidateCoastS(budget, simPerWall, g.IgnitionLockS);
        double coastLeft = plan != null && plan.HasCoast ? plan.IgnitionTime - now : double.NaN;
        IgnitionSearchRules.Skip skip = IgnitionSearchRules.Due(IgnitionSearchRules.On,
            plan != null && plan.HasCoast && !_s.Converging && !NodeRebuildRunning && double.IsFinite(msPerIteration) && msPerIteration > 0.0,
            _s.IgnitionSearchOut != null, now, _s.IgnitionSearchDispatchedAt, _s.IgnitionSearchDueNow, coastLeft, minCoast, IgnitionSearchRules.PeriodS);
        if (skip != IgnitionSearchRules.Skip.None)
        {
            if (skip == IgnitionSearchRules.Skip.CoastTooShort && _s.IgnitionSearchSkip != skip)
                SixDofLog.Event(_s, now, FormattableString.Invariant(
                    $"IGNITION SEARCHES END at {x[2]:F0} m: the plan flown lights in {coastLeft:F2} s, under the earliest a candidate may ({minCoast:F2} s: {budget:F2} s of wall budget at {simPerWall:F1}x and the {g.IgnitionLockS:F1} s lock); {(double.IsFinite(_s.IgnitionSearchLockedAt) ? FormattableString.Invariant($"the lock stands at {_s.IgnitionSearchLockedAt - now:F2} s from now") : "no ignition was found")}"));
            if (skip is not (IgnitionSearchRules.Skip.NotDue or IgnitionSearchRules.Skip.Running))
                _s.IgnitionSearchSkip = skip;
            return;
        }
        // A search a new approach let go of may still hold the worker: nothing is built until it is free.
        if (_s.IgnitionSearchWorker != null && !_s.IgnitionSearchWorker.IsIdle)
            return;
        RebuildRequest req = PrepareRebuild(vehicle, parent, siteCci, xo, now, g.Nodes, sizedOn: g, purpose: "IGNITION SEARCH");
        if (req == null || req.Cfg.CoastIntervals != plan.CoastIntervals)
        {
            _s.IgnitionSearchDispatchedAt = now;
            return;
        }
        // Once a standby (and once more after a flying restart): the ceiling the plan's re-solves are held to and the one its searches plan on, as built.
        if (_s.IgnitionSearchCeilingsSaidFor != _s.SixDofRestartGeneration)
        {
            _s.IgnitionSearchCeilingsSaidFor = _s.SixDofRestartGeneration;
            string ceilings = IgnitionSearchRules.CeilingsText(g.PlanThrustShare, req.Cfg.PlanThrustShare, Ksa6DofSetup.LastThrustReserve);
            SixDofLog.Event(_s, now, ceilings);
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + ceilings.ToLowerInvariant() + ".");
        }
        var job = new IgnitionSearchJob
        {
            DispatchedAt = now, OriginAt = origin, Generation = _s.SixDofRestartGeneration, HeightM = x[2], Standby = !_s.Active, CoastLeftS = coastLeft, PlanBurnS = plan.Sigma, WallBudgetS = budget, MinCoastS = minCoast,
        };
        // AFC_X_SEARCH_BRACKET, AFC_X_SEARCH_FALLBACK (experiments; unset, the options as they were): the fallback only while a lock stands, whose coast the search starts on.
        // From a forecast start the candidates' coasts count from it: the earliest a candidate may light is the same time, less the forecast's lead (a little coast kept).
        double forecastLead = Math.Max(origin - now, 0.0);
        var options = new IgnitionSearch.Options
        {
            ToleranceS = IgnitionSearchRules.ToleranceS, MinCoastS = forecastLead > 0.0 ? Math.Max(minCoast - forecastLead, StandbyForecastMinCoastS) : minCoast, Bracket = TouchdownSwitches.SearchBracket,
            FallbackCorridorMax = TouchdownSwitches.SearchFallback && double.IsFinite(_s.IgnitionSearchLockedAt) ? CatchMarginTracker.NotMetAt : double.NaN,
        };
        Ksa6DofInputs inputs = g.Inputs;
        double leadS = Ksa6DofSetup.LateralTorqueLead(vehicle);
        double targetAlt = g.TargetAltM;
        double[] targetXy = g.TargetHorizontal;
        // AFC_X_COAST_ON_PATH (an experiment): a search on the standby prices its candidates' coast against bellyflop's plan as the standby does; null while unset or flying.
        //  Not with AFC_X_COAST_ON_PATH_NO_SEARCH=1, its own variant.
        CoastPathSampler coastReference = TouchdownSwitches.CoastPathAny && job.Standby && !TouchdownSwitches.CoastOnPathNoSearch ? StandbyCoastReference() : null;
        _s.IgnitionSearchWorker ??= new Ksa6DofSolveWorker("afc-6dof-ignition-search", ThreadPriority.Lowest);
        bool dispatched = _s.IgnitionSearchWorker.TryDispatchIgnitionSearch((x0, t) =>
        {
            Ksa6DofGuidance sg = null;
            try
            {
                sg = new Ksa6DofGuidance(req.Cfg, req.Dyn, leadS) { ForecastLeadS = forecastLead, FixedTime = false, Inputs = inputs, TargetAltM = targetAlt, TargetHorizontal = targetXy, CoastReferencePath = coastReference };
                job.Result = sg.SearchIgnition(plan, x0, req.Xf, t, options, IgnitionSearchRules.IterationsPerTest, budget * 1000.0);
                job.Plan = sg.SearchedPlan;
                job.Ms = sg.LastSearchMs;
                job.Iterations = sg.LastSearchIterations;
            }
            catch (Exception e)
            {
                job.Error = $"{e.GetType().Name}: {e.Message}";
            }
            finally
            {
                sg?.Dispose();
            }
        }, xo, origin);
        if (!dispatched)
            return;
        _s.IgnitionSearchOut = job;
        _s.IgnitionSearchDispatchedAt = now;
        _s.IgnitionSearchDueNow = false;
        _s.IgnitionSearchSkip = IgnitionSearchRules.Skip.None;
    }
}
