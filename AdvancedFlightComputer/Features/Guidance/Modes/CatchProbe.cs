#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Diagnostics;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Brutal.Numerics;
using KSA;

// THE CATCH PROBE: once touchdown guidance has a catch in its coast, a cold solve from the craft's state on the solve worker, seeded with short burns, kept in place of
// the plan flown when it is physical over the whole of it, inside the corridor, and ends heavier (or the plan flown brakes on phantom force somewhere); then NO LATER
// TOUCHDOWN on it until the engine lights.
//
// WHY (2026-11-29, harness 00:17-00:22, 0 caught; offline --catch-flown). A catch's corridor has two plans the warm re-solves keep, both physical: one lit high that
// burns at the throttle floor most of the way down, one lit lower that brakes harder. From each of the day's hand-overs (698-750 m, 155 m off, 43 m/s) the flying
// loop's warm re-solves slid to the first, the flights lit at 532-548 m, burned 23.8 s at 40-46 % throttle and ran the 8.3 t header tank dry 34-78 m above the catch.
// Offline from the same states the warm loop slides the same way (lit at 485-511 m, 23 s, 0.5-0.7 t over the mass floor). A cold solve seeded with an 8, 10 or 12 s
// burn finds the second inside the corridor; flown on its own problem (as here: the probe's guidance replaces the one flying), its warm re-solves still slid to 18-19 s
// burns lit at 450-480 m, and with NO LATER TOUCHDOWN 0.5 s on the probe's plan they keep it: lit at 335-451 m, 12.7-17.0 s, 2.2-3.5 t over the floor.
// The standby's own plans do not say which one the craft will fly: they are tightened, and far from the ignition they may brake on phantom force in the far tail the
// gate lets through (12.5 m of it at the hand-over offline), which the flying loop's re-solves take out by lighting earlier. So the probe judges its plan over every
// interval.
//
// ON THE STANDBY, NEVER AFTER THE HAND-OVER (2026-11-29 17:29-19:24). Run after the hand-over in place of the flying loop's re-solves, the probe had about 2.2 s of
// wall time (0.6 of the 4.7 s left to the ignition less the lock): in all three 17:29-18:44 crashes the 8 s seed was refused after one iteration, the 10 s seed ran
// out of time, the 12 s seed never ran, and touchdown flew the standby's 35-39 s burn, lit at 726-906 m; at 19:24 it held the worker 5.2 s, the plan flown went
// 7.2 s stale and drifted 21 m, a cold restart never converged through the flip and the ship lit 48 m off. So the seeds run only while bellyflop still flies, on the
// standby's worker in place of one of its re-solves (TryDispatchStandbyCatchProbe), ONE SEED A DISPATCH, in turn: once on each standby guidance, and again while
// its plan is not physical over the whole of it; each sized so the standby's plan stays young enough for the hand-over and lands before it is due
// (CatchProbeSchedule.StandbyWallBudgetS), and cancelled by the hand-over (CatchProbeDeadline, PromoteSixDofStandby), so the plan flown re-solves on its own cadence
// from the first flying step. A plan found is the standby's from then on (FinishStandbyCatchProbe), with NO LATER TOUCHDOWN and NO LATER IGNITION on it, so the
// hand-over follows that plan's own ignition; a seed that finished before a cancel still lands, and is judged by FinishCatchProbe.
//
// NO LIGHT ON A POOR PLAN (CatchIgnitionHeld). Both crashing stop-short burns were lit on plans 1.5-5.3x over the whole-plan gate: touchdown guidance now keeps
// such a catch coasting and re-solving with its ignition free, until a plan is physical over the whole of it or the coast left to a burn at the corridor's own rate
// (BellyflopBurnSeed) runs out.
public static partial class GuidanceWindow
{
    /// <summary>The probe's burn seeds, s, in the order they are tried; each with the coast that falls to it at the sink the craft has (CatchProbeCoast).</summary>
    private static readonly double[] CatchProbeBurnsS = [8.0, 10.0, 12.0];

    /// <summary>A probe plan is kept only when it ends at least this much heavier than the plan flown, kg, when that plan is physical over the whole of it.</summary>
    private const double CatchProbeGainKg = 0.0;

    /// <summary>Iterations of each probe's cold solve to the warm gate, then of its refinement at the refined price (Ksa6DofGuidance.ProbeCold).</summary>
    private const int CatchProbeColdIterations = 40, CatchProbeRefineIterations = 15;

    /// <summary>
    /// NO LATER TOUCHDOWN on a kept probe's plan (Scvx6DofConfig.EndGrowthCapS), s, until the engine lights (Ksa6DofGuidance.SetEndCap).
    ///  WHY (2026-11-29 review, --catch-flown flown on the probe's own problem). Without it the warm re-solves from a probe's plan stretched its end through the coast,
    ///  18-19 s burns lit at 450-480 m; with it at 0.5 s they kept 12.7-17.0 s, lit at 335-451 m (1.0 s: much the same). Let go at the ignition: past it the check has no
    ///  evidence, and an over-powered floor under the upright window may need a later end than the plan promised.
    /// </summary>
    private const double CatchProbeEndCapS = 0.5;

    /// <summary>AFC_X_CATCH_PROBE=0 turns the probe off, for a harness A/B.</summary>
    private static readonly bool CatchProbeOff = Environment.GetEnvironmentVariable("AFC_X_CATCH_PROBE") == "0";

    /// <summary>The coast a probe's burn seed lights after, s: at the sink the craft has, the flip held and the burn braking from the speed it has to the plan's end.</summary>
    private static double CatchProbeCoast(double[] x, double endZ, double burnS)
    {
        double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        double sink = Math.Max(-x[5], 1.0);
        return Math.Max((x[2] - endZ - sink * BellyflopFlipSeedS - 0.5 * speed * (burnS - BellyflopFlipSeedS)) / sink, 0.5);
    }

    /// <summary>Whether a probe's plan can still be flown: the catch the same, not waving off, the coast still to come and the plan flown not lit, and the probe's own ignition not yet locked.</summary>
    private static bool CatchProbeStillFlyable(Ksa6DofPlan plan, double now, out string why)
    {
        why = !_s.Active ? "touchdown guidance let go"
            : _s.Catch == null ? "no catch"
            : CatchWaveOffClimbing ? "waving off"
            : !_s.SixDofCoastPending || _s.Guidance == null || _s.Guidance.EngineLit ? "the engine lit"
            : plan == null || !plan.HasCoast ? "the probe's plan has no coast"
            : !(plan.IgnitionTime - now > _s.Guidance.IgnitionLockS) ? FormattableString.Invariant($"the probe's ignition {plan.IgnitionTime - now:F1} s away, inside the lock")
            : "";
        return why.Length == 0;
    }

    /// <summary>
    /// One of the probe's seeds (<paramref name="seedIndex"/> into CatchProbeBurnsS) on the worker against <paramref name="plan"/> (the standby's published one), until
    /// <paramref name="deadline"/> is late (its wall budget spent, or cancelled by the hand-over: PromoteSixDofStandby): a cold solve of the guidance's own problem
    /// (PrepareRebuild sized on it), returned when it is physical over the whole of it, inside the corridor and ends heavier than <paramref name="plan"/> (any end,
    /// when that is not physical over all of it). True when it was dispatched.
    /// </summary>
    private static bool DispatchCatchProbeSeed(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now, Ksa6DofPlan plan, int seedIndex,
                                               CatchProbeDeadline deadline)
    {
        // The standby's problem, sized as it is, with the inputs the standby has just set (the corridor, inertia, arm, tip, moment limiter and bias).
        RebuildRequest req = PrepareRebuild(vehicle, parent, siteCci, x, now, _s.Guidance.Nodes, sizedOn: _s.Guidance);
        if (req == null)
            return false;
        double burnSeed = CatchProbeBurnsS[seedIndex];
        double coastSeed = CatchProbeCoast(x, req.Xf[2], burnSeed);
        Ksa6DofInputs inputs = _s.Guidance.Inputs;
        double leadS = Ksa6DofSetup.LateralTorqueLead(vehicle);
        double incumbentEnd = plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM];
        // A plan that brakes on phantom force somewhere ends heavier than it will (the flying loop takes the phantom out by lighting earlier): its end is no bar.
        bool incumbentPhysical = plan.WholeDefect <= 1.0;
        double toBeat = incumbentPhysical ? incumbentEnd + CatchProbeGainKg : double.NegativeInfinity;
        var notes = new string[1];
        var state = _s;
        bool dispatched = _s.Worker.TryDispatchProbe((from, x0, t) =>
        {
            var clock = Stopwatch.StartNew();
            int iterations = 0;
            // Asked once before each iteration (Ksa6DofGuidance.ProbeCold), so it counts them too, for the next probe's sizing (CatchProbeMsPerIteration).
            Func<bool> late = () =>
            {
                if (deadline.Late(clock.Elapsed.TotalSeconds))
                    return true;
                iterations++;
                return false;
            };
            Ksa6DofGuidance g = null;
            try
            {
                if (deadline.Late(clock.Elapsed.TotalSeconds))
                {
                    notes[0] = FormattableString.Invariant($"burn seed {burnSeed:F0} s: not tried{(deadline.Cancelled ? ", cancelled by the hand-over" : ", out of time")}");
                    return null;
                }
                g = new Ksa6DofGuidance(req.Cfg, req.Dyn, leadS) { FixedTime = false, Inputs = inputs };
                bool ok;
                try
                {
                    ok = g.ProbeCold(x0, req.Xf, burnSeed, coastSeed, t, CatchProbeColdIterations, CatchProbeRefineIterations, late);
                }
                catch (Exception e)
                {
                    ok = false;
                    notes[0] = "threw " + e.Message;
                }
                double end = ok && g.Published is { } p ? p.X[(p.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] : double.NaN;
                notes[0] ??= FormattableString.Invariant(
                    $"burn seed {burnSeed:F0} s: {(ok ? $"burn {g.Published.Sigma:F1} s, lit in {g.Published.Coast:F1} s, end {end - incumbentEnd:+0;-0} kg" : $"no plan ({(deadline.Cancelled ? "cancelled by the hand-over" : g.Error)}; whole-plan defect {g.ProbeWholeDefect:F2}x)")}");
                // Inside the corridor as the standby tightens it, every family within its floor (Scvx6DofSolver.CatchExcessOf): a heavier plan that arrives sinking
                // faster than the envelope allows is not a better one (offline, the 8 and 10 s seeds' plans from p2's hand-over came in 0.9-1.8 m/s over it near the end).
                bool inside = ok && g.Published.CatchExcess.Worst <= 0.0;
                if (ok && !inside)
                    notes[0] += FormattableString.Invariant($", outside the corridor ({g.Published.CatchExcess.Family} {g.Published.CatchExcess.Worst:F2})");
                if (inside && end > toBeat)
                {
                    Ksa6DofGuidance kept = g;
                    g = null;
                    return kept;
                }
                return null;
            }
            finally
            {
                g?.Dispose();
                if (iterations > 0)
                    state.CatchProbeMsPerIteration = clock.Elapsed.TotalMilliseconds / iterations;
                state.CatchProbeIterationsRun = iterations;
            }
        }, _s.Guidance, x, now);
        if (dispatched)
        {
            _s.CatchProbeNotes = notes;
            SixDofLog.Event(_s, now, FormattableString.Invariant(
                $"CATCH PROBE ON THE STANDBY at {x[2]:F0} m: a cold solve from a {burnSeed:F0} s burn on the worker, against the plan it has (burn {plan.Sigma:F1} s, lit in {plan.IgnitionTime - now:F1} s, whole-plan defect {plan.WholeDefect:F2}x{(incumbentPhysical ? "" : ": its end no bar")}), {deadline.WallBudgetS:F1} s on the wall clock at most"));
        }
        return dispatched;
    }

    /// <summary>
    /// A probe dispatched on the standby landed after the hand-over (cancelled by it, PromoteSixDofStandby, or finished meanwhile): its plan flown from now on when it
    /// found one for the guidance still flying and the craft can still fly it (CatchProbeStillFlyable), with NO LATER IGNITION and NO LATER TOUCHDOWN anchored on it
    /// (the latter until the engine lights); dropped otherwise. Either way the flying loop's re-solves go on from the next step.
    /// </summary>
    private static void FinishCatchProbe(Vehicle vehicle, Ksa6DofSolveResult result, double[] x, double now)
    {
        string notes = _s.CatchProbeNotes != null ? string.Join("; ", Array.FindAll(_s.CatchProbeNotes, n => n != null)) : "";
        _s.CatchProbeNotes = null;
        NoteStandbyCatchProbeLanded(now);
        Ksa6DofGuidance next = result.Produced;
        string why = "";
        if (_s.Converging || result.Faulted || next?.Published == null || !ReferenceEquals(result.Source, _s.Guidance)
            || !CatchProbeStillFlyable(next?.Published, now, out why))
        {
            next?.Dispose();
            SixDofLog.Event(_s, now, "CATCH PROBE: the plan flown kept" + (result.Faulted ? " (the probe faulted: " + result.Error + ")" : why.Length > 0 && next?.Published != null ? " (" + why + ")" : "")
                                     + (notes.Length > 0 ? " - " + notes : ""));
            return;
        }
        Ksa6DofPlan was = _s.Guidance.Published;
        Ksa6DofPlan plan = next.Published;
        // NO LATER IGNITION and NO LATER TOUCHDOWN anchored on the plan kept: the probe's purpose is a later ignition and a shorter burn than the plan flown promised,
        // and the warm re-solves from it otherwise stretch its end (CatchProbeEndCapS).
        next.SetEndCap(CatchProbeEndCapS, untilIgnition: true);
        next.ArmIgnitionCap(plan.HasCoast ? plan.IgnitionTime : double.NaN, plan.SolveTime + plan.Duration);
        Ksa6DofGuidance previous = _s.Guidance;
        _s.Guidance = next;
        _s.LastReplan = now;
        _s.RefusalRun = 0;
        if (_s.Worker == null || _s.Worker.IsIdle)
            previous?.Dispose();
        string text = FormattableString.Invariant(
            $"CATCH PROBE at {x[2]:F0} m: flying a plan lit {plan.IgnitionTime - now:F1} s from now with a {plan.Sigma:F1} s burn, {plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] - (was != null ? was.X[(was.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] : 0.0):+0;-0} kg against the one it replaces (lit {(was != null ? was.IgnitionTime - now : double.NaN):F1} s from now, {(was?.Sigma ?? double.NaN):F1} s burn), whole-plan defect {next.ProbeWholeDefect:F2}x, NO LATER TOUCHDOWN {CatchProbeEndCapS:F1} s to the ignition");
        SixDofLog.Event(_s, now, text + (notes.Length > 0 ? " - " + notes : ""));
        SixDofLog.PlanSnapshot(_s, now, plan);
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + text.ToLowerInvariant() + ".");
    }

    // ---------------------------------------------------------------- the probe on the standby

    /// <summary>
    /// From the standby's step, in place of a re-solve, with the worker idle and the standby's inputs just set: the catch probe while bellyflop (or entry's glide)
    /// still flies, ONE SEED A DISPATCH, the seeds in turn (CatchStandbyProbeSeedNext). Due once on each standby guidance (a cold restart's, or a probe's plan put in),
    /// and again while the standby's plan is not physical over the whole of it (Ksa6DofPlan.WholeDefect over 1); never sooner after the last than that one took, and
    /// only after a plan the standby published since, so its re-solves keep up. SIZED ON MEASUREMENTS (CatchProbeSchedule.StandbyWallBudgetS): one seed's iterations at
    /// the last probe's wall time an iteration (the standby's own re-solves' before one ran) must fit inside both the coast left before the hand-over is due (the sooner
    /// of the standby plan's own ignition and the seed's, less the hand-over's lead and the lock) and the plan age the handing-over mode still takes for its hand-over
    /// (less the plan's age now and one re-solve after), at the speed the game runs; not dispatched otherwise. The hand-over cancels it (CatchStandbyProbeDeadline).
    /// True when it was dispatched.
    /// </summary>
    private static bool TryDispatchStandbyCatchProbe(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now)
    {
        Ksa6DofPlan plan = _s.Guidance?.Published;
        // Never with the feasibility-first ignition (IgnitionSearchRules.On), which replaces it (StepIgnitionSearch).
        if (CatchProbeOff || IgnitionSearchRules.On || _s.Catch == null || CatchWaveOffClimbing || !_s.SixDofStandby || _s.Active || !_s.SixDofCoastPending || _s.Converging
            || plan == null || !plan.HasCoast || _s.Worker == null || _s.CatchStandbyProbeRunning || !_s.Worker.IsIdle || NodeRebuildRunning)
            return false;
        bool first = !ReferenceEquals(_s.CatchStandbyProbeRanOn, _s.Guidance);
        if (!first && plan.WholeDefect <= 1.0)
            return false;
        if (!first && (now - _s.CatchStandbyProbeDoneAt < _s.CatchStandbyProbeTookS || plan.SolveTime < _s.CatchStandbyProbeDoneAt))
            return false;

        // Measured: the wall time an iteration took on the last probe, else on the standby's last re-solve.
        double msPerIteration = double.IsFinite(_s.CatchProbeMsPerIteration) && _s.CatchProbeMsPerIteration > 0.0
            ? _s.CatchProbeMsPerIteration
            : _s.Guidance.LastSolveMs / Math.Max(_s.Guidance.LastIterations, 1);
        if (!(msPerIteration > 0.0))
            return false;
        int seedIndex = ((_s.CatchStandbyProbeSeedNext % CatchProbeBurnsS.Length) + CatchProbeBurnsS.Length) % CatchProbeBurnsS.Length;
        double seedWallS = (CatchProbeColdIterations + CatchProbeRefineIterations) * msPerIteration / 1000.0;
        double simPerWall = Math.Max(Universe.GetSimulationSpeed(), 1e-3);
        double endZ = double.IsFinite(_s.SixDofTargetComAltM) ? _s.SixDofTargetComAltM : 0.0;
        double seedCoast = CatchProbeCoast(x, endZ, CatchProbeBurnsS[seedIndex]);
        double lead = BellyflopExperiment.Number("HandoverBeforeIgnitionS", _s.ThreeDofTakeoverBeforeIgnitionS);
        // The plan age the mode handing over still takes: bellyflop's hand-over and backstops (BellyflopHandoverPlanAgeS), else entry's glide's (RetroCatchHandoverAgeS:
        // the standby's own, SixDofStandbyMaxPlanAgeS, unless AFC_X_RETRO_KEEP is on).
        double readyAge = _s.OrbitalEntry.Bellyflop.TouchdownStandby ? BellyflopHandoverPlanAgeS : RetroCatchHandoverAgeS();
        double wallBudgetS = CatchProbeSchedule.StandbyWallBudgetS(plan.IgnitionTime - now, seedCoast, lead, _s.Guidance.IgnitionLockS, now - plan.SolveTime, readyAge,
                                                                   _s.Guidance.LastSolveMs / 1000.0, simPerWall);
        if (!(wallBudgetS >= seedWallS))
        {
            // Said once a guidance: no room for a seed now (it is offered again on the next re-solve's plan while the plan is not physical).
            if (first)
            {
                _s.CatchStandbyProbeRanOn = _s.Guidance;
                SixDofLog.Event(_s, now, FormattableString.Invariant(
                    $"CATCH PROBE ON THE STANDBY at {x[2]:F0} m: not run, {Math.Max(wallBudgetS, 0.0):F2} s on the wall clock before the hand-over or the plan's age ({now - plan.SolveTime:F2} s of {readyAge:F1}) would need it (coast {Math.Min(plan.IgnitionTime - now, seedCoast):F1} s less the lead {lead:F1} s and the lock; {simPerWall:F1}x), one seed needs {seedWallS:F2} s ({msPerIteration:F0} ms an iteration)"));
            }
            return false;
        }
        var deadline = new CatchProbeDeadline(wallBudgetS);
        if (!DispatchCatchProbeSeed(vehicle, parent, siteCci, x, now, plan, seedIndex, deadline))
            return false;
        _s.CatchStandbyProbeSeedNext = seedIndex + 1;
        _s.CatchStandbyProbeDeadline = deadline;
        _s.CatchStandbyProbeRanOn = _s.Guidance;
        _s.CatchStandbyProbeRunning = true;
        _s.CatchStandbyProbeAt = now;
        return true;
    }

    /// <summary>
    /// THE HAND-OVER CANCELS A CATCH PROBE ON THE STANDBY (PromoteSixDofStandby, and any stop of the standby): it gives up at its next iteration, so the plan flown has
    /// the worker for its re-solves within one iteration of the hand-over; what it found by then still lands (FinishCatchProbe).
    /// </summary>
    private static void CancelStandbyCatchProbe()
    {
        _s.CatchStandbyProbeDeadline?.Cancel();
        _s.CatchStandbyProbeDeadline = null;
    }

    /// <summary>A probe dispatched on the standby has landed (or was dropped) at <paramref name="now"/>: how long it held the worker, for the next one's spacing and the standby's staleness.</summary>
    private static void NoteStandbyCatchProbeLanded(double now)
    {
        if (!_s.CatchStandbyProbeRunning)
            return;
        _s.CatchStandbyProbeRunning = false;
        _s.CatchStandbyProbeDeadline = null;
        _s.CatchStandbyProbeDoneAt = now;
        _s.CatchStandbyProbeTookS = double.IsFinite(_s.CatchStandbyProbeAt) ? Math.Max(now - _s.CatchStandbyProbeAt, 0.0) : 0.0;
    }

    /// <summary>
    /// A probe on the standby landed: its plan the standby's from now on when it found one for the standby guidance still running and the catch's coast is still to
    /// come, with NO LATER TOUCHDOWN (CatchProbeEndCapS, until the ignition) and NO LATER IGNITION anchored on it, as FinishCatchProbe does after the hand-over, and the
    /// committed-ignition history started again on it (CatchIgnitionCommit); dropped otherwise, the standby's re-solves carrying on from its own plan.
    /// </summary>
    private static void FinishStandbyCatchProbe(Vehicle vehicle, Ksa6DofSolveResult result, double[] x, double now)
    {
        NoteStandbyCatchProbeLanded(now);
        string notes = _s.CatchProbeNotes != null ? string.Join("; ", Array.FindAll(_s.CatchProbeNotes, n => n != null)) : "";
        _s.CatchProbeNotes = null;
        Ksa6DofGuidance next = result.Produced;
        Ksa6DofPlan plan = next?.Published;
        string why = result.Faulted ? "the probe faulted: " + result.Error
            : plan == null ? ""
            : !ReferenceEquals(result.Source, _s.Guidance) || !_s.SixDofStandby || _s.Active ? "the standby moved on"
            : _s.Catch == null ? "no catch"
            : CatchWaveOffClimbing ? "waving off"
            : !_s.SixDofCoastPending || !plan.HasCoast ? "the probe's plan has no coast"
            : !(plan.IgnitionTime - now > _s.Guidance.IgnitionLockS) ? FormattableString.Invariant($"the probe's ignition {plan.IgnitionTime - now:F1} s away, inside the lock")
            : "";
        if (plan == null || why.Length > 0)
        {
            next?.Dispose();
            SixDofLog.Event(_s, now, FormattableString.Invariant($"CATCH PROBE ON THE STANDBY: its own plan kept after {_s.CatchStandbyProbeTookS:F1} s")
                                     + (why.Length > 0 ? " (" + why + ")" : "") + (notes.Length > 0 ? " - " + notes : ""));
            return;
        }
        Ksa6DofPlan was = _s.Guidance.Published;
        next.SetEndCap(CatchProbeEndCapS, untilIgnition: true);
        next.ArmIgnitionCap(plan.IgnitionTime, plan.SolveTime + plan.Duration);
        Ksa6DofGuidance previous = _s.Guidance;
        _s.Guidance = next;
        _s.LastReplan = now;
        _s.SixDofStandbyRefusals = 0;
        _s.CatchStandbyProbeAdoptedOf = next;
        _s.CatchStandbyProbeRanOn = next;
        _s.CatchStandbyIgnitions.Reset();
        // Collected, so the worker holds no reference to it.
        previous?.Dispose();
        double wasEnd = was != null ? was.X[(was.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] : double.NaN;
        string text = FormattableString.Invariant(
            $"CATCH PROBE ON THE STANDBY at {x[2]:F0} m: the standby's plan from now on lit {plan.IgnitionTime - now:F1} s from now with a {plan.Sigma:F1} s burn, {plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] - wasEnd:+0;-0} kg against the one it replaces (lit {(was != null ? was.IgnitionTime - now : double.NaN):F1} s from now, {(was?.Sigma ?? double.NaN):F1} s burn, whole-plan defect {(was?.WholeDefect ?? double.NaN):F2}x), whole-plan defect {next.ProbeWholeDefect:F2}x, after {_s.CatchStandbyProbeTookS:F1} s, NO LATER TOUCHDOWN {CatchProbeEndCapS:F1} s to the ignition");
        SixDofLog.Event(_s, now, text + (notes.Length > 0 ? " - " + notes : ""));
        SixDofLog.PlanSnapshot(_s, now, plan);
        GuidanceLog.Info(vehicle, "Touchdown guidance standby: " + text.ToLowerInvariant() + ".");
    }

    /// <summary>The standby plan's age for the stale restart: counted from a probe on the standby's landing when that is later, as the probe held the worker meanwhile.</summary>
    private static double StandbyStaleAge(Ksa6DofPlan published, double now)
        => published == null ? double.PositiveInfinity : now - Math.Max(published.SolvedAt, _s.CatchStandbyProbeDoneAt);

    // ---------------------------------------------------------------- no light on a poor plan

    /// <summary>
    /// NO LIGHT ON A POOR PLAN: whether touchdown guidance keeps a catch coasting, its engine off and its ignition free (Ksa6DofGuidance.SetIgnitionHold), because the
    /// plan it flies is not physical over the whole of it (Ksa6DofPlan.WholeDefect over 1) while the coast still lasts: the craft can fall on for longer than two
    /// ignition locks before a burn must light at the corridor's own rate, or at the craft's full thrust less gravity where that is the longer burn (BellyflopBurnSeed's
    /// coast to the plan's end). Once the coast runs out, or a re-solve's plan is physical over all of it, the plan is flown as it is, lit by its own ignition (the lock
    /// and NO LATER IGNITION as ever, anchored on the first plan after the hold). Only a catch's coast once touchdown guidance flies it; nothing else is ever held.
    ///  WHY (2026-11-29 18:18:26, 18:19:47): both stop-short burns lit on plans 1.5-5.3x over the gate and stopped 502-576 m above their ends.
    /// </summary>
    private static bool CatchIgnitionHeld(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, out double coastLeftS)
    {
        coastLeftS = double.NaN;
        Ksa6DofGuidance g = _s.Guidance;
        Ksa6DofPlan plan = g?.Published;
        // Never with the feasibility-first ignition (IgnitionSearchRules.On): its searched ignition is physical by construction and locked (StepIgnitionSearch).
        if (IgnitionSearchRules.On || !_s.Active || _s.Catch == null || CatchWaveOffClimbing || !_s.SixDofCoastPending || g == null || !g.HasCoast || g.EngineLit || plan == null
            || !(plan.WholeDefect > 1.0))
            return false;
        double radius = siteCci.Length() + x[2];
        double ambientPa = KsaEnginePerf.AmbientPressureAt(parent, radius - parent.MeanRadius);
        double accel = KsaEnginePerf.ActiveThrustCapability(vehicle, ambientPa) / Math.Max(vehicle.TotalMass, 1.0);
        double gravity = parent.Mu / (radius * radius);
        if (!(accel - gravity > 0.0))
            return false;
        double endZ = double.IsFinite(_s.SixDofTargetComAltM) ? _s.SixDofTargetComAltM : 0.0;
        (_, coastLeftS) = BellyflopBurnSeed(x, accel, gravity, endZ);
        // Let go with two locks of coast left: the held re-solves plan a free ignition at least two locks out (Ksa6DofGuidance.CoastNow), and the first plan after the
        // hold must still come inside one lock of its ignition, and lock it, before the coast at the corridor's rate (or the craft's full thrust) runs out.
        return coastLeftS > 2.0 * g.IgnitionLockS;
    }

    /// <summary>
    /// Each flying step of a catch: the hold on the light (CatchIgnitionHeld) for this step's command, and on the guidance when the worker is idle so its next re-solve
    /// plans a free ignition; each change said once. False, and the guidance let go of any hold, for anything that is not a catch in its coast.
    /// </summary>
    private static bool StepCatchIgnitionHold(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now)
    {
        bool hold = CatchIgnitionHeld(vehicle, parent, siteCci, x, out double coastLeft);
        if (_s.Guidance != null && GuidanceIdle && _s.Guidance.IgnitionHeld != hold)
            _s.Guidance.SetIgnitionHold(hold);
        if (hold != _s.CatchIgnitionHolding)
        {
            _s.CatchIgnitionHolding = hold;
            Ksa6DofPlan plan = _s.Guidance?.Published;
            string line = hold
                ? FormattableString.Invariant($"CATCH IGNITION HELD at {x[2]:F0} m: the plan (lit in {(plan != null ? plan.IgnitionTime - now : double.NaN):F1} s, {(plan?.Sigma ?? double.NaN):F1} s burn) is {(plan?.WholeDefect ?? double.NaN):F2}x over the whole-plan gate; coasting on and re-solving with the ignition free, {coastLeft:F1} s of coast left to a burn at the corridor's rate")
                : FormattableString.Invariant($"CATCH IGNITION HOLD ENDED at {x[2]:F0} m: {(plan != null && plan.WholeDefect <= 1.0 ? FormattableString.Invariant($"a plan {plan.WholeDefect:F2}x over the whole-plan gate") : double.IsFinite(coastLeft) ? FormattableString.Invariant($"{coastLeft:F1} s of coast left, two ignition locks or less") : "the coast is over or the engine lit")}; the plan is flown as it is");
            SixDofLog.Event(_s, now, line.ToUpperInvariant());
            GuidanceLog.Info(vehicle, "Touchdown guidance: " + line + ".");
        }
        return hold;
    }
}
