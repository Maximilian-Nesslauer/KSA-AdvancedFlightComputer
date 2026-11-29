#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Diagnostics;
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
// gate lets through (12.5 m of it at the hand-over offline), which the flying loop's re-solves take out by lighting earlier. So the probe runs once touchdown guidance
// flies the craft, and judges its plan over every interval. The craft flies the plan it has while the probe runs, with no re-solves (the worker is the probe's).
public static partial class GuidanceWindow
{
    /// <summary>The probe's burn seeds, s, in the order they are tried; each with the coast that falls to it at the sink the craft has (CatchProbeCoast).</summary>
    private static readonly double[] CatchProbeBurnsS = [8.0, 10.0, 12.0];

    /// <summary>The probe runs only while at least this long is left to the plan's ignition, s.</summary>
    private const double CatchProbeMinCoastS = 3.0;

    /// <summary>
    /// The share of the coast left at dispatch, less the ignition lock, that the probe may take on the wall clock; past it no further seed starts and a running one gives up
    /// between iterations. The flight's SCvx iterations took 34-37 ms (2026-11-29 00:21, p2), about three times the offline check's, so the probe's 50-55 iterations
    /// there are 1.7-2 s, and the coast left at a hand-over was about 5 s.
    /// </summary>
    private const double CatchProbeWallShare = 0.6;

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

    /// <summary>
    /// OFF unless AFC_X_CATCH_PROBE=1 (a harness A/B).
    ///  WHY (2026-11-29, f92f3d55's catches). The probe keeps the heaviest plan it finds, which is the latest lit: from the 520 m hand-overs it kept a 9.9 s burn lit
    ///  at 238 m with the hull still at 71 deg, 2.4 s stale when it was installed, NO LATER TOUCHDOWN on it, and the flip in the burn threw the craft 20 m past the
    ///  axis. With the catch's hand-over lead (CatchApproachRules.CatchHandoverLeadS) the coast is what turns the hull, and a probe lighting later takes that coast
    ///  back: the probe-off flights showed the same throw-off without it, so the probe was never what held the axis.
    /// </summary>
    private static readonly bool CatchProbeOff = Environment.GetEnvironmentVariable("AFC_X_CATCH_PROBE") != "1";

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
    /// From the flying loop's re-solve dispatch: the catch probe, once, in place of that cycle's re-solve, when the craft is in its coast with at least
    /// CatchProbeMinCoastS to its ignition and the worker is idle. True when it was dispatched. The flag clears when the probe runs or can no longer.
    /// </summary>
    private static bool TryDispatchCatchProbe(Vehicle vehicle, IParentBody parent, double3 siteCci, double[] x, double now)
    {
        if (!_s.SixDofCatchProbePending)
            return false;
        Ksa6DofPlan plan = _s.Guidance?.Published;
        if (CatchProbeOff || _s.Catch == null || CatchWaveOffClimbing || !_s.SixDofCoastPending || _s.Guidance.EngineLit || _s.Converging || plan == null || !plan.HasCoast
            || plan.IgnitionTime - now < CatchProbeMinCoastS || _s.Worker == null)
        {
            _s.SixDofCatchProbePending = false;
            return false;
        }
        if (!_s.Worker.IsIdle || NodeRebuildRunning)
            return false;
        _s.SixDofCatchProbePending = false;

        int nodes = _s.Guidance.Nodes;
        // Every seed's problem the one flying, but for the engines' floor (PlanFloorMarginFor: none now touchdown guidance has the catch): sized as it is, with the
        // inputs the flying loop has just set (the corridor as flown, inertia, arm, tip, moment limiter and bias).
        // One request a seed: a guidance changes its config as it solves (the burn-time and coast bounds), so no two share one.
        var seeds = new RebuildRequest[CatchProbeBurnsS.Length];
        var coasts = new double[CatchProbeBurnsS.Length];
        for (int i = 0; i < seeds.Length; i++)
        {
            seeds[i] = PrepareRebuild(vehicle, parent, siteCci, x, now, nodes, sizedOn: _s.Guidance);
            if (seeds[i] == null)
                return false;
            coasts[i] = CatchProbeCoast(x, seeds[i].Xf[2], CatchProbeBurnsS[i]);
        }
        Ksa6DofInputs inputs = _s.Guidance.Inputs;
        CatchLean incumbentLean = _s.Guidance.CatchLean;
        double leadS = Ksa6DofSetup.LateralTorqueLead(vehicle);
        double incumbentEnd = plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM];
        // A plan flown that brakes on phantom force somewhere ends heavier than it will (the flying loop takes the phantom out by lighting earlier): its end is no bar.
        bool incumbentPhysical = plan.WholeDefect <= 1.0;
        double toBeat = incumbentPhysical ? incumbentEnd + CatchProbeGainKg : double.NegativeInfinity;
        double wallBudgetS = Math.Max(CatchProbeWallShare * (plan.IgnitionTime - now - _s.Guidance.IgnitionLockS), 0.5);
        var notes = new string[CatchProbeBurnsS.Length];
        bool dispatched = _s.Worker.TryDispatchProbe((from, x0, t) =>
        {
            var clock = Stopwatch.StartNew();
            Func<bool> late = () => clock.Elapsed.TotalSeconds > wallBudgetS;
            Ksa6DofGuidance best = null;
            double bestEnd = toBeat;
            for (int i = 0; i < CatchProbeBurnsS.Length; i++)
            {
                if (late())
                {
                    notes[i] = FormattableString.Invariant($"burn seed {CatchProbeBurnsS[i]:F0} s: not tried, out of time ({clock.Elapsed.TotalSeconds:F1} s of {wallBudgetS:F1})");
                    continue;
                }
                RebuildRequest req = seeds[i];
                // The probe's own trim lean (CatchLeanFor); its corridor the incumbent's unless that lean differs, then the one built with the probe's.
                var g = new Ksa6DofGuidance(req.Cfg, req.Dyn, leadS)
                {
                    FixedTime = false,
                    Inputs = SameCatchLean(req.Lean, incumbentLean) ? inputs : inputs.WithCatch(req.Inputs.Catch),
                    CatchLean = req.Lean,
                };
                bool ok;
                try
                {
                    ok = g.ProbeCold(x0, req.Xf, CatchProbeBurnsS[i], coasts[i], t, CatchProbeColdIterations, CatchProbeRefineIterations, late);
                }
                catch (Exception e)
                {
                    ok = false;
                    notes[i] = "threw " + e.Message;
                }
                double end = ok && g.Published is { } p ? p.X[(p.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] : double.NaN;
                notes[i] ??= FormattableString.Invariant(
                    $"burn seed {CatchProbeBurnsS[i]:F0} s: {(ok ? $"burn {g.Published.Sigma:F1} s, lit in {g.Published.Coast:F1} s, end {end - incumbentEnd:+0;-0} kg" : $"no plan ({g.Error}; whole-plan defect {g.ProbeWholeDefect:F2}x)")}");
                // Inside the corridor as flown, every family within its floor (Scvx6DofSolver.CatchExcessOf): a heavier plan that arrives sinking faster than the envelope
                // allows is not a better one (offline, the 8 and 10 s seeds' plans from p2's hand-over came in 0.9-1.8 m/s over it near the end).
                bool inside = ok && g.Published.CatchExcess.Worst <= 0.0;
                if (ok && !inside)
                    notes[i] += FormattableString.Invariant($", outside the corridor ({g.Published.CatchExcess.Family} {g.Published.CatchExcess.Worst:F2})");
                if (inside && end > bestEnd)
                {
                    best?.Dispose();
                    best = g;
                    bestEnd = end;
                }
                else
                    g.Dispose();
            }
            return best;
        }, _s.Guidance, x, now);
        if (dispatched)
        {
            _s.CatchProbeNotes = notes;
            SixDofLog.Event(_s, now, FormattableString.Invariant(
                $"CATCH PROBE at {x[2]:F0} m: cold solves from burns of {string.Join(", ", CatchProbeBurnsS)} s on the worker, against the plan flown (burn {plan.Sigma:F1} s, lit in {plan.IgnitionTime - now:F1} s, whole-plan defect {plan.WholeDefect:F2}x{(incumbentPhysical ? "" : ": its end no bar")}), {wallBudgetS:F1} s on the wall clock at most"));
        }
        return dispatched;
    }

    /// <summary>
    /// The probe landed: its plan flown from now on when it found one for the guidance still flying and the craft can still fly it (CatchProbeStillFlyable), with NO
    /// LATER IGNITION and NO LATER TOUCHDOWN anchored on it (the latter until the engine lights); dropped otherwise.
    /// </summary>
    private static void FinishCatchProbe(Vehicle vehicle, Ksa6DofSolveResult result, double[] x, double now)
    {
        string notes = _s.CatchProbeNotes != null ? string.Join("; ", Array.FindAll(_s.CatchProbeNotes, n => n != null)) : "";
        _s.CatchProbeNotes = null;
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
}
