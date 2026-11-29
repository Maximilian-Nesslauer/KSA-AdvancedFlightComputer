#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Brutal.Numerics;
using KSA;

// THE CATCH PROBE: once touchdown guidance has a catch in its coast, a cold solve from the craft's state on the solve worker, seeded with short burns, kept in place of
// the plan flown when it is physical over the whole of it and ends heavier.
//
// WHY (2026-11-29, harness 00:17-00:22, 0 caught; offline --catch-flown). A catch's corridor has two plans the warm re-solves keep, both physical: one lit high that
// burns at the throttle floor most of the way down, one lit lower that brakes harder. From each of the day's hand-overs (698-750 m, 155 m off, 43 m/s) the flying
// loop's warm re-solves slid to the first, the flights lit at 532-548 m, burned 23.8 s at 40-46 % throttle and ran the 8.3 t header tank dry 34-78 m above the catch.
// Offline from the same states the warm loop slides the same way (lit at 485-511 m, 23 s, 0.5-0.7 t over the mass floor), and a cold solve seeded with an 8 or a
// 10 s burn finds the second inside the corridor as flown: 14.0-14.6 s, lit at 353-364 m, 3.0-3.2 t over the floor, which the warm re-solves keep to the ignition.
// The probe costs 34-38 SCvx iterations on the worker (about 0.6 s), during which the craft flies the plan it has; once, at the hand-over.
// The standby's own plans do not say which one the craft will fly: they are tightened, and far from the ignition they may brake on phantom force in the far tail the
// gate lets through (12.5 m of it at the hand-over offline), which the flying loop's re-solves take out by lighting earlier. So the probe runs once touchdown guidance
// flies the craft, and judges its plan over every interval.
public static partial class GuidanceWindow
{
    /// <summary>The probe's burn seeds, s; each with the coast that falls to it at the sink the craft has (CatchProbeCoast).</summary>
    private static readonly double[] CatchProbeBurnsS = [8.0, 10.0];

    /// <summary>The probe runs only while at least this long is left to the plan's ignition, s: it holds the solve worker for up to a second.</summary>
    private const double CatchProbeMinCoastS = 3.0;

    /// <summary>A probe plan is kept only when it ends at least this much heavier than the plan flown, kg. None: it runs once, so there is no churn to damp, and the plan flown when it lands is the standby's, which may end heavy on phantom force (offline, p6's honest probe plan ended only 323 kg over it).</summary>
    private const double CatchProbeGainKg = 0.0;

    /// <summary>Iterations of each probe's cold solve to the warm gate, then of its refinement at the refined price (Ksa6DofGuidance.ProbeCold).</summary>
    private const int CatchProbeColdIterations = 40, CatchProbeRefineIterations = 15;

    /// <summary>AFC_X_CATCH_PROBE=0 turns the probe off, for a harness A/B.</summary>
    private static readonly bool CatchProbeOff = Environment.GetEnvironmentVariable("AFC_X_CATCH_PROBE") == "0";

    /// <summary>The coast a probe's burn seed lights after, s: at the sink the craft has, the flip held and the burn braking from the speed it has to the plan's end.</summary>
    private static double CatchProbeCoast(double[] x, double endZ, double burnS)
    {
        double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        double sink = Math.Max(-x[5], 1.0);
        return Math.Max((x[2] - endZ - sink * BellyflopFlipSeedS - 0.5 * speed * (burnS - BellyflopFlipSeedS)) / sink, 0.5);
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
        if (CatchProbeOff || _s.Catch == null || !_s.SixDofCoastPending || _s.Converging || plan == null || !plan.HasCoast
            || plan.IgnitionTime - now < CatchProbeMinCoastS || _s.Worker == null)
        {
            _s.SixDofCatchProbePending = false;
            return false;
        }
        if (!_s.Worker.IsIdle || NodeRebuildRunning)
            return false;
        _s.SixDofCatchProbePending = false;

        int nodes = _s.Guidance.Nodes;
        var seeds = new RebuildRequest[CatchProbeBurnsS.Length];
        var coasts = new double[CatchProbeBurnsS.Length];
        for (int i = 0; i < seeds.Length; i++)
        {
            seeds[i] = PrepareRebuild(vehicle, parent, siteCci, x, now, nodes, CatchProbeBurnsS[i]);
            if (seeds[i] == null)
                return false;
            coasts[i] = CatchProbeCoast(x, seeds[i].Xf[2], CatchProbeBurnsS[i]);
        }
        double leadS = Ksa6DofSetup.LateralTorqueLead(vehicle);
        double incumbentEnd = plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM];
        var notes = new string[seeds.Length];
        bool dispatched = _s.Worker.TryDispatchProbe((from, x0, t) =>
        {
            Ksa6DofGuidance best = null;
            double bestEnd = incumbentEnd + CatchProbeGainKg;
            for (int i = 0; i < seeds.Length; i++)
            {
                RebuildRequest req = seeds[i];
                var g = new Ksa6DofGuidance(req.Cfg, req.Dyn, leadS) { FixedTime = false, Inputs = req.Inputs };
                bool ok;
                try
                {
                    ok = g.ProbeCold(x0, req.Xf, CatchProbeBurnsS[i], coasts[i], t, CatchProbeColdIterations, CatchProbeRefineIterations);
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
                // allows is not a better one (offline, the 8 s seed's plans from two of the three hand-overs came in 0.4-2 m/s over it near the end).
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
                $"CATCH PROBE at {x[2]:F0} m: cold solves from burns of {string.Join(", ", CatchProbeBurnsS)} s on the worker, against the plan flown (burn {plan.Sigma:F1} s, lit in {plan.IgnitionTime - now:F1} s)"));
        }
        return dispatched;
    }

    /// <summary>The probe landed: its plan flown from now on when it found one for the guidance still flying (the ignition anchors re-armed on it), dropped otherwise.</summary>
    private static void FinishCatchProbe(Vehicle vehicle, Ksa6DofSolveResult result, double[] x, double now)
    {
        string notes = _s.CatchProbeNotes != null ? string.Join("; ", Array.FindAll(_s.CatchProbeNotes, n => n != null)) : "";
        _s.CatchProbeNotes = null;
        Ksa6DofGuidance next = result.Produced;
        if (!_s.Active || _s.Converging || result.Faulted || next?.Published == null || !ReferenceEquals(result.Source, _s.Guidance))
        {
            next?.Dispose();
            SixDofLog.Event(_s, now, "CATCH PROBE: the plan flown kept" + (result.Faulted ? " (the probe faulted: " + result.Error + ")" : "") + (notes.Length > 0 ? " - " + notes : ""));
            return;
        }
        Ksa6DofPlan was = _s.Guidance.Published;
        Ksa6DofPlan plan = next.Published;
        // NO LATER IGNITION and NO LATER TOUCHDOWN anchored on the plan kept: the probe's purpose is a later ignition than the one the plan flown promised.
        next.ArmIgnitionCap(plan.HasCoast ? plan.IgnitionTime : double.NaN, plan.SolveTime + plan.Duration);
        Ksa6DofGuidance previous = _s.Guidance;
        _s.Guidance = next;
        _s.LastReplan = now;
        _s.RefusalRun = 0;
        if (_s.Worker == null || _s.Worker.IsIdle)
            previous?.Dispose();
        string text = FormattableString.Invariant(
            $"CATCH PROBE at {x[2]:F0} m: flying a plan lit {plan.IgnitionTime - now:F1} s from now with a {plan.Sigma:F1} s burn, {plan.X[(plan.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] - (was != null ? was.X[(was.Nodes - 1) * Dynamics6Dof.NX + Dynamics6Dof.IM] : 0.0):+0;-0} kg against the one it replaces (lit {(was != null ? was.IgnitionTime - now : double.NaN):F1} s from now, {(was?.Sigma ?? double.NaN):F1} s burn), whole-plan defect {next.ProbeWholeDefect:F2}x");
        SixDofLog.Event(_s, now, text + (notes.Length > 0 ? " - " + notes : ""));
        SixDofLog.PlanSnapshot(_s, now, plan);
        GuidanceLog.Info(vehicle, "Touchdown guidance: " + text.ToLowerInvariant() + ".");
    }
}
