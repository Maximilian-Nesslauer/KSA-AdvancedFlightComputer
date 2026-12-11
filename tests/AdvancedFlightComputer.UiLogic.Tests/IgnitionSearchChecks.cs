using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

// THE FEASIBILITY-FIRST IGNITION's pure parts (IgnitionSearch: the bracket, the judge, the integrated phantom; IgnitionSearchRules: when a search is due, how long it
// may take and how early a candidate may light, what a landed answer does, when a catch's plan is committed). The candidates' solves are the flight's and the
// replay's (--ignition-alt); here a coast is physical when a rule of the check's says so.
internal static partial class Program
{
    private static void IgnitionSearchChecks()
    {
        // ---------------------------------------------------------------- the bracket
        static Func<double, IgnitionSearch.Candidate> Upto(double latest, List<double> asked)
            => c =>
            {
                asked.Add(c);
                return new IgnitionSearch.Candidate { Coast = c, Solved = true, Why = c <= latest ? "" : "too late" };
            };
        var o = new IgnitionSearch.Options();
        var asked = new List<double>();
        IgnitionSearch.Result up = IgnitionSearch.Run(5.0, Upto(7.3, asked), o);
        Check("ffi: physical where it starts, it steps up until a coast is not, then halves to the tolerance",
            up.Found && up.Coast <= 7.3 && 7.3 - up.Coast <= o.ToleranceS && asked[0] == 5.0 && asked[1] == 6.0 && asked[2] == 7.0 && asked[3] == 9.0,
            FormattableString.Invariant($"found {up.Coast:F3}, asked {string.Join(" ", asked)}"));
        Check("ffi: each coast is tested once", asked.Distinct().Count() == asked.Count && up.Tests == asked.Count);
        asked.Clear();
        IgnitionSearch.Result down = IgnitionSearch.Run(10.0, Upto(7.3, asked), o);
        Check("ffi: not physical where it starts, it steps down until one is (9, 8, 6), then halves",
            down.Found && down.Coast <= 7.3 && 7.3 - down.Coast <= o.ToleranceS && asked[1] == 9.0 && asked[2] == 8.0 && asked[3] == 6.0,
            FormattableString.Invariant($"found {down.Coast:F3}, asked {string.Join(" ", asked)}"));
        asked.Clear();
        IgnitionSearch.Result floor = IgnitionSearch.Run(10.0, Upto(2.0, asked), o with { MinCoastS = 3.0 });
        Check("ffi: no candidate lights sooner than the earliest a candidate may, and none physical there is none found",
            !floor.Found && double.IsNaN(floor.Coast) && asked.All(c => c >= 3.0) && asked.Contains(3.0));
        asked.Clear();
        IgnitionSearch.Result top = IgnitionSearch.Run(5.0, Upto(100.0, asked), o with { MaxCoastS = 8.0 });
        Check("ffi: up to the latest a candidate may, and no further", top.Found && top.Coast == 8.0 && asked.Max() == 8.0);
        asked.Clear();
        IgnitionSearch.Result allUp = IgnitionSearch.Run(5.0, Upto(100.0, asked), o);
        Check("ffi: every step up physical: the last step's coast (the steps bound a search)", allUp.Found && allUp.Coast == 13.0 && asked.Count == 5);
        asked.Clear();
        int calls = 0;
        IgnitionSearch.Result late = IgnitionSearch.Run(5.0, Upto(7.3, asked), o, () => ++calls > 1);
        Check("ffi: out of time, it stops with what it has (the first test always runs)", late.OutOfTime && late.Found && late.Coast == 6.0 && asked.Count == 2);
        asked.Clear();
        IgnitionSearch.Result never = IgnitionSearch.Run(5.0, c => { asked.Add(c); return new IgnitionSearch.Candidate { Coast = c, Solved = false, Why = "gate 3x" }; }, o);
        Check("ffi: nothing solves: none found, down to the floor", !never.Found && asked.Min() == 0.0 && never.Best == null);
        // LATER TOO (2026-11-30): nothing physical at the start or under it (the warm seeds infeasible), physical only from 7.5 s on when seeded cold: the steps up
        // are tried cold, and the search goes on up from the first physical one and halves.
        asked.Clear();
        var askedCold = new List<double>();
        IgnitionSearch.Result later = IgnitionSearch.Run(5.0,
            c => { asked.Add(c); return new IgnitionSearch.Candidate { Coast = c, Solved = c >= 7.5, Why = c >= 7.5 && c <= 10.2 ? "" : c < 7.5 ? "no plan: PrimalInfeasible" : "too late" }; },
            o with { MinCoastS = 3.0 }, null,
            c => { askedCold.Add(c); return new IgnitionSearch.Candidate { Coast = c, Solved = c >= 7.5, Why = c >= 7.5 ? "" : "no plan: PrimalInfeasible" }; });
        Check("ffi: none physical at the start or under it: later coasts are tried cold, and the latest physical is found from the first",
            later.Found && later.Coast <= 10.2 && 10.2 - later.Coast <= o.ToleranceS && askedCold.SequenceEqual(new[] { 6.0, 7.0, 9.0 }) && asked.Min() == 3.0,
            FormattableString.Invariant($"found {later.Coast:F3}, warm {string.Join(" ", asked)}, cold {string.Join(" ", askedCold)}"));
        int laterCalls = 0;
        IgnitionSearch.Result laterOut = IgnitionSearch.Run(5.0, c => new IgnitionSearch.Candidate { Coast = c, Solved = false, Why = "no plan" }, o, () => ++laterCalls > 3,
            c => { askedCold.Add(c); return new IgnitionSearch.Candidate { Coast = c, Solved = true }; });
        Check("ffi: the later tries keep to the search's time", laterOut.OutOfTime && laterOut.Tests == 4, $"{laterOut.Tests}");
        Check("ffi: the result's text names the candidates", up.Text().Contains("PHYSICAL") || up.Text().Contains("too late"));

        // ---------------------------------------------------------------- the judge
        var values = new CatchCorridorValues
        {
            Funnel = new FunnelWall(3.0, 0.02, 0.0, 40.0, 300.0),
            Envelope = new ApproachEnvelope(0.0, 1.0),
            MassFloorKg = 86_400.0,
        };
        IgnitionSearch.Limits lim = IgnitionSearch.Limits.For(values, 1.0, 1.0);
        Check("ffi: limits from the catcher's numbers: the envelope's end speed for the phantom and the end, the funnel's radius for the end, the mass floor",
            lim.PhantomVelMs == 1.0 && lim.EndSpeedMs == 1.0 && lim.EndPosM == 3.0 && lim.MassFloorKg == 86_400.0);
        IgnitionSearch.Limits fallback = IgnitionSearch.Limits.For(null, 1.0, 1.0);
        Check("ffi: without a corridor, the fallbacks (the gate's own tolerances) and no mass floor",
            fallback.PhantomVelMs == 1.0 && fallback.EndPosM == 1.0 && fallback.MassFloorKg == 0.0);
        var good = new IgnitionSearch.Candidate
        {
            Coast = 12.0, Solved = true, Gate = 0.4, Whole = 0.8, Phantom = new IgnitionSearch.Phantom(4.0, 0.6, -3.0, -0.5), Excess = CatchExcess.None,
            EndMassKg = 90_000.0, MassFloorKg = 86_400.0, EndMissM = 0.2, EndSpeedMissMs = 0.1, Burn = 12.0, IgnitionHeightM = 210.0,
        };
        Check("ffi: a plan through every test is physical", IgnitionSearch.Judge(good, lim) == "");
        Check("ffi: over the gate", IgnitionSearch.Judge(good with { Gate = 1.2 }, lim).StartsWith("gate"));
        Check("ffi: an interval over the gate anywhere (no far slack)", IgnitionSearch.Judge(good with { Whole = 1.3 }, lim).Contains("interval"));
        Check("ffi: the integrated phantom velocity over the end speed the catcher takes (the q3d1 plans: 2.8-5.4 m/s)",
            IgnitionSearch.Judge(good with { Phantom = new IgnitionSearch.Phantom(60.0, 4.1, -60.0, -4.1) }, lim).StartsWith("phantom"));
        Check("ffi: the phantom's position alone is not judged (velocity is the test)",
            IgnitionSearch.Judge(good with { Phantom = new IgnitionSearch.Phantom(20.0, 0.9, -20.0, -0.9) }, lim) == "");
        Check("ffi: outside the corridor", IgnitionSearch.Judge(good with { Excess = new CatchExcess(0.4, "FUNNEL", 12, 0.3, 0, 0, 0, 0) }, lim).StartsWith("outside"));
        Check("ffi: under the mass floor", IgnitionSearch.Judge(good with { EndMassKg = 86_000.0 }, lim).Contains("mass floor"));
        Check("ffi: not at the catch: ending off its place or its speed (q3d1: 10 m short at 14 m/s)",
            IgnitionSearch.Judge(good with { EndMissM = 10.0, EndSpeedMissMs = 14.0 }, lim).StartsWith("ends")
            && IgnitionSearch.Judge(good with { EndSpeedMissMs = 1.5 }, lim).StartsWith("ends"));
        Check("ffi: an unsolved candidate keeps its own reason", IgnitionSearch.Judge(new IgnitionSearch.Candidate { Coast = 3.0, Why = "gate 2x" }, lim) == "gate 2x");

        // The integrated phantom: a velocity defect carried to the end of the plan.
        var defects = new double[3 * 14];
        defects[0 * 14 + 5] = -0.5;   // interval 0 takes 0.5 m/s down from virtual control
        defects[2 * 14 + 2] = 0.25;   // interval 2 jumps 0.25 m up
        IgnitionSearch.Phantom ph = IgnitionSearch.PhantomOf(defects, 4, k => 2.0 * k);
        Check("ffi: the phantom's velocity sums the intervals' and its position carries each to the end (-0.5 m/s 4 s from the end: -2 m, +0.25 m)",
            Math.Abs(ph.Vz + 0.5) < 1e-12 && Math.Abs(ph.Z - (-2.0 + 0.25)) < 1e-12 && Math.Abs(ph.VelMs - 0.5) < 1e-12);
        Check("ffi: an unusable defect array is unknown", double.IsNaN(IgnitionSearch.PhantomOf(new double[3], 4, k => k).VelMs));

        // ---------------------------------------------------------------- the rules
        const double lockS = 1.0;
        double expected = IgnitionSearchRules.ExpectedWallS(20.0, 5.0);
        Check("ffi rules: a search is expected to take its tests at the measured iteration (20 ms x 8 x 5 = 0.8 s), and may take twice that",
            Math.Abs(expected - 0.8) < 1e-12 && Math.Abs(IgnitionSearchRules.WallBudgetS(expected, 1.0) - 1.6) < 1e-12);
        Check("ffi rules: however slow the solves or fast the game, a search ends in time for its answer to be put in", new[] { 0.5, 1.0, 4.0 }.All(sim =>
            IgnitionSearchRules.WallBudgetS(10.0, sim) * sim is var took && took < IgnitionSearchRules.HandoverPlanAgeS && took > 2.0));
        Check("ffi rules: the earliest candidate is the budget at the game's speed and one lock (1.6 s at 2x and 1 s: 4.2 s)",
            Math.Abs(IgnitionSearchRules.MinCandidateCoastS(1.6, 2.0, lockS) - 4.2) < 1e-12);
        Check("ffi rules: a measured average starts at its first sample and moves by the weight",
            IgnitionSearchRules.Average(double.NaN, 10.0) == 10.0 && Math.Abs(IgnitionSearchRules.Average(10.0, 20.0) - 13.0) < 1e-12
            && IgnitionSearchRules.Average(10.0, double.NaN) == 10.0);
        IgnitionSearchRules.Skip Due(bool on = true, bool applicable = true, bool running = false, double now = 100.0, double last = 99.0, bool dueNow = false,
                                     double coast = 15.0, double min = 3.0)
            => IgnitionSearchRules.Due(on, applicable, running, now, last, dueNow, coast, min, 1.0);
        Check("ffi rules: due a second after the last", Due() == IgnitionSearchRules.Skip.None && Due(last: 99.5) == IgnitionSearchRules.Skip.NotDue);
        Check("ffi rules: the first search, and one due at once (the hand-over), whatever the period",
            Due(last: double.NaN) == IgnitionSearchRules.Skip.None && Due(last: 99.9, dueNow: true) == IgnitionSearchRules.Skip.None);
        Check("ffi rules: never two at once, nor with FFI off, nor for anything but a catch in its coast",
            Due(running: true, dueNow: true) == IgnitionSearchRules.Skip.Running && Due(on: false) == IgnitionSearchRules.Skip.Off
            && Due(applicable: false) == IgnitionSearchRules.Skip.NotApplicable);
        Check("ffi rules: not once the coast left is under the earliest candidate", Due(coast: 2.9) == IgnitionSearchRules.Skip.CoastTooShort
            && Due(coast: double.NaN) == IgnitionSearchRules.Skip.CoastTooShort);
        // Asked a second ago, of the plan still flown, under its ceiling, its own lock not engaged, unless a case says otherwise.
        (IgnitionSearchRules.Action Action, string Why) Answer(double found, double planAt, double asked = 99.0, bool samePlan = true, bool underCeiling = true, bool engaged = false)
            => IgnitionSearchRules.Answer(found, asked, 100.0, planAt, lockS, samePlan, underCeiling, engaged);
        (IgnitionSearchRules.Action a, _) = Answer(double.NaN, 112.0);
        Check("ffi rules: none found keeps the lock in force", a == IgnitionSearchRules.Action.Keep);
        (a, _) = Answer(100.8, 112.0);
        Check("ffi rules: an answer that lights inside the lock by the time it lands is not put in", a == IgnitionSearchRules.Action.Keep);
        (a, _) = Answer(115.0, 112.0, engaged: true);
        Check("ffi rules: nor once the plan flown's own lock has the ignition", a == IgnitionSearchRules.Action.Keep);
        (a, _) = Answer(115.0, 112.0);
        Check("ffi rules: an ignition 3 s from the plan flown's: locked, and the search's plan put in", a == IgnitionSearchRules.Action.LockAndAdopt);
        (a, string within) = Answer(112.2, 112.0);
        Check("ffi rules: within the search's resolution of the plan flown's: still put in (the search's plan is physical over all of it), and said",
            a == IgnitionSearchRules.Action.LockAndAdopt && within.Contains("resolution"));
        (a, _) = Answer(112.2, double.NaN);
        Check("ffi rules: a plan flown with no ignition takes the search's", a == IgnitionSearchRules.Action.LockAndAdopt);
        // REFUSED WHOLE (2026-12-10 23:55): neither the plan nor the ignition goes in, whatever the ignition.
        (a, string stale) = Answer(115.0, 112.0, samePlan: false);
        Check("ffi rules: an answer asked before a restart is refused, its ignition too", a == IgnitionSearchRules.Action.Keep && stale.Contains("restart"));
        (a, string over) = Answer(115.0, 112.0, underCeiling: false);
        Check("ffi rules: a plan over its guidance's thrust ceiling is refused, its ignition too", a == IgnitionSearchRules.Action.Keep && over.Contains("ceiling"));
        (a, string old) = Answer(115.0, 112.0, asked: 100.0 - IgnitionSearchRules.HandoverPlanAgeS - 0.1);
        Check("ffi rules: an answer older than the hand-over takes a plan is refused; at that age it goes in", a == IgnitionSearchRules.Action.Keep && old.Contains("old")
            && Answer(115.0, 112.0, asked: 100.0 - IgnitionSearchRules.HandoverPlanAgeS).Action == IgnitionSearchRules.Action.LockAndAdopt);
        Check("ffi rules: committed while a search's ignition is locked, not before, nor once a standby restart has dropped it",
            IgnitionSearchRules.Committed(112.0) && !IgnitionSearchRules.Committed(double.NaN));
        Check("ffi rules: the ceilings' log line says when the two differ", !IgnitionSearchRules.CeilingsText(0.70, 0.70, 0.17).Contains("NOT THE SAME")
            && IgnitionSearchRules.CeilingsText(0.70, 0.83, 0.17) is var two && two.Contains("0.700") && two.Contains("0.830") && two.Contains("NOT THE SAME"));
        foreach (string fault in CatchWiring.Faults())
            Check("the catch's rules are the ones the mode calls: " + fault, false);
        Check("the catch's rules are the ones the mode calls", CatchWiring.Faults().Count == 0);
        Check("ffi rules: the hand-over's hold says the search", IgnitionSearchRules.UncommittedText(3, "no physical ignition").Contains("NOT FOUND BY THE SEARCH")
            && IgnitionSearchRules.UncommittedText(0, "").Contains("0 SEARCHES"));

        // THE HAND-OVER ON A COMMITTED IGNITION (CatchApproachRules.HandoverDue, as Bellyflop asks it with FFI on): no ignition rule before a search has found one.
        (double dueUncommitted, _) = CatchApproachRules.HandoverDue(100.0, 104.0, 5.0, 140.0, 12.0, double.PositiveInfinity, true, false, 10.0,
            IgnitionSearchRules.Committed(double.NaN));
        (double dueCommitted, HandoverReason why) = CatchApproachRules.HandoverDue(100.0, 104.0, 5.0, 140.0, 12.0, double.PositiveInfinity, true, false, 10.0,
            IgnitionSearchRules.Committed(104.0));
        Check("ffi rules: uncommitted, only bellyflop's ground less the lead hands over; committed, the ignition less the lead",
            dueUncommitted == 128.0 && dueCommitted == 99.0 && why == HandoverReason.Ignition);

        // ONE CEILING FOR A PLAN AND ITS SEARCH (2026-12-10 23:55): a search's problem is built on the ceiling of the guidance its plan is for, whatever braking it read.
        Check("a search is built on its guidance's ceiling, not on one sized off the last plan", CatchThrustReserve.BuildCeiling(0.17, false, 0.70) == 0.70
            && CatchThrustReserve.BuildCeiling(0.45, false, 0.70) == 0.70);
        Check("a guidance's own ceiling is the reserve's, as before", CatchThrustReserve.BuildCeiling(0.17, false) == CatchThrustReserve.Ceiling(0.17, false)
            && CatchThrustReserve.BuildCeiling(double.NaN, false) == CatchThrustReserve.Ceiling(double.NaN, false)
            && CatchThrustReserve.BuildCeiling(0.17, true) == CatchThrustReserve.LitShare);
        double[] burnU = [0, 0, 9e9, 0, 0, 0.70 * 2.4e6, 0, 0, 0.83 * 2.4e6];
        Check("a plan over the guidance's ceiling in its burn is not held; the coast's nodes are not read", !CatchThrustReserve.Holds(burnU, 3, 1, 2.4e6, 0.70)
            && CatchThrustReserve.Holds(burnU, 3, 1, 2.4e6, 0.83) && Math.Abs(CatchThrustReserve.PeakShare(burnU, 3, 1, 2.4e6) - 0.83) < 1e-12);
        Check("a plan on the ceiling within the solve's tolerance is", CatchThrustReserve.Holds(burnU, 3, 1, 2.4e6, 0.825)
            && !CatchThrustReserve.Holds(burnU, 3, 1, 2.4e6, 0.83 - 0.02));

        // THE THRUST RESERVE (CatchThrustReserve, IgnitionSearch.Judge): sized on the 11:27 catch, met with no slack, and the earliest workable kept when none meets it.
        double r1127 = CatchThrustReserve.Share(23.5, 9.81, 37.0);
        Check("reserve: on the 11:27 numbers (2.4 g, 37 m/s where the final braking starts, a 1.5 s lag) about 0.31 of the thrust",
            r1127 > 0.30 && r1127 < 0.32, FormattableString.Invariant($"{r1127:F3}"));
        Check("reserve: more at a slower braking start, within its bounds, the default without a plan",
            CatchThrustReserve.Share(23.5, 9.81, 20.0) > r1127 && CatchThrustReserve.Share(23.5, 9.81, 5.0) == CatchThrustReserve.MaxShare
            && CatchThrustReserve.Share(23.5, 9.81, 500.0) == CatchThrustReserve.MinShare && CatchThrustReserve.Share(23.5, 9.81, double.NaN) == CatchThrustReserve.DefaultShare);
        Check("reserve: shapes the ignition only - 1 - r before ignition, 0.90 once lit (10 % feedback headroom), never lower than before",
            Math.Abs(CatchThrustReserve.Ceiling(0.31, false) - 0.69) < 1e-12 && CatchThrustReserve.Ceiling(0.31, true) == 0.90
            && CatchThrustReserve.Ceiling(CatchThrustReserve.MinShare, true) >= CatchThrustReserve.Ceiling(CatchThrustReserve.MinShare, false));
        // THE TORQUE LIMIT (CatchTurnAuthority): a catch's plan uses at most 0.6 of the torque, a lower share kept; no turn-rate cap of its own.
        Check("turn authority: the landing's 0.8 torque share cut to 0.6, a lower one kept, a non-finite one gets 0.6",
            CatchTurnAuthority.PlanTorqueShare(0.8) == 0.6 && CatchTurnAuthority.PlanTorqueShare(0.5) == 0.5
            && CatchTurnAuthority.PlanTorqueShare(double.NaN) == 0.6);
        var limitsR = new IgnitionSearch.Limits(1.0, 2.0, 1.0, 0.0);
        var goodR = new IgnitionSearch.Candidate { Coast = 3.0, Solved = true, Gate = 0.5, Whole = 0.5, Phantom = new IgnitionSearch.Phantom(0.1, 0.1, 0.0, 0.0), EndMissM = 0.1, EndSpeedMissMs = 0.1 };
        Check("reserve: a plan at its bound is physical, one using the reserve is only workable",
            IgnitionSearch.Judge(goodR with { ReserveOver = 0.0 }, limitsR) == ""
            && (goodR with { ReserveOver = 0.08, Why = IgnitionSearch.Judge(goodR with { ReserveOver = 0.08 }, limitsR) }) is { Physical: false, Workable: true });
        Check("keep-outs: the hull inside a box is not physical, nor workable",
            (goodR with { Excess = CatchExcess.None with { KeepOutInsideM = 2.0, KeepOutInsideBox = "tower" } } is var ko && (ko with { Why = IgnitionSearch.Judge(ko, limitsR) }) is { Physical: false, Workable: false }));
        IgnitionSearch.Result fallbackR = IgnitionSearch.Run(5.0, c => goodR with { Coast = c, ReserveOver = 0.1, Why = IgnitionSearch.Judge(goodR with { ReserveOver = 0.1 }, limitsR) },
            new IgnitionSearch.Options { MinCoastS = 1.0 });
        Check("reserve: none meets it, the search keeps the EARLIEST workable ignition, not the latest",
            fallbackR.Found && !fallbackR.ReserveMet && fallbackR.Coast == fallbackR.Tried.Min(c => c.Coast) && fallbackR.Best?.Coast == fallbackR.Coast,
            FormattableString.Invariant($"{fallbackR.Coast:F2} of {string.Join(" ", fallbackR.Tried.Select(c => c.Coast))}"));
        // NO LATER IGNITION (IgnitionSearchRules.CoastGrowthCapS, 2026-12-06 review B2): off only where the search replaces it, a catch aim's coast with FFI on. A
        // wave-off's legs keep the structure's boxes (a corridor) but no aim, so no search: the cap stays.
        Check("no later ignition: off for a catch the search runs for",
            IgnitionSearchRules.CoastGrowthCapS(on: true, catchLayout: true, searchRuns: true) < 0.0);
        Check("no later ignition: kept on a wave-off's legs (the boxes' corridor, no aim, no search)",
            IgnitionSearchRules.CoastGrowthCapS(on: true, catchLayout: true, searchRuns: false) == IgnitionSearchRules.NoLaterIgnitionS);
        Check("no later ignition: kept with FFI off, and on a ground landing",
            IgnitionSearchRules.CoastGrowthCapS(on: false, catchLayout: true, searchRuns: true) == 0.2
            && IgnitionSearchRules.CoastGrowthCapS(on: true, catchLayout: false, searchRuns: false) == 0.2
            && IgnitionSearchRules.CoastGrowthCapS(on: true, catchLayout: false, searchRuns: true) == 0.2);
    }
}
