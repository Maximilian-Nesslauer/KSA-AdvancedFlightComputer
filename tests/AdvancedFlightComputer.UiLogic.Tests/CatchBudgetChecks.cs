using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

// THE WAVE-OFF'S BUDGET (GuidanceModeGuards.CatchWaveOffBudgetS and the rules on it), replayed on harness run r4 (2026-11-29, bellyflop_catch_high, profiles 3-5).
// The states are the run's logged ones (sim time, height over the catch point, distance off the axis, sink); the propellant is from the 6-DOF cycle log's mass (p4:
// 93.14 t at the wave-off, dry about 84.9 t from the burn-out at 301 s at 330 kg/s); the least climb height, the divert's propellant and the floor's flow are estimates
// of what BeginWaveOff sized (the climb unaffordable at 276.3 s: least height above 35 m), named below.
internal static partial class Program
{
    private static void CatchBudgetChecks()
    {
        const double g = 9.81, floorFlow = 330.0, climbKgPerM = floorFlow / 3.0, divertKg = 2360.0, leastM = 45.0, gate = GuidanceModeGuards.CatchStallOffAxisM;
        const double solveS = 6.0;
        double lateral = GuidanceModeGuards.CatchLateralAccelMs2(0.4 * 2.25e6, 93500.0, g, 5.0);

        // THE PIECES.
        Check("budget: nothing spare is no time", GuidanceModeGuards.CatchWaveOffBudgetS(1000.0, 0.0, 0.0, 0.0, 1000.0 / 1.2, 100.0) == 0.0);
        Check("budget: the climb to the least height and the divert with 20 % come off the propellant, over the flow that holds the craft",
            Math.Abs(GuidanceModeGuards.CatchWaveOffBudgetS(10000.0, -10.0, 40.0, 100.0, 1000.0, 200.0) - (10000.0 - 5000.0 - 1200.0) / 200.0) < 1e-9);
        Check("budget: above the least height the climb costs nothing", Math.Abs(GuidanceModeGuards.CatchWaveOffBudgetS(10000.0, 60.0, 40.0, 100.0, 1000.0, 200.0) - 8800.0 / 200.0) < 1e-9);
        Check("budget: the way back is from rest to rest, 2 sqrt(d / a)", Math.Abs(GuidanceModeGuards.CatchBackToAxisS(4.0, 1.0) - 4.0) < 1e-12
            && double.IsPositiveInfinity(GuidanceModeGuards.CatchBackToAxisS(4.0, 0.0)));
        Check("budget: the lateral acceleration counts at least the weight, at the tilt", Math.Abs(GuidanceModeGuards.CatchLateralAccelMs2(0.5 * 9.81 * 1000.0, 1000.0, 9.81, 30.0) - 9.81 * 0.5) < 1e-9);
        Check("budget: a re-solve is paid for only past the solve and the way back", GuidanceModeGuards.CatchReSolveAffordable(12.0, 6.0, 5.0)
            && !GuidanceModeGuards.CatchReSolveAffordable(11.0, 6.0, 5.0) && !GuidanceModeGuards.CatchReSolveAffordable(double.NaN, 0.0, 0.0));
        Check("budget: a try waves off once the budget is down to the way back", GuidanceModeGuards.CatchWaveOffDue(4.9, 5.0) && !GuidanceModeGuards.CatchWaveOffDue(5.1, 5.0)
            && GuidanceModeGuards.CatchWaveOffDue(double.NaN, 1.0));
        Check("budget: a miss is predicted from the distance, how fast it opens and the authority over the time left",
            GuidanceModeGuards.CatchPinsMissPredicted(3.5, 0.8, 2.2, 0.855, gate) && !GuidanceModeGuards.CatchPinsMissPredicted(1.2, -0.5, 1.0, 0.855, gate)
            && !GuidanceModeGuards.CatchPinsMissPredicted(2.5, -0.1, 5.8, 0.855, gate));
        Check("budget: steady pins with time left are credited the turn-round (phys4f: 1.18 m off, 0.00 m/s, 3.6 s left, 11.6 m over the rails)",
            !GuidanceModeGuards.CatchPinsMissPredicted(1.18, 0.0, 3.6, 0.855, gate));
        // THE LIVE PLAN'S LAST LINE (CatchLivePlanWaveOffDue): outside the gate, not closing in time, the budget down to the way back.
        Check("budget: a live plan waves off once the budget is down to the way back with the pins outside the gate and not closing",
            GuidanceModeGuards.CatchLivePlanWaveOffDue(3.0, 3.3, 2.3, 0.0, 11.9, gate));
        Check("budget: not while the pins close onto the gate within the plan's time left",
            !GuidanceModeGuards.CatchLivePlanWaveOffDue(3.0, 5.0, 5.3, -0.75, 20.0, gate)
            && GuidanceModeGuards.CatchLivePlanWaveOffDue(3.0, 5.0, 5.3, -0.1, 20.0, gate));
        Check("budget: not with the pins inside the gate, nor with budget past the way back",
            !GuidanceModeGuards.CatchLivePlanWaveOffDue(0.0, 1.0, 0.5, 0.5, 2.0, gate) && !GuidanceModeGuards.CatchLivePlanWaveOffDue(8.0, 3.3, 2.3, 0.0, 11.9, gate));

        // R4 P4: the pins drifted off the arms near the plan's end; the re-solve hung the ship at the floor and the wave-off found no propellant for its climb.
        double PropP4(double t) => 93140.0 - 84890.0 + floorFlow * (276.34 - t);
        double BudgetP4(double t, double comAbove) => GuidanceModeGuards.CatchWaveOffBudgetS(PropP4(t), comAbove, leastM, climbKgPerM, divertKg, floorFlow);
        // At 276.34 s, 14 m under the catch: the climb no longer paid for (what the run found).
        Check("r4 p4: at the late wave-off (276.3 s) the climb was no longer paid for", BudgetP4(276.34, -14.5) < 0.0,
            FormattableString.Invariant($"budget {BudgetP4(276.34, -14.5):F1} s"));
        // At the plan's end (273.8 s, 5.28 m off): no re-solve paid for, so it waves off at once instead of hovering at the floor.
        double backEnd = GuidanceModeGuards.CatchBackToAxisS(5.28, lateral);
        Check("r4 p4: at the plan's end the re-solve to the axis is not paid for", !GuidanceModeGuards.CatchReSolveAffordable(BudgetP4(273.81, -15.0), solveS, backEnd),
            FormattableString.Invariant($"budget {BudgetP4(273.81, -15.0):F1} s, back {backEnd:F1} s"));
        // At 271.6 s, 3.53 m off and opening at about 0.8 m/s with 2.2 s of plan left: the miss is predicted, no re-solve is paid for, and the climb still is.
        double back271 = GuidanceModeGuards.CatchBackToAxisS(3.53, lateral);
        Check("r4 p4: at 271.6 s the miss is predicted", GuidanceModeGuards.CatchPinsMissPredicted(3.53, 0.8, 2.2, lateral, gate));
        Check("r4 p4: at 271.6 s no re-solve is paid for", !GuidanceModeGuards.CatchReSolveAffordable(BudgetP4(271.62, -13.5), solveS, back271));
        Check("r4 p4: at 271.6 s the wave-off's climb is still paid for", BudgetP4(271.62, -13.5) > 0.0, FormattableString.Invariant($"budget {BudgetP4(271.62, -13.5):F1} s"));
        // Earlier, at 268 s (about 2.5 m off, opening 0.6 m/s, 5.8 s left), the plan still had the authority: nothing to do yet.
        Check("r4 p4: at 268 s the plan can still bring the pins in", !GuidanceModeGuards.CatchPinsMissPredicted(2.5, 0.6, 5.8, lateral, gate));

        // R4 P5: no plan in the burn from 241.6 s (re-solves refused, then a cold restart that accepted no step), down to the catch height 38 m off the axis.
        double propP5(double t) => 19797.2 - 304.21 * (t - 239.74);
        double BudgetP5(double t, double comAbove) => GuidanceModeGuards.CatchWaveOffBudgetS(propP5(t), comAbove, leastM, climbKgPerM, divertKg, floorFlow);
        bool P5(double t, double comAbove, double off, double sink) => GuidanceModeGuards.CatchNoPlanWaveOff(BudgetP5(t, comAbove),
            GuidanceModeGuards.CatchBackToAxisS(off, lateral), t - 241.63, solveS, comAbove, sink);
        Check("r4 p5: at 241.6 s, 4.3 m off with 12 s to the catch height, it goes on solving", !P5(241.63, 264.7, 4.3, 43.67));
        Check("r4 p5: at 243.2 s, 19.9 m off, still time to get back", !P5(243.16, 201.2, 19.9, 39.51));
        Check("r4 p5: at 243.7 s, 25.1 m off with 9.4 s to the catch height, it waves off (181 m up, the climb paid for)", P5(243.67, 181.3, 25.1, 38.41)
            && BudgetP5(243.67, 181.3) > 0.0);
        Check("r4 p5: the solve's allowance runs out at 247.6 s whatever else", P5(247.7, 50.0, 0.0, 30.0));
        // Had it got there, the plan lost at the catch height (250.5 s, pins 38.4 m off) is solved again, never hovered down: paid for then (about 23 s spare against
        // 6 s to solve and 13 s back), and no longer after 4 s more at the hover (the budget falls a second a second at the flow that holds the craft).
        double back38 = GuidanceModeGuards.CatchBackToAxisS(38.4, lateral);
        Check("r4 p5: the lost plan at the catch height is solved again while that is paid for", GuidanceModeGuards.CatchReSolveAffordable(BudgetP5(250.51, -10.8), solveS, back38),
            FormattableString.Invariant($"budget {BudgetP5(250.51, -10.8):F1} s, back {back38:F1} s"));
        double hovered = GuidanceModeGuards.CatchWaveOffBudgetS(propP5(250.51) - 4.0 * floorFlow, -10.8, leastM, climbKgPerM, divertKg, floorFlow);
        Check("r4 p5: and not once 4 s at the hover have spent it", !GuidanceModeGuards.CatchReSolveAffordable(hovered, solveS, back38),
            FormattableString.Invariant($"budget {hovered:F1} s"));

        // R4 P3 (caught): a short spell with no plan at 242.7-243.7 s, the centre of mass 1-4.6 m off: it went on solving, and must still.
        double propP3(double t) => 19845.3 - 304.21 * (t - 241.20);
        foreach ((double t, double comAbove, double off, double sink) in new[] { (242.65, 239.3, 1.9, 44.19), (243.16, 216.9, 1.0, 43.36), (243.67, 195.1, 4.6, 42.35) })
            Check(FormattableString.Invariant($"r4 p3 (caught): at {t:F2} s with no plan, {off:F1} m off, it goes on solving"),
                !GuidanceModeGuards.CatchNoPlanWaveOff(GuidanceModeGuards.CatchWaveOffBudgetS(propP3(t), comAbove, leastM, climbKgPerM, divertKg, floorFlow),
                    GuidanceModeGuards.CatchBackToAxisS(off, lateral), t - 242.65, solveS, comAbove, sink));

        // Pins inside the gate are left to the plan's end, however fast they cross the axis (phys3wa: 0.19 m off, opening 1.49 m/s, 0.6 s left).
        Check("budget: pins inside the gate predict no miss", !GuidanceModeGuards.CatchPinsMissPredicted(0.19, 1.49, 0.6, lateral, gate));

        CatchReachChecks(lateral, gate);
    }

    // THE CATCHER'S REACH (GuidanceModeGuards.CatchReachM, CatchArrivingInReach): the budget's wave-offs on a live plan (SixDof.CatchMissWithoutBudget) leave alone an
    // arrival the arms can still take. Replayed on the 2026-11-30 harness A/B (profile 3 b8fc4516, profile 4 this branch, bellyflop_catch_high), at the logged states of
    // the wave-offs: pins off the axis, how fast that opens, plan left, pins over the rails and their sink. The funnel is KSAStarship's AfcCatchPoints.toml of 2026-11-30
    // (funnelRadiusM 3, slope 0.02, neck 40 m, top 300 m, 90 m at the top); the tower's own capture box is 3 m along the arms (the open side), 5 m across them (KSAStarbase CatchCore).
    private static void CatchReachChecks(double lateral, double gate)
    {
        FunnelWall funnel = FunnelWall.From(3.0, 0.02, 40.0, 300.0, 90.0)!;
        // The reach is taken at the rails, where the arms take the hull (SixDof.CatchReachAtRails); the argument names the state's pins' height only for reading.
        double Reach(double pinsAbove) => GuidanceModeGuards.CatchReachM(funnel.F(0.0), double.NaN);

        Check("reach: the funnel's radius at the rails, 3 m", Math.Abs(Reach(0.0) - 3.0) < 1e-9);
        Check("reach: a declared capture box narrows it, never under the rails' gate", GuidanceModeGuards.CatchReachM(3.0, 1.6) == 1.6
            && GuidanceModeGuards.CatchReachM(3.0, 0.3) == gate && GuidanceModeGuards.CatchReachM(double.NaN, double.NaN) == gate);

        // THE REGRESSION: both fired on the rails' 0.8 m gate, and both were arrivals inside the funnel.
        // q4br4 (264.16 s): 1.50 m off, opening 0.36 m/s, 5.2 s of plan left, 2.6 s spare against 2.7 s back; pins 4.83 m over the rails sinking 1.12 m/s. Lost.
        // The decision SixDof.CatchMissWithoutBudget takes (CatchLivePlanWaveOff): with the reach at the rails' gate it is what the flown build did.
        GuidanceModeGuards.CatchLiveWaveOff Live(double budget, double back, double off, double open, double left, double above, double sink, double reach)
            => GuidanceModeGuards.CatchLivePlanWaveOff(budget, back, 6.0, off, open, left, lateral, above, sink, reach);
        Check("q4br4: the last line fired on the rails' gate (what was flown)", Live(2.6, 2.7, 1.50, 0.36, 5.2, 4.83, 1.12, gate) == GuidanceModeGuards.CatchLiveWaveOff.LastLine);
        Check("q4br4: an arrival inside the catcher's reach, flown on", GuidanceModeGuards.CatchArrivingInReach(1.50, 0.36, 4.83, 1.12, 5.2, lateral, Reach(4.83))
            && Live(2.6, 2.7, 1.50, 0.36, 5.2, 4.83, 1.12, Reach(4.83)) == GuidanceModeGuards.CatchLiveWaveOff.None);
        // q4brB6 (262.86 s): 0.84 m off, opening 0.31 m/s, 1.0 s left, 2.0 s spare against 2.0 s back; 2.48 m over sinking 3.55 m/s. The wave-off cut the engine; it
        // fell into the arms.
        Check("q4brB6: the last line fired on the rails' gate (what was flown)", Live(2.0, 2.0, 0.84, 0.31, 1.0, 2.48, 3.55, gate) == GuidanceModeGuards.CatchLiveWaveOff.LastLine);
        Check("q4brB6: an arrival inside the catcher's reach, flown on", Live(2.0, 2.0, 0.84, 0.31, 1.0, 2.48, 3.55, Reach(2.48)) == GuidanceModeGuards.CatchLiveWaveOff.None);
        // phys4f (2026-11-30 overnight): 1.18 m off and steady, 11.6 m over the rails at 4.6 m/s, 3.6 s left; its predicted-miss wave-off was lost.
        Check("phys4f: an arrival inside the catcher's reach, flown on", GuidanceModeGuards.CatchArrivingInReach(1.18, 0.0, 11.6, 4.6, 3.6, lateral, Reach(11.6)));
        // q4baseB4 (b8fc4516, caught): 1.4 m off at 9.9 m over the rails, sinking 2.6 m/s; the arms took it 1.5 m off in the capture band.
        Check("q4baseB4 (caught on the base): an arrival inside the catcher's reach", GuidanceModeGuards.CatchArrivingInReach(1.4, 0.3, 9.88, 2.78, 6.0, lateral, Reach(9.88)));

        // STILL WAVED OFF: misses of the catcher, and a craft hanging off it.
        // q4br3 (6.70 m off, opening 0.64 m/s, 4.5 s left, 9.62 m over at 2.01 m/s) and q4brB5 (6.42 m, 0.61 m/s, 4.4 s, 16.9 m over at 4.06 m/s): outside the reach.
        Check("q4br3: outside the reach, the predicted miss still waves off (8.6 s spare against 6.0 to solve and 5.6 back)",
            Live(8.6, 5.6, 6.70, 0.64, 4.5, 9.62, 2.01, Reach(9.62)) == GuidanceModeGuards.CatchLiveWaveOff.PredictedMiss);
        Check("q4brB5: outside the reach, the predicted miss still waves off (6.1 s spare against 6.0 to solve and 5.5 back)",
            Live(6.1, 5.5, 6.42, 0.61, 4.4, 16.9, 4.06, Reach(16.9)) == GuidanceModeGuards.CatchLiveWaveOff.PredictedMiss);
        // phys1wb (0.13 s frames): 4.06 m off, opening 0.48 m/s, 3.3 s left, 4.24 m over the rails at 0.80 m/s after 25 s at the floor, -11.8 s spare, 4.4 s back.
        Check("phys1wb: hanging off the catcher, not an arrival: still waved off", !GuidanceModeGuards.CatchArrivingInReach(4.06, 0.48, 4.24, 0.80, 3.3, lateral, Reach(4.24))
            && Live(-11.8, 4.4, 4.06, 0.48, 3.3, 4.24, 0.80, Reach(4.24)) == GuidanceModeGuards.CatchLiveWaveOff.LastLine);
        // A hover inside the reach that does not reach the rails on its plan (phys1wb's kind, closer in): the last line still holds it.
        Check("reach: a hover inside the reach that will not reach the rails on its plan is not an arrival",
            !GuidanceModeGuards.CatchArrivingInReach(2.3, 0.0, 21.0, 0.8, 11.9, lateral, Reach(21.0))
            && !GuidanceModeGuards.CatchArrivingInReach(2.3, 0.0, 21.0, 0.0, 30.0, lateral, Reach(21.0)));
        // Inside the reach now but opening out of it before the rails: not an arrival (2.5 m off opening 3 m/s, 8 m over at 2 m/s: 4 s to the rails, 2.5 + 12 - 6.8 =
        // 7.7 m off there).
        Check("reach: pins opening out of the reach before the rails are not an arrival", !GuidanceModeGuards.CatchArrivingInReach(2.5, 3.0, 8.0, 2.0, 6.0, lateral, Reach(8.0)));
        // r4 p4 (271.6 s): 3.53 m off, opening 0.8 m/s, 2.2 s left, under the rails: its predicted-miss wave-off still stands.
        Check("r4 p4: at 271.6 s still outside the reach", !GuidanceModeGuards.CatchArrivingInReach(3.53, 0.8, -1.0, 2.0, 2.2, lateral, Reach(-1.0)));
    }
}
