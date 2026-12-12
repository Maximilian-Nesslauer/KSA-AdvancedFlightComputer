using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;

// NEVER DROP THE SHIP BESIDE THE ARMS (GuidanceModeGuards.CatchHoldsPostPlanCut, CatchOffArmsAction; GuidanceWindow.CatchOffTheArms): a catch's post-plan engine cuts
// (the climb cut, the plan end's hand-over to the flight to contact, the drop rule and the rest of the flight to contact) are held while the pins are outside the
// arms' gate, the stall rule's own (CatchPinsState: CatchStallOffAxisM off the axis, CatchStallTwistDeg off the line). The engine stays lit and the plan is solved
// again toward the axis once; after that the catch is waved off.
internal static partial class Program
{
    private static void CatchOffArmsChecks()
    {
        const double minTwr = 1.00, climbCutMs = 0.1, hoverMaxMinTwr = 0.9, over = GuidanceModeGuards.CatchStallOffAxisM, twistMax = GuidanceModeGuards.CatchStallTwistDeg;

        // THE GATE is the stall rule's: the same edges, the same verdict.
        Check("off-arms gate: on the axis and on the line, over the rails", GuidanceModeGuards.CatchPinsState(0.1, 1.0) == GuidanceModeGuards.CatchPins.OverRails);
        Check("off-arms gate: CatchStallOffAxisM off still counts, a centimetre more is off the axis",
            GuidanceModeGuards.CatchPinsState(over, 0.0) == GuidanceModeGuards.CatchPins.OverRails && GuidanceModeGuards.CatchPinsState(over + 0.01, 0.0) == GuidanceModeGuards.CatchPins.OffAxis);
        Check("off-arms gate: CatchStallTwistDeg still counts, more is twisted",
            GuidanceModeGuards.CatchPinsState(0.1, twistMax) == GuidanceModeGuards.CatchPins.OverRails && GuidanceModeGuards.CatchPinsState(0.1, -twistMax - 0.1) == GuidanceModeGuards.CatchPins.Twisted);
        Check("off-arms gate: not known is outside it", GuidanceModeGuards.CatchPinsState(double.NaN, 0.0) == GuidanceModeGuards.CatchPins.OffAxis
            && GuidanceModeGuards.CatchPinsState(0.1, double.NaN) == GuidanceModeGuards.CatchPins.Twisted);
        {
            double since = double.NaN, from = double.NaN;
            bool same = true;
            foreach (double off in new[] { 0.0, 0.5, over, over + 0.01, 2.5, double.NaN })
                foreach (double twist in new[] { 0.0, 5.0, twistMax, twistMax + 0.1, -12.0, double.NaN })
                {
                    since = from = double.NaN;
                    GuidanceModeGuards.CatchStall stall = GuidanceModeGuards.CatchStallState(true, false, false, true, 0.0, 0.5, 0.4, off, twist, 10.0, ref since, ref from);
                    GuidanceModeGuards.CatchPins pins = GuidanceModeGuards.CatchPinsState(off, twist);
                    same &= pins switch
                    {
                        GuidanceModeGuards.CatchPins.OffAxis => stall == GuidanceModeGuards.CatchStall.OffAxis,
                        GuidanceModeGuards.CatchPins.Twisted => stall == GuidanceModeGuards.CatchStall.Twisted,
                        _ => stall == GuidanceModeGuards.CatchStall.Waiting,
                    };
                    same &= GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, true, off, twist) == (pins != GuidanceModeGuards.CatchPins.OverRails);
                }
            Check("off-arms gate: the post-plan cuts and the stall rule are held by one and the same gate", same);
        }

        // WHAT IT HOLDS, AND WHAT IT LEAVES.
        Check("off-arms: a landing that is not a catch is never held", !GuidanceModeGuards.CatchHoldsPostPlanCut(false, false, false, true, 4.3, 0.0));
        Check("off-arms: a ship the tower holds is never held (the Held cut ends the landing)", !GuidanceModeGuards.CatchHoldsPostPlanCut(true, true, false, true, 4.3, 0.0));
        Check("off-arms: a wave-off is never held (its own climb and divert fly)", !GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, true, true, 4.3, 0.0));
        Check("off-arms: an engine already off is never held (nothing to keep lit)", !GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, false, 4.3, 0.0));
        Check("off-arms: pins within the gate are cut as before", !GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, true, 0.5, 2.0));
        Check("off-arms: twisted pins are held", GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, true, 0.2, 12.0));

        Check("off-arms action: nothing held, nothing done", GuidanceModeGuards.CatchOffArmsAction(false, false, 0, 0.4) == GuidanceModeGuards.CatchOffArms.None);
        Check("off-arms action: the first held cut solves again toward the axis", GuidanceModeGuards.CatchOffArmsAction(true, false, 0, 0.4) == GuidanceModeGuards.CatchOffArms.ReSolve);
        Check("off-arms action: while that re-solve runs (or its plan flies) nothing else is decided, held or not",
            GuidanceModeGuards.CatchOffArmsAction(true, true, 1, 0.4) == GuidanceModeGuards.CatchOffArms.Solving && GuidanceModeGuards.CatchOffArmsAction(false, true, 1, -2.0) == GuidanceModeGuards.CatchOffArms.Solving);
        Check("off-arms action: held again after the re-solve (CatchOffArmsReSolves of them): wave off",
            GuidanceModeGuards.CatchOffArmsAction(true, false, GuidanceModeGuards.CatchOffArmsReSolves, 0.4) == GuidanceModeGuards.CatchOffArms.WaveOff);
        Check("off-arms action: with the pins at or below the rails (beside or under the arms) a held cut waves off at once, never a plan up into the arms",
            GuidanceModeGuards.CatchOffArmsAction(true, false, 0, 0.0) == GuidanceModeGuards.CatchOffArms.WaveOff
            && GuidanceModeGuards.CatchOffArmsAction(true, false, 0, -1.5) == GuidanceModeGuards.CatchOffArms.WaveOff
            && GuidanceModeGuards.CatchOffArmsAction(true, false, 0, double.NaN) == GuidanceModeGuards.CatchOffArms.WaveOff);
        Check("off-arms action: just above the rails it still solves again", GuidanceModeGuards.CatchOffArmsAction(true, false, 0, 0.01) == GuidanceModeGuards.CatchOffArms.ReSolve);
        Check("off-arms action: after a re-solve whose plan ended over the rails, the cut runs as before", GuidanceModeGuards.CatchOffArmsAction(false, false, 1, 0.4) == GuidanceModeGuards.CatchOffArms.None);

        // GUIDANCE'S WAVE-OFFS OFF (GuidanceModeGuards.CatchWavesOff, 2026-12-10): the same rule with no wave-off to choose.
        Check("wave-offs: off unless AFC_CATCH_WAVE_OFF=1", GuidanceModeGuards.CatchWavesOff == (Environment.GetEnvironmentVariable("AFC_CATCH_WAVE_OFF") == "1"));
        Check("no wave-offs: pins out of the arms' reach solve again however often", GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, 0.4, false) == GuidanceModeGuards.CatchOffArms.ReSolve
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 5, 0.4, false) == GuidanceModeGuards.CatchOffArms.ReSolve);
        Check("no wave-offs: pins in reach solve again once, then are set down", GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, 0.4, true) == GuidanceModeGuards.CatchOffArms.ReSolve
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 1, 0.4, true) == GuidanceModeGuards.CatchOffArms.None);
        bool never = true;
        foreach (bool held in new[] { false, true })
            foreach (bool solving in new[] { false, true })
                foreach (bool reach in new[] { false, true })
                    foreach (int tried in new[] { 0, 1, 9 })
                        foreach (double above in new[] { -2.0, 0.0, 0.4, double.NaN })
                            never &= GuidanceModeGuards.CatchOffArmsActionNoWaveOff(held, solving, tried, above, reach) != GuidanceModeGuards.CatchOffArms.WaveOff;
        Check("no wave-offs: never a wave-off, whatever the state", never);
        Check("no wave-offs: pins under the rails by more than a step's sink and lean (CatchAtRailsBelowM) are left to the rule that asked",
            GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, -0.5, false) == GuidanceModeGuards.CatchOffArms.None
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, -GuidanceModeGuards.CatchAtRailsBelowM - 0.01, false) == GuidanceModeGuards.CatchOffArms.None
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, double.NaN, false) == GuidanceModeGuards.CatchOffArms.None);
        // 2026-12-12 w3 nf-fixT p1-005653: the plan ended 0.8 mm under its end (pins at the rails by construction: CatchAimRules.ApproachClearanceM 0) with the pins
        // 1.96 m off the axis, and the drop rule cut the engine beside the arms; the ship fell past them.
        Check("no wave-offs: pins at the rails at the plan end (0.8 mm under, w3 p1-005653) solve again, not dropped",
            GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, -0.0008, false) == GuidanceModeGuards.CatchOffArms.ReSolve
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 0, 0.0, false) == GuidanceModeGuards.CatchOffArms.ReSolve
            && GuidanceModeGuards.CatchOffArmsActionNoWaveOff(true, false, 3, -0.05, false) == GuidanceModeGuards.CatchOffArms.ReSolve);
        {
            // With the wave-off shut out (wavedOff), the backstop still forces the hand-over before the ground.
            const double ground = 200.0;
            Check("no wave-offs: no plan 20 s before the ground does nothing, 12 s before it forces the hand-over",
                CatchApproachRules.NoPlanBackstop(ground - 20, ground, false, 20, true, true) == NoPlanAction.None
                && CatchApproachRules.NoPlanBackstop(ground - 12, ground, false, 20, true, true) == NoPlanAction.ForceHandover);
        }

        // 2026-11-29 20:50 p4's end, from its harness log (catch rows: t, the pins' dz ey ez from the catch point, m, vz, m/s, the engine lit; rails about 3 m under
        // the catch point, where p5 seated at dz -3.0). Its plan ended 0.4 m short and the climb cut (minimum-throttle thrust-to-weight 1.00, over
        // SixDofHoverMaxMinTwr) took the engine off at 271.05 on 0.03 m/s up, with the pins 4.3 m across the arms; it fell past them and was destroyed.
        double[][] p4 = [
            [270.73, -2.46, -3.94, -0.81, -0.74, 1], [270.84, -2.53, -4.02, -0.81, -0.68, 1], [270.94, -2.60, -4.11, -0.80, -0.61, 1],
            [271.05, -2.64, -4.19, -0.80, 0.03, 1], [271.15, -2.69, -4.28, -0.79, -0.92, 1],
        ];
        double cutAt = double.NaN, heldAt = double.NaN, stallCutAt = double.NaN;
        GuidanceModeGuards.CatchOffArms first = GuidanceModeGuards.CatchOffArms.None;
        double stallSince = double.NaN, stallFrom = double.NaN;
        foreach (double[] r in p4)
        {
            double off = System.Math.Sqrt(r[2] * r[2] + r[3] * r[3]);
            bool lit = r[5] > 0.5;
            if (GuidanceModeGuards.ShouldCutStalledOnCatch(true, false, false, lit, r[4], r[1] + 3.0, AdvancedFlightComputer.Features.LandingSites.CatchAimRules.StripStrokeM, off, 0.0, r[0], ref stallSince, ref stallFrom))
                stallCutAt = double.IsNaN(stallCutAt) ? r[0] : stallCutAt;
            if (!lit || !GuidanceModeGuards.ShouldCutSixDofOnClimb(r[4], minTwr, true, climbCutMs, hoverMaxMinTwr))
                continue;
            cutAt = double.IsNaN(cutAt) ? r[0] : cutAt;
            if (GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, lit, off, 0.0) && double.IsNaN(heldAt))
            {
                heldAt = r[0];
                first = GuidanceModeGuards.CatchOffArmsAction(true, false, 0, r[1] + 3.0);
            }
        }
        Check("p4 (20:50): the climb cut comes where it came in flight, 271.05 on 0.03 m/s up", cutAt == 271.05, $"{cutAt}");
        Check("p4 (20:50): with the pins 4.3 m across the arms it is held, the engine kept lit and the plan solved again toward the axis",
            heldAt == 271.05 && first == GuidanceModeGuards.CatchOffArms.ReSolve, $"{heldAt} {first}");
        Check("p4 (20:50): the stall rule does not cut it either (off the axis)", double.IsNaN(stallCutAt), $"{stallCutAt}");
        Check("p4 (20:50): had the re-solve's plan ended there too, the catch is waved off, never dropped",
            GuidanceModeGuards.CatchOffArmsAction(GuidanceModeGuards.CatchHoldsPostPlanCut(true, false, false, true, 4.35, 0.0), false, 1, 0.3) == GuidanceModeGuards.CatchOffArms.WaveOff);
    }
}
