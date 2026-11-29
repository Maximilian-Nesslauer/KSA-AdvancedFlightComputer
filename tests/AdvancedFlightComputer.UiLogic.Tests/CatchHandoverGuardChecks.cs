using AdvancedFlightComputer.Features.LandingSites;

// A catch's hand-over on its standby plan's own rules (the ignition less the lead, the turn-away): no earlier than CatchPlanHandoverEarliestS before bellyflop's
// ground, and on a plan whose ignition has swung the ignition rule at CatchSwungHandoverLeadS before it (CatchApproachRules.CatchPlanHoldWhy, HandoverDue,
// CatchIgnitionSwing); no whole-plan defect bar. The replays are the standby plans of 2026-11-29 15:01, 15:09, 15:11 (handed over 33-37 s before bellyflop's
// ground), and of 13:20 (12 s, caught 0.3 m off), 09:08 (20 s), 09:12 (15 s) and 10:51 (21 s), handed over on plans 0.27x, 2.04x, 1.34x and 1.42x over the whole
// plan, as plan.csv logged them, one a second: node 0's time and the ignition, s of sim time; the plan handed over from events.log's ENGAGED line.
internal static partial class Program
{
    private static void CatchHandoverGuardChecks()
    {
        CatchIgnitionSwingRules();
        CatchPlanHoldRules();
        CatchHandoverGuardBackstops();
        CatchHandoverGuardReplays();
    }

    private static void CatchIgnitionSwingRules()
    {
        var s = new CatchIgnitionSwing();
        object a = new(), b = new(), c = new();
        s.Note(a, 100.0, 130.0);
        Check("one standby plan alone is not settled: nothing to check its ignition against", !s.Settled && double.IsNaN(s.Shift) && s.Count == 1);
        bool again = s.Note(a, 100.0, 130.0);
        Check("the same plan read on the next step is noted once", !again && s.Count == 1);
        s.Note(b, 100.5, 120.0);
        Check("a plan 0.5 s later still has no plan a lookback (1 s) before it", !s.Settled && double.IsNaN(s.Shift));
        s.Note(c, 101.1, 131.5);
        Check("a plan 1.1 s after the first, lit 1.5 s later than it, is settled (CatchIgnitionAgreeS 3 s)",
            s.Settled && Math.Abs(s.Shift - 1.5) < 1e-9 && Math.Abs(s.ShiftOverS - 1.1) < 1e-9, $"{s.Shift} over {s.ShiftOverS}");
        s.Note(new object(), 102.2, 126.0);
        Check("the next, lit 5.5 s earlier than the plan a second before it (101.1), has swung", !s.Settled && Math.Abs(s.Shift + 5.5) < 1e-9, $"{s.Shift}");
        s.Note(new object(), 101.0, 126.0);
        Check("a plan older than the newest (a restarted standby's) starts the history again", !s.Settled && s.Count == 1);
        s.Reset();
        Check("Reset clears it", s.Count == 0 && !s.Settled && double.IsNaN(s.Shift));
        s.Note(new object(), 100.0, double.NaN);
        Check("a plan with no ignition is not settled", !s.Settled);
        // A held plan whose coast stays ~5 s ahead moves its ignition a second a second: settled.
        var h = new CatchIgnitionSwing();
        for (int i = 0; i <= 30; i++)
            h.Note(new object(), 200.0 + 0.1 * i, 205.5 + 0.1 * i);
        Check("plans re-solved every 0.1 s, each lit 5.5 s out, are settled (the ignition moves 1 s a second)", h.Settled && Math.Abs(h.Shift - 1.0) < 1e-6, $"{h.Shift}");
    }

    private static void CatchPlanHoldRules()
    {
        Check("a settled plan inside the window is held by nothing", CatchApproachRules.CatchPlanHoldWhy(0, 10, true) == CatchPlanHold.None);
        Check("a swung plan is held SWUNG", CatchApproachRules.CatchPlanHoldWhy(0, 10, false) == CatchPlanHold.Swung);
        Check("26 s before the mode's ground is TOO EARLY, 25 s is not (CatchPlanHandoverEarliestS 25 s)",
            CatchApproachRules.CatchPlanHandoverEarliestS == 25.0
            && CatchApproachRules.CatchPlanHoldWhy(100, 126, true) == CatchPlanHold.TooEarly && CatchApproachRules.CatchPlanHoldWhy(101, 126, true) == CatchPlanHold.None);
        string text = CatchApproachRules.CatchPlanHoldText(CatchPlanHold.Swung | CatchPlanHold.TooEarly, -18.6, 1.0, 36.3, 25, "BELLYFLOP'S GROUND");
        Check("the hold says each reason", text == "ITS IGNITION SWUNG 18.6 s EARLIER IN 1.0 s, 36 s FROM BELLYFLOP'S GROUND (EARLIEST 25 s)", text);
        Check("a swung plan's ignition rule leaves the catch probe its coast: CatchSwungHandoverLeadS (4 s) over CatchProbeMinCoastS (3 s), under the lead (5 s)",
            CatchApproachRules.CatchSwungHandoverLeadS == 4.0);
    }

    /// <summary>The backstops still hand a catch over when the plan's own rules are held: a genuinely needed early hand-over still comes.</summary>
    private static void CatchHandoverGuardBackstops()
    {
        const double end = 180.0, lead = 5.0, impact = 12.0, earliest = CatchApproachRules.CatchPlanHandoverEarliestS;
        double inf = double.PositiveInfinity;
        // The guard's defaults are the rule as it was.
        var rng = new Random(20261129);
        bool same = true, landing = true;
        for (int i = 0; i < 2000; i++)
        {
            double now = rng.NextDouble() * 60, ign = rng.NextDouble() * 60, e = rng.NextDouble() * 60, turn = rng.NextDouble() < 0.3 ? inf : rng.NextDouble() * 60;
            double l = rng.NextDouble() * 8, im = rng.NextDouble() * 15;
            bool low = rng.NextDouble() < 0.5;
            var was = CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, true, low);
            same &= was == CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, true, low, CatchApproachRules.CatchMarginHandoverLeadMaxS, true, inf);
            // A landing that is not a catch: the guard's arguments change nothing.
            var ground = CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, false, low);
            landing &= ground == CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, false, low, CatchApproachRules.CatchMarginHandoverLeadMaxS, rng.NextDouble() < 0.5, earliest);
        }
        Check("a catch with a trusted plan and no earliest time is handed over exactly as before", same);
        Check("a landing that is not a catch is handed over exactly as before, whatever the guard's arguments", landing);

        const double marginMax = CatchApproachRules.CatchMarginHandoverLeadMaxS;
        (double d, HandoverReason r) = CatchApproachRules.HandoverDue(150, 158, lead, end, impact, inf, true, true, marginMax, false, earliest);
        Check("GENUINELY NEEDED: a catch whose margin runs low 8 s before its ignition, 30 s before bellyflop's ground, on a swung plan, is handed over now",
            r == HandoverReason.CatchMargin && d == 150, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(150, 158, lead, end, impact, inf, true, true, marginMax, true, earliest);
        Check("and on a settled one held only as too early", r == HandoverReason.CatchMargin && d == 150, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(168, 190, lead, end, impact, inf, true, false, marginMax, false, earliest);
        Check("a swung plan lit after bellyflop's ground is handed over at bellyflop's ground less THREE-DOF TAKEOVER BEFORE IMPACT (12 s)", r == HandoverReason.Impact && d == 168, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(160, 165, lead, end, impact, inf, true, false, marginMax, true, earliest);
        Check("a settled plan lit 15 s before bellyflop's ground is handed over at its ignition less the lead, as before", r == HandoverReason.Ignition && d == 160, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(160, 165, lead, end, impact, inf, true, false, marginMax, false, earliest);
        Check("a SWUNG plan lit 15 s before bellyflop's ground waits only to CatchSwungHandoverLeadS (4 s) before its ignition", r == HandoverReason.None && d == 161, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(161, 165, lead, end, impact, inf, true, false, marginMax, false, earliest);
        Check("and is handed over then, with the catch probe's 3 s still ahead (CatchProbeMinCoastS)", r == HandoverReason.Ignition && d == 161 && 165 - d >= 3.0, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(161, 165, 2.0, end, impact, inf, true, false, marginMax, false, earliest);
        Check("a lead set shorter than CatchSwungHandoverLeadS is not lengthened by a swing", r == HandoverReason.None && d == 163, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(150, 152, lead, end, impact, inf, true, false, marginMax, true, earliest);
        Check("a settled plan lit 28 s before bellyflop's ground waits for CatchPlanHandoverEarliestS (25 s before it)", r == HandoverReason.None && d == 155, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(155, 152, lead, end, impact, inf, true, false, marginMax, true, earliest);
        Check("and is handed over then", r == HandoverReason.Ignition && d == 155, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(150, 152, lead, end, impact, inf, true, false, marginMax, false, earliest);
        Check("a swung plan lit 28 s before bellyflop's ground waits for the earliest as well", r == HandoverReason.None && d == 155, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(150, 172, lead, end, impact, 149, true, false, marginMax, true, earliest);
        Check("a plan's turn-away 31 s before bellyflop's ground waits for the earliest too", r == HandoverReason.None && d == 155, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(158, 172, lead, end, impact, 157, true, false, marginMax, true, earliest);
        Check("and comes after it", r == HandoverReason.TurnAway && d == 157, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(158, 172, lead, end, impact, 157, true, false, marginMax, false, earliest);
        Check("a swung plan's turn-away hands over as a settled one's does (a swing does not hold the turn-away)", r == HandoverReason.TurnAway && d == 157, $"{r} {d}");

        // A standby whose ignition swings by more than CatchIgnitionAgreeS every second, inside the window: the hand-over is never held past its ignition less
        // CatchSwungHandoverLeadS, so it comes with the probe's coast still ahead. Plans 0.125 s apart (exact in binary), so the 1 s lookback is always 8 plans,
        // and the ignition jumps 6 s every 8: each plan's reference is in the other half of the swing.
        var swing = new CatchIgnitionSwing();
        double due = inf, dueIgnition = double.NaN;
        bool swungAtDue = false;
        for (int i = 0; i < 80 && !double.IsFinite(due); i++)
        {
            double at = 160.0 + 0.125 * i;
            double ignition = 172.0 - 0.125 * i + (i % 16 < 8 ? 0.0 : 6.0);
            swing.Note(new object(), at, ignition);
            (double dd, HandoverReason rr) = CatchApproachRules.HandoverDue(at + 0.1, ignition, lead, end, impact, inf, true, false, marginMax, swing.Settled, earliest);
            if (at + 0.1 >= dd)
                (due, dueIgnition, swungAtDue) = (at + 0.1, ignition, !swing.Settled && rr == HandoverReason.Ignition);
        }
        Check("a standby swinging every second is handed over swung, by its ignition rule, 3.9-4.1 s before that ignition (the probe needs 3 s)",
            double.IsFinite(due) && swungAtDue && dueIgnition - due >= 3.9 - 1e-9 && dueIgnition - due <= 4.1 + 1e-9, $"at {due} ignition {dueIgnition} swung {swungAtDue}");
    }

    private sealed record GuardReplay(string Name, double Ground, (double At, double Ignition)[] Plans, (double At, double Ignition, double Defect) Handed, double HandedAt,
                                      double HandedCoastS);

    /// <summary>
    /// The flights' standby plans through the rule as it was and through the guard: each published 0.1 s after its node 0 and read on 0.05 s steps while no
    /// older than BellyflopHandoverPlanAgeS (2.5 s); the whole-plan defect, known only for the plan handed over (the catch probe's line), is no input to the
    /// guard and is printed only; no margin and no turn-away (not logged). Then, past the flown hand-over, a CONTINUATION as modelled, not flown: the standby holds the handed plan's coast (its ignition
    /// that far ahead, as 15:09's long-burn plans held 5.5-5.8 s for 3 s) and its defect, re-solved every 0.1 s.
    /// </summary>
    private static void CatchHandoverGuardReplays()
    {
        var flights = new[]
        {
            new GuardReplay("15:01", 74178.64,
                [(74136.35, 74172.15), (74137.37, 74176.71), (74138.42, 74173.79), (74139.45, 74165.50), (74140.48, 74166.64), (74141.51, 74148.01)],
                (74142.24, 74147.26, 1.72), 74142.36, 4.9),
            new GuardReplay("15:09", 74179.94,
                [(74135.34, 74167.63), (74136.35, 74162.61), (74137.36, 74155.36), (74138.37, 74151.29), (74139.42, 74146.45), (74140.50, 74146.01), (74141.51, 74147.29), (74142.51, 74148.00)],
                (74142.87, 74147.99, 1.74), 74142.99, 5.0),
            new GuardReplay("15:11", 74181.03,
                [(74136.38, 74169.81), (74137.46, 74173.26), (74138.47, 74174.82), (74139.52, 74172.97), (74140.52, 74171.83), (74141.59, 74169.00), (74142.60, 74166.75),
                 (74143.65, 74169.44), (74144.65, 74172.26), (74145.67, 74166.45), (74146.74, 74157.55), (74147.78, 74153.38)],
                (74148.32, 74153.41, 0.66), 74148.41, 5.0),
            new GuardReplay("13:20", 74182.04,
                [(74136.33, 74169.54), (74137.34, 74170.90), (74138.42, 74171.36), (74139.49, 74171.15), (74140.56, 74171.33), (74141.60, 74171.42), (74142.61, 74170.91),
                 (74143.70, 74171.14), (74144.73, 74171.37), (74145.75, 74171.28), (74146.80, 74171.40), (74147.88, 74172.63), (74148.89, 74172.97), (74149.97, 74173.19),
                 (74151.06, 74173.42), (74152.12, 74174.40), (74153.18, 74174.48), (74154.21, 74174.78), (74155.25, 74174.66), (74156.34, 74174.67), (74157.42, 74174.67),
                 (74158.50, 74174.65), (74159.59, 74174.70), (74160.64, 74174.49), (74161.75, 74174.90), (74162.76, 74174.67), (74163.78, 74175.09), (74164.80, 74175.05),
                 (74165.81, 74174.85), (74166.82, 74174.68), (74167.86, 74174.62), (74168.90, 74175.14), (74169.94, 74175.61)],
                (74170.04, 74175.74, 0.27), 74170.14, 5.6),
            // Bellyflop's ground for these three from the game log's HANDOVER line, to the second ("20 s FROM BELLYFLOP'S GROUND"): every rule here is far from it.
            new GuardReplay("09:08", 74174.96 + 20.0,
                [(74151.19, 74183.63), (74152.65, 74182.78), (74154.01, 74182.74), (74155.07, 74180.13), (74156.43, 74178.34), (74157.57, 74177.84), (74158.62, 74178.19),
                 (74159.63, 74177.73), (74160.65, 74177.40), (74161.74, 74177.54), (74162.78, 74177.62), (74163.85, 74177.83), (74164.95, 74177.86), (74166.05, 74177.71),
                 (74167.15, 74177.98), (74168.19, 74178.62), (74169.29, 74178.76), (74170.37, 74178.89), (74171.47, 74179.37), (74172.59, 74179.53), (74173.61, 74179.70)],
                (74174.72, 74179.96, 2.04), 74174.96, 5.0),
            new GuardReplay("09:12", 74179.60 + 15.0,
                [(74149.99, 74183.79), (74150.96, 74183.35), (74152.16, 74183.27), (74153.26, 74183.56), (74154.45, 74183.51), (74155.60, 74183.37), (74156.84, 74183.20),
                 (74158.00, 74183.32), (74159.10, 74183.33), (74160.21, 74183.29), (74161.32, 74183.44), (74162.42, 74183.55), (74163.51, 74183.53), (74164.92, 74183.19),
                 (74166.02, 74183.58), (74167.13, 74183.32), (74168.30, 74183.25), (74169.36, 74183.25), (74170.36, 74183.32), (74171.38, 74183.32), (74172.40, 74183.42),
                 (74173.42, 74183.49), (74174.47, 74183.63), (74175.52, 74183.97), (74176.59, 74184.09), (74177.67, 74184.25), (74178.68, 74184.38)],
                (74179.51, 74184.60, 1.34), 74179.60, 5.0),
            new GuardReplay("10:51", 74159.20 + 21.0,
                [(74135.76, 74165.40), (74136.75, 74164.16), (74137.95, 74159.64), (74139.09, 74160.00), (74140.40, 74158.65), (74141.52, 74158.98), (74142.56, 74159.43),
                 (74143.61, 74159.75), (74144.65, 74159.29), (74145.69, 74158.78), (74146.73, 74159.24), (74147.77, 74159.24), (74148.81, 74159.90), (74149.85, 74159.75),
                 (74150.90, 74160.52), (74151.93, 74161.18), (74152.97, 74161.61), (74154.04, 74162.32), (74155.13, 74162.40), (74156.20, 74163.00), (74157.27, 74163.84),
                 (74158.33, 74164.54)],
                (74159.08, 74164.10, 1.42), 74159.20, 4.9),
        };
        string[] good = ["13:20", "09:08", "09:12", "10:51"];
        foreach (GuardReplay f in flights)
        {
            (double oldAt, HandoverReason oldWhy, double newAt, HandoverReason newWhy, CatchPlanHold heldAtFlown) = ReplayGuard(f, false);
            (_, _, double contAt, HandoverReason contWhy, _) = ReplayGuard(f, true);
            double toGround = f.Ground - f.HandedAt;
            Console.WriteLine(FormattableString.Invariant(
                $"  {f.Name}: flown hand-over {toGround:F1} s before bellyflop's ground; the rule as it was here {f.Ground - oldAt:F1} s before it ({oldWhy}); the guard through the flown hand-over {(double.IsFinite(newAt) ? $"{f.Ground - newAt:F1} s ({newWhy})" : "none")}, held {heldAtFlown} there; continued {(double.IsFinite(contAt) ? $"{f.Ground - contAt:F1} s before the ground ({contWhy})" : "none")}"));
            if (good.Contains(f.Name))
            {
                Check($"{f.Name} (handed over {toGround:F0} s before bellyflop's ground on a plan {f.Handed.Defect:F2}x over the whole plan): the guard hands over where the rule did, for the same reason, with the catch probe's 3 s ahead",
                    double.IsFinite(oldAt) && Math.Abs(newAt - oldAt) < 1e-9 && newWhy == oldWhy && f.Handed.Ignition - newAt >= 3.0,
                    $"was {f.Ground - oldAt:F2} s {oldWhy}, now {f.Ground - newAt:F2} s {newWhy}, {f.Handed.Ignition - newAt:F2} s to the ignition");
                continue;
            }
            Check($"{f.Name}: the logged plans reproduce the early hand-over through the rule as it was ({toGround:F0} s before bellyflop's ground, by the ignition)",
                oldWhy == HandoverReason.Ignition && oldAt <= f.HandedAt + 1e-9 && f.Ground - oldAt > 30.0, $"{f.Ground - oldAt:F2} s {oldWhy}");
            Check($"{f.Name}: the guard does not hand over through the flown hand-over", !double.IsFinite(newAt), $"{f.Ground - newAt:F2} s {newWhy}");
            Check($"{f.Name}: continued, the hand-over comes no earlier than {CatchApproachRules.CatchPlanHandoverEarliestS:F0} s before bellyflop's ground, and no later than 12 s (to the 0.05 s step)",
                double.IsFinite(contAt) && f.Ground - contAt <= CatchApproachRules.CatchPlanHandoverEarliestS + 0.06 && f.Ground - contAt >= 12.0 - 0.06,
                $"{f.Ground - contAt:F2} s {contWhy}");
        }
        // Which rule the continuation reaches: each plan, settled a second after the flown hand-over and lit ~5 s out, by its ignition at the earliest (25 s), its
        // whole-plan defect (1.72x, 1.74x, 0.66x) no bar.
        (_, _, double c1, HandoverReason w1, _) = ReplayGuard(flights[0], true);
        (_, _, double c2, HandoverReason w2, _) = ReplayGuard(flights[1], true);
        (_, _, double c3, HandoverReason w3, _) = ReplayGuard(flights[2], true);
        Check("continued, 15:01, 15:09 and 15:11 are handed over by the ignition rule 25 s before bellyflop's ground (CatchPlanHandoverEarliestS)",
            w1 == HandoverReason.Ignition && w2 == HandoverReason.Ignition && w3 == HandoverReason.Ignition
            && Math.Abs(flights[0].Ground - c1 - 25.0) < 0.06 && Math.Abs(flights[1].Ground - c2 - 25.0) < 0.06 && Math.Abs(flights[2].Ground - c3 - 25.0) < 0.06,
            $"{w1} {flights[0].Ground - c1:F2}, {w2} {flights[1].Ground - c2:F2}, {w3} {flights[2].Ground - c3:F2}");
    }

    /// <summary>
    /// One replay (CatchHandoverGuardReplays): the first time the rule as it was is due, through the flown hand-over; the first time the guard is due (through the
    /// flown hand-over, or with <paramref name="continued"/> on past it), and what held the guard at the flown hand-over.
    /// </summary>
    private static (double OldAt, HandoverReason OldWhy, double NewAt, HandoverReason NewWhy, CatchPlanHold HeldAtFlown) ReplayGuard(GuardReplay f, bool continued)
    {
        const double lead = 5.0, impact = 12.0, step = 0.05, publishS = 0.1, ageS = 2.5;
        var plans = new List<(double At, double Ignition, double Defect)>();
        foreach (var p in f.Plans)
            plans.Add((p.At, p.Ignition, double.NaN));
        plans.Add(f.Handed);
        if (continued)
            for (double at = f.Handed.At + 0.1; at < f.Ground; at += 0.1)
                plans.Add((at, at + (f.Handed.Ignition - f.Handed.At), f.Handed.Defect));
        var swing = new CatchIgnitionSwing();
        object[] refs = plans.Select(_ => new object()).ToArray();
        double oldAt = double.PositiveInfinity, newAt = double.PositiveInfinity;
        HandoverReason oldWhy = HandoverReason.None, newWhy = HandoverReason.None;
        CatchPlanHold heldAtFlown = CatchPlanHold.None;
        double end = continued ? f.Ground : f.HandedAt + step + 1e-6;
        int i = -1;
        for (double now = plans[0].At + publishS; now <= end; now += step)
        {
            while (i + 1 < plans.Count && plans[i + 1].At + publishS <= now + 1e-9)
            {
                i++;
                swing.Note(refs[i], plans[i].At, plans[i].Ignition);
            }
            if (i < 0 || now - plans[i].At > ageS)
                continue;
            var plan = plans[i];
            if (!double.IsFinite(oldAt) && now <= end)
            {
                (double d0, HandoverReason r0) = CatchApproachRules.HandoverDue(now, plan.Ignition, lead, f.Ground, impact, double.PositiveInfinity, true, false);
                if (now >= d0)
                    (oldAt, oldWhy) = (now, r0);
            }
            CatchPlanHold hold = CatchApproachRules.CatchPlanHoldWhy(now, f.Ground, swing.Settled);
            (double d, HandoverReason r) = CatchApproachRules.HandoverDue(now, plan.Ignition, lead, f.Ground, impact, double.PositiveInfinity, true, false,
                CatchApproachRules.CatchMarginHandoverLeadMaxS, swing.Settled, CatchApproachRules.CatchPlanHandoverEarliestS);
            if (now <= f.HandedAt + 1e-6)
                heldAtFlown = hold;
            if (now >= d)
            {
                (newAt, newWhy) = (now, r);
                break;
            }
        }
        return (oldAt, oldWhy, newAt, newWhy, heldAtFlown);
    }
}
