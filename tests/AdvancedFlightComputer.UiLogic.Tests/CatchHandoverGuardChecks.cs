using AdvancedFlightComputer.Features.LandingSites;

// A catch's hand-over on its standby plan's own rules (the ignition less the lead, the turn-away) only on a COMMITTED IGNITION: over the last CommitWindowLeads
// leads of plan time, the time to the plans' ignition falling at about a second a second (CatchIgnitionCommit, CatchApproachRules.CatchPlanHoldWhy, HandoverDue);
// the margin and bellyflop's ground less the lead are backstops and are never held. The replays are the standby plans as plan.csv logged them, one a second (node
// 0's time and the ignition, s of sim time), with bellyflop's ground from the game log's HANDOVER line to the second: 2026-11-29 18:19:47 and 18:43:58 (crashed,
// handed over 20-23 s before the ground on plans lit about 5 s ahead and sliding), 18:21:39 (caught, handed over by bellyflop's ground less the lead), 17:32:25
// (caught on the probe's plan; here with that plan put in on the standby, as the standby probe now does), and the earlier day's 15:01, 15:09, 15:11 (handed over
// 33-37 s out), 13:20 (12 s), 09:08 (20 s), 09:12 (15 s) and 10:51 (21 s).
internal static partial class Program
{
    private static void CatchHandoverGuardChecks()
    {
        CatchIgnitionCommitRules();
        CatchPlanHoldRules();
        CatchHandoverGuardBackstops();
        CatchHandoverGuardReplays();
        CatchStandbyProbeBudget();
    }

    // THE CATCH PROBE ON THE STANDBY never makes the standby's plan too old for its hand-over, never runs into the hand-over, and the hand-over cancels it
    // (CatchProbeSchedule.StandbyWallBudgetS, CatchProbeDeadline; 2026-11-29 19:24 and the review after it). One seed a dispatch: 55 iterations at the flight's 35 ms.
    private static void CatchStandbyProbeBudget()
    {
        const double seedWall = 55 * 0.035, lead = 5.0, lockS = 1.0, ready = 2.5, resolve = 0.18;
        double b = CatchProbeSchedule.StandbyWallBudgetS(25.0, 20.0, lead, lockS, 0.18, ready, resolve, 1.0);
        Check("18:18's standby (plan 0.18 s old, re-solves 0.18 s, ignition 25 s out): the readiness leaves 2.14 s, room for one seed and not three",
            Math.Abs(b - 2.14) < 1e-9 && b >= seedWall && b < 3 * seedWall, $"{b}");
        double warp = CatchProbeSchedule.StandbyWallBudgetS(25.0, 20.0, lead, lockS, 0.18, ready, resolve, 2.0);
        Check("at 2x the same readiness is half the wall time, and the re-solve after it twice the sim time: no seed fits, none runs", warp < seedWall && Math.Abs(warp - 0.98) < 1e-9, $"{warp}");
        double longBurn = CatchProbeSchedule.StandbyWallBudgetS(5.0, 13.0, lead, lockS, 0.18, ready, resolve, 1.0);
        Check("a long-burn plan lit 5 s out is sized on its own ignition, not the seed's 13 s coast: nothing left before the hand-over is due", !(longBurn >= seedWall), $"{longBurn}");
        double entry = CatchProbeSchedule.StandbyWallBudgetS(25.0, 20.0, lead, lockS, 0.18, 0.5, resolve, 1.0);
        Check("on a standby whose hand-over takes plans 0.5 s old (entry's glide) no seed ever fits", !(entry >= seedWall), $"{entry}");
        Check("an unknown ignition is never room for a probe", !(CatchProbeSchedule.StandbyWallBudgetS(double.NaN, 20.0, lead, lockS, 0.18, ready, resolve, 1.0) >= 0.0));
        var d = new CatchProbeDeadline(1.0);
        Check("a deadline is late past its budget and not before", !d.Late(0.1) && d.Late(1.01) && d.Late(double.NaN));
        d.Cancel();
        Check("the hand-over's cancel makes it late at once, whatever its budget", d.Cancelled && d.Late(0.0));
    }

    private static void CatchIgnitionCommitRules()
    {
        const double window = 10.0;
        var s = new CatchIgnitionCommit();
        object a = new(), b = new();
        s.Note(a, 100.0, 130.0, window);
        Check("one standby plan alone is not committed: nothing to measure a rate on", !s.Committed && double.IsNaN(s.Rate) && s.Count == 1);
        bool again = s.Note(a, 100.0, 130.0, window);
        Check("the same plan read on the next step is noted once", !again && s.Count == 1);
        s.Note(b, 100.1, 130.0, window);
        Check("two plans are still too few", !s.Committed && double.IsNaN(s.Rate));

        // Re-solved every 0.1 s, the ignition held: committed once the window is filled to within one re-solve spacing, not before.
        // Plans 0.125 s apart (exact in binary), so the window's plans and span are exact.
        var held = new CatchIgnitionCommit();
        bool committedEarly = false;
        for (int i = 0; i <= 78; i++)
        {
            held.Note(new object(), 200.0 + 0.125 * i, 215.0, window);
            committedEarly |= held.Committed;
        }
        Check("plans every 0.125 s holding their ignition are not committed before the window (10 s) is filled to within a spacing", !committedEarly, $"{held.WindowSpanS}");
        held.Note(new object(), 200.0 + 0.125 * 79, 215.0, window);
        Check("and are once it is: the time to the ignition falls a second a second (drift 0)",
            held.Committed && Math.Abs(held.Rate) < 1e-9 && held.WindowCount == 80, $"rate {held.Rate} +- {held.RateUncertainty} over {held.WindowSpanS} of {held.WindowCount}");
        Check("its uncertainty is the sampling resolution, one re-solve spacing over the window", Math.Abs(held.RateUncertainty - 0.0125) < 1e-9, $"{held.RateUncertainty}");

        // Lit a constant 5 s ahead: the ignition moves with the clock.
        var slide = new CatchIgnitionCommit();
        for (int i = 0; i <= 160; i++)
            slide.Note(new object(), 300.0 + 0.125 * i, 305.0 + 0.125 * i, window);
        Check("plans each lit 5 s out are SLIDING, not committed (the ignition drifts 1 s a second)",
            !slide.Committed && Math.Abs(slide.Rate - 1.0) < 1e-9 && slide.WindowCount == 81, $"{slide.Rate} over {slide.WindowCount}");
        string text = CatchApproachRules.CatchPlanHoldText(CatchApproachRules.CatchPlanHoldWhy(slide.Committed), slide);
        Check("the hold says what was measured", text.StartsWith("ITS IGNITION NOT COMMITTED: THE TIME TO IT FELL 0.00 s A SECOND (+-0.01") && text.EndsWith(" OVER 10.0 s OF 81 PLANS, NOT ABOUT 1"), text);

        // Drifting at 0.2 s a second with a little scatter: committed; at 0.45 s a second just; at 0.49 the uncertainty takes it past the tolerance.
        var drift = new CatchIgnitionCommit();
        var jitter = new Random(20261129);
        for (int i = 0; i <= 120; i++)
            drift.Note(new object(), 400.0 + 0.1 * i, 410.0 + 0.2 * 0.1 * i + 0.05 * (jitter.NextDouble() - 0.5), window);
        Check("an ignition drifting 0.2 s a second, 5 cm of scatter, is committed", drift.Committed, $"{drift.Rate:F3} +- {drift.RateUncertainty:F3}");
        var halfway = new CatchIgnitionCommit();
        for (int i = 0; i <= 120; i++)
            halfway.Note(new object(), 400.0 + 0.1 * i, 410.0 + 0.45 * 0.1 * i, window);
        Check("an ignition drifting 0.45 s a second is, just: 0.45 + 2 x 0.01 is under CommitRateTolerance (0.5)",
            halfway.Committed, $"{halfway.Rate:F3} +- {halfway.RateUncertainty:F3}");
        var past = new CatchIgnitionCommit();
        for (int i = 0; i <= 120; i++)
            past.Note(new object(), 400.0 + 0.1 * i, 410.0 + 0.49 * 0.1 * i, window);
        Check("an ignition drifting 0.49 s a second is not: 0.49 + 2 x 0.01 is over CommitRateTolerance (0.5)", !past.Committed, $"{past.Rate:F3} +- {past.RateUncertainty:F3}");

        // Logged one a second, the same window: the resolution is a tenth, so only a drift under 0.3 s a second is committed.
        var logged = new CatchIgnitionCommit();
        for (int i = 0; i <= 12; i++)
            logged.Note(new object(), 500.0 + i, 520.0 + 0.25 * i, window);
        Check("plans a second apart drifting 0.25 s a second are committed (0.25 + 2 x 0.1 under 0.5)", logged.Committed, $"{logged.Rate:F3} +- {logged.RateUncertainty:F3}");

        // 18:19:47's last five plans, the ignition jumping 7 s later and back: a fit drift of -0.27, but the scatter is the uncertainty.
        var jumpy = new CatchIgnitionCommit();
        foreach (var (at, ign) in new[] { (74151.79, 74161.28), (74152.80, 74168.16), (74153.81, 74168.04), (74154.86, 74163.56), (74155.86, 74162.23) })
            jumpy.Note(new object(), at, ign, 5.0);
        Check("plans whose ignitions jump about are not committed whatever the fit's drift (18:19:47, 74151.8-74155.9 over a 5 s window)",
            !jumpy.Committed && Math.Abs(jumpy.Rate) < 0.5, $"{jumpy.Rate:F2} +- {jumpy.RateUncertainty:F2}");

        // 2026-11-29 20:50 p4: the standby's plans' ignitions fell 14 s in 2 s (74145.65-74147.79) and then slid along at about 0.8 s a second. Re-solved every
        // 0.12 s in flight (83 plans over 9.9 s), here the plan.csv rows a second apart joined by straight lines at that spacing. At 74154.90 the hold said "FELL 1.56
        // s A SECOND (+-0.15)"; half a second later, the jump leaving the window, the window-wide fit passed through a fall of 1.22 (+-0.14), inside the tolerance by
        // its uncertainty, and the ship was handed over on it (HANDOVER FROM BELLYFLOP at 74155.41, by its ignition). Each half of the window says otherwise.
        {
            var p4 = new CatchIgnitionCommit();
            double[] t = P4Logged.Select(p => p.At).ToArray(), y = P4Logged.Select(p => p.Ignition).ToArray();
            double at = t[0];
            bool heldAt490 = false, rateAt490 = false, wouldPass = false, committedAny = false;
            string at490 = "", at541 = "";
            for (; at <= 74155.41 + 1e-9; at += 0.12)
            {
                p4.Note(new object(), at, Interp(t, y, at), CatchApproachRules.CommitWindowLeads * 5.0);
                if (Math.Abs(at - 74154.90) < 0.06)
                {
                    heldAt490 = !p4.Committed;
                    rateAt490 = Math.Abs(1.0 - p4.Rate - 1.56) < 0.05 && Math.Abs(p4.RateUncertainty - 0.15) < 0.02;
                    at490 = FormattableString.Invariant($"fell {1.0 - p4.Rate:F2} +- {p4.RateUncertainty:F2}");
                }
                if (at > 74155.30)
                {
                    wouldPass |= Math.Abs(p4.Rate) + CatchApproachRules.CommitSigmas * p4.RateUncertainty <= CatchApproachRules.CommitRateTolerance;
                    at541 = FormattableString.Invariant($"fell {1.0 - p4.Rate:F2} +- {p4.RateUncertainty:F2}; halves {1.0 - p4.OlderRate:F2} +- {p4.OlderRateUncertainty:F2}, {1.0 - p4.NewerRate:F2} +- {p4.NewerRateUncertainty:F2}");
                }
                committedAny |= p4.Committed;
            }
            Check("p4 (20:50): the reconstruction reads the hold's own numbers at 74154.90 (fell 1.56 s a second +-0.15), not committed", heldAt490 && rateAt490, at490);
            Check("p4 (20:50): by the hand-over at 74155.41 the window-wide drift alone passes (the hand-over that was flown)", wouldPass, at541);
            Check("p4 (20:50): its halves do not drift alike, so it is NOT committed at any plan through the flown hand-over", !committedAny && !p4.Steady, at541);
            string said = CatchApproachRules.CatchPlanHoldText(CatchApproachRules.CatchPlanHoldWhy(p4.Committed), p4);
            Check("p4 (20:50): the hold says the halves", said.Contains(", NOT STEADY: ") && said.EndsWith(" OVER THE NEWER"), said);
        }

        jumpy.Note(new object(), 74150.0, 74160.0, 5.0);
        Check("a plan older than the newest (a restarted standby's) starts the history again", !jumpy.Committed && jumpy.Count == 1);
        jumpy.Reset();
        Check("Reset clears it", jumpy.Count == 0 && !jumpy.Committed && double.IsNaN(jumpy.Rate));
        jumpy.Note(new object(), 100.0, double.NaN, 5.0);
        Check("a plan with no ignition is not committed", !jumpy.Committed);
    }

    private static void CatchPlanHoldRules()
    {
        Check("a committed plan is held by nothing", CatchApproachRules.CatchPlanHoldWhy(true) == CatchPlanHold.None);
        Check("an uncommitted plan is held UNCOMMITTED", CatchApproachRules.CatchPlanHoldWhy(false) == CatchPlanHold.Uncommitted);
        Check("the window is twice the lead, the tolerance the midpoint between committed and sliding, two uncertainties inside it",
            CatchApproachRules.CommitWindowLeads == 2.0 && CatchApproachRules.CommitRateTolerance == 0.5 && CatchApproachRules.CommitSigmas == 2.0);
        string few = CatchApproachRules.CatchPlanHoldText(CatchPlanHold.Uncommitted, new CatchIgnitionCommit());
        Check("too few plans say so", few == "ITS IGNITION NOT COMMITTED: 0 PLANS OVER 0.0 s, TOO FEW TO TELL", few);
        Check("nothing held says nothing", CatchApproachRules.CatchPlanHoldText(CatchPlanHold.None, new CatchIgnitionCommit()) == "");
    }

    /// <summary>The backstops still hand a catch over when the plan's own rules are held: a genuinely needed early hand-over still comes.</summary>
    private static void CatchHandoverGuardBackstops()
    {
        const double end = 180.0, lead = 5.0, impact = 12.0;
        double inf = double.PositiveInfinity;
        var rng = new Random(20261129);
        bool same = true, landing = true;
        for (int i = 0; i < 2000; i++)
        {
            double now = rng.NextDouble() * 60, ign = rng.NextDouble() * 60, e = rng.NextDouble() * 60, turn = rng.NextDouble() < 0.3 ? inf : rng.NextDouble() * 60;
            double l = rng.NextDouble() * 8, im = rng.NextDouble() * 15;
            bool low = rng.NextDouble() < 0.5;
            var was = CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, true, low);
            same &= was == CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, true, low, CatchApproachRules.CatchMarginHandoverLeadMaxS, true);
            // A landing that is not a catch: the commitment changes nothing.
            var ground = CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, false, low);
            landing &= ground == CatchApproachRules.HandoverDue(now, ign, l, e, im, turn, false, low, CatchApproachRules.CatchMarginHandoverLeadMaxS, rng.NextDouble() < 0.5);
        }
        Check("a catch on a committed plan is handed over exactly as before the 2026-11-29 guards", same);
        Check("a landing that is not a catch is handed over exactly as before, committed or not", landing);

        const double marginMax = CatchApproachRules.CatchMarginHandoverLeadMaxS;
        (double d, HandoverReason r) = CatchApproachRules.HandoverDue(150, 158, lead, end, impact, inf, true, true, marginMax, false);
        Check("GENUINELY NEEDED: a catch whose margin runs low 8 s before its ignition, 30 s before bellyflop's ground, on an uncommitted plan, is handed over now",
            r == HandoverReason.CatchMargin && d == 150, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(168, 190, lead, end, impact, inf, true, false, marginMax, false);
        Check("an uncommitted plan is handed over at bellyflop's ground less THREE-DOF TAKEOVER BEFORE IMPACT (12 s)", r == HandoverReason.Impact && d == 168, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(160, 165, lead, end, impact, inf, true, false, marginMax, true);
        Check("a committed plan lit 15 s before bellyflop's ground is handed over at its ignition less the lead", r == HandoverReason.Ignition && d == 160, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(160, 165, lead, end, impact, inf, true, false, marginMax, false);
        Check("an uncommitted one waits for bellyflop's ground less the lead", r == HandoverReason.None && d == 168, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(150, 152, lead, end, impact, inf, true, false, marginMax, true);
        Check("a committed plan lit 28 s before bellyflop's ground is handed over by its ignition: no fixed floor", r == HandoverReason.Ignition && d == 147, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(158, 172, lead, end, impact, 157, true, false, marginMax, true);
        Check("a committed plan's turn-away hands over", r == HandoverReason.TurnAway && d == 157, $"{r} {d}");
        (d, r) = CatchApproachRules.HandoverDue(158, 172, lead, end, impact, 157, true, false, marginMax, false);
        Check("an uncommitted plan's turn-away waits too", r == HandoverReason.None && d == 168, $"{r} {d}");
    }

    /// <summary>One logged standby plan: node 0's time, its ignition, and when the hand-over could first read it (NaN: 0.1 s after node 0, as a re-solve publishes).</summary>
    private readonly record struct GuardPlan(double At, double Ignition, double PublishedAt = double.NaN, bool Restarts = false);

    private sealed record GuardReplay(string Name, double Ground, GuardPlan[] Plans, double HandedAt, string Expect);

    private static GuardPlan[] Logged(params (double At, double Ignition)[] plans) => plans.Select(p => new GuardPlan(p.At, p.Ignition)).ToArray();

    // 2026-11-29 20:50 p4's standby plans as plan.csv logged them (node 0's time, the ignition), one a second; bellyflop's ground 27 s after the 74155.41 hand-over.
    private static readonly GuardPlan[] P4Logged = Logged((74143.59, 74171.49), (74144.60, 74170.03), (74145.65, 74168.67), (74146.67, 74161.85), (74147.79, 74154.17),
        (74148.87, 74154.23), (74149.92, 74156.12), (74150.97, 74157.34), (74152.02, 74158.23), (74153.09, 74159.16), (74154.15, 74160.10), (74155.26, 74160.28));

    // Straight lines through (t, y), held at the ends.
    private static double Interp(double[] t, double[] y, double at)
    {
        if (at <= t[0])
            return y[0];
        for (int i = 1; i < t.Length; i++)
            if (at <= t[i])
                return y[i - 1] + (y[i] - y[i - 1]) * (at - t[i - 1]) / (t[i] - t[i - 1]);
        return y[^1];
    }

    // p4's plans at the flight's re-solve spacing (0.12 s), joined as above; the last at the last logged plan.
    private static GuardPlan[] P4AtFlightSpacing() => AtFlightSpacing(P4Logged);

    // Logged plans (plan.csv, about a second apart) at the flight's re-solve spacing (0.12 s), joined by straight lines; the last at the last logged plan.
    private static GuardPlan[] AtFlightSpacing(GuardPlan[] logged)
    {
        double[] t = logged.Select(p => p.At).ToArray(), y = logged.Select(p => p.Ignition).ToArray();
        var plans = new List<GuardPlan>();
        for (double at = t[0]; at <= t[^1] + 1e-9; at += 0.12)
            plans.Add(new GuardPlan(at, Interp(t, y, at)));
        return plans.ToArray();
    }

    private static void CatchHandoverGuardReplays()
    {
        // 17:32:25's standby to its hand-over; then, as the standby probe now does, the probe's plan put in where the flight's landed (74159.72; its node 0 74157.23,
        // lit 74174.40) and the committed-ignition history started again on it, its re-solves holding the ignition at 74172.48 as the flight's did after it.
        GuardPlan[] p1732 = Logged((74135.50, 74168.48), (74136.56, 74169.22), (74137.64, 74165.55), (74138.72, 74162.44), (74139.79, 74164.12), (74140.84, 74164.62),
            (74141.90, 74162.52), (74142.94, 74157.38), (74143.98, 74152.82), (74145.06, 74151.99), (74146.07, 74152.59), (74147.08, 74151.85), (74148.10, 74153.06),
            (74149.17, 74156.81), (74150.20, 74159.77), (74151.24, 74159.18), (74152.27, 74157.16), (74153.36, 74158.93), (74154.43, 74159.49), (74155.48, 74161.29),
            (74156.54, 74162.13));
        // And put in late, 8 s before its ignition (less than the window and the lead): its NO LATER IGNITION commits it at once, so it is still handed over the lead
        // before its own ignition, not by bellyflop's ground after that ignition (the 2026-11-29 review's finding 3).
        GuardPlan[] p1732Late = p1732.Concat([new GuardPlan(74164.40, 74172.48, 74164.50, Restarts: true)]).Concat(Logged((74165.08, 74172.48), (74166.14, 74172.48),
            (74167.16, 74172.48), (74168.21, 74172.48), (74169.28, 74172.48))).ToArray();
        GuardPlan[] p1732Probe = p1732.Concat([new GuardPlan(74157.23, 74174.40, 74159.72, Restarts: true)]).Concat(Logged((74160.76, 74172.48), (74161.89, 74172.48),
            (74162.88, 74172.48), (74164.01, 74172.48), (74165.08, 74172.48), (74166.14, 74172.48), (74167.16, 74172.48), (74168.21, 74172.48), (74169.28, 74172.48))).ToArray();
        var flights = new[]
        {
            new GuardReplay("18:19:47", 74157.71 + 20.0, Logged((74133.10, 74167.89), (74134.08, 74173.36), (74135.09, 74174.06), (74136.09, 74169.75),
                (74137.17, 74152.88), (74138.24, 74143.49), (74139.32, 74144.12), (74140.40, 74146.42), (74141.44, 74146.08), (74142.51, 74147.37), (74143.59, 74148.63),
                (74144.63, 74150.62), (74145.63, 74152.65), (74146.61, 74153.53), (74147.66, 74154.48), (74148.68, 74153.52), (74149.72, 74154.24), (74150.75, 74155.75),
                (74151.79, 74161.28), (74152.80, 74168.16), (74153.81, 74168.04), (74154.86, 74163.56), (74155.86, 74162.23)), 74157.71, "slides"),
            new GuardReplay("18:43:58", 74158.94 + 23.0, Logged((74136.76, 74170.65), (74137.73, 74178.03), (74138.75, 74178.24), (74139.75, 74178.15),
                (74140.92, 74176.97), (74141.94, 74169.33), (74142.98, 74172.24), (74144.03, 74168.21), (74145.04, 74166.67), (74146.13, 74156.96), (74147.12, 74154.09),
                (74148.14, 74154.39), (74149.14, 74154.33), (74150.20, 74155.51), (74151.25, 74156.10), (74152.41, 74156.99), (74153.47, 74158.42), (74154.55, 74159.77),
                (74155.62, 74163.17), (74156.67, 74168.21), (74157.67, 74166.54), (74158.67, 74163.72)), 74158.94, "slides"),
            new GuardReplay("18:21:39", 74168.39 + 12.0, Logged((74136.01, 74167.84), (74137.07, 74166.41), (74138.20, 74164.47), (74139.35, 74161.73),
                (74140.47, 74157.61), (74141.60, 74154.01), (74142.63, 74152.90), (74143.84, 74154.71), (74144.97, 74155.81), (74146.00, 74156.11), (74147.01, 74156.19),
                (74148.01, 74158.38), (74149.03, 74162.78), (74150.21, 74157.07), (74151.34, 74159.76), (74152.53, 74159.61), (74153.51, 74160.07), (74154.64, 74162.67),
                (74155.65, 74166.10), (74156.67, 74168.99), (74157.69, 74168.97), (74158.70, 74169.10), (74159.77, 74169.83), (74161.20, 74170.97), (74162.25, 74172.64),
                (74163.33, 74173.79), (74164.50, 74174.99), (74165.68, 74175.43), (74166.80, 74176.50), (74167.84, 74176.20)), 74168.39, "impact"),
            new GuardReplay("17:32:25", 74157.12 + 24.0, p1732, 74157.12, "slides"),
            new GuardReplay("17:32:25 with the probe's plan", 74157.12 + 24.0, p1732Probe, 74157.12, "probe"),
            new GuardReplay("17:32:25 with the probe's plan put in 8 s before its ignition", 74157.12 + 24.0, p1732Late, 74157.12, "probe"),
            new GuardReplay("20:50 p4 (plan.csv, a second apart)", 74155.41 + 27.0, P4Logged, 74155.41, "slides"),
            new GuardReplay("20:50 p4 (at the flight's 0.12 s re-solve spacing)", 74155.41 + 27.0, P4AtFlightSpacing(), 74155.41, "slides"),
            new GuardReplay("15:01", 74178.64, Logged((74136.35, 74172.15), (74137.37, 74176.71), (74138.42, 74173.79), (74139.45, 74165.50), (74140.48, 74166.64),
                (74141.51, 74148.01), (74142.24, 74147.26)), 74142.36, "slides"),
            new GuardReplay("15:09", 74179.94, Logged((74135.34, 74167.63), (74136.35, 74162.61), (74137.36, 74155.36), (74138.37, 74151.29), (74139.42, 74146.45),
                (74140.50, 74146.01), (74141.51, 74147.29), (74142.51, 74148.00), (74142.87, 74147.99)), 74142.99, "slides"),
            new GuardReplay("15:11", 74181.03, Logged((74136.38, 74169.81), (74137.46, 74173.26), (74138.47, 74174.82), (74139.52, 74172.97), (74140.52, 74171.83),
                (74141.59, 74169.00), (74142.60, 74166.75), (74143.65, 74169.44), (74144.65, 74172.26), (74145.67, 74166.45), (74146.74, 74157.55), (74147.78, 74153.38),
                (74148.32, 74153.41)), 74148.41, "slides"),
            new GuardReplay("13:20", 74182.04, Logged((74136.33, 74169.54), (74137.34, 74170.90), (74138.42, 74171.36), (74139.49, 74171.15), (74140.56, 74171.33),
                (74141.60, 74171.42), (74142.61, 74170.91), (74143.70, 74171.14), (74144.73, 74171.37), (74145.75, 74171.28), (74146.80, 74171.40), (74147.88, 74172.63),
                (74148.89, 74172.97), (74149.97, 74173.19), (74151.06, 74173.42), (74152.12, 74174.40), (74153.18, 74174.48), (74154.21, 74174.78), (74155.25, 74174.66),
                (74156.34, 74174.67), (74157.42, 74174.67), (74158.50, 74174.65), (74159.59, 74174.70), (74160.64, 74174.49), (74161.75, 74174.90), (74162.76, 74174.67),
                (74163.78, 74175.09), (74164.80, 74175.05), (74165.81, 74174.85), (74166.82, 74174.68), (74167.86, 74174.62), (74168.90, 74175.14), (74169.94, 74175.61),
                (74170.04, 74175.74)), 74170.14, "as flown"),
            new GuardReplay("09:08", 74174.96 + 20.0, Logged((74151.19, 74183.63), (74152.65, 74182.78), (74154.01, 74182.74), (74155.07, 74180.13), (74156.43, 74178.34),
                (74157.57, 74177.84), (74158.62, 74178.19), (74159.63, 74177.73), (74160.65, 74177.40), (74161.74, 74177.54), (74162.78, 74177.62), (74163.85, 74177.83),
                (74164.95, 74177.86), (74166.05, 74177.71), (74167.15, 74177.98), (74168.19, 74178.62), (74169.29, 74178.76), (74170.37, 74178.89), (74171.47, 74179.37),
                (74172.59, 74179.53), (74173.61, 74179.70), (74174.72, 74179.96)), 74174.96, "as flown"),
            new GuardReplay("09:12", 74179.60 + 15.0, Logged((74149.99, 74183.79), (74150.96, 74183.35), (74152.16, 74183.27), (74153.26, 74183.56), (74154.45, 74183.51),
                (74155.60, 74183.37), (74156.84, 74183.20), (74158.00, 74183.32), (74159.10, 74183.33), (74160.21, 74183.29), (74161.32, 74183.44), (74162.42, 74183.55),
                (74163.51, 74183.53), (74164.92, 74183.19), (74166.02, 74183.58), (74167.13, 74183.32), (74168.30, 74183.25), (74169.36, 74183.25), (74170.36, 74183.32),
                (74171.38, 74183.32), (74172.40, 74183.42), (74173.42, 74183.49), (74174.47, 74183.63), (74175.52, 74183.97), (74176.59, 74184.09), (74177.67, 74184.25),
                (74178.68, 74184.38), (74179.51, 74184.60)), 74179.60, "as flown"),
            new GuardReplay("10:51", 74159.20 + 21.0, Logged((74135.76, 74165.40), (74136.75, 74164.16), (74137.95, 74159.64), (74139.09, 74160.00), (74140.40, 74158.65),
                (74141.52, 74158.98), (74142.56, 74159.43), (74143.61, 74159.75), (74144.65, 74159.29), (74145.69, 74158.78), (74146.73, 74159.24), (74147.77, 74159.24),
                (74148.81, 74159.90), (74149.85, 74159.75), (74150.90, 74160.52), (74151.93, 74161.18), (74152.97, 74161.61), (74154.04, 74162.32), (74155.13, 74162.40),
                (74156.20, 74163.00), (74157.27, 74163.84), (74158.33, 74164.54), (74159.08, 74164.10)), 74159.20, "drifts"),
        };
        // THE AS-FLOWN HAND-OVERS AT THE FLIGHT'S RE-SOLVE SPACING too: the committed-ignition rule's steadiness test must keep them there as well, not only on rows a
        // second apart whose coarse sampling floor makes any two halves agree (the 2026-11-29 review's finding 1: 09:12 was lost at 0.12 s).
        flights = flights.Concat(flights.Where(f => f.Expect == "as flown").Select(f => f with { Name = f.Name + " (at the flight's 0.12 s re-solve spacing)", Plans = AtFlightSpacing(f.Plans) }))
            .ToArray();
        foreach (GuardReplay f in flights)
        {
            (double oldAt, HandoverReason oldWhy, double newAt, HandoverReason newWhy, double ignAt) = ReplayGuard(f, continued: false);
            (_, _, double contAt, HandoverReason contWhy, double contIgn) = ReplayGuard(f, continued: true);
            Console.WriteLine(FormattableString.Invariant(
                $"  {f.Name}: flown hand-over {f.Ground - f.HandedAt:F1} s before bellyflop's ground; the rule before the guards {(double.IsFinite(oldAt) ? $"{f.Ground - oldAt:F1} s ({oldWhy})" : "none")}; committed-ignition rule through the flown hand-over {(double.IsFinite(newAt) ? $"{f.Ground - newAt:F1} s ({newWhy}, {ignAt - newAt:F1} s to the ignition)" : "none")}; continued {(double.IsFinite(contAt) ? $"{f.Ground - contAt:F1} s ({contWhy}, {contIgn - contAt:F1} s to the ignition)" : "none")}"));
            switch (f.Expect)
            {
                case "slides":
                    Check($"{f.Name}: the logged plans reproduce an early hand-over by the ignition through the rule before the guards",
                        oldWhy == HandoverReason.Ignition && oldAt <= f.HandedAt + 1e-9, $"{f.Ground - oldAt:F2} s {oldWhy}");
                    Check($"{f.Name}: SLIDING PLANS, no hand-over on them through the flown hand-over", !double.IsFinite(newAt), $"{f.Ground - newAt:F2} s {newWhy}");
                    Check($"{f.Name}: continued on plans sliding at the handed plan's lead, handed over only by bellyflop's ground less the lead (12 s, to the 0.05 s step)",
                        contWhy == HandoverReason.Impact && Math.Abs(f.Ground - contAt - 12.0) < 0.06, $"{f.Ground - contAt:F2} s {contWhy}");
                    break;
                case "impact":
                    Check($"{f.Name}: handed over as flown, by bellyflop's ground less the lead, at the flown hand-over (to the 0.05 s step)",
                        newWhy == HandoverReason.Impact && Math.Abs(newAt - f.HandedAt) < 0.06, $"{f.Ground - newAt:F2} s {newWhy} at {newAt:F2}");
                    break;
                case "probe":
                    Check($"{f.Name}: no hand-over on the sliding plans before the probe's; then by the probe's plan's own ignition, the lead (5 s) before it, before bellyflop's ground less the lead",
                        contWhy == HandoverReason.Ignition && contAt > f.HandedAt && Math.Abs(contIgn - contAt - 5.0) < 0.06 && f.Ground - contAt > 12.0,
                        $"{f.Ground - contAt:F2} s {contWhy}, {contIgn - contAt:F2} s to the ignition {contIgn:F2}");
                    break;
                case "as flown":
                    Check($"{f.Name}: handed over where the rule before the guards did, for the same reason",
                        double.IsFinite(oldAt) && Math.Abs(newAt - oldAt) < 1e-9 && newWhy == oldWhy, $"was {f.Ground - oldAt:F2} s {oldWhy}, now {f.Ground - newAt:F2} s {newWhy}");
                    break;
                case "drifts":
                    // 10:51's ignition drifted later at about 0.5 s a second over its last 10 s: halfway to sliding, not committed. The probe replaced its plan after the
                    // hand-over; the standby probe now runs before it. Said, and checked as the rule now has it.
                    Check($"{f.Name}: its ignition drifting about half a second a second, it is not handed over by its plan through the flown hand-over",
                        !double.IsFinite(newAt), $"{f.Ground - newAt:F2} s {newWhy}");
                    break;
            }
        }
    }

    /// <summary>
    /// One replay: each plan readable from its PublishedAt (0.1 s after node 0 when NaN), read on 0.05 s steps while no older than BellyflopHandoverPlanAgeS (2.5 s),
    /// noted once into CatchIgnitionCommit over two 5 s leads (a plan that Restarts starts its history again, as a probe's plan put in on the standby does, and is
    /// committed from then on by its NO LATER IGNITION, as GuidanceWindow.StepBellyflopTouchdown takes Ksa6DofGuidance.IgnitionCapArmed); no
    /// margin and no turn-away (not logged). The rule before the guards (HandoverDue's defaults) and the committed-ignition rule, through the flown hand-over, or with
    /// <paramref name="continued"/> to bellyflop's ground, past the last logged plan on plans re-solved every 0.1 s that keep its lead (sliding, as the handed plans
    /// of 15:09 and 18:19:47 did). The ignition of the plan the rule handed over on is returned too.
    /// </summary>
    private static (double OldAt, HandoverReason OldWhy, double NewAt, HandoverReason NewWhy, double Ignition) ReplayGuard(GuardReplay f, bool continued)
    {
        const double lead = 5.0, impact = 12.0, step = 0.05, publishS = 0.1, ageS = 2.5;
        var plans = f.Plans.ToList();
        if (continued && f.Expect != "probe")
        {
            GuardPlan last = plans[^1];
            for (double at = last.At + 0.1; at < f.Ground; at += 0.1)
                plans.Add(new GuardPlan(at, at + (last.Ignition - last.At)));
        }
        var commit = new CatchIgnitionCommit();
        double oldAt = double.PositiveInfinity, newAt = double.PositiveInfinity, ignition = double.NaN;
        HandoverReason oldWhy = HandoverReason.None, newWhy = HandoverReason.None;
        double end = continued ? f.Ground : f.HandedAt + step + 1e-6;
        double Readable(GuardPlan p) => double.IsNaN(p.PublishedAt) ? p.At + publishS : p.PublishedAt;
        int i = -1;
        bool armed = false;
        for (double now = plans[0].At + publishS; now <= end; now += step)
        {
            while (i + 1 < plans.Count && Readable(plans[i + 1]) <= now + 1e-9)
            {
                i++;
                if (plans[i].Restarts)
                {
                    commit.Reset();
                    armed = true;
                }
                commit.Note(plans[i], plans[i].At, plans[i].Ignition, CatchApproachRules.CommitWindowLeads * lead);
            }
            if (i < 0 || now - plans[i].At > ageS)
                continue;
            GuardPlan plan = plans[i];
            if (!double.IsFinite(oldAt) && now <= f.HandedAt + step + 1e-6)
            {
                (double d0, HandoverReason r0) = CatchApproachRules.HandoverDue(now, plan.Ignition, lead, f.Ground, impact, double.PositiveInfinity, true, false);
                if (now >= d0)
                    (oldAt, oldWhy) = (now, r0);
            }
            (double d, HandoverReason r) = CatchApproachRules.HandoverDue(now, plan.Ignition, lead, f.Ground, impact, double.PositiveInfinity, true, false,
                CatchApproachRules.CatchMarginHandoverLeadMaxS, commit.Committed || armed);
            if (now >= d)
            {
                (newAt, newWhy, ignition) = (now, r, plan.Ignition);
                break;
            }
        }
        return (oldAt, oldWhy, newAt, newWhy, ignition);
    }
}
