using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Features.Ui.Logic;

// A CATCH FROM A RETRO BURN (CatchApproachRules.RetroTouchdownTakes, RetroStandbyDue, RetroCatchHandoverDue; LandChain.CatchNote): entry guidance's glide hands a
// catch to touchdown guidance before any engine lights, as bellyflop does, on the same hand-over rule, with the glide's own ignition as one more backstop; the
// LAND page says whether the path it shows ends on the catch.
internal static partial class Program
{
    private static void CatchRetroChecks()
    {
        CatchRetroSwitches();
        CatchRetroStandbyStart();
        CatchRetroHandover();
        CatchRetroPathNote();
    }

    private static void CatchRetroSwitches()
    {
        Check("a landing keeps the switch as set: off flies entry guidance's own burn", !CatchApproachRules.RetroTouchdownTakes(false, false) && CatchApproachRules.RetroTouchdownTakes(true, false));
        Check("a catch is always taken by touchdown before ignition, whatever the switch", CatchApproachRules.RetroTouchdownTakes(false, true) && CatchApproachRules.RetroTouchdownTakes(true, true));
    }

    private static void CatchRetroStandbyStart()
    {
        // The glide lights at 138 s and reaches its ground at 145 s (a booster's 7 s burn); TOUCHDOWN PREPARES 15 s, TOUCHDOWN FROM 45 s.
        const double ignition = 138.0, end = 145.0, prepare = 15.0, from = 45.0;
        Check("a landing's standby starts TOUCHDOWN PREPARES before the glide's ignition, not before",
            !CatchApproachRules.RetroStandbyDue(122.9, ignition, end, prepare, false, from) && CatchApproachRules.RetroStandbyDue(123.0, ignition, end, prepare, false, from));
        Check("a landing's standby is not started by TOUCHDOWN FROM: that is a catch's (and bellyflop's)",
            !CatchApproachRules.RetroStandbyDue(110.0, ignition, end, prepare, false, from));
        Check("a catch's standby starts TOUCHDOWN FROM before the glide's ground, as bellyflop's, 37 s before its ignition here",
            !CatchApproachRules.RetroStandbyDue(99.9, ignition, end, prepare, true, from) && CatchApproachRules.RetroStandbyDue(100.0, ignition, end, prepare, true, from));
        Check("a catch whose glide burn is longer than TOUCHDOWN FROM less TOUCHDOWN PREPARES starts on the ignition rule, the earlier",
            CatchApproachRules.RetroStandbyDue(50.0, 60.0, 120.0, prepare, true, from) && !CatchApproachRules.RetroStandbyDue(44.0, 60.0, 120.0, prepare, true, from));
        Check("a plan with no ground starts a catch's standby on the ignition rule alone",
            !CatchApproachRules.RetroStandbyDue(100.0, ignition, double.NaN, prepare, true, from) && CatchApproachRules.RetroStandbyDue(123.0, ignition, double.NaN, prepare, true, from));
    }

    private static void CatchRetroHandover()
    {
        // Touchdown's plan lights at 130 s; the glide lights at 140 s and reaches its ground at 147 s. THREE-DOF TAKEOVER BEFORE IGNITION 5 s, BEFORE IMPACT 12 s.
        const double lead = 5.0, impact = 12.0, never = double.PositiveInfinity, marginMax = CatchApproachRules.CatchMarginHandoverLeadMaxS;
        (double d, HandoverReason r) = CatchApproachRules.RetroCatchHandoverDue(120.0, 130.0, lead, 140.0, 147.0, impact, never, false, marginMax, committed: true);
        Check("a committed catch is due at its touchdown plan's ignition less the lead, as under bellyflop", d == 125.0 && r == HandoverReason.None, $"{d} {r}");
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(125.0, 130.0, lead, 140.0, 147.0, impact, never, false, marginMax, committed: true);
        Check("and hands over there by its ignition", d == 125.0 && r == HandoverReason.Ignition, $"{d} {r}");
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(120.0, 130.0, lead, 140.0, 147.0, impact, 121.0, false, marginMax, committed: false);
        Check("an uncommitted catch holds its plan's rules, the turn-away too: due at the glide's ground less the lead", d == 135.0 && r == HandoverReason.None, $"{d} {r}");
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(135.0, 130.0, lead, 140.0, 147.0, impact, 121.0, false, marginMax, committed: false);
        Check("which the hold never holds", d == 135.0 && r == HandoverReason.Impact, $"{d} {r}");
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(121.0, 130.0, lead, 140.0, 147.0, impact, never, true, marginMax, committed: false);
        Check("a margin run low within the lead's maximum of the ignition hands over now, uncommitted or not", d == 121.0 && r == HandoverReason.CatchMargin, $"{d} {r}");

        // A ship's long glide burn after an orbital entry: the glide lights at 125 s for its ground at 147 s, before the ground's backstop.
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(110.0, 150.0, lead, 125.0, 147.0, impact, never, false, marginMax, committed: false);
        Check("a glide that would light its own burn first is a backstop: due at its ignition less the lead", d == 120.0 && r == HandoverReason.None, $"{d} {r}");
        (d, r) = CatchApproachRules.RetroCatchHandoverDue(120.0, 150.0, lead, 125.0, 147.0, impact, never, false, marginMax, committed: false);
        Check("and hands over there, uncommitted: a catch is never left to the glide's own burn", d == 120.0 && r == HandoverReason.GlideIgnition, $"{d} {r}");

        // A booster's short burn, and no glide ignition at all: bellyflop's rule exactly, at every moment.
        bool same = true;
        foreach (bool committed in new[] { true, false })
            foreach (bool margin in new[] { true, false })
                for (double now = 100.0; now <= 150.0; now += 0.5)
                {
                    (double a, HandoverReason ar) = CatchApproachRules.HandoverDue(now, 130.0, lead, 147.0, impact, 128.0, true, margin, marginMax, committed);
                    (double b, HandoverReason br) = CatchApproachRules.RetroCatchHandoverDue(now, 130.0, lead, 140.0, 147.0, impact, 128.0, margin, marginMax, committed);
                    (double c, HandoverReason cr) = CatchApproachRules.RetroCatchHandoverDue(now, 130.0, lead, double.NaN, 147.0, impact, 128.0, margin, marginMax, committed);
                    same &= a == b && ar == br && a == c && ar == cr;
                }
        Check("a glide burn shorter than the impact lead (a booster's), or none, hands a catch over on bellyflop's rule exactly", same);
    }

    private static void CatchRetroPathNote()
    {
        static string Path(ChainStep[] steps) => string.Join(">", steps.Select(s => s.Text));
        ChainStep[] boostback = LandChain.For(LandWay.Boostback, LandSolver.Entry, CraftSituation.FallingAir, true);
        ChainStep[] retro = LandChain.For(LandWay.Glide, LandSolver.Entry, CraftSituation.FallingAir, true, flip: false);
        ChainStep[] flip = LandChain.For(LandWay.Glide, LandSolver.Entry, CraftSituation.FallingAir, true, flip: true);
        ChainStep[] orbitRetro = LandChain.For(LandWay.FromOrbit, LandSolver.Touchdown, CraftSituation.Orbit, true, flip: false);
        ChainStep[] here = LandChain.For(LandWay.FromHere, LandSolver.Touchdown, CraftSituation.FallingAir, true);
        ChainStep[] gfold = LandChain.For(LandWay.FromHere, LandSolver.Gfold, CraftSituation.FallingNoAir, false);
        foreach ((string name, ChainStep[] steps) in new[] { ("a boostback's retro glide", boostback), ("RETRO BURN", retro), ("FLIP LANDING", flip), ("an orbital entry's retro burn", orbitRetro), ("LAND NOW's touchdown", here) })
        {
            LandVerdict v = LandChain.CatchNote(steps, "OLIT-1");
            Check($"a catch on {name} ({Path(steps)}) is said to end on the catch", v.Severity == Severity.Info && v.Text.StartsWith("CATCH AT OLIT-1:", StringComparison.Ordinal)
                && v.Text.Contains("ENDS ON THE CATCH", StringComparison.Ordinal), v.Text);
        }
        LandVerdict g = LandChain.CatchNote(gfold, "OLIT-1");
        Check($"a catch on a path that ends in G-FOLD or HOVER ({Path(gfold)}) is warned it cannot catch", g.Severity == Severity.Warning && g.Text.Contains("CANNOT CATCH", StringComparison.Ordinal)
            && g.Text.Contains(gfold[^1].Text, StringComparison.Ordinal), g.Text);
        ChainStep[] crash = LandChain.For(LandWay.FromHere, LandSolver.Entry, CraftSituation.FallingNoAir, false);
        Check($"a catch on a path that ends in a crash ({Path(crash)}) is warned", LandChain.CatchNote(crash, "OLIT-1").Severity == Severity.Warning);
        Check("nothing without a catch, or without a path (HOVER)",
            LandChain.CatchNote(retro, null!).Text.Length == 0 && LandChain.CatchNote(retro, "").Text.Length == 0
            && LandChain.CatchNote(LandChain.For(LandWay.Hover, LandSolver.Touchdown, CraftSituation.FallingAir, true), "OLIT-1").Text.Length == 0);
    }
}
