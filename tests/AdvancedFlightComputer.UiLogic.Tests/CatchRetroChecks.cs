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
        CatchRetroNoPlan();
        CatchRetroKeep();
        CatchRetroPathNote();
        CatchAlongAxis();
    }

    // ALONG THE CATCH AXIS (2026-12-13, the user: "it should approach / burn almost entirely along the catch axis for catches"): the late glide's cap, the approach
    // gate at the glide's ignition and touchdown's axis cone, retro-glide catches only, each with its harness switch; the burn-tilt experiment off unless asked.
    private static void CatchAlongAxis()
    {
        double nan = double.NaN;
        Check("the late glide cap: 2.5 deg for a retro catch, none for a glide that is not a catch",
            CatchApproachRules.RetroLateAlphaDegFor(true, nan) == 2.5 && CatchApproachRules.RetroLateAlphaDegFor(false, nan) == 0.0
            && CatchApproachRules.RetroLateAlphaDegFor(false, 4.0) == 0.0);
        Check("AFC_X_GLIDE_LATE_AOA sets it, 0 turns it off; _BELOW sets where it applies in full (5 km unset or 0)",
            CatchApproachRules.RetroLateAlphaDegFor(true, 4.0) == 4.0 && CatchApproachRules.RetroLateAlphaDegFor(true, 0.0) == 0.0
            && CatchApproachRules.RetroLateAlphaBelowMFor(nan) == 5000.0 && CatchApproachRules.RetroLateAlphaBelowMFor(0.0) == 5000.0
            && CatchApproachRules.RetroLateAlphaBelowMFor(6500.0) == 6500.0);
        Check("the approach gate: on for a retro catch at 15 m/s, off for anything else or with AFC_X_GLIDE_GATE=0",
            CatchApproachRules.RetroGateFor(true, false, nan) == (true, 15.0) && !CatchApproachRules.RetroGateFor(false, false, nan).On
            && !CatchApproachRules.RetroGateFor(true, true, nan).On);
        Check("AFC_X_GLIDE_GATE_MS sets the dead band; _W the weight (1e3 unset, 0 allocates nothing)",
            CatchApproachRules.RetroGateFor(true, false, 25.0).SpeedMs == 25.0 && CatchApproachRules.RetroGateWeightFor(nan) == 1e3
            && CatchApproachRules.RetroGateWeightFor(0.0) == 0.0 && CatchApproachRules.RetroGateWeightFor(300.0) == 300.0);
        Check("the gate and line from the hand-over: the hand-over's lead for a retro catch; 0 (ignition alone) for anything else, with AFC_X_GLIDE_GATE_LEAD=0 or no lead",
            CatchApproachRules.RetroGateLeadSFor(true, false, 5.0) == 5.0 && CatchApproachRules.RetroGateLeadSFor(false, false, 5.0) == 0.0
            && CatchApproachRules.RetroGateLeadSFor(true, true, 5.0) == 0.0 && CatchApproachRules.RetroGateLeadSFor(true, false, nan) == 0.0
            && CatchApproachRules.RetroGateLeadSFor(true, false, -1.0) == 0.0);
        Check("the approach funnel (off by default since 2026-12-14, the caller's switch): when switched on, 15 m/s under 3.5 km, 25 m/s a km above; off for anything else",
            CatchApproachRules.RetroFunnelFor(true, false, nan, nan, nan) == (true, 15.0, 3500.0, 0.025)
            && !CatchApproachRules.RetroFunnelFor(false, false, nan, nan, nan).On && !CatchApproachRules.RetroFunnelFor(true, true, nan, nan, nan).On);
        Check("AFC_X_GLIDE_FUNNEL_MS, _BASE, _PER_KM set it; _W the weight (3e2 unset, 0 allocates nothing)",
            CatchApproachRules.RetroFunnelFor(true, false, 20.0, 3000.0, 10.0) == (true, 20.0, 3000.0, 0.01)
            && CatchApproachRules.RetroFunnelWeightFor(nan) == 3e2 && CatchApproachRules.RetroFunnelWeightFor(0.0) == 0.0);
        Check("the axis cone: 5 m + 0.10 a metre at 1e3 for a glide catch, (0, 0, 0) for a bellyflop catch or a landing",
            CatchApproachRules.GlideCatchAxisConeFor(true, false, nan, nan) == (5.0, 0.10, 1e3)
            && CatchApproachRules.GlideCatchAxisConeFor(false, false, nan, nan) == (0.0, 0.0, 0.0)
            && CatchApproachRules.GlideCatchAxisConeFor(false, false, 0.2, 500.0) == (0.0, 0.0, 0.0));
        Check("AFC_X_AXIS_CONE=0 turns it off; _B and _W set it, either at 0 is none",
            CatchApproachRules.GlideCatchAxisConeFor(true, true, nan, nan) == (0.0, 0.0, 0.0)
            && CatchApproachRules.GlideCatchAxisConeFor(true, false, 0.05, 300.0) == (5.0, 0.05, 300.0)
            && CatchApproachRules.GlideCatchAxisConeFor(true, false, 0.0, nan) == (0.0, 0.0, 0.0)
            && CatchApproachRules.GlideCatchAxisConeFor(true, false, nan, 0.0) == (0.0, 0.0, 0.0));
        Check("the burn-tilt experiment: off unless AFC_X_GLIDE_CATCH_TILT is set, and never over the AOA LIMIT it replaces",
            CatchApproachRules.GlideCatchTiltDegFor(true, nan, 15.0) == 0.0 && CatchApproachRules.GlideCatchTiltDegFor(true, 0.0, 15.0) == 0.0
            && CatchApproachRules.GlideCatchTiltDegFor(true, 8.0, 15.0) == 8.0 && CatchApproachRules.GlideCatchTiltDegFor(true, 20.0, 15.0) == 15.0
            && CatchApproachRules.GlideCatchTiltDegFor(false, 8.0, 15.0) == 0.0 && CatchApproachRules.GlideCatchTiltDegFor(true, 8.0, 0.0) == 0.0);
        CatchGlideCoastRollFree();
        CatchRetroKeptPlan();
    }

    // THE GLIDE CATCH'S COAST, ROLL FREE (2026-12-13, the Super Heavy standby's qz stalls): no twist price on a retro-glide catch's coast, the quarter for anything else.
    private static void CatchGlideCoastRollFree()
    {
        const double quarter = 0.25;
        Check("a glide catch's coast carries none of the catch twist's price",
            CatchApproachRules.TwistCoastShareFor(true, false, quarter) == 0.0);
        Check("a bellyflop catch (not from a glide) keeps the config's quarter on its coast",
            CatchApproachRules.TwistCoastShareFor(false, false, quarter) == quarter && CatchApproachRules.TwistCoastShareFor(false, true, quarter) == quarter);
        Check("AFC_X_GLIDE_COAST_ROLL_FREE=0 gives a glide catch's coast the quarter back",
            CatchApproachRules.TwistCoastShareFor(true, true, quarter) == quarter);
    }

    // A CATCH THROUGH ENTRY'S COLD RETRY (2026-12-13, 16:53): the standby and hand-over step on the plan the glide keeps flying while entry guidance has none published.
    private static void CatchRetroKeptPlan()
    {
        Check("a published glide plan is the one stepped on, catch or not",
            CatchApproachRules.RetroPreparePlan("published", "kept", true, false) == "published" && CatchApproachRules.RetroPreparePlan("published", "kept", false, false) == "published");
        Check("a catch with no published plan steps on the kept one",
            CatchApproachRules.RetroPreparePlan(null, "kept", true, false) == "kept");
        Check("a landing with no published plan waits, as before",
            CatchApproachRules.RetroPreparePlan(null, "kept", false, false) == null);
        Check("AFC_X_RETRO_KEPT_PLAN=0: a catch waits for a published plan, as before",
            CatchApproachRules.RetroPreparePlan(null, "kept", true, true) == null);
        Check("no kept plan either (its ignition lock reached): nothing to step on",
            CatchApproachRules.RetroPreparePlan<string>(null, null, true, false) == null);
    }

    // AFC_X_RETRO_KEEP (2026-12-13; AFC_X_STANDBY_KEEP's rule under bellyflop): a catch standby's stale plan, not drifted, is kept with its lock up to 6 s old while it
    // lights more than 1 s ahead, restarted from past that; the glide's hand-over and its claim take one age, the kept plan's while it is kept.
    private static void CatchRetroKeep()
    {
        const double standbyAge = 0.5;
        // Harness 2026-12-12 night, shfix r6, 547.50: nothing published for 3.1 s, the plan lit 13.5 s ahead and physical; the restart threw it away.
        Check("r6 at 547.50: a stale plan, not drifted, 3.1 s old and lit in 13.5 s, is kept with its lock",
            CatchApproachRules.StandbyKeep(true, true, false, true, 3.1, 13.5) == StandbyKeepAction.Keep);
        Check("with no keep switch on, the restart as it always was",
            CatchApproachRules.StandbyKeep(false, true, false, true, 3.1, 13.5) == StandbyKeepAction.Restart);
        Check("never a drifted plan, stale or not: the cold restart",
            CatchApproachRules.StandbyKeep(true, true, true, true, 3.1, 13.5) == StandbyKeepAction.Restart
            && CatchApproachRules.StandbyKeep(true, false, true, true, 1.0, 13.5) == StandbyKeepAction.Restart);
        Check("nothing kept or restarted from for a plan that is not stale",
            CatchApproachRules.StandbyKeep(true, false, false, true, 3.1, 13.5) == StandbyKeepAction.Restart);
        Check("a plan with no coast (lit) is not kept", CatchApproachRules.StandbyKeep(true, true, false, false, 3.1, 13.5) == StandbyKeepAction.Restart);
        Check("kept up to 6 s old; past it, restarted from the plan while its ignition is ahead, not from the formula",
            CatchApproachRules.StandbyKeep(true, true, false, true, 6.0, 10.0) == StandbyKeepAction.Keep
            && CatchApproachRules.StandbyKeep(true, true, false, true, 6.01, 10.0) == StandbyKeepAction.RestartFromPlan);
        Check("kept while it lights more than 1 s ahead; within it, restarted from the plan",
            CatchApproachRules.StandbyKeep(true, true, false, true, 4.0, 1.01) == StandbyKeepAction.Keep
            && CatchApproachRules.StandbyKeep(true, true, false, true, 4.0, 1.0) == StandbyKeepAction.RestartFromPlan);
        Check("its ignition passed, or no ignition: the cold restart",
            CatchApproachRules.StandbyKeep(true, true, false, true, 4.0, 0.0) == StandbyKeepAction.Restart
            && CatchApproachRules.StandbyKeep(true, true, false, true, 4.0, double.NaN) == StandbyKeepAction.Restart);

        Check("the switch off: the glide's hand-over takes 0.5 s, kept plan or not, catch or not",
            CatchApproachRules.RetroHandoverAgeS(false, true, true, standbyAge) == standbyAge && CatchApproachRules.RetroHandoverAgeS(false, true, false, standbyAge) == standbyAge
            && CatchApproachRules.RetroHandoverAgeS(false, false, false, standbyAge) == standbyAge);
        Check("the switch on, not a catch: 0.5 s as before", CatchApproachRules.RetroHandoverAgeS(true, false, true, standbyAge) == standbyAge);
        Check("the switch on, a catch: bellyflop's 2.5 s, which a search's plan solved about 2 s back fits in",
            CatchApproachRules.RetroHandoverAgeS(true, true, false, standbyAge) == IgnitionSearchRules.HandoverPlanAgeS && IgnitionSearchRules.HandoverPlanAgeS == 2.5);
        Check("the switch on, the kept plan: up to the keep's 6 s",
            CatchApproachRules.RetroHandoverAgeS(true, true, true, standbyAge) == CatchApproachRules.StandbyKeepMaxAgeS && CatchApproachRules.StandbyKeepMaxAgeS == 6.0);
        // The keep and the hand-over agree at every age: a kept plan is one the hand-over (and its claim) can take, and once it is not kept it is not ready either,
        // so the no-plan backstop, which runs only without a ready plan, is never left out by a plan nobody can take. Lit 13.5 s ahead at 3.1 s, as r6.
        bool agree = true;
        for (double age = 3.0; age <= 8.0; age += 0.05)
        {
            bool kept = CatchApproachRules.StandbyKeep(true, true, false, true, age, 16.6 - age) == StandbyKeepAction.Keep;
            agree &= kept == (age <= CatchApproachRules.RetroHandoverAgeS(true, true, true, standbyAge));
        }
        Check("a kept plan is always young enough for the hand-over, and one too old for it is never kept", agree);
    }

    private static void CatchRetroNoPlan()
    {
        // THREE-DOF TAKEOVER BEFORE IGNITION 5 s, BEFORE IMPACT 12 s; the wave-off 20 s before the backstop's ground (NoPlanWaveOffLeadS).
        const double lead = 5.0, impact = 12.0, waveOff = CatchApproachRules.NoPlanWaveOffLeadS;
        // A 25 s glide burn (a ship's after an orbital entry): the glide lights at 130 s for its ground at 155 s.
        double end = CatchApproachRules.RetroNoPlanEnd(130.0, 155.0, lead, impact);
        Check("a glide burn longer than the leads backstops a catch with no plan on its ignition: the ground moved to 137 s", end == 137.0, $"{end}");
        Check("so the forced hand-over is due the lead before the glide's ignition, before it lights its own burn",
            CatchApproachRules.NoPlanBackstop(124.9, end, false, 10.0, true, false, waveOff, impact) != NoPlanAction.ForceHandover
            && CatchApproachRules.NoPlanBackstop(125.0, end, false, 10.0, true, false, waveOff, impact) == NoPlanAction.ForceHandover);
        Check("and the wave-off 8 s before that, still before the glide lights",
            CatchApproachRules.NoPlanBackstop(116.9, end, false, 10.0, true, false, waveOff, impact) == NoPlanAction.None
            && CatchApproachRules.NoPlanBackstop(117.0, end, false, 10.0, true, false, waveOff, impact) == NoPlanAction.WaveOff);
        // The old rule on the glide's ground: both after ignition, where the step never runs.
        Check("on the glide's ground alone both would have come after the glide's ignition",
            CatchApproachRules.NoPlanBackstop(129.9, 155.0, false, 10.0, true, false, waveOff, impact) == NoPlanAction.None);
        // A booster's 18 s burn: its wave-off was due 2 s before ignition, but a cold solve worth waiting for holds it, and the forced hand-over then came 6 s into the glide's own burn.
        double booster = CatchApproachRules.RetroNoPlanEnd(130.0, 148.0, lead, impact);
        Check("a booster's 18 s glide burn: with the wave-off held for a cold solve, the forced hand-over still comes before the glide lights",
            booster == 137.0 && CatchApproachRules.NoPlanBackstop(125.0, booster, false, 10.0, true, false, waveOff, impact, coldSolveWorthWaiting: true) == NoPlanAction.ForceHandover
            && CatchApproachRules.NoPlanBackstop(129.9, 148.0, false, 10.0, true, false, waveOff, impact, coldSolveWorthWaiting: true) == NoPlanAction.None, $"{booster}");
        Check("a short glide burn (7 s) keeps the glide's ground", CatchApproachRules.RetroNoPlanEnd(140.0, 147.0, lead, impact) == 147.0);
        Check("no glide ignition keeps the glide's ground", CatchApproachRules.RetroNoPlanEnd(double.NaN, 147.0, lead, impact) == 147.0);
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
        foreach ((string name, ChainStep[] steps) in new[] { ("a boostback's retro glide", boostback), ("RETRO BURN", retro), ("FLIP LANDING", flip), ("an orbital entry's retro burn", orbitRetro) })
        {
            LandVerdict v = LandChain.CatchNote(steps, "OLIT-1");
            Check($"a catch on {name} ({Path(steps)}) is said to be taken before its burn and to end on the catch", v.Severity == Severity.Info && v.Text.StartsWith("CATCH AT OLIT-1:", StringComparison.Ordinal)
                && v.Text.Contains("BEFORE ITS LANDING BURN", StringComparison.Ordinal) && v.Text.Contains("ENDS ON THE CATCH", StringComparison.Ordinal), v.Text);
        }
        // LAND NOW's touchdown lights at engage: it ends on the catch with its corridor, but with no ignition search, and the note does not say it takes the craft before its burn.
        LandVerdict now = LandChain.CatchNote(here, "OLIT-1");
        Check($"a catch on LAND NOW's touchdown ({Path(here)}) is warned it lights at once, with no ignition search", now.Severity == Severity.Warning
            && now.Text.Contains("ENDS ON THE CATCH", StringComparison.Ordinal) && now.Text.Contains("NO COAST OR IGNITION SEARCH", StringComparison.Ordinal)
            && !now.Text.Contains("BEFORE ITS LANDING BURN", StringComparison.Ordinal), now.Text);
        ChainStep[] braking = LandChain.For(LandWay.FromOrbit, LandSolver.Touchdown, CraftSituation.Orbit, false);
        if (braking.Length > 0 && braking[^1].Text == GuidanceModes.TouchdownStep)
        {
            LandVerdict b = LandChain.CatchNote(braking, "OLIT-1");
            Check($"a catch after a vacuum braking burn ({Path(braking)}) is warned too: touchdown takes that burn lit", b.Severity == Severity.Warning
                && !b.Text.Contains("BEFORE ITS LANDING BURN", StringComparison.Ordinal), b.Text);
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
