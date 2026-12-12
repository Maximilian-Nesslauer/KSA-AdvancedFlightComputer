using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;
using Candidate = AdvancedFlightComputer.Guidance.Scvx.SixDof.IgnitionSearch.Candidate;
using Limits = AdvancedFlightComputer.Guidance.Scvx.SixDof.IgnitionSearch.Limits;
using Options = AdvancedFlightComputer.Guidance.Scvx.SixDof.IgnitionSearch.Options;
using Result = AdvancedFlightComputer.Guidance.Scvx.SixDof.IgnitionSearch.Result;

/// <summary>
/// --search-fallback: AFC_X_SEARCH_FALLBACK (S13) and AFC_X_SEARCH_BRACKET (S14) on IgnitionSearch.Run with a synthetic judge over the coast (each candidate built as
/// the flight builds it and judged by IgnitionSearch.Judge / JudgeButCorridor), the budget a number of tests. The 2026-12-11 night's ladders (mode-d.md, its
/// verifier's section, loss-analysis.md): (1) mode D line 91, (2) the 921 m search, (3) the -8 s race, and (4) every unset path against the search as committed
/// (LegacyIgnitionSearch, a verbatim copy of HEAD's Judge and Run) on random ladders, result for result and text for text.
/// </summary>
internal static class SearchFallbackCheck
{
    private static readonly Limits Lim = new(1.0, 2.0, 1.0, 5000.0);

    private enum Kind { Hat, HatSolved, Corridor, Physical, Phantom, Primal, EndSpeed, CorridorAndEnd, Gate, Reserve }

    private static Candidate Make(double coast, Kind k, double corridor = 0.5, double phantom = 1.24)
    {
        if (k == Kind.Hat)
            return Judged(new Candidate { Coast = coast, Solved = false, Gate = 0.4, HullInsideM = 2.4, Why = "no plan: plan is not physical - the hull is 2.40 m inside tower hat at node 12" });
        if (k == Kind.Primal)
            return Judged(new Candidate { Coast = coast, Solved = false, Why = "no plan: PrimalInfeasible" });
        if (k == Kind.Gate)
            return Judged(new Candidate { Coast = coast, Solved = false, Gate = 1.26, Why = "gate 1.26x on vx at interval 0" });
        var c = new Candidate
        {
            Coast = coast, Solved = true, Gate = 0.1, Burn = 12.0, Whole = 0.2, Phantom = new IgnitionSearch.Phantom(4.0, 0.5, 0.0, 0.0), Excess = CatchExcess.None,
            EndMassKg = 20000.0, MassFloorKg = Lim.MassFloorKg, EndMissM = 0.0, EndSpeedMissMs = 0.6, IgnitionHeightM = 380.0, ReserveOver = -0.1, ReserveShare = 0.3,
        };
        c = k switch
        {
            Kind.HatSolved => c with { Excess = CatchExcess.None with { KeepOutInsideM = 1.0, KeepOutInsideBox = "tower hat" } },
            Kind.Corridor => c with { Excess = new CatchExcess(corridor, "BOXES", 14, 0.0, 0.0, 0.0, 0.0, 0.0) },
            Kind.Phantom => c with { Phantom = new IgnitionSearch.Phantom(20.0, phantom, 0.0, 0.0) },
            Kind.EndSpeed => c with { EndSpeedMissMs = 1.06 },
            Kind.CorridorAndEnd => c with { Excess = new CatchExcess(corridor, "BOXES", 14, 0.0, 0.0, 0.0, 0.0, 0.0), EndSpeedMissMs = 1.06 },
            Kind.Reserve => c with { ReserveOver = 0.05 },
            _ => c,
        };
        return Judged(c);
    }

    private static Candidate Judged(Candidate c) => c with { Why = IgnitionSearch.Judge(c, Lim), ButCorridor = IgnitionSearch.JudgeButCorridor(c, Lim) };

    private sealed record Run4(Result Unset, Result Fallback, Result Bracket, Result Both);

    // One search four ways: unset, S13, S14, both; a budget of `tests` tests (asked before every test after the first, as flight asks).
    private static Run4 Search(double start, Func<double, Candidate> f, int tests, double minCoast = 3.2)
    {
        Result One(Options o)
        {
            int n = 0;
            return IgnitionSearch.Run(start, c => { n++; return f(c); }, o, () => n >= tests);
        }
        var o = new Options { ToleranceS = 0.25, MinCoastS = minCoast };
        return new Run4(One(o), One(o with { FallbackCorridorMax = CatchMarginTracker.NotMetAt }), One(o with { Bracket = true }),
            One(o with { Bracket = true, FallbackCorridorMax = CatchMarginTracker.NotMetAt }));
    }

    private static string Says(Result r)
        => FormattableString.Invariant($"{(r.Found ? (r.Fallback ? "FALLBACK " : "found ") + r.Coast.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) : "Found=false")} [{string.Join(" ", r.Tried.Select(c => c.Coast.ToString("F2", System.Globalization.CultureInfo.InvariantCulture) + (c.Physical ? "P" : c.Late ? "L" : "E")))}]");

    private static bool Report(string name, Run4 r)
    {
        Console.WriteLine($"search-fallback: {name}");
        Console.WriteLine($"   unset     {Says(r.Unset)}");
        Console.WriteLine($"   S13       {Says(r.Fallback)}");
        Console.WriteLine($"   S14       {Says(r.Bracket)}");
        Console.WriteLine($"   S13+S14   {Says(r.Both)}");
        return true;
    }

    private static bool Check(string what, bool ok)
    {
        Console.WriteLine($"   {(ok ? "ok  " : "FAIL")} {what}");
        return ok;
    }

    internal static int Run()
    {
        bool ok = true;

        // (1) MODE D, line 91 (1015 m): the lock's own coast 17.55 s in the hat; hat over 13 s, corridor-only 12.5-13 s, physical 10.3-12.5 s, end speed 10-10.3 s,
        // phantom under 10 s. Five tests, as flown: 17.55/16.55/15.55/13.55 hat, 9.55 phantom, out of time.
        Candidate Line91(double c) => c > 13.0 ? Make(c, Kind.Hat) : c > 12.5 ? Make(c, Kind.Corridor, 0.6) : c >= 10.3 ? Make(c, Kind.Physical)
            : c >= 10.0 ? Make(c, Kind.EndSpeed) : Make(c, Kind.Phantom);
        Run4 m = Search(17.55, Line91, 5);
        Report("(1) mode D line 91, 5 tests", m);
        ok &= Check("unset: Found=false, the flown ladder 17.55 16.55 15.55 13.55 9.55", !m.Unset.Found && m.Unset.Tried.Select(c => c.Coast).SequenceEqual(new[] { 17.55, 16.55, 15.55, 13.55, 9.55 }, Close));
        ok &= Check("S13 alone: nothing refused on the corridor alone was tried, Found=false", !m.Fallback.Found);
        ok &= Check("S14: a physical ignition in 11-12 s", m.Bracket is { Found: true, Fallback: false } && m.Bracket.Coast >= 11.0 && m.Bracket.Coast <= 12.0);
        ok &= Check("S13+S14: the same physical find", m.Both is { Found: true, Fallback: false } && Close(m.Both.Coast, m.Bracket.Coast));
        Run4 m6 = Search(17.55, Line91, 6);
        Report("(1b) mode D line 91, 6 tests", m6);
        ok &= Check("unset, 6 tests: still Found=false", !m6.Unset.Found);
        ok &= Check("S14, 6 tests: physical, 11-12.5 s", m6.Bracket is { Found: true, Fallback: false } && m6.Bracket.Coast >= 11.0 && m6.Bracket.Coast <= 12.5);
        Run4 m4 = Search(17.55, Line91, 4);
        Report("(1c) mode D line 91, 4 tests (234134's budget)", m4);

        // (2) THE 921 m SEARCH: 15.54/14.54/13.54 hat, 11.54 corridor only (BOXES 0.51), 7.54 and 3.20 PrimalInfeasible. Six tests.
        Candidate At921(double c) => c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 0.51) : Make(c, Kind.Primal);
        Run4 l94 = Search(15.54, At921, 6);
        Report("(2) the 921 m ladder, 6 tests", l94);
        ok &= Check("unset: Found=false, the flown ladder 15.54 14.54 13.54 11.54 7.54 3.20", !l94.Unset.Found && l94.Unset.Tried.Select(c => c.Coast).SequenceEqual(new[] { 15.54, 14.54, 13.54, 11.54, 7.54, 3.2 }, Close));
        ok &= Check("S13: falls back to 11.54 s, corridor 0.51", l94.Fallback is { Found: true, Fallback: true } && Close(l94.Fallback.Coast, 11.54) && Close(l94.Fallback.Best!.Excess!.Worst, 0.51));
        ok &= Check("S13: the same tests as unset", l94.Fallback.Tried.Select(c => c.Coast).SequenceEqual(l94.Unset.Tried.Select(c => c.Coast)));
        ok &= Check("S14 alone: no fallback, Found=false", !l94.Bracket.Found);
        ok &= Check("S13+S14: falls back to 11.54 s (least excess, then latest)", l94.Both is { Found: true, Fallback: true } && Close(l94.Both.Coast, 11.54));
        // The cap and the start's kind: over NotMetAt, or a start refused EARLY (the gate), no fallback; least excess wins over latest.
        Run4 over = Search(15.54, c => c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 1.02) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: corridor 1.02 is over NotMetAt (1.0): no fallback", !over.Fallback.Found);
        Run4 atCap = Search(15.54, c => c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 1.0) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: corridor 1.00 exactly, which the margin tracker reads as not met: no fallback", !atCap.Fallback.Found);
        Run4 gateStart = Search(15.54, c => c >= 15.0 ? Make(c, Kind.Gate) : c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 0.51) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: the lock's coast refused on the gate (EARLY): no fallback", !gateStart.Fallback.Found);
        Run4 corrStart = Search(15.54, c => c >= 15.0 ? Make(c, Kind.Corridor, 0.9) : c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 0.51) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: the lock's coast outside the corridor alone (LATE): falls back to the least excess, 11.54 s at 0.51 over 15.54 s at 0.90",
            corrStart.Fallback is { Found: true, Fallback: true } && Close(corrStart.Fallback.Coast, 11.54));
        Run4 mixed = Search(15.54, c => c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.CorridorAndEnd, 0.3) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: outside the corridor AND off the end speed is not corridor-only: no fallback", !mixed.Fallback.Found);
        Run4 hatSolved = Search(15.54, c => c >= 12.5 ? Make(c, Kind.HatSolved) : c >= 10.5 ? Make(c, Kind.Corridor, 0.51) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: a judged plan's hull in the hat counts as LATE too", hatSolved.Fallback is { Found: true, Fallback: true } && Close(hatSolved.Fallback.Coast, 11.54));
        Run4 reserve = Search(15.54, c => c >= 12.5 ? Make(c, Kind.Hat) : c >= 10.5 ? Make(c, Kind.Corridor, 0.51) : c >= 7.0 ? Make(c, Kind.Reserve) : Make(c, Kind.Primal), 6);
        ok &= Check("S13: a workable (reserve-only) candidate wins over the corridor fallback", reserve.Fallback is { Found: true, Fallback: false, ReserveMet: false } && Close(reserve.Fallback.Coast, 7.54));
        ok &= Check("S13: the result says it", l94.Fallback.Text().Contains("SEARCH FALLBACK", StringComparison.Ordinal) && !l94.Unset.Text().Contains("FALLBACK", StringComparison.Ordinal));

        // (3) THE -8 s RACE (231836:73): 16.93 hat, 15.93 hat, 14.93 corridor 0.32, 12.93 phantom 1.14, 8.93 physical (lit 580 m). Five tests.
        Candidate Race(double c) => c >= 15.5 ? Make(c, Kind.Hat) : c >= 13.5 ? Make(c, Kind.Corridor, 0.32) : c >= 9.5 ? Make(c, Kind.Phantom, phantom: 1.14)
            : c >= 8.0 ? Make(c, Kind.Physical) : Make(c, Kind.Phantom, phantom: 2.0);
        Run4 race = Search(16.93, Race, 5);
        Report("(3) the -8 s race, 5 tests", race);
        ok &= Check("unset: finds 8.93 s, the flown ladder", race.Unset is { Found: true } && Close(race.Unset.Coast, 8.93) && race.Unset.Tried.Select(c => c.Coast).SequenceEqual(new[] { 16.93, 15.93, 14.93, 12.93, 8.93 }, Close));
        ok &= Check("S13: never overrides a physical find (8.93 s, the same result)", race.Fallback is { Found: true, Fallback: false } && Close(race.Fallback.Coast, 8.93) && race.Fallback.Text() == race.Unset.Text());
        ok &= Check("S14: still finds the physical 8.93 s (nothing physical in the 14.93-12.93 bracket)", race.Bracket is { Found: true, Fallback: false } && Close(race.Bracket.Coast, 8.93));
        ok &= Check("S13+S14: physical 8.93 s", race.Both is { Found: true, Fallback: false } && Close(race.Both.Coast, 8.93));
        Run4 race9 = Search(16.93, Race, 9);
        Report("(3b) the -8 s race, 9 tests", race9);
        ok &= Check("S14, 9 tests: physical", race9.Bracket is { Found: true, Fallback: false });
        Candidate RaceIn(double c) => c >= 14.3 && c < 15.5 ? Make(c, Kind.Corridor, 0.32) : c >= 13.8 && c < 14.3 ? Make(c, Kind.Physical) : Race(c);
        Run4 raceIn = Search(16.93, RaceIn, 5);
        Report("(3c) the race with physical 13.8-14.3 s in the bracket, 5 tests", raceIn);
        ok &= Check("unset: 8.93 s", raceIn.Unset is { Found: true } && Close(raceIn.Unset.Coast, 8.93));
        ok &= Check("S14: the later physical in the bracket, 13.8-14.3 s", raceIn.Bracket is { Found: true, Fallback: false } && raceIn.Bracket.Coast >= 13.8 && raceIn.Bracket.Coast < 14.3);
        // (3d) THE RACE WITH ITS START OUTSIDE THE CORRIDOR ALONE (review 2026-12-12, finding 1): LATE but no hull inside, so no step skipped and no test saved; the
        // 14.93-12.93 bracket waits for the steps, and -8 s is reached on the fifth test as unset reaches it. Halving it at once lost the find (Found=false, and with
        // S13 a fallback onto a corridor excess where unset had a physical find).
        Candidate RaceCorr(double c) => c >= 16.5 ? Make(c, Kind.Corridor, 0.2) : Race(c);
        Run4 raceCorr = Search(16.93, RaceCorr, 5);
        Report("(3d) the race, its start outside the corridor alone (0.20), 5 tests", raceCorr);
        ok &= Check("unset: 8.93 s", raceCorr.Unset is { Found: true } && Close(raceCorr.Unset.Coast, 8.93));
        ok &= Check("S14: 8.93 s on the same tests as unset", raceCorr.Bracket is { Found: true, Fallback: false } && Close(raceCorr.Bracket.Coast, 8.93)
            && raceCorr.Bracket.Tried.Select(c => c.Coast).SequenceEqual(raceCorr.Unset.Tried.Select(c => c.Coast), Close));
        ok &= Check("S13+S14: physical 8.93 s, no fallback", raceCorr.Both is { Found: true, Fallback: false } && Close(raceCorr.Both.Coast, 8.93));
        Run4 raceCorr4 = Search(16.93, RaceCorr, 4);
        Report("(3d') the same, 4 tests", raceCorr4);
        ok &= Check("S13, 4 tests: the lock's own coast has the least excess (0.20 against 0.32): kept, no fallback, and said",
            !raceCorr4.Fallback.Found && raceCorr4.Fallback.Note.Contains("kept the lock", StringComparison.Ordinal) && raceCorr4.Unset.Note.Length == 0);
        // (3e) TWO BRACKETS (review 2026-12-12): hat, phantom at -2 s, hat at -4 s, phantom at -8 s, physical at the floor. Six tests: unset finds the floor; the first
        // bracket is halved on the test the skip saved, the second waits, so the floor is still reached.
        Candidate TwoBrackets(double c) => c >= 15.5 ? Make(c, Kind.Hat) : c >= 13.5 ? Make(c, Kind.Phantom) : c >= 11.0 ? Make(c, Kind.Hat)
            : c >= 6.0 ? Make(c, Kind.Phantom) : Make(c, Kind.Physical);
        Run4 two = Search(16.93, TwoBrackets, 6);
        Report("(3e) two brackets, physical only at the floor, 6 tests", two);
        ok &= Check("unset: the floor, 3.20 s", two.Unset is { Found: true } && Close(two.Unset.Coast, 3.2));
        ok &= Check("S14: the floor too", two.Bracket is { Found: true, Fallback: false } && Close(two.Bracket.Coast, 3.2));

        // (4) UNSET IS AS COMMITTED: random ladders (bands of the kinds over the coast, random start, floor, budget, cold tries), the new Run with default options and
        // with the switches explicitly off against HEAD's, result for result and text for text; and Judge against HEAD's on random candidates. Then S13 on every
        // ladder unset found something on: the same result; and S14 with no budget limit finds something wherever unset does.
        var rng = new Random(20261212);
        int s13NoFind = 0, s13NoFindOk = 0, s13Fell = 0;
        int cases = 20000, sameUnset = 0, sameOff = 0, s13Same = 0, s13Cases = 0, s14Found = 0, s14Cases = 0, judged = 0, judgeSame = 0;
        // Budgeted S14 against unset: finds unset made on a step down (or at the start), on the skipped first step, on the later cold tries; and new finds.
        int downCases = 0, downFound = 0, skipCases = 0, skipFound = 0, upCases = 0, upFound = 0, s14New = 0;
        var kinds = Enum.GetValues<Kind>();
        for (int i = 0; i < cases; i++)
        {
            int bands = rng.Next(1, 6);
            var edges = Enumerable.Range(0, bands - 1).Select(_ => rng.NextDouble() * 25.0).OrderByDescending(e => e).ToArray();
            var bandKinds = Enumerable.Range(0, bands).Select(_ => kinds[rng.Next(kinds.Length)]).ToArray();
            var bandX = Enumerable.Range(0, bands).Select(_ => Math.Round(rng.NextDouble() * 1.3, 2)).ToArray();
            Candidate F(double c)
            {
                int b = 0;
                while (b < edges.Length && c < edges[b]) b++;
                return Make(c, bandKinds[b], bandX[b] > 0.0 ? bandX[b] : 0.3, 1.0 + bandX[b]);
            }
            double start = Math.Round(rng.NextDouble() * 25.0, 2), floor = rng.Next(3) == 0 ? 0.0 : 3.2;
            int budget = rng.Next(1, 13);
            bool cold = rng.Next(2) == 0;
            Result Go(Func<Options, Func<double, Candidate>, Func<bool>, Func<double, Candidate>?, Result> run, Options o)
            {
                int n = 0;
                return run(o, c => { n++; return F(c); }, () => n >= budget, cold ? c => { n++; return F(c + 0.37); } : null);
            }
            var o = new Options { ToleranceS = 0.25, MinCoastS = floor };
            Result legacy = Go((oo, t, oot, tc) => LegacyIgnitionSearch.Run(start, t, oo, oot, tc), o);
            Result now = Go((oo, t, oot, tc) => IgnitionSearch.Run(start, t, oo, oot, tc), o);
            Result off = Go((oo, t, oot, tc) => IgnitionSearch.Run(start, t, oo, oot, tc), o with { Bracket = false, FallbackCorridorMax = double.NaN });
            if (Same(legacy, now)) sameUnset++;
            if (Same(legacy, off)) sameOff++;
            Result s13 = Go((oo, t, oot, tc) => IgnitionSearch.Run(start, t, oo, oot, tc), o with { FallbackCorridorMax = CatchMarginTracker.NotMetAt });
            if (legacy.Found)
            {
                s13Cases++;
                if (Same(legacy, s13))
                    s13Same++;
            }
            else
            {
                s13NoFind++;
                if (s13.Tried.Select(c => c.Coast).SequenceEqual(legacy.Tried.Select(c => c.Coast)) && (!s13.Found || s13.Fallback && s13.Best is { CorridorOnly: true }))
                    s13NoFindOk++;
                if (s13.Fallback)
                    s13Fell++;
            }
            // The budget as drawn: S14 never reaches a step down later than unset does (only the test the skip saved halves a bracket at once), so on these
            // path-independent ladders every physical find unset makes at the start or on a step down S14 makes too (a physical one, as late or later).
            Result s14 = Go((oo, t, oot, tc) => IgnitionSearch.Run(start, t, oo, oot, tc), o with { Bracket = true });
            Candidate? fp = legacy.Tried.FirstOrDefault(c => c.Physical);
            bool s14Physical = s14 is { Found: true, Fallback: false, ReserveMet: true };
            if (fp != null)
            {
                double c0 = legacy.StartCoast;
                if (fp.Coast > c0 + 1e-9)
                {
                    upCases++;
                    if (s14Physical) upFound++;
                }
                else if (legacy.Tried[0].HullInside && Close(fp.Coast, Math.Max(c0 - 1.0, floor)))
                {
                    skipCases++;
                    if (s14Physical) skipFound++;
                }
                else
                {
                    downCases++;
                    if (s14Physical && s14.Coast >= fp.Coast - 1e-9) downFound++;
                }
            }
            else if (s14Physical)
                s14New++;
            // No budget limit: S14 finds something wherever unset does.
            Result freeU = LegacyIgnitionSearch.Run(start, F, o, null, cold ? c => F(c + 0.37) : null);
            Result freeB = IgnitionSearch.Run(start, F, o with { Bracket = true }, null, cold ? c => F(c + 0.37) : null);
            if (freeU.Found)
            {
                s14Cases++;
                if (freeB.Found)
                    s14Found++;
            }
            foreach (Kind k in kinds)
            {
                Candidate c = Make(start, k, bandX[0] > 0.0 ? bandX[0] : 0.3, 1.0 + bandX[0]);
                judged++;
                if (LegacyIgnitionSearch.Judge(c, Lim) == IgnitionSearch.Judge(c, Lim))
                    judgeSame++;
            }
        }
        Console.WriteLine($"search-fallback: (4) {cases} random ladders: unset (default options) identical to HEAD in {sameUnset}, switches explicitly off in {sameOff}; Judge identical in {judgeSame}/{judged}");
        Console.WriteLine($"search-fallback:     S13 on the {s13Cases} ladders unset found on: identical in {s13Same}; on the {s13NoFind} it did not: same tests in {s13NoFindOk}, fell back in {s13Fell}");
        Console.WriteLine($"search-fallback:     S14 unbudgeted on the {s14Cases} ladders unset found on unbudgeted: found in {s14Found}");
        Console.WriteLine($"search-fallback:     S14 budgeted: unset's physical finds at the start or a step down {downFound}/{downCases} found as late or later; on the skipped first step {skipFound}/{skipCases}; on a later cold try {upFound}/{upCases}; new physical finds {s14New}");
        ok &= Check("unset paths identical to HEAD (results, tests, text)", sameUnset == cases && sameOff == cases && judgeSame == judged);
        ok &= Check("S13 never changes a search unset found something on, and changes no test where it did not", s13Same == s13Cases && s13NoFindOk == s13NoFind);
        ok &= Check("S14 with no budget limit finds something wherever unset does", s14Found == s14Cases);
        ok &= Check("S14 on the budget: every physical find unset makes at the start or on a step down, found as late or later", downFound == downCases);

        // (5) THE REVIEW'S MONOTONE TWO-WINDOW LADDERS (2026-12-12): hat over H (the start in it, or outside the corridor alone just under it), corridor-only, maybe a
        // physical window, phantom, maybe a deeper physical window (the race), phantom; 4-7 tests. Halving every bracket at once lost 1083/251 finds unset made at 4/5
        // tests with the start outside the corridor; none may be lost.
        var rng5 = new Random(7);
        bool lostNone = true;
        foreach (int budget in new[] { 4, 5, 6, 7 })
            foreach (bool corrStart5 in new[] { false, true })
            {
                int unsetFound = 0, lost = 0, gained = 0, earlier = 0, later = 0, n = 20000;
                for (int i = 0; i < n; i++)
                {
                    double start = 12 + rng5.NextDouble() * 10;
                    double hatEdge = corrStart5 ? start + 0.5 : start - rng5.NextDouble() * 4;
                    double corrEdge = hatEdge - rng5.NextDouble() * 2;
                    double w1Lo = rng5.Next(2) == 0 ? corrEdge - rng5.NextDouble() * 2.5 : corrEdge;
                    double p1 = w1Lo - (0.5 + rng5.NextDouble() * 5);
                    double w2Lo = rng5.Next(2) == 0 ? p1 - rng5.NextDouble() * 3 : p1;
                    Candidate F(double c) => c >= hatEdge ? Make(c, Kind.Hat) : c >= corrEdge ? Make(c, Kind.Corridor, 0.3) : c >= w1Lo ? Make(c, Kind.Physical)
                        : c >= p1 ? Make(c, Kind.Phantom, phantom: 1.14) : c >= w2Lo ? Make(c, Kind.Physical) : Make(c, Kind.Phantom, phantom: 1.14);
                    Run4 r = Search(start, F, budget);
                    if (r.Unset.Found) unsetFound++;
                    if (r.Unset.Found && !r.Bracket.Found) lost++;
                    if (!r.Unset.Found && r.Bracket.Found) gained++;
                    if (r.Unset.Found && r.Bracket.Found && r.Bracket.Coast < r.Unset.Coast - 1e-6) earlier++;
                    if (r.Unset.Found && r.Bracket.Found && r.Bracket.Coast > r.Unset.Coast + 1e-6) later++;
                }
                Console.WriteLine($"search-fallback: (5) {budget} tests, start {(corrStart5 ? "outside the corridor alone" : "in the hat")}: unset found {unsetFound}/{n}; S14 lost {lost}, gained {gained}; both found: S14 earlier {earlier}, later {later}");
                lostNone &= lost == 0;
            }
        ok &= Check("(5) S14 loses no find unset makes, at 4-7 tests, either start", lostNone);

        Console.WriteLine(ok ? "PASS" : "FAIL");
        return ok ? 0 : 1;
    }

    private static bool Close(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static bool Same(Result a, Result b)
        => a.Found == b.Found && a.Coast.Equals(b.Coast) && a.StartCoast.Equals(b.StartCoast) && a.OutOfTime == b.OutOfTime && a.ReserveMet == b.ReserveMet
           && a.Note == b.Note && a.Fallback == b.Fallback && a.Bracket == b.Bracket && a.Tests == b.Tests
           && a.Tried.Zip(b.Tried).All(p => p.First.Coast.Equals(p.Second.Coast) && p.First.Why == p.Second.Why) && a.Text() == b.Text()
           && ReferenceEquals(a.Best, null) == ReferenceEquals(b.Best, null) && (a.Best == null || a.Best.Coast.Equals(b.Best!.Coast));

    private static bool SequenceEqual(this IEnumerable<double> a, IEnumerable<double> b, Func<double, double, bool> eq)
        => a.Count() == b.Count() && a.Zip(b).All(p => eq(p.First, p.Second));
}

/// <summary>IgnitionSearch's Judge and Run as committed (HEAD 24215d3c), verbatim: what (4) holds the unset paths to.</summary>
internal static class LegacyIgnitionSearch
{
    private const string ReservePrefix = IgnitionSearch.ReservePrefix;
    private const double ReserveTolerance = IgnitionSearch.ReserveTolerance;
    private const double KeepOutInsideToleranceM = IgnitionSearch.KeepOutInsideToleranceM;

    public static string Judge(Candidate c, Limits limits)
    {
        if (!c.Solved)
            return c.Why.Length > 0 ? c.Why : "no plan";
        if (!(c.Gate <= 1.0))
            return FormattableString.Invariant($"gate {c.Gate:F2}x");
        if (!(c.Whole <= 1.0))
            return FormattableString.Invariant($"an interval {c.Whole:F2}x the gate");
        if (!(c.Phantom.VelMs <= limits.PhantomVelMs))
            return FormattableString.Invariant($"phantom {c.Phantom.VelMs:F2} m/s over {limits.PhantomVelMs:F2}");
        if (c.Excess is { KeepOutInsideM: > KeepOutInsideToleranceM } ko)
            return FormattableString.Invariant($"the hull {ko.KeepOutInsideM:F2} m inside {ko.KeepOutInsideBox}");
        if (c.Excess is { Worst: > 0.0 } x)
            return FormattableString.Invariant($"outside the corridor ({x.Family} {x.Worst:F2})");
        if (limits.MassFloorKg > 0.0 && !(c.EndMassKg >= limits.MassFloorKg))
            return FormattableString.Invariant($"{limits.MassFloorKg - c.EndMassKg:F0} kg under the mass floor");
        if (!(c.EndMissM <= limits.EndPosM) || !(c.EndSpeedMissMs <= limits.EndSpeedMs))
            return FormattableString.Invariant($"ends {c.EndMissM:F2} m, {c.EndSpeedMissMs:F2} m/s off the catch");
        // LAST, so a candidate that fails it alone is Workable: the plan must leave the reserve unused, its thrust and acceleration within their bounds (no slack).
        if (double.IsFinite(c.ReserveOver) && c.ReserveOver > ReserveTolerance)
            return FormattableString.Invariant($"{ReservePrefix} not met ({c.ReserveOver:P1} over its bound)");
        return "";
    }

    public static Result Run(double startCoast, Func<double, Candidate> test, Options o, Func<bool>? outOfTime = null, Func<double, Candidate>? testCold = null)
    {
        var tried = new List<Candidate>();
        bool stopped = false;
        double min = Math.Max(o.MinCoastS, 0.0), max = Math.Max(o.MaxCoastS, min);
        Candidate? T(double coast, bool cold = false)
        {
            coast = Math.Clamp(coast, min, max);
            foreach (Candidate done in tried)
                if (Math.Abs(done.Coast - coast) < 1e-6)
                    return done;
            if (tried.Count > 0 && outOfTime?.Invoke() == true)
            {
                stopped = true;
                return null;
            }
            Candidate c = (cold && testCold != null ? testCold : test)(coast);
            if (Math.Abs(c.Coast - coast) > 1e-9)
                c = c with { Coast = coast };
            tried.Add(c);
            return c;
        }

        double c0 = Math.Clamp(startCoast, min, max);
        double lo = double.NaN, hi = double.NaN;
        Candidate? first = T(c0);
        if (first is { Physical: true })
        {
            lo = c0;
            foreach (double step in o.UpStepsS)
            {
                double cand = Math.Min(c0 + step, max);
                if (cand <= lo + 1e-9)
                    break;
                Candidate? r = T(cand);
                if (r == null)
                    break;
                if (r.Physical)
                    lo = cand;
                else
                {
                    hi = cand;
                    break;
                }
            }
        }
        else if (first != null)
        {
            hi = c0;
            foreach (double step in o.DownStepsS)
            {
                double cand = Math.Max(c0 - step, min);
                if (cand >= hi - 1e-9)
                    break;
                Candidate? r = T(cand);
                if (r == null)
                    break;
                if (r.Physical)
                {
                    lo = cand;
                    break;
                }
                hi = cand;
            }
            // Nothing physical at the start or under it: try later, cold, and go on up from the first physical one.
            if (!stopped && !double.IsFinite(lo))
                for (int i = 0; i < o.UpStepsS.Length; i++)
                {
                    double cand = Math.Min(c0 + o.UpStepsS[i], max);
                    if (cand <= c0 + 1e-9)
                        break;
                    Candidate? r = T(cand, cold: true);
                    if (r == null)
                        break;
                    if (!r.Physical)
                    {
                        if (cand >= max - 1e-9)
                            break;
                        continue;
                    }
                    lo = cand;
                    hi = double.NaN;
                    for (int j = i + 1; j < o.UpStepsS.Length; j++)
                    {
                        double next = Math.Min(c0 + o.UpStepsS[j], max);
                        if (next <= lo + 1e-9)
                            break;
                        Candidate? rn = T(next);
                        if (rn == null)
                            break;
                        if (rn.Physical)
                            lo = next;
                        else
                        {
                            hi = next;
                            break;
                        }
                    }
                    break;
                }
        }
        while (!stopped && double.IsFinite(lo) && double.IsFinite(hi) && hi - lo > o.ToleranceS)
        {
            double mid = 0.5 * (lo + hi);
            Candidate? r = T(mid);
            if (r == null)
                break;
            if (r.Physical) lo = mid; else hi = mid;
        }
        double best = double.NaN;
        foreach (Candidate c in tried)
            if (c.Physical && !(c.Coast <= best))
                best = c.Coast;
        if (double.IsFinite(best))
            return new Result(true, best, c0, tried, stopped);
        // None meets the thrust reserve: the earliest that is physical but for it, never the latest.
        double earliest = double.NaN;
        foreach (Candidate c in tried)
            if (c.Workable && !(c.Coast >= earliest))
                earliest = c.Coast;
        return new Result(double.IsFinite(earliest), earliest, c0, tried, stopped, ReserveMet: !double.IsFinite(earliest));
    }
}
