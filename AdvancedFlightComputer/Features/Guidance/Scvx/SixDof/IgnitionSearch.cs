namespace AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// FEASIBILITY-FIRST IGNITION (FFI, 2026-11-30): the latest ignition whose plan is PHYSICAL, by a one-dimensional search over the coast on the plan's own problem.
/// Each candidate coast is pinned, solved from the last candidate's plan at the refined price over the whole plan, and judged on physics alone (Judge): through the
/// warm gate, every interval within the gate's tolerances (no far slack), the plan's integrated phantom velocity within what the catcher takes at the end, inside the
/// corridor, over the mass floor, and ending at the catch. The search itself is pure (Run): the host solves a candidate (Ksa6DofGuidance.SearchIgnition in flight,
/// the replay's own solver offline in --ignition-alt) and this brackets and halves.
///  WHY (design:alternatives, 2026-11-30, --ignition-alt on the three 2026-11-29 catch tracks, closed loop on a truth with the learnt bias). The catch's fuel-optimal
///  plans light as late as they can, and the rules that held them (NO LATER IGNITION, NO LATER TOUCHDOWN, the probe, the ignition hold) let plans that brake on
///  phantom force through: base arrived 0 of 9, lit 437-547 m and crashed at 18-44 m/s; with the coast's bias fixed and this search, 9 of 9 arrived (truth error 0 and
///  +-0.3 m/s^2), lit 200-218 m on 10.6-13.2 s burns with 3.6-4.0 t left.
/// </summary>
public static class IgnitionSearch
{
    private const int NX = 14;

    /// <summary>
    /// A plan's integrated phantom: every interval's defect (what its dynamics do not explain) summed, the velocity ones carried to the plan's end. |position| m and
    /// |velocity| m/s, and the vertical parts signed (+ up: the plan is held up by force it does not have).
    /// </summary>
    public readonly record struct Phantom(double PosM, double VelMs, double Z, double Vz)
    {
        public static readonly Phantom Unknown = new(double.NaN, double.NaN, double.NaN, double.NaN);
    }

    /// <summary>The integrated phantom of the interval defects <paramref name="defects"/> ((n - 1) * 14, Scvx6DofSolver.IntervalDefects) of an n-node plan whose node k is at <paramref name="nodeTime"/>(k) s.</summary>
    public static Phantom PhantomOf(double[] defects, int n, Func<int, double> nodeTime)
    {
        if (defects == null || n < 2 || defects.Length < (n - 1) * NX)
            return Phantom.Unknown;
        double tEnd = nodeTime(n - 1);
        double px = 0, py = 0, pz = 0, vx = 0, vy = 0, vz = 0;
        for (int k = 0; k < n - 1; k++)
        {
            double carry = tEnd - nodeTime(k + 1);
            int o = k * NX;
            px += defects[o] + defects[o + 3] * carry;
            py += defects[o + 1] + defects[o + 4] * carry;
            pz += defects[o + 2] + defects[o + 5] * carry;
            vx += defects[o + 3];
            vy += defects[o + 4];
            vz += defects[o + 5];
        }
        return new Phantom(Math.Sqrt(px * px + py * py + pz * pz), Math.Sqrt(vx * vx + vy * vy + vz * vz), pz, vz);
    }

    /// <summary>
    /// What a physical plan keeps within, from the catcher's own numbers where it states them: the integrated phantom velocity and the end's speed off its target within
    /// the speed the catcher takes at the end (ApproachEnvelope.EndSpeedMs), the end within the funnel's radius at the bottom (FunnelWall.R0); the mass floor as the
    /// corridor has it. Without them, the fallbacks given (the warm gate's own tolerances in flight).
    /// </summary>
    public sealed record Limits(double PhantomVelMs, double EndPosM, double EndSpeedMs, double MassFloorKg)
    {
        public static Limits For(CatchCorridorValues? values, double fallbackPosM, double fallbackSpeedMs)
        {
            double speed = values?.Envelope is { EndSpeedMs: > 0.0 } e ? e.EndSpeedMs : fallbackSpeedMs;
            double pos = values?.Funnel is { R0: > 0.0 } f ? f.R0 : fallbackPosM;
            return new Limits(speed, pos, speed, values?.MassFloorKg ?? 0.0);
        }
    }

    /// <summary>One candidate coast as the host solved it, and the numbers it is judged on.</summary>
    public sealed record Candidate
    {
        /// <summary>The candidate's coast, s from the search's start: its time to ignition.</summary>
        public double Coast { get; init; }
        /// <summary>A plan came through the warm gate.</summary>
        public bool Solved { get; init; }
        /// <summary>The warm gate's ratio (horizon-weighted), +infinity for none.</summary>
        public double Gate { get; init; } = double.PositiveInfinity;
        /// <summary>The plan's burn, s.</summary>
        public double Burn { get; init; } = double.NaN;
        /// <summary>The plan's worst defect over every interval as a multiple of the warm gate's tolerances, no far slack.</summary>
        public double Whole { get; init; } = double.NaN;
        public Phantom Phantom { get; init; } = Phantom.Unknown;
        /// <summary>The corridor's excess (Scvx6DofSolver.CatchExcessOf): its Worst over 0 is outside the corridor or under the mass floor.</summary>
        public CatchExcess? Excess { get; init; }
        public double EndMassKg { get; init; } = double.NaN;
        public double MassFloorKg { get; init; }
        /// <summary>The plan's end off its target, m and m/s.</summary>
        public double EndMissM { get; init; } = double.NaN;
        public double EndSpeedMissMs { get; init; } = double.NaN;
        /// <summary>The height the plan lights at, m (its ignition node's z).</summary>
        public double IgnitionHeightM { get; init; } = double.NaN;
        /// <summary>
        /// A catch's THRUST RESERVE (CatchThrustReserve), as the plan's worst use of it over its burning nodes: thrust over the ceiling (1 - r) of full thrust and
        /// thrust acceleration over the acceleration limit, as a share over (0 at the bound, negative under it). NaN when there is none to meet.
        /// </summary>
        public double ReserveOver { get; init; } = double.NaN;
        /// <summary>The reserve the plan was held to, the share of full thrust; NaN for none.</summary>
        public double ReserveShare { get; init; } = double.NaN;
        /// <summary>Wall time the candidate took, ms.</summary>
        public double Ms { get; init; }
        /// <summary>Why it is not physical; empty when it is (Judge).</summary>
        public string Why { get; init; } = "";
        public bool Physical => Solved && Why.Length == 0;
        /// <summary>Physical in every test but the thrust reserve: what the search falls back to, the earliest, when no candidate meets the reserve.</summary>
        public bool Workable => Solved && (Why.Length == 0 || Why.StartsWith(ReservePrefix, StringComparison.Ordinal));

        /// <summary>
        /// How deep the hull was inside a keep-out box when the host refused the candidate's plan for it before judging it (Ksa6DofGuidance's keep-out refusal at the
        /// gate), m; NaN for none. Read only by AFC_X_SEARCH_BRACKET and AFC_X_SEARCH_FALLBACK (Late).
        /// </summary>
        public double HullInsideM { get; init; } = double.NaN;
        /// <summary>Why it is not physical with the corridor's test left out (JudgeButCorridor); null when it was not judged so. Read only by CorridorOnly.</summary>
        public string? ButCorridor { get; init; }

        /// <summary>The hull inside a keep-out box past the tolerance, in the judged plan or in the host's refusal of it.</summary>
        public bool HullInside => HullInsideM > KeepOutInsideToleranceM || Excess is { KeepOutInsideM: > KeepOutInsideToleranceM };
        /// <summary>Refused on the corridor's tightening alone: outside it, every other test of Judge met (mass floor, end, reserve, phantom, gate, the hull kept out).</summary>
        public bool CorridorOnly => Solved && Why.Length > 0 && Excess is { Worst: > 0.0 } && ButCorridor is { Length: 0 };
        /// <summary>
        /// Refused as too LATE an ignition (AFC_X_SEARCH_BRACKET, AFC_X_SEARCH_FALLBACK): its hull inside a keep-out, or outside the corridor alone. Every other refusal
        /// (phantom, PrimalInfeasible, ends off, the gate, ...) is EARLY: the window of physical ignitions lies between the two kinds.
        /// </summary>
        public bool Late => HullInside || CorridorOnly;

        /// <summary>The candidate for the events log.</summary>
        public string Text()
        {
            if (!Solved)
                return FormattableString.Invariant($"{Coast:F2} s: {(Why.Length > 0 ? Why : "no plan")}");
            double massOver = double.IsFinite(EndMassKg) ? EndMassKg - MassFloorKg : double.NaN;
            return FormattableString.Invariant(
                $"{Coast:F2} s (lit {IgnitionHeightM:F0} m, burn {Burn:F1} s): gate {Gate:F2}, whole {Whole:F2}x, phantom {Phantom.VelMs:F2} m/s {Phantom.PosM:F1} m, corridor {Excess?.Worst ?? 0.0:F2}{(Excess is { Worst: > 0.0 } x ? " " + x.Family : "")}{(Excess is { KeepOutInsideM: > 0.0 } ki ? FormattableString.Invariant($" HULL {ki.KeepOutInsideM:F1} m INSIDE {ki.KeepOutInsideBox}") : "")}, reserve {ReserveShare:F2} used {ReserveOver:+0.00;-0.00}, mass {massOver:+0;-0} kg, end {EndMissM:F2} m {EndSpeedMissMs:F2} m/s -> {(Physical ? "PHYSICAL" : Why)}");
        }
    }

    /// <summary>The start of Judge's answer when the thrust reserve alone is not met (Candidate.Workable).</summary>
    public const string ReservePrefix = "the thrust reserve";

    /// <summary>How far over the reserve's bounds a plan may be, as a share: the solve's own tolerance, no slack.</summary>
    public const double ReserveTolerance = 0.01;

    /// <summary>How far the hull may be inside a keep-out box, m: none past the solve's own tolerance.</summary>
    public const double KeepOutInsideToleranceM = 0.05;

    /// <summary>Why <paramref name="c"/> is not physical under <paramref name="limits"/>, or empty when it is: every test the design names, the first failed.</summary>
    public static string Judge(Candidate c, Limits limits) => JudgeCore(c, limits, corridor: true);

    /// <summary>
    /// Judge with the corridor's test left out, the rest in their order (Candidate.ButCorridor): empty when the corridor's tightening is all that refuses
    /// <paramref name="c"/> (Candidate.CorridorOnly, AFC_X_SEARCH_FALLBACK). Judge stops at its first failed test and the corridor's comes before the mass floor, the
    /// end and the reserve, so its answer alone cannot say that.
    /// </summary>
    public static string JudgeButCorridor(Candidate c, Limits limits) => JudgeCore(c, limits, corridor: false);

    private static string JudgeCore(Candidate c, Limits limits, bool corridor)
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
        if (corridor && c.Excess is { Worst: > 0.0 } x)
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

    /// <summary>The search's steps: up from the coast in hand while physical, down while not, then halved to ToleranceS; candidates kept within [MinCoastS, MaxCoastS].</summary>
    public sealed record Options
    {
        public double[] UpStepsS { get; init; } = [1.0, 2.0, 4.0, 8.0];
        public double[] DownStepsS { get; init; } = [1.0, 2.0, 4.0, 8.0, 16.0];
        public double ToleranceS { get; init; } = 0.25;
        /// <summary>The earliest coast a candidate may have, s: lighting before the answer can land is no answer (IgnitionSearchRules.MinCandidateCoastS).</summary>
        public double MinCoastS { get; init; }
        public double MaxCoastS { get; init; } = double.PositiveInfinity;

        /// <summary>
        /// AFC_X_SEARCH_BRACKET (S14, an experiment; false is the search as it was): the down steps halve between a LATE refusal and the EARLY one under it
        /// (Candidate.Late), and skip the first step when the start's hull is inside a keep-out (Run).
        /// </summary>
        public bool Bracket { get; init; }

        /// <summary>
        /// AFC_X_SEARCH_FALLBACK (S13, an experiment; NaN is off, the search as it was): with nothing physical (nor workable) found and the start refused LATE, the
        /// candidate refused on the corridor alone (Candidate.CorridorOnly) with the least excess under this (normalised: CatchMarginTracker.NotMetAt, which the margin
        /// tracker reads as not met from), then the latest; none when that is the start itself (the lock stands there already: kept, as unset).
        /// </summary>
        public double FallbackCorridorMax { get; init; } = double.NaN;
    }

    /// <summary>
    /// What a search found: the latest physical coast (NaN for none), every candidate in the order tried, and whether it stopped on its time. ReserveMet false: none met
    /// the thrust reserve, and Coast is the EARLIEST workable one (Candidate.Workable): lighting earlier is the safe side. Fallback (AFC_X_SEARCH_FALLBACK): nothing
    /// physical, and Coast is the candidate refused on the corridor alone that Options.FallbackCorridorMax lets through. Bracket (AFC_X_SEARCH_BRACKET): what the
    /// bracket did, empty when it did nothing.
    /// </summary>
    public sealed record Result(bool Found, double Coast, double StartCoast, IReadOnlyList<Candidate> Tried, bool OutOfTime, string Note = "", bool ReserveMet = true,
                                bool Fallback = false, string Bracket = "")
    {
        public int Tests => Tried.Count;
        public Candidate? Best => !Found ? null
            : Fallback ? Tried.FirstOrDefault(c => c.Coast == Coast)
            : ReserveMet ? Tried.Where(c => c.Physical).MaxBy(c => c.Coast) : Tried.Where(c => c.Workable).MinBy(c => c.Coast);
        public static Result Nothing(double startCoast, string note) => new(false, double.NaN, startCoast, [], false, note);

        /// <summary>The search for the events log: from where, to what, and every candidate.</summary>
        public string Text()
        {
            string head = Found
                ? Fallback ? FormattableString.Invariant($"from a {StartCoast:F2} s coast, no physical ignition; SEARCH FALLBACK to the least corridor excess, {Best?.Excess?.Worst ?? double.NaN:F2}: ignition in {Coast:F2} s")
                : ReserveMet ? FormattableString.Invariant($"from a {StartCoast:F2} s coast, the latest physical ignition is in {Coast:F2} s")
                : FormattableString.Invariant($"from a {StartCoast:F2} s coast, NONE MEETS THE THRUST RESERVE: the earliest workable ignition is in {Coast:F2} s")
                : FormattableString.Invariant($"from a {StartCoast:F2} s coast, no physical ignition");
            if (Note.Length > 0)
                head += " (" + Note + ")";
            if (Bracket.Length > 0)
                head += " (" + Bracket + ")";
            if (OutOfTime)
                head += ", OUT OF TIME";
            return head + FormattableString.Invariant($", {Tests} tests: ") + string.Join("; ", Tried.Select(c => c.Text()));
        }
    }

    /// <summary>
    /// The search: <paramref name="test"/> solves and judges one coast. From <paramref name="startCoast"/> (the plan in hand's): physical, up by the steps until one is
    /// not; not, down by the steps until one is; then halved between the latest physical and the earliest not to ToleranceS. <paramref name="outOfTime"/>, asked before
    /// every test after the first, stops it with what it has. Each coast is tested once.
    /// <para>
    /// LATER TOO (2026-11-30): when neither the start nor any step down is physical, the steps UP are tried as well, each by <paramref name="testCold"/> (seeded cold:
    /// a ballistic coast, then a burn at the plan's thrust ceiling; <paramref name="test"/> when null), and from the first physical one the search goes on up and halves
    /// as from a physical start. WHY (the 12:38-16:07 catches): the first search found a 16-20 s burn lit ~500 m, every later search started at that plan's coast and
    /// stepped only down, and every candidate seeded warm from the long burn came back PrimalInfeasible down to the least lead, so the first find stood all the way.
    /// </para>
    /// </summary>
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
        // AFC_X_SEARCH_BRACKET: what it did, for the events log; nothing while it is off.
        var bracketNotes = new List<string>();
        int bracketTests = 0;
        var open = new List<(double Late, double Early)>();
        double skipped = double.NaN;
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
            if (!o.Bracket)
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
            else
            {
                DownBracketed(first);
                // A LATE start: what lies later than it is later still, so the brackets under it go before the later, cold tries.
                if (first.Late)
                    HalveOpen();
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
            // An EARLY start (the warm seed's PrimalInfeasible, which the cold tries are for): its brackets after them, with what time is left.
            if (o.Bracket && !first.Late)
                HalveOpen();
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
        string bracketText = bracketNotes.Count > 0 || bracketTests > 0
            ? "BRACKET: " + string.Join(", ", bracketNotes) + FormattableString.Invariant($"; {bracketTests} tests halving")
            : "";
        if (double.IsFinite(best))
            return new Result(true, best, c0, tried, stopped, Bracket: bracketText);
        // None meets the thrust reserve: the earliest that is physical but for it, never the latest.
        double earliest = double.NaN;
        foreach (Candidate c in tried)
            if (c.Workable && !(c.Coast >= earliest))
                earliest = c.Coast;
        // AFC_X_SEARCH_FALLBACK: nothing physical or workable, and the start (the lock's own coast) refused LATE: the candidate refused on the corridor's tightening
        // alone, its hull kept out, with the least excess within the cap, then the latest.
        if (!double.IsFinite(earliest) && double.IsFinite(o.FallbackCorridorMax) && first is { Late: true })
        {
            Candidate? fallback = null;
            foreach (Candidate c in tried)
            {
                // Under the cap, as the margin tracker counts it: an excess at NotMetAt reads as not met (CatchMarginTracker, CatchApproach's first plan).
                if (!c.CorridorOnly || c.HullInside || !(c.Excess!.Worst < o.FallbackCorridorMax))
                    continue;
                if (fallback == null || c.Excess.Worst < fallback.Excess!.Worst || (c.Excess.Worst == fallback.Excess.Worst && c.Coast > fallback.Coast))
                    fallback = c;
            }
            // The start itself the best: the lock stands on it already, and re-locking it would only put in a plan already seconds old (the adoption backdates the
            // standby's plan age): kept, as unset, and said.
            if (fallback != null && ReferenceEquals(fallback, first))
                return new Result(false, double.NaN, c0, tried, stopped, FormattableString.Invariant(
                    $"SEARCH FALLBACK kept the lock: its own coast has the least corridor excess, {fallback.Excess!.Worst:F2}"), Bracket: bracketText);
            if (fallback != null)
                return new Result(true, fallback.Coast, c0, tried, stopped, Fallback: true, Bracket: bracketText);
        }
        return new Result(double.IsFinite(earliest), earliest, c0, tried, stopped, ReserveMet: !double.IsFinite(earliest), Bracket: bracketText);

        // AFC_X_SEARCH_BRACKET's down steps (Options.Bracket). As the steps without it, but:
        //  - a start whose hull is inside a keep-out skips the first step (1 s): in every no-find ladder of the 2026-12-11 night (mode D, the -8 s race) the step 1 s
        //    under a start in the hat was in the hat too. A physical coast there is still found by halving between the start and the next step's, and the skipped
        //    coast is tried last, with what time is left, if nothing physical was found at all;
        //  - a LATE refusal (Candidate.Late) followed by an EARLY one with nothing physical between them is a bracket of the window of physical ignitions. It is halved
        //    once at once only on the test the skip saved (a late middle moves its late side, any other refusal its early side, a physical middle is found and refined
        //    up to the late side); every other bracket waits. So no step down is ever tested later in the search than without the switch, and one that is physical is
        //    never lost to the budget: the race (hat, hat, corridor, phantom, physical at -8 s) with its start in the hat or outside the corridor alone, and the
        //    ladders with two brackets (review of 2026-12-12: halving every bracket at once lost them at the 4-6 test budgets flights have).
        //  Once the steps are done (or one is physical) each bracket still open is halved on with what time is left (HalveOpen).
        void DownBracketed(Candidate start)
        {
            Candidate prev = start;
            double prevCoast = c0;
            int saved = 0;
            bool found = false;
            for (int i = 0; i < o.DownStepsS.Length && !found; i++)
            {
                if (i == 0 && start.HullInside && o.DownStepsS.Length > 1 && Math.Max(c0 - o.DownStepsS[0], min) < c0 - 1e-9)
                {
                    skipped = Math.Max(c0 - o.DownStepsS[0], min);
                    saved++;
                    bracketNotes.Add(FormattableString.Invariant($"the {o.DownStepsS[0]:F2} s step skipped, the start in a keep-out"));
                    continue;
                }
                double cand = Math.Max(c0 - o.DownStepsS[i], min);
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
                if (prev.Late && !r.Late)
                {
                    double late = prevCoast, early = cand;
                    if (late - early > o.ToleranceS && saved > 0)
                    {
                        saved--;
                        bracketNotes.Add(FormattableString.Invariant($"{late:F2} s late, {early:F2} s early, halved at once"));
                        found = Halve(ref late, ref early);
                        if (found || stopped)
                            break;
                    }
                    else
                        bracketNotes.Add(FormattableString.Invariant($"{late:F2} s late, {early:F2} s early"));
                    if (late - early > o.ToleranceS)
                        open.Add((late, early));
                }
                hi = cand;
                prev = r;
                prevCoast = cand;
            }
        }

        // The brackets still open, then the skipped step. Open brackets are later than any physical coast found under them (a bracket halved to a find is not open),
        // the latest first: the first found in them is the latest.
        void HalveOpen()
        {
            for (int b = 0; b < open.Count && !stopped; b++)
            {
                (double late, double early) = open[b];
                if (double.IsFinite(lo) && !(late > lo))
                    continue;
                bool inThis = false;
                while (!inThis && !stopped && late - early > o.ToleranceS)
                    inThis = Halve(ref late, ref early);
                if (inThis)
                    break;
            }
            open.Clear();
            // The skipped step, last, and only with nothing physical found: under a find, the time left refines the find instead (the skipped coast lies between
            // the start and a step down, both LATE, or it was halved to already).
            if (!stopped && double.IsFinite(skipped) && !double.IsFinite(lo) && !tried.Exists(c => Math.Abs(c.Coast - skipped) < 1e-6))
            {
                Candidate? r = T(skipped);
                if (r != null)
                {
                    bracketTests++;
                    bracketNotes.Add(FormattableString.Invariant($"the skipped {skipped:F2} s tried last"));
                    if (r.Physical)
                    {
                        lo = skipped;
                        hi = c0;
                    }
                }
            }
        }

        // One test halfway between a LATE coast and an EARLY one under it: physical, it is the latest physical so far and the late side bounds it (lo, hi); not, the
        // side of its kind moves to it.
        bool Halve(ref double late, ref double early)
        {
            double mid = 0.5 * (late + early);
            int before = tried.Count;
            Candidate? r = T(mid);
            if (r == null)
                return false;
            bracketTests += tried.Count - before;
            if (r.Physical)
            {
                lo = mid;
                hi = late;
                return true;
            }
            if (r.Late)
                late = mid;
            else
                early = mid;
            return false;
        }
    }
}
