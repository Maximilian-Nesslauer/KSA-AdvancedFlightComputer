using System;
using System.Collections.Concurrent;
using System.Globalization;
using System.Threading;

namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>Where the mode flying the craft plans it across at <paramref name="simTime"/>, site frame, m (AFC_X_COAST_ON_PATH: bellyflop's plan, its aim offset taken off). False where it has no sample. Safe to call from the solve worker.</summary>
public delegate bool CoastPathSampler(double simTime, out double x, out double y);

/// <summary>
/// HARNESS EXPERIMENTS ON TOUCHDOWN GUIDANCE (2026-12-11 night hunt, hunt-synthesis.md S1, S4, S5, S6, S9), each read once from its environment variable and OFF when
/// unset, as in the game: with all of them unset the guidance does what it did before, to the bit.
///  AFC_X_STANDBY_KEEP=1 (S1): a catch's standby under bellyflop whose plan went stale (not drifted), under 6 s old with its ignition over 1 s ahead, keeps it and its
///   ignition lock instead of restarting cold, and bellyflop's hand-over takes it up to 6 s old; past that it restarts from the plan, not the formula.
///  AFC_X_LIT_FIXED_TIME=1 (S4): once lit, every re-solve ends where the first plan solved lit promised (sigma pinned) while over LateSigmaS of it is left,
///   re-committed after two pinned refusals.
///  AFC_X_LIT_END_ANCHOR=1 (S5): once lit, the burn-length change price is measured from that promised end while over LateSigmaS of it is left; and always, both
///   change prices from the published plan.
///  AFC_X_CYCLE_MS=n (S6): the warm re-solve's wall budget, ms, in place of CycleBudgetMs (never under it), while LateSigmaS or more of the burn is left.
///  AFC_X_COAST_ON_PATH=w (S9): Scvx6DofConfig.CoastPathWeight, a catch standby's coast priced against bellyflop's plan; AFC_X_COAST_ON_PATH_NO_SEARCH=1 leaves the
///   ignition search's candidates unpriced.
///  AFC_X_ADOPT_AGE=1 (S10): a catch standby's stale restart counts the plan's age from when an ignition search's plan was put in (IgnitionSearchAdoptedAt) where
///   that is later than the state it was solved from, so an adopted plan gets the full SixDofStandbyStaleRestartS from its adoption (IgnitionSearchRules.RestartAge).
///  AFC_X_LOCK_SETTLE=1 (S11): a lock the last search moved earlier by LockSettleMoveS or more does not let bellyflop's ignition-lead hand-over fire until the next
///   search lands or LockSettleS passes, unless the ignition is within LockSettleSafetyS (IgnitionSearchRules.LockSettleHolds).
///  AFC_X_LIT_END_BOUND=s (S12, s &gt;= 0): once lit, the burn ends no later than the end of the plan flying when the engine lit plus s (a one-sided bound,
///   LitEndBound; shortening free) while over LateSigmaS of it is left; AFC_X_LIT_END_SLIP_RATE=r lets s grow r s a second from the anchoring. Only a plan that
///   planned the ignition (a coast) anchors it; with none it is off that burn. Let go, and re-anchored on the next plan published, when the landing target moves
///   (the site or the end in its frame), after two bounded re-solves refused in a row (the next free, with the wide retry) and at a lit restart. Inert while
///   AFC_X_LIT_FIXED_TIME is set (S4 wins). Not meant to be combined with AFC_X_LIT_END_ANCHOR (S5 prices toward the first lit plan's end, not this anchor).
///  AFC_X_SEARCH_FALLBACK=1 (S13, mode-d.md's verifier F2): a catch's ignition search that finds nothing physical (nor workable) while a lock stands and the lock's
///   own coast (the search's start) was refused LATE (hull inside a keep-out, or outside the corridor alone) locks the candidate refused on the corridor's tightening
///   alone, under CatchMarginTracker.NotMetAt and its hull kept out, with the least excess and then the latest, as a physical find is locked and put in
///   (IgnitionSearch.Options.FallbackCorridorMax); each said "SEARCH FALLBACK". When that is the lock's own coast, the lock is kept as unset (and said).
///  AFC_X_SEARCH_BRACKET=1 (S14, the verifier's safer F1): the search's down steps halve between a LATE refusal and the EARLY one under it, and skip the 1 s step
///   under a start in a keep-out (IgnitionSearch.Options.Bracket). Only the test that skip saved halves a bracket at once; no step down is tested later than
///   unset, so a physical one is never lost to the budget, and the brackets still open are halved on what is left after the steps.
/// Each says itself once a flight (FirstAct, drained into the game log by the mode: GuidanceWindow.SayTouchdownSwitchNotes), so a harness log shows it was live.
/// </summary>
internal static class TouchdownSwitches
{
    internal static readonly bool StandbyKeep = Environment.GetEnvironmentVariable("AFC_X_STANDBY_KEEP") == "1";
    internal static readonly bool LitFixedTime = Environment.GetEnvironmentVariable("AFC_X_LIT_FIXED_TIME") == "1";
    internal static readonly bool LitEndAnchor = Environment.GetEnvironmentVariable("AFC_X_LIT_END_ANCHOR") == "1";
    internal static readonly double CycleMs = Positive("AFC_X_CYCLE_MS");
    internal static readonly double CoastOnPathWeight = Positive("AFC_X_COAST_ON_PATH");
    internal static readonly bool AdoptAge = Environment.GetEnvironmentVariable("AFC_X_ADOPT_AGE") == "1";
    internal static readonly bool LockSettle = Environment.GetEnvironmentVariable("AFC_X_LOCK_SETTLE") == "1";
    internal static readonly bool SearchFallback = Environment.GetEnvironmentVariable("AFC_X_SEARCH_FALLBACK") == "1";
    internal static readonly bool SearchBracket = Environment.GetEnvironmentVariable("AFC_X_SEARCH_BRACKET") == "1";

    /// <summary>AFC_X_LIT_END_BOUND (S12): the slip the lit burn's end may take past its anchor, s, 0 or more; NaN unset (or not a number), which is off.</summary>
    internal static readonly double LitEndBoundSlipS = NonNegative("AFC_X_LIT_END_BOUND");

    /// <summary>AFC_X_LIT_END_SLIP_RATE: how fast LitEndBoundSlipS grows from the anchoring, s a second, 0 unset.</summary>
    internal static readonly double LitEndSlipRate = NonNegative("AFC_X_LIT_END_SLIP_RATE") is double r && double.IsFinite(r) ? r : 0.0;

    /// <summary>
    /// AFC_X_LIT_END_BOUND is set and acts: not while AFC_X_LIT_FIXED_TIME is set, whose pin is the stronger rule (S4 wins; the two are never combined, so a pinned
    /// burn is never also bounded and a bound's re-anchor never meets the pin's re-commit).
    /// </summary>
    internal static bool LitEndBound => !double.IsNaN(LitEndBoundSlipS) && !LitFixedTime;

    /// <summary>
    /// AFC_X_COAST_ON_PATH_NO_SEARCH=1: the coast path price on the standby's own solves only, not on the ignition search's candidates. The search judges whether each
    /// candidate is physical, and a price that buys defect may turn more of them down and leave no lock (2026-12-11 review, S9-1): flown as its own variant.
    /// </summary>
    internal static readonly bool CoastOnPathNoSearch = Environment.GetEnvironmentVariable("AFC_X_COAST_ON_PATH_NO_SEARCH") == "1";

    /// <summary>Whether any touchdown config may carry a coast path price (AFC_X_COAST_ON_PATH, or AFC_XCFG_CoastPathWeight through TouchdownExperiment): the mode builds the reference only then.</summary>
    internal static readonly bool CoastPathAny = CoastOnPathWeight > 0.0 || Positive("AFC_XCFG_CoastPathWeight") > 0.0;

    /// <summary>The first act of each switch in a flight.</summary>
    [Flags]
    internal enum Act
    {
        StandbyKeep = 1,
        LitFixedTime = 2,
        LitEndAnchor = 4,
        CycleMs = 8,
        CoastOnPath = 16,
        PublishedAnchor = 32,
        AdoptAge = 64,
        LitEndBound = 128,
        LitEndBoundOff = 256,
        SearchFallback = 512,
        SearchBracket = 1024,
    }

    private static int _said;
    private static readonly ConcurrentQueue<string> Notes = new();

    /// <summary>Queues <paramref name="text"/> for the game log the first time <paramref name="act"/> happens this flight, and says whether it did; any thread.</summary>
    internal static bool FirstAct(Act act, string text)
    {
        if ((Interlocked.Or(ref _said, (int)act) & (int)act) != 0)
            return false;
        Notes.Enqueue(text);
        return true;
    }

    /// <summary>Queues <paramref name="text"/> for the game log every time; any thread.</summary>
    internal static void Note(string text) => Notes.Enqueue(text);

    /// <summary>The next note queued, or false.</summary>
    internal static bool TryTake(out string text) => Notes.TryDequeue(out text!);

    /// <summary>A new flight: every switch says itself again the first time it acts.</summary>
    internal static void NewFlight() => Interlocked.Exchange(ref _said, 0);

    // NaN unless the variable is a finite number 0 or more.
    private static double NonNegative(string name)
        => double.TryParse(Environment.GetEnvironmentVariable(name), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && v >= 0.0 && double.IsFinite(v) ? v : double.NaN;

    private static double Positive(string name)
        => double.TryParse(Environment.GetEnvironmentVariable(name), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) && v > 0.0 && double.IsFinite(v) ? v : 0.0;
}
