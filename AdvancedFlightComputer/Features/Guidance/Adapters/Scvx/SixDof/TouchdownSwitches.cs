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
///  AFC_X_RETRO_KEEP=1 (2026-12-13): the same keep for a catch's standby in a retro glide (entry guidance's, a Super Heavy's), and that glide's hand-over and its
///   claim take a plan up to 2.5 s old as bellyflop's do, the kept plan up to 6 s (CatchApproachRules.StandbyKeep, RetroHandoverAgeS).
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
    internal static readonly bool RetroKeep = Environment.GetEnvironmentVariable("AFC_X_RETRO_KEEP") == "1";
    internal static readonly bool LitFixedTime = Environment.GetEnvironmentVariable("AFC_X_LIT_FIXED_TIME") == "1";
    internal static readonly bool LitEndAnchor = Environment.GetEnvironmentVariable("AFC_X_LIT_END_ANCHOR") == "1";
    internal static readonly double CycleMs = Positive("AFC_X_CYCLE_MS");
    internal static readonly double CoastOnPathWeight = Positive("AFC_X_COAST_ON_PATH");
    internal static readonly bool AdoptAge = Environment.GetEnvironmentVariable("AFC_X_ADOPT_AGE") == "1";
    internal static readonly bool LockSettle = Environment.GetEnvironmentVariable("AFC_X_LOCK_SETTLE") == "1";
    internal static readonly bool SearchFallback = Environment.GetEnvironmentVariable("AFC_X_SEARCH_FALLBACK") == "1";
    internal static readonly bool SearchBracket = Environment.GetEnvironmentVariable("AFC_X_SEARCH_BRACKET") == "1";

    /// <summary>
    /// AFC_X_APPROACH_DECEL=a (2026-12-12 night, the creep hunt): the catch's approach speed envelope (CatchCorridorSpec.ApproachDecelMs2, the sink allowed at each height
    /// over the catch point sqrt(v^2 + 2 a h)) in place of the catch file's approachDecelMs2 (0, off, in KSAStarship's file); AFC_X_APPROACH_END_SPEED=v its end speed
    /// in place of approachEndSpeedMs. NaN / 0 unset: the file's.
    /// </summary>
    internal static readonly double ApproachDecelMs2 = NonNegative("AFC_X_APPROACH_DECEL");
    internal static readonly double ApproachEndSpeedMs = Positive("AFC_X_APPROACH_END_SPEED");

    /// <summary>
    /// AFC_X_LATE_TILT_WEIGHT=w, AFC_X_LATE_TILT_BELOW=m, AFC_X_LATE_TILT_DEG=d (2026-12-13 night, the creep hunt): the catch's late tilt price
    /// (CatchAimRules.WithLateTilt) at this weight, from this height, at this free tilt, in place of LateTiltWeight / LateTiltBelowM / LateTiltDeg; 0 weight for
    /// none. Unset: the rule's own. The harness ship at 004520 hovered 9 s at 30 m sliding 8 m in at the price's 1 deg.
    /// </summary>
    internal static readonly double LateTiltWeight = NonNegative("AFC_X_LATE_TILT_WEIGHT");
    internal static readonly double LateTiltBelowM = NonNegative("AFC_X_LATE_TILT_BELOW");
    internal static readonly double LateTiltDeg = Positive("AFC_X_LATE_TILT_DEG");

    /// <summary>AFC_X_FUNNEL_SLOPE=s, AFC_X_FUNNEL_FLARE=f (2026-12-13 night): the catch funnel's slope and open-side flare in place of the file's, to bring the plan onto the axis higher.</summary>
    internal static readonly double FunnelSlope = Positive("AFC_X_FUNNEL_SLOPE");
    internal static readonly double FunnelFlare = Positive("AFC_X_FUNNEL_FLARE");

    /// <summary>AFC_X_CATCH_SINK=0 (2026-12-13): a catch's plan without its sink funnel (Ksa6DofSetup, CatchAimRules.CatchSinkPerM), as before that night. Unset: on.</summary>
    internal static readonly bool CatchSinkOn = Environment.GetEnvironmentVariable("AFC_X_CATCH_SINK") != "0";

    /// <summary>AFC_X_FOLLOW_TOWER_MIN=m (2026-12-13, an experiment): bellyflop's follow of touchdown keeps a catch's aim at least this far out on the tower's side
    /// (HandoverAimRules.CatchTowerSideMinM, 0). The night's hovers all came after the follow walked the aim from 41 m to ~10 m out and the lit flip threw the ship
    /// 7-10 m past the axis. Unset: the constant.</summary>
    internal static readonly double FollowTowerMinM = Positive("AFC_X_FOLLOW_TOWER_MIN");

    /// <summary>
    /// ALONG THE CATCH AXIS (2026-12-13, the user: "it should approach / burn almost entirely along the catch axis for catches"; CatchApproachRules' RetroLateAlphaDeg,
    /// RetroGateSpeedMs and GlideCatchAxisCone*), retro-glide catches only, all ON unless switched off:
    ///  AFC_X_GLIDE_LATE_AOA=deg the late glide's angle-of-attack cap (0 off), AFC_X_GLIDE_LATE_AOA_BELOW=m the height it applies in full under.
    ///  AFC_X_GLIDE_GATE=0 no approach gate at the glide's ignition; AFC_X_GLIDE_GATE_MS=v its dead band, AFC_X_GLIDE_GATE_W=w its weight (0 allocates nothing).
    ///  AFC_X_AXIS_CONE=1 the axis cone on touchdown's lit burn (off by default, see AxisConeOff); AFC_X_AXIS_CONE_B=b its slope, AFC_X_AXIS_CONE_W=w its weight.
    ///  AFC_X_GLIDE_CATCH_TILT=deg (an experiment, OFF unset): the glide catch's burn held within deg of vertical (CatchApproachRules.GlideCatchTiltDegFor).
    ///  AFC_X_GLIDE_COAST_ROLL_FREE=0 the catch twist priced on a glide catch's coast again (GlideCoastRollFreeOff); AFC_X_RETRO_KEPT_PLAN=0 no standby or
    ///  hand-over on the plan entry guidance keeps flying through a cold retry (RetroKeptPlanOff). Both ON unset, since 2026-12-13.
    /// NaN (or 0 where it says so) unset: the rules' own.
    /// </summary>
    internal static readonly double GlideLateAoaDeg = NonNegative("AFC_X_GLIDE_LATE_AOA");
    internal static readonly double GlideLateAoaBelowM = Positive("AFC_X_GLIDE_LATE_AOA_BELOW");
    internal static readonly bool GlideGateOff = Environment.GetEnvironmentVariable("AFC_X_GLIDE_GATE") == "0";
    internal static readonly double GlideGateMs = NonNegative("AFC_X_GLIDE_GATE_MS");
    internal static readonly double GlideGateWeight = NonNegative("AFC_X_GLIDE_GATE_W");
    // The glide's line and gate from the hand-over (2026-12-14, CatchApproachRules.RetroGateLeadSFor): OFF by default (AFC_X_GLIDE_GATE_LEAD=1 turns it on). Flown
    // 2026-12-14 10:55 with the axis cone: the glide's cold solves hit their 150-iteration limit at 17.7, 15.0 and 12.4 km and re-solves were refused on mass from
    // 19.7 km, so it flew an old plan most of the way down (offline it took 29 iterations against 18).
    internal static readonly bool GlideGateLeadOff = Environment.GetEnvironmentVariable("AFC_X_GLIDE_GATE_LEAD") != "1";
    // The glide's approach funnel (2026-12-13, CatchApproachRules.RetroFunnelFor): OFF by default since 2026-12-14 (AFC_X_GLIDE_FUNNEL=1 turns it on); _MS, _BASE,
    // _PER_KM, _W its speed, base height, widening and weight. In the flight of 2026-12-13 21:27 it asked braking the air could not give: the plan's burn grew to
    // 18.6 s, re-solves were refused on mass from 38 km down and the glide handed over at 2967 m with no plan.
    internal static readonly bool GlideFunnelOff = Environment.GetEnvironmentVariable("AFC_X_GLIDE_FUNNEL") != "1";
    internal static readonly double GlideFunnelMs = NonNegative("AFC_X_GLIDE_FUNNEL_MS");
    internal static readonly double GlideFunnelBaseM = NonNegative("AFC_X_GLIDE_FUNNEL_BASE");
    internal static readonly double GlideFunnelPerKm = NonNegative("AFC_X_GLIDE_FUNNEL_PER_KM");
    internal static readonly double GlideFunnelWeight = NonNegative("AFC_X_GLIDE_FUNNEL_W");
    // OFF by default (AFC_X_AXIS_CONE=1 turns it on). With it, the Super Heavy standby's cold solves stalled on a qz defect at interval 0 in the flights of
    // 2026-12-13 16:39 and 16:41; turned back on 2026-12-14, the 10:55 flight's standby lost its plan at 6.8 km (ry refused at interval 2) and its cold solves
    // stalled on wx/wz nine times down to 3.9 km. It is still the only rule that prices the burn swinging wide of the axis.
    internal static readonly bool AxisConeOff = Environment.GetEnvironmentVariable("AFC_X_AXIS_CONE") != "1";
    internal static readonly double AxisConeB = NonNegative("AFC_X_AXIS_CONE_B");
    internal static readonly double AxisConeWeight = NonNegative("AFC_X_AXIS_CONE_W");
    internal static readonly double GlideCatchTiltDeg = Positive("AFC_X_GLIDE_CATCH_TILT");

    /// <summary>
    /// AFC_X_GLIDE_COAST_ROLL_FREE=0 (2026-12-13): a retro-glide catch's coast priced on the catch twist again at the quarter share, as before
    /// (CatchApproachRules.TwistCoastShareFor). Unset: no twist price on that coast. WHY: the Super Heavy standby's cold solves of 16:39, 16:41 and 16:53 stalled on qz
    /// at interval 0 from 16 km down; the price made a roll jump on interval 0, paid in virtual control, cheaper than rolling 40-50 deg out honestly (on the grid fins and RCS; it stalled offline even with 8-15x the RCS's roll torque).
    /// </summary>
    internal static readonly bool GlideCoastRollFreeOff = Environment.GetEnvironmentVariable("AFC_X_GLIDE_COAST_ROLL_FREE") == "0";

    /// <summary>
    /// AFC_X_RETRO_KEPT_PLAN=0 (2026-12-13): a retro-glide catch's standby and hand-over stop while entry guidance cold-retries, as before
    /// (CatchApproachRules.RetroPreparePlan). Unset: they run on the plan the glide keeps flying (Drop3Dof), and the standby's cold seeds follow it (EntrySeedPath). WHY: at 16:53 the dropped guidance had no published
    /// plan from 3.9 km down, so the standby, the hand-over and the no-plan backstop never ran, and the booster crashed with no hand-over.
    /// </summary>
    internal static readonly bool RetroKeptPlanOff = Environment.GetEnvironmentVariable("AFC_X_RETRO_KEPT_PLAN") == "0";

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
