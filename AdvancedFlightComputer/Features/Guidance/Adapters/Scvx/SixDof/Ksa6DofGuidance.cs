#nullable disable


namespace AdvancedFlightComputer.Features.Guidance;

using System;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Guidance.Conic;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// 6-DOF powered descent as straight model-predictive control.
///  Every cycle: re-solve from the LIVE vehicle state, then apply the optimiser's own controls, interpolated along the fresh trajectory. That is the whole algorithm.
/// MPC gets its feedback from re-solving at the measured state, which is the point of it - but only from the re-solves that are accepted. Between them, and through a run of refused ones, the plan's thrust is corrected by Tracker6Dof when the caller passes one; its torques are flown as planned.
///  The optimiser's control IS the actuator command: u = (tdx, tdy, T, tau_roll) is a gimbal deflection, an axial thrust and a roll torque. Applying it means torque  = r_T x T_body = (LArm*tdy, -LArm*tdx, tau_roll) thrust  = T, in NEWTONS and nothing else. Converting that thrust into a KSA throttle needs the vehicle's LIVE capability and so belongs at the KSA boundary, not here - see Command. Attitude then evolves from the torque that deflection produces, exactly as the model's own dynamics say it will.
///  NODE 0 IS THE VEHICLE, and that has to be enforced rather than assumed. The subproblem pins it as an equality (`X[0][i] = x0[i]`), but the plan we read back is the SCvx REFERENCE trajectory, which only advances on an ACCEPTED step. Reseed sets that reference to the previous plan shifted forward - whose node 0 is the old plan's node `shift`, NOT the vehicle. So a cycle where the ratio test accepts nothing leaves a plan anchored an interval away from the vehicle, and the commands are read at the wrong point on it. AnchorOffsetM measures exactly that, and a plan is refused if it is not anchored.
///  NOT THREADED. A re-solve costs ~33 ms in the caller's frame.
/// </summary>
public sealed class Ksa6DofGuidance : IDisposable
{
    public void Dispose() => _solver.Dispose();
    private const int NX = 14;
    /// <summary>The control count, the base controls and the craft's fins (Scvx6DofConfig.NU).</summary>
    private int NU => _cfg.NU;

    /// <summary>Quaternion offset in the state vector, for the seed resampling below.</summary>
    private const int IQ = Dynamics6Dof.IQ;

    private readonly Scvx6DofConfig _cfg;
    private readonly Dynamics6Dof.Params _dyn;
    private readonly Scvx6DofSolver _solver;
    private readonly int _n;
    private readonly double _lateralTorqueLeadS;

    // Immutable snapshot of mutable _dyn and _dyn.BodyAero fields published after each CommitInputs so main-thread readers never race with the solve worker.
    private sealed class ModelSnapshot
    {
        public readonly Dynamics6Dof.Params Dyn;
        public readonly double3 Inertia;
        public readonly double3 MomentBiasPerPa;
        public readonly double3 AccelBias;

        public ModelSnapshot(Dynamics6Dof.Params dyn, double3 accelBias)
        {
            Dyn = dyn;
            Inertia = new double3(dyn.Ixx, dyn.Iyy, dyn.Izz);
            MomentBiasPerPa = dyn.BodyAero is { } b ? new double3(b.MomentBiasXPerPa, b.MomentBiasYPerPa, b.MomentBiasZPerPa) : default;
            AccelBias = accelBias;
        }
    }

    private volatile ModelSnapshot _snapshot;

    private static ModelSnapshot SnapshotOf(Dynamics6Dof.Params dyn, double3 accelBias)
    {
        Dynamics6Dof.Params copy = dyn.ShallowClone();
        if (copy.BodyAero != null)
            copy.BodyAero = copy.BodyAero.ShallowClone();
        return new ModelSnapshot(copy, accelBias);
    }

    /// <summary>
    /// The plan as the SIM THREAD sees it - the only guidance state that crosses a thread boundary. Written by one reference assignment at the end of a successful solve, so a reader gets a whole plan or the previous whole plan, never a mixture. See Ksa6DofPlan.
    ///  volatile so the publish is not reordered ahead of the array writes that build it. Everything else in this class is the solve's own working state and stays private to whichever thread is solving.
    /// </summary>
    private volatile Ksa6DofPlan _published;

    /// <summary>The plan currently being flown, or null before the first solve lands.</summary>
    public Ksa6DofPlan Published => _published;

    /// <summary>The plan published before <see cref="Published"/>, flown while a delay-compensated plan's start (its SolveTime, a lead ahead of its dispatch) is still to come (FlyingPlanAt).</summary>
    private Ksa6DofPlan _publishedBefore;

    /// <summary>AFC_X_SOLVE_LEAD=1 (SixDof's delay compensation): a plan stamped ahead of the sim clock waits behind the plan before it. Off, a plan is flown from its node 0 as soon as it lands, as before - the predicted standby stamps its plans at a forecast ignition time and is left as it was.</summary>
    internal static readonly bool SolveLeadOn = Environment.GetEnvironmentVariable("AFC_X_SOLVE_LEAD") == "1";

    /// <summary>The plan being flown at <paramref name="simNow"/>: <paramref name="newest"/>, or with the delay compensation on, the plan before it while the newest's start is still to come and the one before has not run out.</summary>
    private Ksa6DofPlan FlyingPlanAt(Ksa6DofPlan newest, double simNow)
    {
        if (SolveLeadOn && newest != null && simNow < newest.SolveTime && _publishedBefore is { } before
            && !ReferenceEquals(before, newest) && simNow >= before.SolveTime && simNow - before.SolveTime <= before.Duration)
            return before;
        return newest;
    }

    private double[] _planX = [];
    private double[] _planU = [];
    private double _planSigma;
    private double _planCoast;          // the coast before ignition at the solve, s; 0 without a coast
    private double _solveTime;          // sim time at which node 0 was the vehicle

    // Track's working trajectory: the solver's latest reference and when its node 0 was the vehicle, kept whether or not it passed the gate.
    private double[] _workX = [];
    private double[] _workU = [];
    private double _workSigma;
    private double _workCoast;
    private double _workTime = double.NegativeInfinity;

    public ScvxStatus Status { get; private set; } = ScvxStatus.Failed;
    public string Error { get; private set; } = "";
    public int LastIterations { get; private set; }
    public ScvxIteration LastIteration => _solver.Trace.Count > 0 ? _solver.Trace[^1] : default;
    public string LastSubproblemFailure => _solver.LastFailureReason;
    public int SubproblemIterationCap => _solver.MaxSubproblemIterations;
    public int AcceptedSteps { get; private set; }
    public double LastSolveMs { get; private set; }
    public bool HasPlan => _planX.Length > 0;

    /// <summary>The plan's burn time (the solver's free final time), seconds. With a coast (HasCoast) the plan runs Coast + Sigma.</summary>
    public double Sigma => _planSigma;

    // ------------------------------------------------------------------ THE COAST BEFORE IGNITION
    //  With Scvx6DofConfig.CoastIntervals the plan opens with a coast, engine off, whose duration - the time to ignition - the solver chooses. Each re-solve carries the coast down with the clock; a second out the ignition time is LOCKED (a fuel-optimal plan always lights as late as it can, so a free ignition slides later on every re-solve), and once the engine is lit the coast is pinned at zero. One node grid throughout, so the warm start carries through ignition.

    /// <summary>Whether the plans open with a coast before ignition.</summary>
    public bool HasCoast => _cfg.HasCoast;

    /// <summary>The solve's working reference as a plan anchored at <paramref name="simNow"/>, for the log: a cold solve's seed or its latest iterate, flown by nothing. Read it only while the worker is idle.</summary>
    public Ksa6DofPlan WorkingPlan(double simNow)
        => new((double[])_solver.ReferenceX.Clone(), (double[])_solver.ReferenceU.Clone(), _solver.Sigma, simNow, _n,
               _solver.CoastSigma, _cfg.CoastIntervals);

    /// <summary>The coast of the solve in progress, s. Read it only while the worker is idle.</summary>
    public double WorkingCoast => _solver.CoastSigma;

    /// <summary>The ignition the solve in progress plans, sim time (its coast from the time its last iteration was anchored at); NaN without a coast. Read it only while the worker is idle.</summary>
    public double WorkingIgnitionAt => _ignitionAt;

    /// <summary>The published plan's coast at its solve, s: its time to ignition then.</summary>
    public double Coast => _planCoast;

    /// <summary>
    /// Set by the mode once the engine is lit: the coast is over and pinned at zero from then on. For a catch it also lifts the plan's thrust ceiling from 1 - r to
    /// CatchThrustReserve.LitShare (0.90), so the re-solves after ignition may catch up: the reserve shapes the ignition only. A node rebuild carries it across.
    ///  THE CEILING MOVES AT THE NEXT SOLVE'S ENTRY (ApplyLitShare, from CommitInputs), not here (2026-12-06 review, F23): the mode sets this on the flight thread,
    ///  often in the step right after dispatching a re-solve, and the subproblem re-reads PlanThrustShare on every SCvx iteration, so the solve in flight changed its
    ///  ceiling partway through, against the worker's contract (collect before changing the solver). Setting it only latches the flag.
    /// </summary>
    public bool EngineLit
    {
        get => _engineLit;
        set
        {
            // AFC_X_LIT_END_BOUND: the plan flying as the engine lights, for the first lit Update to anchor the bound on (one reference read; nothing while it is off).
            if (value && !_engineLit && TouchdownSwitches.LitEndBound)
                _planAtIgnition = _published;
            _engineLit = value;
        }
    }

    /// <summary>
    /// EngineLit set on a standby whose engine another guidance lit (entry guidance's own burn, ThreeDof): the same flag, but its plan was flown by nobody, so it is no
    /// lit end bound's anchor (AFC_X_LIT_END_BOUND: the bound stays off for that burn). Exactly EngineLit = true while the switch is off.
    ///  WHY HERE, NOT IN TRACK (2026-12-12 S12 review, E): Track let go of the plan at ignition whenever it ran lit, and a standby Track dispatched before the hand-over
    ///  could run after it, on the guidance now flying, and take away the anchor of the plan that really was flying when the engine lit.
    /// </summary>
    public void LitByAnotherGuidance()
    {
        _planAtIgnition = null;
        _engineLit = true;
    }

    private volatile bool _engineLit;

    /// <summary>
    /// A lit catch's ceiling (EngineLit): LitShare; and, for any lit plan, LIT AGGRESSION's price on the burn time (LitTimePrice, from LitAggression). Only where
    /// nothing solves on this config: a solve's entry (CommitInputs), or a guidance not yet handed out (SeedFrom).
    /// </summary>
    private void ApplyLitShare()
    {
        if (_engineLit && _cfg is { HasCatch: true })
            _cfg.PlanThrustShare = AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchThrustReserve.Ceiling(1.0 - _cfg.PlanThrustShare, engineLit: true);
        double g = Math.Sqrt(_baseGravity.X * _baseGravity.X + _baseGravity.Y * _baseGravity.Y + _baseGravity.Z * _baseGravity.Z);
        _cfg.TimeWeight = LitTimePrice.TimeWeight(_timeWeightBuilt, _engineLit, LitAggression, _dyn.Alpha, g);
    }

    /// <summary>
    /// LIT AGGRESSION, 0 to 1 (LitTimePrice): once the engine is lit, each second of burn is priced this many seconds of hover, so the re-solves stop stretching the
    /// end for nothing; 0 for none. Set by the mode each step (the 6-DOF gauge's LIT AGGRESSION); read at the next solve's entry (ApplyLitShare). A rebuild carries it.
    /// </summary>
    public double LitAggression { get; set; }

    // The burn time's price as the setup built it (Scvx6DofConfig.TimeWeight), which LIT AGGRESSION adds to once lit.
    private readonly double _timeWeightBuilt;

    /// <summary>Time to ignition, s, under which the ignition time is locked.</summary>
    public double IgnitionLockS { get; set; } = 1.0;

    /// <summary>
    /// THE HAND-OVER START (GuidanceWindow.BellyflopForecastOrigin): how far ahead of the clock the state the next solve starts from is forecast, s; 0 for the craft as
    /// measured. Written into each plan published (Ksa6DofPlan.ForecastLeadS). Set by the mode while the worker is idle, as Inputs is.
    /// </summary>
    public double ForecastLeadS { get; set; }

    /// <summary>ForecastLeadS as the solve under way began (CommitInputs).</summary>
    private double _solveForecastLeadS;

    /// <summary>Longest a re-solve may move its start back, s (SinceBase).</summary>
    private const double MaxStartBackS = 30.0;

    /// <summary>
    /// The time from a reference's node 0 to <paramref name="simNow"/>, s, for the shift that moves the reference on to the solve's start: never negative, but in the
    /// coast before ignition, where a start that moved back (a forecast start renewed earlier, or the measured state after a forecast: Ksa6DofPlan.ForecastLeadS)
    /// lengthens the coast by as much (Shorten), so the ignition stays where it was rather than moving back with the start. Not with AFC_X_SOLVE_LEAD's plans stamped
    /// ahead, which wait for their own start (FlyingPlanAt).
    /// </summary>
    private double SinceBase(double simNow, double baseTime)
    {
        double since = simNow - baseTime;
        if (since >= 0.0 || double.IsNaN(since))
            return Math.Max(since, 0.0);
        return _cfg.HasCoast && !EngineLit && !SolveLeadOn ? Math.Max(since, -MaxStartBackS) : 0.0;
    }

    /// <summary>The locked ignition, sim time, or NaN while it is free.</summary>
    public double LockedIgnition => _lockedIgnition;

    /// <summary>
    /// NO LIGHT ON A POOR PLAN (GuidanceWindow.CatchIgnitionHeld): while set and the engine not lit, the ignition is free on every re-solve, neither locked nor held by
    /// NO LATER IGNITION, and a coast that has run out is seeded IgnitionLockS * 2 on, so a re-solve may light later; NO LATER IGNITION's anchor starts again on the
    /// first plan published after the hold. Set by the mode only while the worker is idle (SetIgnitionHold).
    /// </summary>
    public bool IgnitionHeld { get; private set; }

    /// <summary>Sets IgnitionHeld (see there); letting go leaves NO LATER IGNITION's anchor to the next plan published.</summary>
    public void SetIgnitionHold(bool hold)
    {
        if (hold && !EngineLit)
        {
            _lockedIgnition = double.NaN;
            _earliestIgnitionAt = double.NaN;
        }
        IgnitionHeld = hold && !EngineLit;
    }

    private double _lockedIgnition = double.NaN;

    /// <summary>
    /// THE SEARCHED IGNITION, sim time, or NaN for none (GuidanceWindow.StepIgnitionSearch, the feasibility-first ignition): the latest ignition a search found the plan
    /// physical at. While set and the engine not lit, every re-solve's coast is pinned to it, in both directions (CoastNow), and a second out it becomes the ignition
    /// lock; only the next search moves it. A rebuild carries it across (SeedFrom). Set by the mode only while the worker is idle.
    /// </summary>
    public double SearchedIgnitionAt => _searchedIgnitionAt;

    /// <summary>Sets <see cref="SearchedIgnitionAt"/> (NaN lets the ignition go free); nothing once the engine is lit.</summary>
    public void SetSearchedIgnition(double ignitionAt) => _searchedIgnitionAt = EngineLit ? double.NaN : ignitionAt;

    private double _searchedIgnitionAt = double.NaN;

    // The coast's upper bound as the setup built it, before NO LATER IGNITION lowered it (Scvx6DofConfig.CoastGrowthCapS); the earliest ignition promised since the cap was armed, sim time; and whether it is (ArmIgnitionCap).
    private double _coastMaxBuilt = double.NaN;
    private double _earliestIgnitionAt = double.NaN;
    private bool _ignitionCapArmed;
    // NO LATER TOUCHDOWN (Scvx6DofConfig.EndGrowthCapS): the earliest end a published plan has promised since the cap was armed, sim time, and the burn time's upper bound as the setup built it.
    private double _earliestEndAt = double.NaN;
    private double _sigmaMaxBuilt = double.NaN;

    // ------------------------------------------------------------------ THE END PROMISED AT IGNITION (experiments, TouchdownSwitches)
    //  AFC_X_LIT_FIXED_TIME=1 (S4) and AFC_X_LIT_END_ANCHOR=1 (S5). WHY (2026-12-11 night hunt, P4): once lit nothing held the end. Each burning re-solve published one
    //  unconverged iteration whose free burn time drifted +0.02 to +0.05 s, about 6 a second, so a clean catch burned +2 to +4 s past the end its plan promised at
    //  ignition (+6.8 s on 22:12); the change price re-anchored on every re-seed, damping each step but holding nothing over time. The standard fix is a fixed final
    //  time per solve: S4 pins the burn to the end the first lit plan promised, S5 only prices leaving it.

    /// <summary>The end the first plan published after the engine was lit promised, sim time (AFC_X_LIT_FIXED_TIME, AFC_X_LIT_END_ANCHOR); NaN until then, or with both off.</summary>
    public double CommittedEndAt => _committedEndAt;

    private double _committedEndAt = double.NaN;
    // Pinned re-solves refused in a row, and whether the next Update leaves the burn free once to re-commit (AFC_X_LIT_FIXED_TIME).
    private int _pinnedRefusals;
    private bool _freeSigmaNext;
    // The burn time's lower bound as the free re-solves had it, kept while the promised end pins it (PinLitEnd), and whether it is pinned.
    private double _sigmaMinFree = double.NaN;
    private bool _litPinned;
    // Whether the last UpdateCore pinned the burn (AFC_X_LIT_FIXED_TIME): only a pinned re-solve's refusal counts toward the re-commit.
    private bool _lastUpdatePinned;
    // Whether the solve in progress began with the engine lit (CommitInputs, at every solve's entry): the end is promised only by a plan solved lit, not by the last
    // solve before ignition landing just after it on the 0.70 ceiling with the search-era shape (2026-12-11 review, S4-3).
    private bool _solveBeganLit;

    // ------------------------------------------------------------------ THE LIT END BOUND (AFC_X_LIT_END_BOUND, S12, an experiment; LitEndBound)
    //  Once lit, a re-solve's burn ends no later than the end of the plan flying when the engine lit plus a slip (that may grow at AFC_X_LIT_END_SLIP_RATE), while
    //  over LateSigmaS of it is left: S4's end held one way only, shortening free, no pin. The anchor is an ABSOLUTE sim time and the burn's upper bound is worked out
    //  from it at every Update, rebuild and spread-solve step (ApplyLitEndBound), never carried over as a duration, which is how NO LATER TOUCHDOWN's went stale
    //  across a restart (2026-12-11 audit). AdoptPlan puts in plans only before ignition, so it never meets the bound; the plan it put in is the anchor's when the
    //  engine lights on it. Only a plan that planned the ignition (a coast) anchors it: with none the bound stays off that burn. Let go, and re-anchored on the next
    //  plan published, when the landing target moves (the site or the end in its frame), after two bounded re-solves refused in a row (the next one free, with the
    //  wide retry) and at a restart (LitEndBound). Inert while AFC_X_LIT_FIXED_TIME is set (S4 wins) and under FixedTime; with both NO LATER TOUCHDOWN and this, the
    //  lower bound holds. Not meant to be flown with AFC_X_LIT_END_ANCHOR (S5): that prices the burn toward the first plan solved lit (CommittedEndAt), which this
    //  bound does not use, so the two ends may differ.

    // The plan flying as the engine lit (EngineLit's setter, on the flight thread: one reference), whose end the first lit Update anchors the bound on.
    private volatile Ksa6DofPlan _planAtIgnition;
    // The anchor, sim time (NaN before the first lit Update); when its slip began to grow; the landing target it was taken on, site frame (x, y), m, and the site
    // (NoteLandingSite's latitude, longitude, deg, and radius, m); why the bound is let go until the next plan published (None while it is not), and how far a moved
    // target moved; bounded re-solves refused in a row; whether the next Update gets the wide retry; whether the burn's upper bound carries the bound now
    // (ApplyLitEndBound); whether the last Update's did.
    private double _boundAnchorAt = double.NaN;
    private double _boundAnchoredAt = double.NaN;
    private double _boundTargetX = double.NaN, _boundTargetY = double.NaN;
    private double[] _boundSite;
    private LitEndLetGo _boundLetGo;
    private double _boundTargetMovedM;
    private int _boundRefusals;
    private bool _boundWideRetry;
    private bool _boundApplied;
    private bool _lastUpdateBounded;

    /// <summary>Why the lit end bound is let go until the next plan published re-anchors it.</summary>
    private enum LitEndLetGo
    {
        None,
        /// <summary>The landing target moved: the new target's first plan's end is the anchor.</summary>
        TargetMoved,
        /// <summary>LitEndBound.RefusalsToReanchor bounded re-solves refused in a row: the free plan's end, never earlier than allowed then (LitEndBound.RefusalAnchor).</summary>
        Refusals,
        /// <summary>A restart (BeginWarmRestart, BeginCold) lit: as Refusals.</summary>
        Restart,
    }

    /// <summary>The lit end bound's anchor, sim time (AFC_X_LIT_END_BOUND): NaN while it is off, before the first lit Update, and while it is let go until the next plan.</summary>
    public double LitEndBoundAnchorAt => _boundLetGo != LitEndLetGo.None ? double.NaN : _boundAnchorAt;

    /// <summary>
    /// The landing site the plans' frame is built on (latitude, longitude, deg, and the body's radius, m), noted by the flight each step before anything is solved or
    /// restarted: AFC_X_LIT_END_BOUND reads it to see the landing target move (NoteLitEndBoundTarget). Published whole, so a re-solve on the worker may read it.
    /// </summary>
    public void NoteLandingSite(double latDeg, double lonDeg, double radiusM)
    {
        if (!double.IsFinite(latDeg) || !double.IsFinite(lonDeg) || !(radiusM > 0.0))
            return;
        double[] was = _siteMark;
        if (was != null && was[0] == latDeg && was[1] == lonDeg && was[2] == radiusM)
            return;
        _siteMark = [latDeg, lonDeg, radiusM];
    }

    private volatile double[] _siteMark;

    /// <summary>How far the site has moved across the ground since the anchor was taken, m; 0 with either not known.</summary>
    private double LitEndSiteMovedM()
    {
        double[] at = _boundSite, now = _siteMark;
        return at == null || now == null ? 0.0 : AdvancedFlightComputer.Features.LandingSites.LandingSiteRules.DistanceM(at[0], at[1], now[0], now[1], now[2]);
    }

    /// <summary>The latest end the lit end bound allows at <paramref name="simNow"/>, sim time; NaN without an anchor.</summary>
    private double LitEndAllowedAt(double simNow)
        => LitEndBound.AllowedEndAt(_boundAnchorAt, _boundAnchoredAt, TouchdownSwitches.LitEndBoundSlipS, TouchdownSwitches.LitEndSlipRate, simNow);

    /// <summary>
    /// The landing target, site frame: a restart's <paramref name="xf"/>; for a warm re-solve (null) the one it follows, TargetHorizontal where the flight set one,
    /// else the end the plans are solved to. False for none.
    /// </summary>
    private bool LitEndBoundTarget(double[] xf, out double x, out double y)
    {
        double[] end = xf ?? _targetXy ?? _xf;
        x = y = double.NaN;
        if (end is not { Length: >= 2 })
            return false;
        x = end[0];
        y = end[1];
        return double.IsFinite(x) && double.IsFinite(y);
    }

    /// <summary>The landing target and site the bound is anchored on now: the target a warm re-solve follows, and the site the flight last noted.</summary>
    private void TakeLitEndBoundTarget()
    {
        LitEndBoundTarget(null, out _boundTargetX, out _boundTargetY);
        _boundSite = _siteMark;
    }

    /// <summary>
    /// AFC_X_LIT_END_BOUND: a landing target moved off the anchor's by more than LitEndBound.TargetMoveM lets the bound go until the first plan published for it,
    /// whose end is the new anchor (Finish). Moved is the site across the ground (NoteLandingSite: LAND AT, a divert, a catch point that moved) or the end within the
    /// site frame (<paramref name="xf"/>, a restart's; null for the target a warm re-solve follows: a cradle's re-centre), the larger. Nothing without an anchor.
    ///  WHY THE SITE (2026-12-12 S12 review, A): every touchdown end is at (0, 0) in the site frame, and a retarget moves the site, so the end alone never moved and a
    ///  divert hundreds of metres off was held to the old target's anchor.
    /// </summary>
    private void NoteLitEndBoundTarget(double[] xf)
    {
        if (!TouchdownSwitches.LitEndBound || !EngineLit || _boundLetGo == LitEndLetGo.TargetMoved || !double.IsFinite(_boundAnchorAt))
            return;
        bool known = LitEndBoundTarget(xf, out double x, out double y);
        // An anchor taken with no target or site known yet (a rebuild's, before its end came across) takes these.
        if (known && (!double.IsFinite(_boundTargetX) || !double.IsFinite(_boundTargetY)))
            (_boundTargetX, _boundTargetY) = (x, y);
        _boundSite ??= _siteMark;
        double moved = LitEndBound.TargetMovedM(LitEndSiteMovedM(), _boundTargetX, _boundTargetY, known ? x : double.NaN, known ? y : double.NaN);
        if (!(moved > LitEndBound.TargetMoveM))
            return;
        // A new target outranks a let-go on refusals or a restart: its first plan is the anchor whatever the old one allowed.
        _boundLetGo = LitEndLetGo.TargetMoved;
        _boundTargetMovedM = moved;
        _boundRefusals = 0;
        _boundWideRetry = false;
    }

    /// <summary>
    /// AFC_X_LIT_END_BOUND: the burn's upper bound so the plan ends no later than the bound allows at <paramref name="simNow"/> with <paramref name="coast"/> s still to
    /// coast, worked out afresh from the absolute anchor (NO LATER TOUCHDOWN's first, KeepEndNoLater, then the lower of the two). The anchor is taken only where
    /// <paramref name="mayAnchor"/> (UpdateCore: the first lit re-solve of the guidance flying the craft), never by a standby's restart or a rebuild, which carry the
    /// flying one's. A bound it set before that no longer holds is taken off (KeepEndNoLater again). True when the bound holds now. With the switch off it does nothing.
    /// </summary>
    private bool ApplyLitEndBound(double simNow, double coast, bool mayAnchor = false)
    {
        if (!TouchdownSwitches.LitEndBound || FixedTime || !EngineLit || !double.IsFinite(simNow))
        {
            ReleaseLitEndBound(simNow, coast);
            return false;
        }
        if (!double.IsFinite(_boundAnchorAt) && _boundLetGo == LitEndLetGo.None && mayAnchor)
        {
            // THE ANCHOR: the end of the plan that was flying when the engine lit (sized on the catch's 1 - r ceiling), if that plan planned the ignition (a coast
            // before it). None otherwise, and the bound stays off this burn: a plan with no coast lit at its first command (a ground landing engaged in its burn, a
            // wave-off's climb, a divert: the engage plan, possibly a loose cold-gate one), and a standby another guidance lit was flown by nobody
            // (LitByAnotherGuidance). The slip grows from here, the first lit re-solve, a step or two after the ignition itself.
            //  WHY (2026-12-12 S12 review, C): the plan in hand stood in for these, so every lit 6-DOF burn was held to whatever plan it was engaged with.
            Ksa6DofPlan atIgnition = _planAtIgnition;
            double end = atIgnition is { HasCoast: true } ? atIgnition.SolveTime + atIgnition.Duration : double.NaN;
            if (!double.IsFinite(end))
            {
                TouchdownSwitches.FirstAct(TouchdownSwitches.Act.LitEndBoundOff,
                    "LIT END BOUND OFF THIS BURN (AFC_X_LIT_END_BOUND): no plan planned this ignition (the engine lit at its plan's first command, or another guidance lit it)");
                ReleaseLitEndBound(simNow, coast);
                return false;
            }
            _boundAnchorAt = end;
            _boundAnchoredAt = simNow;
            TakeLitEndBoundTarget();
            _boundRefusals = 0;
            TouchdownSwitches.FirstAct(TouchdownSwitches.Act.LitEndBound, FormattableString.Invariant(
                $"LIT END BOUND (AFC_X_LIT_END_BOUND={TouchdownSwitches.LitEndBoundSlipS:F2}, AFC_X_LIT_END_SLIP_RATE={TouchdownSwitches.LitEndSlipRate:F3}): the plan flying at ignition ends {end - simNow:F2} s from now; re-solves end no later than that plus the slip while over {LateSigmaS:F1} s of it is left, sooner free"));
        }
        double allowed = LitEndAllowedAt(simNow);
        if (_boundLetGo != LitEndLetGo.None || !LitEndBound.Holds(allowed, simNow, coast, LateSigmaS))
        {
            ReleaseLitEndBound(simNow, coast);
            return false;
        }
        KeepEndNoLater(simNow, coast);
        _cfg.SigmaMax = LitEndBound.SigmaMax(_cfg.SigmaMax, _cfg.SigmaMin, allowed, simNow, coast);
        _boundApplied = true;
        return true;
    }

    /// <summary>The burn's upper bound back to what NO LATER TOUCHDOWN (or the setup) sets, after ApplyLitEndBound lowered it; nothing unless it did.</summary>
    private void ReleaseLitEndBound(double simNow, double coast)
    {
        if (!_boundApplied)
            return;
        _boundApplied = false;
        KeepEndNoLater(simNow, coast);
    }

    /// <summary>
    /// AFC_X_LIT_END_BOUND: a restart (BeginWarmRestart, BeginCold) of a lit, anchored guidance lets the bound go until its first plan, which re-anchors it (never so that
    /// the end allowed then comes earlier), after a moved target in <paramref name="xf"/> had its say (NoteLitEndBoundTarget); the burn's upper bound is put back
    /// where the bound had lowered it. <paramref name="sigmaSeed"/> as it is: nothing while the switch is off.
    ///  WHY (2026-12-12 S12 review, B): restarts (the circuit breaker after 15 refusals, drift) stayed held to the same anchor, so a bound the craft could not fly
    ///  had no way out but the last LateSigmaS, which was S4's defect.
    /// </summary>
    private double LitEndBoundRestartSeed(double[] xf, double simNow, double coast, double sigmaSeed)
    {
        if (!TouchdownSwitches.LitEndBound && !_boundApplied)
            return sigmaSeed;
        if (xf != null)
            NoteLitEndBoundTarget(xf);
        _boundRefusals = 0;
        if (TouchdownSwitches.LitEndBound && EngineLit && double.IsFinite(_boundAnchorAt) && _boundLetGo == LitEndLetGo.None)
            _boundLetGo = LitEndLetGo.Restart;
        return ApplyLitEndBound(simNow, coast) ? Math.Min(sigmaSeed, _cfg.SigmaMax) : sigmaSeed;
    }

    /// <summary>
    /// AFC_X_LIT_END_BOUND: a plan published lit (Finish, at <paramref name="simNow"/>) while the bound is let go re-anchors it: a moved target's first plan on its own
    /// end; after refusals or a restart on its end, never so that the end allowed now comes earlier (LitEndBound.RefusalAnchor). The slip counts from now.
    /// </summary>
    private void ReanchorLitEndBoundOnPublish(double simNow)
    {
        if (_boundLetGo == LitEndLetGo.None || !TouchdownSwitches.LitEndBound || !EngineLit)
            return;
        LitEndLetGo why = _boundLetGo;
        double publishedEnd = simNow + _planCoast + _planSigma;
        double allowedWas = LitEndAllowedAt(simNow);
        _boundAnchorAt = why == LitEndLetGo.TargetMoved ? publishedEnd : LitEndBound.RefusalAnchor(publishedEnd, allowedWas, TouchdownSwitches.LitEndBoundSlipS);
        _boundAnchoredAt = simNow;
        _boundLetGo = LitEndLetGo.None;
        _boundRefusals = 0;
        _boundWideRetry = false;
        TakeLitEndBoundTarget();
        double allowed = LitEndAllowedAt(simNow);
        string after = why switch
        {
            LitEndLetGo.TargetMoved => FormattableString.Invariant($"the landing target moved {_boundTargetMovedM:F1} m, and the first plan for it"),
            LitEndLetGo.Refusals => FormattableString.Invariant($"after {LitEndBound.RefusalsToReanchor} bounded re-solves refused in a row, the free one published"),
            _ => "after a restart, its first plan",
        };
        TouchdownSwitches.Note(FormattableString.Invariant(
            $"END BOUND RE-ANCHORED {allowed - allowedWas:+0.00;-0.00} s (AFC_X_LIT_END_BOUND): {after} ends {publishedEnd - simNow:F2} s from now; the latest end allowed is {allowed - simNow:F2} s from now"));
    }

    /// <summary>
    /// AFC_X_LIT_END_BOUND: after LitEndBound.RefusalsToReanchor bounded re-solves refused in a row the bound is let go: the next re-solve is free and gets the
    /// wide-trust-region retry (UpdateLitEndBound), and the plan it, or a later one, publishes re-anchors the bound (ReanchorLitEndBoundOnPublish).
    ///  WHY (2026-12-12 S12 review, B): re-anchoring on the published plan with no free solve in between bought one slip at most, nothing with no slip, and the
    ///  cycle after it failed fast with no wide retry; a bound the craft cannot fly (a thrust shortfall, an early ignition's overshoot) escaped only in the last
    ///  LateSigmaS, S4's defect the fixed-end audit's verdict rejected. As S4's re-commit, with the wide retry its verdict asked for.
    /// </summary>
    private void LetGoLitEndBoundOnRefusals()
    {
        _boundLetGo = LitEndLetGo.Refusals;
        _boundRefusals = 0;
        _boundWideRetry = true;
        TouchdownSwitches.Note(FormattableString.Invariant(
            $"END BOUND LET GO (AFC_X_LIT_END_BOUND): {LitEndBound.RefusalsToReanchor} bounded re-solves refused in a row; the next re-solve is free, with the wide retry, and the plan it publishes re-anchors the bound"));
    }

    /// <summary>
    /// AFC_X_LIT_FIXED_TIME, AFC_X_LIT_END_ANCHOR: whether the promised end still holds the burn at <paramref name="simNow"/> with <paramref name="coast"/> s to coast:
    /// more than LateSigmaS of it left. Under that the burn is free and unanchored again, as without them: pinned there, a promise already missed (the creep the switches
    /// are for) asked for a 1 s burn whatever the state, which a craft with a floor thrust near its weight cannot fly, and the last seconds went on ageing plans
    /// (2026-12-11 review, S4-1, S5-1).
    /// </summary>
    private bool LitEndHolds(double simNow, double coast)
        => double.IsFinite(_committedEndAt) && _committedEndAt - simNow - coast > LateSigmaS;

    /// <summary>AFC_X_LIT_FIXED_TIME: the burn time pinned to <paramref name="sigma"/>, the free bounds kept for when it is let go (UnpinLitEnd).</summary>
    private void PinLitEnd(double sigma)
    {
        if (!_litPinned)
        {
            if (double.IsNaN(_sigmaMaxBuilt))
                _sigmaMaxBuilt = _cfg.SigmaMax;
            _sigmaMinFree = _cfg.SigmaMin;
            _litPinned = true;
        }
        PinSigma(sigma);
    }

    /// <summary>The free burn-time bounds back after PinLitEnd: nothing unless it pinned them.</summary>
    private void UnpinLitEnd()
    {
        if (!_litPinned)
            return;
        _litPinned = false;
        _cfg.SigmaMin = _sigmaMinFree;
        _cfg.SigmaMax = _sigmaMaxBuilt;
    }

    /// <summary>
    /// NO LATER TOUCHDOWN (Scvx6DofConfig.EndGrowthCapS): the burn time's upper bound so the plan ends no later than its anchor plus the cap, from <paramref name="simNow"/> with <paramref name="coast"/> s still to coast; the setup's bound while it is off or unarmed. Called where a warm re-solve or a rebuild sets its free burn time, after KeepSigmaMinUnder.
    /// </summary>
    private void KeepEndNoLater(double simNow, double coast)
    {
        if (double.IsNaN(_sigmaMaxBuilt))
            _sigmaMaxBuilt = _cfg.SigmaMax;
        if (_cfg.EndGrowthCapS >= 0.0 && _ignitionCapArmed && double.IsFinite(_earliestEndAt) && double.IsFinite(simNow) && !(EndCapUntilIgnition && EngineLit))
        {
            double most = _earliestEndAt + _cfg.EndGrowthCapS - simNow - Math.Max(coast, 0.0);
            _cfg.SigmaMax = Math.Max(Math.Min(_sigmaMaxBuilt, most), _cfg.SigmaMin + 1e-3);
        }
        else
            _cfg.SigmaMax = _sigmaMaxBuilt;
    }

    /// <summary>Arms NO LATER IGNITION (Scvx6DofConfig.CoastGrowthCapS) from now on: touchdown has the craft. Before, on the standby, the ignition follows the glide's changes freely. <paramref name="promisedIgnitionAt"/> is the ignition of the plan in hand, sim time, the first anchor (NaN for none).</summary>
    public void ArmIgnitionCap(double promisedIgnitionAt = double.NaN, double promisedEndAt = double.NaN)
    {
        _ignitionCapArmed = true;
        if (!EngineLit && double.IsFinite(promisedIgnitionAt) && !(promisedIgnitionAt >= _earliestIgnitionAt))
            _earliestIgnitionAt = promisedIgnitionAt;
        if (double.IsFinite(promisedEndAt) && !(promisedEndAt >= _earliestEndAt))
            _earliestEndAt = promisedEndAt;
    }

    /// <summary>NO LATER IGNITION is armed (ArmIgnitionCap).</summary>
    public bool IgnitionCapArmed => _ignitionCapArmed;

    /// <summary>
    /// NO LATER TOUCHDOWN (Scvx6DofConfig.EndGrowthCapS) for this guidance, s, negative for none, and whether it holds only until the engine lights (EndCapUntilIgnition):
    /// a catch probe's plan (GuidanceWindow.FinishCatchProbe). A rebuild carries both across (SeedFrom).
    /// </summary>
    public void SetEndCap(double capS, bool untilIgnition)
    {
        _cfg.EndGrowthCapS = capS;
        EndCapUntilIgnition = untilIgnition;
    }

    /// <summary>NO LATER TOUCHDOWN is let go once the engine is lit (SetEndCap).</summary>
    public bool EndCapUntilIgnition { get; private set; }

    /// <summary>The state scales the problem is built on (Scvx6DofConfig.XScale): for a problem sized like this one (the catch probe's). A copy.</summary>
    public double[] StateScale => (double[])_cfg.XScale.Clone();

    /// <summary>The plan's thrust ceiling, a share of full thrust (Scvx6DofConfig.PlanThrustShare): for a problem whose plan is to be put in here (CatchThrustReserve.BuildCeiling).</summary>
    public double PlanThrustShare => _cfg.PlanThrustShare;

    /// <summary>Whether this guidance's re-solves can carry on from <paramref name="plan"/>: its thrust within the ceiling they are held to (CatchThrustReserve.Holds).</summary>
    public bool HoldsThrust(Ksa6DofPlan plan)
        => plan != null && AdvancedFlightComputer.Guidance.Scvx.SixDof.CatchThrustReserve.Holds(plan.U, plan.Nodes, plan.CoastIntervals, _cfg.Tmax, _cfg.PlanThrustCeilingShare);

    /// <summary>The burn time the problem is sized on (Scvx6DofConfig.SigmaScale, the setup's seed).</summary>
    public double SigmaScale => _cfg.SigmaScale;

    // The ignition the latest reference plans, sim time: where a cold or spread solve's coast is carried down from.
    private double _ignitionAt = double.NaN;

    // Sim time at which the spread solve's reference node 0 was the craft, for moving it on in time (StepCold).
    private double _spreadAnchorTime = double.NaN;

    /// <summary>The time to ignition the next solve plans with, s, from a coast of <paramref name="coastLeft"/> s left on the plan it starts from - and the lock applied: pinned once locked or lit, locked when under IgnitionLockS. Sets the solver's pin (Scvx6DofConfig.CoastSigmaFixed).</summary>
    private double CoastNow(double simNow, double coastLeft)
    {
        if (!_cfg.HasCoast)
            return 0.0;
        // An unknown time to ignition (no sim time, or no ignition planned yet) is left free, never locked: locking it at zero would light the engine at once.
        bool known = double.IsFinite(coastLeft) && double.IsFinite(simNow);
        double coast = known ? Math.Max(coastLeft, 0.0) : IgnitionLockS * 2.0;
        if (IgnitionHeld && !EngineLit)
        {
            // NO LIGHT ON A POOR PLAN: free, from at least IgnitionLockS * 2 out, and no NO LATER IGNITION (IgnitionHeld).
            if (double.IsNaN(_coastMaxBuilt))
                _coastMaxBuilt = _cfg.CoastSigmaMax;
            _lockedIgnition = double.NaN;
            _cfg.CoastSigmaFixed = null;
            _cfg.CoastSigmaMax = _coastMaxBuilt;
            return Math.Min(Math.Max(coast, IgnitionLockS * 2.0), _cfg.CoastSigmaMax);
        }
        // THE SEARCHED IGNITION (SetSearchedIgnition): pinned there in both directions until the next search moves it; a second out it becomes the ignition lock.
        bool searched = !EngineLit && double.IsFinite(_searchedIgnitionAt) && double.IsFinite(simNow);
        if (EngineLit)
            coast = 0.0;
        else if (double.IsFinite(_lockedIgnition) && double.IsFinite(simNow))
            coast = Math.Max(_lockedIgnition - simNow, 0.0);
        else if (searched)
        {
            coast = Math.Max(_searchedIgnitionAt - simNow, 0.0);
            if (coast < IgnitionLockS)
                _lockedIgnition = _searchedIgnitionAt;
        }
        else if (known && coast < IgnitionLockS)
            _lockedIgnition = simNow + coast;
        _cfg.CoastSigmaFixed = EngineLit || double.IsFinite(_lockedIgnition) || searched ? coast : null;
        // NO LATER IGNITION (Scvx6DofConfig.CoastGrowthCapS), once touchdown has the craft (ArmIgnitionCap): the ignition no later than the earliest any plan since has promised, plus the cap - an absolute anchor, as a bound relative to each plan's coast moved with every re-solve and never bound. The setup's bound otherwise.
        if (double.IsNaN(_coastMaxBuilt))
            _coastMaxBuilt = _cfg.CoastSigmaMax;
        if (_cfg.CoastGrowthCapS >= 0.0 && _ignitionCapArmed && known && _cfg.CoastSigmaFixed == null)
        {
            // The anchor moves only with a published plan (the end of a successful finish), never with an iterate of a cold or spread solve; none yet, no cap.
            double cap = double.IsFinite(_earliestIgnitionAt) ? Math.Max(_earliestIgnitionAt + _cfg.CoastGrowthCapS - simNow, 0.0) : _coastMaxBuilt;
            _cfg.CoastSigmaMax = Math.Max(Math.Min(_coastMaxBuilt, cap), _cfg.CoastSigmaMin + 1e-3);
            coast = Math.Min(coast, _cfg.CoastSigmaMax);
        }
        else
            _cfg.CoastSigmaMax = _coastMaxBuilt;
        return coast;
    }

    /// <summary>A plan's burn and coast <paramref name="elapsed"/> s on: the coast shortens first (and is locked as CoastNow says), the burn only once it has begun.</summary>
    private (double Burn, double Coast) Shorten(double sigma, double coast, double elapsed, double simNow)
    {
        if (!_cfg.HasCoast)
            return (sigma - elapsed, 0.0);
        double newCoast = CoastNow(simNow, coast - elapsed);
        // A held ignition (IgnitionHeld) has burnt nothing past the plan's ignition.
        double burnt = IgnitionHeld && !EngineLit ? 0.0 : Math.Max(elapsed - coast, 0.0);
        return (sigma - burnt, newCoast);
    }

    /// <summary>The burn time of the solve in progress, which is not published yet. Read it only while the worker is idle.</summary>
    public double WorkingSigma => _solver.Sigma;

    /// <summary>Seconds since the solve that produced the current plan.</summary>
    public double PlanElapsed { get; private set; }

    /// <summary>
    /// Distance between the plan's node 0 and the state it was solved for. Must be ~0 - node 0 is an equality constraint. Anything else means the reference did not advance and the plan is stale.
    /// </summary>
    public double AnchorOffsetM { get; private set; }

    /// <summary>
    /// Worst dynamics defect on the accepted plan, scaled by XScale. THE test of whether the plan is physical at all.
    ///  The dynamics are imposed as X[k+1] = X[k] + 0.5*dtau*sigma*(g_k + g_k+1) + Wv[k] where Wv is VIRTUAL CONTROL - a slack variable, penalised by RhoVc but not constrained to zero. Until SCvx converges, Wv is non-zero and the trajectory DOES NOT OBEY THE DYNAMICS: the state teleports between nodes on fictitious forces. Such a plan cannot be flown at any thrust, which is what "the vehicle chases a solution it cannot fly" looks like from the cockpit.
    /// </summary>
    public double LastDefect { get; private set; } = double.PositiveInfinity;

    /// <summary>Defect below which the plan counts as physically realisable.</summary>
    public double DefectTolerance => _solver.DefectTolerance;

    /// <summary>
    /// The same defect expressed in METRES - LastDefect * XScale - which is what the flight gate actually judges. See Finish for why the scaled figure is the wrong yardstick on an approach.
    /// </summary>
    public double LastDefectM { get; private set; } = double.PositiveInfinity;

    /// <summary>
    /// Largest position defect, in metres, that still counts as a flyable plan.
    ///  Measured across a full descent (Scvx.Console --defect), a well-resolved plan sits around 0.1 m regardless of range, so 1 m is comfortably permissive without accepting anything meaningfully unphysical. It DOES bite on a badly under-resolved plan, which is the case worth catching: at 235 m altitude the absolute defect is 0.13 m at N=50, 0.45 m at N=20 and 2.36 m at N=10.
    /// </summary>
    public double MaxDefectM { get; set; } = 1.0;

    /// <summary>
    /// The same gate for a COLD solve, deliberately far looser.
    ///  The two cases have completely different costs for refusing. A refused re-solve falls back on the previous plan, which is very nearly as good - it is one cadence tick stale - so being strict there is cheap. A refused COLD solve leaves NO plan at all: the guidance simply does not engage, and the vehicle gets nothing.
    ///  A few metres of defect on a first plan is not a reason to refuse to fly. MPC re-solves ten times a second from the measured state, so the first plan only has to be a usable starting point - the loop refines it long before the vehicle has travelled far. Some solution is better than no solution.
    /// </summary>
    public double ColdMaxDefectM { get; set; } = 15.0;

    /// <summary>The Tmax the PLAN was built against - a fallback divisor only; see Command.</summary>
    public double Tmax => _cfg.Tmax;

    /// <summary>Sigma bounds, so the UI can show when burn time is being DICTATED by a bound rather than chosen.</summary>
    public double SigmaMin => _cfg.SigmaMin;
    public double SigmaMax => _cfg.SigmaMax;

    /// <summary>Consecutive failed Update calls, previously stop paying for a retry that is not working.</summary>
    private int _consecutiveFailures;

    /// <summary>True when the last Update needed the wide-trust-region retry - that retry is what turns a ~30 ms solve into ~500 ms.</summary>
    public bool FellBack { get; private set; }

    /// <summary>
    /// The measurements this guidance will use on its NEXT solve. Publishing is a single reference assignment and the object is immutable, so a solve already under way keeps the inputs it started with - see Ksa6DofInputs for why that matters once the solve is not on the caller's thread.
    ///  Setting this does NOT change the model. CommitInputs does, once, at the entry to a solve. That is the whole point: there is exactly one moment at which the dynamics can change, and it is a moment when nothing is reading them.
    /// </summary>
    public Ksa6DofInputs Inputs { get; set; } = Ksa6DofInputs.None;

    /// <summary>
    /// Fold the published inputs into the model. Called at the top of every solve entry point and nowhere else.
    ///  KSA's TotalMassPropsBody.Inertia is LIVE - rebuilt whenever propellant changes
    /// - so a value captured at engage goes stale over a burn that spends a meaningful fraction of the wet mass. That is a SYSTEMATIC torque error: the plan is computed against a heavier vehicle than the one flying, so every commanded torque is wrong in the same direction, and MPC cannot correct it, because re-anchoring the state does not touch the model.
    /// </summary>
    private void CommitInputs()
    {
        // The lit ceiling the mode asked for since the last solve (EngineLit), applied here where nothing reads it, whatever the inputs.
        _solveBeganLit = _engineLit;
        // The forecast lead of the state this solve starts from, for the plans it publishes (one read, as the inputs').
        _solveForecastLeadS = Math.Max(ForecastLeadS, 0.0);
        ApplyLitShare();
        Ksa6DofInputs inputs = Inputs;      // one read: it may be replaced at any time
        if (inputs == null || !inputs.IsUsable)
            return;

        if (inputs.Ixx > 0.0) _dyn.Ixx = inputs.Ixx;
        if (_dyn.BodyAero != null && inputs.MomentLimiterPerPa >= 0.0 && double.IsFinite(inputs.MomentLimiterPerPa))
            _dyn.BodyAero.MomentLimiterPerPa = inputs.MomentLimiterPerPa;
        if (_dyn.BodyAero != null && inputs.MomentLimiterStiffnessPerPa >= 0.0 && double.IsFinite(inputs.MomentLimiterStiffnessPerPa))
            _dyn.BodyAero.MomentLimiterStiffnessPerPa = inputs.MomentLimiterStiffnessPerPa;
        if (_dyn.BodyAero != null && inputs.MomentLimiterDampingPerPaMs >= 0.0 && double.IsFinite(inputs.MomentLimiterDampingPerPaMs))
            _dyn.BodyAero.MomentLimiterDampingPerPaMs = inputs.MomentLimiterDampingPerPaMs;
        // The air moment's measured error (SixDof's moment-error integrator), as the force's is AccelBias.
        if (_dyn.BodyAero != null && double.IsFinite(inputs.MomentBiasPerPa.X) && double.IsFinite(inputs.MomentBiasPerPa.Y) && double.IsFinite(inputs.MomentBiasPerPa.Z))
        {
            _dyn.BodyAero.MomentBiasXPerPa = inputs.MomentBiasPerPa.X;
            _dyn.BodyAero.MomentBiasYPerPa = inputs.MomentBiasPerPa.Y;
            _dyn.BodyAero.MomentBiasZPerPa = inputs.MomentBiasPerPa.Z;
        }
        if (inputs.Iyy > 0.0) _dyn.Iyy = inputs.Iyy;
        // The engine's arm, live (Ksa6DofInputs.LArm); not for a plan built without a gimbal, whose arm is a placeholder.
        if (inputs.LArm > 0.0 && double.IsFinite(inputs.LArm) && _dyn.LArm > 0.0 && !_cfg.TorqueDemand)
            _dyn.LArm = inputs.LArm;
        // The tip-over line's numbers (Scvx6DofConfig.TipLimit): what the craft stands on, its pitch-yaw inertia and the gravity, live.
        if (_cfg.TipLimit)
        {
            _cfg.TipRadiusM = double.IsFinite(inputs.TipRadiusM) ? inputs.TipRadiusM : 0.0;
            _cfg.TipHeightM = double.IsFinite(inputs.TipHeightM) ? inputs.TipHeightM : 0.0;
            _cfg.TipInertiaKgM2 = 0.5 * (_dyn.Ixx + _dyn.Iyy);
            _cfg.TipGravity = Math.Sqrt(_baseGravity.X * _baseGravity.X + _baseGravity.Y * _baseGravity.Y + _baseGravity.Z * _baseGravity.Z);
        }
        if (inputs.Izz > 0.0) _dyn.Izz = inputs.Izz;

        double3 accelBias = inputs.AccelBias;
        _dyn.Gx = _baseGravity.X + accelBias.X;
        _dyn.Gy = _baseGravity.Y + accelBias.Y;
        _dyn.Gz = _baseGravity.Z + accelBias.Z;
        // The catch corridor's numbers for this solve (null leaves the rows inactive); the reference's merit is re-priced under them.
        //  AFTER THE GRAVITY (2026-12-06 review, F33): the envelope is raised to what the floor brakes against gravity and this bias (CatchCorridorBuilder.ForBraking,
        //  from _dyn.G); before it, it read the previous dispatch's bias, the bare gravity on the first.
        _solver.SetCatchValues(inputs.Catch);
        _snapshot = SnapshotOf(_dyn, accelBias);
    }

    /// <summary>Inertia currently in the model, for the readout.</summary>
    public double3 Inertia => _snapshot.Inertia;

    private readonly double3 _baseGravity;

    /// <summary>
    /// Unmodelled acceleration, site frame, m/s^2 - added to the model's gravity so the OPTIMISER plans around it rather than fighting it.
    ///  This is offset-free MPC, and it is the piece that was missing. Plain MPC corrects the STATE every cycle but keeps planning with the same wrong model, so a persistent force it does not know about is re-encountered identically on every replan: the plan promises to arrive, the vehicle falls short, the next plan promises again. Nothing about re-solving fixes a model error.
    ///  Measured on a real descent, the model was short by about 2.2 m/s^2 in the vertical - a fitted 10.3% thrust shortfall on top of gravity being 9.4% low (10.74 measured against 9.82 from Mu/r^2). That is roughly a fifth of the vehicle's net climb authority, applied continuously, which is more than enough to turn an approach into an overshoot and then an orbit.
    ///  Estimating the RESIDUAL rather than any individual term is deliberate: it needs no theory about which of gravity, thrust calibration or aerodynamics is responsible, and it picks up drag for free - including the way drag falls off as speed comes off, since the estimate simply follows it down.
    /// </summary>
    /// <summary>
    /// The model's aerodynamic acceleration at state x (model frame), m/s^2 - zero with no aero model. What the bias estimator takes off the measured acceleration before calling the rest unmodelled.
    /// </summary>
    public double3 ModelAeroAccel(double[] x) => ModelAeroAccel(x, default);

    /// <summary>
    /// As ModelAeroAccel, with the fins at <paramref name="finDeg"/> (the deflections flown now): the plan models each fin's force at its deflection (Dynamics6Dof), so the estimate must take it out where the fins are, not at rest. Empty for the body at rest, as before.
    ///  WHY (2026-11-28 audit). Taken at rest, the Starship's flaps' 50-66 kN through the flip was learnt into the gravity bias and planned a second time by every node: a phantom pull of 0.2-0.6 m/s^2 on the ignition and the first braking.
    /// </summary>
    public double3 ModelAeroAccel(double[] x, ReadOnlySpan<double> finDeg)
    {
        Dynamics6Dof.Params dyn = _snapshot.Dyn;
        if ((dyn.Aero == null && dyn.BodyAero == null) || x == null || x.Length < NX || !(x[Dynamics6Dof.IM] > 0.0))
            return default;
        double m = x[Dynamics6Dof.IM];
        if (finDeg.Length > 0 && dyn.FinCount > 0)
        {
            Span<double> w = stackalloc double[6];
            if (Dynamics6Dof.AeroWrenchAt(x, dyn, finDeg, w))
                return new double3(w[0] / m, w[1] / m, w[2] / m);
        }
        Dynamics6Dof.AeroForce(x, dyn, out double fx, out double fy, out double fz);
        return new double3(fx / m, fy / m, fz / m);
    }

    /// <summary>The air moment's error the model holds now, per pascal, model body axes (BodyAero6Dof.MomentBias*PerPa): what its wrench already carries.</summary>
    public double3 ModelMomentBiasPerPa => _snapshot.MomentBiasPerPa;

    /// <summary>The model's aerodynamic wrench at state x with the fins at <paramref name="finDeg"/> (Dynamics6Dof.AeroWrenchAt): force site frame, N, then moment model body axes, N m. False with no aero model.</summary>
    public bool ModelAeroWrench(double[] x, ReadOnlySpan<double> finDeg, Span<double> wrench)
        => ModelAeroWrench(x, finDeg, wrench, out _);

    /// <summary>Evaluates the model aerodynamic wrench and returns the matching moment bias from the same immutable snapshot.</summary>
    public bool ModelAeroWrench(double[] x, ReadOnlySpan<double> finDeg, Span<double> wrench, out double3 momentBiasPerPa)
    {
        ModelSnapshot snap = _snapshot;
        momentBiasPerPa = snap.MomentBiasPerPa;
        Dynamics6Dof.Params dyn = snap.Dyn;
        if ((dyn.Aero == null && dyn.BodyAero == null) || x == null || x.Length < NX)
            return false;
        return Dynamics6Dof.AeroWrenchAt(x, dyn, finDeg, wrench);
    }

    /// <summary>Evaluates both flown and rest aerodynamic wrenches plus moment bias against one immutable snapshot.</summary>
    public bool ModelAeroWrenchPair(double[] x, ReadOnlySpan<double> finDeg, Span<double> wrenchFlown, Span<double> wrenchRest, out double3 momentBiasPerPa)
    {
        ModelSnapshot snap = _snapshot;
        momentBiasPerPa = snap.MomentBiasPerPa;
        Dynamics6Dof.Params dyn = snap.Dyn;
        if ((dyn.Aero == null && dyn.BodyAero == null) || x == null || x.Length < NX)
            return false;
        return Dynamics6Dof.AeroWrenchAt(x, dyn, finDeg, wrenchFlown)
            && Dynamics6Dof.AeroWrenchAt(x, dyn, ReadOnlySpan<double>.Empty, wrenchRest);
    }

    /// <summary>Lateral (pitch/yaw) torque the model allows per newton of axial thrust, N m/N: the gimbal arm times the cone's tangent.</summary>
    public double LateralTorquePerNewton => _dyn.LArm * _cfg.TanGimbal;

    /// <summary>The gimbal torque per newton of thrust of the deflection that holds the engines' own moment, model body axes, N m/N: the centre of the plan's cone (Scvx6DofConfig.GimbalTrimX/Y), (L y, -L x, 0). Zero for a balanced cluster.</summary>
    public double3 TrimTorquePerNewton => new(_dyn.LArm * _cfg.GimbalTrimY, -_dyn.LArm * _cfg.GimbalTrimX, 0.0);

    /// <summary>Seconds until the published plan's ignition, from <paramref name="simNow"/>; NaN without a plan or a coast, or once it has lit.</summary>
    public double TimeToIgnition(double simNow)
        => _published is { } plan && plan.HasCoast && simNow - plan.SolveTime < plan.Coast ? plan.Coast - (simNow - plan.SolveTime) : double.NaN;

    /// <summary>Whether the model carries aerodynamics.</summary>
    public bool HasAero => _dyn.Aero != null || _dyn.BodyAero != null;

    /// <summary>The bias actually IN the model, i.e. as of the last CommitInputs.</summary>
    public double3 AccelBias => _snapshot.AccelBias;

    /// <summary>Gravity the config was built with, before any bias - for the readout.</summary>
    public double3 BaseGravity => _baseGravity;

    /// <summary>
    /// Fly a FIXED burn time instead of letting the solver choose it.
    ///  Free final time makes the dynamics BILINEAR in (sigma, x, u) - sigma multiplies f(x,u) in the collocation - which is a first-class nonconvexity and the root of several separate pathologies: sigma pinning at its bounds, the regularisers biasing the trajectory (BOTH W_DU and W_W get cheaper as sigma grows, so they push it to the ceiling), loitering to fill an over-long burn, and plan-to-plan inconsistency as sigma jumps between MPC cycles.
    ///  Pinning sigma removes all of that at once. In particular the regularisers can no longer buy anything by stretching time, so they can be set for smoothness and conditioning without distorting the answer.
    ///  This is what the 3-DOF Gfold planner already does - fixed time-of-flight per solve with an outer bracket-and-golden-section search over it - and is the classic powered-descent formulation.
    /// </summary>
    public bool FixedTime { get; set; } = true;

    /// <summary>Floor for the counted-down burn time, so the last cycles before arrival cannot divide by ~0.</summary>
    public double MinimumBurnTime { get; init; } = 1.0;

    // The lowest value the lower bound of a free burn time goes down to, s, and the share of the time left on the plan that it stays under.
    private const double FreeSigmaMinFloorS = 0.25;
    private const double FreeSigmaMinShare = 0.5;

    /// <summary>
    /// Lowers the lower bound of the burn time under the time that is left on the plan. The bound comes from the first burn-time guess (Ksa6DofSetup, 0.15 of it), which is 3 s for the default guess of 20 s. Once less time is left than the bound, the burn time is pinned at it and each plan ends later than the craft can arrive. A craft whose minimum thrust is above its weight cannot stretch its last seconds, so it brakes too little on such a plan and meets the ground fast. The bound only goes down, and a re-solve can still shorten the plan by half in one cycle.
    /// </summary>
    private void KeepSigmaMinUnder(double timeLeftS)
    {
        if (!double.IsFinite(timeLeftS))
            return;
        _cfg.SigmaMin = Math.Min(_cfg.SigmaMin, Math.Max(FreeSigmaMinShare * timeLeftS, FreeSigmaMinFloorS));
    }

    /// <summary>
    /// ADMM iteration caps. THIS IS WHAT STOPS THE GAME FREEZING.
    ///  The iteration cap limits the work that one subproblem can consume, and the SCvx loop treats a truncated solve as a subproblem failure before it shrinks the trust region.
    ///  A capped solve keeps the guidance update responsive while the common case still stops at the solver tolerance.
    ///  Cold needs more than warm: a cap of 1000 fails the cold solve outright.
    /// </summary>
    public int ColdAdmmCap { get; init; } = 20_000;
    public int WarmAdmmCap { get; init; } = 2_000;

    /// One retry budget for a subproblem that merely ran out of iterations. Keeps the common case fast on the low cap while giving the occasional hard subproblem enough room to finish, instead of shrinking the trust region and spiralling.
    public int EscalatedAdmmCap { get; init; } = 12_000;

    /// <summary>
    /// Wall-clock budget per subproblem, milliseconds. THE CAP THAT ACTUALLY MATTERS.
    ///  An ITERATION cap does not bound TIME, because the cost of one ADMM iteration scales with problem size: measured, ~0.04 ms at N=30 but ~0.77 ms at N=80, twenty times more, since the KKT factorisation grows. So the 2000-iteration cap that Current N=30 under 60 ms is 1.5 SECONDS at N=80 - which is exactly the "periodic 2000 ms solve" seen in flight: the common case converges in ~50 iterations and is a few ms, while the occasional hard subproblem takes its full budget and stalls the frame.
    ///  So the iteration cap is DERIVED each cycle from a measured cost per iteration.
    /// That adapts automatically to node count, vehicle and machine, instead of being a constant that is only correct for one problem size.
    /// </summary>
    public double SubproblemBudgetMs { get; init; } = 40.0;

    /// <summary>Budget for the one escalated retry. Larger, but still bounded.</summary>
    public double EscalatedBudgetMs { get; init; } = 200.0;

    /// <summary>
    /// Wall-clock ceiling for a WHOLE guidance cycle, ms - the number that decides whether the sim thread stutters.
    ///  The per-subproblem budgets above bound one solve; a cycle runs up to maxIterations of them, so they authorised 5 x 40 ms, and 5 x 200 ms once the escalated retry fired. Measured in the recorded run: p50 108 ms and p99 432 ms per cycle against a 100 ms cadence. Nothing was exceeding its stated budget; the stated budget was simply not a budget for the thing that hitches.
    ///  25 ms is a quarter of the cadence, so a solve and the frame it lands in still leave room for the game. Iterations beyond the first are refinement - measured defect over that whole flight was 0.02-0.13 m against a 1 m gate - so trading them for frame time is cheap.
    /// </summary>
    public double CycleBudgetMs { get; set; } = 25.0;

    /// <summary>
    /// Wall-clock ceiling for a cycle that is RECOVERING - one whose predecessor refused. Larger than CycleBudgetMs on purpose.
    ///  One SCvx iteration at 30-40 nodes costs more than the 25 ms cycle budget, so Solve's deadline fires after the first one, EVERY cycle - the recorded run has scvxIters=1 on all 1080 of its rows. That is exactly right when the iteration is accepted (the real-time iteration scheme, and measured defect over that flight was 0.02-0.13 m against a 1 m gate). It is fatal when it is rejected: SCvx responds to a rejected step by SHRINKING the trust region and trying again, and with a budget for one iteration there is never an "again".
    /// The cycle refuses having learned nothing, and the next cycle repeats it.
    ///  That is what the 20 identical refusals at 1500 m in that log are. The vehicle moved 1.4 m between cycles, nothing about the problem changed, and the loop had no way to do anything different until the circuit breaker fired.
    ///  This costs nothing on the common path: a healthy cycle accepts on iteration one and returns long before any deadline. It is only ever spent by a cycle that had already failed, which is precisely when a frame is worth trading.
    /// </summary>
    public double RecoveryCycleBudgetMs { get; set; } = 120.0;

    /// <summary>
    /// Seconds of plan judged against the FULL defect gate. Beyond this the gate
    /// loosens smoothly toward <see cref="HorizonFarSlack"/>.
    ///  The loop flies the first interval or two and then re-solves, so this is the only stretch whose accuracy the vehicle actually experiences. One second is several re-solves of margin at a 0.10 s cadence - deliberately generous, because the cost of being wrong here is flying an unphysical command while the cost of being generous is only refusing slightly more often than needed.
    /// </summary>
    public double CommitHorizonS { get; set; } = 1.0;

    /// <summary>
    /// Defect allowance at the END of the horizon, as a multiple of the gate. 1 disables the weighting entirely and restores the old flat max.
    ///  The tolerances keep the near field strict while allowing the terminal flare to satisfy the metre-scaled collocation gate.
    ///  25 rather than something larger because this is a safety gate being loosened:
    /// it should admit the flare's collocation residual and nothing more structural.
    /// A far tail failing by more than this is a wrong plan, not a coarsely sampled one, and should still be refused.
    /// </summary>
    public double HorizonFarSlack { get; set; } = 25.0;

    /// <summary>
    /// How far ahead, seconds of plan, the defect allowance reaches <see cref="HorizonFarSlack"/> (Scvx6DofSolver.WeightedDefect): 1 up to <see cref="CommitHorizonS"/>, linear between. It was reached at the plan's last interval, however soon that was, which suited the plans it was sized on (flight 20260820-150038, about 18 s long, whose flare was re-solved some hundred times before it was flown). Near touchdown a plan is a second or two long and its last interval is flown within it: on 2026-11-27 the Starship landings' final plans let their last intervals carry up to 25x the gate a quarter of a second ahead. 10 s keeps the long plans' flare allowance and holds a short plan nearly to the full gate.
    /// </summary>
    ///  OFF BY DEFAULT (0: the old interval count) until flown: offline it was not tested, the closed-loop checks judging with no tail slack at all.
    public double HorizonFarS { get; set; } = 0.0;

    /// <summary>
    /// THE TOLERANCES ARE RATES (Scvx6DofSolver.WeightedDefect): an interval of this length or longer gets the whole per-channel tolerance below, a shorter one its share dt / this. 0.35 s is about the interval they were sized on (flight 20260820-150038, 50 nodes over about 18 s), so they mean what they did then - 1 deg of attitude in 0.35 s is about 2.9 deg/s, 0.01 rad/s is 0.029 rad/s^2, 0.5 m/s is 1.4 m/s^2 - and a long interval is never judged more loosely than before.
    ///  WHY (2026-11-27). Fixed per interval, the gate let a plan carry its tolerance on every interval however short. The last Starship plans (15 nodes over 1.2 s, then 25 over 0.35 s: 85 ms and 15 ms intervals) turned their attitude 3-40 deg/s faster or slower than their own rates, 5-12 deg over a plan, and the attitude feedback was asked to make up the difference with the one gimbal: 6-10 deg of deflection, a side force, and a topple.
    /// </summary>
    ///  OFF BY DEFAULT (0: the whole tolerance per interval). Offline (2026-11-27, --gate-per-s) it refused far more re-solves in the hard lift and coast cases - their plans carry position and mass virtual control the solver cannot remove - and those landings missed further, while the cases that land well were unchanged. Pricing the virtual control per second (Scvx6DofConfig.VirtualControlRefIntervalS) fixes the cause instead; this stays for the gate to be tightened once flights show the plans physical.
    public double GateReferenceIntervalS { get; set; } = 0.0;

    /// <summary>A plan shorter than this, seconds of burn, is one the craft is about to fly to its end: its warm re-solves get <see cref="LateCycleBudgetMs"/>.</summary>
    public double LateSigmaS { get; set; } = 2.0;

    /// <summary>
    /// The wall-clock budget for a warm re-solve of a short plan (<see cref="LateSigmaS"/>), ms. The 25 ms cycle stopped the last Starship plans at 2-4 SCvx iterations, short of converged (IterationLimit on every one in the last 3 s), and what was left unconverged is what the per-second gate now refuses. The re-solve runs on the solve worker, so the sim thread does not wait for it; 60 ms is under the 0.1 s cadence.
    /// </summary>
    public double LateCycleBudgetMs { get; set; } = 60.0;

    // ------------------------------------------------------------------------ PER-CHANNEL DEFECT TOLERANCES, each in its own SI units.
    //  The state has four physically unrelated groups in it, and one number cannot express a tolerance for all of them. Previously it tried: every channel was divided by its XScale and multiplied by the POSITION scale, so the effective tolerance on a body rate was MaxDefectM / rangeToTarget - 0.026 deg/s at 2 km, twenty times looser at 100 m, and never a quantity anyone chose. These are chosen, they are readable, and they do not move with range.
    //  The near field stays strict while the flare can satisfy the collocation residual.
    // ------------------------------------------------------------------------

    /// <summary>Position defect tolerance, metres. This IS <see cref="MaxDefectM"/> -
    /// the historical gate was already in metres and already meant this.</summary>
    public double PositionDefectM => MaxDefectM;

    /// <summary>Velocity defect tolerance, m/s.</summary>
    public double VelocityDefectMs { get; set; } = 0.5;

    /// <summary>
    /// Attitude defect tolerance, DEGREES - converted to a quaternion-component tolerance below. Stated in degrees because a raw quaternion component is not a number anyone can size by eye.
    /// </summary>
    public double AttitudeDefectDeg { get; set; } = 1.0;

    /// <summary>Body-rate defect tolerance, rad/s. 0.01 is about 0.57 deg/s.</summary>
    public double RateDefectRadS { get; set; } = 0.01;

    /// <summary>Mass defect tolerance as a FRACTION of vehicle mass - vehicles differ
    /// by orders of magnitude, so an absolute figure would mean nothing.</summary>
    public double MassDefectFrac { get; set; } = 1e-3;

    /// <summary>
    /// The tolerance vector, in the state's own units and order.
    ///  A quaternion VECTOR COMPONENT of d corresponds to about 2d radians of rotation for small errors, so an attitude tolerance of theta maps to sin(theta/2). The scalar part w gets the same figure: it is the component that moves least for a given rotation, so this is the conservative direction to be wrong in.
    /// </summary>
    private double[] DefectTolerances(bool cold)
    {
        // The cold gate has always been a loosened version of the warm one; keeping it as a RATIO means it stays loosened by the same factor across every channel rather than only across position.
        double slack = MaxDefectM > 0.0 ? Math.Max(ColdMaxDefectM / MaxDefectM, 1.0) : 1.0;
        double k = cold ? slack : 1.0;
        double q = Math.Sin(0.5 * Math.Max(AttitudeDefectDeg, 1e-6) * Math.PI / 180.0);
        double mass = Math.Max(_cfg.XScale[Dynamics6Dof.IM], 1.0) * MassDefectFrac;

        var tol = new double[Dynamics6Dof.NX];
        for (int i = 0; i < 3; i++) tol[Dynamics6Dof.IR + i] = PositionDefectM * k;
        for (int i = 0; i < 3; i++) tol[Dynamics6Dof.IV + i] = VelocityDefectMs * k;
        for (int i = 0; i < 4; i++) tol[Dynamics6Dof.IQ + i] = q * k;
        for (int i = 0; i < 3; i++) tol[Dynamics6Dof.IW + i] = RateDefectRadS * k;
        tol[Dynamics6Dof.IM] = mass * k;
        return tol;
    }

    /// <summary>Tolerance actually applied to the worst gated channel, in its units.</summary>
    public double LastGatedTolerance { get; private set; } = double.NaN;

    /// <summary>
    /// The number the gate actually tested: DIMENSIONLESS, the worst multiple of its own tolerance any channel reaches on any interval after horizon weighting.
    /// 1.0 is exactly at tolerance, so the gate is simply "&lt;= 1".
    /// </summary>
    public double LastGatedRatio { get; private set; }

    /// <summary>The offending defect in its OWN units, for the report.</summary>
    public double LastGatedRaw { get; private set; } = double.NaN;

    /// <summary>Where the GATED defect was worst, which need not be where the raw one was.</summary>
    public int LastGatedDefectChannel { get; private set; } = -1;

    /// <summary>Interval carrying the worst GATED defect, or -1.</summary>
    public int LastGatedDefectNode { get; private set; } = -1;

    public string LastGatedDefectChannelName => Scvx6DofSolver.ChannelName(LastGatedDefectChannel);

    public string LastGatedDefectGroup => Scvx6DofSolver.ChannelGroup(LastGatedDefectChannel);

    public string LastGatedDefectUnits => Scvx6DofSolver.ChannelGroup(LastGatedDefectChannel) switch
    {
        "position" => "m",
        "velocity" => "m/s",
        "attitude" => "(quat)",
        "rate" => "rad/s",
        "mass" => "kg",
        _ => "",
    };

    /// <summary>Intervals judged at full strength last cycle. Moves with dt, so it is
    /// recorded rather than inferred when reading a log back.</summary>
    public int LastCommitIntervals { get; private set; }

    /// <summary>
    /// Whole nodes the warm seed was shifted forward by last cycle.
    ///  Worth a column of its own because the flight logs put the entire interval-0 defect on the wrong side of it: across the recorded run and -090504 the mean gated ratio was 0.02-0.35 while this was zero, and 6-34 the moment it reached one. Every refusal streak in both runs began on a shifted cycle with no prior refusal, so the shift leads and the defect follows.
    ///  It was reconstructible from planElapsed and sigma, but only by redoing the rounding this does - and the rounding is the part under suspicion.
    /// </summary>
    public int LastSeedShift { get; private set; }

    /// <summary>
    /// Trust region every warm re-solve starts from. A CONSTANT, deliberately.
    ///  It was briefly carried between cycles, on the reasoning that the shrink a rejected iteration applies is the one piece of information a failed cycle produces, and resetting it throws that away. That is true, and it was still a bad trade: the carry is a ONE-WAY RATCHET. It shrinks on failure but grows back only on SUCCESS, and once the region is smaller than the step needed to re-anchor the plan, success is impossible - so it never grows again.
    ///  If the trust region reaches TrustRegionMin, the next node may be unable to move far enough to re-anchor the plan while node 0 remains pinned to the measured state.
    ///  The wide-trust-region retry is the only thing that resets to TrustRegionMax, and it is suppressed after two consecutive failures - so there was no way back up.
    ///  Reseeding from a constant cannot get stuck. If the cross-cycle adaptation is worth revisiting it needs a floor well above TrustRegionMin and a kick UPWARD on repeated failure, because a shrinking region is the right answer to a rejected step and the wrong answer to an infeasible one - and this code does not yet distinguish them.
    /// </summary>
    private const double WarmTrustRegion = 0.05;

    /// <summary>
    /// WHY THIS IS A CONSTANT, having twice been tried as a value carried between cycles. Both attempts are recorded because the second one looked like a fix for the first and was not.
    ///  A trust region that shrinks on failure and grows only after success can become too small for the next node to re-anchor the plan, which makes further success impossible.
    ///  The reset policy added a floor and a reset-after-N-failures kick, which did make the ratchet impossible. It was removed anyway, because the logs showed it was doing nothing at all: across the recorded run and -193405 the carried value was used twice in 296 cycles. The reason is that a shrink only happens on a REJECTED SCvx step, and most refusals here are not that - SCvx accepts its step and the flight gate refuses the trajectory afterwards, leaving the region untouched at 0.05. There was never anything to carry.
    ///  Any third attempt needs to start from that measurement rather than from the theory: the loop's problem is not that it re-runs a too-large step, it is that the step it takes produces a trajectory the gate will not accept.
    /// </summary>
    /// <summary>Trust region this cycle's warm re-solve STARTED from.</summary>
    public double LastTrustRegionStart { get; private set; } = WarmTrustRegion;

    /// <summary>
    /// Where the trust region ended up. Read live from the solver, so after a solve it is the value the last iteration left behind - at TrustRegionMin it has collapsed and the cycle can do nothing useful. Logged because the whole 191435 diagnosis had to be inferred from a status enum.
    /// </summary>
    public double TrustRegionNow => _solver.TrustRegion;

    /// <summary>Floor the region can collapse to, for reading the log against.</summary>
    public double TrustRegionMin => _solver.TrustRegionMin;

    /// <summary>Measured cost of one ADMM iteration, ms. Seeded pessimistically and refined from real solves.</summary>
    public double MsPerAdmmIteration { get; private set; } = 0.05;

    /// <summary>
    /// WHERE the last reported defect actually is. The magnitude on its own cannot be read: DefectNorm is a max over all fourteen state channels, each divided by its OWN scale, and LastDefectM then multiplies it by the POSITION scale to put it in metres. That is a real distance only when the worst channel happens to be a position. When it is a body rate, "3900 m" is a rate error in rad/s times a length in metres, and reading it as a spatial error points the investigation at entirely the wrong thing.
    /// </summary>
    public int LastDefectChannel { get; private set; } = -1;

    /// <summary>
    /// The worst defect for a log line or readout, on its own channel in its own units ("qy 0.0261 (quat)"), or "no step accepted". LastDefectM is that channel's scaled defect times the RANGE, so an attitude or velocity defect read as metres - 211 "m" after a restart was an attitude error.
    /// </summary>
    public string DefectText
    {
        get
        {
            int ch = LastDefectChannel;
            double defect = LastDefect;
            double[] scale = _cfg?.XScale;
            if (!double.IsFinite(defect) || scale == null || ch < 0 || ch >= Math.Min(NX, scale.Length))
                return "no step accepted";
            double raw = defect * scale[ch];
            string units = Scvx6DofSolver.ChannelGroup(ch) switch
            {
                "position" => "m", "velocity" => "m/s", "attitude" => "(quat)", "rate" => "rad/s", "mass" => "kg", _ => "",
            };
            return $"{Scvx6DofSolver.ChannelName(ch)} {raw:G3} {units}".TrimEnd();
        }
    }

    /// <summary>Interval (between node k and k+1) carrying the worst defect, or -1.</summary>
    public int LastDefectNode { get; private set; } = -1;

    public string LastDefectChannelName => Scvx6DofSolver.ChannelName(LastDefectChannel);
    public string LastDefectGroup => Scvx6DofSolver.ChannelGroup(LastDefectChannel);

    /// <summary>
    /// The worst defect in ITS OWN units - scaled error times that channel's scale - which is the number that can actually be interpreted. Metres for a position, m/s for a velocity, rad/s for a body rate, dimensionless for a quaternion.
    /// </summary>
    ///  ONE READ of the channel and the scales: a threaded solve's Finish resets the channel to -1 before it scans its trace, so a check and an index read apart could index -1 (2026-11-27/28: two touchdowns faulted in the air at 54 m from the cycle log, and were finished by the hover fallback).
    public double LastDefectRaw
    {
        get
        {
            int ch = LastDefectChannel;
            double[] scale = _cfg?.XScale;
            return scale != null && ch >= 0 && ch < scale.Length ? LastDefect * scale[ch] : double.NaN;
        }
    }

    public string LastDefectUnits => Scvx6DofSolver.ChannelGroup(LastDefectChannel) switch
    {
        "position" => "m",
        "velocity" => "m/s",
        "attitude" => "(quat)",
        "rate" => "rad/s",
        "mass" => "kg",
        _ => "",
    };

    /// <summary>Subproblems that needed the escalated budget, for the readout.</summary>
    public int Escalations => _solver.Escalations;

    /// <summary>Plan node count, for the overlay.</summary>
    public int Nodes => _n;

    /// <summary>The plan leaves the roll free at its end (Scvx6DofConfig.TerminalRollFree).</summary>
    public bool TerminalRollFree => _cfg.TerminalRollFree;

    public ReadOnlySpan<double> PlanState => _planX;
    public ReadOnlySpan<double> PlanControl => _planU;

    public Ksa6DofGuidance(Scvx6DofConfig cfg, Dynamics6Dof.Params dyn, double lateralTorqueLeadS = 0.0)
    {
        _cfg = cfg;
        _timeWeightBuilt = cfg.TimeWeight;
        _dyn = dyn;
        _baseGravity = new double3(dyn.Gx, dyn.Gy, dyn.Gz);
        _snapshot = SnapshotOf(dyn, default);
        _n = cfg.Nodes;
        _lateralTorqueLeadS = lateralTorqueLeadS;
        // The price the config asks for is where pricing ends up, not where it starts; see PricingStage.
        _vcTarget = cfg.VirtualControlScale is { } target ? (double[])target.Clone() : null;
        _solver = new Scvx6DofSolver(cfg, dyn) { SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, cfg.Nodes) };
        _solver.MaxSubproblemIterations = ColdAdmmCap;
        _solver.EscalatedSubproblemIterations = EscalatedAdmmCap;
        SetPricingStage(0);
    }

    // ----------------------------------------------------------- pricing

    /// <summary>The virtual-control price the config asked for: the refined one, reached through PricingStages accepted re-solves. Null when it asked for none.</summary>
    private readonly double[] _vcTarget;

    /// <summary>
    /// How far the virtual-control price has been tightened, 0 to PricingStages. ROUGH, THEN REFINED.
    ///  0 prices virtual control on XScale, loose: a solve from scratch - a cold start, a restart, a moved target - leans on it to get from a seed nothing like a trajectory to one, and priced tight it does not get there. Tight from the start, the moon_des hopper's cold solve from UPFG's braking burn (60 deg off vertical, 135 m/s across) ran 102 iterations without a plan and terminal hover hit at 13 m/s, 827 m off; staged, the same hand-over had a plan in 4 iterations and touched down at 0.16 m/s, 0.6 m off (headless, 2026-10-13).
    ///  Each accepted re-solve tightens it a stage, geometrically, to the config's price at PricingStages, where it stops a converged plan faking what its forces cannot do (Ksa6DofSetup.VirtualControlVelocityScaleMs). Repeated refusals loosen it a stage, so a plan that cannot be refined at the tight price is still flown at a looser one rather than lost.
    ///  The stage is a CEILING: how tight the price may be. Time to go decides how tight it is - see PricingLooseAboveS.
    ///  Changed only between solves, never inside one: SetVirtualControlScale re-prices the reference with it.
    /// </summary>
    public int PricingStage { get; private set; }

    public const int PricingStages = 4;

    /// <summary>
    /// TIGHT ONLY NEAR THE END. Above this much time to go, s, virtual control is priced loose whatever the stage; below PricingTightBelowS the stage alone sets it; in between it ramps.
    ///  A plan far from the pad is re-solved from the measured state many times before it is flown out, so a little phantom force in it is corrected long before it adds up. Near the end there is no horizon left to absorb it, and that is where it turned into arriving fast or sideways (the 2026-10-09 7 t booster). And the tight price is what made the warm re-solves expensive: at the moon_des hopper's 50 nodes, where the loose price is the 139 m/s of the hand-over and the tight one 5 m/s, 83-90% of re-solves ran out of ADMM iterations and took no step, against 31% before the tight price (2026-10-13).
    /// </summary>
    public double PricingLooseAboveS { get; set; } = 25.0;

    /// <summary>Time to go, s, below which the stage alone sets the price. See PricingLooseAboveS.</summary>
    public double PricingTightBelowS { get; set; } = 10.0;

    /// <summary>The scale velocity's virtual control was last priced on, m/s - the price the last solve ran at. For the log.</summary>
    public double PricingVelocityMs { get; private set; } = double.NaN;

    // The horizon the price was last set for, s; NaN until a solve sets one, which leaves only the stage.
    private double _pricingTimeToGo = double.NaN;
    private double _pricingApplied = double.NaN;

    private void SetPricingStage(int stage)
    {
        PricingStage = Math.Clamp(stage, 0, PricingStages);
        ApplyPricing();
    }

    /// <summary>Price the next solve for <paramref name="timeToGo"/> seconds of horizon. Called with the horizon each solve is about to run over.</summary>
    private void PriceForHorizon(double timeToGo, double sigma = double.NaN, double coast = 0.0)
    {
        _pricingTimeToGo = timeToGo;
        _pricingNearIntervals = double.IsFinite(sigma) ? NearIntervals(sigma, coast) : 0;
        ApplyPricing();
    }

    /// <summary>
    /// THE NEAR TERM PRICED AS THE GATE HOLDS IT. The intervals starting within NearPricingS of node 0, for a solve over this burn and coast: on a warm re-solve (a pricing stage above 0) they are priced at the refined price whatever the time to go, since the flight's gate holds them to its tolerance in full. Priced on the time to go alone, a Starship's coast flip, handed over 19 s from the end, was planned at a loose price, its re-solves carried 1-2 m of phantom displacement into those intervals against the 1 m gate, and every refusal loosened the price further (2026-11-24). Cold solves keep the loose start (stage 0).
    /// </summary>
    private int NearIntervals(double sigma, double coast)
    {
        int nc = _cfg.CoastIntervals, burn = _n - 1 - nc;
        int k = 0;
        while (k < _n - 1)
        {
            double t = k < nc ? k * coast / Math.Max(nc, 1) : coast + (k - nc) * sigma / Math.Max(burn, 1);
            if (t >= NearPricingS)
                break;
            k++;
        }
        return k;
    }

    /// <summary>How far ahead the near-term price reaches, s (NearIntervals): the gate's full-strength horizon and the first seconds past it, where the refusals sat.</summary>
    public double NearPricingS { get; set; } = 3.0;

    private int _pricingNearIntervals;
    private int _pricingNearApplied = -1;

    private void ApplyPricing()
    {
        double near = 1.0;
        if (_pricingTimeToGo > PricingTightBelowS)
            near = _pricingTimeToGo >= PricingLooseAboveS || !(PricingLooseAboveS > PricingTightBelowS)
                ? 0.0
                : (PricingLooseAboveS - _pricingTimeToGo) / (PricingLooseAboveS - PricingTightBelowS);
        double f = Math.Min((double)PricingStage / PricingStages, near);
        if (_vcTarget == null)
        {
            PricingVelocityMs = _cfg.XScale[Dynamics6Dof.IV];
            return;
        }
        // The near term on a warm re-solve: at the refined price (NearIntervals).
        int nearIntervals = PricingStage > 0 ? _pricingNearIntervals : 0;
        // Unchanged since the last solve: nothing to re-price.
        if (f == _pricingApplied && nearIntervals == _pricingNearApplied)
            return;
        _pricingApplied = f;
        _pricingNearApplied = nearIntervals;
        var scale = new double[NX];
        for (int i = 0; i < NX; i++)
        {
            double tight = i < _vcTarget.Length ? _vcTarget[i] : 0.0;
            double loose = _cfg.XScale[i];
            // Geometric from XScale to the target; a target no tighter than XScale is simply the target.
            scale[i] = tight > 0.0 && loose > tight ? loose * Math.Pow(tight / loose, f) : tight;
        }
        PricingVelocityMs = scale[Dynamics6Dof.IV] > 0.0 ? scale[Dynamics6Dof.IV] : _cfg.XScale[Dynamics6Dof.IV];
        double[] nearScale = null;
        if (nearIntervals > 0)
        {
            nearScale = new double[NX];
            for (int i = 0; i < NX; i++)
            {
                double tight = i < _vcTarget.Length ? _vcTarget[i] : 0.0;
                nearScale[i] = tight > 0.0 ? Math.Min(tight, scale[i] > 0.0 ? scale[i] : tight) : 0.0;
            }
        }
        _solver.SetVirtualControlScale(scale, nearScale, nearIntervals);
    }

    /// <summary>Cold solve from a straight-line seed. ~1.7 s, so do it during a coast.</summary>
    public bool Plan(double[] x0, double[] xf, double sigmaSeed, double simNow, int maxIterations = 25)
    {
        // ONE MOMENT AT WHICH THE MODEL CAN CHANGE, and it is here, before anything reads it. Deliberately not inside Finish: a single Update can call Finish twice (the wide-trust-region retry), and committing between them would let the retry run against a different model than the attempt it is retrying.
        CommitInputs();
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);

        BuildColdSeed(x0, xf, sigmaSeed, out double[] xSeed, out double[] uSeed, CoastNow(simNow, _ignitionAt - simNow));
        _xf = (double[])xf.Clone();
        _pricingTimeToGo = sigmaSeed;
        SetPricingStage(0);
        double coast = CoastNow(simNow, _ignitionAt - simNow);
        _solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed, coastSigmaSeed: coast);
        return Finish(x0, simNow, maxIterations, cold: true);
    }

    /// <summary>
    /// Seeds a cold solve from the path that brakes the craft onto the target over the burn time (ColdSeed6Dof) in place of the straight line. For a burn handed over at many times the local gravity with the thrust axis near the horizon, where the straight line with hover thrust is ten or more accepted steps from the answer.
    /// </summary>
    public bool BrakingSeed { get; init; }

    /// <summary>
    /// The path a cold solve with a coast is seeded along (ColdSeed6Dof.BuildAlongPath): entry guidance's glide and burn, which a touchdown guidance that owns ignition takes the craft from. Null, or a path with no sample, seeds the free coast (BuildWithCoast). Read where the seed is built, so it is set before BeginCold; it must be safe to call from the worker.
    /// </summary>
    public SeedPath ColdSeedPath { get; set; }

    /// <summary>Whether the last cold seed was laid along ColdSeedPath, for the log.</summary>
    public bool SeededAlongPath { get; private set; }

    /// <summary>
    /// AFC_X_COAST_ON_PATH (an experiment, Scvx6DofConfig.CoastPathWeight): where the mode flying the craft plans it across, the coast priced against it; null for none.
    /// The mode sets it on the standby under bellyflop and its ignition searches, fresh from bellyflop's plan at each step, and clears it at the hand-over. Read at each
    /// standby solve's entry (RefreshCoastPath); the flying loop's Update never prices it.
    /// </summary>
    public CoastPathSampler CoastReferencePath
    {
        get => _coastPath;
        set => _coastPath = value;
    }

    private volatile CoastPathSampler _coastPath;

    /// <summary>Whether this guidance's plans carry the coast path price (Scvx6DofConfig.CoastPathWeight and a coast).</summary>
    public bool CoastPathPriced => _cfg.CoastPathWeight > 0.0 && _cfg.HasCoast;

    // The reference is sampled this far apart, s, over at most this many seconds of coast: 120 s, past any standby coast under bellyflop, so no coast node is priced
    // against a sample held at the horizon's end (it was 60; 2026-12-11 review, F8).
    private const double CoastPathSampleS = 0.2, CoastPathHorizonMaxS = 120.0;

    /// <summary>
    /// AFC_X_COAST_ON_PATH: the solver's coast path reference from CoastReferencePath as it is now, its times from <paramref name="simNow"/> (node 0's); none once lit,
    /// without a path or without the price. Nothing at all while the price is off. Called at the entry of every standby solve (StepCold, Track, SeedFrom, SearchIgnition)
    /// before its reseed, so the reference follows bellyflop's newest plan and the reference's merit is taken with it.
    /// </summary>
    private void RefreshCoastPath(double simNow)
    {
        if (!CoastPathPriced)
            return;
        CoastPathSampler path = _coastPath;
        if (path == null || EngineLit || !double.IsFinite(simNow))
        {
            ClearCoastPath();
            return;
        }
        double most = double.IsFinite(_coastMaxBuilt) ? Math.Max(_coastMaxBuilt, _cfg.CoastSigmaMax) : _cfg.CoastSigmaMax;
        double horizon = double.IsFinite(most) ? Math.Clamp(most, 1.0, CoastPathHorizonMaxS) : CoastPathHorizonMaxS;
        int m = (int)Math.Ceiling(horizon / CoastPathSampleS) + 1;
        var times = new double[m];
        var xy = new double[2 * m];
        int got = 0;
        for (int i = 0; i < m; i++)
        {
            double t = horizon * i / (m - 1);
            if (!path(simNow + t, out double x, out double y) || !double.IsFinite(x) || !double.IsFinite(y))
                continue;
            times[got] = t;
            xy[2 * got] = x;
            xy[2 * got + 1] = y;
            got++;
        }
        if (got < 2)
        {
            ClearCoastPath();
            return;
        }
        if (got < m)
        {
            Array.Resize(ref times, got);
            Array.Resize(ref xy, 2 * got);
        }
        _solver.SetCoastPathReference(times, xy);
        TouchdownSwitches.FirstAct(TouchdownSwitches.Act.CoastOnPath, FormattableString.Invariant(
            $"COAST ON PATH (AFC_X_COAST_ON_PATH / CoastPathWeight {_cfg.CoastPathWeight:G3}): the standby's coast priced against bellyflop's plan, {_cfg.CoastPathWeight:G3} for {Scvx6DofConfig.CoastPathScaleM:F0} m off it over the whole coast"));
    }

    /// <summary>AFC_X_COAST_ON_PATH: no coast path reference on the solver (the flying loop, a lit engine); nothing while the price is off.</summary>
    private void ClearCoastPath()
    {
        if (_cfg.CoastPathWeight > 0.0 && _solver.HasCoastPathReference)
            _solver.SetCoastPathReference(null, null);
    }

    /// <summary>
    /// Wall-clock budget of one subproblem, ms, when it is longer than the flight budgets. For a guidance whose solves run off the sim thread on a problem that needs more solver iterations than the flight budgets give: there a subproblem cut short is a refused step, and a run of them loses the plan, while a subproblem that takes a second only makes the plan that much older. 0 leaves the flight budgets.
    /// </summary>
    public double LongBudgetMs { get; init; }

    /// <summary>
    /// The straight-line cold seed, shared by Plan and BeginCold.
    ///  Attitude and rates interpolate FROM THE MEASURED STATE rather than jumping to identity - see the note inside. That is a feasibility requirement, not a quality one.
    /// </summary>
    private void BuildColdSeed(double[] x0, double[] xf, double sigma, out double[] xSeed, out double[] uSeed, double coast = 0.0)
    {
        // A plan with a coast: the coast flown out with the RCS damping the rates, then the braking path from where it leaves the craft.
        if (_cfg.HasCoast)
        {
            // Along entry guidance's plan where there is one (ColdSeedPath); a path that cannot be sampled leaves the free coast.
            if (ColdSeedPath is { } path)
            {
                try
                {
                    ColdSeed6Dof.BuildAlongPath(x0, xf, Math.Max(coast, 0.0), sigma, _n, _cfg.CoastIntervals, _cfg, _dyn, path, out xSeed, out uSeed);
                    SeededAlongPath = true;
                    return;
                }
                catch (ArgumentException)
                {
                }
            }
            SeededAlongPath = false;
            ColdSeed6Dof.BuildWithCoast(x0, xf, Math.Max(coast, 0.0), sigma, _n, _cfg.CoastIntervals, _cfg, _dyn, out xSeed, out uSeed);
            return;
        }
        if (BrakingSeed)
        {
            ColdSeed6Dof.Build(x0, xf, sigma, _n, _cfg, _dyn, out xSeed, out uSeed);
            if (_cfg.TerminalRollFree)
                ColdSeed6Dof.KeepRoll(xSeed, _n, sigma);
            return;
        }
        xSeed = new double[_n * NX];
        uSeed = new double[_n * NU];
        double m0 = x0[13];
        for (int k = 0; k < _n; k++)
        {
            double t = (double)k / (_n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }

            // ATTITUDE AND RATES MUST INTERPOLATE FROM THE MEASURED STATE, not jump to identity. This is a FEASIBILITY requirement, not a quality one.
            //  The trust region is a box on every node INCLUDING NODE 0 (|X[k][i] - xbar[k][i]| <= tr * XScale[i]), and node 0 is simultaneously pinned by the equality X[0] = x0. Together those demand |x0[i] - xSeed[0][i]| <= tr * XScale[i]. With identity seeded into the quaternion and zero into the rates - XScale 1, tr 0.1 - the cold solve is INFEASIBLE for any vehicle more than ~11.5 deg off vertical or rotating faster than 0.1 rad/s. Not slow: infeasible, immediately, and untouched by relaxing any of the physical constraints.
            //  The Python reference never shows this because it starts at exactly q = identity, omega = 0, so its seed matches node 0 perfectly.
            Slerp(x0.AsSpan(6, 4), xf.AsSpan(6, 4), t, xSeed.AsSpan(k * NX + 6, 4));
            for (int i = 0; i < 3; i++)
                xSeed[k * NX + 10 + i] = x0[10 + i] * (1.0 - t);   // spin down to zero

            xSeed[k * NX + 13] = m0 * (1.0 - 0.08 * t);
            uSeed[k * NU + 2] = 1.05 * m0 * Math.Abs(_dyn.Gz);    // ~hover axial thrust
        }

        // Belt and braces: node 0 IS the measured state, exactly. Interpolation should already give this at t=0, but the equality and the trust region leave no slack at all here, so it is not worth depending on floating-point luck.
        Array.Copy(x0, 0, xSeed, 0, NX);
        if (_cfg.TerminalRollFree)
            ColdSeed6Dof.KeepRoll(xSeed, _n, sigma);
    }

    /// <summary>
    /// Cold solve from a SUPPLIED seed rather than the built-in straight line.
    ///  SCvx refines a reference, it does not search for one, so the seed sets both how many iterations the cold solve needs and which local solution it walks toward.
    /// See Ksa6DofGfoldSeed for the one that matters: a convex 3-DOF solve of the same landing, which costs a few milliseconds and gets position, velocity, mass, burn time and thrust direction all approximately right.
    /// </summary>
    public bool PlanFromSeed(double[] x0, double[] xf, double[] xSeed, double[] uSeed,
                             double sigmaSeed, double simNow, int maxIterations = 25)
    {
        if (xSeed.Length != _n * NX || uSeed.Length != _n * NU)
            return false;

        // Node 0 must be the measured state exactly - the equality pins it and the trust region applies there too, so a seed that disagrees is infeasible rather than merely inaccurate.
        Array.Copy(x0, 0, xSeed, 0, NX);

        _xf = (double[])xf.Clone();
        if (FixedTime) PinSigma(sigmaSeed);
        _pricingTimeToGo = sigmaSeed;
        SetPricingStage(0);
        _solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed, coastSigmaSeed: CoastNow(simNow, _ignitionAt - simNow));
        return Finish(x0, simNow, maxIterations, cold: true);
    }

    /// <summary>
    /// The current plan RESAMPLED onto the new horizon and re-anchored at the vehicle - the receding-horizon seed. Shared by Update and BeginWarmRestart so the two cannot drift apart.
    ///  The resampling rule. The previous version shifted by a WHOLE NUMBER OF NODES:
    /// shift = round(elapsed / dt_old), new node k = old node k+shift, tail clamped to the last node. Both halves of that are wrong.
    ///  THE TIMING. Node 0 is overwritten with the measured state, so it sits at old-plan time `elapsed`. Node 1 was old node 1+shift, sitting at old-plan time (1+shift)*dt_old. Interval 0 therefore spanned (1 + shift) * dt_old  -  elapsed of trajectory while its collocation constraint assumes it spans exactly one new dt. Because shift is ROUNDED those disagree by up to half a node, and at 80 m/s with dt around 0.4 s half a node is 16 m of vertical position that the seed asserts and the dynamics do not.
    ///  Flights the recorded run and -090504 are that arithmetic: mean gated ratio 0.02 and 0.35 while shift was zero, 6 to 34 the moment it reached one, the defect on rz at interval 0 in 51 of 53 refusals, and every refusal streak beginning on a shifted cycle with no prior refusal. Those cycles accepted no SCvx step, so the reported figure IS the seed: mean 19.6 m, worst 78.3 m.
    ///  THE TAIL. Clamping meant the last `shift` nodes were copies of the old final node - intervals joining a state to itself, which the collocation reads as a full dt of unexplained stillness.
    ///  The current rule. Samples the old plan at the times the new grid actually wants, t_k = elapsed + k * sigmaNew / (n - 1). Position and velocity come from one cubic segment, and the other channels are blended linearly. On the normal path sigmaNew is the remaining burn time, so t_0 = elapsed and t_(n-1) = the old plan's own terminal time: the horizon shrinks onto a FIXED endpoint, the terminal node stays the terminal node, and nothing is rounded or duplicated.
    ///  Interval 0 then spans exactly one new dt of the old plan, so its collocation is consistent by construction. What remains at interval 0 is the genuine drift between the measured state and where the plan said the vehicle would be - a real thing the solver should answer for, unlike the rounding.
    /// </summary>
    /// <param name="sigmaNew">
    /// Burn time the NEW solve will use. The seed is stretched onto it, so this must be the same value handed to Reseed or Initialize - a different one re-times the whole reference and reintroduces exactly the fault this removes.
    /// </param>
    private void BuildShiftedSeed(double[] x0, double simNow, double sigmaNew,
                                  out double[] xs, out double[] us, out double elapsed, double coastNew = 0.0, bool fromWork = false)
    {
        // The trajectory shifted: the published plan, or the last attempt where it carries on from one (Update after a refusal).
        double[] baseX = fromWork ? _workX : _planX, baseU = fromWork ? _workU : _planU;
        double baseSigma = fromWork ? _workSigma : _planSigma, baseCoast = fromWork ? _workCoast : _planCoast;
        double baseTime = fromWork ? _workTime : _solveTime;
        double dtOld = Math.Max(baseSigma / (_n - 1 - _cfg.CoastIntervals), 1e-9);
        elapsed = Math.Max(0.0, simNow - baseTime);

        // Recorded, not used: the seed no longer shifts by whole nodes. Current because it is the quantity the refusal correlation was measured against, so logs from either side of this change stay comparable.
        LastSeedShift = (int)(elapsed / dtOld);

        xs = new double[_n * NX];
        us = new double[_n * NU];
        ResamplePlan(baseX, baseU, _n, _cfg.CoastIntervals, baseSigma, baseCoast, elapsed,
                     _n, _cfg.CoastIntervals, sigmaNew, coastNew, xs, us);

        // Seed node 0 with the MEASURED state, and carry the rest of the reference with it: position by the offset plus the velocity offset times time, velocity and mass by their offsets - the same re-anchoring the spread cold solve does between its iterations (ColdReferenceShift). It is what the equality will force at node 0 anyway, and starting the reference there means even a cycle that accepts no step still hands back a plan anchored at the vehicle.
        // REPLACING NODE 0 ALONE put the whole difference between the vehicle and its plan into the first interval's defect. No vehicle flies a plan exactly, and once it was a few m/s off, the first interval asked for a velocity jump far outside the trust region: every warm re-solve was refused, the next started from the same seed, and 6-DOF flew its first plan open loop to the ground (headless, 2026-10-08: 0 of 123 re-solves accepted, refused on vx 6-9 m/s at interval 0).
        ColdReferenceShift.Apply(xs, _n, sigmaNew, x0, _cfg.CoastIntervals, coastNew, keepEnd: _cfg.HasCatch);

        // Put the resampled plan on the MEASUREMENT quaternion branch. Without this a sign flip in the measured attitude - a no-op physically - lands as ~1.5 of quaternion defect at interval 0 and gets the plan refused every cycle until the circuit breaker throws it away. See AlignQuaternionBranch.
        LastBranchFlips = AlignQuaternionBranch(xs, _n);
    }

    /// <summary>
    /// Restart the SCvx loop KEEPING THE CURRENT PLAN as its reference, with the trust region opened right up. Spread over frames by StepCold exactly as BeginCold is.
    ///  This is the rung that was missing from the escalation ladder. Above it sits the warm re-solve; below it, BeginCold, which discards the plan and seeds a STRAIGHT LINE from the vehicle to the target. That straight line is the right answer when the vehicle has DRIFTED off its plan - the stale trajectory then asserts motion the vehicle is not making, and a straight line is at least self-consistent. It is the wrong answer when the vehicle is sitting on a perfectly good plan and the loop merely cannot take a step: the straight line is not even dynamically feasible, so a converged trajectory is being thrown away for a worse one.
    ///  So: same spread-over-frames machinery, same gates, different seed. What actually changes versus a warm cycle is that the solver state is rebuilt from scratch (fresh trace, fresh ADMM iterate, wide region) instead of being nudged.
    ///  Returns false if there is no plan to restart from, in which case the caller should fall back to BeginCold.
    /// </summary>
    public bool BeginWarmRestart(double[] x0, double[] xf, double sigmaSeed, double simNow)
    {
        _cfg.FirstGimbalAnchor = null;
        if (!HasPlan)
            return false;

        CommitInputs();
        double coast = CoastNow(simNow, _planCoast - Math.Max(0.0, simNow - _solveTime));
        // AFC_X_LIT_END_BOUND: the bound worked out now from its anchor, and the seed under it (as it was while the switch is off).
        sigmaSeed = LitEndBoundRestartSeed(xf, simNow, coast, sigmaSeed);
        BuildShiftedSeed(x0, simNow, sigmaSeed, out double[] xSeed, out double[] uSeed, out _, coast);
        BeginSpreadSolve(x0, xf, xSeed, uSeed, sigmaSeed, coast, simNow);
        _spreadFromPlan = true;
        return true;
    }

    /// <summary>
    /// AFC_X_STANDBY_KEEP (an experiment): BeginWarmRestart from the published plan, shifted to now, on its own end and burn time, for a standby whose plan has gone
    /// too stale to keep but whose ignition is still ahead: seeded from what it last planned rather than from the formula. False with no plan (the caller restarts cold).
    ///  NOTHING PUBLISHED WHILE IT CONVERGES, as a standby started afresh has nothing (StartSixDofStandby builds a new guidance): the plan it restarts from was just judged
    ///  too stale, and left published a forced hand-over during the restart armed NO LATER IGNITION / TOUCHDOWN on it and flew it, lit at its stale ignition (2026-12-11
    ///  review, F3). The seed is built from the plan's own arrays first, so dropping it costs the restart nothing.
    /// </summary>
    public bool BeginWarmRestartFromPlan(double[] x0, double simNow)
    {
        if (!HasPlan || _xf.Length == 0 || !BeginWarmRestart(x0, _xf, _planSigma, simNow))
            return false;
        _publishedBefore = null;
        _published = null;
        return true;
    }

    /// <summary>
    /// AFC_X_STANDBY_KEEP (an experiment): the next Update runs as a recovery cycle, as if the one before had refused: carrying on from the last attempt (the standby's
    /// Track keeps one) on RecoveryCycleBudgetMs. Set at the hand-over of a kept plan only (PromoteSixDofStandby), so a keep the standby later recovered from leaves no
    /// sticky flag behind (2026-12-11 review, F4). Track neither reads nor writes the count, so a Track still in flight there does not race it.
    /// </summary>
    public void TreatNextUpdateAsRecovery() => _consecutiveFailures = Math.Max(_consecutiveFailures, 1);

    /// <summary>
    /// Everything BeginCold and BeginWarmRestart do once their seed is chosen. Shared so the two cannot diverge in the state they leave behind for StepCold.
    /// </summary>
    private void BeginSpreadSolve(double[] x0, double[] xf, double[] xSeed, double[] uSeed,
                                  double sigmaSeed, double coast = 0.0, double simNow = double.NaN)
    {
        _xf = (double[])xf.Clone();
        // AFC_X_LIT_FIXED_TIME / AFC_X_LIT_END_ANCHOR: a restart is a new plan, so the end is promised afresh by its first plan published lit, on the free bounds (nothing
        // while both are off: none was ever promised or pinned).
        UnpinLitEnd();
        _committedEndAt = double.NaN;
        _pinnedRefusals = 0;
        _freeSigmaNext = false;
        if (FixedTime) PinSigma(sigmaSeed);
        // Rough first: a cold start or a restart is finding a plan, not refining one.
        _pricingTimeToGo = sigmaSeed + coast;
        SetPricingStage(0);
        _solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed, trustRegion: _solver.TrustRegionMax, coastSigmaSeed: coast);
        _ignitionAt = _cfg.HasCoast ? simNow + _solver.CoastSigma : double.NaN;
        _spreadAnchorTime = simNow;
        Status = ScvxStatus.IterationLimit;
        Error = "converging";
        _consecutiveFailures = 0;
        LastTrustRegionStart = _solver.TrustRegionMax;
        _lastColdIterationS = 0.0;
        _coldIterations = 0;
        _coldRefusedRun = 0;
        _coldGates.Clear();
        NeedsMoreNodes = false;
        _solver.SubproblemEps = ScvxConic.Backend == ScvxConicBackend.Clarabel
            ? Scvx6DofSolver.RealTimeEps
            : ColdSubproblemEps;
    }

    /// <summary>
    /// Begin a cold solve WITHOUT running it, so the iterations can be spread over several frames by StepCold.
    ///  Blocking for a whole cold solve costs 130-280 ms in the caller's frame, which on the sim thread is a visible hitch. Spreading it is possible because SCvx is iterative by construction and the solver keeps all its state between calls - Iterate() is just one pass of the loop that Solve() runs in a batch.
    /// </summary>
    /// <param name="coastSeed">With a coast (HasCoast): the time to ignition to seed it with, s, when nothing has planned one yet (entry guidance's forecast); NaN carries on with the ignition the guidance last planned.</param>
    /// <param name="simNow">Sim time now, for the coast; NaN when there is no coast.</param>
    public void BeginCold(double[] x0, double[] xf, double sigmaSeed, double coastSeed = double.NaN, double simNow = double.NaN)
    {
        _cfg.FirstGimbalAnchor = null;
        // ONE MOMENT AT WHICH THE MODEL CAN CHANGE, and it is here, before anything reads it. Deliberately not inside Finish: a single Update can call Finish twice (the wide-trust-region retry), and committing between them would let the retry run against a different model than the attempt it is retrying.
        CommitInputs();

        double coast = 0.0;
        if (_cfg.HasCoast)
        {
            double left = double.IsFinite(coastSeed) ? coastSeed : _ignitionAt - simNow;
            coast = CoastNow(simNow, left);
        }
        // AFC_X_LIT_END_BOUND: the bound worked out now from its anchor, and the seed under it (as it was while the switch is off).
        sigmaSeed = LitEndBoundRestartSeed(xf, simNow, coast, sigmaSeed);
        BuildColdSeed(x0, xf, sigmaSeed, out double[] xSeed, out double[] uSeed, coast);
        BeginSpreadSolve(x0, xf, xSeed, uSeed, sigmaSeed, coast, simNow);
        _spreadFromPlan = false;
    }

    /// <summary>
    /// Advance a spread cold solve by up to <paramref name="iterations"/> SCvx steps,
    /// re-anchored at the CURRENT vehicle state.
    ///  Re-anchoring every frame is what makes the vehicle continuing to fall a non-issue: it is the same thing Update does at every cadence tick, so the drift is absorbed rather than invalidating the work so far.
    ///  The iterations are also PACED - see ColdIterationIntervalS - so the handful it takes lands across about a second rather than on consecutive frames.
    ///  Returns true once the plan is good enough to fly, at which point the caller should switch to Update.
    ///  HANDS OVER AT THE WARM GATE, not the cold one. The cold gate exists so a first plan is not refused outright, but handing the warm loop a plan it will immediately reject is worse than not engaging: the loop refuses every cycle, the plan goes stale, the vehicle diverges from it, and each refusal costs MORE than a success because it runs the wide-trust-region retry. the recorded run did exactly that - handed over at 14.48 m against a 1 m warm gate, then accepted 6 re-solves out of 103 while burning 250-500 ms a cycle.
    ///  Iterating further is nearly free here, because the whole point of spreading is that the iterations are already amortised over frames. Only if it stalls does the cold gate apply, so a hard case still flies rather than never engaging.
    /// </summary>
    public bool StepCold(double[] x0, double simNow, int iterations = 1)
    {
        // ONE MOMENT AT WHICH THE MODEL CAN CHANGE, and it is here, before anything reads it. Deliberately not inside Finish: a single Update can call Finish twice (the wide-trust-region retry), and committing between them would let the retry run against a different model than the attempt it is retrying.
        CommitInputs();
        _solver.SubproblemEps = ScvxConic.Backend == ScvxConicBackend.Clarabel
            ? Scvx6DofSolver.RealTimeEps
            : ColdSubproblemEps;

        // PACING. An SCvx iteration is the indivisible unit of work here, so the cost of one is whatever it is; what can be chosen is how close together they land.
        // Back to back on consecutive frames, three iterations read as ONE freeze of their combined length. Spaced a few hundred milliseconds apart they read as three brief hitches with normal frames in between, which is far less noticeable even though the total work - and the total wall time - is the same or worse.
        //  Paced on WALL CLOCK, not sim time. What is being protected is the frame rate, which is a wall-clock property: sim time stalls when the game is paused or running slow and races under time warp, so pacing on it either never fires - one measured run managed a single iteration in 164 frames and then hit the give-up limit - or fires every frame and spreads nothing.
        // Between iterations this returns immediately, so those frames cost nothing.
        double wallNow = _wallClock.Elapsed.TotalSeconds;
        if (_coldIterations > 0 && wallNow - _lastColdIterationS < ColdIterationIntervalS)
            return false;
        _lastColdIterationS = wallNow;
        _coldIterations++;

        // The flight budget, not a smaller one. An SCvx iteration is indivisible, so cutting it short here would only mean throwing the frame's work away.
        ApplyTimeBudget(SubproblemBudgetMs, EscalatedBudgetMs);
        // AFC_X_COAST_ON_PATH: the coast priced against bellyflop's plan as it is now (nothing while off).
        RefreshCoastPath(simNow);

        // Re-anchor at the vehicle before iterating, exactly as Update does.
        if (_cfg.HasCoast)
        {
            // WITH A COAST THE REFERENCE MOVES ON IN TIME, as a warm seed does (BuildShiftedSeed), not only in space: sampled from the time gone since its node 0 was the craft, the coast and then the burn shortened by it, then re-anchored. Moved in space alone, every iteration slid the whole plan down by the craft's fall since the last - 15 m a step at 105 m/s, its end included - and once a rejected step had halved the trust region the end went under the ground floor faster than the trust region let it climb back: every subproblem after it was infeasible, and the standby restarted ten times in a glide (2026-11-20 12:20; --6dof-coast --spread, where moving it on in time reaches the gate in 3-8 iterations).
            double elapsed = double.IsFinite(_spreadAnchorTime) ? SinceBase(simNow, _spreadAnchorTime) : 0.0;
            double sigma = _solver.Sigma, coastWas = _solver.CoastSigma;
            double coast = CoastNow(simNow, coastWas - elapsed);
            double burn = Math.Max(sigma - Math.Max(elapsed - coastWas, 0.0), _cfg.SigmaMin);
            // AFC_X_LIT_END_BOUND: each step's burn under the bound as it stands now, from its absolute anchor (nothing while it is off).
            if (ApplyLitEndBound(simNow, coast))
                burn = Math.Min(burn, _cfg.SigmaMax);
            var xs = new double[_n * NX];
            var us = new double[_n * NU];
            ResamplePlan(_solver.ReferenceX, _solver.ReferenceU, _n, _cfg.CoastIntervals, sigma, coastWas, elapsed,
                         _n, _cfg.CoastIntervals, burn, coast, xs, us);
            ColdReferenceShift.Apply(xs, _n, burn, x0, _cfg.CoastIntervals, coast, keepEnd: _cfg.HasCatch);
            LastBranchFlips = AlignQuaternionBranch(xs, _n);
            _solver.Reseed(x0, xs, us, burn, trustRegion: _solver.TrustRegion, coastSigma: coast);
            _spreadAnchorTime = simNow;
        }
        else if (_solver.IterationCount > 0)
        {
            double[] xs = (double[])_solver.ReferenceX.Clone();
            double[] us = (double[])_solver.ReferenceU.Clone();
            // AFC_X_LIT_END_BOUND: the reference's burn under the bound as it stands now (the same states, flown sooner); _solver.Sigma while it is off.
            double sigmaRef = ApplyLitEndBound(simNow, 0.0) ? Math.Min(_solver.Sigma, _cfg.SigmaMax) : _solver.Sigma;
            ColdReferenceShift.Apply(xs, _n, sigmaRef, x0, 0, 0.0, keepEnd: _cfg.HasCatch);
            LastBranchFlips = AlignQuaternionBranch(xs, _n);
            _solver.Reseed(x0, xs, us, sigmaRef, trustRegion: _solver.TrustRegion);
        }

        var sw = System.Diagnostics.Stopwatch.StartNew();
        for (int i = 0; i < Math.Max(iterations, 1); i++)
            _solver.Iterate();
        double iterationMs = sw.Elapsed.TotalMilliseconds;
        LearnAdmmCost(iterationMs);
        // The coast the iterations chose, carried down with the clock to the next.
        if (_cfg.HasCoast)
            _ignitionAt = simNow + _solver.CoastSigma;

        // Accept against the WARM gate first. Only fall back to the looser cold gate once the iteration count says it has stopped improving, so a genuinely hard case still engages instead of converging forever. Finish does no solving here - the 0 budget means it runs the gates over what Iterate just produced.
        // STALLED ABOVE THE WARM GATE MEANS TOO FEW NODES, NOT "GOOD ENOUGH".
        //  The loose cold gate exists so a first plan is not refused outright, but handing the warm loop a plan it will reject is worse than not engaging - the whole point of handing over at the warm gate. the recorded run did exactly this three times: cold solve settles at 7.87 m against the 15 m cold gate, reports CONVERGED, and the warm loop then refuses that same plan fifteen times at 7.8 m before cold-restarting to do it again.
        //  The solver's own message says what is wrong - "needs more iterations, or more nodes" - and iterations have already stalled, so it is nodes. The caller can act on that; settling cannot.
        bool stalled = _coldIterations >= ColdStallIterations;
        int gatesBefore = _gateEvaluations;
        bool ok = Finish(x0, simNow, 0);
        // The gate this iteration reached, for the caller's judgement of whether it is still falling (ColdGates); one Finish refused before the gate counts as +infinity.
        _coldGates.Add(_gateEvaluations != gatesBefore ? LastGatedRatio : double.PositiveInfinity);
        // Judged on the SAME quantity the gate uses, or this asks a different question than the one that refused the plan.
        NeedsMoreNodes = !ok && stalled && LastGatedRatio > 1.0;

        // AFTER Finish, which overwrites both from the solver. The SOLVER's iteration count is useless here - StepCold re-anchors through Reseed before every iteration and Reseed zeroes IterationCount - so it read 1 no matter how many ran, and ColdStallIterations above could never be reached. Its solve time is likewise the time of a zero-iteration Finish, not of the work done.
        LastIterations = _coldIterations;
        LastSolveMs = iterationMs;

        // Back to flight accuracy for everything after this. The looser tolerance is only defensible while the answer is a seed for the next solve rather than a trajectory the vehicle is about to fly.
        if (ok)
            _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);

        // STUCK: a run of refused iterations - what the log shows as a defect of infinity, there being no accepted step to measure. Each refusal halves the trust region and the re-anchoring above carries it into the next iteration, so the run pins it at its floor, and the re-anchoring moves the reference's position but not its time: the vehicle flies on while nodes 1..n stay where the solve began, and the gap at interval 0 grows faster than a floor-sized step can close it. The 2026-10-13 moon_des retarget's third restart sat there from 338 m - 6x, then 12x the attitude tolerance at interval 0 - until its plan ran out 7 m over the pad.
        //  So it starts again: from the vehicle's state now, the trust region wide open, the price loose, and a seed made now - the plan resampled to this moment for a solve that started from the plan, a new straight line for one that did not.
        bool refused = _solver.Trace.Count == 0 || !_solver.Trace[^1].Accepted;
        _coldRefusedRun = refused ? _coldRefusedRun + 1 : 0;
        if (!ok && _coldRefusedRun >= StuckRefusals)
            RestartStuckSpreadSolve(x0, simNow);
        return ok;
    }

    /// <summary>Refused iterations in a row after which a spread solve is stuck and starts again; see StepCold. Six halvings bring the trust region from its widest to within a factor two of its floor.</summary>
    public int StuckRefusals { get; set; } = 6;

    /// <summary>Times a stuck spread solve has started again on this guidance. For the log.</summary>
    public int StuckRestarts { get; private set; }

    // Refused iterations in a row in the spread solve, whether it was seeded from the plan, and the note its last stuck restart left for the log.
    private int _coldRefusedRun;
    private bool _spreadFromPlan;
    private string _stuckNote;

    /// <summary>The note the last stuck restart left, once, then null. Read only while no solve is running.</summary>
    public string TakeStuckRestartNote()
    {
        string note = _stuckNote;
        _stuckNote = null;
        return note;
    }

    private void RestartStuckSpreadSolve(double[] x0, double simNow)
    {
        int refused = _coldRefusedRun;
        double trust = _solver.TrustRegion;
        double sigma = Math.Clamp(_solver.Sigma, _cfg.SigmaMin, _cfg.SigmaMax);
        bool fromPlan = _spreadFromPlan && HasPlan;
        double[] xs, us;
        double coast = CoastNow(simNow, _ignitionAt - simNow);
        if (fromPlan)
            BuildShiftedSeed(x0, simNow, sigma, out xs, out us, out _, coast);
        else
            BuildColdSeed(x0, _xf, sigma, out xs, out us, coast);
        BeginSpreadSolve(x0, _xf, xs, us, sigma, coast, simNow);
        _spreadFromPlan = fromPlan;
        StuckRestarts++;
        _stuckNote = $"COLD SOLVE STUCK: {refused} iterations refused in a row, trust region {trust:G2} - starting it again from the vehicle's state with the trust region wide open, " +
                     (fromPlan ? "re-seeded from the plan as of now" : "from a new straight line");
    }

    /// <summary>
    /// THE CATCH PROBE: a cold solve of this guidance from <paramref name="x0"/> with a burn of <paramref name="sigmaSeed"/> and a coast of <paramref name="coastSeed"/>, run
    /// here to the warm gate (StepCold, at most <paramref name="coldIterations"/>), then refined at the config's own price over the whole horizon, whatever the time to go
    /// (at most <paramref name="refineIterations"/>, to SCvx's step tolerance), and published through the warm gate. True only for a plan physical over ALL of it (every
    /// interval within the warm gate's tolerances, no far slack): a plan through the gate alone may brake on phantom force in its far tail, and the warm re-solves take
    /// that out as the horizon closes in, by lighting earlier.
    ///  WHY (2026-11-29, --catch-flown). A catch's corridor has two plans a warm re-solve keeps, both physical: one lit high that burns at the floor most of the way
    ///  down, one lit lower that brakes harder. From the hand-overs of the day's three catches, the flying loop's warm re-solves slid from the standby's plan to the
    ///  first (lit at 485-511 m, 23 s, 0.5-0.7 t over the mass floor; the flights lit at 532-548 m, burned 23.8 s and ran the header tank dry); this probe from the
    ///  hand-over state, seeded 8 and 10 s, finds the second inside the corridor as flown (14.0-14.6 s, lit at 353-364 m, 3.0-3.2 t over the floor), and the warm
    ///  re-solves keep it to the ignition. Unrefined, at the cold solve's price, the probe's plans carried 7-9.5 m of phantom position in their far tail (--probe-at-handover).
    /// </summary>
    /// <param name="pastDeadline">True once the probe's wall-clock share of the coast is spent (GuidanceWindow.TryDispatchStandbyCatchProbe: its wall budget spent, or cancelled by the hand-over): the solve gives up between iterations. Null for none.</param>
    public bool ProbeCold(double[] x0, double[] xf, double sigmaSeed, double coastSeed, double simNow, int coldIterations, int refineIterations, Func<bool> pastDeadline = null)
    {
        // Unpaced on the worker, and the pacing put back after, so a guidance kept from the probe paces any later cold solve as every other does.
        double pacing = ColdIterationIntervalS;
        ColdIterationIntervalS = 0.0;
        try
        {
            BeginCold(x0, xf, sigmaSeed, coastSeed, simNow);
            bool ok = false;
            for (int i = 0; i < Math.Max(coldIterations, 1) && !ok; i++)
            {
                if (pastDeadline?.Invoke() == true)
                {
                    Error = "out of time";
                    return false;
                }
                ok = StepCold(x0, simNow);
            }
            if (!ok)
                return false;
            return RefineProbe(x0, simNow, refineIterations, pastDeadline);
        }
        finally
        {
            ColdIterationIntervalS = pacing;
        }
    }

    private bool RefineProbe(double[] x0, double simNow, int refineIterations, Func<bool> pastDeadline)
    {
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);
        // The refined price over the whole plan: the stage reached and no horizon to loosen it (ApplyPricing).
        _pricingTimeToGo = 0.0;
        _pricingNearIntervals = 0;
        SetPricingStage(PricingStages);
        for (int i = 0; i < refineIterations; i++)
        {
            if (pastDeadline?.Invoke() == true)
            {
                Error = "out of time";
                return false;
            }
            ScvxIteration it = _solver.Iterate();
            if (it.Accepted && it.Step < _solver.StepTolerance)
                break;
            if (!it.Solved && _solver.TrustRegion <= _solver.TrustRegionMin * 1.001)
                break;
        }
        if (!Finish(x0, simNow, 0))
            return false;
        double whole = WholePlanDefect();
        ProbeWholeDefect = whole;
        return whole <= 1.0;
    }

    /// <summary>The published plan's worst defect over every interval as a multiple of the warm gate's tolerances, with no far slack and the gate's per-second rule (Finish): over 1, it brakes on phantom force somewhere. Against the solver's reference, which is the plan's right after Finish published it.</summary>
    private double WholePlanDefect()
        => _solver.WeightedDefect(_planX, DefectTolerances(false), _n - 2, 1.0, out _, out _, out _, GateReferenceIntervalS);

    /// <summary>The last ProbeCold's plan's worst defect over every interval as a multiple of the warm gate's tolerances, no far slack. For the log.</summary>
    public double ProbeWholeDefect { get; private set; } = double.NaN;

    // ------------------------------------------------------------------ THE FEASIBILITY-FIRST IGNITION

    /// <summary>
    /// THE FEASIBILITY-FIRST IGNITION'S SEARCH (IgnitionSearch, GuidanceWindow.StepIgnitionSearch), on THIS guidance's own problem - a guidance built for the search
    /// alone (sized as the plan flown's, its inputs), never the one flying: from <paramref name="from"/> (the plan flown, published, immutable) resampled to
    /// <paramref name="simNow"/> and re-anchored at <paramref name="x0"/>, each candidate coast pinned (CoastSigmaFixed), seeded from the last candidate's plan node for
    /// node with the plan's end kept, solved <paramref name="iterationsPerTest"/> SCvx iterations at the refined price over the whole plan (as the probe's refinement),
    /// published through the warm gate, and judged on physics alone (IgnitionSearch.Judge, its limits the catcher's numbers: IgnitionSearch.Limits.For). Started tests
    /// stop once <paramref name="wallBudgetMs"/> would be passed at the wall time a test has taken so far. The latest physical candidate's plan is left as this
    /// guidance's published plan (SearchedPlan); null when none was.
    /// </summary>
    public IgnitionSearch.Result SearchIgnition(Ksa6DofPlan from, double[] x0, double[] xf, double simNow, IgnitionSearch.Options options, int iterationsPerTest,
                                                double wallBudgetMs)
    {
        var clock = System.Diagnostics.Stopwatch.StartNew();
        SearchedPlan = null;
        LastSearchIterations = 0;
        _cfg.FirstGimbalAnchor = null;
        if (from == null || !_cfg.HasCoast || !from.HasCoast || from.Nodes != _n || from.CoastIntervals != _cfg.CoastIntervals || from.U.Length != _n * NU
            || x0 == null || x0.Length < NX || xf == null || xf.Length < NX - 1)
            return IgnitionSearch.Result.Nothing(double.NaN, "the plan flown does not fit the search's problem");
        CommitInputs();
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);
        ApplyTimeBudget(SubproblemBudgetMs, EscalatedBudgetMs);
        // AFC_X_COAST_ON_PATH: the search's candidates priced against bellyflop's plan as the standby's are (nothing while off).
        RefreshCoastPath(simNow);

        // The plan flown as of now: its coast and burn carried down with the clock, re-anchored at the craft, its end kept.
        double elapsed = SinceBase(simNow, from.SolveTime);
        double c0 = Math.Max(from.Coast - elapsed, 0.0);
        double endAt = from.SolveTime + from.Duration;
        double burn0 = Math.Clamp(from.Sigma - Math.Max(elapsed - from.Coast, 0.0), _cfg.SigmaMin, _cfg.SigmaMax);
        var xs = new double[_n * NX];
        var us = new double[_n * NU];
        ResamplePlan(from.X, from.U, from.Nodes, from.CoastIntervals, from.Sigma, from.Coast, elapsed, _n, _cfg.CoastIntervals, burn0, c0, xs, us);
        ColdReferenceShift.Apply(xs, _n, burn0, x0, _cfg.CoastIntervals, c0, keepEnd: _cfg.HasCatch);
        AlignQuaternionBranch(xs, _n);
        _xf = (double[])xf.Clone();
        FollowTargetHeight(xs);
        FollowTargetHorizontal(xs);
        _solver.Initialize(x0, _xf, xs, us, burn0, trustRegion: _solver.TrustRegionMax, coastSigmaSeed: c0);
        // The refined price over the whole plan, whatever the time to go (RefineProbe): the search judges the plan, not its first seconds.
        _pricingTimeToGo = 0.0;
        _pricingNearIntervals = 0;
        SetPricingStage(PricingStages);

        IgnitionSearch.Limits limits = IgnitionSearch.Limits.For(_solver.CatchValues, PositionDefectM, 2.0 * VelocityDefectMs);
        double[] seedX = xs, seedU = us;
        double seedSigma = burn0;
        Ksa6DofPlan best = null, earliestWorkable = null;
        // AFC_X_SEARCH_FALLBACK: the plans refused on the corridor alone, by coast, for the one the search falls back to (none kept while it is off).
        Dictionary<double, Ksa6DofPlan> corridorOnly = double.IsFinite(options.FallbackCorridorMax) ? new() : null;
        int last = (_n - 1) * NX, ign = _cfg.CoastIntervals * NX;

        int tests = 0;
        IgnitionSearch.Candidate Test(double coast) => TestSeeded(coast, cold: false);
        IgnitionSearch.Candidate TestCold(double coast) => TestSeeded(coast, cold: true);
        IgnitionSearch.Candidate TestSeeded(double coast, bool cold)
        {
            tests++;
            var testClock = System.Diagnostics.Stopwatch.StartNew();
            double burn;
            double[] x, u;
            if (cold)
            {
                // COLD (IgnitionSearch.Run's later tries): the coast flown out ballistic, then the burn at the plan's thrust ceiling, not the last candidate's plan.
                burn = ColdCeilingBurnS(x0, coast);
                BuildColdSeed(x0, _xf, burn, out x, out u, coast);
            }
            else
            {
                // The candidate's burn ends where the plan flown's does; never under half the last candidate's (or a second).
                burn = Math.Clamp(Math.Max(endAt - simNow - coast, 0.5 * Math.Max(seedSigma, 1.0)), _cfg.SigmaMin, _cfg.SigmaMax);
                x = (double[])seedX.Clone();
                u = (double[])seedU.Clone();
                ColdReferenceShift.Apply(x, _n, burn, x0, _cfg.CoastIntervals, coast, keepEnd: true);
            }
            AlignQuaternionBranch(x, _n);
            _cfg.CoastSigmaFixed = coast;
            _solver.Reseed(x0, x, u, burn, trustRegion: _solver.TrustRegionMax, coastSigma: coast);
            double leftMs = Math.Max(wallBudgetMs - clock.Elapsed.TotalMilliseconds, 1.0);
            bool ok = Finish(x0, simNow, iterationsPerTest, budgetMs: leftMs);
            LastSearchIterations += _solver.IterationCount;
            // The next candidate starts from this one's plan, whatever it found, unless the solve found nothing at all.
            if (Status is not (ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed))
            {
                seedX = (double[])_solver.ReferenceX.Clone();
                seedU = (double[])_solver.ReferenceU.Clone();
                seedSigma = _solver.Sigma;
            }
            if (!ok)
                return new IgnitionSearch.Candidate
                {
                    Coast = coast, Solved = false, Gate = LastGateRefusal ? LastGatedRatio : double.PositiveInfinity,
                    Why = LastGateRefusal && LastGatedRatio > 1.0 ? FormattableString.Invariant($"gate {LastGatedRatio:F2}x on {LastGatedDefectChannelName} at interval {LastGatedDefectNode}") : "no plan: " + Error,
                    Ms = testClock.Elapsed.TotalMilliseconds,
                    HullInsideM = LastKeepOutRefusalM,
                };
            Ksa6DofPlan p = _published;
            double[] px = p.X;
            double dx = px[last] - _xf[0], dy = px[last + 1] - _xf[1], dz = px[last + 2] - _xf[2];
            double dvx = px[last + 3] - _xf[3], dvy = px[last + 4] - _xf[4], dvz = px[last + 5] - _xf[5];
            var c = new IgnitionSearch.Candidate
            {
                Coast = coast, Solved = true, Gate = LastGatedRatio, Burn = p.Sigma, Whole = double.IsFinite(p.WholeDefect) ? p.WholeDefect : WholePlanDefect(),
                Phantom = _solver.IntegratedPhantom(px), Excess = p.CatchExcess,
                EndMassKg = px[last + Dynamics6Dof.IM], MassFloorKg = limits.MassFloorKg,
                EndMissM = Math.Sqrt(dx * dx + dy * dy + dz * dz), EndSpeedMissMs = Math.Sqrt(dvx * dvx + dvy * dvy + dvz * dvz),
                IgnitionHeightM = px[ign + 2],
                ReserveOver = _cfg.HasCatch ? ReserveOver(px, p.U) : double.NaN,
                ReserveShare = _cfg.HasCatch ? 1.0 - _cfg.PlanThrustCeilingShare : double.NaN,
            };
            c = c with { Why = IgnitionSearch.Judge(c, limits), ButCorridor = IgnitionSearch.JudgeButCorridor(c, limits), Ms = testClock.Elapsed.TotalMilliseconds };
            if (c.Physical && (best == null || coast > best.Coast))
                best = p;
            if (c.Workable && (earliestWorkable == null || coast < earliestWorkable.Coast))
                earliestWorkable = p;
            if (corridorOnly != null && c.CorridorOnly)
                corridorOnly[coast] = p;
            return c;
        }

        // Out of time once one more test, at the wall time the tests have taken so far, would pass the budget (asked before each test after the first).
        IgnitionSearch.Result result = IgnitionSearch.Run(c0, Test, options, () =>
        {
            int n = tests;
            return n > 0 && clock.Elapsed.TotalMilliseconds * (n + 1.0) / n > wallBudgetMs;
        }, TestCold);
        _cfg.CoastSigmaFixed = null;
        // None met the thrust reserve: the earliest workable plan (IgnitionSearch.Result.ReserveMet).
        if (best == null && result.Found && !result.ReserveMet)
            best = earliestWorkable;
        // AFC_X_SEARCH_FALLBACK: nothing physical; the corridor-only candidate the search fell back to, put in as a physical find's plan is.
        if (best == null && result.Found && result.Fallback && corridorOnly != null)
            best = corridorOnly.GetValueOrDefault(result.Coast);
        if (best != null)
            AdoptPlan(best);
        SearchedPlan = best;
        LastSearchMs = clock.Elapsed.TotalMilliseconds;
        return result;
    }

    /// <summary>
    /// A cold candidate's burn, s: the speed off the target after <paramref name="coast"/> s ballistic from <paramref name="x0"/>, taken out at the plan's thrust
    /// ceiling (PlanThrustShare of full thrust at the start's mass) less gravity; within the plan's burn bounds.
    /// </summary>
    private double ColdCeilingBurnS(double[] x0, double coast)
    {
        double g = Math.Abs(_dyn.Gz);
        double vx = x0[3] - _xf[3], vy = x0[4] - _xf[4], vz = x0[5] - g * Math.Max(coast, 0.0) - _xf[5];
        double m = x0[Dynamics6Dof.IM];
        double a = m > 0.0 ? _cfg.PlanThrustCeiling / m : 0.0;
        double net = Math.Max(a - g, 0.5);
        return Math.Clamp(Math.Sqrt(vx * vx + vy * vy + vz * vz) / net, _cfg.SigmaMin, _cfg.SigmaMax);
    }

    /// <summary>
    /// A catch's THRUST RESERVE as plan <paramref name="x"/>, <paramref name="u"/> uses it (IgnitionSearch.Candidate.ReserveOver): the worst over its burning nodes of
    /// its thrust over the ceiling (PlanThrustShare of full thrust) and its thrust acceleration over the acceleration limit there, as a share over each bound.
    /// </summary>
    private double ReserveOver(double[] x, double[] u)
    {
        double worst = double.NegativeInfinity;
        // THE SUBPROBLEM'S OWN CEILING (Scvx6DofConfig.PlanThrustCeiling, 2026-12-06 review, F31): the ceiling row lifts the share to 1.05 times the throttle floor
        //  where the floor is high; measured against the bare share here, a plan using the room the row gave it read as over the reserve, and the ignition search
        //  failed every candidate on it.
        double ceiling = _cfg.PlanThrustCeiling;
        int firstLimited = _cfg.AccelFirstNode(_n);
        for (int k = _cfg.CoastIntervals; k < _n; k++)
        {
            double t = u[k * NU + Dynamics6Dof.IT];
            if (ceiling > 0.0)
                worst = Math.Max(worst, t / ceiling - 1.0);
            double m = x[k * NX + Dynamics6Dof.IM];
            if (k >= firstLimited && m > 0.0)
            {
                double bound = _cfg.AccelBoundAt(k, _n);
                if (bound > 0.0)
                    worst = Math.Max(worst, t / (m * bound) - 1.0);
            }
        }
        return double.IsFinite(worst) ? worst : double.NaN;
    }

    /// <summary>The plan the last SearchIgnition found physical at the latest ignition, published on this guidance; null for none.</summary>
    public Ksa6DofPlan SearchedPlan { get; private set; }

    /// <summary>The last SearchIgnition's wall time, ms, and the SCvx iterations its tests ran: what the next search is sized on (IgnitionSearchRules.ExpectedWallS).</summary>
    public double LastSearchMs { get; private set; }
    public int LastSearchIterations { get; private set; }

    /// <summary>
    /// A search's plan (SearchIgnition's SearchedPlan, solved on a guidance sized as this one) put in as this guidance's plan, as if this guidance had published it:
    /// flown from its own node 0's time, and the plan the next re-solve carries on from (Update, Track), its own refused attempts dropped. False, and nothing changed,
    /// for a plan this guidance cannot fly (another node count, coast or control count), one over the thrust ceiling its re-solves are held to (HoldsThrust: none of
    /// them could start from it) or once the engine is lit. Only while the worker is idle.
    /// </summary>
    public bool AdoptPlan(Ksa6DofPlan plan)
    {
        if (plan == null || EngineLit || plan.Nodes != _n || plan.CoastIntervals != _cfg.CoastIntervals || plan.X.Length != _n * NX || plan.U.Length != _n * NU
            || !HoldsThrust(plan))
            return false;
        _planX = plan.X;
        _planU = plan.U;
        _planSigma = plan.Sigma;
        _planCoast = plan.Coast;
        _solveTime = plan.SolveTime;
        if (_cfg.HasCoast)
            _ignitionAt = plan.SolveTime + plan.Coast;
        _workX = [];
        _workU = [];
        _workTime = double.NegativeInfinity;
        _consecutiveFailures = 0;
        if (!ReferenceEquals(plan, _published))
        {
            _publishedBefore = _published;
            _published = plan;
        }
        Error = "";
        return true;
    }

    /// <summary>
    /// Accept the current cold plan against the LOOSE gate. Last resort, for when there are no more nodes to add: an imperfect plan the loop may refuse still beats no plan at all on a vehicle that is already falling.
    /// </summary>
    public bool AcceptCold(double[] x0, double simNow) => Finish(x0, simNow, 0, cold: true);

    /// <summary>
    /// Set when a cold solve has stopped improving while still above the warm gate.
    /// The caller should give it more nodes rather than accept the plan or restart at the same count - both of those just repeat the same solve.
    /// </summary>
    public bool NeedsMoreNodes { get; private set; }

    /// <summary>
    /// Iterations after which a spread cold solve is judged to have stopped improving.
    /// Generous, because spread iterations are cheap - the cost is bounded per FRAME, not in total.
    /// </summary>
    public int ColdStallIterations { get; set; } = 12;

    /// <summary>
    /// The warm gate's ratio after each iteration of the spread cold solve in progress, in order (+infinity for one refused before the gate). What NeedsMoreNodes does not
    /// ask, whether the gate is still falling, the caller can (a catch's standby: CatchApproachRules.ColdGateStillFalling). Read it only while the worker is idle.
    /// </summary>
    public IReadOnlyList<double> ColdGates => _coldGates;

    private readonly List<double> _coldGates = new();
    private int _gateEvaluations;

    /// <summary>
    /// Sim-time gap between iterations of a spread cold solve, in seconds.
    ///  Sets how the cold solve FEELS, not how long it takes. At 0.25 s the measured three-to-four-iteration cold solve lands across about a second, as four short hitches separated by fifteen normal frames, instead of four consecutive heavy frames that merge into one visible freeze.
    ///  The cost of waiting is that the vehicle falls further before the plan is flyable - about 4 m/s of accumulated descent per second on Earth. That is absorbed rather than wasted, because every iteration re-anchors node 0 at the measured state, so the extra fall changes the problem slightly rather than invalidating the work.
    /// </summary>
    public double ColdIterationIntervalS { get; set; } = 0.25;

    /// <summary>
    /// SCS tolerance for the cold solve, looser than the flight one.
    ///  A cold solve is looking for a STARTING POINT, and the warm loop refines it ten times a second afterwards, so solving each subproblem to flight accuracy is work spent on a trajectory that is about to be replaced. Measured on the log the recorded run entry at 10 nodes: 1e-4 peaks at 20 ms per iteration, 3e-4 at 17 ms, 1e-3 at 15 ms.
    ///  3e-4 rather than 1e-3, and the reason is a floor rather than a preference: at 5 nodes, 1e-3 does not converge at all - 40 iterations and 207 m of defect, while 3e-4 lands in 6 iterations with 0.59 m. A small problem has less redundancy to absorb a sloppy solve, and the node ladder is heading that way, so the tolerance has to be safe at the SMALL end rather than optimal at the large one.
    ///  Restored to the flight tolerance the moment the plan hands over, because from then on the answer is flown rather than refined.
    /// </summary>
    public double ColdSubproblemEps { get; set; } = 3e-4;

    private double _lastColdIterationS;
    private int _coldIterations;
    private readonly System.Diagnostics.Stopwatch _wallClock = System.Diagnostics.Stopwatch.StartNew();

    /// <summary>
    /// How far the vehicle is from where its own plan says it should be, right now.
    ///  This is the number that decides whether a WARM start is still worth having. A warm start is an advantage only while the vehicle is near its plan; past some drift the stale plan is a WORSE seed than a straight line from the current state, because the straight line is at least self-consistent while the stale one asserts a trajectory the vehicle is no longer on. At that point re-solving from it is paying to use a bad guess.
    /// </summary>
    public double PlanDriftM { get; private set; }

    /// <summary>
    /// The first sim time from <paramref name="now"/> at which <paramref name="plan"/> asks for an attitude more than <paramref name="maxAngleRad"/> from <paramref name="state"/>'s (the attitude flown now), read every <paramref name="stepS"/> along the plan (slerped between nodes, as MatchesHandoffAttitude); +infinity when it never does. The hand-overs to touchdown guidance are taken a little before it (SixDofStandby's TURN-AWAY): until then the mode flying the craft holds the attitude the plan wants.
    /// </summary>
    internal static double TurnAwayTime(Ksa6DofPlan plan, double[] state, double now, double maxAngleRad, double stepS = 0.1)
    {
        if (plan == null || plan.Nodes < 2 || state == null || state.Length < NX)
            return double.PositiveInfinity;
        double stateNorm = 0.0;
        for (int i = 0; i < 4; i++) stateNorm += state[IQ + i] * state[IQ + i];
        stateNorm = Math.Sqrt(stateNorm);
        if (!(stateNorm > 0.0))
            return double.PositiveInfinity;
        double cosHalf = Math.Cos(maxAngleRad / 2.0);
        Span<double> target = stackalloc double[4];
        for (double t = Math.Max(now - plan.SolveTime, 0.0); t < plan.Duration; t += Math.Max(stepS, 0.01))
        {
            (int k, double f) = plan.Locate(t);
            int a = k * NX, b = a + NX;
            Slerp(plan.X.AsSpan(a + IQ, 4), plan.X.AsSpan(b + IQ, 4), f, target);
            double dot = 0.0;
            for (int i = 0; i < 4; i++) dot += target[i] * state[IQ + i];
            if (Math.Abs(dot) < stateNorm * cosHalf)
                return plan.SolveTime + t;
        }
        return double.PositiveInfinity;
    }

    internal static bool MatchesHandoffAttitude(Ksa6DofPlan plan, double[] state, double now,
                                                double maxAngleRad, double maxRateRadS)
    {
        double elapsed = now - plan.SolveTime;
        if (!(elapsed >= 0.0 && elapsed < plan.Duration) || plan.Nodes < 2)
            return false;

        (int k, double f) = plan.Locate(elapsed);
        int a = k * NX;
        int b = a + NX;
        Span<double> target = stackalloc double[4];
        Slerp(plan.X.AsSpan(a + IQ, 4), plan.X.AsSpan(b + IQ, 4), f, target);

        double dot = 0.0;
        double stateNorm2 = 0.0;
        for (int i = 0; i < 4; i++)
        {
            dot += target[i] * state[IQ + i];
            stateNorm2 += state[IQ + i] * state[IQ + i];
        }
        if (!(Math.Abs(dot) >= Math.Sqrt(stateNorm2) * Math.Cos(maxAngleRad / 2.0)) || !(stateNorm2 > 0.0))
            return false;

        // Model angular velocities are expressed in body axes.
        double rateError2 = 0.0;
        for (int i = Dynamics6Dof.IW; i < Dynamics6Dof.IM; i++)
        {
            double error = (1.0 - f) * plan.X[a + i] + f * plan.X[b + i] - state[i];
            rateError2 += error * error;
        }
        return rateError2 <= maxRateRadS * maxRateRadS;
    }

    /// <summary>Distance from the vehicle to the plan's prediction for right now.</summary>
    public double MeasureDrift(double[] x0, double simNow)
    {
        // The PUBLISHED plan, not the solve's working fields: this is called from the sim thread every frame, including while a solve is in flight. Reading _planSigma and _solveTime separately would pair a new burn time with an old anchor and report drift that is an artefact of the read, not of the vehicle.
        Ksa6DofPlan plan = _published;
        if (plan == null) return double.PositiveInfinity;
        // The plan Command flies: a delay-compensated plan that has landed early starts at its SolveTime.
        plan = FlyingPlanAt(plan, simNow);
        double t = Math.Max(0.0, simNow - plan.SolveTime);
        (int k, double f) = plan.Locate(t);
        double dt = plan.IntervalDt(k);
        int k1 = Math.Min(k + 1, plan.Nodes - 1);
        Span<double> position = stackalloc double[3];
        Span<double> velocity = stackalloc double[3];
        PlanStateInterpolation.SamplePositionVelocity(plan.X, k, k1, f, dt, position, velocity);
        double d = 0.0;
        for (int i = 0; i < 3; i++)
        {
            double delta = position[i] - x0[i];
            d += delta * delta;
        }
        PlanDriftM = Math.Sqrt(d);
        return PlanDriftM;
    }

    private double[] _xf = [];

    /// <summary>An interval shorter than this, s, is resampled with its node velocities blended (ResamplePlan).</summary>
    private const double ShortIntervalS = 0.02;

    /// <summary>
    /// Samples a plan onto a new grid of <paramref name="nodes"/> nodes that starts <paramref name="elapsed"/> seconds into it, <paramref name="dtNew"/> seconds apart.
    /// Position and velocity come from one cubic segment per interval, the other channels are blended linearly.
    /// </summary>
    /// <summary>
    /// With a coast on either plan: the new grid's node times are its own phases' (Scvx6DofSolver.NodeTime), and each is read off the old plan on its own side of ignition - a burn node from the old burn, a coast node from the old coast - so neither is blended across the engine's step.
    /// </summary>
    private static void ResamplePlan(double[] planX, double[] planU, int planNodes, int planCoastIntervals, double planSigma, double planCoast,
                                     double elapsed, int nodes, int coastIntervals, double sigmaNew, double coastNew, double[] xs, double[] us)
    {
        var old = new Ksa6DofPlan(planX, planU, planSigma, 0.0, planNodes, planCoast, planCoastIntervals);
        int nuOld = planU.Length / Math.Max(planNodes, 1), nuNew = us.Length / Math.Max(nodes, 1);
        for (int k = 0; k < nodes; k++)
        {
            bool burnSide = k >= coastIntervals;
            // Clamped at the old plan's END. Only reachable when the new horizon runs past what the old plan covered - SigmaMin or MinimumBurnTime holding sigma up late in a descent, or a warm restart seeding a longer burn. The old plan has nothing to say beyond its terminal node and holding the target is the honest answer; on the normal path t_k lands exactly on the old plan's sigma at k = n-1 and this never binds.
            double t = Math.Clamp(elapsed + Scvx6DofSolver.NodeTime(k, nodes, coastIntervals, sigmaNew, coastNew), 0.0, Math.Max(old.Duration, 0.0));
            if (planCoastIntervals > 0)
                t = burnSide ? Math.Max(t, planCoast) : Math.Min(t, planCoast);
            int i0;
            double a;
            if (t >= old.Duration)
            {
                i0 = planNodes - 2;
                a = 1.0;
            }
            else
                (i0, a) = old.Locate(t, burnSide);
            int i1 = Math.Min(i0 + 1, planNodes - 1);
            double dtOld = Math.Max(old.IntervalDt(i0), 1e-9);

            // On an interval of almost no time - a coast that has shrunk to nothing - the cubic's velocity divides the nodes' spacing by it: the node velocities are blended instead, or the seed carries speeds of 10^6 m/s into the air model.
            PlanStateInterpolation.SamplePositionVelocity(planX, i0, i1, a, dtOld,
                xs.AsSpan(k * NX, 3), xs.AsSpan(k * NX + Dynamics6Dof.IV, 3), useNodeVelocities: dtOld < ShortIntervalS);
            for (int i = IQ; i < NX; i++)
                xs[k * NX + i] = planX[i0 * NX + i] * (1.0 - a) + planX[i1 * NX + i] * a;
            // Each plan at its own control count: a craft that lost a fin since keeps the controls both have.
            for (int j = 0; j < Math.Min(nuOld, nuNew); j++)
                us[k * nuNew + j] = planU[i0 * nuOld + j] * (1.0 - a) + planU[i1 * nuOld + j] * a;

            // THE DOUBLE COVER, between the two nodes being blended. q and -q are the same rotation, so a sign disagreement across the bracket interpolates through zero and comes back as a garbage attitude once normalised.
            // Adjacent nodes of a solved plan are normally on one branch, but nothing enforces it and the failure would be silent.
            double dot = 0.0;
            for (int i = 0; i < 4; i++)
                dot += planX[i0 * NX + IQ + i] * planX[i1 * NX + IQ + i];
            if (dot < 0.0)
                for (int i = 0; i < 4; i++)
                    xs[k * NX + IQ + i] = planX[i0 * NX + IQ + i] * (1.0 - a)
                                        - planX[i1 * NX + IQ + i] * a;

            // Blending two unit quaternions gives a shorter one, and the solver's own norm constraint is linearised about the reference - a non-unit reference biases that row rather than merely being imprecise.
            Normalize(xs.AsSpan(k * NX + IQ, 4));
        }
    }

    /// <summary>
    /// Seed this guidance from ANOTHER one's plan, resampled onto this node count.
    /// Used when the node schedule steps down: the node count is fixed at construction (it sizes the frozen sparsity pattern), so a change means a new solver, and a new solver would otherwise start cold.
    ///  What survives the transition and what does not is the whole point:
    ///  Unavailable - the ADMM iterate. ScsWorkspace length-checks its stored x/y/s against the new problem dimensions and discards them, so this cannot be carried across however much we would like it to.
    ///  Current - the reference TRAJECTORY, which is the seed that actually matters.
    ///   It is just a time series, so it resamples by interpolation. It is what keeps the cold solve feasible (see the trust-region note in Plan) and what stops the plan jumping on the transition cycle.
    ///  The transition solve is therefore ADMM-cold but trajectory-warm, and it happens at the SMALLER node count, where a solve is cheap anyway - measured p50 4 ms at N=30 against 13 ms at N=80.
    /// </summary>
    /// <summary>
    /// JUDGED AT THE WARM GATE, not the cold one, for the same reason StepCold is.
    /// A node step accepted at the loose cold tolerance commits a plan that the warm loop will then reject on every single cycle: the recorded run stepped 50 -> 30 nodes with 1.13 m of defect, passed the 15 m cold gate, and every cycle afterwards read "no solve this cycle" against the 1 m warm gate while the vehicle flew an ageing open-loop plan.
    ///  The coarser rung is an OPTIMISATION - it exists to make solves cheaper. If it cannot produce a plan the loop will actually fly, declining the step and staying at the finer count costs only solve time, which is the thing the step was trying to save. That is the right way round.
    /// </summary>
    /// <param name="targetAltM">The height of the centre of mass at the end of the plan, measured now. The rest of the terminal state stays the previous one. The centre of mass climbs in the craft as the propellant drains, so the height from the first solve of a long descent is too low at its end. NaN keeps the previous height.</param>
    public bool SeedFrom(Ksa6DofGuidance prev, double[] x0, double simNow, int maxIterations = 5, double targetAltM = double.NaN)
    {
        // ONE MOMENT AT WHICH THE MODEL CAN CHANGE, and it is here, before anything reads it. Deliberately not inside Finish: a single Update can call Finish twice (the wide-trust-region retry), and committing between them would let the retry run against a different model than the attempt it is retrying.
        CommitInputs();
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);

        if (prev == null || !prev.HasPlan)
            return false;

        // The new plan starts where the vehicle is now on the old one and keeps its terminal time, so the transition is a resample of the remaining trajectory.
        var xs = new double[_n * NX];
        var us = new double[_n * NU];
        double elapsed = Math.Max(0.0, simNow - prev._solveTime);
        // The coast and its lock carry across; a plan rebuilt without a coast (once lit) takes the burn alone.
        EngineLit = prev.EngineLit;
        LitAggression = prev.LitAggression;
        // This guidance is not handed out yet, so its lit ceiling goes in now, before the solve below (CommitInputs ran before the flag came across).
        _solveBeganLit = _engineLit;
        ApplyLitShare();
        _lockedIgnition = prev._lockedIgnition;
        _searchedIgnitionAt = prev._searchedIgnitionAt;
        _ignitionCapArmed = prev._ignitionCapArmed;
        _earliestIgnitionAt = prev._earliestIgnitionAt;
        _earliestEndAt = prev._earliestEndAt;
        // The end promised at ignition and the re-commit's count carry across (AFC_X_LIT_FIXED_TIME, AFC_X_LIT_END_ANCHOR; NaN and nothing with both off), so a rebuilt
        // guidance keeps the end and does not commit afresh on its first plan.
        _committedEndAt = prev._committedEndAt;
        _pinnedRefusals = prev._pinnedRefusals;
        _freeSigmaNext = prev._freeSigmaNext;
        // AFC_X_LIT_END_BOUND: the bound's anchor and its state carry across, so a rebuild is held to it too (all NaN, null and nothing while it is off). Whether
        // the bound is applied does not: this guidance's own burn-time bounds are the setup's until ApplyLitEndBound below.
        _planAtIgnition = prev._planAtIgnition;
        _boundAnchorAt = prev._boundAnchorAt;
        _boundAnchoredAt = prev._boundAnchoredAt;
        _boundTargetX = prev._boundTargetX;
        _boundTargetY = prev._boundTargetY;
        _boundSite = prev._boundSite;
        _siteMark ??= prev._siteMark;
        _boundLetGo = prev._boundLetGo;
        _boundTargetMovedM = prev._boundTargetMovedM;
        _boundRefusals = prev._boundRefusals;
        _boundWideRetry = prev._boundWideRetry;
        // AFC_X_COAST_ON_PATH: a standby's rebuild keeps the path its coast is priced against (nothing while off).
        _coastPath ??= prev._coastPath;
        RefreshCoastPath(simNow);
        // A probe's NO LATER TOUCHDOWN carries across a rebuild with the anchor it is on (SetEndCap).
        if (prev._cfg.EndGrowthCapS >= 0.0 && !(_cfg.EndGrowthCapS >= 0.0))
            SetEndCap(prev._cfg.EndGrowthCapS, prev.EndCapUntilIgnition);
        double intoBurn = Math.Max(elapsed - prev._planCoast, 0.0);
        double coast = _cfg.HasCoast ? CoastNow(simNow, prev._planCoast - elapsed) : 0.0;
        if (!FixedTime)
        {
            KeepSigmaMinUnder(prev._planSigma - intoBurn);
            KeepEndNoLater(simNow, coast);
            // AFC_X_LIT_END_BOUND: a rebuild ends no later than the bound allows now (nothing while it is off).
            ApplyLitEndBound(simNow, coast);
        }
        double sigma = Math.Min(Math.Max(_cfg.SigmaMin, prev._planSigma - intoBurn), _cfg.SigmaMax);
        // A rebuild without a coast reads the old plan from its burn on.
        double from = _cfg.HasCoast ? elapsed : Math.Max(elapsed, prev._planCoast);
        ResamplePlan(prev._planX, prev._planU, prev._n, prev._cfg.CoastIntervals, prev._planSigma, prev._planCoast, from,
                     _n, _cfg.CoastIntervals, sigma, coast, xs, us);

        // Node 0 is the measured state exactly, for the same reason as in Plan: the equality and the trust region leave no slack there at all. The rest moves with it, as in BuildShiftedSeed, so the resampled plan is not refused for the jump from the vehicle to where the old plan thought it would be.
        ColdReferenceShift.Apply(xs, _n, sigma, x0, _cfg.CoastIntervals, coast, keepEnd: _cfg.HasCatch);
        LastBranchFlips = AlignQuaternionBranch(xs, _n);

        _xf = (double[])prev._xf.Clone();
        if (double.IsFinite(targetAltM))
        {
            // The resampled plan ends on the previous height. Its last node moves with the target, and the nodes before it by their share of the plan time, so the seed still ends on the terminal state that the solver pins.
            double shift = targetAltM - _xf[2];
            for (int k = 1; k < _n; k++)
                xs[k * NX + 2] += shift * k / (_n - 1);
            _xf[2] = targetAltM;
        }
        if (FixedTime) PinSigma(sigma);
        // A rebuild continues a refinement: the stage the previous guidance had reached, not a rough start, at this horizon.
        _pricingTimeToGo = sigma + coast;
        SetPricingStage(prev.PricingStage);
        _solver.Initialize(x0, _xf, xs, us, sigma, coastSigmaSeed: coast);
        return Finish(x0, simNow, maxIterations);
    }

    /// <summary>
    /// Put every node of a seed on the same quaternion BRANCH as node 0, and report how many had to be flipped.
    ///  q and -q are the same rotation - the double cover - so a measured attitude is only defined up to sign, and nothing physical distinguishes the two. The COLLOCATION DEFECT does distinguish them, because it is arithmetic on the components: the trapezoid across an interval whose ends sit on opposite branches sees a jump of up to 2 in a component that never moved.
    ///  That is precisely the failure in the recorded run. Three frames as the vehicle rotated through qw = 0:
    ///  t+3.92   qw +0.000009  qx +0.68365  qz -0.72981    defect    0.2 m t+3.93   qw +0.000027  qx -0.68301  qz +0.73041    defect    0.2 m t+3.95   qw +0.000066  qx -0.68235  qz +0.73102    defect 3548.0 m The vehicle did not move; the REPRESENTATION flipped. Node 0 was then re-anchored to the flipped measurement while nodes 1..N still carried the old branch from the shifted plan, and the defect at interval 0 came out as 1.47 - which is 0.73041 - (-0.72897), the antipodal gap and nothing else. Every subsequent cycle re-anchored the same way, so it could not self-correct:
    /// fifteen refusals, then a cold restart, which repaired it only because BuildColdSeed goes through Slerp and Slerp already takes the short way round.
    ///  NODE 0 IS NEVER TOUCHED. It is the measurement, and the measurement is not ours to rewrite; the plan is. Walking forward from it flips the plan onto the measurement's branch while preserving the plan's own internal continuity, so the anchor stays exact and the trajectory stays smooth. On a seed that is already consistent - the overwhelmingly common case - this does nothing at all.
    /// </summary>
    private static int AlignQuaternionBranch(double[] traj, int n)
    {
        int flips = 0;
        for (int k = 1; k < n; k++)
        {
            int q = k * NX + Dynamics6Dof.IQ, p = (k - 1) * NX + Dynamics6Dof.IQ;
            double dot = traj[q] * traj[p] + traj[q + 1] * traj[p + 1]
                       + traj[q + 2] * traj[p + 2] + traj[q + 3] * traj[p + 3];
            if (dot >= 0.0)
                continue;
            for (int i = 0; i < 4; i++) traj[q + i] = -traj[q + i];
            flips++;
        }
        return flips;
    }

    /// <summary>
    /// Nodes whose quaternion branch had to be flipped to match the vehicle on the last seed build. Non-zero means the double cover was about to inject a
    /// fictitious defect - see <see cref="AlignQuaternionBranch"/>. Diagnostic only.
    /// </summary>
    public int LastBranchFlips { get; private set; }

    private static void Normalize(Span<double> q)
    {
        double m = Math.Sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        if (m < 1e-12) { q[0] = 1.0; q[1] = q[2] = q[3] = 0.0; return; }
        for (int i = 0; i < 4; i++) q[i] /= m;
    }

    /// <summary>
    /// Constrain sigma to a single value. A hair of slack either side rather than an exact equality: SigmaMin == SigmaMax to the last bit is a knife-edge for the solver's feasibility check, and costs nothing to avoid.
    /// </summary>
    private void PinSigma(double sigma)
    {
        _cfg.SigmaMin = sigma * (1.0 - 1e-9);
        _cfg.SigmaMax = sigma * (1.0 + 1e-9);
    }

    /// <summary>
    /// Cold solve with a search over burn time, mirroring Gfold's bracket. Each sample warm-starts from the previous one rather than starting cold, so the sweep costs far less than N independent solves.
    ///  Selection is by MERIT among samples that are actually PHYSICAL (defect within tolerance) - a shorter burn that only "wins" because it failed to converge is not a win.
    /// </summary>
    public bool PlanSearch(double[] x0, double[] xf, double sigmaGuess, double simNow,
                           int samples = 5, int iterationsPerSample = 20)
    {
        double lo = Math.Max(sigmaGuess * 0.6, 1.0);
        double hi = Math.Max(sigmaGuess * 1.8, lo + 1.0);

        double[] bestX = null, bestU = null;
        double bestSigma = 0.0, bestMerit = double.PositiveInfinity;
        bool seeded = false;
        SearchLog = "";

        for (int i = 0; i < samples; i++)
        {
            double sigma = samples == 1 ? sigmaGuess : lo + (hi - lo) * i / (samples - 1);
            PinSigma(sigma);

            if (!seeded)
            {
                if (!Plan(x0, xf, sigma, simNow, iterationsPerSample))
                {
                    SearchLog += $"{sigma:F1}s fail  ";
                    continue;
                }
                seeded = true;
            }
            else
            {
                _solver.Reseed(x0, _planX, _planU, sigma, trustRegion: _solver.TrustRegionMax);
                if (!Finish(x0, simNow, iterationsPerSample, cold: true))
                {
                    SearchLog += $"{sigma:F1}s fail  ";
                    continue;
                }
            }

            double merit = _solver.Cost;
            SearchLog += $"{sigma:F1}s J={merit:F4}  ";
            if (merit < bestMerit)
            {
                bestMerit = merit;
                bestSigma = sigma;
                bestX = (double[])_planX.Clone();
                bestU = (double[])_planU.Clone();
            }
        }

        if (bestX == null)
        {
            Error = "burn-time search found no physical plan: " + SearchLog;
            return false;
        }

        _planX = bestX;
        _planU = bestU;
        _planSigma = bestSigma;
        _published = new Ksa6DofPlan(bestX, bestU, bestSigma, simNow, _n) { CatchExcess = _solver.CatchExcessOf(bestX) };
        _solveTime = simNow;
        PinSigma(bestSigma);
        Error = "";
        return true;
    }

    /// <summary>What the burn-time search tried and what it cost, for the readout.</summary>
    public string SearchLog { get; private set; } = "";

    /// <summary>
    /// One MPC step: re-solve from the live state. The previous solution, shifted forward, seeds it - that is what keeps the warm start good and the solve at ~33 ms - but the ANSWER is anchored at the vehicle by the initial-state equality, not at the shifted seed.
    /// </summary>
    /// <param name="maxIterations">
    /// SCvx iterations per cycle. This budget limits refinement work after the first usable update and preserves time for the simulation step.
    /// </param>
    public bool Update(double[] x0, double simNow, int maxIterations = 5)
    {
        if (TouchdownSwitches.LitEndBound)
            return UpdateLitEndBound(x0, simNow, maxIterations);
        if (!TouchdownSwitches.LitFixedTime)
            return UpdateCore(x0, simNow, maxIterations, pinLitEnd: false);
        // Both set: S4's pin, and the bound never acts (TouchdownSwitches.LitEndBound), said once a flight.
        if (EngineLit && !double.IsNaN(TouchdownSwitches.LitEndBoundSlipS))
            TouchdownSwitches.FirstAct(TouchdownSwitches.Act.LitEndBound,
                "LIT END BOUND OFF: AFC_X_LIT_END_BOUND is set with AFC_X_LIT_FIXED_TIME, whose pin wins; the bound does nothing");

        // AFC_X_LIT_FIXED_TIME (S4, an experiment): once lit, every re-solve ends where the first plan published lit promised (the burn pinned to it, UpdateCore). Two
        // pinned re-solves refused in a row let the next one choose its burn once, and the end is re-committed to what that plan promises.
        if (!EngineLit)
        {
            _committedEndAt = double.NaN;
            _pinnedRefusals = 0;
            _freeSigmaNext = false;
        }
        bool lit = !FixedTime && EngineLit && HasPlan && double.IsFinite(_committedEndAt);
        bool free = lit && _freeSigmaNext;
        double endWas = _committedEndAt;
        bool ok = UpdateCore(x0, simNow, maxIterations, pinLitEnd: lit && !free);
        if (!lit)
            return ok;
        if (free)
        {
            // One free re-solve: its end is the new promise if it published; refused, the old promise stands and two more pinned refusals are needed again.
            _freeSigmaNext = false;
            _pinnedRefusals = 0;
            if (ok)
            {
                _committedEndAt = _solveTime + _planCoast + _planSigma;
                TouchdownSwitches.Note(FormattableString.Invariant(
                    $"TF RECOMMIT {_committedEndAt - endWas:+0.00;-0.00} s (AFC_X_LIT_FIXED_TIME): two pinned re-solves refused, a free one published, its end {_committedEndAt - simNow:F2} s from now is the end from here"));
            }
            return ok;
        }
        // The last LateSigmaS of the promised burn flies free (LitEndHolds): its refusals are not the pin's, and lead to no re-commit.
        if (!_lastUpdatePinned)
        {
            _pinnedRefusals = 0;
            return ok;
        }
        _pinnedRefusals = ok ? 0 : _pinnedRefusals + 1;
        if (_pinnedRefusals >= 2)
            _freeSigmaNext = true;
        return ok;
    }

    /// <summary>
    /// Update with AFC_X_LIT_END_BOUND (S12, an experiment): UpdateCore, whose free burn time is held under the lit end bound (ApplyLitEndBound); before it, a landing
    /// target moved off the anchor's lets the bound go until its first plan (NoteLitEndBoundTarget); after it, LitEndBound.RefusalsToReanchor bounded re-solves refused
    /// in a row let it go too (LetGoLitEndBoundOnRefusals): the next re-solve is free, with the wide-trust-region retry, and the plan published re-anchors it.
    /// Refusals of re-solves the bound did not hold (the last LateSigmaS, or let go) count for nothing.
    /// </summary>
    private bool UpdateLitEndBound(double[] x0, double simNow, int maxIterations)
    {
        if (!EngineLit)
        {
            _boundAnchorAt = double.NaN;
            _boundLetGo = LitEndLetGo.None;
            _boundRefusals = 0;
            _boundWideRetry = false;
        }
        else
            NoteLitEndBoundTarget(null);
        // The free re-solve after the bound was let go on refusals gets the wide retry (UpdateCore: only the first two failures in a row do), still carrying on from
        // the refused attempt; the cycles after it fail fast as before.
        if (_boundWideRetry)
        {
            _boundWideRetry = false;
            if (_boundLetGo == LitEndLetGo.Refusals && _consecutiveFailures > 1)
                _consecutiveFailures = 1;
        }
        // UpdateCore sets it once it has a plan to re-solve; one it returns without is no bounded refusal.
        _lastUpdateBounded = false;
        bool ok = UpdateCore(x0, simNow, maxIterations, pinLitEnd: false);
        if (!_lastUpdateBounded)
        {
            _boundRefusals = 0;
            return ok;
        }
        _boundRefusals = ok ? 0 : _boundRefusals + 1;
        if (_boundRefusals >= LitEndBound.RefusalsToReanchor)
            LetGoLitEndBoundOnRefusals();
        return ok;
    }

    /// <summary>
    /// AFC_X_CYCLE_MS (S6, an experiment): the warm re-solve's wall budget, ms, in place of CycleBudgetMs, never under it (a smaller one would only cut the one iteration
    /// short; 2026-12-11 review, S6-5); CycleBudgetMs while it is unset.
    /// </summary>
    private double CycleMs => TouchdownSwitches.CycleMs > 0.0 ? Math.Max(TouchdownSwitches.CycleMs, CycleBudgetMs) : CycleBudgetMs;

    /// <summary>The recovery cycle's budget (RecoveryCycleBudgetMs), never under AFC_X_CYCLE_MS's while that is set.</summary>
    private double RecoveryMs => TouchdownSwitches.CycleMs > 0.0 ? Math.Max(RecoveryCycleBudgetMs, CycleMs) : RecoveryCycleBudgetMs;

    /// <summary>
    /// Update's re-solve. <paramref name="pinLitEnd"/> (AFC_X_LIT_FIXED_TIME): the burn pinned to end at CommittedEndAt while more than LateSigmaS of it is left
    /// (LitEndHolds), free under that.
    /// </summary>
    private bool UpdateCore(double[] x0, double simNow, int maxIterations, bool pinLitEnd)
    {
        if (!HasPlan)
            return false;

        // ONE MOMENT AT WHICH THE MODEL CAN CHANGE, and it is here, before anything reads it. Deliberately not inside Finish: a single Update can call Finish twice (the wide-trust-region retry), and committing between them would let the retry run against a different model than the attempt it is retrying.
        CommitInputs();
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);


        // Bounded worst case from here on: this runs inside the guidance loop.
        ApplyTimeBudget(SubproblemBudgetMs, EscalatedBudgetMs);
        // AFC_X_COAST_ON_PATH: the flying loop never prices the coast against bellyflop's plan; only the standby under it does (nothing while off).
        ClearCoastPath();

        // SIGMA FIRST, because the seed is stretched onto it rather than shifted by whole nodes - BuildShiftedSeed needs the horizon it is resampling to.
        //  FIXED TIME: count the COMMITTED burn time down rather than letting the solver re-choose it every cycle. Re-choosing is what made successive plans change shape instead of merely advancing, and it is what let the regularisers stretch sigma to make themselves cheaper.
        // AFTER A REFUSAL, CARRY ON FROM THE LAST ATTEMPT, as Track does: a refused re-solve's iterations are kept, and the next one starts from where it stopped, shifted to now and re-anchored at the measured state, in the trust region it reached. Seeded again from the published plan each cycle, every attempt started from the same ever older plan with the same few iterations and stopped at the same mismatch: a Starship's re-solves were refused 15 times in a row at 1.2 to 1.6 m against the 1 m gate, with the craft 1 m off its plan, and the restart that followed never converged (2026-11-24). A published plan is the newest again (_workTime is not past _solveTime), so a healthy loop is unchanged.
        //  With the end promised at ignition pinned (AFC_X_LIT_FIXED_TIME) it carries on too: the attempt was solved on the same pinned end, and the pin, not the
        //  attempt, sets the burn below. Seeding each pinned attempt from the published plan brought back the 2026-11-24 failure above (2026-12-11 review, F5/S4-2).
        bool fromWork = _consecutiveFailures > 0 && _workX.Length == _planX.Length && _workTime > _solveTime && !FixedTime;
        LastFromWork = fromWork;
        double elapsed = Math.Max(0.0, simNow - (fromWork ? _workTime : _solveTime));
        (double burnLeft, double coast) = fromWork ? Shorten(_workSigma, _workCoast, elapsed, simNow) : Shorten(_planSigma, _planCoast, elapsed, simNow);
        // AFC_X_LIT_FIXED_TIME pins only while more than LateSigmaS of the promised burn is left (LitEndHolds); the last of it is free, as without the switch.
        bool pinned = pinLitEnd && !FixedTime && LitEndHolds(simNow, coast);
        _lastUpdatePinned = pinned;
        _lastUpdateBounded = false;
        double sigma;
        if (FixedTime)
        {
            sigma = Math.Max(burnLeft, MinimumBurnTime);
            PinSigma(sigma);
        }
        else if (pinned)
        {
            // AFC_X_LIT_FIXED_TIME: the burn ends where the first lit plan promised (over LateSigmaS from now, so never on the 1 s floor).
            sigma = Math.Max(_committedEndAt - simNow - coast, MinimumBurnTime);
            PinLitEnd(sigma);
            TouchdownSwitches.FirstAct(TouchdownSwitches.Act.LitFixedTime, FormattableString.Invariant(
                $"LIT FIXED END (AFC_X_LIT_FIXED_TIME): re-solves pinned to end {_committedEndAt - simNow:F2} s from now, the end the first plan lit promised"));
        }
        else
        {
            // Free again after AFC_X_LIT_FIXED_TIME pinned it (its re-commit's one free re-solve); nothing while it never pinned.
            UnpinLitEnd();
            KeepSigmaMinUnder(burnLeft);
            KeepEndNoLater(simNow, coast);
            // AFC_X_LIT_END_BOUND: once lit, no later than the bound allows, from its absolute anchor (nothing while it is off).
            _lastUpdateBounded = ApplyLitEndBound(simNow, coast, mayAnchor: true);
            sigma = Math.Min(Math.Max(_cfg.SigmaMin, burnLeft), _cfg.SigmaMax);
        }

        // AFC_X_LIT_END_ANCHOR (S5, an experiment): the change prices measured from the PUBLISHED plan, never from a refused attempt being carried on (fromWork): its
        // controls resampled onto this re-solve's grid, its burn less the time gone; and once lit, the burn's from the end the first lit plan promised, so ChangeSigmaS
        // prices the distance from that end rather than from last cycle's. Built before the seed, whose shift and branch counts the log reads.
        double[] anchorU = null;
        double anchorSigma = double.NaN;
        if (TouchdownSwitches.LitEndAnchor && !FixedTime)
        {
            if (fromWork)
            {
                BuildShiftedSeed(x0, simNow, sigma, out _, out anchorU, out _, coast, fromWork: false);
                double pubElapsed = Math.Max(0.0, simNow - _solveTime);
                anchorSigma = _planSigma - (IgnitionHeld && !EngineLit ? 0.0 : Math.Max(pubElapsed - _planCoast, 0.0));
                TouchdownSwitches.FirstAct(TouchdownSwitches.Act.PublishedAnchor,
                    "CHANGE PRICE ON THE PUBLISHED PLAN (AFC_X_LIT_END_ANCHOR): a re-solve carrying on from a refused attempt prices leaving the published plan, not the attempt");
            }
            // Not in the last LateSigmaS of the promised burn (LitEndHolds): a promise already missed would price the burn toward zero for the rest of the flight
            // (2026-12-11 review, S5-1); there the anchor is the seed's, as without the switch.
            if (EngineLit && LitEndHolds(simNow, coast))
            {
                anchorSigma = _committedEndAt - simNow - coast;
                TouchdownSwitches.FirstAct(TouchdownSwitches.Act.LitEndAnchor, FormattableString.Invariant(
                    $"LIT END ANCHOR (AFC_X_LIT_END_ANCHOR): the burn's change price measured from the end the first lit plan promised, {anchorSigma:F2} s from now"));
            }
        }

        BuildShiftedSeed(x0, simNow, sigma, out double[] xs, out double[] us, out _, coast, fromWork);
        FollowTargetHeight(xs);
        FollowTargetHorizontal(xs);
        // The first gimbal command carries on from the one being flown (FirstGimbalAnchor), for both attempts below.
        //  None while node 0 is a coast node - a plan built with a coast keeps its coast intervals after ignition at zero length, and the coast rows pin node 0's gimbal at zero, so an anchor elsewhere would leave no plan (offline, the two-phase landings' re-solves were refused 83 times in 135).
        _cfg.FirstGimbalAnchor = coast > 0.0 || _cfg.CoastIntervals > 0 ? null : FirstGimbalAnchorAt(simNow);
        // A cycle whose predecessor refused gets the larger budget, so it can take the second and third iterations that let SCvx shrink its way to an accepted step. A healthy cycle never reaches the deadline at all.
        //  AFC_X_CYCLE_MS (S6): its budget in place of CycleBudgetMs (25 ms, under one Clarabel SCvx iteration's ~43 ms, so every burning re-solve published after one),
        //  and its recovery's, only while LateSigmaS or more of the burn is left. The last of it keeps LateCycleBudgetMs and RecoveryCycleBudgetMs as without it: a plan
        //  landing 130 ms or more after its solve time there is the 2026-11-28 failure LateCycleBudgetMs was sized against (plans flown 0.13-0.29 s old, falling at 2.6-4.5
        //  m/s past 2 m), and a free plan there can be shorter than a refused cycle and its retry (2026-12-11 review, S6-1, S6-2).
        bool lateCycle = sigma < LateSigmaS;
        double cycleMs = lateCycle ? CycleBudgetMs : CycleMs;
        double recoveryMs = lateCycle ? RecoveryCycleBudgetMs : RecoveryMs;
        double budget = _consecutiveFailures > 0 ? recoveryMs
                      : lateCycle ? Math.Max(cycleMs, LateCycleBudgetMs) : cycleMs;
        if (TouchdownSwitches.CycleMs > 0.0)
            TouchdownSwitches.FirstAct(TouchdownSwitches.Act.CycleMs, FormattableString.Invariant(
                $"CYCLE BUDGET (AFC_X_CYCLE_MS={TouchdownSwitches.CycleMs:F0}): warm re-solves budgeted {CycleMs:F0} ms a cycle (CycleBudgetMs {CycleBudgetMs:F0}), recovery {RecoveryMs:F0} ms, under {LateSigmaS:F1} s of burn left {Math.Max(CycleBudgetMs, LateCycleBudgetMs):F0} and {RecoveryCycleBudgetMs:F0} ms as without it; ")
                + (SolveLeadOn ? "AFC_X_SOLVE_LEAD on" : "WARNING: AFC_X_SOLVE_LEAD off, so each plan is flown at least its solve's time old"));

        FellBack = false;
        // Carrying on, in the trust region the last attempt reached; a fresh cycle in the warm one.
        double region = fromWork ? Math.Clamp(_solver.TrustRegion, WarmTrustRegion, _solver.TrustRegionMax) : WarmTrustRegion;
        LastTrustRegionStart = region;
        PriceForHorizon(sigma + coast, sigma, coast);
        _solver.Reseed(x0, xs, us, sigma, trustRegion: region, coastSigma: coast, uAnchor: anchorU, sigmaAnchor: anchorSigma);
        if (Finish(x0, simNow, maxIterations, budgetMs: budget))
        {
            _consecutiveFailures = 0;
            SetPricingStage(PricingStage + 1);
            return true;
        }
        KeepAttempt(simNow);
        // A plan the tight price will not let through is looser-priced next cycle rather than lost - but NOT one the gate refused for its phantom force: a looser price buys more of it, and the next attempt was refused further off (1.6 to 2.2 m over 15 cycles on a Starship's coast, 2026-11-24).
        if (_consecutiveFailures >= 1 && PricingStage > 0 && !LastGateRefusal)
            SetPricingStage(PricingStage - 1);

        // WIDE-TRUST-REGION RETRY, but NOT on every failure.
        //  It is the right response to a one-off divergence: the tight region above assumes the vehicle is near its previous plan, and once it is not, the problem is infeasible until the region opens up. But it costs a second reseed and three times the iterations, so doing it on every failure makes a REFUSAL more expensive than a SUCCESS - and once the loop starts failing repeatedly that is precisely backwards. the recorded run spent 250-500 ms per cycle this way while accepting 6 re-solves in 103.
        //  If the previous cycle already tried it and still failed, it is not going to work this cycle either: something structural is wrong, and the caller's circuit breaker should cold-restart instead. So fail fast and cheap.
        if (_consecutiveFailures >= 2)
        {
            _consecutiveFailures++;
            FellBack = false;
            return false;
        }

        // The wide retry needs the TIME as well as the iteration count. Passing maxIterations * 3 while leaving the 25 ms deadline in place bought nothing whatsoever - the deadline stopped it after one iteration exactly as before, so the "escalated" retry was the same single iteration from a wider region.
        FellBack = true;
        _consecutiveFailures++;
        LastTrustRegionStart = _solver.TrustRegionMax;
        PriceForHorizon(sigma + coast, sigma, coast);
        _solver.Reseed(x0, xs, us, sigma, trustRegion: _solver.TrustRegionMax, coastSigma: coast, uAnchor: anchorU, sigmaAnchor: anchorSigma);
        if (Finish(x0, simNow, maxIterations * 3, budgetMs: recoveryMs))
        {
            _consecutiveFailures = 0;
            SetPricingStage(PricingStage + 1);
            return true;
        }
        KeepAttempt(simNow);
        return false;
    }

    /// <summary>The time a warm re-solve's first gimbal command may slew over from the one being flown, s: two re-solve cycles (RE-SOLVE EVERY 0.1 s and the solve), so a new plan steps the gimbal little faster than it moves. One cycle (0.15 s) was too tight offline: a lift case whose plans needed to turn the gimbal quickly lost most of its re-solves (17 kept against 37); 0.3 s keeps them all.</summary>
    internal const double FirstGimbalAnchorS = 0.3;

    /// <summary>
    /// The anchor for a warm re-solve's first gimbal command (Scvx6DofConfig.FirstGimbalAnchor): WHERE THE GIMBALS ARE - the lateral thrust of the torque last asked for, plan and feedback, plus the gimbals' lag behind it (NoteGimbalLag) - and a band of what the gimbal slews in <see cref="FirstGimbalAnchorS"/> at the plan's thrust. Without a measured lag, the published plan's lateral thrust at <paramref name="simNow"/>. Null when there is no published plan, it is in its coast, or the plan has no slew limit.
    ///  WHY WHERE THEY ARE (2026-11-27). Anchored to the plan's own command, the anchor never bound in flight: new plans already carried the command on within 1-5 deg. What they did not carry on from was the gimbal, which sat 2-10 deg behind its command, rate-limited, in the last seconds of the Starship landings.
    /// </summary>
    private double[] FirstGimbalAnchorAt(double simNow)
    {
        Ksa6DofPlan plan = _published;
        if (plan == null || !(_cfg.GimbalSlewPerS > 0.0) || _cfg.TorqueDemand)
            return null;
        double t = Math.Max(0.0, simNow - plan.SolveTime);
        if (plan.InCoast(t))
            return null;
        (int k, double f) = plan.Locate(t);
        double tdx = Lerp(plan.U, 0, k, f), tdy = Lerp(plan.U, 1, k, f), thrust = Lerp(plan.U, 2, k, f);
        if (_gimbalAt is { Length: 2 } at)
        {
            tdx = at[0];
            tdy = at[1];
        }
        double band = _cfg.GimbalSlewPerS * FirstGimbalAnchorS * _cfg.TanGimbal * Math.Max(thrust, _cfg.Tmin);
        return double.IsFinite(tdx) && double.IsFinite(tdy) && band > 0.0 ? [tdx, tdy, band] : null;
    }

    /// <summary>Keeps a refused attempt's trajectory as the working one, for the next re-solve to carry on from (Update, Track).</summary>
    private void KeepAttempt(double simNow)
    {
        _workX = (double[])_solver.ReferenceX.Clone();
        _workU = (double[])_solver.ReferenceU.Clone();
        _workSigma = _solver.Sigma;
        _workCoast = _solver.CoastSigma;
        _workTime = simNow;
    }

    /// <summary>The last Finish refused its plan at the gate (its dynamics outside the tolerances), rather than finding none.</summary>
    public bool LastGateRefusal { get; private set; }

    /// <summary>How deep the hull was inside a catch's keep-out box when the last Finish refused its plan for it, m; NaN when it did not (IgnitionSearch.Candidate.HullInsideM).</summary>
    public double LastKeepOutRefusalM { get; private set; } = double.NaN;

    /// <summary>The last Update carried on from a refused attempt rather than the published plan.</summary>
    public bool LastFromWork { get; private set; }

    /// <summary>
    /// A re-solve for a craft something else is flying - the 6-DOF standby under the 3-DOF's burn - that carries on from its OWN latest trajectory rather than from the published plan.
    ///  Update assumes the vehicle is following the plan: it seeds from the published plan, starts in a tight trust region, and throws a refused attempt away, so the next one starts from the same plan again, older. On a craft flying another guidance's thrust profile the measured state leaves the plan a little further every cycle, so each attempt is refused, and every one starts further behind - in flight the standby published nothing for 1.8 s after converging, from 600 m to just before the hand-over.
    ///  This keeps the solver's reference whether or not it passed the gate, and the next call shifts it forward to now and re-anchors it at the measured state, so the iterations add up and the solve keeps pace with the craft. Whatever passes the warm gate is published exactly as Update's would be. The trust region carries over between calls rather than resetting to the warm one, because this continues a solve rather than starting one.
    /// </summary>
    public bool Track(double[] x0, double simNow, int maxIterations = 2)
    {
        // Another guidance flies the craft: nothing of this plan's is being flown to carry on from.
        _cfg.FirstGimbalAnchor = null;
        if (!HasPlan)
            return false;
        // Fixed time counts a committed burn down; this is free-time only, and the standby never runs fixed time.
        if (FixedTime)
            return Update(x0, simNow, maxIterations);

        CommitInputs();
        _solver.SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(_dyn, _n);
        ApplyTimeBudget(SubproblemBudgetMs, EscalatedBudgetMs);
        // AFC_X_COAST_ON_PATH: the coast priced against bellyflop's plan as it is now (nothing while off).
        RefreshCoastPath(simNow);

        // From whichever is newer: the working trajectory, or a plan published since by a cold solve.
        bool fromWork = _workX.Length == _planX.Length && _workTime > _solveTime;
        double[] baseX = fromWork ? _workX : _planX;
        double[] baseU = fromWork ? _workU : _planU;
        double baseSigma = fromWork ? _workSigma : _planSigma;
        double baseCoast = fromWork ? _workCoast : _planCoast;
        double elapsed = SinceBase(simNow, fromWork ? _workTime : _solveTime);

        // Resampled onto the shrinking horizon and re-anchored, as BuildShiftedSeed does for the published plan.
        (double burnLeft, double coast) = Shorten(baseSigma, baseCoast, elapsed, simNow);
        // NO LATER TOUCHDOWN on a standby only once armed there, as a catch probe's plan put in on the standby is (GuidanceWindow.FinishStandbyCatchProbe); never otherwise.
        bool endCapped = _ignitionCapArmed && _cfg.EndGrowthCapS >= 0.0;
        if (endCapped)
            KeepEndNoLater(simNow, coast);
        double sigma = endCapped ? Math.Min(Math.Max(_cfg.SigmaMin, burnLeft), _cfg.SigmaMax) : Math.Max(_cfg.SigmaMin, burnLeft);
        var xs = new double[_n * NX];
        var us = new double[_n * NU];
        ResamplePlan(baseX, baseU, _n, _cfg.CoastIntervals, baseSigma, baseCoast, elapsed,
                     _n, _cfg.CoastIntervals, sigma, coast, xs, us);
        // A standby with a coast follows the craft through the glide: the reference moves with the measured state, as the flying loop's does. Without a coast, node 0 alone, as before.
        if (_cfg.HasCoast)
            ColdReferenceShift.Apply(xs, _n, sigma, x0, _cfg.CoastIntervals, coast, keepEnd: _cfg.HasCatch);
        else
            Array.Copy(x0, 0, xs, 0, NX);
        LastBranchFlips = AlignQuaternionBranch(xs, _n);

        FellBack = false;
        double region = Math.Clamp(_solver.TrustRegion, WarmTrustRegion, _solver.TrustRegionMax);
        LastTrustRegionStart = region;
        PriceForHorizon(sigma + coast, sigma, coast);
        _solver.Reseed(x0, xs, us, sigma, trustRegion: region, coastSigma: coast);
        bool ok = Finish(x0, simNow, maxIterations, budgetMs: RecoveryCycleBudgetMs);
        // Not loosened for a gate refusal (see Update).
        if (ok || !LastGateRefusal)
            SetPricingStage(ok ? PricingStage + 1 : PricingStage - 1);

        _workX = (double[])_solver.ReferenceX.Clone();
        _workU = (double[])_solver.ReferenceU.Clone();
        _workSigma = _solver.Sigma;
        _workCoast = _solver.CoastSigma;
        _workTime = simNow;
        return ok;
    }

    /// <summary>
    /// Convert the wall-clock budgets into iteration caps using the measured cost per ADMM iteration. Floors exist because a cap so low that nothing can converge just burns the budget failing; the escalation path is what covers a subproblem that genuinely needs more.
    /// </summary>
    private void ApplyTimeBudget(double budgetMs, double escalatedMs)
    {
        double perIter = Math.Max(MsPerAdmmIteration, 1e-4);

        // ONE CAP, NOT TWO. The two-stage scheme ran a subproblem to the small cap and, if it truncated, ran the SAME subproblem again with the big one - so a truncating solve paid for both. It was built for one-off truncation, but measured in flight it fired on 77% of solves (213 escalations in 149 cycles), which means the small cap was not a budget, it was a tax.
        //  SCS stops at its tolerance, not at the cap, so a subproblem that converges is completely unaffected by how high the cap is - raising it costs nothing on the common path and saves the wasted first run on the uncommon one. What bounds the cycle now is CycleBudgetMs, which bounds the thing that actually matters.
        int cap = (int)Math.Clamp(Math.Max(Math.Max(budgetMs, escalatedMs), LongBudgetMs) / perIter, 400, 100_000);
        _solver.MaxSubproblemIterations = cap;
        _solver.EscalatedSubproblemIterations = cap;   // equal, so no retry is issued
    }

    // Refine the cost-per-iteration estimate from what a solve actually did.
    // Exponential average so one outlier cannot swing the budget, but it still tracks a change in node count or vehicle within a few cycles.
    /// <summary>ADMM iterations the last solve spent, over all its SCvx iterations. For the log.</summary>
    public int LastAdmmIterations { get; private set; }

    private void LearnAdmmCost(double elapsedMs)
    {
        int admm = 0;
        foreach (ScvxIteration it in _solver.Trace)
            admm += it.SolverIterations;
        LastAdmmIterations = admm;
        if (ScvxConic.Backend == ScvxConicBackend.Scs && admm > 50 && elapsedMs > 0.0)
        {
            double sample = elapsedMs / admm;
            MsPerAdmmIteration = 0.8 * MsPerAdmmIteration + 0.2 * sample;
        }
    }

    private bool Finish(double[] x0, double simNow, int maxIterations, bool cold = false,
                        double budgetMs = 0.0)
    {
        LastGateRefusal = false;
        LastKeepOutRefusalM = double.NaN;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        // Synchronous cold solves (Plan, PlanFromSeed, PlanSearch) pass budgetMs = 0 and must not be truncated to the warm CycleBudgetMs.
        double effectiveBudget = budgetMs > 0.0
            ? budgetMs
            : (cold && maxIterations > 0 ? Math.Max(LongBudgetMs, 5000.0) : CycleBudgetMs);
        Status = _solver.Solve(maxIterations, effectiveBudget);
        LastSolveMs = sw.Elapsed.TotalMilliseconds;

        // A zero-iteration Finish judges work done by StepCold and has no solve time to learn from.
        if (maxIterations > 0)
            LearnAdmmCost(LastSolveMs);
        LastIterations = _solver.IterationCount;

        AcceptedSteps = 0;
        foreach (ScvxIteration it in _solver.Trace)
            if (it.Accepted)
                AcceptedSteps++;

        if (Status is ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed)
        {
            Error = string.IsNullOrEmpty(_solver.LastFailureReason) ? Status.ToString() : _solver.LastFailureReason;
            return false;
        }

        // Worst defect over the trace - the LAST entry is the accepted reference's.
        // The CHANNEL comes from the same entry, deliberately: reading it from the solver's latest evaluation instead would let the magnitude and its location come from different iterations and quietly disagree.
        LastDefect = double.PositiveInfinity;
        LastDefectChannel = -1;
        LastDefectNode = -1;
        for (int i = _solver.Trace.Count - 1; i >= 0; i--)
            if (_solver.Trace[i].Accepted)
            {
                LastDefect = _solver.Trace[i].DefectNorm;
                LastDefectChannel = _solver.Trace[i].DefectChannel;
                LastDefectNode = _solver.Trace[i].DefectNode;
                break;
            }

        double[] xNew = _solver.ReferenceX;
        AnchorOffsetM = Math.Sqrt(
            (xNew[0] - x0[0]) * (xNew[0] - x0[0]) +
            (xNew[1] - x0[1]) * (xNew[1] - x0[1]) +
            (xNew[2] - x0[2]) * (xNew[2] - x0[2]));

        // Refuse a plan that is not anchored at the vehicle. Flying one means reading the controls at the wrong point of the trajectory, which looks like the vehicle ignoring its plan. One metre of slack for solver tolerance.
        if (AnchorOffsetM > 1.0)
        {
            Error = $"plan not anchored to the vehicle ({AnchorOffsetM:F1} m off) - " +
                    $"{AcceptedSteps} accepted step(s)";
            return false;
        }

        // REFUSE AN UNPHYSICAL PLAN. IterationLimit was previously accepted outright, which shipped whatever the loop happened to have reached - including trajectories still carrying large virtual control. Flying one means asking the vehicle to reproduce motion that no force produced, so it saturates thrust and falls further behind on every cycle. Better to keep the previous plan and say so.
        // THE GATE IS IN METRES, NOT IN SCALED UNITS.
        //  DefectNorm is max|defect| / XScale, and XScale's position entries are L, the range to the target - which is exactly the thing that shrinks on an approach. A fixed scaled tolerance therefore means 1e-3 * L METRES, so the gate silently tightens as the vehicle closes in: measured, it allows 1.07 m of defect at 1 km, 0.26 m at 235 m and 0.04 m at 50 m.
        //  Nothing about the plan got worse. Measured at N=50 the ABSOLUTE defect is flat down the whole descent (0.04, 0.01, 0.13, 0.07, 0.06 m); only the ruler moved. Past ~100 m the solver was producing perfectly flyable trajectories - centimetres of discrepancy over a 10 s plan - and having them rejected for being centimetres off.
        //  That is why the trajectory "starts sensible and becomes a loop": a rejected re-solve leaves _planX and _solveTime untouched, so the vehicle keeps flying an ageing open-loop plan while the commands are read further and further along it. The failure is the gate, not the guidance.
        //  Judged in metres this asks the question that actually matters - is the trajectory flyable - and the answer no longer depends on how close the target happens to be.
        LastDefectM = LastDefect * _cfg.XScale[Dynamics6Dof.IR];

        // THE GATE IS HORIZON-WEIGHTED; the figure above is not, and both are Current.
        //  LastDefectM stays the honest full-horizon max, so the logs and the readout keep meaning exactly what they previously and any analysis of them stays valid.
        // What the gate TESTS is the weighted figure: full strength over the intervals about to be flown, loosening to HorizonFarSlack at the end of the horizon.
        // See Scvx6DofSolver.WeightedDefect for why, and for why it is safe.
        // Anchor the published mass to the vehicle and integrate its burn. The virtual control may otherwise let the reference gain mass under thrust.
        // Check every defect with that mass before publishing, including the change in acceleration.
        double[] flightState = _solver.CopyReferenceWithMassBalance();
        if (flightState == null)
        {
            Error = "plan has no physical mass history";
            return false;
        }
        // Intervals within CommitHorizonS of node 0: with a coast the nodes are not evenly spaced.
        int commit = 0;
        while (commit < _n - 1 && _solver.NodeTime(commit + 1) <= Math.Max(CommitHorizonS, 0.0))
            commit++;
        LastCommitIntervals = commit;

        double[] tol = DefectTolerances(cold);
        LastGatedRatio = _solver.WeightedDefect(flightState, tol, commit, HorizonFarSlack,
                                                out int gCh, out int gNode, out double gRaw,
                                                GateReferenceIntervalS, CommitHorizonS, HorizonFarS);
        _gateEvaluations++;
        LastGatedDefectChannel = gCh;
        LastGatedDefectNode = gNode;
        LastGatedRaw = gRaw;
        LastGatedTolerance = gCh >= 0 && gCh < tol.Length ? tol[gCh] : double.NaN;

        // THE GATE IS A RATIO, so it is the same test for every channel: is anything more than its own tolerance out, once the horizon weighting has been applied.
        // The cold case is folded into the tolerances themselves rather than compared against a second number - see DefectTolerances.
        if (!(LastGatedRatio <= 1.0))
        {
            LastGateRefusal = true;
            Error = $"plan is not physical - {LastGatedDefectChannelName} " +
                    $"({LastGatedDefectGroup}) is {LastGatedRatio:F1}x its tolerance at " +
                    $"interval {LastGatedDefectNode} of {_n - 1}: " +
                    $"{LastGatedRaw:G3} against {LastGatedTolerance:G3} {LastGatedDefectUnits}" +
                    $" (after {_solver.IterationCount} iters, {AcceptedSteps} accepted)" +
                    $" [full-horizon max {LastDefectM:F2} m on {LastDefectChannelName} " +
                    $"({LastDefectGroup}) at interval {LastDefectNode} = " +
                    $"{LastDefectRaw:G3} {LastDefectUnits}]. " +
                    "Needs more iterations, or more nodes.";
            return false;
        }

        // A CATCH'S KEEP-OUTS ARE HARD: a plan whose hull (any of its points along the axis, CatchCorridorBuilder.HullAxisPoints) is inside a keep-out box is not
        //  physical, whatever its defects: refused here as the gate refuses them, so the plan flown stays the last one that kept out.
        if (_cfg.HasCatch && _solver.CatchExcessOf(flightState) is { KeepOutInsideM: > IgnitionSearch.KeepOutInsideToleranceM } inside)
        {
            LastGateRefusal = true;
            LastKeepOutRefusalM = inside.KeepOutInsideM;
            Error = FormattableString.Invariant($"plan is not physical - the hull is {inside.KeepOutInsideM:F2} m inside {inside.KeepOutInsideBox} at node {inside.KeepOutInsideNode}");
            return false;
        }

        _planX = flightState;
        _planU = (double[])_solver.ReferenceU.Clone();
        _planSigma = _solver.Sigma;
        _planCoast = _solver.CoastSigma;
        _solveTime = simNow;
        if (_cfg.HasCoast)
        {
            _ignitionAt = simNow + _planCoast;
            // NO LATER IGNITION's anchor: the earliest ignition a published plan has promised since the cap was armed (CoastNow). A lit engine's plan has no coast to promise.
            if (_ignitionCapArmed && !EngineLit && !IgnitionHeld && !(_ignitionAt >= _earliestIgnitionAt))
                _earliestIgnitionAt = _ignitionAt;
        }
        // NO LATER TOUCHDOWN's anchor: the earliest end a published plan has promised since the cap was armed (KeepEndNoLater).
        if (_ignitionCapArmed && !(simNow + _planCoast + _planSigma >= _earliestEndAt))
            _earliestEndAt = simNow + _planCoast + _planSigma;
        // THE END PROMISED AT IGNITION (AFC_X_LIT_FIXED_TIME, AFC_X_LIT_END_ANCHOR; nothing while both are off): the first plan published by a solve that BEGAN lit
        // (_solveBeganLit), not the last one before ignition that lands just after it.
        if ((TouchdownSwitches.LitFixedTime || TouchdownSwitches.LitEndAnchor) && EngineLit && _solveBeganLit && !double.IsFinite(_committedEndAt))
        {
            _committedEndAt = simNow + _planCoast + _planSigma;
            TouchdownSwitches.Note(FormattableString.Invariant(
                $"END COMMITTED AT IGNITION ({(TouchdownSwitches.LitFixedTime ? "AFC_X_LIT_FIXED_TIME" : "")}{(TouchdownSwitches.LitFixedTime && TouchdownSwitches.LitEndAnchor ? ", " : "")}{(TouchdownSwitches.LitEndAnchor ? "AFC_X_LIT_END_ANCHOR" : "")}): the first plan published lit ends {_planCoast + _planSigma:F2} s from its solve"));
        }
        // AFC_X_LIT_END_BOUND: a moved landing target's first plan is the bound's new anchor (nothing while it is off or no target moved).
        ReanchorLitEndBoundOnPublish(simNow);
        // LAST, after every array is fully built. The reference assignment is what makes the new plan visible to the sim thread, so nothing may still be half-written when it happens.
        _publishedBefore = _published;
        _published = new Ksa6DofPlan(_planX, _planU, _planSigma, simNow, _n, _planCoast, _cfg.CoastIntervals)
        {
            CatchExcess = _solver.CatchExcessOf(_planX),
            // A catch's: whether the plan is physical over all of it, for the catch probe (GuidanceWindow.TryDispatchStandbyCatchProbe). NaN otherwise.
            WholeDefect = _cfg.HasCatch ? WholePlanDefect() : double.NaN,
            // AFC_X_DEFECT_LOG=1 (a diagnostic): every interval's defect, every channel, for plan.csv.
            IntervalDefects = SixDofLog.DefectLog ? _solver.IntervalDefects(_planX) : null,
            ForecastLeadS = _solveForecastLeadS,
        };
        Error = "";
        return true;
    }

    /// <summary>
    /// The optimiser's control at this instant: body torque (N*m, MODEL body axes) and throttle in [0,1], interpolated along the current plan.
    ///  Read at (now - solveTime), so immediately after a solve this is node 0's control - the control the optimiser chose FOR THE VEHICLE'S ACTUAL STATE.
    /// </summary>
    /// <summary>What the tracker corrected on the last command - zero when the plan was flown open loop.</summary>
    public Tracker6Dof.Error TrackingError { get; private set; }

    /// <summary>Whether the plans carry RCS torque (Dynamics6Dof.Params.Rcs).</summary>
    public bool HasRcs => _dyn.Rcs != null;

    /// <summary>The plan's RCS torque at the last <see cref="Command"/>, N m, model body axes. Zero for a plan without RCS.</summary>
    public double3 RcsTorqueModel { get; private set; }

    /// <summary>
    /// The state <paramref name="leadS"/> seconds from <paramref name="x"/> at <paramref name="simNow"/>, flying the published plan's controls through the model the last solve used (Dynamics6Dof, RK4 at 10 ms or finer), into <paramref name="xOut"/>: where a re-solve dispatched now should start, when its answer is flown that much later (SixDof's delay compensation). The coast flies no thrust. False without a published plan, or for a lead that is not positive or a state that comes out not finite. Main thread, with the worker idle: it reads the snapshot the worker replaces at a solve's entry.
    /// </summary>
    public bool PredictAlongPlan(double[] x, double simNow, double leadS, double[] xOut)
    {
        Ksa6DofPlan newest = _published;
        Dynamics6Dof.Params p = _snapshot?.Dyn;
        if (newest == null || p == null || x == null || x.Length < NX || xOut == null || xOut.Length < NX || !(leadS > 0.0))
            return false;
        Array.Copy(x, xOut, NX);
        int steps = Math.Max(1, (int)Math.Ceiling(leadS / 0.01));
        double h = leadS / steps;
        double[] u = new double[NU];
        double[] tmp = new double[NX];
        Span<double> k1 = stackalloc double[NX], k2 = stackalloc double[NX], k3 = stackalloc double[NX], k4 = stackalloc double[NX];
        for (int s = 0; s < steps; s++)
        {
            // The plan flown at each step's time, as Command will choose it (FlyingPlanAt): a plan still waiting for its start is not flown yet.
            double at = simNow + (s + 0.5) * h;
            Ksa6DofPlan plan = FlyingPlanAt(newest, at);
            if (plan.U.Length < plan.Nodes * NU)
                return false;
            double t = Math.Max(at - plan.SolveTime, 0.0);
            (int k, double f) = plan.Locate(t);
            int k1n = Math.Min(k + 1, plan.Nodes - 1);
            for (int j = 0; j < NU; j++)
                u[j] = plan.U[k * NU + j] * (1.0 - f) + plan.U[k1n * NU + j] * f;
            if (plan.InCoast(t))
                u[0] = u[1] = u[2] = 0.0;
            Dynamics6Dof.Eval(xOut, u, p, k1);
            for (int i = 0; i < NX; i++) tmp[i] = xOut[i] + 0.5 * h * k1[i];
            Dynamics6Dof.Eval(tmp, u, p, k2);
            for (int i = 0; i < NX; i++) tmp[i] = xOut[i] + 0.5 * h * k2[i];
            Dynamics6Dof.Eval(tmp, u, p, k3);
            for (int i = 0; i < NX; i++) tmp[i] = xOut[i] + h * k3[i];
            Dynamics6Dof.Eval(tmp, u, p, k4);
            for (int i = 0; i < NX; i++) xOut[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
            int q = Dynamics6Dof.IQ;
            double norm = Math.Sqrt(xOut[q] * xOut[q] + xOut[q + 1] * xOut[q + 1] + xOut[q + 2] * xOut[q + 2] + xOut[q + 3] * xOut[q + 3]);
            if (!(norm > 0.0))
                return false;
            for (int i = q; i < q + 4; i++) xOut[i] /= norm;
        }
        for (int i = 0; i < NX; i++)
            if (!double.IsFinite(xOut[i]))
                return false;
        return true;
    }

    /// <summary>AFC_X_FIN_LEAD=1: the fins are commanded at the gimbals' lead (before 2026-11-28). They have no lag - a KSAero surface sits where it is told - so led, they flew about 0.11 s ahead of their plan, 2.5 deg on a 24 deg/s slew (audit).</summary>
    private static readonly bool FinsAtLead = Environment.GetEnvironmentVariable("AFC_X_FIN_LEAD") == "1";

    /// <summary>The force the plan's own RCS control gives in the plan's model at the last Command, N, model body axes (ForcePerNm times the plan's RCS torque, before the attitude feedback's): the RCS force the plan models, which the acceleration estimate must not learn again.</summary>
    public double3 PlanRcsForceModel { get; private set; }

    /// <summary>The fins' deflections the plan flies now, degrees, one per fin in the plan's order (Ksa6DofSetup.FinsFor), led by the gimbals' lead: a fin travels at its rate, as a nozzle does. Empty for a plan without fins.</summary>
    public double[] FinDeflectionDeg { get; private set; } = [];

    /// <summary>The plan's fins (Dynamics6Dof.Params.FinCount).</summary>
    public int FinCount => _dyn.FinCount;

    /// <summary>Whether the last <see cref="Command"/> fell in the plan's coast, before ignition: the engine is to be off.</summary>
    public bool InCoast { get; private set; }

    /// <summary>
    /// A CATCH'S GIMBAL AT IGNITION, model body axes, N m per newton (as TrimTorquePerNewton): the deflection of the published plan's ignition node, (L tdy/T, -L tdx/T, 0),
    /// set by Command in a catch's coast and zero otherwise. The plan's slew limit lets the step onto the burn be free ("the nozzle may already be where the burn wants
    /// it", Scvx6DofSubproblemScs), but only an off-centre trim was put on the gimbals before ignition: the 12:15 and 12:17 catches (2026-11-30) lit with the nozzle parked
    /// 2.7 deg the other way and took 0.65-0.75 s at the 20 deg/s slew to reach the ~10 deg the plan's flip had from the first instant. SixDof puts the nozzles here
    /// in the last seconds of the coast instead, so the flip starts with the torque it was planned with.
    /// </summary>
    public double3 IgnitionTorquePerNewton { get; private set; }

    /// <summary>What the attitude feedback added on the last command - default when there was none.</summary>
    public AttitudeFeedback6Dof.Result AttitudeCorrection { get; private set; }

    /// <summary>The gimbal torque the last <see cref="Command"/> asked for, plan and feedback, model body axes; null in the coast or before the first.</summary>
    private double3? _lastGimbalTorque;

    /// <summary>
    /// THE END HEIGHT THE FLIGHT WANTS NOW, m: the centre of mass's height over the target at first contact (VehicleAutopilotState.SixDofTargetComAltM), set by the flight each step, NaN for none. Each warm re-solve ends on it (FollowTargetHeight).
    ///  WHY (2026-11-27). The end height was set when a plan was built and kept by every re-solve after, while the Starship's nose header tank drained and its centre of mass came down 1.1-1.4 m nearer the legs over the burn: the last plans ended 0.4-1.1 m above the ground, and the landings reached their plans' ends with the legs that far up ("TOUCHDOWN AT PLAN END WITHOUT CONTACT, 0.3-1.0 m OVER IT", 15 times that day).
    /// </summary>
    public double TargetAltM
    {
        get => BitConverter.Int64BitsToDouble(Interlocked.Read(ref _targetAltBits));
        set => Interlocked.Exchange(ref _targetAltBits, BitConverter.DoubleToInt64Bits(value));
    }
    private long _targetAltBits = BitConverter.DoubleToInt64Bits(double.NaN);

    /// <summary>Moves the plan's end to <see cref="TargetAltM"/> when it has moved more than a centimetre: the solver's terminal height, and the seed's nodes by their share of the plan, as SeedFrom does at a node step, so the seed still ends where the solver pins it.</summary>
    private void FollowTargetHeight(double[] xs)
    {
        double target = TargetAltM;
        if (!double.IsFinite(target) || _xf.Length <= 2 || Math.Abs(target - _xf[2]) <= 0.01)
            return;
        double shift = target - _xf[2];
        for (int k = 1; k < _n; k++)
            xs[k * NX + 2] += shift * k / (_n - 1);
        _xf[2] = target;
        _solver.SetTargetHeight(target);
    }

    /// <summary>
    /// THE END'S PLACE ACROSS THE FLIGHT WANTS NOW, site frame (x, y), m, or null to leave the end where it is: set by the flight once a catcher has re-centred on the hull
    /// (Api.ExternalContact.Cradled; SixDof's CatchCradle), so each warm re-solve ends where the craft is rather than pulling it back to the axis the arms have left
    /// (FollowTargetHorizontal). Null never moves an end back: the flight sends (0, 0) once there is no cradle. Published whole: a re-solve may read it on the worker.
    /// </summary>
    public double[] TargetHorizontal
    {
        get => _targetXy;
        set => _targetXy = value is { Length: >= 2 } && double.IsFinite(value[0]) && double.IsFinite(value[1]) ? [value[0], value[1]] : null;
    }
    private volatile double[] _targetXy;

    /// <summary>Moves the plan's end across to <see cref="TargetHorizontal"/> when it has moved more than a centimetre, the seed's nodes by their share of the plan as FollowTargetHeight moves them.</summary>
    private void FollowTargetHorizontal(double[] xs)
    {
        double[] target = _targetXy;
        if (target == null || _xf.Length <= 1 || Math.Abs(target[0] - _xf[0]) <= 0.01 && Math.Abs(target[1] - _xf[1]) <= 0.01)
            return;
        double sx = target[0] - _xf[0], sy = target[1] - _xf[1];
        for (int k = 1; k < _n; k++)
        {
            xs[k * NX] += sx * k / (_n - 1);
            xs[k * NX + 1] += sy * k / (_n - 1);
        }
        _xf[0] = target[0];
        _xf[1] = target[1];
        _solver.SetTargetHorizontal(target[0], target[1]);
    }

    /// <summary>Where the gimbals are, as the plan's lateral thrust (tdx, tdy), N, or null: noted by the flight each step (NoteGimbalLag) and read by a re-solve, which may run on the worker, so it is published whole.</summary>
    private volatile double[] _gimbalAt;

    /// <summary>
    /// THE GIMBALS' LAG, N m, model body axes: the torque the gimbals give where they are, less what they were told by the last <see cref="Command"/> (KsaGimbalControl.Slot.LagTorqueNm), or null when not measured. The flight notes it each step before a re-solve, on the sim thread, while the last command is still the one the gimbals were given; with it, the lateral thrust the gimbals give now, tdy = tau_x / L, tdx = -tau_y / L, is what a re-solve's first gimbal command starts from (FirstGimbalAnchorAt).
    /// </summary>
    public void NoteGimbalLag(double3? lagModel)
    {
        double3 at = _lastGimbalTorque is { } told && lagModel is { } lag ? told + lag : new double3(double.NaN, double.NaN, double.NaN);
        _gimbalAt = _dyn.LArm > 0.0 && double.IsFinite(at.X) && double.IsFinite(at.Y) ? [-at.Y / _dyn.LArm, at.X / _dyn.LArm] : null;
    }

    /// <summary>The roll the last command's lateral gimbal torque brings with it, model body z, N m (Dynamics6Dof.Params.GimbalRollPerTdx/Tdy): already in the command's roll, and the part the allocator solves with pitch and yaw (KsaTvcAllocator.Solve's coupled). Zero for a balanced cluster.</summary>
    public double CoupledRollNm { get; private set; }

    /// <summary>The roll a lateral gimbal torque (model body x, y) brings: the lateral thrust is tdy = tau_x / L, tdx = -tau_y / L, and the roll is e_x tdy - e_y tdx (Dynamics6Dof).</summary>
    private double RollWith(double tauX, double tauY)
        => _dyn.LArm > 0.0 ? (_dyn.GimbalRollPerTdx * -tauY + _dyn.GimbalRollPerTdy * tauX) / _dyn.LArm : 0.0;

    /// <param name="x">The measured state, model frame, for the tracker; null flies the plan open loop.</param>
    /// <param name="tracker">The feedback to fly the plan through, or null.</param>
    /// <param name="attitude">The feedback that holds the plan's attitude from the torque margin, or null.</param>
    /// <param name="engineOff">The engine is not burning though the plan says it is (flying to contact after a cut): the gimbals get no torque and the feedback puts all of its correction on the RCS, as in the coast.</param>
    /// <param name="flownThrustN">The axial thrust actually flown, N, when it is not the plan's (flying to contact on a post-plan law's throttle); NaN for the plan's. The plan's lateral gimbal torque - its trim against the engines' own moment among it - and the gimbals' room and cone centre scale with it: the engines' moment goes with the thrust they give, not the plan's.</param>
    public bool Command(double simNow, out double3 torqueModel, out double thrustN,
                        double[] x = null, Tracker6Dof tracker = null, AttitudeFeedback6Dof attitude = null, bool engineOff = false,
                        double flownThrustN = double.NaN)
    {
        torqueModel = default;
        thrustN = 0.0;
        RcsTorqueModel = default;
        AttitudeCorrection = default;
        CoupledRollNm = 0.0;

        // ONE READ of the published plan, into a local. Re-reading the field would reintroduce exactly the tear this exists to prevent: a solve landing between two reads would pair the new controls with the old anchor time, and the vehicle would be commanded from the wrong point of the right trajectory.
        Ksa6DofPlan plan = _published;
        if (plan == null)
            return false;
        // A DELAY-COMPENSATED PLAN THAT HAS LANDED EARLY (SixDof's AFC_X_SOLVE_LEAD): it starts at its SolveTime, so until then the plan before it is flown, where the prediction it was solved from assumed the craft would be.
        plan = FlyingPlanAt(plan, simNow);

        double t = Math.Max(0.0, simNow - plan.SolveTime);
        PlanElapsed = t;

        (int k, double f) = plan.Locate(t);

        // IN THE COAST the engine is off: no thrust, no gimbal, no engine roll - only the RCS, below. The coast's last interval ends on the ignition node, whose controls are the burn's, so they must not be blended in.
        InCoast = plan.InCoast(t);
        IgnitionTorquePerNewton = default;
        int ignitionNode = plan.CoastIntervals;
        if (InCoast && _cfg.HasCatch && ignitionNode < Math.Min(plan.Nodes, _n))
        {
            double ignitionThrust = Lerp(plan.U, 2, ignitionNode, 0.0);
            if (ignitionThrust > 0.0)
                IgnitionTorquePerNewton = new double3(_dyn.LArm * Lerp(plan.U, 1, ignitionNode, 0.0) / ignitionThrust,
                                                      -_dyn.LArm * Lerp(plan.U, 0, ignitionNode, 0.0) / ignitionThrust, 0.0);
        }
        double tdx = InCoast ? 0.0 : Lerp(plan.U, 0, k, f);
        double tdy = InCoast ? 0.0 : Lerp(plan.U, 1, k, f);
        double thrust = InCoast ? 0.0 : Lerp(plan.U, 2, k, f);
        if (!InCoast && _dyn.Engine != null)
        {
            double altZ = x != null && x.Length >= NX
                ? x[Dynamics6Dof.IR + 2]
                : plan.X[k * NX + Dynamics6Dof.IR + 2] * (1.0 - f)
                  + plan.X[Math.Min(k + 1, _n - 1) * NX + Dynamics6Dof.IR + 2] * f;
            double altNow = _dyn.AeroAltitudeOffset + altZ;
            double pAmb = _dyn.Aero?.Atmosphere != null ? _dyn.Aero.Atmosphere.Pressure(altNow)
                        : _dyn.BodyAero?.Atmosphere != null ? _dyn.BodyAero.Atmosphere.Pressure(altNow)
                        : _dyn.EngineRefPressurePa;
            double uTh = _dyn.Engine.ThrottleFor(thrust, _dyn.EngineRefPressurePa);
            thrust = Math.Max(_dyn.Engine.Thrust(uTh, pAmb), 0.0);
        }
        double tauRoll = InCoast && _cfg.RollTorqueFollowsThrust ? 0.0 : Lerp(plan.U, 3, k, f);

        // tau = r_T x T_body with r_T = (0,0,-LArm), i.e. the engine below the centre of mass - the model's own gimbal-torque relation, verbatim.
        // Lead the lateral gimbals' response while the axial thrust and roll follow the current plan step.
        (int leadNode, double leadFraction) = plan.Locate(t + _lateralTorqueLeadS);
        double leadTdx = InCoast ? 0.0 : Lerp(plan.U, 0, leadNode, leadFraction);
        double leadTdy = InCoast ? 0.0 : Lerp(plan.U, 1, leadNode, leadFraction);
        torqueModel = new double3(_dyn.LArm * leadTdy, -_dyn.LArm * leadTdx, tauRoll);
        bool noThrust = InCoast || engineOff;
        if (engineOff)
            torqueModel = default;
        // THE THRUST FLOWN, past the plan: its trim at the plan's end thrust, flown at 40 % throttle, held a Starship's gimbals 400 kN m off and pinned its RCS at the limit against them (2026-11-28).
        double thrustShare = !noThrust && double.IsFinite(flownThrustN) && flownThrustN >= 0.0 && thrust > 0.0 ? flownThrustN / thrust : 1.0;
        if (thrustShare != 1.0)
            torqueModel = new double3(torqueModel.X * thrustShare, torqueModel.Y * thrustShare, torqueModel.Z);

        // The fins, led as the gimbals are: in the coast as in the burn, a fin works in the air whether the engine burns or not.
        int fins = _dyn.FinCount;
        if (FinDeflectionDeg.Length != fins)
            FinDeflectionDeg = new double[fins];
        for (int i = 0; i < fins; i++)
            FinDeflectionDeg[i] = FinsAtLead ? Lerp(plan.U, Dynamics6Dof.IFIN + i, leadNode, leadFraction) : Lerp(plan.U, Dynamics6Dof.IFIN + i, k, f);

        // The RCS torque at the current step: thrusters answer within a pulse, so there is no lag to lead.
        if (_dyn.Rcs != null)
        {
            int r = Dynamics6Dof.IRCS;
            RcsTorqueModel = new double3(Lerp(plan.U, r, k, f), Lerp(plan.U, r + 1, k, f), Lerp(plan.U, r + 2, k, f));
            // The force the plan's own RCS control gives in its model (Dynamics6Dof's ForcePerNm), before the feedback adds its part: what the acceleration estimate takes out (SixDof.RcsForceModel).
            double3 rcsTau = RcsTorqueModel;
            double[] fpn = _dyn.Rcs.ForcePerNm;
            PlanRcsForceModel = new double3(fpn[0] * rcsTau.X + fpn[3] * rcsTau.Y + fpn[6] * rcsTau.Z,
                                            fpn[1] * rcsTau.X + fpn[4] * rcsTau.Y + fpn[7] * rcsTau.Z,
                                            fpn[2] * rcsTau.X + fpn[5] * rcsTau.Y + fpn[8] * rcsTau.Z);
        }
        else
            PlanRcsForceModel = default;

        // AXIAL THRUST IN NEWTONS, not a throttle fraction.
        //  This previously return thrust / _cfg.Tmax, and that was the systematic error behind the descend-until-it-loops behaviour. Tmax is fixed when the plan is built, so the moment the vehicle's real capability differs from it - a different ambient pressure, an engine out, propellant starvation - every commanded thrust is wrong by exactly that ratio. It is invisible to the MPC too: re-solving corrects the STATE, but the error is in the actuator mapping, so each new plan is executed just as wrongly as the last.
        //  Newtons is the honest unit for the optimiser to speak in. Converting to a throttle needs the vehicle's LIVE capability, which only the caller can measure, so that conversion belongs at the KSA boundary and not here.
        // TOTAL thrust magnitude, not just the axial component.
        //  The model's control is a VECTOR, u = (tdx, tdy, T, tau_roll): T is the AXIAL thrust and tdx/tdy are the lateral components the gimbal produces.
        // KSA's throttle sets the total thrust magnitude along the gimballed nozzle, so commanding T alone delivers a vector of length T, whose axial part is only T*cos(deflection) - short by exactly the cosine loss.
        //  Commanding |u| instead makes the axial part |u| * T/|u| = T and the lateral parts tdx, tdy: precisely the force vector the optimiser chose.
        //  Measured on a real descent this is worth almost nothing - the deflections were 0.1 to 2.2 degrees, so cos is 0.999 - and it is NOT the explanation for the 10.3% thrust shortfall seen there. It is fixed because it is wrong, not because it is large.
        thrustN = Math.Sqrt(thrust * thrust + tdx * tdx + tdy * tdy);
        thrustN = Math.Max(thrustN, 0.0);
        TrackingError = default;
        // The lateral force the magnitude is taken with: the plan's, and the attitude feedback's added below.
        double lateralX = tdx, lateralY = tdy;

        // THE ATTITUDE FEEDBACK, when there is one: a torque on top of the plan's from what the plan left of each actuator (AttitudeFeedback6Dof). The hardware's limits are the plan's over the share it was given (Scvx6DofConfig.PlanTorqueShare); the gimbals' scale with the thrust now, and give nothing in the coast.
        if (attitude != null && x != null && x.Length >= NX && plan.X.Length >= plan.Nodes * NX)
        {
            double share = _cfg.PlanTorqueShare > 0.0 ? _cfg.PlanTorqueShare : 1.0;
            double axial = Math.Max(thrust * thrustShare, 0.0);
            double lateralNm = noThrust ? 0.0 : _dyn.LArm * axial * _cfg.TanGimbal / share;
            double rollNm = noThrust && _cfg.RollTorqueFollowsThrust ? 0.0
                : _cfg.TauRollMax / share * (_cfg.RollTorqueFollowsThrust && _cfg.Tmax > 0.0 ? axial / _cfg.Tmax : 1.0);
            double[] rcsPos = null, rcsNeg = null;
            if (_dyn.Rcs != null)
            {
                rcsPos = new double[3];
                rcsNeg = new double[3];
                for (int a = 0; a < 3; a++)
                {
                    (double pos, double neg) = _cfg.RcsBounds(a);
                    double rcsShare = _cfg.PlanRcsShare > 0.0 ? _cfg.PlanRcsShare : share;
                    rcsPos[a] = pos / rcsShare;
                    rcsNeg[a] = neg / rcsShare;
                }
            }
            // The gimbals' cone is centred where the plan's is (Scvx6DofConfig.GimbalTrimX/Y): the torque of the deflection that holds the engines' own moment, (L y T, -L x T).
            var gimbalCentre = noThrust ? default
                : new double3(_dyn.LArm * _cfg.GimbalTrimY * axial, -_dyn.LArm * _cfg.GimbalTrimX * axial, 0.0);
            double3 inertia = _snapshot.Inertia;
            AttitudeFeedback6Dof.Result fb = attitude.Correct(plan, k, f, x, inertia.X, inertia.Y, inertia.Z,
                                                              torqueModel, RcsTorqueModel, lateralNm, rollNm, rcsPos, rcsNeg, simNow, gimbalCentre);
            if (!noThrust)
            {
                torqueModel += fb.Gimbal;
                // THE FEEDBACK'S DEFLECTION COSTS AXIAL THRUST TOO (2026-12-06 review, F59): the magnitude above counted only the plan's lateral force, so a feedback
                //  pushing the nozzle out to the hardware cone (about 15 deg against a catch's 9 deg plan cone) left the axial part up to 2 % short, and nothing learns
                //  it (the bias models the thrust along the measured nozzle). Its lateral force at the plan's thrust, from tau = (L tdy, -L tdx) over the share of
                //  that thrust flown, is added to the plan's current-node deflection - not the led torque, whose lead is the gimbal's own lag - and bounded by the
                //  hardware cone, so the sqrt below divides the axial part by the cosine of the deflection actually commanded.
                double perN = _dyn.LArm > 0.0 && thrustShare > 1e-3 ? 1.0 / (_dyn.LArm * thrustShare) : 0.0;
                double fbX = -fb.Gimbal.Y * perN, fbY = fb.Gimbal.X * perN;
                double fbMost = Math.Max(thrust, 0.0) * _cfg.TanGimbal / share;
                double fbLat = Math.Sqrt(fbX * fbX + fbY * fbY);
                if (double.IsFinite(fbLat) && fbLat > 0.0)
                {
                    double keep = fbLat > fbMost ? Math.Max(fbMost, 0.0) / fbLat : 1.0;
                    lateralX = tdx + fbX * keep;
                    lateralY = tdy + fbY * keep;
                    thrustN = Math.Max(Math.Sqrt(thrust * thrust + lateralX * lateralX + lateralY * lateralY), 0.0);
                }
            }
            if (_dyn.Rcs != null)
                RcsTorqueModel += fb.Rcs;
            AttitudeCorrection = fb;
        }

        // THE ROLL THAT COMES WITH THE LATERAL TORQUE, plan and feedback together, as the dynamics have it: the deflection makes it whether asked or not, so it is asked for, and the allocator solves it with pitch and yaw rather than holding it at zero with the verniers (KsaTvcAllocator.Solve's coupled).
        CoupledRollNm = noThrust ? 0.0 : RollWith(torqueModel.X, torqueModel.Y);
        torqueModel = new double3(torqueModel.X, torqueModel.Y, torqueModel.Z + CoupledRollNm);
        // What the gimbals are told, plan and feedback, for the next re-solve's anchor (FirstGimbalAnchorAt).
        _lastGimbalTorque = noThrust ? null : torqueModel;

        // THE TRACKER, when there is one: the axial thrust corrected for where the vehicle is against the plan. The torques, and the lateral thrust they come from, are the plan's. Not in the coast, where there is no thrust to correct.
        if (!InCoast && tracker != null && x != null && x.Length >= NX && plan.X.Length >= plan.Nodes * NX)
        {
            double axial = tracker.Correct(plan, k, f, x, thrust, out Tracker6Dof.Error error);
            if (double.IsFinite(axial))
            {
                thrustN = Math.Sqrt(axial * axial + lateralX * lateralX + lateralY * lateralY);
                TrackingError = error;
            }
        }
        return true;
    }

    /// <summary>
    /// Shortest-arc quaternion interpolation, scalar-first. Sign-corrected first: q and -q are the same rotation, so without that the interpolation can take the long way round through zero and produce a degenerate mid-path attitude.
    /// Falls back to normalised lerp when the endpoints are nearly parallel, where the slerp formula divides by ~0.
    /// </summary>
    private static void Slerp(ReadOnlySpan<double> a, ReadOnlySpan<double> b, double t, Span<double> outQ)
    {
        double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
        double sign = dot < 0.0 ? -1.0 : 1.0;
        dot = Math.Abs(dot);

        double wa, wb;
        if (dot > 0.9995)
        {
            wa = 1.0 - t;
            wb = t;
        }
        else
        {
            double theta = Math.Acos(Math.Clamp(dot, -1.0, 1.0));
            double s = Math.Sin(theta);
            wa = Math.Sin((1.0 - t) * theta) / s;
            wb = Math.Sin(t * theta) / s;
        }

        double n = 0.0;
        for (int i = 0; i < 4; i++)
        {
            outQ[i] = wa * a[i] + wb * sign * b[i];
            n += outQ[i] * outQ[i];
        }
        n = Math.Sqrt(n);
        if (n < 1e-12)
        {
            outQ[0] = 1.0; outQ[1] = outQ[2] = outQ[3] = 0.0;
            return;
        }
        for (int i = 0; i < 4; i++)
            outQ[i] /= n;
    }

    private double Lerp(double[] a, int off, int k, double f)
    {
        int k1 = Math.Min(k + 1, _n - 1);
        return a[k * NU + off] * (1 - f) + a[k1 * NU + off] * f;
    }

    /// <summary>Plan node 0 in model coordinates - where the plan believes the vehicle is.</summary>
    public double3 PlanOrigin => HasPlan
        ? new double3(_planX[0], _planX[1], _planX[2])
        : default;

    /// <summary>How far the vehicle has drifted from the plan it is flying. Pure diagnostics - nothing acts on it.</summary>
    public void Diagnostics(double[] x, out double posErrM, out double velErrMs, out double attErrDeg)
    {
        posErrM = velErrMs = attErrDeg = 0.0;
        if (!HasPlan)
            return;

        Ksa6DofPlan plan = _published;
        if (plan == null)
            return;
        (int k, double f) = plan.Locate(PlanElapsed);
        int k1 = Math.Min(k + 1, _n - 1);

        double Sx(int off) => _planX[k * NX + off] * (1 - f) + _planX[k1 * NX + off] * f;

        posErrM = Math.Sqrt(
            (Sx(0) - x[0]) * (Sx(0) - x[0]) +
            (Sx(1) - x[1]) * (Sx(1) - x[1]) +
            (Sx(2) - x[2]) * (Sx(2) - x[2]));
        velErrMs = Math.Sqrt(
            (Sx(3) - x[3]) * (Sx(3) - x[3]) +
            (Sx(4) - x[4]) * (Sx(4) - x[4]) +
            (Sx(5) - x[5]) * (Sx(5) - x[5]));

        double pw = Sx(6), pxq = Sx(7), pyq = Sx(8), pzq = Sx(9);
        double nrm = Math.Sqrt(pw * pw + pxq * pxq + pyq * pyq + pzq * pzq);
        if (nrm < 1e-12)
            return;
        KsaFrameBridge.QuatToMatrix(pw / nrm, pxq / nrm, pyq / nrm, pzq / nrm, out _, out _, out double3 planZ);
        KsaFrameBridge.QuatToMatrix(x[6], x[7], x[8], x[9], out _, out _, out double3 curZ);
        double d = Math.Clamp(double3.Dot(double3.Normalize(planZ), double3.Normalize(curZ)), -1.0, 1.0);
        attErrDeg = Math.Acos(d) * 180.0 / Math.PI;
    }
}
