using AdvancedFlightComputer.Guidance.Scvx.SixDof;

namespace AdvancedFlightComputer.Guidance.Scvx.ThreeDof;

public enum Phase3Dof
{
    /// <summary>Nothing planned yet.</summary>
    Idle,
    /// <summary>The cold glide-and-burn solve is running; the caller flies its own glide meanwhile.</summary>
    Converging,
    /// <summary>Glide and burn, ignition time free: the plan decides when to light.</summary>
    Glide,
    /// <summary>Ignition committed, engine still off: the burn-only problem plans from the state predicted at ignition.</summary>
    Locked,
    /// <summary>Engine lit, burn-only problem from the measured state.</summary>
    Burn,
}

/// <summary>
/// When the solver's units are sized to the problem. See <see cref="Guidance3Dof.Settings.Scaling"/>.
/// </summary>
public enum ScalingMode
{
    /// <summary>Never: the config's scales throughout, as 3dof.py.</summary>
    Fixed,
    /// <summary>When a solver starts - the two-phase one at the cold solve, the burn-only one at the lock - as the 6-DOF sizes at engage and at each node-ladder rebuild.</summary>
    AtLock,
    /// <summary>Before every solve, from what is left.</summary>
    EverySolve,
}

/// <summary>
/// One published plan: immutable, so the sim thread can read it while the next one is being solved.
///
/// Node 0 sits at <see cref="StartTime"/>, which is the measurement time for every plan but the burn plans made while ignition is locked - those start at the committed ignition, in the future, from the state predicted there.
/// </summary>
public sealed record Plan3Dof(
    double[] X, double[] U, int Nodes, int GlideIntervals,
    double SigmaGlide, double SigmaBurn, double StartTime, double SolveTime,
    Phase3Dof Phase, double GatedDefect)
{
    public double IgnitionTime => StartTime + SigmaGlide;
    public double EndTime => StartTime + SigmaGlide + SigmaBurn;

    /// <summary>The model the plan was solved with, whose thrust law gives its throttles their meaning. The guidance's own model moves on with every estimate, including through refused re-solves, so a plan read later needs this one, not that.</summary>
    public KsaPointMassModel? Model { get; init; }

    /// <summary>State and control at sim time <paramref name="simTime"/>, clamped to the plan's span.</summary>
    public void Sample(double simTime, Span<double> x, Span<double> u)
        => Resample3Dof.Sample(X, U, Nodes, GlideIntervals, SigmaGlide, SigmaBurn, simTime - StartTime, x, u);
}

/// <summary>
/// The receding-horizon glide-and-burn guidance, independent of the game so it can be flown closed loop offline.
///
/// THREE PHASES, AND THE IGNITION BETWEEN THEM.
///
/// GLIDE. Each cycle re-solves the two-phase problem from the measured state, both durations free, seeded with the last plan resampled onto the new horizon. The glide's duration is the time to ignition, and it is the optimiser's to choose.
///
/// LOCK. When the time to ignition falls to <see cref="Settings.LockSeconds"/>, the ignition time is COMMITTED and the glide phase is dropped - not at ignition, a few seconds before it, so the change of problem never coincides with lighting the engine. THE LAST TWO-PHASE PLAN IS THEN FLOWN OPEN LOOP TO IGNITION (<see cref="LockPlan"/>): its glide runs on into its burn's opening attitude, continuous as every plan before it was, so nothing turns the craft that a plan did not ask for. The burn-only problem (the same subproblem class with no glide intervals) plans from the state PREDICTED at the committed ignition: the measured state carried along that plan's attitude through the seconds left, every cycle, with node 0's body axis held within a small cone of the attitude the plan reaches there. That is still closed loop on the burn - a dispersion before ignition shows up in the prediction and the burn plans for it - but the ignition time and the attitude up to it stop moving, which is the one decision not worth re-making against a model whose bias the solver cannot null. Until 2026-11-18 the craft turned instead from its command towards the burn plan's opening attitude, a scripted turn no plan had made; when the plan it locked on was two seconds stale and every locked re-solve was refused, that turn swung the booster across retrograde at 10 deg/s three seconds before ignition.
///
/// BURN. At ignition the prediction horizon is zero, so node 0 is simply the measured state and the cone has closed: nothing switches. The burn is re-solved from the measured state each cycle with the burn's throttle ceiling released, which still stops short of full: the rest is the tracker's (<see cref="BurnTracker3Dof"/>), which flies the plan between re-solves.
///
/// The swap is cheap because the burn-only problem is seeded with the burn the two-phase plan already holds; offline it takes four iterations. Until it has a plan of its own, the two-phase plan's burn, re-timed to the committed ignition, is published in its place, so there is never a moment without one.
///
/// A PLAN IS PUBLISHED ONLY IF IT IS FLYABLE: its true dynamics defect, weighted by how far ahead each interval is, must be inside the per-channel tolerances, as the 6-DOF gate does. A refused cycle keeps the previous plan.
/// </summary>
public sealed class Guidance3Dof : IDisposable
{
    public void Dispose()
    {
        _two.Dispose();
        _burn.Dispose();
    }
    private const int NX = PointMass3Dof.NX;
    private const int NU = PointMass3Dof.NU;

    public sealed record Settings
    {
        /// <summary>Time to ignition at which it is committed and the glide phase dropped, s: from here the plan locked on is flown open loop to ignition (<see cref="LockPlan"/>). 4 s until 2026-11-18; 2.5 s keeps the glide re-solving closer to the ground, where the dispersions are, and still leaves the burn-only solves two dozen cycles before the engine lights.</summary>
        public double LockSeconds { get; init; } = 2.5;

        /// <summary>
        /// Throttle the plan may use before ignition is committed, and after. Two margins, stacked:
        ///  - glide to burn: the headroom a committed ignition needs to absorb arriving late. Equal ceilings leave the burn-only re-solves nothing to plan a dispersion with, and offline (--3dof-mpc --glide-ceiling 0.9 --burn-ceiling 0.9) every case is refused through the burn;
        ///  - burn to full: what <see cref="BurnTracker3Dof"/> may use between re-solves. With the plan allowed full throttle a min-fuel burn rides it, and a burn lit a second late or an engine 8 % weak reaches the aim point at 17-37 m/s.
        /// 0.88 and 0.95 passed every --3dof-mpc case against the 20 m, 2 m/s aim point the burn ended on then (--aim-height 20 --aim-sink 2), at about 2 % more propellant than 0.9 and 1.0. The glide ceiling is the sensitive one, both ways: at 0.9 a burn lit a second late still reaches the aim point at 36 m/s, and below 0.88 the cold solve gets fragile - at 0.85 --3dof-far gives up from 7 of its 15 starts, one of them 45 km up, against 4, all above 69 km, at 0.88 and 0.9; at 0.8 the --3dof-mpc 2 km cross-range cold solve fails too.
        /// </summary>
        public double GlideThrottleCeiling { get; init; } = 0.88;
        public double BurnThrottleCeiling { get; init; } = 0.95;

        /// <summary>
        /// The acceleration limit's headroom, the same idea as the ceilings': the glide plan, which times the ignition, is held to the landing limit over this, and the burn re-solves and 6-DOF to the limit itself. Without it the burn plans to the very limit its ignition was timed on, and a dispersion leaves it nothing to stop with: offline, on a booster with the game's thrust to weight (--3dof-mpc --engine-scale 2), the plans traded the soft terminal speed for the limit instead and touched down at 4-10 m/s. A ratio of 1.3 landed those at 0.7-1.7 m/s, a second's late ignition included - measured with the ignition timed at 3 g and the burn allowed 3.9 g; this arrangement keeps the same ratio under the landing limit instead (ignition at 2.3 g, burn to 3 g), and on 2026-10-09 passed 8 of 10 --3dof-mpc cases at both engine scales, peaking at 2.8-3.2 g, against 5 and 2 of 10 with the ignition timed at 3 g and the burn unlimited (5.2-5.8 g at --engine-scale 2). 1.15 was not enough. Read by the caller building the two configs; see GlideAccelMax.
        /// </summary>
        public double AccelHeadroom { get; init; } = 1.3;

        /// <summary>The glide plan's acceleration limit for a landing limit of <paramref name="burnLimit"/>, m/s^2; 0 stays 0.</summary>
        public double GlideAccelMax(double burnLimit) => burnLimit > 0.0 ? burnLimit / Math.Max(AccelHeadroom, 1.0) : 0.0;

        public int ColdIterations { get; init; } = 150;

        /// <summary>
        /// ADMM iterations per subproblem, cold and warm, and the one escalated retry of a subproblem that only ran out of them. A bounded worst case is what keeps a solve from stalling for seconds; a truncated solve counts as a failure, never as a step. See Ksa6DofGuidance.ColdAdmmCap.
        /// </summary>
        public int ColdAdmmCap { get; init; } = 20_000;
        public int WarmAdmmCap { get; init; } = 2_000;
        public int EscalatedAdmmCap { get; init; } = 8_000;

        /// <summary>A glide longer than this, s, gets the cold cap for its warm re-solves' escalated retry. From high up (entry engages on dynamic pressure, about 37 km) the same 12 glide intervals are 8 s each and the subproblem is harder: re-solves that only ran out of iterations were refused 20 at a time and the plan dropped (harness, 2026-11-20). Close in, where the intervals are back to their proven size, the caps are as they were.</summary>
        public double LongGlideS { get; init; } = 40.0;
        public int WarmIterations { get; init; } = 3;
        public int SwapIterations { get; init; } = 12;

        /// <summary>Wall-clock budget per warm cycle, and for a cycle after a refusal, ms. See Ksa6DofGuidance.CycleBudgetMs.</summary>
        public double CycleBudgetMs { get; init; } = 60.0;
        public double RecoveryBudgetMs { get; init; } = 200.0;

        /// <summary>Trust region a warm cycle starts from.</summary>
        public double WarmTrustRegion { get; init; } = 0.05;

        /// <summary>Seconds of turning node 0's body axis is allowed from the measured attitude, at the rate limit, outside the lock.</summary>
        public double AnchorSeconds { get; init; } = 1.0;

        /// <summary>Smallest anchor cone, radians: the attitude loop is never exactly on its command.</summary>
        public double AnchorFloor { get; init; } = 2.0 * Math.PI / 180;

        /// <summary>Floor for the counted-down burn, s.</summary>
        public double MinimumBurnTime { get; init; } = 0.25;

        /// <summary>Per-channel defect tolerance for publishing, SI: m, m/s, kg.</summary>
        public double[] DefectTolerance { get; init; } = [2, 2, 2, 0.5, 0.5, 0.5, 5];

        /// <summary>
        /// The position and velocity tolerances grow with the speed at the plan's start: at least DefectTolerance, and this share of the speed (velocity) or this many seconds of it (position). Under 250 m/s they are DefectTolerance as they always were; at 600 m/s through max q, 1.2 m/s and 6 m. A glide taken over from 45 km had its plans refused for a 0.6 m/s defect in the first interval (2026-11-20, harness): an error the next re-solve, a tenth of a second later, takes back, at a speed where it moves the landing by nothing.
        /// </summary>
        public double VelocityToleranceShare { get; init; } = 0.002;
        public double PositionToleranceS { get; init; } = 0.01;

        /// <summary>Seconds of plan judged at full strength, and the allowance at its far end. See Scvx6DofSolver.WeightedDefect.</summary>
        public double CommitHorizonS { get; init; } = 2.0;
        public double HorizonFarSlack { get; init; } = 25.0;

        /// <summary>
        /// When the solver's units are resized to the problem left - see <see cref="Rescale"/>. Under test: the three modes are compared by --3dof-mpc --scaling all.
        /// </summary>
        public ScalingMode Scaling { get; init; } = ScalingMode.EverySolve;

        /// <summary>Smallest length scale, m, so the last metres of a burn are not divided by nearly nothing.</summary>
        public double MinLengthScale { get; init; } = 30.0;

        /// <summary>
        /// Bounds on the warm re-solves' duration scale, s. It is set ONCE, when the cold plan publishes, from its burn time - not resized with the time left; the cold solve runs on its own, see <see cref="Rescale"/>.
        /// </summary>
        public double MinSigmaScale { get; init; } = 5.0;
        public double MaxSigmaScale { get; init; } = 30.0;

        /// <summary>Bounds on the cold solve's duration scale, s: the seed's whole duration, glide and burn, held inside these (see <see cref="Rescale"/>).</summary>
        public double MinColdSigmaScale { get; init; } = 30.0;
        public double MaxColdSigmaScale { get; init; } = 60.0;

        /// <summary>Integration step for the ignition prediction, s.</summary>
        public double PredictionStep { get; init; } = 0.05;
    }

    private readonly Settings _set;
    public double IgnitionLockLeadS => _set.LockSeconds;
    private readonly Scvx3DofSolver _two, _burn;
    private double[] _xf = new double[6];
    private bool _burnStarted;
    private volatile Plan3Dof? _published;
    private volatile Plan3Dof? _lockPlan;

    /// <summary>
    /// The two-phase plan the ignition was locked on, flown open loop from the lock to ignition (see the type summary): its attitude up to <see cref="CommittedIgnition"/>. Null before the lock. Set before the lock publishes its stand-in, so a reader that sees a Locked plan sees this.
    /// </summary>
    public Plan3Dof? LockPlan => _lockPlan;

    public Phase3Dof Phase { get; private set; } = Phase3Dof.Idle;
    public Plan3Dof? Published => _published;
    public double CommittedIgnition { get; private set; } = double.NaN;
    public string Error { get; private set; } = "";
    public int ConsecutiveRefusals { get; private set; }
    public int LastIterations { get; private set; }
    public double LastSolveMs { get; private set; }

    /// <summary>ADMM iterations the last solve spent, over all its SCvx iterations.</summary>
    public int LastAdmmIterations { get; private set; }
    public double LastGatedDefect { get; private set; } = double.NaN;
    public string LastGatedChannel { get; private set; } = "-";
    public ScvxStatus LastStatus { get; private set; }

    /// <summary>The model the next solve uses; swap it between cycles to hand in corrected aerodynamics.</summary>
    public KsaPointMassModel Model { get; set; }

    public Scvx3DofConfig GlideConfig => _two.Config;
    public Scvx3DofConfig BurnConfig => _burn.Config;
    public Settings Options => _set;

    public Guidance3Dof(Scvx3DofConfig glideConfig, Scvx3DofConfig burnConfig, KsaPointMassModel model, Settings? settings = null)
    {
        if (!glideConfig.HasGlide) throw new ArgumentException("the glide config needs glide intervals");
        if (burnConfig.HasGlide) throw new ArgumentException("the burn config must have no glide intervals");
        if (!burnConfig.AttitudeAnchor) throw new ArgumentException("the burn config must allocate the attitude anchor");
        _set = settings ?? new Settings();
        Model = model;
        _two = new Scvx3DofSolver(glideConfig, model) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        _burn = new Scvx3DofSolver(burnConfig, model) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        SetAdmmCaps(_set.WarmAdmmCap);
    }

    /// <summary>
    /// Moves the plans' end to <paramref name="xf"/> (position and velocity, in the frame of the site as it now is) and the CoM's floor to its height, for the next
    /// re-solve, glide and burn alike, without a cold start. The floor is the end's height (Ksa3DofSetup.Config's comFloorM, the vehicle height), which the
    /// subproblem reads at every assembly (Scvx3DofSubproblemScs), as it reads the end.
    ///  WHY (review, 2026-12-07). A catch waved off in the glide (StepRetroCatchNoPlanBackstop) moves the site to the divert and gives the craft its own heights
    ///  back, but the guidance kept the end it was begun with, the catch's CoM a fitting's height BELOW its site (about -30 m for a Super Heavy), and its floor
    ///  there: every re-solve after the wave-off aimed the glide and its burn about 30 m under the divert's ground.
    /// </summary>
    /// <summary>The terminal position and velocity the plans end at, site frame (a copy).</summary>
    public double[] End => (double[])_xf.Clone();

    /// <summary>
    /// The line the glide ends on, for a catch flown in along its open side (Scvx3DofConfig.ApproachLineWeight): at ignition the craft on the horizontal line
    /// n . r = <paramref name="offset"/> (site frame, m) and moving along it. Off with <paramref name="on"/> false. Read at the next assembly; set between solves.
    ///  THE GATE (2026-12-13, Scvx3DofConfig.ApproachGateWeight): with <paramref name="gateOn"/> the speed along the line, the unit direction (<paramref name="alongX"/>,
    ///  <paramref name="alongY"/>), is held to <paramref name="gateSpeedMs"/> at ignition as well (NaN keeps the config's dead band), so the glide hands the burn a
    ///  near-vertical approach down the catch's axis. Off with the line.
    /// </summary>
    public void SetApproachLine(bool on, double normalX, double normalY, double offset,
                                bool gateOn = false, double alongX = 0.0, double alongY = 0.0, double gateSpeedMs = double.NaN)
    {
        foreach (Scvx3DofConfig cfg in new[] { _two.Config, _burn.Config })
        {
            cfg.ApproachOn = on;
            cfg.ApproachNormalX = normalX;
            cfg.ApproachNormalY = normalY;
            cfg.ApproachOffset = offset;
            cfg.ApproachGateOn = on && gateOn;
            // The direction whenever the line is on: the funnel (SetApproachFunnel) measures along it too; the gate's rows read it only with the gate on.
            cfg.ApproachAlongX = on ? alongX : 0.0;
            cfg.ApproachAlongY = on ? alongY : 0.0;
            if (!on)
                cfg.ApproachFunnelOn = false;
            if (double.IsFinite(gateSpeedMs) && gateSpeedMs >= 0.0)
                cfg.ApproachGateSpeedMs = gateSpeedMs;
        }
    }

    /// <summary>
    /// The approach funnel (Scvx3DofConfig.ApproachFunnelWeight, 2026-12-13): with <paramref name="on"/> (and the line on, which gives its direction) the speed along the
    /// approach line on every glide node is held under <paramref name="speedMs"/> at and under <paramref name="baseM"/>, widening <paramref name="perM"/> m/s a metre
    /// above it. Both configs; vacuous in a burn-only solve. Read at the next assembly; set between solves.
    /// </summary>
    public void SetApproachFunnel(bool on, double speedMs, double baseM, double perM)
    {
        foreach (Scvx3DofConfig cfg in new[] { _two.Config, _burn.Config })
        {
            cfg.ApproachFunnelOn = on && cfg.ApproachOn;
            if (double.IsFinite(speedMs) && speedMs >= 0.0) cfg.ApproachFunnelSpeedMs = speedMs;
            if (double.IsFinite(baseM)) cfg.ApproachFunnelBaseM = baseM;
            if (double.IsFinite(perM) && perM >= 0.0) cfg.ApproachFunnelPerM = perM;
        }
    }

    /// <summary>
    /// How long before the glide's ignition the approach line and gate start to hold (Scvx3DofConfig.ApproachLeadS, 2026-12-14): the hand-over's lead, so the glide is
    /// lined up when touchdown takes it, not only at its own ignition. Zero or NaN holds them at ignition alone. Both configs; read at the next assembly.
    /// </summary>
    public void SetApproachLead(double leadS)
    {
        double lead = double.IsFinite(leadS) && leadS > 0.0 ? leadS : 0.0;
        _two.Config.ApproachLeadS = lead;
        _burn.Config.ApproachLeadS = lead;
    }

    /// <summary>The approach line's and gate's lead before ignition, s (SetApproachLead).</summary>
    public double ApproachLeadS => _two.Config.ApproachLeadS;

    /// <summary>Whether the approach funnel binds (SetApproachFunnel) and the glide's config allocates it.</summary>
    public bool ApproachFunnelOn => _two.Config.ApproachFunnelOn && _two.Config.ApproachFunnelWeight > 0.0;

    /// <summary>Whether the plans end on an approach line (SetApproachLine).</summary>
    public bool ApproachLineOn => _two.Config.ApproachOn;

    /// <summary>Whether the approach gate binds (SetApproachLine's gateOn) and the glide's config allocates it.</summary>
    public bool ApproachGateOn => _two.Config.ApproachGateOn && _two.Config.ApproachGateWeight > 0.0;

    /// <summary>
    /// The late glide's angle-of-attack cap (Scvx3DofConfig.LateAlphaMaxDeg, 2026-12-13): <paramref name="deg"/> on glide nodes at or under <paramref name="belowM"/>
    /// (site frame), widening to the glide's own limit over <paramref name="rampM"/> above it; 0 for none. Both configs; the burn-only one has no glide nodes, so it is
    /// vacuous there. Read at the next assembly; set between solves.
    /// </summary>
    public void SetLateAlpha(double deg, double belowM, double rampM)
    {
        foreach (Scvx3DofConfig cfg in new[] { _two.Config, _burn.Config })
        {
            cfg.LateAlphaMaxDeg = double.IsFinite(deg) ? Math.Max(deg, 0.0) : 0.0;
            if (double.IsFinite(belowM)) cfg.LateAlphaBelowM = belowM;
            if (double.IsFinite(rampM)) cfg.LateAlphaRampM = Math.Max(rampM, 0.0);
        }
    }

    /// <summary>The late glide's angle-of-attack cap in use, deg, 0 for none (SetLateAlpha).</summary>
    public double LateAlphaDeg => _two.Config.LateAlphaMaxDeg;

    public void Retarget(double[] xf)
    {
        if (xf == null || xf.Length != 6)
            throw new ArgumentException("xf is terminal position and velocity, 6 long");
        _two.Config.StateMin[PointMass3Dof.IR + 2] = xf[2];
        _burn.Config.StateMin[PointMass3Dof.IR + 2] = xf[2];
        _xf = (double[])xf.Clone();
    }

    // ------------------------------------------------------------------- cold

    /// <summary>
    /// Seed and start the cold glide-and-burn solve from <paramref name="x0"/>, measured at <paramref name="now"/>. Run it with <see cref="StepCold"/>, as many iterations a call as the caller can spare.
    /// </summary>
    public bool BeginCold(double[] x0, double[] xf, double now, Seed3Dof.Options seed)
    {
        _xf = (double[])xf.Clone();
        _two.Model = Model;
        _two.Config.ThrottleCeiling = _set.GlideThrottleCeiling;
        _two.SetAttitudeAnchor([0, 0, 0], Math.PI);
        _two.SetAttitudeRateAnchor(default);
        _xf = (double[])xf.Clone();
        if (!Seed3Dof.TryBuild(Model, _two.Config, x0, xf, seed, out double[] xs, out double[] us,
                               out double sg, out double sb))
        {
            Error = "no seed";
            return false;
        }
        if (_set.Scaling != ScalingMode.Fixed)
        {
            Rescale(_two.Config, x0);
            // The cold solve on the seed's whole duration; the warm re-solves get the burn time once it publishes (see Rescale).
            _two.Config.SigmaScale = _burn.Config.SigmaScale = Math.Clamp(sg + sb, _set.MinColdSigmaScale, _set.MaxColdSigmaScale);
        }
        _two.Initialize(x0, xf, xs, us, sg, sb);
        _two.MaxSubproblemIterations = _two.EscalatedSubproblemIterations = _set.ColdAdmmCap;
        _coldStart = now;
        _coldIterations = 0;
        _burnStarted = false;
        CommittedIgnition = double.NaN;
        ConsecutiveRefusals = 0;
        _lockPlan = null;
        _published = null;
        Phase = Phase3Dof.Converging;
        Error = "converging";
        return true;
    }

    private double _coldStart;
    private int _coldIterations;

    /// <summary>The measured turn of the thrust axis this cycle, or null; see <see cref="Update"/>.</summary>
    private double[]? _attitudeRate;

    /// <summary>
    /// Advance the cold solve by up to <paramref name="iterations"/> SCvx iterations. Publishes and moves to the glide on convergence; false while still converging, and once it has given up (see <see cref="Error"/>).
    /// </summary>
    public bool StepCold(int iterations)
    {
        if (Phase != Phase3Dof.Converging) return Phase == Phase3Dof.Glide;
        var sw = System.Diagnostics.Stopwatch.StartNew();
        ScvxStatus st = _two.Solve(iterations);
        _coldIterations += _two.Trace.Count == 0 ? 0 : iterations;
        LastSolveMs = sw.Elapsed.TotalMilliseconds;
        LastIterations = _two.IterationCount;
        LastStatus = st;
        // A STALLED cold solve may still hold a plan: every step rejected at the smallest trust region, the defect stuck just above SCvx's normalised convergence test, yet inside the physical gate the warm re-solves publish on. Headless on 2026-10-08 the 2stage_controlled booster's cold solves sat at a normalised defect of 0.0021 against 0.001 - about 0.3 m/s at node 0 - for all 150 iterations, from every altitude down to the ground, and the booster glided in unguided. Such a plan is published rather than thrown away; one outside the gate is not.
        bool stalled = _two.TrustRegion <= _two.TrustRegionMin * 1.001 && Stalled(_two.Trace, ColdStallIterations);
        if ((st == ScvxStatus.Converged || stalled) && Gate(_two, out double gated))
        {
            SetAdmmCaps(_set.WarmAdmmCap);
            Publish(_two, _coldStart, _coldStart, Phase3Dof.Glide, gated);
            // The warm re-solves' duration scale, once, for both solvers: the plan's burn time, as the 6-DOF sizes its own from the burn time at engage.
            if (_set.Scaling != ScalingMode.Fixed)
                _two.Config.SigmaScale = _burn.Config.SigmaScale = Math.Clamp(_two.SigmaBurn, _set.MinSigmaScale, _set.MaxSigmaScale);
            Phase = Phase3Dof.Glide;
            Error = "";
            return true;
        }
        if (st is ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed || _two.IterationCount >= _set.ColdIterations)
        {
            Error = $"cold solve gave up after {_two.IterationCount} iterations ({st}, defect gate {LastGatedDefect:F1}x on {LastGatedChannel})";
            Phase = Phase3Dof.Idle;
        }
        return false;
    }

    // ------------------------------------------------------------------- warm

    /// <summary>
    /// One receding-horizon cycle from the measured state. <paramref name="attitude"/> is the measured thrust axis in the model frame, and <paramref name="attitudeRate"/> its measured rate of change (w x b, 1/s), which the turn-acceleration limit starts the plan from; null for not known. Moves through the lock and into the burn as the committed times arrive; true if a new plan was published.
    /// </summary>
    public bool Update(double[] x0, double[] attitude, double now, double[]? attitudeRate = null)
    {
        Plan3Dof? plan = _published;
        if (plan == null) return false;
        _attitudeRate = attitudeRate;

        return Phase switch
        {
            Phase3Dof.Glide => plan.IgnitionTime - now <= _set.LockSeconds
                ? Lock(plan, x0, attitude, now)
                : UpdateGlide(plan, x0, attitude, now),
            Phase3Dof.Locked => now >= CommittedIgnition
                ? StartBurn(x0, attitude, now)
                : UpdateLocked(plan, x0, attitude, now),
            Phase3Dof.Burn => UpdateBurn(plan, x0, attitude, now),
            _ => false,
        };
    }

    private bool UpdateGlide(Plan3Dof plan, double[] x0, double[] attitude, double now)
    {
        double elapsed = Math.Max(0.0, now - plan.StartTime);
        double sigG = plan.SigmaGlide - elapsed;
        double sigB = plan.SigmaBurn;
        Scvx3DofConfig cfg = _two.Config;
        var xs = new double[cfg.Nodes * NX];
        var us = new double[cfg.Nodes * NU];
        Resample3Dof.Resample(plan.X, plan.U, plan.Nodes, plan.GlideIntervals, plan.SigmaGlide, plan.SigmaBurn, elapsed,
                              cfg.Nodes, cfg.GlideIntervals, sigG, sigB, cfg.ThrottleFloor, xs, us);
        AnchorSeed(x0, xs, cfg.Nodes);
        OpenOn(us, attitude);

        _two.Model = Model;
        cfg.ThrottleCeiling = _set.GlideThrottleCeiling;
        _two.SetAttitudeAnchor(attitude, AnchorCone(_set.AnchorSeconds));
        _two.SetAttitudeRateAnchor(_attitudeRate);
        _two.EscalatedSubproblemIterations = sigG > _set.LongGlideS
            ? Math.Max(_set.ColdAdmmCap, _set.EscalatedAdmmCap)
            : Math.Max(_two.MaxSubproblemIterations, _set.EscalatedAdmmCap);
        return Solve(_two, x0, xs, us, sigG, sigB, now, now, Phase3Dof.Glide, _set.WarmIterations, reseed: true);
    }

    /// <summary>
    /// Commit the ignition and drop the glide: publish the two-phase plan's burn re-timed to the committed ignition, then solve the burn-only problem from the predicted ignition state.
    /// </summary>
    private bool Lock(Plan3Dof plan, double[] x0, double[] attitude, double now)
    {
        CommittedIgnition = Math.Max(plan.IgnitionTime, now);
        _lockPlan = plan;
        Scvx3DofConfig cfg = _burn.Config;
        var xs = new double[cfg.Nodes * NX];
        var us = new double[cfg.Nodes * NU];
        Resample3Dof.Resample(plan.X, plan.U, plan.Nodes, plan.GlideIntervals, plan.SigmaGlide, plan.SigmaBurn, plan.SigmaGlide,
                              cfg.Nodes, 0, 0.0, plan.SigmaBurn, cfg.ThrottleFloor, xs, us);
        // The stand-in: the plan's own burn, starting at the committed ignition.
        _published = new Plan3Dof((double[])xs.Clone(), (double[])us.Clone(), cfg.Nodes, 0, 0.0, plan.SigmaBurn,
                                  CommittedIgnition, now, Phase3Dof.Locked, plan.GatedDefect) { Model = plan.Model };
        Phase = Phase3Dof.Locked;
        _burnStarted = false;
        return UpdateLocked(_published, x0, attitude, now);
    }

    private bool UpdateLocked(Plan3Dof plan, double[] x0, double[] attitude, double now)
    {
        Scvx3DofConfig cfg = _burn.Config;
        double toGo = Math.Max(0.0, CommittedIgnition - now);
        var xs = (double[])plan.X.Clone();
        var us = (double[])plan.U.Clone();
        // Flown open loop to ignition: the plan the ignition was locked on, or the burn's opening attitude held if there is none.
        Plan3Dof? flown = _lockPlan;
        double[] predicted = flown != null
            ? PredictAlong(x0, flown, now, toGo, out double[] opening, out double[] rateAtIgnition)
            : PredictHeld(x0, plan.U.AsSpan(0, 3).ToArray(), toGo, out opening, out rateAtIgnition);
        Array.Copy(predicted, xs, NX);

        _burn.Model = Model;
        cfg.ThrottleCeiling = _set.BurnThrottleCeiling;
        // The burn opens where that plan leaves the craft, within the cone the glide re-solves anchor in; and continues the turn the plan is making there.
        _burn.SetAttitudeAnchor(opening, AnchorCone(_set.AnchorSeconds));
        _burn.SetAttitudeRateAnchor(cfg.AttitudeAccelMax > 0.0 ? rateAtIgnition : null);
        bool first = !_burnStarted;
        _burnStarted = true;
        return Solve(_burn, predicted, xs, us, 0.0, plan.SigmaBurn, CommittedIgnition, now, Phase3Dof.Locked,
                     first ? _set.SwapIterations : _set.WarmIterations, reseed: !first);
    }

    private bool StartBurn(double[] x0, double[] attitude, double now)
    {
        Phase = Phase3Dof.Burn;
        return UpdateBurn(_published!, x0, attitude, now);
    }

    private bool UpdateBurn(Plan3Dof plan, double[] x0, double[] attitude, double now)
    {
        Scvx3DofConfig cfg = _burn.Config;
        double elapsed = Math.Max(0.0, now - plan.StartTime);
        double sigB = Math.Max(plan.SigmaBurn - elapsed, _set.MinimumBurnTime);
        var xs = new double[cfg.Nodes * NX];
        var us = new double[cfg.Nodes * NU];
        Resample3Dof.Resample(plan.X, plan.U, plan.Nodes, plan.GlideIntervals, plan.SigmaGlide, plan.SigmaBurn, elapsed,
                              cfg.Nodes, 0, 0.0, sigB, cfg.ThrottleFloor, xs, us);
        AnchorSeed(x0, xs, cfg.Nodes);
        OpenOn(us, attitude);

        _burn.Model = Model;
        cfg.ThrottleCeiling = _set.BurnThrottleCeiling;
        // A burn that runs short of its floor keeps that floor rather than asking the bounds for a burn shorter than they allow.
        cfg.BurnSigmaMin = Math.Min(cfg.BurnSigmaMin, _set.MinimumBurnTime);
        _burn.SetAttitudeAnchor(attitude, AnchorCone(_set.AnchorSeconds));
        _burn.SetAttitudeRateAnchor(_attitudeRate);
        bool reseed = _burnStarted;
        _burnStarted = true;
        return Solve(_burn, x0, xs, us, 0.0, sigB, now, now, Phase3Dof.Burn, _set.WarmIterations, reseed);
    }

    /// <summary>
    /// Anchor a resampled seed at the measured state: node 0 IS the vehicle, and every later node's mass moves with node 0's. The engine burns the same whatever the mass, so the shift keeps the seed's mass channel as consistent as the plan was; moving node 0 alone put the whole difference into the first interval's defect, and with the tracker flying off the plan's throttle that refused the re-solves on mass.
    /// </summary>
    private static void AnchorSeed(double[] x0, double[] xs, int nodes)
    {
        double dm = x0[PointMass3Dof.IM] - xs[PointMass3Dof.IM];
        Array.Copy(x0, xs, NX);
        for (int k = 1; k < nodes; k++)
            xs[k * NX + PointMass3Dof.IM] += dm;
    }

    /// <summary>
    /// Seed node 0's body axis with the anchor - the attitude last commanded - so the reference already satisfies the anchor and the plan opens where the command is. The resampled plan's own opening attitude is a cycle stale.
    /// </summary>
    private static void OpenOn(double[] us, double[] attitude)
    {
        double len = Math.Sqrt(attitude[0] * attitude[0] + attitude[1] * attitude[1] + attitude[2] * attitude[2]);
        if (!(len > 0.5)) return;
        for (int j = 0; j < 3; j++) us[PointMass3Dof.IB + j] = attitude[j] / len;
    }

    private bool Solve(Scvx3DofSolver solver, double[] x0, double[] xs, double[] us, double sigG, double sigB,
                       double startTime, double now, Phase3Dof phase, int iterations, bool reseed)
    {
        var sw = System.Diagnostics.Stopwatch.StartNew();
        // Every solve, or only when this solver starts, which for the burn is the lock.
        if (_set.Scaling == ScalingMode.EverySolve || (_set.Scaling == ScalingMode.AtLock && !reseed))
            Rescale(solver.Config, x0);
        double tr = ConsecutiveRefusals > 0 ? solver.TrustRegionMax : _set.WarmTrustRegion;
        if (reseed)
        {
            solver.SetTerminal(_xf);
            solver.Reseed(x0, xs, us, sigG, sigB, tr);
        }
        else
            solver.Initialize(x0, _xf, xs, us, sigG, sigB, tr);

        double budget = ConsecutiveRefusals > 0 ? _set.RecoveryBudgetMs : _set.CycleBudgetMs;
        LastStatus = solver.Solve(iterations, budget);
        LastSolveMs = sw.Elapsed.TotalMilliseconds;
        LastIterations = solver.IterationCount;
        LastAdmmIterations = solver.Trace.Sum(t => t.SolverIterations);

        if (!solver.Trace.Any(t => t.Solved) || !Gate(solver, out double gated))
        {
            ConsecutiveRefusals++;
            Error = solver.Trace.Any(t => t.Solved)
                ? $"plan refused: defect {LastGatedDefect:F1}x tolerance on {LastGatedChannel}"
                : "plan refused: " + solver.LastFailureReason;
            return false;
        }
        Publish(solver, startTime, now, phase, gated);
        ConsecutiveRefusals = 0;
        Error = "";
        return true;
    }

    /// <summary>
    /// Size the solver's units to the problem left, before every solve (see <see cref="ScalingMode"/>): a length scale per axis, a speed scale and the present mass.
    ///
    /// NOT THE DURATION SCALE. It also sizes the trust region on the two durations - each may move tr x SigmaScale per iteration - so it is set twice, for two different jobs, and never resized with the time left:
    ///  - THE COLD SOLVE runs on the seed's whole duration, glide and burn. It has the timeline to find, from a seed that can be tens of seconds out, and from a fast entry a burn-time scale left it unable to: offline (--3dof-far) and in flight, the cold solve from 29-69 km at 2500 m/s gave up at 150 iterations on a 13 s scale and converged in 9-17 on 60 s.
    ///  - THE WARM RE-SOLVES run on the plan's burn time, set when the cold plan publishes, as the 6-DOF's is. Sized from the time left, 80-90 s through the glide, it let the ignition time move four seconds an iteration, three iterations a cycle, on a cost that barely cares when the engine lights: every re-solve published a different timeline, the ignition time wandered two seconds either way, and the glide attitude wandered with it. On the burn time it moves a fraction of a second, so the timeline moves only when the problem moves it.
    ///
    /// PER AXIS, NOT ISOTROPIC as the 6-DOF's. A glide is far taller than it is wide - 30 km of height against a few of range - and one length for all three axes sized by the height left the cross-range to resolve in 30 km units: offline, a 2 km cross-range cold solve that converges on per-axis scales stopped converging. The horizontal scale is the horizontal range to the aim point, floored at a tenth of the height, since the path can swing wider than the straight line; the vertical scale is the height.
    /// </summary>
    private void Rescale(Scvx3DofConfig cfg, double[] x0)
    {
        double dx = x0[0] - _xf[0], dy = x0[1] - _xf[1], dz = x0[2] - _xf[2];
        double height = Math.Max(Math.Abs(dz), _set.MinLengthScale);
        double across = Math.Max(Math.Max(Math.Sqrt(dx * dx + dy * dy), 0.1 * height), _set.MinLengthScale);
        double g = Model.Mu / Math.Pow(Model.MeanRadius + Model.Altitude(x0), 2);
        double speed = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        double velocity = Math.Max(Math.Max(speed, Math.Sqrt(height * g)), 1.0);
        cfg.XScale = [across, across, height, velocity, velocity, velocity, Math.Max(x0[PointMass3Dof.IM], 1.0)];
    }

    /// <summary>Rejected steps in a row at the smallest trust region that count a cold solve as stalled.</summary>
    private const int ColdStallIterations = 10;

    private static bool Stalled(IReadOnlyList<Scvx3DofIteration> trace, int count)
    {
        if (trace.Count < count)
            return false;
        for (int i = trace.Count - count; i < trace.Count; i++)
            if (trace[i].Accepted)
                return false;
        return true;
    }

    private bool Gate(Scvx3DofSolver solver, out double gated)
    {
        int commit = 0;
        while (commit < solver.Nodes - 1 && solver.NodeTime(commit + 1) <= _set.CommitHorizonS) commit++;
        Span<double> tol = stackalloc double[NX];
        for (int i = 0; i < NX; i++) tol[i] = _set.DefectTolerance[i];
        // Scaled with the speed at the plan's start (VelocityToleranceShare, PositionToleranceS).
        double[] x0 = solver.ReferenceX;
        double speed = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]);
        for (int i = 0; i < 3; i++)
        {
            tol[i] = Math.Max(tol[i], _set.PositionToleranceS * speed);
            tol[3 + i] = Math.Max(tol[3 + i], _set.VelocityToleranceShare * speed);
        }
        gated = solver.WeightedDefect(tol, commit, _set.HorizonFarSlack, out int ch, out _, out _);
        LastGatedDefect = gated;
        LastGatedChannel = Scvx3DofSolver.ChannelName(ch);
        return gated <= 1.0;
    }

    private void Publish(Scvx3DofSolver solver, double startTime, double now, Phase3Dof phase, double gated)
    {
        _published = new Plan3Dof((double[])solver.ReferenceX.Clone(), (double[])solver.ReferenceU.Clone(),
                                  solver.Nodes, solver.GlideIntervals, solver.SigmaGlide, solver.SigmaBurn,
                                  startTime, now, phase, gated) { Model = solver.Model as KsaPointMassModel };
    }

    private void SetAdmmCaps(int cap)
    {
        foreach (Scvx3DofSolver solver in new[] { _two, _burn })
        {
            solver.MaxSubproblemIterations = cap;
            solver.EscalatedSubproblemIterations = Math.Max(cap, _set.EscalatedAdmmCap);
        }
    }

    private double AnchorCone(double seconds)
        => Math.Max(_two.Config.AttitudeRateMax > 0.0 ? _two.Config.AttitudeRateMax * seconds : Math.PI, _set.AnchorFloor);

    // ------------------------------------------------------------- prediction

    /// <summary>
    /// The state at ignition: the measured state <paramref name="x0"/>, at <paramref name="now"/>, carried engine-off through the <paramref name="seconds"/> left along the attitude of the plan flown open loop to ignition (<see cref="LockPlan"/>), which is what the craft is commanded to do in that time. <paramref name="opening"/> is that plan's attitude at ignition, unit, and <paramref name="rateAtIgnition"/> its rate of change there (w x b, 1/s).
    /// </summary>
    public double[] PredictAlong(double[] x0, Plan3Dof flown, double now, double seconds, out double[] opening, out double[] rateAtIgnition)
        => PredictAlong(Model, x0, flown, now, seconds, out opening, out rateAtIgnition);

    /// <summary>The same with the model given, so the sim thread can predict while the solve thread owns this guidance: it reads nothing of the guidance but its settings.</summary>
    public double[] PredictAlong(KsaPointMassModel model, double[] x0, Plan3Dof flown, double now, double seconds, out double[] opening, out double[] rateAtIgnition)
    {
        double ignition = now + Math.Max(seconds, 0.0);
        opening = AttitudeAt(flown, ignition);
        double[] before = AttitudeAt(flown, ignition - RateProbeS);
        rateAtIgnition = [(opening[0] - before[0]) / RateProbeS, (opening[1] - before[1]) / RateProbeS, (opening[2] - before[2]) / RateProbeS];
        return Coast(model, x0, seconds, t => AttitudeAt(flown, now + t));
    }

    /// <summary>The same with one attitude held throughout: the stand-in for a lock with no plan to fly, which <see cref="Lock"/> never makes.</summary>
    private double[] PredictHeld(double[] x0, double[] attitude, double seconds, out double[] opening, out double[] rateAtIgnition)
    {
        opening = Normalise(attitude);
        rateAtIgnition = new double[3];
        double[] b = opening;
        return Coast(Model, x0, seconds, _ => b);
    }

    /// <summary>Seconds over which the open-loop plan's turn at ignition is differenced.</summary>
    private const double RateProbeS = 0.1;

    private static double[] AttitudeAt(Plan3Dof plan, double time)
    {
        Span<double> xs = stackalloc double[NX];
        Span<double> us = stackalloc double[NU];
        plan.Sample(time, xs, us);
        return Normalise([us[0], us[1], us[2]]);
    }

    /// <summary>RK4, engine off, the body axis as <paramref name="axisAt"/> gives it at each time from the start.</summary>
    private double[] Coast(KsaPointMassModel model, double[] x0, double seconds, Func<double, double[]> axisAt)
    {
        double[] x = (double[])x0.Clone();
        if (!(seconds > 0.0)) return x;
        int steps = Math.Max(1, (int)Math.Ceiling(seconds / _set.PredictionStep));
        double h = seconds / steps;
        Span<double> k1 = stackalloc double[NX], k2 = stackalloc double[NX], k3 = stackalloc double[NX], k4 = stackalloc double[NX];
        double[] tmp = new double[NX];
        for (int s = 0; s < steps; s++)
        {
            double t = s * h;
            double[] b0 = axisAt(t), bm = axisAt(t + 0.5 * h), b1 = axisAt(t + h);
            double[] u0 = [b0[0], b0[1], b0[2], 0.0], um = [bm[0], bm[1], bm[2], 0.0], u1 = [b1[0], b1[1], b1[2], 0.0];
            PointMass3Dof.Eval(model, x, u0, k1);
            for (int i = 0; i < NX; i++) tmp[i] = x[i] + 0.5 * h * k1[i];
            PointMass3Dof.Eval(model, tmp, um, k2);
            for (int i = 0; i < NX; i++) tmp[i] = x[i] + 0.5 * h * k2[i];
            PointMass3Dof.Eval(model, tmp, um, k3);
            for (int i = 0; i < NX; i++) tmp[i] = x[i] + h * k3[i];
            PointMass3Dof.Eval(model, tmp, u1, k4);
            for (int i = 0; i < NX; i++) x[i] += h / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }
        return x;
    }

    private static double Dot(double[] a, double[] b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

    /// <summary>Turn <paramref name="from"/> towards <paramref name="to"/> by at most <paramref name="maxAngle"/>.</summary>
    public static double[] Slew(double[] from, double[] to, double maxAngle)
    {
        double cos = Math.Clamp(from[0] * to[0] + from[1] * to[1] + from[2] * to[2], -1.0, 1.0);
        double angle = Math.Acos(cos);
        if (angle <= maxAngle || angle < 1e-9) return (double[])to.Clone();
        double s = Math.Sin(angle);
        double wa = Math.Sin(angle - maxAngle) / s, wb = Math.Sin(maxAngle) / s;
        return Normalise([wa * from[0] + wb * to[0], wa * from[1] + wb * to[1], wa * from[2] + wb * to[2]]);
    }

    private static double[] Normalise(double[] v)
    {
        double len = Math.Sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        return len > 1e-12 ? [v[0] / len, v[1] / len, v[2] / len] : [0, 0, 1];
    }
}

/// <summary>
/// The lumped corrections to the model, estimated from what the vehicle is measured to feel - offset-free MPC.
///
/// IN THE GLIDE THE MEASUREMENT IS CLEAN: the engine is off, so the non-gravitational acceleration is the aerodynamic force and nothing else. Its component against the airflow divided by the model's drag is a drag scale. Across the airflow, what the model's lift leaves unexplained is learned as a force COEFFICIENT across the airflow (KsaPointMassModel.CrossBias): an offset that scales with the dynamic pressure, not a scale on the lift. On KSA 5901 the measured lift fell short of the table's by about 1 m/s^2 at 1 deg and at 7 deg alike; the lift scale this estimator learned before could only follow that by swinging with the angle of attack, 0.5 to 1.1 within seconds, and each re-solve then planned with a different lift (2026-11-18).
///
/// UNDER THRUST the aerodynamic corrections are frozen at what the glide learned, and what is left along the body axis once they are taken away is the engine's: divided by the model's thrust it is a thrust scale. A min-fuel burn ends its flare at full throttle, so an engine a few percent weak, unlearned, arrives at the aim point fast with nothing in hand to stop.
///
/// Each is low-passed and clamped, and applied to the model the planner uses; see <see cref="Apply"/>.
/// </summary>
public sealed class AeroScaleEstimator
{
    public double DragScale { get; private set; } = 1.0;

    /// <summary>The learned cross-flow force coefficient, site frame (KsaPointMassModel.CrossBias).</summary>
    public double BiasX { get; private set; }
    public double BiasY { get; private set; }
    public double BiasZ { get; private set; }

    public double ThrustScale { get; private set; } = 1.0;

    public double TimeConstant { get; init; } = 3.0;
    public double ThrustTimeConstant { get; init; } = 1.0;
    public double MinDynamicPressure { get; init; } = 300.0;
    public double MinScale { get; init; } = 0.5;
    public double MaxScale { get; init; } = 2.0;
    public double MinThrustScale { get; init; } = 0.7;
    public double MaxThrustScale { get; init; } = 1.3;

    /// <summary>Largest cross-flow coefficient learned, on the reference area: a correction, not a second lift model. The 2026-11-18 booster needed about 0.05.</summary>
    public double MaxBias { get; init; } = 0.5;

    public void Reset()
    {
        DragScale = ThrustScale = 1.0;
        BiasX = BiasY = BiasZ = 0.0;
    }

    /// <summary>The nominal model with the learned corrections applied.</summary>
    public KsaPointMassModel Apply(KsaPointMassModel nominal) => nominal with
    {
        DragScale = DragScale,
        CrossBiasX = BiasX,
        CrossBiasY = BiasY,
        CrossBiasZ = BiasZ,
        ThrustScale = ThrustScale,
    };

    /// <summary>The learned cross-flow force as an acceleration at a state, m/s^2, for the readouts.</summary>
    public double BiasAcceleration(KsaPointMassModel nominal, double[] x)
    {
        double m = x[PointMass3Dof.IM];
        if (!(m > 0.0)) return 0.0;
        double sp = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        if (!(sp > 1.0)) return 0.0;
        double hx = x[3] / sp, hy = x[4] / sp, hz = x[5] / sp;
        double along = BiasX * hx + BiasY * hy + BiasZ * hz;
        double cx = BiasX - along * hx, cy = BiasY - along * hy, cz = BiasZ - along * hz;
        return nominal.DynamicPressure(x) * nominal.ReferenceArea / m * Math.Sqrt(cx * cx + cy * cy + cz * cz);
    }

    /// <param name="nominal">The model with every correction at its neutral value.</param>
    /// <param name="x">Measured state, model frame.</param>
    /// <param name="b">Measured body axis.</param>
    /// <param name="throttle">Throttle the engine was commanded to, 0 with it off.</param>
    /// <param name="measured">Measured non-gravitational acceleration - aerodynamics and thrust - m/s^2, model frame.</param>
    public void Update(KsaPointMassModel nominal, double[] x, double[] b, double throttle, double[] measured, double dt)
    {
        if (!(dt > 0.0)) return;
        double vx = x[3], vy = x[4], vz = x[5];
        double sp = Math.Sqrt(vx * vx + vy * vy + vz * vz);

        if (throttle > KsaPointMassModel.EngineOnThrottle)
        {
            double thrustAccel = nominal.Thrust(throttle, nominal.Altitude(x)) / x[PointMass3Dof.IM];
            if (!(thrustAccel > 0.5)) return;
            double[] aero = PredictedAero(Apply(nominal) with { ThrustScale = 1.0 }, x, b);
            double along = (measured[0] - aero[0]) * b[0] + (measured[1] - aero[1]) * b[1] + (measured[2] - aero[2]) * b[2];
            double blendT = 1.0 - Math.Exp(-dt / ThrustTimeConstant);
            ThrustScale = Math.Clamp(ThrustScale + (along / thrustAccel - ThrustScale) * blendT, MinThrustScale, MaxThrustScale);
            return;
        }

        double q = nominal.DynamicPressure(x);
        if (q < MinDynamicPressure || !(sp > 1.0)) return;
        double[] h = [vx / sp, vy / sp, vz / sp];
        double blend = 1.0 - Math.Exp(-dt / TimeConstant);

        // Drag, along the airflow: a scale on the table's.
        double[] a = PredictedAero(nominal, x, b);
        double predDrag = -(a[0] * h[0] + a[1] * h[1] + a[2] * h[2]);
        double measDrag = -(measured[0] * h[0] + measured[1] * h[1] + measured[2] * h[2]);
        if (predDrag > 1e-3)
            DragScale = Math.Clamp(DragScale + (measDrag / predDrag - DragScale) * blend, MinScale, MaxScale);

        // Across it: what the table's lift leaves unexplained, as a coefficient on q S. Only the cross-flow part is learned; the model applies only that part.
        double[] r = [measured[0] - a[0], measured[1] - a[1], measured[2] - a[2]];
        double rAlong = r[0] * h[0] + r[1] * h[1] + r[2] * h[2];
        double qsOverM = q * nominal.ReferenceArea / x[PointMass3Dof.IM];
        if (!(qsOverM > 0.0)) return;
        double tx = (r[0] - rAlong * h[0]) / qsOverM, ty = (r[1] - rAlong * h[1]) / qsOverM, tz = (r[2] - rAlong * h[2]) / qsOverM;
        double bAlong = BiasX * h[0] + BiasY * h[1] + BiasZ * h[2];
        double bx = BiasX - bAlong * h[0], by = BiasY - bAlong * h[1], bz = BiasZ - bAlong * h[2];
        bx += (tx - bx) * blend;
        by += (ty - by) * blend;
        bz += (tz - bz) * blend;
        double size = Math.Sqrt(bx * bx + by * by + bz * bz);
        if (size > MaxBias)
        {
            bx *= MaxBias / size;
            by *= MaxBias / size;
            bz *= MaxBias / size;
        }
        BiasX = bx;
        BiasY = by;
        BiasZ = bz;
    }

    /// <summary>The model's aerodynamic acceleration at a state and attitude, engine off: its derivative less the same with the air taken away.</summary>
    public static double[] PredictedAero(KsaPointMassModel model, double[] x, double[] b)
    {
        Span<double> f = stackalloc double[PointMass3Dof.NX];
        Span<double> f0 = stackalloc double[PointMass3Dof.NX];
        double[] u = [b[0], b[1], b[2], 0.0];
        PointMass3Dof.Eval(model, x, u, f);
        PointMass3Dof.Eval(model with { Drag = null, LiftSlope = null, CrossBiasX = 0, CrossBiasY = 0, CrossBiasZ = 0 }, x, u, f0);
        return [f[3] - f0[3], f[4] - f0[4], f[5] - f0[5]];
    }

    /// <summary>The model's non-gravitational acceleration - aerodynamics and thrust - at a state, attitude and throttle.</summary>
    public static double[] NonGravitational(KsaPointMassModel model, double[] x, double[] b, double throttle)
    {
        Span<double> f = stackalloc double[PointMass3Dof.NX];
        Span<double> f0 = stackalloc double[PointMass3Dof.NX];
        PointMass3Dof.Eval(model, x, [b[0], b[1], b[2], throttle], f);
        PointMass3Dof.Eval(model with { Drag = null, LiftSlope = null, CrossBiasX = 0, CrossBiasY = 0, CrossBiasZ = 0 }, x, [b[0], b[1], b[2], 0.0], f0);
        return [f[3] - f0[3], f[4] - f0[4], f[5] - f0[5]];
    }
}
