#nullable disable

namespace AdvancedFlightComputer.Features.Guidance;

using System;
using System.Collections.Generic;
using System.Linq;
using AdvancedFlightComputer.Core;
using Brutal.Numerics;
using KSA;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.Guidance.Scvx.Ascent;

// The convex ascent: launch3dof.py's minimum-propellant ascent, solved offline for this vehicle by SCvx and flown open loop in place of the vertical rise and gravity turn, with UPFG taking over for the terminal guidance once the vehicle is high enough.
//
// The commit asks for a plan when there is none that fits the launch, and launches - or arms for the window - once it converges; one that does not converge launches nothing, and the console offers the vertical rise and deg/s gravity turn as a backup. Calculate ascent asks for one without launching, to look at it first. The request is picked up by the vehicle's sim step, which is the one place the part tree can be read without racing the game's own recompute, and which builds the problem there as plain data: the staging model with each stage's thrust across back pressure, the drag table sampled off the vehicle, the body's atmosphere, and the target orbit. The solve then runs on its own thread (AscentPlanJob) and publishes an immutable AscentPlan, which the LAUNCH page draws and the commit flies.
//
// What the commit flies is pitch and azimuth against AIR-RELATIVE SPEED (see ConvexAscentProfile), not the plan's clock, until the vehicle is above the hand-over altitude - or the plan's own speed runs out - and UPFG has converged; from there it is the ordinary UPFG ascent.
public static partial class GuidanceWindow
{
    /// <summary>Back pressures each stage's thrust is sampled at, evenly from vacuum to the body's sea level. Fine enough that the spline follows KSA's flow-separation knee.</summary>
    private const int ThrustPressureSamples = 17;

    /// <summary>A vehicle that has moved this far over the ground since the plan was solved is no longer where the plan starts, m.</summary>
    private const double PlanStartToleranceM = 500.0;

    /// <summary>Nor one whose mass has changed by more than this fraction.</summary>
    private const double PlanMassTolerance = 0.01;

    /// <summary>Stages the first attempt plans: the fewest whose ideal dV reaches this multiple of the insertion speed.</summary>
    private const double InitialStagesDvMargin = 1.1;

    /// <summary>The script's throttle floor, and the one a stage that cannot throttle is held at. Never 100 %: see AscentSettings.ThrottleMin.</summary>
    private const double FullThrottleFloor = 0.99;

    /// <summary>How long the command takes to turn from the profile's attitude to UPFG's after the hand-over, s.</summary>
    private const double ConvexBlendSeconds = 15.0;

    /// <summary>A plan flown this far from the lift-off instant it was solved for starts from a pad the body has turned under the target plane, s. A minute is a quarter of a degree of spin, which UPFG steers out after the hand-over; a calculation at 1x takes seconds.</summary>
    private const double PlanLaunchToleranceS = 60.0;

    /// <summary>
    /// How far either side of the launch window a plan with a free launch time may move its lift-off, s (VehicleAutopilotState.ConvexOptimiseTiming); for a free LAN, the same angle of the body's spin. Ten minutes brackets every best launch time measured so far: two to seven minutes ahead of the pad passing under the plane, against LanLeadSeconds' fixed three.
    /// </summary>
    private const double ConvexTimingFreedomS = 600.0;

    /// <summary>The earliest a free launch time may lift off, s from when the plan is posed: time to solve it and arm before it arrives.</summary>
    private const double ConvexTimingEarliestS = 60.0;

    /// <summary>The game destroys a vehicle at this dynamic pressure, Pa (PhysicsBubble.DetectStructuralFailure). It is compiled into the mod.</summary>
    private const double BreakupQ = VehicleStructuralLimits.MaxDynamicPressure;

    /// <summary>No flown plan or relaxed retry may reach this share of <see cref="BreakupQ"/>, because plan q is sampled at nodes and the flight does not follow the plan exactly.</summary>
    private const double BreakupQMargin = 0.98;

    private static double QPlanHighest => AscentMaxQ.Highest(BreakupQMargin * BreakupQ);

    /// <summary>
    /// The share of the destroying loads a returning booster's planned entry is held under (#170, AscentRecovery.EntryLimits): of the structural acceleration limit stock holds the throttle to (itself 0.9 of the g that
    /// destroys the booster) and of <see cref="BreakupQ"/>. The coast it is judged on is a model - its drag is the sweep's, at the glide's nominal angle of attack - so the plan keeps room.
    /// </summary>
    private const double BoosterEntryLoadShare = 0.85;

    /// <summary>
    /// The entry limits for a booster of the measured aero <paramref name="a"/>: KSA's g limit goes with the bounding radius (VehicleStructuralLimits.EffectiveMaxGLoad), here half the box's diagonal. No heating: KSA models
    /// none, so the Sutton-Graves proxy (EntryLoads) is tracked and shown but limits nothing.
    /// </summary>
    private static EntryLimits BoosterEntryLimits(KsaAeroSweep.Result a)
    {
        double3 e = a.BoxExtents;
        double radius = 0.5 * Math.Sqrt(e.X * e.X + e.Y * e.Y + e.Z * e.Z);
        double accel = radius > 0.0 && double.IsFinite(radius) ? KsaEnginePerf.StructuralAccelerationLimitAtRadius(radius) : double.PositiveInfinity;
        return new EntryLimits(BoosterEntryLoadShare * BreakupQ, BoosterEntryLoadShare * accel, double.PositiveInfinity);
    }

    // --- request and collection, from the sim step ---------------------------

    /// <summary>Picks up a Calculate request and collects a finished solve. Runs from the vehicle's sim step for the focused craft; a fault costs the plan, never the step.</summary>
    private static void StepAscentPlanner(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        try
        {
            StepAscentPlannerCore(vehicle, orbit, parent);
        }
        catch (Exception e)
        {
            _s.AscentPlanRequested = false;
            _s.AscentPlanStatus = "PLANNER FAULT: " + e.Message;
            LogHelper.WarnOnce($"guidance-ascent-planner-{vehicle.Id}:{e.GetType().Name}",
                $"[AFC] Convex ascent planner failed on '{vehicle.Id}': {e}");
        }
    }

    private static void StepAscentPlannerCore(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (_s.ConvexLaunchPending && !ControlAvailable(vehicle))
            return;
        AscentPlanJob job = _s.AscentPlanJob;
        if (job != null && job.IsDone)
        {
            _s.AscentPlanJob = null;
            AscentPlan plan = job.Result;
            string failure;
            if (plan != null)
            {
                _s.AscentPlan = plan;
                // The booster reserve is the plan's: re-read it now rather than at the next 4 Hz tick, so a launch straight from the commit stages on it from the start.
                _s.StageModelDirty = true;
                // The drone ships' points come from the plans made on the ground, and are frozen from lift-off on, so a ship placed before launch is where its booster goes.
                if (!_s.Running && plan.Usable)
                    AdoptOptimalReturnSites(plan, parent);
                AscentSolution sol = plan.Solution;
                // A chosen LAN is the target now: the LAUNCH page shows it, UPFG flies it after the hand-over, and the plan's own target check compares against it.
                if (plan.Usable && plan.LanChosen)
                    _s.LanDeg = plan.LanDeg;
                string booster = plan.Usable ? PlanReservesText(sol) : "";
                string timing = !plan.Usable ? ""
                    : plan.LaunchDelayS != 0.0 ? FormattableString.Invariant($" LIFTOFF {Math.Abs(plan.LaunchDelayS):F0} s {(plan.LaunchDelayS > 0.0 ? "AFTER" : "BEFORE")} WINDOW.")
                    : plan.LanChosen ? FormattableString.Invariant($" LAN {plan.LanDeg:F2} deg.") : "";
                // The commonest reason there is no plan: a stack with the thrust to spare cannot climb through the thick air under the q limit at full throttle, and the problem - which keeps the throttle within 1 % of full, as the script does - has no feasible trajectory. The seed search measured how low it can get.
                string hint = plan.Usable ? "" : ConvexQHint(plan);
                string relaxed = plan.QRelaxed
                    ? FormattableString.Invariant($" FIRST SOLVE DID NOT CONVERGE: MAX Q {plan.QMaxRequestedKpa:F0} kPa OUT OF REACH. RETRIED WITH LOOSER LIMITS, MAX Q {plan.QMaxKpa:F0} kPa.")
                    : "";
                string dragOnly = plan.Usable && plan.LiftLeftOut ? " DRAG ONLY: NO LIFT IN THE PLAN." : "";
                string throttledKept = plan.Usable && plan.ThrottledStages.Length > 0 ? " " + PageText.ThrottledKept(plan.ThrottledStages, plan.HeldTryMassKg) : "";
                string refused = sol.Usable && plan.OverQCeiling
                    ? FormattableString.Invariant($"PEAK Q {plan.PeakQKpa:F1} kPa, LIMIT {plan.QCeilingKpa:F0} kPa (BREAKUP {BreakupQ / 1000.0:F0} kPa). LOWER MAX Q.")
                    : "";
                _s.AscentPlanStatus = plan.Usable
                    ? FormattableString.Invariant($"PLAN READY: {sol.FinalMass / 1000.0:F2} t TO ORBIT IN THE PLAN, {plan.StagesPlanned} OF {plan.StagesAvailable} STAGES, {plan.WallSeconds:F1} s.{throttledKept}{timing}{booster}{relaxed}{dragOnly}")
                    : refused.Length > 0 ? "PLAN NOT FLOWN: " + refused
                    : $"NO SOLUTION: {sol.Message}.{relaxed}{hint}";
                // More than one solve means a looser retry also failed. Notes are not counted, because one can say that no retry was possible.
                bool retried = job.Attempts > 1;
                failure = plan.Usable ? ""
                    : refused.Length > 0 ? "PLAN NOT FLOWN: " + refused
                    : $"NO SOLUTION{(retried ? ", even after retrying with looser constraints" : "")}: {sol.Message}.{relaxed}{hint}";
                GuidanceLog.Info(vehicle, plan.Usable
                    ? FormattableString.Invariant($"convex ascent planned: {sol.FinalMass / 1000.0:F2} t to orbit, {plan.StagesPlanned} of {plan.StagesAvailable} stages, {plan.WallSeconds:F1} s.")
                      + (throttledKept.Length > 0 ? FormattableString.Invariant($" Stage {plan.ThrottledStages} throttled, held solve did not converge") + (double.IsFinite(plan.HeldTryMassKg) ? FormattableString.Invariant($", last try {plan.HeldTryMassKg / 1000.0:F2} t.") : ".") : "")
                    : refused.Length > 0 ? FormattableString.Invariant($"convex ascent refused: peak q {plan.PeakQKpa:F1} kPa.")
                    : $"convex ascent did not converge: {GuidanceLog.Cut(sol.Message, 37)}.");
                if (GuidanceLog.Enabled)
                {
                    GuidanceLog.DebugWrapped(vehicle, "convex solver: ", sol.Message);
                    GuidanceLog.DebugWrapped(vehicle, "convex detail: ", FormattableString.Invariant(
                        $"{sol.Iterations} iterations, {sol.Accepted} accepted, {plan.WallSeconds:F1} s, kick {sol.KickDeg:F3} deg"));
                    if (sol.Nodes > 0)
                    {
                        GuidanceLog.DebugWrapped(vehicle, "convex detail: ", FormattableString.Invariant(
                            $"{sol.FinalMass / 1000.0:F2} t, burns {string.Join("/", Array.ConvertAll(sol.BurnTime, b => FormattableString.Invariant($"{b:F0}")))} s"));
                        GuidanceLog.DebugWrapped(vehicle, "convex detail: ", FormattableString.Invariant(
                            $"max q {Max(sol.DynamicPressure) / 1000.0:F1} kPa, max q-alpha {Max(sol.QAlpha):F0} Pa rad"));
                        GuidanceLog.DebugWrapped(vehicle, "convex detail: ", FormattableString.Invariant(
                            $"insertion miss {sol.TerminalResidual[0]:F0} m / {sol.TerminalResidual[1]:F2} m/s"));
                    }
                    if (timing.Length > 0)
                        GuidanceLog.DebugWrapped(vehicle, "convex timing: ", timing.Trim());
                    if (booster.Length > 0)
                        GuidanceLog.DebugWrapped(vehicle, "convex booster: ", booster.Trim());
                    foreach (string note in plan.Notes)
                        GuidanceLog.DebugWrapped(vehicle, "convex note: ", note);
                }
            }
            else
            {
                string[] notes = job.Notes;
                _s.AscentPlanStatus = notes.Length > 0 ? "NO PLAN: " + notes[^1] + "." : "NO PLAN.";
                failure = "NO SOLUTION: " + (notes.Length > 0 ? notes[^1] + "." : "SOLVE ENDED WITHOUT PLAN.");
                GuidanceLog.Info(vehicle, "convex ascent calculation ended without a plan.");
                if (GuidanceLog.Enabled)
                {
                    foreach (string note in notes)
                        GuidanceLog.DebugWrapped(vehicle, "convex note: ", note);
                }
            }
            if (_s.ConvexLaunchPending)
                ContinueConvexLaunch(vehicle, orbit, parent, plan, failure);
        }

        if (!_s.AscentPlanRequested)
            return;
        // The aero sweep refuses while the game rebuilds the aero mesh, so the request waits for the build instead of failing the plan.
        if (KsaAeroSweep.MeshRebuilding(vehicle))
        {
            _s.AscentPlanStatus = "WAITING FOR AERO MESH...";
            return;
        }
        if (_s.AscentPlanJob != null)
        {
            _s.AscentPlanRequested = false;
            return;
        }

        // MEASURE FIRST, OFF THE MAIN THREAD (#223): the stack's aero and each returning booster's are swept on their own threads, and the plan starts on the step the last one lands. Swept here, they held the game for a second or more per craft on SOLVE.
        string error;
        if (_s.AscentAero == null)
        {
            _s.AscentAero = AscentAeroSweeps.Start(vehicle, parent, out error);
            if (_s.AscentAero == null)
            {
                _s.AscentPlanRequested = false;
                FailAscentPlan(vehicle, "NO DRAG MODEL (" + error + ")");
                return;
            }
        }
        if (!_s.AscentAero.TryCollect())
        {
            _s.AscentPlanStatus = "MEASURING AERO...";
            return;
        }
        AscentAeroSweeps sweeps = _s.AscentAero;
        _s.AscentAero = null;
        _s.AscentPlanRequested = false;

        if (TryStartAscentPlan(vehicle, orbit, parent, sweeps, out AscentPlanJob started, out error))
        {
            _s.AscentPlanJob = started;
            _s.AscentPlanStatus = "SOLVING...";
        }
        else
            FailAscentPlan(vehicle, error);
    }

    /// <summary>A plan that could not be started: said on the page and in the log, and a launch waiting on it failed.</summary>
    private static void FailAscentPlan(Vehicle vehicle, string error)
    {
        _s.AscentPlanStatus = "NO SOLUTION: " + error + ".";
        GuidanceLog.Info(vehicle, $"convex ascent not calculated: {GuidanceLog.Cut(error, 39)}.");
        if (GuidanceLog.Enabled && error.Length > 39)
            GuidanceLog.DebugWrapped(vehicle, "convex error: ", error);
        if (_s.ConvexLaunchPending)
            FailConvexLaunch(vehicle, "NO SOLUTION (CLIMB): " + error + ".");
    }

    /// <summary>
    /// The aero sweeps a convex plan needs, each on its own thread (KsaAeroSweep.Job): the stack's, and each returnable booster's as the vehicle it becomes when it separates. Started on SOLVE, collected on the steps after it; the plan starts once all have landed.
    /// </summary>
    internal sealed class AscentAeroSweeps
    {
        private KsaAeroSweep.Job _stackJob;
        private readonly Dictionary<uint, KsaAeroSweep.Job> _boosterJobs = new();
        private readonly Dictionary<uint, (KsaAeroSweep.Result Aero, string Error)> _boosters = new();

        /// <summary>The stack's table, or null with the reason in <see cref="StackError"/>, once collected.</summary>
        public KsaAeroSweep.Result Stack { get => KsaAeroSweep.Latest(_stack); private set => _stack = value; }
        private KsaAeroSweep.Result _stack; // Taken at its first table (TryCollect), and read through KsaAeroSweep.Latest, as every result kept in a field is.
        public string StackError { get; private set; } = "";

        /// <summary>The sweeps started for this craft now, or null with the reason the stack's could not start.</summary>
        public static AscentAeroSweeps Start(Vehicle vehicle, IParentBody parent, out string error)
        {
            // Nose first too: the plan flies the stack's whole aero force from its nose-first body-axis table (#216).
            if (!KsaAeroSweep.TryStart(vehicle, parent, SimNow(), out KsaAeroSweep.Job stack, out error, noseFirst: true))
                return null;
            var sweeps = new AscentAeroSweeps { _stackJob = stack };
            foreach (ReturnableStage booster in _s.ReturnableStages)
            {
                if (sweeps._boosterJobs.ContainsKey(booster.RootId) || sweeps._boosters.ContainsKey(booster.RootId))
                    continue;
                Part root = FindPart(vehicle, booster.RootId);
                if (root == null)
                {
                    sweeps._boosters[booster.RootId] = (null, "BOOSTER NOT FOUND");
                    continue;
                }
                HashSet<Part> leaving = PartsLeavingWith(vehicle, root, booster.SequenceIndex);
                if (KsaAeroSweep.TryStartBooster(vehicle, root, leaving, parent, SimNow(), out KsaAeroSweep.Job job, out string boosterError))
                    sweeps._boosterJobs[booster.RootId] = job;
                else
                    sweeps._boosters[booster.RootId] = (null, boosterError);
            }
            error = "";
            return sweeps;
        }

        /// <summary>Takes every sweep that has a table, the coarse one included; true once none is still without one. The plan is solved on the coarse grids when that is what there is (the user, 2026-12-07: coarse is for planning, so the player can get on with the launch, and the refinement is for control): the flight's own readers follow each result to its fine table through KsaAeroSweep.Latest. Main thread: the sweeps write their logs here.</summary>
        public bool TryCollect()
        {
            if (_stackJob != null && _stackJob.TryTake(out KsaAeroSweep.Result stack, out string stackError))
            {
                Stack = stack;
                StackError = stackError;
                _stackJob = null;
            }
            foreach (uint id in _boosterJobs.Keys.ToArray())
            {
                if (_boosterJobs[id].TryTake(out KsaAeroSweep.Result aero, out string aeroError))
                {
                    _boosters[id] = (aero, aeroError);
                    _boosterJobs.Remove(id);
                }
            }
            return _stackJob == null && _boosterJobs.Count == 0;
        }

        /// <summary>The booster's own table, or false with why it has none.</summary>
        public bool TryBooster(uint rootId, out KsaAeroSweep.Result aero, out string error)
        {
            if (_boosters.TryGetValue(rootId, out var swept) && swept.Aero != null)
            {
                aero = KsaAeroSweep.Latest(swept.Aero);
                error = "";
                return true;
            }
            aero = null;
            error = swept.Error is { Length: > 0 } e ? e : "BOOSTER NOT SWEPT";
            return false;
        }
    }

    // The commit: calculate, then launch.

    /// <summary>The launch window's instant when there is a target to wait for, now otherwise: the lift-off a plan is posed for.</summary>
    private static double WindowInstant()
        => HasLaunchTarget && !double.IsNaN(_s.LaunchTargetTime) ? Math.Max(_s.LaunchTargetTime, SimNow()) : SimNow();

    /// <summary>
    /// The lift-off the commit would launch at: the window, moved by the launch time the convex plan chose for it, if it has one for this window (AscentPlan.LaunchDelayS). The window itself stays as it is tracked, so the backup gravity turn, and a plan for another window, keep it.
    /// </summary>
    private static double ExecuteLaunchInstant()
    {
        double window = WindowInstant();
        AscentPlan p = _s.AscentPlan;
        if (_s.FlyConvexAscent && !_s.BackupAscent && p != null && p.Usable && p.LaunchDelayS != 0.0
            && Math.Abs(p.WindowAt - window) <= PlanLaunchToleranceS)
            return Math.Max(window + p.LaunchDelayS, SimNow());
        return window;
    }

    /// <summary>Ask the sim step for a plan whose lift-off is at <paramref name="launchAt"/>, sim time, or now for NaN. A solve already running is left to finish: its plan is judged when it lands.</summary>
    private static void RequestAscentPlan(double launchAt)
    {
        _s.AscentPlanLaunchAt = launchAt;
        if (_s.AscentPlanJob != null)
            return;
        _s.AscentPlanRequested = true;
        // A new request sweeps afresh; sweeps of an older one finish on their threads and are dropped.
        _s.AscentAero = null;
        _s.AscentPlanStatus = "STARTING...";
    }

    /// <summary>
    /// The commit without a plan that fits the launch. The convex profile is the ascent and the gravity turn only its backup, so the commit solves a plan first and commits once it converges: starting the ascent, or arming it for the window, which the plan is then solved for. The vehicle is claimed now, as arming claims it, since the launch is committed.
    /// </summary>
    private static void RequestConvexLaunch(Vehicle vehicle, bool atWindow, string why)
    {
        if (!ControlAvailable(vehicle))
            return;
        ClaimVehicle(GuidanceMode.Ascent, vehicle);
        _s.ConvexLaunchPending = true;
        _s.ConvexLaunchAtWindow = atWindow;
        _s.ConvexLaunchRetried = false;
        _s.ConvexLaunchFailure = "";
        RequestAscentPlan(atWindow ? WindowInstant() : double.NaN);
        GuidanceLog.Info(vehicle, $"launch: calculating the convex ascent, then {(atWindow ? "arming for the window" : "launching")}.");
        if (GuidanceLog.Enabled)
            GuidanceLog.DebugWrapped(vehicle, "launch calculates because: ", why);
    }

    /// <summary>
    /// The plan the commit waited on has landed. Launch on it if it is usable and still fits. A plan that stalled, or a converged one that no longer fits (solved under time warp, or across a change of target), is asked for once more; a second miss fails the launch, and the console offers the backup.
    /// </summary>
    private static void ContinueConvexLaunch(Vehicle vehicle, Orbit orbit, IParentBody parent, AscentPlan plan, string failure)
    {
        if (!ControlAvailable(vehicle))
            return;
        _s.ConvexLaunchPending = false;
        // A solve that stalled is asked for once more too, not only a converged plan that no longer fits. The SCvx stall is that sensitive to its inputs: on 2026-12-07 a Super Heavy + Starship stack stalled with its gates not met on the first press and converged on the second, a request identical in every logged line but for 0.03 deg of LAN, with its aero tables collected afresh - so the player had to press LAUNCH twice. Once only: a problem that stalls twice is not this.
        if (plan == null || !plan.Usable)
        {
            if (RetryConvexLaunch(vehicle, "the convex plan did not converge", failure))
                return;
            FailConvexLaunch(vehicle, failure);
            return;
        }
        double launchAt = _s.ConvexLaunchAtWindow ? ExecuteLaunchInstant() : SimNow();
        if (!ConvexPlanFlyable(vehicle, orbit, parent, launchAt, out string why))
        {
            if (RetryConvexLaunch(vehicle, "the convex plan does not fit the launch", why))
                return;
            FailConvexLaunch(vehicle, $"SOLVED PLAN DOES NOT FIT LAUNCH: {why}.");
            return;
        }
        GuidanceLog.Info(vehicle, $"launch: convex plan ready, {(_s.ConvexLaunchAtWindow ? "arming for the launch window" : "launching")}.");
        LaunchAscent(vehicle, orbit, parent, _s.ConvexLaunchAtWindow);
    }

    /// <summary>The launch's one retry: the plan asked for again, its sweeps collected afresh, unless it has had its retry already. True when it asked.</summary>
    private static bool RetryConvexLaunch(Vehicle vehicle, string what, string why)
    {
        if (_s.ConvexLaunchRetried)
            return false;
        _s.ConvexLaunchRetried = true;
        _s.ConvexLaunchPending = true;
        RequestAscentPlan(_s.ConvexLaunchAtWindow ? WindowInstant() : double.NaN);
        GuidanceLog.Info(vehicle, $"launch: {what}, calculating again.");
        if (GuidanceLog.Enabled)
            GuidanceLog.DebugWrapped(vehicle, "launch retry: ", why);
        return true;
    }

    /// <summary>Nothing launches: the console says why and offers the backup gravity turn, which is the player's call and never taken for them.</summary>
    private static void FailConvexLaunch(Vehicle vehicle, string failure)
    {
        _s.ConvexLaunchPending = false;
        _s.ConvexLaunchFailure = failure;
        _s.ConvexBackupChosen = false;
        GuidanceLog.Info(vehicle, "launch: not launching, no convex plan fits this launch.");
        if (GuidanceLog.Enabled)
            GuidanceLog.DebugWrapped(vehicle, "launch failure: ", failure);
    }

    /// <summary>The backup the failure offers: the vertical rise and deg/s gravity turn, flown to the same target, now or at the window as the commit asked.</summary>
    private static void LaunchBackupAscent(Vehicle vehicle, Orbit orbit, IParentBody parent)
    {
        if (!ControlAvailable(vehicle))
            return;
        _s.ConvexLaunchFailure = "";
        _s.ConvexBackupChosen = false;
        _s.BackupAscent = true;
        GuidanceLog.Info(vehicle, "launching in the backup deg/s gravity turn, by the player's choice.");
        LaunchAscent(vehicle, orbit, parent, _s.ConvexLaunchAtWindow);
    }

    private static void CancelPendingLaunch()
    {
        if (!_s.ConvexLaunchPending)
            return;
        _s.AscentPlanJob?.Cancel();
        _s.AscentPlanJob = null;
        _s.AscentPlanRequested = false;
        _s.ConvexLaunchPending = false;
    }

    private static double Max(double[] v)
    {
        double m = double.NegativeInfinity;
        foreach (double x in v) m = Math.Max(m, x);
        return m;
    }

    /// <summary>
    /// Why a plan that is not fit to fly could not hold its max q, when every seed climbed through it; empty otherwise. When the vehicle needs more than the highest max q AFC plans to, the text names the break-up limit and warns about the backup gravity turn, which also climbs at full thrust or at the acceleration limit (Autopilot flies UPFG's throttle, which holds only the acceleration limit).
    /// </summary>
    private static string ConvexQHint(AscentPlan plan)
    {
        AscentSolution sol = plan.Solution;
        if (sol.Nodes == 0 || !AscentMaxQ.OutOfReach(sol, plan.QMaxKpa * 1000.0))
            return "";
        double seedKpa = sol.SeedLeastMaxQ / 1000.0;
        double highestKpa = AscentMaxQ.Highest(plan.QCeilingKpa * 1000.0) / 1000.0;
        if (seedKpa < highestKpa && plan.QMaxKpa < highestKpa - 1e-6)
            return FormattableString.Invariant($" STEEPEST CLIMB REACHES {seedKpa:F0} kPa. TRY MAX Q {seedKpa:F0} TO {highestKpa:F0} kPa.");
        return FormattableString.Invariant($" STEEPEST CLIMB REACHES {seedKpa:F0} kPa. NO PLAN ABOVE {highestKpa:F0} kPa (BREAKUP {BreakupQ / 1000.0:F0} kPa). GRAVITY TURN HOLDS NO MAX Q: SET A G-LIMIT.");
    }

    /// <summary>
    /// Build the problem from the live vehicle and start the solve. Everything the worker reads is copied here: the stage list, the drag table (immutable), the atmosphere (immutable), the lift-off state and the target.
    /// </summary>
    private static bool TryStartAscentPlan(Vehicle vehicle, Orbit orbit, IParentBody parent, AscentAeroSweeps sweeps,
                                           out AscentPlanJob job, out string error)
    {
        job = null;
        double mu = parent.Mu, bodyRadius = parent.MeanRadius, omega = parent.GetAngularVelocity();
        if (!(mu > 0.0) || !(bodyRadius > 0.0) || !double.IsFinite(omega))
        {
            error = "BODY INVALID";
            return false;
        }

        // Drag and air. The sweep is the game's own force function, whatever drag model is active, measured onto a table, and the atmosphere it mirrors; an airless body comes back with no atmosphere, which is not a failure. Swept before this, off the main thread (AscentAeroSweeps).
        KsaAeroSweep.Result aero = sweeps.Stack;
        if (aero == null)
        {
            error = "NO DRAG MODEL (" + sweeps.StackError + ")";
            return false;
        }
        // The ascent's attitude controller reads the air's moment off the same sweep, nose first, while the craft is the one it swept (AscentControllerAero).
        _s.AscentFlightAero = aero;
        AtmosphereModel atmosphere = aero.Atmosphere;
        // THE WHOLE FORCE, lift and side force too, from the nose-first body-axis table (#216); drag alone only where the sweep has none, which the status says.
        AscentAtmosphere air = atmosphere != null
            ? new KsaAscentAtmosphere(atmosphere, aero.Table, bodyForce: aero.NoseBodyAero)
            : VacuumAscentAtmosphere.Instance;
        bool dragOnly = atmosphere != null && aero.NoseBodyAero == null;
        if (dragOnly)
            GuidanceLog.Info(vehicle, "convex ascent: no nose-first aero table, so the plan models drag alone, no lift.");

        double[] grid = null;
        if (atmosphere != null)
        {
            grid = new double[ThrustPressureSamples];
            for (int g = 0; g < grid.Length; g++)
                grid[g] = atmosphere.SeaLevelPressure * g / (grid.Length - 1);
        }

        // The staging model, as RefreshStageModel builds it, with thrust sampled across back pressure, and each stage's engines so its solids can be told from its liquids.
        SequencePerformanceList performance = vehicle.Parts?.PerformanceSequences;
        if (performance == null || vehicle.Parts.SequenceList == null)
        {
            error = "NO STAGING SEQUENCE";
            return false;
        }
        float ambient = vehicle.PhysicsEnvironment.AtmosphericPressure;
        var stageParts = new Dictionary<UpfgStage, HashSet<Part>>();
        UpfgVehicle model = StageThrottleLimits.BuildForConvex(vehicle, ambient, grid, stageParts);
        if (model.Stages.Count == 0)
        {
            error = "NO STAGE WITH THRUST AND PROPELLANT";
            return false;
        }

        // The stages. Each of the drain model's phases is one, with its solid motors' burns sampled from the game's own model and added on outside the throttle (#73), and a core that would run dry before its boosters throttled down to outlast them where it can (#32). Stage 0 starts at the LIVE mass, as UPFG reconciles it; whatever the model drops between one burnout and the next ignition is the jettison. The booster reserve comes off the first liquid load, as the ascent itself will fly it.
        // Each phase raises the requested floor to the minimum its liquid rockets can follow.
        double floor = Math.Clamp(_s.ConvexThrottleMinPct / 100.0, 0.01, FullThrottleFloor);
        double m0 = LaunchClamps.FlyingMass(vehicle);
        double dragArea = aero.ReferenceArea;
        // The acceleration limit of the stack on the pad goes to every stage that can hold it. The plan is solved once and flies its own throttle, so an upper stage on a smaller stack is flown under the pad limit even where stock would let it push harder (see EffectiveAccelLimitG).
        double userGLimit = UserGLimitG;
        double structuralGLimit = KsaEnginePerf.StructuralAccelerationLimit(vehicle) / StandardGravity;
        double accelLimitG = Math.Min(userGLimit, structuralGLimit);
        KsaAscentStages.Gathered gathered = KsaAscentStages.Gather(vehicle, model, stageParts, grid);
        AscentPhasePlan.Result stagePlan;
        try
        {
            // No reserve going in: a booster with a target has its reserve sized below, from nothing, and there is no other kind (RefreshReserve).
            stagePlan = AscentPhasePlan.Build(gathered.Phases, gathered.Motors, grid, m0, dragArea, floor, FullThrottleFloor,
                                              0.0, accelLimitG * StandardGravity);
        }
        catch (ArgumentException e)
        {
            error = "STAGE MODEL INVALID (" + e.Message + ")";
            return false;
        }
        AscentStage[] allStages = stagePlan.Stages;
        int count = allStages.Length;
        var dvCum = new double[count];
        double dvSum = 0.0;
        for (int i = 0; i < count; i++)
        {
            AscentStage st = allStages[i];
            double start = stagePlan.StartMass[i];
            if (!(st.PropellantMass > 1.0) || !(start - st.PropellantMass > 0.0))
            {
                error = $"STAGE {i + 1}: NOTHING LEFT TO BURN";
                return false;
            }
            dvSum += st.ExhaustVelocity * Math.Log(start / (start - st.PropellantMass));
            dvCum[i] = dvSum;
        }

        // The target: the orbit on the LAUNCH page, inserted into at periapsis - or where the ellipse crosses the top of the atmosphere, if periapsis is inside it, the floor UPFG itself keeps.
        double rp = bodyRadius + Math.Min(_s.PeKm, _s.ApKm) * 1000.0;
        double ra = bodyRadius + Math.Max(_s.PeKm, _s.ApKm) * 1000.0;
        if (!(rp > bodyRadius))
        {
            error = "TARGET PE BELOW SURFACE";
            return false;
        }
        double rIns = Math.Min(Math.Max(rp, parent.GetAtmosphereRadius()), ra);
        double sma = 0.5 * (rp + ra);
        double ecc = (ra - rp) / (ra + rp);
        double vIns = Math.Sqrt(mu * (2.0 / rIns - 1.0 / sma));
        double hMom = Math.Sqrt(mu * sma * (1.0 - ecc * ecc));
        double cosG = Math.Clamp(hMom / (rIns * vIns), -1.0, 1.0);
        double radialRate = rIns * vIns * Math.Sqrt(Math.Max(0.0, 1.0 - cosG * cosG));
        double3 normal = UpfgTarget.OrbitNormal(UpfgTarget.DegToRad(_s.IncDeg), UpfgTarget.DegToRad(_s.LanDeg));

        // Lift-off. On the pad the air-relative velocity is zero, and the script starts its vehicle rising at 10 m/s, clear of the singularity that makes the angle of attack meaningless at rest.
        double3 rNow = orbit.StateVectors.PositionCci;
        double3 r = rNow;
        double3 v = orbit.StateVectors.VelocityCci;
        double3 spin = new double3(0, 0, omega);
        double3 up = double3.Normalize(r);
        bool startsWithSolid = allStages[0] is { IsPinned: true, Solid: not null };
        bool padAscent = IsPadAscent(r, v, parent);
        bool plansPadRoll = startsWithSolid && _s.ForceRoll && padAscent;
        // The pad clearance the flight will hold straight up to (PadHold), measured here on the main thread: every pad ascent's plan climbs straight up through it (AscentProblem.PadClearanceM), and a solid launch's roll program plans its hold to it.
        double padClearM = padAscent ? PadClearanceM(vehicle, out _) : double.NaN;
        bool atRest = (v - double3.Cross(spin, r)).Length() < 10.0;
        if (atRest)
            v = double3.Cross(spin, r) + 10.0 * up;

        // A launch armed for a window lifts off later, from the same pad carried round by the body's spin, and the plan starts there: its steering is fixed to the ground and the target plane is not. Only a vehicle at rest on the ground waits for a window.
        double now = SimNow();
        double launchAt = now;
        if (atRest && double.IsFinite(_s.AscentPlanLaunchAt) && _s.AscentPlanLaunchAt > now)
        {
            launchAt = _s.AscentPlanLaunchAt;
            double turn = omega * (launchAt - now);
            double c = Math.Cos(turn), sn = Math.Sin(turn);
            r = new double3(c * r.X - sn * r.Y, sn * r.X + c * r.Y, r.Z);
            v = new double3(c * v.X - sn * v.Y, sn * v.X + c * v.Y, v.Z);
        }

        // THE LAUNCH TIMING THE PLAN MAY CHOOSE (ConvexOptimiseTiming), as a turn of the target plane about the spin axis (AscentProblem.PlaneTurnMin): a lift-off t later is the plane turned by -omega t.
        //  - Waiting for a target's window: when, within ConvexTimingFreedomS of the window, and not before the plan can be armed. The plane is the target's.
        //  - No target: the LAN, within the same angle of spin, starting from the plane over the pad. The plane is only an inclination, so nothing waits.
        //  - Launching now to a target: nothing; its plane is fixed and the lift-off is now.
        bool freeTime = false, freeLan = false;
        double turnMin = 0.0, turnMax = 0.0, lanDeg = _s.LanDeg;
        if (_s.ConvexOptimiseTiming && omega > 0.0)
        {
            if (HasLaunchTarget && launchAt > now)
            {
                double earliest = Math.Max(-ConvexTimingFreedomS, now + ConvexTimingEarliestS - launchAt);
                double latest = ConvexTimingFreedomS;
                if (earliest < latest)
                {
                    freeTime = true;
                    turnMin = -omega * latest;
                    turnMax = -omega * earliest;
                }
            }
            else if (!HasLaunchTarget)
            {
                freeLan = true;
                lanDeg = LanOverhead(r, _s.IncDeg, parent);
                normal = UpfgTarget.OrbitNormal(UpfgTarget.DegToRad(_s.IncDeg), UpfgTarget.DegToRad(lanDeg));
                turnMin = -omega * ConvexTimingFreedomS;
                turnMax = omega * ConvexTimingFreedomS;
            }
        }

        double groundRadius = Math.Min(bodyRadius, r.Length() - 1.0);
        double qMax = ConvexQMaxKpaUsed() * 1000.0;
        double qCeiling = BreakupQMargin * BreakupQ;
        double qAlphaMax = ConvexQAlphaMaxUsed();
        double throttleRequestedPct = _s.ConvexThrottleMinPct;
        double[] r0 = [r.X, r.Y, r.Z], v0 = [v.X, v.Y, v.Z], n0 = [normal.X, normal.Y, normal.Z];
        // THE PLAN LIFTS OFF STRAIGHT UP WHERE THE FLIGHT DOES. A pad ascent is held straight up until it clears the pad (PadHold), so its plan's first thrust is pinned to the local vertical, not to the air-relative velocity the problem takes by default: a stack that had begun to settle back at 10-30 m/s when the plan was asked for (the harness's mid-air pads) had its first node pinned pointing at the ground, and the plan's attitude swung through the horizontal on its way to the second node, which the flight met when the hold let go. At rest on a real pad the two are the same (the lift-off velocity is set to 10 m/s straight up above).
        double[] liftoffDir = padAscent ? [r.X / r.Length(), r.Y / r.Length(), r.Z / r.Length()] : null;
        // The roll the flight will hold about the thrust axis (AscentRollRef), which the body-axis force is read at.
        double rollAngle = AscentRollAngle(vehicle, normal);

        // THE BOOSTERS THE PLAN BRINGS HOME: every stage that can fly home and has a landing target (ReturnableStage.HasTarget). The plan sizes each one's reserve from nothing, for the boostback to its target and the landing, in the stage whose end drops it (BoosterPlanStage) - a core under strap-ons included, which is why a reserve need not be armed yet: it arms when that booster is next to separate. Each site has turned with the body to the launch, like the pad.
        // THE STAGE THAT DROPS EACH BOOSTER, not the first liquid load whatever is targeted: on a heavy the first load ends with the side boosters, and a core-only target was sized there, with the side boosters' dry mass and the core's site (#130).
        // SEVERAL AT ONCE (#130): a heavy's side boosters and its core each keep their own reserve. Side boosters leaving together share their stage's, held to each one's own site.
        // In stage order, so a stack planned on fewer stages drops a tail of them and the plan's roots still line up with its solution (AscentPlan.RecoveryRoots).
        // OPTIMAL RETURN (a drone ship): no site going in. The booster flies no boostback, so it keeps only its landing burn, and it lands where its coast from the plan's separation comes down (BoosterReturn). Its site here only gives the surface the coast ends at.
        // EVERY BOOSTER GETS A RETURN PATH for the pictures (AscentPlan.BoosterTracks): to its site, to its drone ship's point, or, expendable, its fall.
        var planned = new List<(AscentRecovery Recovery, uint RootId)>();
        var tracks = new List<(AscentRecovery Recovery, uint RootId, string Name, BoosterReturnMode Mode, string SiteKey, string SiteLabel)>();
        var recoveryNotes = new List<string>();
        string recoverySite = RecoverySitesKey();
        double3 padDir = double3.Normalize(new double3(r0[0], r0[1], r0[2]));
        for (int boosterIndex = 0; boosterIndex < _s.ReturnableStages.Count; boosterIndex++)
        {
            ReturnableStage booster = _s.ReturnableStages[boosterIndex];
            LandingEngineGroup group = booster.ComesHome && booster.EngineGroupScope.Length > 0
                ? _s.GetEngineGroups(booster.EngineGroupScope).Chosen : null;
            int boosterStage = BoosterPlanStage(vehicle, booster, model, stageParts, allStages, out double flowShare, out string note);

            if (boosterStage < 0 || aero.Table == null || aero.Atmosphere == null)
            {
                if (group != null)
                {
                    error = $"'{booster.Name}': NO RESERVE MODEL FOR LANDING GROUP '{group.Name}'.";
                    return false;
                }
                if (booster.ComesHome)
                    recoveryNotes.Add(boosterStage < 0 ? note : "NO BOOSTER RESERVE: NO AIR FOR RETURN");
                continue;
            }
            double3 site = padDir * bodyRadius;
            if (booster.HasTarget)
            {
                site = (SiteDirCcfAt(booster.TargetLatDeg, booster.TargetLonDeg) * bodyRadius).Transform(parent.GetCcf2Cci());
                double turn = omega * (launchAt - now);
                double cs = Math.Cos(turn), sn = Math.Sin(turn);
                site = new double3(cs * site.X - sn * site.Y, sn * site.X + cs * site.Y, site.Z);
            }
            // ITS OWN AIR, measured as the vehicle it becomes when it separates (KsaBoosterGeometry): a heavy's core priced with the whole stack's drag fell at twice the terminal velocity its reserve was sized for. The stack's stands in, and says so, where a booster cannot be measured.
            KsaAeroSweep.Result boosterAero = aero;
            Part boosterRoot = FindPart(vehicle, booster.RootId);
            HashSet<Part> leaving = boosterRoot != null ? PartsLeavingWith(vehicle, boosterRoot, booster.SequenceIndex) : null;
            string boosterAeroError = "BOOSTER NOT FOUND";
            if (boosterRoot == null || !sweeps.TryBooster(booster.RootId, out boosterAero, out boosterAeroError))
            {
                boosterAero = aero;
                recoveryNotes.Add($"'{booster.Name}': STACK AERO FOR ITS RETURN ({boosterAeroError})");
            }
            else
                recoveryNotes.Add(FormattableString.Invariant($"'{booster.Name}': OWN AERO {boosterAero.BoxExtents.X:F1} x {boosterAero.BoxExtents.Y:F1} x {boosterAero.BoxExtents.Z:F1} m, Cd {boosterAero.CdTailFirst:F2} TAIL-FIRST ON {boosterAero.ReferenceArea:F1} m^2 (STACK {aero.ReferenceArea:F1} m^2)"));
            // Built with no reserve, so the drop at the stage's end is the dry mass of every booster leaving there.
            AscentStage b = allStages[boosterStage];
            double boosterDryKg = b.JettisonMass;

            // THE LANDING BURN AS IT WILL BE FLOWN: at sea level, from its own engines, and braking no harder than the landing's acceleration limit (AscentRecovery.LandingAccel). Its thrust goes against its own share of the row's dry mass: side boosters leaving together split it.
            double landingThrust = double.NaN;
            double pressure = aero.Atmosphere?.SeaLevelPressure ?? 0.0;
            string groupProblem = "";
            double landingVe = group != null
                ? LandingGroupSeaLevelVe(vehicle, booster, boosterRoot, leaving, group, pressure, out landingThrust, out groupProblem)
                : leaving != null ? BoosterSeaLevelVe(vehicle, leaving, pressure, out landingThrust) : double.NaN;
            if (group != null && double.IsNaN(landingVe))
            {
                error = $"'{booster.Name}': LANDING GROUP '{group.Name}' {(groupProblem.Length > 0 ? groupProblem : "HAS NO USABLE THRUST")}.";
                return false;
            }
            int onRow = 0;
            foreach (ReturnableStage st in _s.ReturnableStages)
                if (st.SequenceIndex == booster.SequenceIndex)
                    onRow++;
            if (group != null && onRow > 1 && !SharesACommonBoosterReserve(vehicle, booster, leaving, pressure, landingThrust, landingVe))
            {
                error = $"'{booster.Name}': THE LANDING GROUP NEEDS A SEPARATE RESERVE FOR THIS UNEQUAL BOOSTER ROW.";
                return false;
            }
            double landingAccel = landingThrust / (boosterDryKg / Math.Max(onRow, 1));
            if (_s.LandingAccelLimitG > 0.0)
                landingAccel = Math.Min(landingAccel, _s.LandingAccelLimitG * StandardGravity);
            if (group != null && (!(landingVe > 0.0) || !(landingAccel > mu / (bodyRadius * bodyRadius))))
            {
                error = $"'{booster.Name}': LANDING GROUP '{group.Name}' CANNOT BRAKE EVEN AT DRY MASS.";
                return false;
            }
            var rec = new AscentRecovery
            {
                Stage = boosterStage,
                InitialReserveKg = 0.0,
                BoosterDryKg = boosterDryKg,
                BoostersOnStage = Math.Max(onRow, 1),
                FlowShare = flowShare,
                OptimalReturn = booster.OptimalReturn,
                ExhaustVelocity = b.HasLiquid ? b.Thrust / b.MassFlow : b.ExhaustVelocity,
                LandingExhaustVelocity = landingVe,
                LandingAccel = double.IsFinite(landingAccel) && landingAccel > 0.0 ? landingAccel : double.NaN,
                // Small corrections on top: a returning booster only.
                CorrectionDv = booster.ComesHome ? Math.Max(_s.BoosterCorrectionDvMs, 0.0) : 0.0,
                SiteCci = [site.X, site.Y, site.Z],
                ReferenceArea = boosterAero.ReferenceArea,
                Drag = boosterAero.Table,
                Lift = boosterAero.Lift,
                Alpha = GlideNominalAlpha(boosterAero),
                Air = aero.Atmosphere,
                // An expendable booster falls empty.
                LandingFactor = booster.ComesHome ? 1.3 : 0.0,
                // A booster that comes home keeps an entry burn when its entry would pass its limits (#170).
                EntryLimits = booster.ComesHome ? BoosterEntryLimits(boosterAero) : EntryLimits.None,
            };
            tracks.Add((rec, booster.RootId, booster.Name, booster.Mode, RecoverySiteKey(booster),
                ReturnableStageIdText(_s.ReturnableStages, boosterIndex)));
            if (!booster.ComesHome)
                continue;
            if (!AscentPhasePlan.CanKeepReserve(allStages, boosterStage))
            {
                if (group != null)
                {
                    error = $"'{booster.Name}': CANNOT KEEP PROPELLANT FOR LANDING GROUP '{group.Name}'.";
                    return false;
                }
                recoveryNotes.Add("NO BOOSTER RESERVE: SEPARATING STAGE HAS NO LIQUID LOAD OF ITS OWN");
                continue;
            }
            planned.Add((rec, booster.RootId));
            recoveryNotes.Add(FormattableString.Invariant($"BOOSTER RESERVE FROM PLAN: '{booster.Name}' ({boosterDryKg / 1000.0:F2} t dry, stage {boosterStage + 1}{(flowShare < 1.0 ? $", side boosters drawing {flowShare:P0} of its flow" : "")}, landing burn at Isp {rec.LandingVe / 9.80665:F0} s and {rec.LandingAccel / 9.80665:F1} g, {rec.CorrectionDv:F0} m/s for corrections) ")
                + (booster.HasTarget ? FormattableString.Invariant($"HOME TO lat {booster.TargetLatDeg:F3} lon {booster.TargetLonDeg:F3}") : "OPTIMAL RETURN, LANDING BURN ONLY"));
        }
        planned.Sort((x, y) => x.Recovery.Stage.CompareTo(y.Recovery.Stage));
        AscentRecovery[] recoveries = planned.Select(r => r.Recovery).ToArray();
        uint[] recoveryRoots = planned.Select(r => r.RootId).ToArray();
        string recoveryNote = string.Join("; ", recoveryNotes);

        AscentProblem Build(int stages, double qLimit, bool[] held)
        {
            AscentStage[] list = AscentPhasePlan.Truncate(allStages, stages);
            if (held != null)
                for (int i = 0; i < list.Length && i < held.Length; i++)
                    if (held[i])
                        list[i] = list[i].WithThrottleMin(FullThrottleFloor);
            return new AscentProblem
            {
                Mu = mu,
                BodyRadius = bodyRadius,
                Omega = omega,
                R0 = r0,
                V0 = v0,
                M0 = m0,
                Stages = list,
                Atmosphere = air,
                GroundRadius = groundRadius,
                TargetRadius = rIns,
                TargetSpeed = vIns,
                TargetRadialRate = radialRate,
                PlaneNormal = n0,
                QMax = qLimit,
                QAlphaMax = qAlphaMax,
                // The solid launch plans the pad hold (2026-12-07: to the pad clearance alone, with no time added for the roll, since the flight no longer waits for the roll before it pitches over; WatchRollProgram).
                PadRoll = plansPadRoll ? new AscentProblem.RollProgram(padClearM, 0.0, MaxSlewDegS) : null,
                LiftoffDirection = liftoffDir,
                // THE PLAN IS PINNED STRAIGHT UP THROUGH THE PAD CLEARANCE, liquid first stage or solid (2026-12-07, the user's call): the flight holds the command straight up to it whatever the plan says (PadHold), and a plan already turning by then left the command to catch it up on release - 4.7 deg behind and 2.6 deg/s on Test Vehicle 1. Pinned directions only, no rate rows (#171).
                PadClearanceM = padClearM,
                RollAngleRad = rollAngle,
                PlaneTurnMin = turnMin,
                PlaneTurnMax = turnMax,
                // Only while a booster's stage is a lower stage: a stack planned on fewer stages carries it to the end. Sorted by stage, so what is kept is a head of the list.
                Recoveries = recoveries.Where(r => r.Stage < stages - 1).ToArray(),
            };
        }

        int initial = count;
        for (int i = 0; i < count; i++)
            if (dvCum[i] >= InitialStagesDvMargin * vIns)
            {
                initial = i + 1;
                break;
            }

        // Everything the plan records about what it was for, captured now: the publisher runs on the worker and must not touch the game.
        string vehicleId = vehicle.Id;
        string bodyName = parent.Id;
        double solvedAt = launchAt;
        double3 startCcf = rNow.Transform(parent.GetCci2Ccf());
        double peKm = _s.PeKm, apKm = _s.ApKm, incDeg = _s.IncDeg;
        bool optimiseTiming = _s.ConvexOptimiseTiming;
        double qMaxKpa = qMax / 1000.0;
        double insAltKm = (rIns - bodyRadius) / 1000.0;

        AscentPlan Publish(AscentSolution solved, AscentProblem winningProblem, double qUsed, string[] notes, double wall, AscentPlanJob.ThrottledKept kept)
        {
            AscentStage[] plannedStages = winningProblem.Stages;
            int stages = plannedStages.Length;
            // A chosen launch time lifts off delay later, from where the spin has carried the pad: the same plan turned by omega delay, which is -PlaneTurn, and so back in the target's own plane. A chosen LAN flies now, in the plane turned by PlaneTurn.
            double delay = freeTime && solved.Nodes > 0 ? -solved.PlaneTurn / omega : 0.0;
            AscentSolution sol = freeTime ? solved.RotatedAboutSpin(-solved.PlaneTurn) : solved;
            double lanPlanned = freeLan && solved.Nodes > 0 ? lanDeg + UpfgTarget.RadToDeg(solved.PlaneTurn) : lanDeg;
            lanPlanned = (lanPlanned % 360.0 + 360.0) % 360.0;

            // Each booster's way down from this plan's separation, in the problem's frame as solved, turned with the plan into the frame it is published in. Worked out here, on the worker, from what was captured: nothing in it touches the game.
            var boosterTracks = new List<BoosterTrackView>();
            if (solved.Nodes > 0)
            {
                double3 pad = double3.Normalize(new double3(sol.Position[0], sol.Position[1], sol.Position[2]));
                double trackTurn = freeTime ? -solved.PlaneTurn : 0.0;
                foreach (var (rec, rootId, name, mode, siteKey, siteLabel) in tracks)
                {
                    BoosterReturnTrack track;
                    try
                    {
                        track = BoosterReturn.Compute(mu, bodyRadius, omega, rec, mode, solved);
                    }
                    catch (Exception e)
                    {
                        track = new BoosterReturnTrack(mode, false, "threw: " + e.Message, [], [], [], double.NaN, double.NaN);
                    }
                    boosterTracks.Add(BoosterTrackView.From(rootId, name, track, trackTurn, pad, bodyRadius,
                        siteKey, siteLabel, mode == BoosterReturnMode.Site ? rec.SiteCci : null));
                }
            }

            return new AscentPlan
            {
            Solution = sol,
            BoosterTracks = boosterTracks.ToArray(),
            Profile = sol.Nodes > 0 ? ConvexAscentProfile.FromSolution(sol, omega, bodyRadius) : null,
            Series = AscentPlanSeries.Build(sol, omega, bodyRadius, qUsed, qAlphaMax),
            VehicleId = vehicleId,
            BodyName = bodyName,
            Body = parent,
            Omega = omega,
            BodyRadius = bodyRadius,
            SolvedAt = solvedAt + delay,
            WindowAt = solvedAt,
            LaunchDelayS = delay,
            LanChosen = freeLan,
            OptimisedTiming = optimiseTiming,
            RecoverySite = recoverySite,
            RecoveryRoots = recoveryRoots,
            Mass0 = m0,
            StartCcf = startCcf,
            PeKm = peKm,
            ApKm = apKm,
            IncDeg = incDeg,
            LanDeg = lanPlanned,
            ThrottleMinPct = plannedStages.Min(st => Math.Max(st.ThrottleMin, st.PhysicalThrottleMin)) * 100.0,
            ThrottleMinRequestedPct = throttleRequestedPct,
            GLimitG = userGLimit,
            QCeilingKpa = qCeiling / 1000.0,
            SolidStages = allStages.Take(stages).Count(st => st.Solid != null),
            StartsWithSolid = startsWithSolid,
            PlansPadRoll = plansPadRoll,
            CoreThrottledDown = stagePlan.CoreThrottledDown,
            StageLines = stagePlan.Describe.Take(stages).Select((d, i) => d
                + (plannedStages[i].HasLiquid ? $", MIN {plannedStages[i].ThrottleMin:P0} OF AVAILABLE"
                    + (plannedStages[i].PhysicalThrottleMin > 0.0 ? $", ENGINE MIN {plannedStages[i].PhysicalThrottleMin:P0}" : "") : "")
                + (plannedStages[i].IsPinned ? $", PINNED TO {plannedStages[i].FixedBurnTime:F1} s" : "")).ToArray(),
            StageNotes = stagePlan.Notes.ToArray(),
            QMaxKpa = qUsed / 1000.0,
            QMaxRequestedKpa = qMaxKpa,
            QAlphaMax = qAlphaMax,
            InsertionAltKm = insAltKm,
            FinalMassFloor = Build(stages, qUsed, null).FinalMassFloor,
            StagesPlanned = stages,
            StagesAvailable = count,
            Notes = notes,
            WallSeconds = wall,
            ThrottledStages = kept?.Stages ?? "",
            LiftLeftOut = winningProblem.Atmosphere is KsaAscentAtmosphere && winningProblem.Atmosphere.BodyForce == null,
            HeldTryMassKg = kept?.TryMassKg ?? double.NaN,
            };
        }

        // The whole problem, every stage, as JSON beside the temp files: the test console's --ascent-replay solves it again offline, which is how a plan that fails in the game gets diagnosed.
        string dump = "";
        try
        {
            string dir = System.IO.Path.Combine(System.IO.Path.GetTempPath(), "afc-convex-ascent");
            System.IO.Directory.CreateDirectory(dir);
            dump = System.IO.Path.Combine(dir, $"{string.Concat(vehicleId.Split(System.IO.Path.GetInvalidFileNameChars()))}.json");
            System.IO.File.WriteAllText(dump, AscentProblemFile.ToJson(Build(count, qMax, null)));
        }
        catch (Exception e)
        {
            dump = "not written: " + e.Message;
        }

        GuidanceLog.Info(vehicle, FormattableString.Invariant($"convex ascent requested: {count} stages, trying {initial} first."));
        if (GuidanceLog.Enabled)
        {
            const string head = "convex request: ";
            if (launchAt > now)
                GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant($"lift-off at the window, {launchAt - now:F0} s from now"));
            if (freeTime)
                GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                    $"launch time free from {-turnMax / omega:+0;-0} to {-turnMin / omega:+0;-0} s of the window"));
            if (freeLan)
                GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                    $"LAN free {UpfgTarget.RadToDeg(turnMin):+0.00;-0.00} to {UpfgTarget.RadToDeg(turnMax):+0.00;-0.00} deg of the plane over the pad"));
            if (recoveryNote.Length > 0)
                GuidanceLog.DebugWrapped(vehicle, head, recoveryNote);
            GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                $"{m0 / 1000.0:F1} t, target {(rIns - bodyRadius) / 1000.0:F0} km at {vIns:F0} m/s"));
            GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant($"inc {_s.IncDeg:F2} deg, LAN {lanDeg:F2} deg"));
            GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant($"q {qMaxKpa:F0} kPa, q-alpha {qAlphaMax:F0} Pa rad"));
            GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                $"throttle floor {floor * 100.0:F0} %, by stage {string.Join("/", allStages.Select(st => FormattableString.Invariant($"{st.ThrottleMin * 100.0:F0}")))} %"));
            GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                $"accel limit {accelLimitG:F2} g on {allStages.Count(st => double.IsFinite(st.AccelerationLimit))} stages, structure {structuralGLimit:F2} g"));
            GuidanceLog.DebugWrapped(vehicle, head, double.IsFinite(userGLimit)
                ? FormattableString.Invariant($"g-limit {userGLimit:F2} g, drag area {dragArea:F1} m^2")
                : FormattableString.Invariant($"g-limit off, drag area {dragArea:F1} m^2"));
            GuidanceLog.DebugWrapped(vehicle, head, atmosphere != null
                ? FormattableString.Invariant($"air rho0 {atmosphere.SeaLevelDensity:G4} kg/m^3, P0 {atmosphere.SeaLevelPressure:G6} Pa")
                : "no air");
            if (atmosphere != null)
                GuidanceLog.DebugWrapped(vehicle, head, FormattableString.Invariant(
                    $"air H0 {atmosphere.SeaLevelScaleHeight / 1000.0:F2} km, top {atmosphere.TopAltitude / 1000.0:F1} km, a {atmosphere.SpeedOfSound:F1} m/s"));
            GuidanceLog.DebugWrapped(vehicle, "convex problem: ", dump);
            for (int i = 0; i < count; i++)
                GuidanceLog.DebugWrapped(vehicle, FormattableString.Invariant($"convex stage {i + 1}: "), stagePlan.Describe[i]
                    + (allStages[i].IsPinned ? FormattableString.Invariant($", pinned to {allStages[i].FixedBurnTime:F1} s") : "")
                    + (allStages[i].JettisonMass > 0.0 ? FormattableString.Invariant($", drops {allStages[i].JettisonMass / 1000.0:F2} t") : ""));
            for (int m = 0; m < gathered.Motors.Count; m++)
                GuidanceLog.DebugWrapped(vehicle, "convex solid: ", FormattableString.Invariant(
                    $"'{gathered.Motors[m].Name}' burns {gathered.Motors[m].BurnTime:F1} s in the game's model, its thrust profile {gathered.ProfileSeconds[m]:F1} s, flow {gathered.Motors[m].MassFlow[0]:F0} -> {gathered.Motors[m].MassFlow[^1]:F0} kg/s"));
            foreach (string note in stagePlan.Notes)
                GuidanceLog.DebugWrapped(vehicle, "convex note: ", note);
        }

        double handoverRadius = bodyRadius + _s.HandoverAltKm * 1000.0;
        job = new AscentPlanJob(Build, count, initial, qMax, Publish,
                                (problem, sol) => StagesUpfgFliesThrottled(problem, sol, handoverRadius), qCeiling);
        error = "";
        return true;
    }

    /// <summary>A planned throttle under this fraction of what the stage can give, full thrust or the acceleration limit, is one UPFG does not fly.</summary>
    private const double UpfgThrottleSlack = 0.9;

    /// <summary>
    /// The stages of a converged plan that light at or above the hand-over radius and that the plan throttles below what UPFG gives them, or null for none. Runs on the worker, on plain data.
    ///
    /// WHY THEY ARE HELD. Every stage that lights above the hand-over altitude burns wholly under UPFG, which flies full thrust and holds only the acceleration limit. Left free, the plan can throttle such a stage far down, a low-thrust arc on which a lofted climb coasts up to the insertion radius while the engines add the horizontal speed slowly. That arc is the plan's own optimum, but UPFG cannot fly it. From the lofted state it is handed, UPFG burns at full thrust, so it reaches orbital speed long before the plan would and has to pitch up and then far down to stop the climb at the insertion radius. Its steering is then tens of degrees off the plan at the hand-over, and the burn costs hundreds of m/s more than planned. Held at full thrust, the plan shapes its climb for the burn that will be flown.
    ///
    /// A stage that lights below the hand-over altitude keeps its throttle, because the plan flies it through the air. Only liquid stages that are free to throttle are candidates: solids follow their grain, and a pinned stage is already held.
    /// </summary>
    /// <summary>
    /// The plan stage whose end separates <paramref name="booster"/>: the last stage of the staging model that burns any of its engines. The plan's stages are the model's, one for one. -1, with <paramref name="note"/> saying why, when the booster has no such stage.
    ///
    /// SIDE BOOSTERS (#176). When the stage's liquid engines partly burn on into the next, what leaves is side boosters beside a core, all on one throttle. <paramref name="flowShare"/> is then the leaving engines' share of the stage's propellant flow, at vacuum design performance; one otherwise. Every side booster on that row leaves with the stage, so the stage's jettison and the reserve are all of theirs together.
    /// </summary>
    private static int BoosterPlanStage(Vehicle vehicle, ReturnableStage booster, UpfgVehicle model,
                                        Dictionary<UpfgStage, HashSet<Part>> stageParts, AscentStage[] allStages,
                                        out double flowShare, out string note)
    {
        note = "";
        flowShare = 1.0;
        int planStages = allStages.Length;
        if (model.Stages.Count != planStages)
        {
            note = "NO BOOSTER RESERVE: PLAN STAGES DO NOT MATCH THE STAGE MODEL";
            return -1;
        }
        Part root = null;
        ReadOnlySpan<Part> parts = vehicle.Parts.Parts;
        for (int i = 0; i < parts.Length && root == null; i++)
            if (parts[i].InstanceId == booster.RootId)
                root = parts[i];
        if (root == null)
        {
            note = "NO BOOSTER RESERVE: BOOSTER NOT FOUND ON THE VEHICLE";
            return -1;
        }

        _boosterParts.Clear();
        CollectSubtree(root, _boosterParts);
        int last = -1;
        for (int i = 0; i < model.Stages.Count; i++)
        {
            if (!stageParts.TryGetValue(model.Stages[i], out HashSet<Part> burning))
                continue;
            foreach (Part p in burning)
            {
                if (_boosterParts.Contains(p) || _boosterParts.Contains(p.FullPart))
                {
                    last = i;
                    break;
                }
            }
        }
        _boosterParts.Clear();
        if (last < 0)
        {
            note = "NO BOOSTER RESERVE: NO STAGE BURNS THE BOOSTER'S ENGINES";
            return -1;
        }

        // Liquid engines only: solids burning on past a core that runs dry first are not a core burning on past side boosters.
        if (last + 1 < model.Stages.Count
            && stageParts.TryGetValue(model.Stages[last], out HashSet<Part> here)
            && stageParts.TryGetValue(model.Stages[last + 1], out HashSet<Part> after))
        {
            bool coreBurnsOn = false;
            foreach (Part p in here)
                coreBurnsOn |= after.Contains(p) && !BurnsSolid(p);
            if (coreBurnsOn)
            {
                // SIDE BOOSTERS (#176): one throttle drives them and the core, so what they keep back is their share of the stage's flow, and the core's share stays aboard (AscentRecovery.FlowShare).
                double leaving = 0.0, all = 0.0;
                foreach (Part p in here)
                {
                    if (BurnsSolid(p))
                    {
                        note = "NO BOOSTER RESERVE: SIDE BOOSTERS BESIDE SOLIDS ARE NOT PLANNED";
                        return -1;
                    }
                    (_, double flow) = KsaVehicleAdapter.PartDesignPerformance(vehicle.Parts, p, 0.0);
                    if (!(flow > 0.0))
                        continue;
                    all += flow;
                    if (!after.Contains(p))
                        leaving += flow;
                }
                if (!(leaving > 0.0) || !(all > 0.0))
                {
                    note = "NO BOOSTER RESERVE: NO FLOW FOR THE SIDE BOOSTERS' ENGINES";
                    return -1;
                }
                flowShare = leaving / all;
            }
        }

        // A core the plan throttles down to outlast its solids burns its load on into the next stage (AscentStage.LiquidCarriesOver), and leaves where that load ends.
        while (last < planStages - 1 && allStages[last].LiquidCarriesOver)
            last++;
        return last;
    }

    private static bool BurnsSolid(Part part)
    {
        foreach (EngineController engine in part.Modules.Get<EngineController>())
        {
            if (engine.Rockets == null)
                continue;
            foreach (Rocket rocket in engine.Rockets)
                foreach (RocketCore core in rocket.Cores)
                    if (core is SolidMotor)
                        return true;
        }
        return false;
    }

    /// <summary>
    /// Each optimal-return booster's landing point from <paramref name="plan"/>, as lat/lon on the ground (VehicleAutopilotState.OptimalReturnSites): where its coast from the plan's separation comes down. The plan's frame is inertial at its lift-off (AscentPlan.SolvedAt); the point is fixed to the ground there, so turning it on by the body's spin since gives where that ground is now.
    /// </summary>
    private static void AdoptOptimalReturnSites(AscentPlan plan, IParentBody parent)
    {
        foreach (BoosterTrackView t in plan.BoosterTracks)
        {
            if (t.Mode != BoosterReturnMode.OptimalReturn || !t.Track.Ok || !_s.StageOptimalReturn.Contains(t.RootId))
                continue;
            double3 g = new double3(t.Track.Impact[0], t.Track.Impact[1], t.Track.Impact[2]);
            double3 ccf = double3.Normalize(RotZ(g, plan.Omega * (SimNow() - plan.SolvedAt)).Transform(parent.GetCci2Ccf()));
            double lat = Math.Asin(Math.Clamp(ccf.Z, -1.0, 1.0)) * 180.0 / Math.PI;
            double lon = Math.Atan2(ccf.Y, ccf.X) * 180.0 / Math.PI;
            _s.OptimalReturnSites[t.RootId] = new double2(lat, lon);
        }
        _s.StageModelDirty = true;
    }

    /// <summary>The plan status's booster part: one booster's reserve and burns, or each stage's reserve when several boosters come home (#130). Empty with none.</summary>
    private static string PlanReservesText(AscentSolution sol)
    {
        AscentRecoveryResult[] rs = sol.Recoveries;
        if (rs.Length == 0 || !double.IsFinite(rs[0].ReserveKg))
            return "";
        if (rs.Length == 1)
            return FormattableString.Invariant($" BOOSTER RESERVE {rs[0].ReserveKg / 1000.0:F2} t: BOOSTBACK {rs[0].BoostbackDv:F0} m/s, {EntryText(rs[0])}LANDING {rs[0].LandingDv:F0} m/s.");
        var parts = new List<string>();
        int lastStage = -1;
        foreach (AscentRecoveryResult r in rs)
        {
            if (r.Stage == lastStage)
                continue;
            lastStage = r.Stage;
            parts.Add(FormattableString.Invariant($"{r.ReserveKg / 1000.0:F2} t AT STAGE {r.Stage + 1}"));
        }
        return " BOOSTER RESERVES " + string.Join(", ", parts) + ".";
    }

    /// <summary>The plan status's entry part for one booster (#170): its entry burn and the peaks without it and with it, or the peaks it meets with none. Empty where the entry was not judged.</summary>
    private static string EntryText(AscentRecoveryResult r)
    {
        if (!r.EntryBefore.Tracked)
            return "";
        static string Peaks(in EntryLoads l) => FormattableString.Invariant(
            $"{l.PeakAeroAccel / StandardGravity:F1} g, {l.PeakQPa / 1000.0:F0} kPa, {l.PeakHeatFluxWm2 / 1000.0:F0} kW/m2");
        return r.EntryDv > 0.0
            ? FormattableString.Invariant($"ENTRY {r.EntryDv:F0} m/s (PEAKS {Peaks(r.EntryBefore)} WITHOUT, {(r.EntryAfter.Tracked ? Peaks(r.EntryAfter) : "?")} WITH), ")
            : $"NO ENTRY BURN (PEAKS {Peaks(r.EntryBefore)}), ";
    }

    /// <summary>The part with InstanceId <paramref name="rootId"/> on <paramref name="vehicle"/>, or null.</summary>
    private static Part FindPart(Vehicle vehicle, uint rootId)
    {
        ReadOnlySpan<Part> parts = vehicle.Parts.Parts;
        for (int i = 0; i < parts.Length; i++)
            if (parts[i].InstanceId == rootId)
                return parts[i];
        return null;
    }

    /// <summary>
    /// The exhaust velocity of the engines among <paramref name="leaving"/> - the parts that leave with a booster (PartsLeavingWith) - at sea-level pressure <paramref name="seaLevelPressure"/> (Pa), m/s, and their thrust there, N: their design thrust over their mass flow (KsaVehicleAdapter.PartDesignPerformance). The landing burn is flown near the ground, where a vacuum-tuned engine gives far less than the stage's vacuum figure (AscentRecovery.LandingExhaustVelocity). NaN when the booster has no engine that flows.
    /// </summary>
    private static double BoosterSeaLevelVe(Vehicle vehicle, HashSet<Part> leaving, double seaLevelPressure, out double thrustN)
    {
        thrustN = double.NaN;
        // By the part that carries each engine, once: PartDesignPerformance takes all of a part's engines.
        var engineParts = new HashSet<Part>();
        foreach (Part part in leaving)
            foreach (EngineController engine in part.SubtreeModules.Get<EngineController>())
                engineParts.Add(engine.Parent);

        double thrust = 0.0, flow = 0.0;
        foreach (Part part in engineParts)
        {
            (float3 thrustVec, double massFlow) = KsaVehicleAdapter.PartDesignPerformance(vehicle.Parts, part, seaLevelPressure);
            thrust += thrustVec.Length();
            flow += massFlow;
        }
        double ve = flow > 0.0 ? thrust / flow : double.NaN;
        if (!(ve > 0.0) || !double.IsFinite(ve))
            return double.NaN;
        thrustN = thrust;
        return ve;
    }

    // Scratch for BoosterPlanStage, filled and consumed inside one call.
    private static readonly HashSet<Part> _boosterParts = new HashSet<Part>();

    private static bool[] StagesUpfgFliesThrottled(AscentProblem problem, AscentSolution sol, double handoverRadius)
    {
        bool[] held = null;
        for (int i = 0; i < problem.Stages.Length; i++)
        {
            AscentStage st = problem.Stages[i];
            double floor = double.IsNaN(st.ThrottleMin) ? problem.Settings.ThrottleMin : st.ThrottleMin;
            if (st.Solid != null || !st.HasLiquid || st.IsPinned || floor >= FullThrottleFloor)
                continue;
            int first = Array.IndexOf(sol.NodeStage, i);
            if (first < 0 || NodeRadius(sol, first) < handoverRadius)
                continue;
            for (int k = first; k < sol.Nodes && sol.NodeStage[k] == i; k++)
            {
                double u = new double3(sol.Throttle[k * 3], sol.Throttle[k * 3 + 1], sol.Throttle[k * 3 + 2]).Length();
                double full = k < sol.FullThrust.Length ? sol.FullThrust[k] : 0.0;
                double most = double.IsFinite(st.AccelerationLimit) && full > 0.0
                    ? Math.Min(1.0, st.AccelerationLimit * sol.Mass[k] / full)
                    : 1.0;
                if (u < UpfgThrottleSlack * most)
                {
                    (held ??= new bool[problem.Stages.Length])[i] = true;
                    break;
                }
            }
        }
        return held;
    }

    private static double NodeRadius(AscentSolution sol, int k)
        => new double3(sol.Position[k * 3], sol.Position[k * 3 + 1], sol.Position[k * 3 + 2]).Length();

    // --- flying the plan ------------------------------------------------------

    /// <summary>
    /// Whether the stored plan may be flown on this vehicle as it is now. A plan belongs to the vehicle, place, mass, lift-off instant, target and limits it was solved for; the commit calculates a new one for a plan that has lost any of them, and the reason says why.
    /// </summary>
    /// <param name="launchAt">The lift-off it would be flown from, sim time: now for a launch, the window's instant for one armed to wait for it.</param>
    private static bool ConvexPlanFlyable(Vehicle vehicle, Orbit orbit, IParentBody parent, double launchAt, out string why)
    {
        AscentPlan p = _s.AscentPlan;
        if (p == null)
        {
            why = "NO PLAN";
            return false;
        }
        if (!p.Usable)
        {
            why = p.Solution?.Usable == true && p.OverQCeiling
                ? FormattableString.Invariant($"PEAK Q {p.PeakQKpa:F0} kPa, LIMIT {p.QCeilingKpa:F0} kPa (BREAKUP {BreakupQ / 1000.0:F0} kPa)")
                : "NO SOLUTION";
            return false;
        }
        if (p.VehicleId != vehicle.Id || !ReferenceEquals(p.Body, parent))
        {
            why = "PLANNED FOR ANOTHER CRAFT OR BODY";
            return false;
        }
        double3 ccf = orbit.StateVectors.PositionCci.Transform(parent.GetCci2Ccf());
        if ((ccf - p.StartCcf).Length() > PlanStartToleranceM)
        {
            why = "CRAFT MOVED";
            return false;
        }
        if (Math.Abs(LaunchClamps.FlyingMass(vehicle) - p.Mass0) > PlanMassTolerance * p.Mass0)
        {
            why = "MASS CHANGED";
            return false;
        }
        if (p.TargetDiffers(_s.PeKm, _s.ApKm, _s.IncDeg, _s.LanDeg))
        {
            why = "ORBIT CHANGED";
            return false;
        }
        if (p.SettingsDiffer(ConvexQMaxKpaUsed(), ConvexQAlphaMaxUsed(), _s.ConvexThrottleMinPct, UserGLimitG)
            || p.OptimisedTiming != _s.ConvexOptimiseTiming)
        {
            why = "LIMITS CHANGED";
            return false;
        }
        if (p.StartsWithSolid && p.PlansPadRoll != (_s.ForceRoll
            && IsPadAscent(orbit.StateVectors.PositionCci, orbit.StateVectors.VelocityCci, parent)))
        {
            why = "PAD ROLL PROGRAM CHANGED";
            return false;
        }
        if (p.RecoverySite != RecoverySitesKey())
        {
            why = "BOOSTER LANDING TARGET CHANGED SINCE PLAN";
            return false;
        }
        why = LandingGroupsChangedSincePlan(vehicle);
        if (why.Length > 0)
            return false;
        double late = launchAt - p.SolvedAt;
        if (Math.Abs(late) > PlanLaunchToleranceS)
        {
            why = late > 0.0
                ? $"PLANNED FOR LIFTOFF {late:F0} s EARLIER"
                : $"PLANNED FOR LIFTOFF {-late:F0} s LATER";
            return false;
        }
        why = "";
        return true;
    }

    /// <summary>The max-q of the LAUNCH page as a plan is solved to it, floored away from zero and held at <see cref="QPlanHighest"/> at most, because a plan that needs more is not flown.</summary>
    private static double ConvexQMaxKpaUsed() => Math.Clamp(_s.ConvexQMaxKpa, 0.1, QPlanHighest / 1000.0);
    private static double ConvexQAlphaMaxUsed() => Math.Max(_s.ConvexQAlphaMax, 1.0);

    /// <summary>Air-relative speed: what the profile is indexed by.</summary>
    private static double AirSpeed(double3 r, double3 v, IParentBody parent)
        => (v - double3.Cross(new double3(0, 0, parent.GetAngularVelocity()), r)).Length();

    /// <summary>
    /// The open-loop phase's command: the plan's attitude where the vehicle is on the plan, and the rate that command is turning at. See <see cref="ConvexProfileDirection"/> for where it is on the plan; the rate is the command's own, differenced step to step, so it includes the local horizon turning under the vehicle as well as the programme itself.
    /// </summary>
    private static double3 ConvexProfileCommand(Vehicle vehicle, double3 r, double3 v, IParentBody parent, double stepDt,
                                                out double3 rate)
    {
        double3 want = ConvexProfileDirection(vehicle, r, v, parent);
        rate = DifferencedRate(ref _s.ConvexLastWant, want, stepDt);
        return want;
    }

    /// <summary>
    /// A planned pad roll follows elapsed solid burn time in the first phase. After that, the profile advances by air speed within the stage the vehicle's mass and thrust say it burns (ConvexAscentProfile.StageOf), so a separation or an engine change can bring it back in step with the vehicle.
    /// </summary>
    private static double3 ConvexProfileDirection(Vehicle vehicle, double3 r, double3 v, IParentBody parent)
    {
        AscentPlan plan = _s.FlyingPlan;
        ConvexAscentProfile profile = plan?.Profile;
        if (profile == null)
            return double3.Normalize(r);
        double now = SimNow();
        double dt = double.IsFinite(_s.ConvexLastTime) ? Math.Max(0.0, now - _s.ConvexLastTime) : 0.0;
        _s.ConvexLastTime = now;
        double mass = LaunchClamps.FlyingMass(vehicle);
        // Uncapped, as the plan's full thrust is: the plan holds the acceleration limit itself.
        double thrust = KsaEnginePerf.UncappedAtPressure(vehicle, KsaEnginePerf.AmbientPressureAt(parent, r.Length() - parent.MeanRadius)).thrust;
        if (plan.PlansPadRoll && _s.ConvexStage == 0 && profile.StageOf(mass, thrust, 0) == 0)
        {
            // A solid grain burns during the vertical flight, but not while guidance waits for ignition.
            if (!double.IsFinite(_s.ConvexSolidIgnitionTime) && HasBurningSolid(vehicle))
                _s.ConvexSolidIgnitionTime = now - dt;
            if (double.IsFinite(_s.ConvexSolidIgnitionTime))
                _s.ConvexPlanTime = Math.Clamp(now - _s.ConvexSolidIgnitionTime, 0.0, profile.StageEndTime(0));
        }
        else
        {
            _s.ConvexPlanTime = profile.Advance(_s.ConvexPlanTime, AirSpeed(r, v, parent), mass, thrust, dt,
                ref _s.ConvexStage, ref _s.ConvexStageSpeed, ref _s.ConvexFastest);
        }
        return profile.Direction(r, _s.ConvexPlanTime, _s.ConvexStage);
    }

    private static bool HasBurningSolid(Vehicle vehicle)
    {
        ReadOnlySpan<RocketState> states = RocketStates.Of(vehicle.Parts);
        if (states.IsEmpty)
            return false;
        foreach (EngineController engine in vehicle.Parts.Modules.Get<EngineController>())
            foreach (Rocket rocket in engine.Rockets)
                if (rocket is SolidRocket && (uint)rocket.StatesIdx < (uint)states.Length
                    && states[rocket.StatesIdx].Throttle > 0f)
                    return true;
        return false;
    }

    /// <summary>The rotation rate that takes <paramref name="last"/> to <paramref name="want"/> in one step, rad/s about their common normal; and <paramref name="last"/> moved on to <paramref name="want"/>.</summary>
    private static double3 DifferencedRate(ref double3 last, double3 want, double stepDt)
    {
        double3 rate = default;
        if (last.Length() > 0.5 && stepDt > 1e-6)
        {
            double3 axis = double3.Cross(last, want);
            if (axis.Length() > 1e-12)
                rate = double3.Normalize(axis) * (AngleBetween(last, want) / stepDt);
        }
        last = want;
        return rate;
    }

    /// <summary>
    /// How far the command has turned from the profile's attitude to UPFG's since the hand-over: 0 at the hand-over, 1 once <see cref="ConvexBlendSeconds"/> have passed, and 1 when there is no blend. A smoothstep, so the turn starts and ends at zero rate rather than kinking the command twice.
    ///
    /// WHY BLEND. At the hand-over UPFG's steering and the plan's attitude differ by up to ten degrees - the plan was solved to insertion with the whole climb in view, UPFG from the state it is handed - and the command slew limit turned that difference into a five-degree-a-second snap, which reads as a jerk. Blended over fifteen seconds the same difference is under one degree a second, and UPFG, which re-solves every cycle regardless, loses only the fraction of a second of optimality the blend holds it off its own steering.
    /// </summary>
    private static double ConvexBlendWeight()
    {
        if (!double.IsFinite(_s.ConvexBlendStart) || _s.FlyingPlan?.Profile == null)
            return 1.0;
        double x = (SimNow() - _s.ConvexBlendStart) / ConvexBlendSeconds;
        if (x >= 1.0)
        {
            _s.ConvexBlendStart = double.NaN;
            return 1.0;
        }
        x = Math.Max(x, 0.0);
        return x * x * (3.0 - 2.0 * x);
    }

    /// <summary>The ClosedLoop command while the hand-over blend runs: the profile's attitude turned toward UPFG's by the blend weight, about their common normal.</summary>
    private static double3 ConvexBlendCommand(Vehicle vehicle, double3 r, double3 v, IParentBody parent, double3 upfgDir,
                                              double weight, double stepDt, out double3 rate)
    {
        double3 from = double3.Normalize(ConvexProfileDirection(vehicle, r, v, parent));
        double3 to = double3.Normalize(upfgDir);
        double3 axis = double3.Cross(from, to);
        double3 want = axis.Length() > 1e-12
            ? RotateAbout(from, double3.Normalize(axis), weight * AngleBetween(from, to))
            : to;
        rate = DifferencedRate(ref _s.ConvexLastWant, want, stepDt);
        return want;
    }

    /// <summary>
    /// The profile's throttle, as the engines take it. The plan's throttle is a fraction of the liquid engines' full thrust at the altitude flown, and thrust is not proportional to the throttle setting in air (see KsaEnginePerf.ThrustAtThrottle), so the demand is turned into a setting through the engines' own curve. Full throttle whenever the plan is within half a percent of it - which, at the script's 99 % floor, is all the time - and whenever the vehicle cannot throttle.
    ///
    /// The fraction is of the UNCAPPED full thrust, because the plan holds the acceleration limit itself. Taking it of the thrust KsaEnginePerf.StructuralThrottleCap leaves would apply the structural limit a second time.
    ///
    /// WHILE A SOLID BURNS the throttle is the liquid engines' alone: the plan adds the solids' thrust outside it (#73), and a core lit with its boosters may be planned well below full to outlast them (#32). The fraction is then of the liquids' full thrust, set through their curve alone.
    /// </summary>
    private static float ConvexThrottle(Vehicle vehicle, IParentBody parent)
    {
        ConvexAscentProfile profile = _s.FlyingPlan?.Profile;
        if (profile == null)
            return 1f;
        double fraction = profile.Throttle(_s.ConvexPlanTime, _s.ConvexStage);
        if (!(fraction < 0.995))
            return 1f;
        double altitude = vehicle.Orbit.StateVectors.PositionCci.Length() - parent.MeanRadius;
        double pressure = KsaEnginePerf.AmbientPressureAt(parent, altitude);
        double full = KsaEnginePerf.UncappedAtPressure(vehicle, pressure).thrust;
        if (!(full > 0.0))
            return 1f;
        KsaEnginePerf.ThrustCommand command = KsaEnginePerf.CommandForThrust(vehicle, fraction * full, pressure);
        if (command.Status == KsaEnginePerf.ThrustStatus.UnsupportedEngine)
            command = KsaEnginePerf.CommandLiquidFraction(vehicle, fraction, pressure);
        return command.Status is KsaEnginePerf.ThrustStatus.Available or KsaEnginePerf.ThrustStatus.BelowMinimum
                                 or KsaEnginePerf.ThrustStatus.AboveMaximum
            ? (float)command.Throttle
            : 1f;
    }

    /// <summary>
    /// Whether the open-loop profile is done: above the hand-over altitude with UPFG converged, or out of plan altogether. The convergence test is a guard, not a criterion: UPFG solves from lift-off, so by the hand-over altitude it has had minutes to converge, but flying an unconverged solution would steer on nothing.
    /// </summary>
    private static bool ConvexProfileDone(double3 r, double3 v, IParentBody parent, double bodyRadius, out string why)
    {
        ConvexAscentProfile profile = _s.FlyingPlan?.Profile;
        double alt = r.Length() - bodyRadius;
        if (profile == null)
        {
            why = "NO PROFILE TO FLY";
            return true;
        }
        if (_s.ConvexPlanTime >= profile.EndTime)
        {
            why = "PLAN RAN OUT";
            return true;
        }
        // HandoverAltKm is UPFG FROM, held under three quarters of the target periapsis: a target orbit below UPFG FROM, as on the Moon, would be reached without the altitude ever being crossed.
        double handoverKm = _s.HandoverAltKm;
        // UPFG can throttle the core without slowing the solids, so preserve the planned mass schedule until the first phase ends.
        bool finishingSolidLaunch = _s.FlyingPlan.PlansPadRoll && profile.Stages > 1 && _s.ConvexStage == 0;
        if (alt >= handoverKm * 1000.0 && _s.Upfg.Converged && !finishingSolidLaunch)
        {
            why = AscentHandover.CappedByPe(_s.ConvexHandoverAltKm, _s.PeKm, _s.ApKm)
                ? $"ABOVE {handoverKm:F1} km, 75 % OF PE"
                : $"ABOVE {handoverKm:F0} km";
            return true;
        }
        why = "";
        return false;
    }
}
