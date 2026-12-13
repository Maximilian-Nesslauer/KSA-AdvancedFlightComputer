using System.Reflection;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Guidance.Scvx.Ascent;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using Brutal.Numerics;
using HarmonyLib;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// The convex ascent end to end, on a real vehicle: plan it through the production planner, fly the plan open
// loop, hand over to UPFG, and reach orbit.
//
// The vehicle starts a few hundred metres above the terrain, upright, co-rotating and climbing.
//
// What it proves: Calculate builds the problem from the live part tree on the sim step and the worker converges
// it; EXECUTE flies the profile in place of the gravity turn, from lift-off to the hand-over altitude, with the
// vehicle's altitude following the plan's; the command turns onto UPFG's steering smoothly over the hand-over blend
// rather than slewing onto it; and the orbit the game reports after cutoff is the one asked for. The planned mass
// to orbit is reported against the flown one.
//
// Twice: at the script's 99 % throttle floor, where the plan is a full-throttle one, and at a 40 % floor, where the
// plan throttles the liquid stages and the profile has to fly that throttle as well as the attitude. And once on a
// stack that burns solid motors, whose thrust the plan now follows along each motor's own curve (#73).
public abstract class ConvexAscentFlightTest : AfcTest
{
    /// <summary>The plan's throttle floor, percent.</summary>
    protected abstract double ThrottleFloorPct { get; }

    /// <summary>The saves to fly, first found first.</summary>
    protected virtual string[] Saves => DefaultSaves;

    /// <summary>Skip a save that burns no solids.</summary>
    protected virtual bool RequiresSolids => false;

    /// <summary>Hold the climb to the plan's altitude all the way to the hand-over. Off where a known drift is tracked elsewhere; the deviation is still logged.</summary>
    protected virtual bool ChecksClimbTracking => true;

    /// <summary>How far each staging may land off the plan's altitude, km, or NaN for no check.</summary>
    protected virtual double StagingAltitudeTolKm => double.NaN;

    /// <summary>Log every UPFG solve from UpfgSolveLogLeadS before the hand-over to the end of the blend watch: its stage model, steering and the command.</summary>
    protected virtual bool LogsUpfgSolvesAroundHandover => false;

    private const double UpfgSolveLogLeadS = 10.0;

    private static readonly string[] DefaultSaves = { "Test Vehicle 1", "Test Vehicle 2" };

    private const double SiteLatDeg = 28.5;
    private const double SiteLonDeg = 0.0;
    private const double PadHeightM = 300.0;
    private const double SpawnClimbMs = 15.0;
    private const double TargetAltKm = 200.0;
    private const double TargetIncDeg = 35.0;
    private const double HandoverAltKm = 80.0;
    private const double GLimitG = 4.0;

    private const double PlanTimeoutS = 180.0;
    private const double StepDt = 0.25;
    private const double TerminalStepDt = 0.02;
    private const double MaxFlightSeconds = 1500.0;
    private const double SampleIntervalS = 5.0;
    // THE PITCH-OVER WATCH: through the first PitchOverWatchS the flight steps at PitchOverStepDt, near a game frame, and the command's and the craft's turning rate and angular acceleration are logged and their peaks reported, so a pitch-over that snaps (a step in the commanded rate) shows as a number.
    private const double PitchOverWatchS = 60.0;
    private const double PitchOverStepDt = 0.05;
    // The craft's own angular acceleration is differenced over this span, s: shorter reads the gimbal loop's chatter, not the turn.
    private const double BodyAccelSpanS = 0.25;

    // How far the flown climb may sit off the plan's altitude, at the flight's place on the plan, before the hand-over, km. On 2stage_new it stays within 4.5 km. Kept at twice that: the plan's drag is the whole stack's all the way up. Solids fly their own thrust curves in the plan since #73; the solids test reports how far each staging lands off the plan's.
    private const double ProfileAltitudeTolKm = 10.0;
    // At an engine set burning out the plan's next stage gains a few tenths of a m/s each second, so a vehicle that enters it while its old engines still burn reads the speed they add as seconds of plan time and flies the attitude of a flatter flight path than its own. Two seconds after the boundary the plan time should have run on with the flight's clock, within this, s.
    private const double EngineChangeWatchS = 2.0;
    private const double EngineChangeLeadTolS = 1.0;
    // The orbit is UPFG's, not the plan's: the same bounds as its own ascent test (see GuidanceAscentArgPeTest) and wide enough for its cutoff at four g on this step. On 2stage_new it inserted 10 km low at periapsis and 23 km high at apoapsis.
    private const double PeriapsisTolKm = 25.0;
    private const double ApoapsisTolKm = 30.0;
    private const double InclinationTolDeg = 0.25;

    // How fast the command may turn through the hand-over blend, deg/s. The slew limit it replaces is 5 deg/s, which is what a snap onto UPFG's steering reads as; blended, a ten-degree difference turns at a peak of 1 deg/s on top of UPFG's own rate.
    // A step at which UPFG's own steering turns faster than the limit is not counted: the command would turn as fast with no blend at all. The solve after a separation works on a new stage list and on the coast the staging took, and its steering can step by a degree within one guidance cycle; the slew limit holds that, and it is UPFG's rate, not the blend's.
    private const double BlendRateLimitDegS = 2.5;
    private const double BlendWatchS = 20.0;
    // The note AscentPlanJob leaves when the solve with a stage held at full thrust did not converge and the first plan stays. That plan throttles a stage UPFG flies at full thrust, so the two hand over tens of degrees apart and the blend check fails; the log says so.
    private const string ThrottledPlanKeptNote = "the throttled plan is kept";

    private static readonly double ConvexBlendSeconds =
        (double)AccessTools.Field(typeof(GuidanceWindow), "ConvexBlendSeconds").GetRawConstantValue()!;

    // The command tracker's acceleration limit (GuidanceWindow.CommandAccelMaxDegS2, AttitudeCommandShaper), deg/s^2: the most the commanded turning rate may change by, at the start of the pitch-over and at its end. Before it the pad hold's release stepped the rate to 5 deg/s in one frame, 100 deg/s^2 on the 20 ms step (2026-12-07).
    private static readonly double CommandAccelMaxDegS2 =
        (double)AccessTools.Field(typeof(GuidanceWindow), "CommandAccelMaxDegS2").GetRawConstantValue()!;
    // Room over that limit for the watch's own differencing: the direction flown step to step is differenced twice, and a guidance step does not land exactly on each test step.
    private const double CommandAccelTolFactor = 1.5;
    // How far past the pad clearance the command may still be vertical, as a share of the clearance plus a fixed allowance, m: at 1 deg/s^2 the command is 0.05 deg off vertical a third of a second after the release, a few metres of climb; the roll-first hold it replaces let go 850 m late.
    private const double ReleaseLateShare = 0.5;
    private const double ReleaseLateM = 20.0;

    // How far off the pad's zenith the plan may point below the pad clearance, deg: it is pinned straight up there (AscentProblem.PadClearanceM, 2026-12-07), to the solver's tolerance; before the pin Test Vehicle 1's plan was 1.8 deg off at 15 m and 3.2 deg at 38 m.
    private const double PlanBelowClearanceTolDeg = 0.05;

    // A throttled plan is one that goes below this anywhere.
    private const double ThrottledBelow = 0.9;
    // GuidanceWindow.ConvexThrottle commands full throttle for a planned fraction at or above this.
    private const double FullThrottlePlan = 0.995;
    // How far the lowest flown command may sit above the lowest planned fraction. The command is a throttle setting and the plan a thrust fraction, which the engine's throttle curve maps a little apart.
    private const double ThrottleFollowTol = 0.03;

    private static readonly AccessTools.FieldRef<VehicleAutopilotState> AmbientState =
        AccessTools.StaticFieldRefAccess<VehicleAutopilotState>(
            AccessTools.Field(typeof(GuidanceWindow), "_s"));

    private static readonly MethodInfo StartGuidance =
        AccessTools.Method(typeof(GuidanceWindow), "StartGuidance");

    private static readonly MethodInfo LanOverhead =
        AccessTools.Method(typeof(GuidanceWindow), "LanOverhead");

    private static readonly MethodInfo ConvexThrottle =
        AccessTools.Method(typeof(GuidanceWindow), "ConvexThrottle");

    // The flown vessel, and the stack that disposed it, so a flight that stops because the vessel is gone names who removed it.
    private static Vehicle? _flown;
    private static string? _flownDisposedBy;

    private static void RecordFlownDispose(Vehicle __instance)
    {
        if (ReferenceEquals(__instance, _flown) && _flownDisposedBy == null)
            _flownDisposedBy = Environment.StackTrace;
    }

    private static void RecordFlownDestruction(Vehicle vehicle, VehicleDestructionEvent destructionEvent)
    {
        if (ReferenceEquals(vehicle, _flown))
            _flownDestroyedFor = $"{destructionEvent.Cause}, peak {destructionEvent.PeakGLoad:F2} g, "
                               + $"peak q {destructionEvent.PeakDynamicPressure:F0} Pa, structural limit {vehicle.FlightComputer.MaxGLoad:F2} g";
    }

    private static string? _flownDestroyedFor;

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        if (home is not Celestial body)
        {
            t.Skip("the home body is not a celestial with terrain.");
            return;
        }
        IReadOnlyList<string> saves = TestSupport.ResolveVehicleSaves(Saves);
        if (saves.Count == 0)
        {
            t.Skip($"none of '{string.Join("', '", Saves)}' is in the game's Vehicles folder.");
            return;
        }
        if (VehicleAutopilotState.Snapshot().Length != 0)
        {
            t.Skip("another craft holds guidance state.");
            return;
        }

        Vehicle? previousFocus = Program.ControlledVehicle;
        VehicleAutopilotState previousAmbient = AmbientState();
        bool previousModActive = GuidanceWindow.ModActive;
        bool previousEnabled = SharedVehicleHooks.GuidanceEnabled;
        bool previousDropSpent = StagingConfig.DropSpentStages;
        HashSet<string> preexisting = TestSupport.CollectVehicleIds(t.System);
        SimDriver driver = t.Session.CreateDriver();
        using AutoStageTestPatches.Scope staging = AutoStageTestPatches.Apply();
        Harmony harmony = new("com.maxi.afc.harnesstests.guidance.convex-ascent");
        try
        {
            VehicleCommandSink.ApplyPatches(harmony);
            GuidanceFeature.ApplyDriverPatches(harmony);
            SharedVehicleHooks.GuidanceEnabled = true;
            GuidanceWindow.SetModActive(true);
            // Refresh the body's frame before building the launch state.
            driver.StepOrbits = true;
            StepToEpoch(t, driver);
            driver.Step(0.02, 2);

            // The orbit spawn needs the attitude and spin of a surface launch at the same epoch.
            UniverseTime spawnTime = Universe.GetElapsedTime();
            double lat = SiteLatDeg * Math.PI / 180.0, lon = SiteLonDeg * Math.PI / 180.0;
            var dirCcf = new double3(Math.Cos(lat) * Math.Cos(lon), Math.Cos(lat) * Math.Sin(lon), Math.Sin(lat));
            double terrain = body.GetTerrainHeightFromDirCcf(dirCcf);
            if (!double.IsFinite(terrain) || terrain < 0.0)
                terrain = 0.0;
            double3 dirCci = double3.Normalize(dirCcf.Transform(body.GetCcf2Cci(spawnTime)));
            double3 r = dirCci * (home.MeanRadius + terrain + PadHeightM);
            double3 spin = home.GetAngularVelocityCci();
            double3 v = double3.Cross(spin, r) + SpawnClimbMs * dirCci;
            Orbit pad = Orbit.CreateFromStateCci(home, spawnTime, r, v, VehicleSpawner.OrbitLineColor);
            doubleQuat cci2Cce = home.GetCci2Cce();
            double3 south = double3.Cross(double3.Cross(double3.UnitZ, dirCci), dirCci).Normalized();
            doubleQuat body2Cce = Vehicle.ComputeBody2Cce(dirCci.Transform(cci2Cce), south.Transform(cci2Cce));
            var spawn = new SpawnOptions
            {
                Body2Cce = body2Cce,
                BodyRates = spin.Transform(cci2Cce).Transform(body2Cce.Inverse()),
            };

            Vehicle vehicle;
            try
            {
                vehicle = VehicleSpawner.SpawnFromSave(saves[0], t.System, home, "HarnessConvexAscent", pad, spawn);
            }
            catch (InvalidOperationException e)
            {
                t.Fail("spawn", e.Message);
                return;
            }
            t.Info($"'{saves[0]}' spawned {terrain + PadHeightM:F0} m above the mean radius at lat {SiteLatDeg:F1}, lon {SiteLonDeg:F1} "
                 + $"(terrain {terrain:F0} m), {vehicle.TotalMass / 1000.0:F1} t, id '{vehicle.Id}', hash {vehicle.Hash.Code}");
            t.CheckAbs("the launch vehicle starts upright", AngleDeg(dirCci, KsaFrameBridge.BodyNoseCci(vehicle)), 0.0, 0.001);

            Program.ControlledVehicle = vehicle;
            PhysicsBubble._forceOffRails = true;
            StagingConfig.EngineDelays.Clear();
            StagingConfig.DecouplerDelays.Clear();
            StagingConfig.DropSpentStages = true;
            driver.Step(0.05, 6);

            _flown = vehicle;
            _flownDisposedBy = null;
            _flownDestroyedFor = null;
            harmony.Patch(AccessTools.Method(typeof(Vehicle), nameof(Vehicle.Dispose), new[] { typeof(bool) }),
                prefix: new HarmonyMethod(typeof(ConvexAscentFlightTest), nameof(RecordFlownDispose)));
            harmony.Patch(AccessTools.Method(typeof(Universe), nameof(Universe.DestroyVehicleFromEvent)),
                prefix: new HarmonyMethod(typeof(ConvexAscentFlightTest), nameof(RecordFlownDestruction)));
            Fly(t, vehicle, home, driver, preexisting);
        }
        finally
        {
            harmony.UnpatchAll(harmony.Id);
            _flown = null;
            GuidanceFeature.DisableDriver();
            SharedVehicleHooks.GuidanceEnabled = previousEnabled;
            GuidanceWindow.SetModActive(previousModActive);
            StagingConfig.DropSpentStages = previousDropSpent;
            AmbientState() = previousAmbient;
            AutoStageFlightSupport.CleanupAfterFlight(t.System, preexisting);
            Program.ControlledVehicle = previousFocus;
        }
    }

    // The plan depends on the launch epoch, which is wherever the tests run before this one left the clock. AFC_CONVEX_ASCENT_EPOCH_S, sim seconds, starts the flight at a given epoch instead, so a plan seen in a full run can be flown again on its own.
    private static void StepToEpoch(TestContext t, SimDriver driver)
    {
        if (!double.TryParse(Environment.GetEnvironmentVariable("AFC_CONVEX_ASCENT_EPOCH_S"), System.Globalization.NumberStyles.Float,
                System.Globalization.CultureInfo.InvariantCulture, out double epoch))
            return;
        double from = Universe.GetElapsedSeconds();
        if (!(epoch - from > 1e-6))
        {
            t.Info(FormattableString.Invariant($"epoch {epoch:F3} s asked by AFC_CONVEX_ASCENT_EPOCH_S is not ahead of the clock at {from:F3} s; flying from the clock"));
            return;
        }
        while (epoch - Universe.GetElapsedSeconds() > 1e-6)
            driver.Step(Math.Min(1.0, epoch - Universe.GetElapsedSeconds()));
        t.Info(FormattableString.Invariant($"epoch moved from {from:F3} s to {Universe.GetElapsedSeconds():F6} s (AFC_CONVEX_ASCENT_EPOCH_S)"));
    }

    private void Fly(TestContext t, Vehicle vehicle, IParentBody home, SimDriver driver, HashSet<string> preexisting)
    {
        VehicleAutopilotState state = VehicleAutopilotState.For(vehicle);
        double3 r0 = vehicle.Orbit.StateVectors.PositionCci;
        state.PeKm = TargetAltKm;
        state.ApKm = TargetAltKm;
        state.IncDeg = TargetIncDeg;
        state.LanDeg = (double)LanOverhead.Invoke(null, new object[] { r0, TargetIncDeg, home })!;
        state.LanSeeded = true;
        state.ArgPeFixed = false;
        state.Engage = true;
        state.AutoStage = true;
        // The g-limit holds the plan's throttle and UPFG's closed loop alike: a stage that ends at ten g against a quarter-second step would otherwise cut off tens of m/s off.
        state.GLimitEnabled = true;
        state.GLimitG = GLimitG;
        state.ReserveArmed = false;
        state.TargetId = "";
        state.FlyConvexAscent = true;
        state.ConvexHandoverAltKm = HandoverAltKm;
        state.ConvexThrottleMinPct = ThrottleFloorPct;
        AmbientState() = state;

        // Calculate, the way the button asks: the sim step sweeps the aero on its own threads, then builds the problem and
        // starts the worker. The sim is not stepped while it solves, so the vehicle is still on its pad when the plan comes back.
        AscentPlanJob? job = AscentPlanRequests.Start(driver, state);
        if (!t.Check("Calculate starts a solve", job != null, $"status '{state.AscentPlanStatus}'"))
            return;
        var clock = System.Diagnostics.Stopwatch.StartNew();
        while (!job!.IsDone && clock.Elapsed.TotalSeconds < PlanTimeoutS)
            Thread.Sleep(50);
        if (!t.Check($"the solve finishes within {PlanTimeoutS:F0} s", job.IsDone, job.Progress))
        {
            job.Cancel();
            return;
        }
        driver.Step(0.02);
        AscentPlan? plan = state.AscentPlan;
        bool keptThrottledPlan = false;
        foreach (string note in job.Notes)
        {
            t.Info("attempt: " + note);
            keptThrottledPlan |= note.Contains(ThrottledPlanKeptNote, StringComparison.Ordinal);
        }
        if (!t.Check("the plan converged", plan?.Usable == true, $"status '{state.AscentPlanStatus}'"))
        {
            if (plan?.Solution != null)
                foreach (AscentIteration it in plan.Solution.Trace.TakeLast(8))
                    t.Info($"  iter {it.Index}: {it.Status} rho {it.Rho:F2} tr {it.TrustRegion:F3} pred {it.Predicted:E1} "
                         + $"defect {it.DefectNorm:E1} path {it.PathViolation:E1} term {it.TerminalViolation:E1}");
            return;
        }
        AscentSolution sol = plan!.Solution;
        if (RequiresSolids)
            CheckStageBoundary(t, sol, home);
        for (int i = 0; i < plan.StageLines.Count; i++)
            t.Info($"stage {i + 1}: {plan.StageLines[i]}");
        foreach (string note in plan.StageNotes)
            t.Info("stages: " + note);
        if (RequiresSolids && plan.SolidStages == 0)
        {
            t.Skip("the save burns no solids in the stages planned.");
            return;
        }
        // The panel's 140 kPa is four times the script's Saturn V 35 kPa; a stack that still cannot climb under it at full throttle is retried at a limit it can hold.
        t.Info($"max q planned to {plan.QMaxKpa:F0} kPa (asked {plan.QMaxRequestedKpa:F0}{(plan.QRelaxed ? ", out of reach" : "")}), "
             + $"throttle floor {plan.ThrottleMinPct:F0} %, lowest planned throttle {100.0 * plan.Profile.MinThrottle:F0} %");
        bool throttled = ThrottleFloorPct < 99.0;
        if (throttled)
            t.Check($"the plan throttles below {ThrottledBelow:P0} somewhere", plan.Profile.MinThrottle < ThrottledBelow,
                $"lowest {plan.Profile.MinThrottle:P0}");
        t.Info($"plan: {sol.Message} in {sol.Iterations} iterations ({sol.Accepted} accepted), {plan.WallSeconds:F1} s wall, seed {sol.SeedSeconds:F1} s, kick {sol.KickDeg:F3} deg; "
             + $"{plan.StagesPlanned} of {plan.StagesAvailable} stages, burns {string.Join("/", sol.BurnTime.Select(b => b.ToString("F1")))} s, "
             + $"{sol.FinalMass / 1000.0:F2} t to orbit, max q {sol.DynamicPressure.Max() / 1000.0:F1} kPa, max q-alpha {sol.QAlpha.Max():F0} Pa rad, "
             + $"insertion miss {sol.TerminalResidual[0]:F0} m / {sol.TerminalResidual[1]:F2} m/s");
        ConvexAscentProfile profile = plan.Profile;
        for (int k = 0; k < profile.Count; k += Math.Max(1, profile.Count / 12))
            t.Info($"  profile: {profile.Speed[k],7:F0} m/s  pitch {profile.PitchRad[k] * 180.0 / Math.PI,5:F1} deg  "
                 + $"alt {profile.Altitude[k] / 1000.0,6:F1} km  t {profile.Time[k],5:F0} s");

        // Lit the way the other flight tests light it, then EXECUTE.
        if (!AutoStageFlightSupport.Arm(t, vehicle))
            return;
        vehicle.Parts.SequenceList.ActivateNextSequence(vehicle);
        driver.Step(1.0);
        StartGuidance.Invoke(null, new object[] { vehicle, vehicle.Orbit, home });
        if (!t.Check("EXECUTE flies the convex profile", state.Running && state.Phase == GuidanceWindow.AscentPhase.Profile,
                $"running {state.Running}, phase {state.Phase}, status '{state.Status}'"))
            return;
        // THE PLAN'S RISE THROUGH THE PAD CLEARANCE: pinned straight up to it, so the command the pad hold lets go of is already where the plan is.
        if (double.IsFinite(state.LiftoffRadius))
        {
            (double below, double atClear, double clearHeight, int pinned) = PlanRise(sol, home.GetAngularVelocity(), state.PadClearM);
            // Where the plan's own turn starts: its last pinned node (AscentSolution.PadClearanceNode), at the clearance on the re-spaced mesh rather than up to a node interval past it.
            double turnHeight = sol.PadClearanceNode > 0
                ? new double3(sol.Position[3 * sol.PadClearanceNode], sol.Position[3 * sol.PadClearanceNode + 1], sol.Position[3 * sol.PadClearanceNode + 2]).Length() - new double3(sol.Position[0], sol.Position[1], sol.Position[2]).Length()
                : double.NaN;
            t.Info(FormattableString.Invariant($"PLAN RISE: pad clearance {state.PadClearM:F1} m, roll start {state.RollStartM:F1} m; the plan {below:F3} deg off vertical at most below the clearance, {atClear:F3} deg at its first node above it ({clearHeight:F0} m), {pinned} nodes straight up; pinned to node {sol.PadClearanceNode} at {turnHeight:F1} m, T+{(sol.PadClearanceNode > 0 ? sol.Time[sol.PadClearanceNode] : double.NaN):F2} s"));
            t.Check("the plan is straight up below the pad clearance", below <= PlanBelowClearanceTolDeg,
                FormattableString.Invariant($"{below:F3} deg at most, {pinned} nodes straight up to {clearHeight:F0} m"));
        }

        double time = 1.0, nextSample = 0.0;
        double handoverAltKm = double.NaN, handoverTime = double.NaN, handoverSpeed = double.NaN;
        double worstDevKm = 0.0, worstDevSpeed = double.NaN;
        bool upfgConverged = false, blended = false;
        double lowestCommand = 1.0, lowestPlanned = 1.0, blendRate = 0.0, blendRateTime = double.NaN;
        double handoverApartDeg = double.NaN, blendApartDeg = 0.0;
        double terminalTime = double.NaN, skippedUpfgRate = 0.0;
        int skippedUpfgSteps = 0;
        double3 lastSteer = default;
        double3 lastCommand = state.CommandDir;
        int lastStage = state.ConvexStage;
        int lastActivations = StagingDetector.ActivationsOf(vehicle);
        int firstPlannedSplit = 0;
        if (RequiresSolids)
            for (int k = 1; k < sol.Nodes; k++)
                if (sol.NodeStage[k] != sol.NodeStage[k - 1] && sol.Mass[k - 1] - sol.Mass[k] > 1.0)
                {
                    firstPlannedSplit = k;
                    break;
                }
        double firstSplitBurnTime = double.NaN;
        double worstStagingAltKm = double.NaN;
        double3 lastSampleR = double3.Zero;
        bool frozenReported = false, cutoffLogged = false;
        bool pitchOverObserved = false;
        // The roll program: when it starts and ends, and how far the roll is off its reference, logged each second through the first minute and at worst after.
        double rollStart = double.NaN, rollEnd = double.NaN, rollEndErr = double.NaN, nextRollLog = 0.0, worstHeldRoll = 0.0, worstHeldRollTime = double.NaN;
        double peakRollRate = 0.0, rollStartAbove = double.NaN;
        double3 lastR = vehicle.Orbit.StateVectors.PositionCci, lastV = vehicle.Orbit.StateVectors.VelocityCci;
        double nextThrustLog = 0.0;
        // The first planned stage boundary that drops nothing (an engine set burning out): when the profile entered it, the plan time it starts at, and how far the plan time ran ahead of the flight's clock EngineChangeWatchS later.
        double engineChangeEntry = double.NaN, engineChangeStart = double.NaN, engineChangeLead = double.NaN;
        PitchOverWatch watch = new(vehicle, home);
        // The solves before the hand-over are only known to be before it once it happens, so they wait here and are logged then.
        var solvesBeforeHandover = new Queue<(double Time, string Line)>();
        double lastSolveTime = state.LastSolveTime;
        while (time < MaxFlightSeconds && state.Running)
        {
            // Fine steps through the terminal count: the cutoff lands on a step, and at four g a quarter second is 10 m/s, which is 35 km of apoapsis.
            double dt = state.Phase == GuidanceWindow.AscentPhase.Terminal ? TerminalStepDt : time < PitchOverWatchS ? PitchOverStepDt : StepDt;
            driver.Step(dt);
            time += dt;
            // A spent stage falls back to the ground minutes later, and the game's ground-impact effect throws in the headless runtime. The flight under test does not need them, so they go as soon as they separate.
            int activations = StagingDetector.ActivationsOf(vehicle);
            if (activations != lastActivations)
            {
                t.Info($"AutoStage staged ({activations - lastActivations}) at t={time:F2} s, {vehicle.TotalMass / 1000.0:F2} t, "
                     + $"phase {StagingDetector.StateOf(vehicle).State}, guidance {state.Phase}, "
                     + $"active sequence {vehicle.Parts.SequenceList.ActiveSequence} of {vehicle.Parts.SequenceList.Sequences.Length}, "
                     + $"{vehicle.Parts.Count} parts, delays {StagingConfig.EngineDelays.Count}/{StagingConfig.DecouplerDelays.Count}");
                lastActivations = activations;
            }
            if (DespawnJettisoned(t.System, preexisting, vehicle)
                && double.IsNaN(firstSplitBurnTime) && double.IsFinite(state.ConvexSolidIgnitionTime))
                firstSplitBurnTime = Universe.GetElapsedSeconds() - state.ConvexSolidIgnitionTime;
            double3 r = vehicle.Orbit.StateVectors.PositionCci;
            double3 v = vehicle.Orbit.StateVectors.VelocityCci;
            double altKm = (r.Length() - home.MeanRadius) / 1000.0;
            double air = (v - double3.Cross(new double3(0, 0, home.GetAngularVelocity()), r)).Length();
            upfgConverged |= state.Upfg.Converged;
            if (time <= PitchOverWatchS)
                watch.Step(t, vehicle, state, r, time, dt);
            {
                double rollErr = RollErrorDeg(vehicle, state);
                if (double.IsNaN(rollStart) && double.IsFinite(state.RollProgramStart))
                {
                    rollStart = time;
                    rollStartAbove = double.IsFinite(state.LiftoffRadius) ? r.Length() - state.LiftoffRadius : double.NaN;
                }
                if (double.IsNaN(rollEnd) && state.RollProgramDone)
                {
                    rollEnd = time;
                    rollEndErr = rollErr;
                }
                double rollRate = Math.Abs(vehicle.BodyRates.X) * 180.0 / Math.PI;
                peakRollRate = Math.Max(peakRollRate, double.IsFinite(rollRate) ? rollRate : 0.0);
                if (double.IsFinite(rollEnd) && time > rollEnd + 5.0 && double.IsNaN(handoverTime) && rollErr > worstHeldRoll)
                {
                    worstHeldRoll = rollErr;
                    worstHeldRollTime = time;
                }
                if (time >= nextRollLog && time <= 60.0)
                {
                    nextRollLog += 1.0;
                    t.Info(FormattableString.Invariant($"roll t={time,5:F1}s alt {(r.Length() - home.MeanRadius):F0} m  off roll {rollErr,6:F1} deg  roll rate {rollRate,5:F2} deg/s  cmd tilt {AngleDeg(r, state.CommandDir),5:F2} deg  program {(state.RollProgramDone ? "done" : double.IsFinite(state.RollProgramStart) ? "holding" : "not begun")}"));
                }
            }
            if (RequiresSolids && !pitchOverObserved && state.Phase == GuidanceWindow.AscentPhase.Profile
                && AngleDeg(r, state.CommandDir) > 1.0)
            {
                pitchOverObserved = true;
                // The roll program no longer holds the pitch (GuidanceWindow.WatchRollProgram): the pitch-over comes once the pad is cleared, with the roll begun.
                t.Check("the solid burn advances through the pad hold, and the roll has begun at the pitch-over",
                    plan.PlansPadRoll && double.IsFinite(state.RollProgramStart)
                    && state.ConvexPlanTime > 0.0 && vehicle.TotalMass < plan.Mass0,
                    $"pitch-over at t={time:F2} s, plan t={state.ConvexPlanTime:F2} s, "
                    + $"{(plan.Mass0 - vehicle.TotalMass) / 1000.0:F2} t burned");
            }

            // How fast the command turns through the hand-over blend.
            // UPFG's steering law where the command reads it this step (see Ascent.UpdatePhase), and how far it turned since the last one.
            double3 steerNow = state.Upfg.SteeringAt(Math.Clamp(Universe.GetElapsedSeconds() - state.LastSolveTime, 0.0, 1.0), out _);
            double steerRate = lastSteer.Length() > 0.5 && steerNow.Length() > 0.5 ? AngleDeg(lastSteer, steerNow) / dt : 0.0;
            lastSteer = steerNow;
            if (double.IsFinite(handoverTime) && time - handoverTime <= BlendWatchS && steerRate > BlendRateLimitDegS)
            {
                skippedUpfgSteps++;
                skippedUpfgRate = Math.Max(skippedUpfgRate, steerRate);
            }
            else if (double.IsFinite(handoverTime) && time - handoverTime <= BlendWatchS
                && lastCommand.Length() > 0.5 && state.CommandDir.Length() > 0.5)
            {
                double turn = Math.Acos(Math.Clamp(double3.Dot(double3.Normalize(lastCommand), double3.Normalize(state.CommandDir)), -1.0, 1.0));
                double rate = turn * 180.0 / Math.PI / dt;
                if (rate > blendRate)
                {
                    blendRate = rate;
                    blendRateTime = time;
                }
                // Each fast step of the blend, split into pitch and heading, so a peak can be told apart from the blend's own turn.
                if (LogsUpfgSolvesAroundHandover && rate > 1.5)
                {
                    double3 upNow = double3.Normalize(r);
                    t.Info($"blend step t={time:F2}s {rate:F2} deg/s: pitch {PitchDeg(upNow, lastCommand):F2} -> {PitchDeg(upNow, state.CommandDir):F2}, "
                         + $"heading {HeadingDeg(upNow, lastCommand):F2} -> {HeadingDeg(upNow, state.CommandDir):F2}, steer pitch {PitchDeg(upNow, state.Upfg.Steering):F2}, "
                         + $"plan stage {state.ConvexStage + 1} t {state.ConvexPlanTime:F2} s, mass {vehicle.TotalMass / 1000.0:F2} t, status '{state.Status}'");
                }
            }
            lastCommand = state.CommandDir;

            // The thrust the vehicle actually delivers over the last 20 s of the burn, from its change of velocity less point-mass gravity, against the command: an attitude or thrust-axis error the terminal phase cannot steer out shows here.
            if (LogsUpfgSolvesAroundHandover && state.Running && !state.CutoffDone && time >= nextThrustLog
                && (state.Phase == GuidanceWindow.AscentPhase.Terminal || (state.Phase == GuidanceWindow.AscentPhase.ClosedLoop && state.Upfg.Tgo < 20.0)))
            {
                nextThrustLog = time + 1.0;
                double3 mid = 0.5 * (r + lastR);
                double3 accel = (v - lastV) * (1.0 / dt) + mid * (home.Mu / Math.Pow(mid.Length(), 3));
                double3 upMid = double3.Normalize(mid);
                t.Info($"thrust t={time:F2}s {state.Phase}: delivered pitch {PitchDeg(upMid, accel):F2} heading {HeadingDeg(upMid, accel):F2} at {accel.Length() / 9.80665:F2} g, "
                     + $"command pitch {PitchDeg(upMid, state.CommandDir):F2} heading {HeadingDeg(upMid, state.CommandDir):F2}, "
                     + $"steer pitch {PitchDeg(upMid, state.Upfg.Steering):F2}, off command {AngleDeg(accel, state.CommandDir):F2} deg, tgo {state.Upfg.Tgo:F2} s");
            }
            lastR = r;
            lastV = v;

            // The cutoff: when the terminal phase latched the steering law and what the burn left, against the circular speed at the radius reached.
            if (LogsUpfgSolvesAroundHandover && state.Phase == GuidanceWindow.AscentPhase.Terminal && double.IsNaN(terminalTime))
            {
                terminalTime = time;
                t.Info($"terminal at t={time:F2} s: tgo {state.Upfg.Tgo:F2} s, "
                     + $"pitch at the latch {PitchDeg(double3.Normalize(r), state.FrozenDir):F2}, alt {altKm:F2} km, mass {vehicle.TotalMass / 1000.0:F2} t");
            }
            if (LogsUpfgSolvesAroundHandover && double.IsFinite(terminalTime) && (state.CutoffDone || !state.Running) && !cutoffLogged)
            {
                cutoffLogged = true;
                double3 upNow = double3.Normalize(r);
                double radial = double3.Dot(v, upNow);
                double horizontal = (v - radial * upNow).Length();
                double circular = Math.Sqrt(home.Mu / r.Length());
                t.Info($"cut off by t={time:F2} s: alt {altKm:F3} km, radial {radial:F2} m/s, horizontal {horizontal:F2} m/s against circular {circular:F2} m/s, "
                     + $"thrust accel {KsaEnginePerf.ActiveThrustCapability(vehicle, 0.0) / vehicle.TotalMass / 9.80665:F2} g at full, mass {vehicle.TotalMass / 1000.0:F2} t");
            }

            // The profile still supplies steering during the hand-over blend.
            if ((state.Phase == GuidanceWindow.AscentPhase.Profile || double.IsFinite(state.ConvexBlendStart))
                && state.ConvexStage != lastStage)
            {
                lastStage = state.ConvexStage;
                int first = Array.IndexOf(sol.NodeStage, lastStage);
                if (first > 0)
                {
                    var pr = new double3(sol.Position[first * 3], sol.Position[first * 3 + 1], sol.Position[first * 3 + 2]);
                    var pv = new double3(sol.Velocity[first * 3], sol.Velocity[first * 3 + 1], sol.Velocity[first * 3 + 2]);
                    double planAlt = (pr.Length() - home.MeanRadius) / 1000.0;
                    double planAir = (pv - double3.Cross(new double3(0, 0, home.GetAngularVelocity()), pr)).Length();
                    if (double.IsNaN(worstStagingAltKm) || Math.Abs(altKm - planAlt) > Math.Abs(worstStagingAltKm))
                        worstStagingAltKm = altKm - planAlt;
                    double fullKn = KsaEnginePerf.UncappedAtPressure(vehicle, KsaEnginePerf.AmbientPressureAt(home, altKm * 1000.0)).thrust / 1000.0;
                    t.Info($"into plan stage {lastStage + 1} at t={time:F2} s, {altKm:F1} km, air {air:F0} m/s, {vehicle.TotalMass / 1000.0:F1} t, full thrust {fullKn:F0} kN; "
                         + $"the plan at t={sol.Time[first]:F1} s, {planAlt:F1} km, {planAir:F0} m/s, {sol.Mass[first] / 1000.0:F1} t, "
                         + $"full thrust {(sol.FullThrust.Length > first ? sol.FullThrust[first - 1] / 1000.0 : double.NaN):F0} -> {(sol.FullThrust.Length > first ? sol.FullThrust[first] / 1000.0 : double.NaN):F0} kN");
                    if (double.IsNaN(engineChangeEntry) && sol.Mass[first - 1] - sol.Mass[first] <= 1.0)
                    {
                        engineChangeEntry = time;
                        engineChangeStart = sol.Time[first];
                    }
                }
            }

            if (double.IsFinite(engineChangeEntry) && double.IsNaN(engineChangeLead) && time >= engineChangeEntry + EngineChangeWatchS
                && state.Phase == GuidanceWindow.AscentPhase.Profile)
                engineChangeLead = state.ConvexPlanTime - engineChangeStart - (time - engineChangeEntry);

            if (state.Phase == GuidanceWindow.AscentPhase.Profile)
            {
                lowestCommand = Math.Min(lowestCommand, (float)ConvexThrottle.Invoke(null, new object[] { vehicle, home })!);
                lowestPlanned = Math.Min(lowestPlanned, profile.Throttle(state.ConvexPlanTime, state.ConvexStage));
                double planKm = profile.AltitudeAt(state.ConvexPlanTime) / 1000.0;
                if (Math.Abs(altKm - planKm) > Math.Abs(worstDevKm))
                {
                    worstDevKm = altKm - planKm;
                    worstDevSpeed = air;
                }
            }
            else if (double.IsNaN(handoverAltKm))
            {
                handoverAltKm = altKm;
                handoverTime = time;
                handoverSpeed = air;
                blended = double.IsFinite(state.ConvexBlendStart);
                foreach ((double _, string line) in solvesBeforeHandover)
                    t.Info(line);
                solvesBeforeHandover.Clear();
                t.Info($"hand-over to {state.Phase} at t={time:F1} s, {altKm:F1} km, air speed {air:F0} m/s, plan time {state.ConvexPlanTime:F1} s "
                     + $"(plan there {profile.AltitudeAt(state.ConvexPlanTime) / 1000.0:F1} km, {profile.SpeedAt(state.ConvexPlanTime):F0} m/s)");
            }

            // How far apart the two ends of the blend are, from the hand-over to the end of the blend.
            if (double.IsFinite(handoverTime) && time - handoverTime <= ConvexBlendSeconds)
            {
                double apart = AngleDeg(profile.Direction(r, state.ConvexPlanTime, state.ConvexStage), steerNow);
                if (double.IsNaN(handoverApartDeg))
                    handoverApartDeg = apart;
                if (apart > blendApartDeg)
                    blendApartDeg = apart;
            }

            // UPFG's own view of the vehicle at each solve through the hand-over: the stage model it plans on (thrust and burn time per stage), the steering it gives and the command flown, against the live thrust.
            if (LogsUpfgSolvesAroundHandover && state.LastSolveTime != lastSolveTime)
            {
                lastSolveTime = state.LastSolveTime;
                bool afterHandover = double.IsFinite(handoverTime);
                if (!afterHandover || time - handoverTime <= BlendWatchS)
                {
                    double3 up = double3.Normalize(r);
                    profile.Attitude(state.ConvexPlanTime, state.ConvexStage, out double planPitchRad, out _);
                    double liveThrustKn = KsaEnginePerf.ActiveThrustCapability(vehicle, KsaEnginePerf.AmbientPressureAt(home, altKm * 1000.0)) / 1000.0;
                    string line = $"UPFG solve t={time:F2}s {state.Phase} tgo {state.Upfg.Tgo:F1} s vgo {state.Upfg.VgoMag:F0} m/s converged {state.Upfg.Converged}  "
                                + $"steer pitch {PitchDeg(up, state.Upfg.Steering):F1} cmd pitch {PitchDeg(up, state.CommandDir):F1} plan pitch {planPitchRad * 180.0 / Math.PI:F1}  "
                                + $"alt {altKm:F1} km mass {vehicle.TotalMass / 1000.0:F2} t live thrust {liveThrustKn:F0} kN  model {GuidanceLog.DescribeStages(state.UpfgVehicle)}";
                    if (afterHandover)
                        t.Info(line);
                    else
                    {
                        solvesBeforeHandover.Enqueue((time, line));
                        while (time - solvesBeforeHandover.Peek().Time > UpfgSolveLogLeadS)
                            solvesBeforeHandover.Dequeue();
                    }
                }
            }

            if (time >= nextSample)
            {
                nextSample += SampleIntervalS;
                // A vessel that no longer moves between two samples is not simulated any more, which the asserts below only show as a missed cutoff.
                if (!frozenReported && r == lastSampleR)
                {
                    frozenReported = true;
                    bool inFrame = false;
                    foreach (Vehicle framed in Program.VehiclesInFrame)
                        inFrame |= ReferenceEquals(framed, vehicle);
                    t.Info($"the vessel has not moved since the last sample at t={time:F1} s: phase {state.Phase}, "
                         + $"autostage {StagingDetector.StateOf(vehicle).State}, burn mode {vehicle.FlightComputer.BurnMode}, "
                         + $"situation {vehicle.Situation}, controlled {ReferenceEquals(Program.ControlledVehicle, vehicle)}, "
                         + $"disposed {vehicle.IsDisposed}, in frame {inFrame}, mass {vehicle.TotalMass / 1000.0:F1} t");
                    if (_flownDestroyedFor != null)
                        t.Info($"the game destroyed the vessel: {_flownDestroyedFor}");
                    if (_flownDisposedBy != null)
                        t.Info($"the vessel was disposed by:{Environment.NewLine}{_flownDisposedBy}");
                }
                lastSampleR = r;
                double3 up = double3.Normalize(r);
                // The release at the cutoff clears the command, and double3.Normalize throws on a zero vector.
                double pitch = PitchDeg(up, state.CommandDir);
                profile.Attitude(state.ConvexPlanTime, state.ConvexStage, out double planPitch, out _);
                // Full thrust against the plan's at the same point, so a model that over- or under-states the engines shows up here rather than only as drift.
                double pressure = KsaEnginePerf.AmbientPressureAt(home, altKm * 1000.0);
                double thrustKn = KsaEnginePerf.ActiveThrustCapability(vehicle, pressure) / 1000.0;
                double planThrustKn = PlanThrustAt(sol, profile, state.ConvexPlanTime) / 1000.0;
                t.Info($"t={time,6:F1}s {state.Phase,-10} alt {altKm,6:F1} km  air {air,6:F0} m/s  plan stage {state.ConvexStage + 1} t {state.ConvexPlanTime,6:F1} s alt {profile.AltitudeAt(state.ConvexPlanTime) / 1000.0,6:F1} km {profile.SpeedAt(state.ConvexPlanTime),6:F0} m/s  "
                     + $"cmd pitch {pitch,5:F1} (plan {planPitch * 180.0 / Math.PI,5:F1})  plan throttle {100.0 * profile.Throttle(state.ConvexPlanTime, state.ConvexStage),3:F0} %  "
                     + $"thrust {thrustKn,6:F0} kN (plan {planThrustKn,6:F0})  tgo {state.Upfg.Tgo,6:F1}s  mass {vehicle.TotalMass / 1000.0,7:F1} t  '{state.Status}'"
                     + AttitudeText(vehicle, home, r, state, sol, state.ConvexPlanTime));
            }
        }

        t.Check($"the profile hands over above {HandoverAltKm:F0} km",
            double.IsFinite(handoverAltKm) && handoverAltKm >= HandoverAltKm - 0.5,
            $"at {handoverAltKm:F1} km, t={handoverTime:F1} s, {handoverSpeed:F0} m/s");
        if (ChecksClimbTracking)
            t.CheckAbs("the profile climbs as planned, km off the plan's altitude where the flight is on the plan",
                worstDevKm, 0.0, ProfileAltitudeTolKm);
        else
            t.Info($"climb tracking not checked here (#81): {worstDevKm:F2} km off the plan's altitude at worst, against {ProfileAltitudeTolKm:F0} km elsewhere");
        // Not on the solids stack, whose boosters burn on through its engine change and gain speed fast, so a lead there is the speed index doing its job.
        if (!RequiresSolids && double.IsNaN(engineChangeLead))
            t.Info("the profile met no engine change with nothing dropped, or handed over within 2 s of it: its clock there is not checked");
        if (double.IsFinite(engineChangeLead) && !RequiresSolids)
            t.Check("the profile crosses an engine change on the plan's clock", engineChangeLead <= EngineChangeLeadTolS,
                FormattableString.Invariant($"plan time {engineChangeLead:F2} s ahead of the flight {EngineChangeWatchS:F0} s after it entered plan stage at t={engineChangeEntry:F2} s, allowed {EngineChangeLeadTolS:F1} s"));
        if (!double.IsNaN(StagingAltitudeTolKm))
        {
            if (double.IsNaN(worstStagingAltKm))
                t.Fail("staging altitude", "the vehicle did not reach a planned staging while following the profile.");
            else
                t.CheckAbs("each staging lands where the plan stages, km off the plan's altitude", worstStagingAltKm, 0.0, StagingAltitudeTolKm);
        }
        if (RequiresSolids && !pitchOverObserved)
            t.Fail("pitch-over", "the vehicle did not pitch over while following the profile.");
        if (RequiresSolids && t.Check("the first planned jettison creates a separate vehicle",
            firstPlannedSplit > 0 && double.IsFinite(firstSplitBurnTime)))
        {
            // AutoStage queues the split, and the harness drains the command and observes the new vehicle in sim steps.
            t.CheckAbs("the first physical split follows the planned solid burn clock, s",
                firstSplitBurnTime, sol.Time[firstPlannedSplit], 2 * StepDt);
        }
        t.Info($"worst altitude deviation {worstDevKm:F2} km at {worstDevSpeed:F0} m/s air speed; worst at a staging {worstStagingAltKm:F2} km");
        watch.Report(t);
        t.Info(FormattableString.Invariant($"ROLL PROGRAM: began t={rollStart:F1} s, {rollStartAbove:F1} m above lift-off (roll start {state.RollStartM:F1} m, pad clearance {state.PadClearM:F1} m), ended t={rollEnd:F1} s ({rollEnd - rollStart:F1} s) {rollEndErr:F1} deg off; peak roll rate {peakRollRate:F2} deg/s; worst off the roll from 5 s after to the hand-over {worstHeldRoll:F1} deg at t={worstHeldRollTime:F1} s"));
        // The forced roll starts at one vehicle height (GuidanceWindow.RollStartHeights), a quarter of a height under the pitch-over, with the same allowance for the step it is seen on as the pitch-over's start.
        if (state.ForceRoll && double.IsFinite(state.LiftoffRadius))
            t.Check("the roll starts at one vehicle height",
                rollStartAbove >= state.RollStartM - 1.0 && rollStartAbove <= (1.0 + ReleaseLateShare) * state.RollStartM + ReleaseLateM
                && rollStartAbove < state.PadClearM,
                FormattableString.Invariant($"roll began {rollStartAbove:F1} m above lift-off, roll start {state.RollStartM:F1} m, pitch-over {state.PadClearM:F1} m"));
        t.Check("the hand-over blends onto UPFG's steering", blended);
        t.Info($"the plan's attitude and UPFG's steering are {handoverApartDeg:F1} deg apart at the hand-over and {blendApartDeg:F1} deg at most through the blend"
             + (keptThrottledPlan ? "; the planner kept a plan that throttles a stage UPFG flies at full thrust" : ""));
        t.Check($"the command turns under {BlendRateLimitDegS:F1} deg/s through the blend", blendRate <= BlendRateLimitDegS,
            $"peak {blendRate:F2} deg/s at t={blendRateTime:F2} s in the {BlendWatchS:F0} s after the hand-over"
            + (skippedUpfgSteps > 0 ? $", not counting {skippedUpfgSteps} step(s) where UPFG's own steering turned at up to {skippedUpfgRate:F2} deg/s" : ""));
        if (throttled && lowestPlanned < FullThrottlePlan)
            t.Check($"the profile throttles the engines as the plan does, within {ThrottleFollowTol:P0}",
                lowestCommand < FullThrottlePlan && lowestCommand <= lowestPlanned + ThrottleFollowTol,
                $"lowest command {lowestCommand:P1}, lowest planned {lowestPlanned:P1} before the hand-over");
        else if (throttled)
            t.Info($"the plan keeps full throttle until the hand-over (lowest planned {lowestPlanned:P1}), so the profile throttle is not checked");
        t.Check("UPFG converged", upfgConverged);
        if (!t.Check("the ascent cuts off and releases guidance",
                !state.Running && state.Status.StartsWith("ASCENT COMPLETE", StringComparison.Ordinal),
                $"running={state.Running} after {time:F0} s, status '{state.Status}', error '{state.GuidanceError}'"))
            return;
        driver.Step(StepDt, 8);

        Orbit flown = vehicle.Orbit;
        double radius = home.MeanRadius;
        t.Info($"flown {(flown.Periapsis - radius) / 1000.0:F1} x {(flown.Apoapsis - radius) / 1000.0:F1} km, inc {flown.Inclination * 180.0 / Math.PI:F3} deg; "
             + $"{vehicle.TotalMass / 1000.0:F2} t in orbit against {sol.FinalMass / 1000.0:F2} t planned");
        t.CheckAbs("flown periapsis altitude, km", (flown.Periapsis - radius) / 1000.0, TargetAltKm, PeriapsisTolKm);
        t.CheckAbs("flown apoapsis altitude, km", (flown.Apoapsis - radius) / 1000.0, TargetAltKm, ApoapsisTolKm);
        t.CheckAbs("flown inclination, deg", flown.Inclination * 180.0 / Math.PI, TargetIncDeg, InclinationTolDeg);
    }

    // How far the body Y is from the ascent's roll reference about the thrust axis, deg (as GuidanceWindow.RollErrorDeg): the plane's -n square to the axis, turned by the forced roll. NaN without a forced roll or a direction across the axis.
    private static double RollErrorDeg(Vehicle vehicle, VehicleAutopilotState state)
    {
        double3 x = KsaFrameBridge.ThrustAxisCci(vehicle);
        if (!state.ForceRoll || !(x.Length() > 0.5))
            return double.NaN;
        x = double3.Normalize(x);
        double3 n = -AdvancedFlightComputer.Features.Guidance.Upfg.UpfgTarget.OrbitNormal(AdvancedFlightComputer.Features.Guidance.Upfg.UpfgTarget.DegToRad(state.IncDeg), AdvancedFlightComputer.Features.Guidance.Upfg.UpfgTarget.DegToRad(state.LanDeg));
        double3 yRef = n - double3.Dot(n, x) * x;
        if (!(yRef.Length() > 1e-6))
            return double.NaN;
        yRef = double3.Normalize(yRef);
        double3 zRef = double3.Cross(x, yRef);
        double forced = AdvancedFlightComputer.Features.Guidance.Upfg.UpfgTarget.DegToRad(state.ForceRollDeg);
        double3 want = Math.Cos(forced) * yRef + Math.Sin(forced) * zRef;
        double3 have = new double3(0, 1, 0).Transform(KsaFrameBridge.BodyToCci(vehicle));
        have -= double3.Dot(have, x) * x;
        return AngleDeg(want, have);
    }

    // Degrees between two directions, NaN for a zero one.
    private static double AngleDeg(double3 a, double3 b)
        => a.Length() < 1e-9 || b.Length() < 1e-9 ? double.NaN
         : Math.Acos(Math.Clamp(double3.Dot(double3.Normalize(a), double3.Normalize(b)), -1.0, 1.0)) * 180.0 / Math.PI;

    // Degrees from north toward east of the horizontal part, NaN for a vertical or zero direction.
    private static double HeadingDeg(double3 up, double3 dir)
    {
        double3 h = dir - double3.Dot(dir, up) * up;
        double3 east = double3.Cross(new double3(0, 0, 1), up);
        if (h.Length() < 1e-9 || east.Length() < 1e-9)
            return double.NaN;
        east = double3.Normalize(east);
        double3 north = double3.Cross(up, east);
        return Math.Atan2(double3.Dot(h, east), double3.Dot(h, north)) * 180.0 / Math.PI;
    }

    // Degrees above the local horizontal, NaN for a zero direction.
    private static double PitchDeg(double3 up, double3 dir)
        => dir.Length() < 1e-9 ? double.NaN
         : 90.0 - Math.Acos(Math.Clamp(double3.Dot(up, double3.Normalize(dir)), -1.0, 1.0)) * 180.0 / Math.PI;

    // The plan's full-throttle thrust at a plan time, liquids and solids, from the node nearest in time.
    private static double PlanThrustAt(AscentSolution sol, ConvexAscentProfile profile, double planTime)
    {
        int best = 0;
        for (int k = 1; k < sol.Nodes; k++)
            if (Math.Abs(sol.Time[k] - planTime) <= Math.Abs(sol.Time[best] - planTime)) best = k;
        return sol.FullThrust.Length > best ? sol.FullThrust[best] : double.NaN;
    }

    /// <summary>
    /// How the craft holds the command: its thrust axis off the command, its angle off the airflow against the plan's at the nearest node, the dynamic pressure, and the torque AFC's attitude controller asked for and what the gimbals and RCS gave (kN m), when it flies the craft.
    /// </summary>
    private static string AttitudeText(Vehicle vehicle, IParentBody home, double3 r, VehicleAutopilotState state, AscentSolution sol, double planTime)
    {
        double3 axis = KsaFrameBridge.ThrustAxisCci(vehicle);
        if (!(axis.Length() > 0.5) || !(state.CommandDir.Length() > 0.5))
            return "";
        axis = double3.Normalize(axis);
        double off = Math.Acos(Math.Clamp(double3.Dot(axis, double3.Normalize(state.CommandDir)), -1.0, 1.0)) * 180.0 / Math.PI;
        double3 air = vehicle.Orbit.StateVectors.VelocityCci - double3.Cross(home.GetAngularVelocityCci(), r);
        double aoa = air.Length() > 1.0 ? Math.Acos(Math.Clamp(double3.Dot(axis, double3.Normalize(air)), -1.0, 1.0)) * 180.0 / Math.PI : double.NaN;
        double q = 0.5 * vehicle.PhysicsEnvironment.AtmosphericDensity * air.Length() * air.Length();
        int best = 0;
        for (int k = 1; k < sol.Nodes; k++)
            if (Math.Abs(sol.Time[k] - planTime) <= Math.Abs(sol.Time[best] - planTime)) best = k;
        double planAoa = sol.AngleOfAttackDeg.Length > best ? sol.AngleOfAttackDeg[best] : double.NaN;
        string text = FormattableString.Invariant($"  off cmd {off:F2} deg  aoa {aoa:F1} (plan {planAoa:F1}) deg  q {q / 1000.0:F2} kPa");
        if (state.OwnAttitudeFlying)
        {
            AttitudeController.Report a = AttitudeController.Last(vehicle);
            text += FormattableString.Invariant($"  ctrl |demand| {a.DemandNm.Length() / 1000.0:F0} gimbals {a.GimbalsNm.Length() / 1000.0:F0} rcs {a.RcsNm.Length() / 1000.0:F1} air {(a.AirKnown ? (a.AirNm.Length() / 1000.0).ToString("F0") : "-")} kN m");
        }
        return text;
    }

    /// <summary>
    /// The pitch-over as numbers: how fast the command turns and how fast that rate changes (its angular acceleration), from the direction flown step to step and from the rate published with it (VehicleAutopilotState.CommandRate), and the craft's own pitch and yaw rate and acceleration from its body rates, roll left out. Logged every half second while the command is off vertical or turning, and the peaks reported at the end.
    /// </summary>
    private sealed class PitchOverWatch
    {
        private readonly double _startRadius;
        private double3 _lastCmd, _lastCmdRate, _lastPublished;
        private bool _haveCmdRate;
        private readonly Queue<(double Time, double3 Rates)> _body = new();
        private double _nextLog;
        private double _peakCmdRate, _peakCmdAccel, _peakCmdAccelT, _peakCmdAccelAlt, _peakPubAccel, _peakPubAccelT;
        private double _peakBodyRate, _peakBodyAccel, _peakBodyAccelT, _peakBodyAccelAlt;
        private double _releaseT = double.NaN, _releaseAlt = double.NaN, _tilt10T = double.NaN;
        // Where the command left vertical above the radius the ascent latched as its lift-off (VehicleAutopilotState.LiftoffRadius), and the pad clearance it held to; NaN with no pad hold.
        private double _releaseAboveLiftoff = double.NaN, _padClearM = double.NaN;

        public PitchOverWatch(Vehicle vehicle, IParentBody home)
        {
            _startRadius = vehicle.Orbit.StateVectors.PositionCci.Length();
            double weight = vehicle.TotalMass * home.Mu / (_startRadius * _startRadius);
            double altM = _startRadius - home.MeanRadius;
            double thrust = KsaEnginePerf.ActiveThrustCapability(vehicle, KsaEnginePerf.AmbientPressureAt(home, altM));
            Started = FormattableString.Invariant($"lift-off thrust {thrust / 1000.0:F0} kN on {vehicle.TotalMass / 1000.0:F1} t, TWR {thrust / weight:F2}");
        }

        public string Started { get; }

        public void Step(TestContext t, Vehicle vehicle, VehicleAutopilotState state, double3 r, double time, double dt)
        {
            double above = r.Length() - _startRadius;
            double3 cmd = state.CommandDir;
            double3 published = state.CommandRate;
            if (cmd.Length() < 0.5)
                return;
            cmd = double3.Normalize(cmd);
            double tilt = AngleDeg(r, cmd);
            if (double.IsNaN(_releaseT) && tilt > 0.05)
            {
                _releaseT = time;
                _releaseAlt = above;
                if (double.IsFinite(state.LiftoffRadius))
                {
                    _releaseAboveLiftoff = r.Length() - state.LiftoffRadius;
                    _padClearM = state.PadClearM;
                }
            }
            if (double.IsNaN(_tilt10T) && tilt > 10.0)
                _tilt10T = time;
            double cmdRate = 0.0, cmdAccel = 0.0, pubAccel = 0.0;
            if (_lastCmd.Length() > 0.5 && dt > 1e-9)
            {
                double3 axis = double3.Cross(_lastCmd, cmd);
                double angle = Math.Atan2(axis.Length(), double3.Dot(_lastCmd, cmd));
                double3 w = axis.Length() > 1e-12 ? double3.Normalize(axis) * (angle / dt) : default;
                cmdRate = w.Length() * 180.0 / Math.PI;
                if (_haveCmdRate)
                    cmdAccel = (w - _lastCmdRate).Length() / dt * 180.0 / Math.PI;
                _lastCmdRate = w;
                _haveCmdRate = true;
                pubAccel = (published - _lastPublished).Length() / dt * 180.0 / Math.PI;
            }
            _lastCmd = cmd;
            _lastPublished = published;
            if (cmdRate > _peakCmdRate) _peakCmdRate = cmdRate;
            if (cmdAccel > _peakCmdAccel) { _peakCmdAccel = cmdAccel; _peakCmdAccelT = time; _peakCmdAccelAlt = above; }
            if (pubAccel > _peakPubAccel) { _peakPubAccel = pubAccel; _peakPubAccelT = time; }

            // Pitch and yaw only: KSA's body X is the long axis, so its rate is the roll.
            double3 rates = vehicle.BodyRates;
            rates = new double3(0.0, rates.Y, rates.Z);
            double bodyRate = rates.Length() * 180.0 / Math.PI;
            if (double.IsFinite(bodyRate) && bodyRate > _peakBodyRate) _peakBodyRate = bodyRate;
            _body.Enqueue((time, rates));
            while (_body.Count > 1 && time - _body.Peek().Time > BodyAccelSpanS + 1e-6)
                _body.Dequeue();
            double bodyAccel = 0.0;
            (double t0, double3 w0) = _body.Peek();
            if (time - t0 > 0.5 * BodyAccelSpanS)
                bodyAccel = (rates - w0).Length() / (time - t0) * 180.0 / Math.PI;
            if (double.IsFinite(bodyAccel) && bodyAccel > _peakBodyAccel) { _peakBodyAccel = bodyAccel; _peakBodyAccelT = time; _peakBodyAccelAlt = above; }

            if (time >= _nextLog && (tilt > 0.01 || cmdRate > 0.01 || bodyRate > 0.05))
            {
                _nextLog = time + 0.5;
                t.Info(FormattableString.Invariant($"pitch-over t={time,5:F2}s {above,6:F0} m up  cmd tilt {tilt,5:F2} deg  cmd {cmdRate,5:F2} deg/s {cmdAccel,6:F2} deg/s2  published {published.Length() * 180.0 / Math.PI,5:F2} deg/s {pubAccel,6:F2} deg/s2  craft {bodyRate,5:F2} deg/s {bodyAccel,6:F2} deg/s2  {state.Phase}"));
            }
        }

        public void Report(TestContext t)
        {
            t.Info(Started);
            t.Info(FormattableString.Invariant($"PITCH-OVER: command leaves vertical at t={_releaseT:F2} s, {_releaseAlt:F0} m above the start, 10 deg off vertical at t={_tilt10T:F2} s; ")
                + FormattableString.Invariant($"command peak {_peakCmdRate:F2} deg/s, peak {_peakCmdAccel:F2} deg/s2 at t={_peakCmdAccelT:F2} s ({_peakCmdAccelAlt:F0} m up); published rate's peak change {_peakPubAccel:F2} deg/s2 at t={_peakPubAccelT:F2} s; ")
                + FormattableString.Invariant($"craft pitch/yaw peak {_peakBodyRate:F2} deg/s, peak {_peakBodyAccel:F2} deg/s2 over {BodyAccelSpanS:F2} s at t={_peakBodyAccelT:F2} s ({_peakBodyAccelAlt:F0} m up)."));
            // The shaped pitch-over, held as checks so a rate step cannot come back unnoticed (a path that writes the command's rate around the tracker, say).
            double accelTol = CommandAccelTolFactor * CommandAccelMaxDegS2;
            t.Check("the commanded rate changes no faster than the tracker's acceleration limit",
                _peakPubAccel <= accelTol && _peakCmdAccel <= accelTol,
                FormattableString.Invariant($"published {_peakPubAccel:F2}, flown {_peakCmdAccel:F2} deg/s2 at most, limit {CommandAccelMaxDegS2:F2} deg/s2 (x{CommandAccelTolFactor:F1} allowed)"));
            if (double.IsFinite(_padClearM))
                t.Check("the pitch-over starts at the pad clearance",
                    _releaseAboveLiftoff >= _padClearM - 1.0 && _releaseAboveLiftoff <= (1.0 + ReleaseLateShare) * _padClearM + ReleaseLateM,
                    FormattableString.Invariant($"command left vertical {_releaseAboveLiftoff:F1} m above lift-off, clearance {_padClearM:F1} m"));
            else
                t.Info("no pad hold (engaged in flight): the pitch-over's start is not checked.");
        }
    }

    /// <summary>How the plan rises through <paramref name="clearanceM"/>: its thrust's largest angle off the pad's zenith (turned with the body at <paramref name="omega"/>) at any first-stage node below it, deg; at the first node at or above it, deg, and that node's height, m; and how many nodes from lift-off are within 0.01 deg of straight up.</summary>
    private static (double Below, double AtClear, double ClearHeight, int Pinned) PlanRise(AscentSolution sol, double omega, double clearanceM)
    {
        double3 r0 = new(sol.Position[0], sol.Position[1], sol.Position[2]);
        double3 up0 = double3.Normalize(r0);
        double below = 0.0, atClear = double.NaN, clearHeight = double.NaN;
        int pinned = 0;
        bool still = true;
        for (int k = 0; k < sol.Nodes && sol.NodeStage[k] == 0; k++)
        {
            double3 rk = new(sol.Position[3 * k], sol.Position[3 * k + 1], sol.Position[3 * k + 2]);
            double3 u = new(sol.Throttle[3 * k], sol.Throttle[3 * k + 1], sol.Throttle[3 * k + 2]);
            if (!(u.Length() > 0.0))
                break;
            (double sn, double cs) = Math.SinCos(omega * sol.Time[k]);
            double3 zenith = new(cs * up0.X - sn * up0.Y, sn * up0.X + cs * up0.Y, up0.Z);
            double off = AngleDeg(zenith, u);
            if (still && off < 0.01)
                pinned++;
            else
                still = false;
            double height = rk.Length() - r0.Length();
            if (height < clearanceM)
                below = Math.Max(below, off);
            else if (double.IsNaN(atClear))
            {
                atClear = off;
                clearHeight = height;
            }
        }
        return (below, atClear, clearHeight, pinned);
    }

    private static void CheckStageBoundary(TestContext t, AscentSolution sol, IParentBody home)
    {
        AscentSolution sample = sol.RotatedAboutSpin(Math.PI / 2.0);
        int ignition = Array.IndexOf(sample.NodeStage, 1);
        if (!t.Check("the profile has a first phase boundary", ignition > 1))
            return;
        int burnout = ignition - 1;
        var r = new double3(sample.Position[3 * burnout], sample.Position[3 * burnout + 1], sample.Position[3 * burnout + 2]);
        double3 up = double3.Normalize(r);
        double3 east = double3.Normalize(double3.Cross(double3.UnitZ, up));
        const double endThrottle = 0.42, startThrottle = 0.87;
        SetThrottle(burnout - 1, endThrottle * up);
        SetThrottle(burnout, endThrottle * up);
        SetThrottle(ignition, startThrottle * east);
        const double zenithOffsetDeg = 0.95;
        (double sinTilt, double cosTilt) = Math.SinCos(zenithOffsetDeg * Math.PI / 180.0);
        double3 ZenithDirection(int node, double side)
        {
            var position = new double3(sample.Position[3 * node], sample.Position[3 * node + 1], sample.Position[3 * node + 2]);
            double3 zenith = double3.Normalize(position);
            double3 nodeEast = double3.Normalize(double3.Cross(double3.UnitZ, zenith));
            return cosTilt * zenith + side * sinTilt * nodeEast;
        }
        SetThrottle(0, ZenithDirection(0, 1.0));
        SetThrottle(1, ZenithDirection(1, -1.0));
        void SetThrottle(int node, double3 u)
        {
            sample.Throttle[3 * node] = u.X;
            sample.Throttle[3 * node + 1] = u.Y;
            sample.Throttle[3 * node + 2] = u.Z;
        }

        ConvexAscentProfile profile = ConvexAscentProfile.FromSolution(sample, home.GetAngularVelocity(), home.MeanRadius);
        double boundary = sample.Time[ignition];
        double before = 0.5 * (sample.Time[burnout - 1] + boundary);
        t.CheckAbs("the final interval still samples the active phase", profile.Throttle(before, 0), endThrottle, 1e-9);
        t.CheckAbs("a delayed staging holds the burnout throttle", profile.Throttle(boundary + 1.0, 0), endThrottle, 1e-9);
        t.CheckAbs("a delayed staging holds the burnout direction", AngleDeg(profile.Direction(r, boundary + 1.0, 0), up), 0.0, 1e-5);
        t.CheckAbs("the next phase starts at its ignition throttle", profile.Throttle(boundary, 1), startThrottle, 1e-9);
        t.CheckAbs("the next phase starts at its ignition direction", AngleDeg(profile.Direction(r, boundary, 1), east), 0.0, 1e-5);
        double mid = 0.5 * (sample.Time[0] + sample.Time[1]);
        double3 middle = profile.Direction(r, mid, 0);
        t.CheckAbs("opposite azimuths near vertical interpolate through the zenith", AngleDeg(middle, up), 0.0, 1e-5);
        t.CheckAbs("the steering midpoint travels half the shortest arc",
            AngleDeg(profile.Direction(r, sample.Time[0], 0), middle), zenithOffsetDeg, 1e-5);
    }

    private static bool DespawnJettisoned(CelestialSystem system, HashSet<string> preexisting, Vehicle flying)
    {
        List<Vehicle>? spent = null;
        for (int i = 0; i < system.Count; i++)
            if (system.GetIndex(i) is Vehicle v && !ReferenceEquals(v, flying) && !preexisting.Contains(v.Id))
                (spent ??= new()).Add(v);
        if (spent != null)
            foreach (Vehicle v in spent)
                VehicleSpawner.Despawn(v);
        return spent != null;
    }
}

// The script's throttle floor: a full-throttle plan.
public sealed class GuidanceConvexAscentTest : ConvexAscentFlightTest
{
    public override string Name => "afc-guidance-convex-ascent";
    protected override double ThrottleFloorPct => 99.0;
}

// A 40 % floor: the plan throttles the liquid stages through the thick air, and the profile flies that throttle.
public sealed class GuidanceConvexAscentThrottledTest : ConvexAscentFlightTest
{
    public override string Name => "afc-guidance-convex-ascent-throttled";
    protected override double ThrottleFloorPct => 40.0;
}

// A stack with solid motors: Test Vehicle 2's progressive boosters. The plan follows each motor's burn as the game's own model steps it, so the climb stays with the plan through the boosters' burn rather than drifting off it the way a mean thrust did (#73). At a 40 % floor, so a core lit with the boosters is the planner's to throttle.
public sealed class GuidanceConvexAscentSolidsTest : ConvexAscentFlightTest
{
    public override string Name => "afc-guidance-convex-ascent-solids";
    protected override double ThrottleFloorPct => 40.0;
    protected override string[] Saves => new[] { "Test Vehicle 2" };
    protected override bool RequiresSolids => true;

    // Through a solid stage's tail-off the speed-indexed profile falls further behind the boosters' clock-driven thrust (#81), so the climb check waits on that. What the solid model itself decides is where the boosters separate: on 2stage they burn out 1.3 s after the plan's burnout, with the plan's mass to 0.2 t, 3.5 km below the plan's altitude.
    protected override bool ChecksClimbTracking => false;
    protected override double StagingAltitudeTolKm => 5.0;

    // The hand-over falls inside the solid stage, so the log shows whether UPFG's stage model of the boosters matches their real burn.
    protected override bool LogsUpfgSolvesAroundHandover => true;
}

/// <summary>Calculate, as the button asks it, for the ascent tests.</summary>
internal static class AscentPlanRequests
{
    /// <summary>
    /// Asks for a plan and steps the sim until its solve starts, or the request ends without one, or <paramref name="timeoutS"/> of wall time passes. The aero sweeps run on their own threads first (KsaAeroSweep.Job), so the solve starts a second or two after the request, on a later step.
    /// </summary>
    internal static AscentPlanJob? Start(SimDriver driver, VehicleAutopilotState state, double timeoutS = 60.0)
    {
        state.AscentPlanRequested = true;
        var clock = System.Diagnostics.Stopwatch.StartNew();
        do
        {
            driver.Step(0.02);
            if (state.AscentPlanJob != null || !state.AscentPlanRequested)
                break;
            Thread.Sleep(20);
        }
        while (clock.Elapsed.TotalSeconds < timeoutS);
        return state.AscentPlanJob;
    }
}
