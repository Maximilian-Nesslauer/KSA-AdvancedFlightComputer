using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.RcsTranslation;
using AdvancedFlightComputer.Features.Transfer;
using AdvancedFlightComputer.Features.Ui;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using Brutal.Numerics;
using HarmonyLib;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// The control rule of the game for AFC (Vehicle.ComputeAuthority): an uncrewed probe without signal takes no new AFC command, a program armed with signal flies to its end, and the game drops every burn a player plans or deletes.
internal static class CommsTestSupport
{
    internal static readonly AccessTools.FieldRef<Vehicle, ManualControlInputs> Inputs =
        AccessTools.FieldRefAccess<Vehicle, ManualControlInputs>("_manualControlInputs");

    // Spawns the light probe with the link up and checks that the game tracks its signal and gives it full control.
    internal static Vehicle? SpawnLinked(TestContext t, IParentBody home, SimDriver driver, CommsScope comms, string id,
        double altitudeM = 400_000, float rangeScale = 1f)
    {
        Vehicle probe = CommsProbe.Spawn(t, home, id, altitudeM);
        comms.LinkUp(rangeScale);
        driver.Step(0.02, 5);
        SignalStatus signal = TestSupport.GetSignalStatus(probe);
        t.Info($"'{id}': signal {signal}, authority {TestSupport.GetAuthority(probe)}");
        if (!t.Check("the probe has an antenna", signal != SignalStatus.NoAntenna, signal.ToString())
            || !t.Check("the probe has a link and full control", signal == SignalStatus.Connected && probe.Authority == ControlAuthority.Full,
                $"{signal}, {probe.Authority}"))
        {
            VehicleSpawner.Despawn(probe);
            return null;
        }
        return probe;
    }

    internal static bool LoseLink(TestContext t, SimDriver driver, CommsScope comms, Vehicle vehicle)
    {
        comms.LinkDown();
        bool lost = CommsScope.StepUntil(driver, vehicle, ControlAuthority.NoSignal);
        t.Info($"link down: signal {TestSupport.GetSignalStatus(vehicle)}, authority {vehicle.Authority}, refusal '{CommsGate.Refusal(vehicle)}'");
        return t.Check("the probe drops to NoSignal", lost, vehicle.Authority.ToString());
    }

    // A burn the player adds, as the stock map does it. The game takes or drops it in the next frame.
    internal static Burn? QueuePlayerBurn(Vehicle vehicle, SimDriver driver)
    {
        UniverseTime time = Universe.GetElapsedTime() + 600.0;
        PatchedConic? patch = vehicle.FlightPlan.TryFindPatch(time);
        if (patch == null)
            return null;
        Burn burn = Burn.Create(patch.Orbit.GetPointAt(time), time.Seconds(), new double3(1, 0, 0), patch, vehicle);
        InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = burn, FlightComputer = vehicle.FlightComputer, AddBurn = true });
        driver.Step(0.02, 2);
        return burn;
    }

    internal static void ClearBurns(Vehicle vehicle)
    {
        FlightComputer fc = vehicle.FlightComputer;
        fc.BurnMode = FlightComputerBurnMode.Manual;
        while (fc.BurnPlan.FindFirstExecutableBurn() is Burn burn)
            fc.RemoveBurn(burn);
    }
}

// Guidance armed with signal keeps the craft below full control: the stock signal hold neither cuts its engine nor drops its track target. Without an AFC program the stock hold applies, and guidance engaged without signal is refused.
public sealed class CommsUncrewedLinkLossTest : AfcTest
{
    public override string Name => "afc-comms-uncrewed-link-loss";

    private static readonly AccessTools.FieldRef<VehicleAutopilotState> AmbientState =
        AccessTools.StaticFieldRefAccess<VehicleAutopilotState>(AccessTools.Field(typeof(GuidanceWindow), "_s"));

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        // The harness never runs Mod.OnFullyLoaded, so the test applies the shared hooks with the signal hold prefix and the RCS burn mode patch itself.
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        t.Check("the signal hold patch is applied", !CommsGate.SafeMode);
        VehicleAutopilotState previousAmbient = AmbientState();
        bool previousModActive = GuidanceWindow.ModActive;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsLinkLoss");
        if (probe == null)
            return;
        try
        {
            GuidanceWindow.SetModActive(true);
            FlightComputer fc = probe.FlightComputer;

            // A guidance claim with the engine lit and a track target, as a powered mode holds the craft.
            if (!t.Check("guidance claims the probe", VehicleControlOwnership.TryClaim(probe, ControlClaimant.Guidance, out _)))
                return;
            Hold(probe);
            driver.Step(0.02, 2);
            t.Check("with signal the engine stays lit", CommsTestSupport.Inputs(probe).EngineOn);

            int logged = CommsGate.AuthorityChangesLogged;
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            Hold(probe);
            CommsTestSupport.Inputs(probe).Sprint = true;
            driver.Step(0.02, 5);
            t.Check("a key held at the loss is released", !CommsTestSupport.Inputs(probe).Sprint);
            t.Check("the loss of full control is logged once", CommsGate.AuthorityChangesLogged == logged + 1
                && CommsGate.LastAuthorityLine.Contains("authority Full -> NoSignal") && CommsGate.LastAuthorityLine.Contains("keeps flying"),
                $"{CommsGate.AuthorityChangesLogged - logged} lines, last '{CommsGate.LastAuthorityLine}'");
            t.Check("the stock signal hold leaves the armed program alone", CommsGate.ProgramHolds(probe));
            t.Check("the engine stays lit without signal", CommsTestSupport.Inputs(probe).EngineOn);
            t.Check("the track target stays", fc.AttitudeTrackTarget == FlightComputerAttitudeTrackTarget.Custom,
                $"{fc.AttitudeMode}/{fc.AttitudeTrackTarget}");
            t.Check("guidance still holds the probe", VehicleControlOwnership.HolderOf(probe) == ControlClaimant.Guidance);

            // The signal comes back and goes again: one line for each change, none for the frames between.
            comms.LinkUp();
            t.Check("the signal comes back", CommsScope.StepUntil(driver, probe, ControlAuthority.Full), probe.Authority.ToString());
            driver.Step(0.02, 5);
            t.Check("the return of full control is logged once", CommsGate.AuthorityChangesLogged == logged + 2
                && CommsGate.LastAuthorityLine.Contains("authority NoSignal -> Full"),
                $"{CommsGate.AuthorityChangesLogged - logged} lines, last '{CommsGate.LastAuthorityLine}'");
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            Hold(probe);
            driver.Step(0.02, 3);
            t.Check("the second loss is logged once", CommsGate.AuthorityChangesLogged == logged + 3
                && CommsGate.LastAuthorityLine.Contains("authority Full -> NoSignal"),
                $"{CommsGate.AuthorityChangesLogged - logged} lines, last '{CommsGate.LastAuthorityLine}'");

            // An armed guidance state passes the fly gate; a state engaged without signal does not.
            VehicleAutopilotState armed = VehicleAutopilotState.For(probe);
            armed.ArmedAtFull = true;
            t.Check("an armed program may fly", CommsGate.MayFly(probe, armed.ArmedAtFull));
            t.Check("an unarmed program may not fly", !CommsGate.MayFly(probe, false));
            t.Check("no new command", !CommsGate.MayCommand(probe, out string refusal));
            t.Check("the refusal gives the stock signal reason", refusal.StartsWith("NO SIGNAL", StringComparison.Ordinal), refusal);
            VehicleAutopilotState.Remove(probe);

            // Without an AFC program stock cuts the engine and drops the track target.
            VehicleControlOwnership.Release(probe, ControlClaimant.Guidance);
            Hold(probe);
            driver.Step(0.02, 3);
            t.Check("without a program stock cuts the engine", !CommsTestSupport.Inputs(probe).EngineOn);
            t.Check("without a program stock drops the track target", fc.AttitudeTrackTarget == FlightComputerAttitudeTrackTarget.None
                || fc.AttitudeMode != FlightComputerAttitudeMode.Auto, $"{fc.AttitudeMode}/{fc.AttitudeTrackTarget}");

            // A mode engaged without signal: the guidance step refuses it with the stock reason.
            VehicleAutopilotState refused = VehicleAutopilotState.For(probe);
            refused.Engage = true;
            refused.Running = true;
            GuidanceWindow.ApplyAutopilot(probe);
            t.Check("guidance engaged without signal is refused", !refused.Running && !refused.ArmedAtFull
                && VehicleControlOwnership.HolderOf(probe) != ControlClaimant.Guidance, refused.Status);
            t.Check("the refusal names the signal", refused.Status.Contains("NO SIGNAL"), refused.Status);
        }
        finally
        {
            VehicleControlOwnership.ReleaseAll(probe);
            VehicleAutopilotState.Remove(probe);
            VehicleSpawner.Despawn(probe);
            GuidanceWindow.SetModActive(previousModActive);
            AmbientState() = previousAmbient;
        }
    }

    private static void Hold(Vehicle probe)
    {
        TestSupport.SetManualControlInputs(probe, 0.05f, engineOn: true);
        FlightComputer fc = probe.FlightComputer;
        fc.BurnMode = FlightComputerBurnMode.Manual;
        fc.CustomAttitudeTarget = new double3(1, 0, 0);
        fc.AttitudeFrame = VehicleReferenceFrame.EclBody;
        fc.TrackTarget(FlightComputerAttitudeTrackTarget.Custom);
        fc.AttitudeMode = FlightComputerAttitudeMode.Auto;
    }
}

// An RCS translation burn started with signal flies to its end without signal, whether or not SAS holds the attitude then. A new RCS burn is refused.
public sealed class CommsRcsLinkLossTest : AfcTest
{
    public override string Name => "afc-comms-rcs-link-loss";

    private const double BurnDvMs = 0.3;
    private const double BurnLeadSec = 5.0;
    private const double StepSec = 0.05;

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        foreach (bool sasHolds in new[] { true, false })
        {
            string label = sasHolds ? "SAS holds" : "SAS off";
            using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
            using CommsScope comms = CommsScope.RequireSignal();
            comms.SasHolds(sasHolds);
            SimDriver driver = t.Session.CreateDriver();
            Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsRcs" + (sasHolds ? "Sas" : "NoSas"));
            if (probe == null)
                return;
            PhysicsBubble._forceOffRails = true;
            try
            {
                Fly(t, probe, driver, comms, label);
            }
            finally
            {
                PhysicsBubble._forceOffRails = false;
                if (RcsExecRegistry.TryGet(probe.Id, out RcsExecution? exec) && exec.IsActive)
                    RcsExecutor.RequestCancel(exec, "test end");
                driver.Step(StepSec, 2);
                RcsExecRegistry.Reset();
                RcsCommandChannel.Reset();
                VehicleControlOwnership.ReleaseAll(probe);
                VehicleSpawner.Despawn(probe);
            }
        }
    }

    private static void Fly(TestContext t, Vehicle probe, SimDriver driver, CommsScope comms, string label)
    {
        FlightComputer fc = probe.FlightComputer;
        TestSupport.SetManualControlInputs(probe, 0f, engineOn: false);
        fc.AttitudeMode = FlightComputerAttitudeMode.Auto;
        fc.SetNullRot(VehicleReferenceFrame.EclBody);
        driver.Step(StepSec, 20);
        RcsCapabilitySnapshot cap = RcsCapability.Probe(probe);
        if (!t.Check($"the probe can translate ({label})", cap.HasAnyTranslation))
            return;
        double3 dir = RcsFlightSupport.AxisDirCci(probe, cap.BestAxis());
        RcsFlightSupport.BurnSetup? setup = RcsFlightSupport.AddBurn(probe, driver, dir, BurnDvMs, BurnLeadSec);
        if (!t.Check($"the burn loads ({label})", setup != null))
            return;
        RcsExecution? exec = RcsFlightSupport.ArmAndEngage(probe, setup!.Burn, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Hold, RcsAllocator.Groups);
        if (!t.Check($"the RCS burn starts with signal ({label})", exec != null))
            return;

        if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
            return;
        t.Check($"the RCS burn still runs without signal ({label})", exec!.IsActive);
        double expectedS = probe.TotalMass * BurnDvMs / Math.Max(cap.Get(cap.BestAxis()).ForceN, 1e-3);
        int steps = (int)((BurnLeadSec + expectedS * 4.0 + 60.0) / StepSec);
        RcsFlightSupport.RunResult result = RcsFlightSupport.RunUntilInactive(probe, driver, StepSec, steps);
        float residual = setup.BurnTarget.DeltaVToGoCci.Length();
        float accum = setup.BurnTarget.DeltaVAccumCci.Length();
        t.Info($"{label}: completed {result.Completed}, accum {accum:F3} m/s of {BurnDvMs:F2}, residual {residual:F4} m/s, cancel '{exec.CancelRequestReason}'");
        t.Check($"the RCS burn flies to its end without signal ({label})",
            result.Completed && accum > BurnDvMs * 0.9 && residual <= 0.1f, $"accum {accum:F3}, residual {residual:F4}");
        t.Check($"the authority stayed below full ({label})", probe.Authority == ControlAuthority.NoSignal, probe.Authority.ToString());

        // A new RCS burn without signal is refused at the burn mode request.
        driver.Step(StepSec, 2);
        CommsTestSupport.ClearBurns(probe);
        RcsFlightSupport.BurnSetup? next = RcsFlightSupport.AddBurn(probe, driver, dir, BurnDvMs, 30.0);
        if (next == null)
            return;
        RcsExecution? refused = RcsFlightSupport.ArmAndEngage(probe, next.Burn, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Hold, RcsAllocator.Groups);
        t.Check($"a new RCS burn is refused without signal ({label})", refused == null);
        CommsTestSupport.ClearBurns(probe);
    }
}

// Without signal before any command: every AFC entry refuses and arms nothing. A burn is neither planned nor deleted, because the game drops both.
public sealed class CommsUncrewedNoLinkTest : AfcTest
{
    public override string Name => "afc-comms-uncrewed-no-link";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        using AutoStageTestPatches.Scope stagePatches = AutoStageTestPatches.Apply();
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsNoLink");
        if (probe == null)
            return;
        try
        {
            FlightComputer fc = probe.FlightComputer;
            Burn? planned = CommsTestSupport.QueuePlayerBurn(probe, driver);
            if (!t.Check("a player burn is planned with signal", planned != null && fc.BurnPlan.TryGetBurn(planned)))
                return;
            t.Check("with signal nothing refuses a plan or a delete", CommsGate.PlanRefusal(probe).Length == 0
                && BurnModeInput.DeleteRefusal(probe, planned!).Length == 0);
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            string refusal = CommsGate.Refusal(probe);
            t.Check("the refusal is the stock signal text", refusal.StartsWith("NO SIGNAL", StringComparison.Ordinal), refusal);

            var create = new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { });
            CommitSpec gated = CommsGate.Gate(create, probe);
            t.Check("the page verb is disabled with the reason", !gated.Enabled && gated.Refusal == refusal, gated.Refusal);
            t.Check("FLY BURN is refused", BurnModeInput.FlyRefusal(probe) == refusal, BurnModeInput.FlyRefusal(probe));

            // A planned burn of no running program: the page refuses the delete, and the game drops one that is queued all the same.
            t.Check("deleting the planned burn is refused with the reason", BurnModeInput.DeleteRefusal(probe, planned!) == refusal, BurnModeInput.DeleteRefusal(probe, planned!));
            BurnModeInput.DeleteNode(probe, planned!);
            driver.Step(0.02, 2);
            t.Check("the planned burn stays in the plan", fc.BurnPlan.TryGetBurn(planned!));
            CommsTestSupport.ClearBurns(probe);

            t.Check("a new plan is refused with the reason", CommsGate.PlanRefusal(probe) == refusal, CommsGate.PlanRefusal(probe));
            string added = CourseCorrector.TryAddNode(probe, Universe.GetElapsedTime() + 600.0, new double3(1, 0, 0), armed: false, out Burn? node);
            t.Check("a node of no armed program is refused without signal", added.StartsWith("NO SIGNAL", StringComparison.Ordinal) && node == null
                && fc.BurnPlan.BurnCount == 0, added);
            t.Check("a verb that only solves stays enabled", CommsGate.Gate(create with { Plans = true }, probe).Enabled);

            bool armedBefore = StagingDetector.IsArmed(probe);
            probe.ToggleEnum(AfcAutoStageToggle.Enabled);
            t.Check("AUTOSTAGE does not arm without signal", !armedBefore && !StagingDetector.IsArmed(probe));

            // The stock rule the refusals above follow.
            Burn? dropped = CommsTestSupport.QueuePlayerBurn(probe, driver);
            t.Check("the game drops a player burn queued without signal", dropped != null && !fc.BurnPlan.TryGetBurn(dropped));
        }
        finally
        {
            StagingDetector.ForgetVehicle(probe);
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
    }
}

// A burn an armed program adds without signal is on board at once and flies through stock Auto. A change the player makes to it without signal is taken back by the game. After a save load the MultiPass registry still marks its pass.
public sealed class CommsProgramBurnTest : AfcTest
{
    public override string Name => "afc-comms-program-burn";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsProgramBurn");
        if (probe == null)
            return;
        try
        {
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            FlightComputer fc = probe.FlightComputer;
            string refusal = CourseCorrector.TryAddNode(probe, Universe.GetElapsedTime() + 900.0, new double3(2, 0, 0), armed: true, out Burn? node);
            if (!t.Check("an armed program adds its node without signal", refusal.Length == 0 && node != null, refusal))
                return;
            t.Check("the node is on board", !CommsGate.WaitsForUpload(node));
            t.Check("the node is a program burn", CommsGate.IsUnchangedProgramBurn(node!));
            t.Check("the queued change of the node counts as made on board", QueuedAutonomous(node!));

            StockBurnMode.ProgramAuto(probe);
            t.Check("the program selects Auto without signal", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            driver.Step(0.02, 3);
            t.Check("stock leaves Auto on the program burn", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            t.Check("the signal hold sees the program", CommsGate.ProgramHolds(probe));

            // After a save load the burn table is empty, and the MultiPass execution identifies its pass by time and delta-V.
            CommsGate.Reset();
            t.Check("without the table the burn is not a program burn", !CommsGate.IsProgramBurn(probe, node!));
            var exec = new MultiPassExecution
            {
                SaveId = SaveLoadObserver.CurrentSaveId,
                VehicleId = probe.Id,
                Intent = new ApseIntent { IsSetApoapsis = true, TargetRadiusMeters = 1.0e7, ParentId = home.Id },
                Mode = SplitMode.EqualDv,
                PassCountTotal = 2,
                PassIndex = 1,
                CurrentBurnTimeSec = node!.Time.Seconds(),
                CurrentBurnDvMagnitudeMs = node.DeltaVVlf.Length(),
            };
            MultiPassRegistry.Add(exec);
            try
            {
                t.Check("the MultiPass pass is a program burn after a load", CommsGate.ProgramHolds(probe));
            }
            finally
            {
                MultiPassRegistry.Remove(probe.Id);
            }
            CommsGate.RegisterProgramBurn(node);

            // The player changes the burn without signal: the game puts the accepted values back, and the program flies on.
            double3 accepted = node.DeltaVVlf;
            node.DeltaVVlf = accepted * 1.5;
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = node, FlightComputer = fc });
            driver.Step(0.02, 4);
            t.Check("the game takes the change back", (node.DeltaVVlf - accepted).Length() < 1e-9 && CommsGate.IsUnchangedProgramBurn(node));
            t.Check("Auto stays on the program burn", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());

            // With signal the game takes the change, and the burn is the player's again.
            comms.LinkUp();
            CommsScope.StepUntil(driver, probe, ControlAuthority.Full);
            node.DeltaVVlf = accepted * 1.5;
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = node, FlightComputer = fc });
            driver.Step(0.02, 2);
            t.Check("a burn changed with signal is no program burn", (node.DeltaVVlf - accepted * 1.5).Length() < 1e-9
                && !CommsGate.IsUnchangedProgramBurn(node));
        }
        finally
        {
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
    }

    // The constructor of Burn queues a change, so there is at least one.
    private static bool QueuedAutonomous(Burn burn)
    {
        bool found = false;
        foreach (InputEvents.BurnUpdateData change in InputEvents.BurnUpdateBuffer.Get())
        {
            if (!ReferenceEquals(change.Burn, burn))
                continue;
            if (!change.Autonomous)
                return false;
            found = true;
        }
        return found;
    }
}

// A craft with able crew in its pod has full control without signal, so every AFC command works.
public sealed class CommsCrewedTest : AfcTest
{
    public override string Name => "afc-comms-crewed";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        VehicleSave? save = DefaultVehicleSaves.FindSave("Rocket");
        if (save?.VehicleSaveData.RootPartInstance == null)
        {
            t.Fail("default vehicle", "Rocket is not available");
            return;
        }
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle craft = VehicleFixtures.SpawnDesign(t.System, home, save.VehicleSaveData.RootPartInstance,
            "AfcCommsCrewed", OrbitFixtures.CircularAt(home, 400_000, driver.Elapsed));
        try
        {
            comms.LinkDown();
            driver.Step(0.02, 6);
            SignalStatus signal = TestSupport.GetSignalStatus(craft);
            t.Info($"crewed craft without a link: signal {signal}, authority {craft.Authority}");
            t.Check("the crewed craft has no link", signal != SignalStatus.Connected && signal != SignalStatus.NotTracked, signal.ToString());
            t.Check("able crew gives full control", craft.Authority == ControlAuthority.Full, craft.Authority.ToString());
            t.Check("AFC takes commands", CommsGate.MayCommand(craft) && CommsGate.Refusal(craft).Length == 0);
            t.Check("AFC plans burns", CommsGate.PlanRefusal(craft).Length == 0, CommsGate.PlanRefusal(craft));
            t.Check("the page verb stays enabled", CommsGate.Gate(new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { }), craft).Enabled);
        }
        finally
        {
            VehicleSpawner.Despawn(craft);
        }
    }
}

// With Require Signal off an uncrewed probe without a link keeps full control.
public sealed class CommsRuleOffTest : AfcTest
{
    public override string Name => "afc-comms-rule-off";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        SimDriver driver = t.Session.CreateDriver();
        using CommsScope comms = CommsScope.RequireSignal();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsRuleOff");
        if (probe == null)
            return;
        try
        {
            using CommsScope off = CommsScope.SignalOff();
            off.LinkDown();
            driver.Step(0.02, 6);
            SignalStatus untracked = TestSupport.GetSignalStatus(probe);
            t.Check("the signal is not tracked", untracked == SignalStatus.NotTracked, untracked.ToString());
            t.Check("full control", probe.Authority == ControlAuthority.Full && CommsGate.MayCommand(probe), probe.Authority.ToString());
            t.Check("burns can be planned", CommsGate.PlanRefusal(probe).Length == 0, CommsGate.PlanRefusal(probe));
        }
        finally
        {
            VehicleSpawner.Despawn(probe);
        }
    }
}
