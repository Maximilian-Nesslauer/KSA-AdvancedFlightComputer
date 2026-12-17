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

// The control rule of the game for AFC (Vehicle.ComputeAuthority): an uncrewed probe without signal takes no new AFC command, a program armed with signal flies to its end, and stock keeps its own rule for everything else.
internal static class CommsTestSupport
{
    internal static readonly AccessTools.FieldRef<Vehicle, ManualControlInputs> Inputs =
        AccessTools.FieldRefAccess<Vehicle, ManualControlInputs>("_manualControlInputs");

    // Spawns the light probe with the link up and checks that the game tracks its signal and gives it full control.
    internal static Vehicle? SpawnLinked(TestContext t, IParentBody home, SimDriver driver, CommsScope comms, string id)
    {
        Vehicle probe = CommsProbe.Spawn(t, home, id);
        comms.LinkUp();
        driver.Step(0.02, 3);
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

    internal static bool LoseLink(TestContext t, SimDriver driver, CommsScope comms, Vehicle vehicle, ControlAuthority expected)
    {
        comms.LinkDown();
        bool lost = CommsScope.StepUntil(driver, vehicle, expected);
        t.Info($"link down: signal {TestSupport.GetSignalStatus(vehicle)}, authority {vehicle.Authority}, refusal '{CommsGate.Refusal(vehicle)}'");
        return t.Check($"the probe drops to {expected}", lost, vehicle.Authority.ToString());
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
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
                return;
            Hold(probe);
            driver.Step(0.02, 5);
            t.Check("the loss of full control is logged once", CommsGate.AuthorityChangesLogged == logged + 1
                && CommsGate.LastAuthorityLine.Contains("authority Full -> AttitudeOnly") && CommsGate.LastAuthorityLine.Contains("keeps flying"),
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
                && CommsGate.LastAuthorityLine.Contains("authority AttitudeOnly -> Full"),
                $"{CommsGate.AuthorityChangesLogged - logged} lines, last '{CommsGate.LastAuthorityLine}'");
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
                return;
            Hold(probe);
            driver.Step(0.02, 3);
            t.Check("the second loss is logged once", CommsGate.AuthorityChangesLogged == logged + 3
                && CommsGate.LastAuthorityLine.Contains("authority Full -> AttitudeOnly"),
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

// An RCS translation burn started with signal flies to its end without signal, with Attitude only and with Uploaded burns only. A new RCS burn is refused.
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
        foreach ((SignalLossControl leaves, ControlAuthority expected) in new[]
                 {
                     (SignalLossControl.AttitudeOnly, ControlAuthority.AttitudeOnly),
                     (SignalLossControl.NoControl, ControlAuthority.UploadedBurnsOnly),
                 })
        {
            using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
            using CommsScope comms = CommsScope.RequireSignal();
            comms.LossLeaves(leaves);
            SimDriver driver = t.Session.CreateDriver();
            Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsRcs" + leaves);
            if (probe == null)
                return;
            PhysicsBubble._forceOffRails = true;
            try
            {
                Fly(t, probe, driver, comms, expected);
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

    private static void Fly(TestContext t, Vehicle probe, SimDriver driver, CommsScope comms, ControlAuthority expected)
    {
        FlightComputer fc = probe.FlightComputer;
        TestSupport.SetManualControlInputs(probe, 0f, engineOn: false);
        fc.AttitudeMode = FlightComputerAttitudeMode.Auto;
        fc.SetNullRot(VehicleReferenceFrame.EclBody);
        driver.Step(StepSec, 20);
        RcsCapabilitySnapshot cap = RcsCapability.Probe(probe);
        if (!t.Check($"the probe can translate ({expected})", cap.HasAnyTranslation))
            return;
        double3 dir = RcsFlightSupport.AxisDirCci(probe, cap.BestAxis());
        RcsFlightSupport.BurnSetup? setup = RcsFlightSupport.AddBurn(probe, driver, dir, BurnDvMs, BurnLeadSec);
        if (!t.Check($"the burn loads ({expected})", setup != null))
            return;
        RcsExecution? exec = RcsFlightSupport.ArmAndEngage(probe, setup!.Burn, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Hold, RcsAllocator.Groups);
        if (!t.Check($"the RCS burn starts with signal ({expected})", exec != null))
            return;

        if (!CommsTestSupport.LoseLink(t, driver, comms, probe, expected))
            return;
        t.Check($"the RCS burn still runs without signal ({expected})", exec!.IsActive);
        double expectedS = probe.TotalMass * BurnDvMs / Math.Max(cap.Get(cap.BestAxis()).ForceN, 1e-3);
        int steps = (int)((BurnLeadSec + expectedS * 4.0 + 60.0) / StepSec);
        RcsFlightSupport.RunResult result = RcsFlightSupport.RunUntilInactive(probe, driver, StepSec, steps);
        float residual = setup.BurnTarget.DeltaVToGoCci.Length();
        float accum = setup.BurnTarget.DeltaVAccumCci.Length();
        t.Info($"{expected}: completed {result.Completed}, accum {accum:F3} m/s of {BurnDvMs:F2}, residual {residual:F4} m/s, cancel '{exec.CancelRequestReason}'");
        t.Check($"the RCS burn flies to its end without signal ({expected})",
            result.Completed && accum > BurnDvMs * 0.9 && residual <= 0.1f, $"accum {accum:F3}, residual {residual:F4}");
        t.Check($"the authority stayed below full ({expected})", probe.Authority == expected, probe.Authority.ToString());

        // A new RCS burn without signal is refused at the burn mode request.
        driver.Step(StepSec, 2);
        CommsTestSupport.ClearBurns(probe);
        RcsFlightSupport.BurnSetup? next = RcsFlightSupport.AddBurn(probe, driver, dir, BurnDvMs, 30.0);
        if (next == null)
            return;
        RcsExecution? refused = RcsFlightSupport.ArmAndEngage(probe, next.Burn, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Hold, RcsAllocator.Groups);
        t.Check($"a new RCS burn is refused without signal ({expected})", refused == null);
        CommsTestSupport.ClearBurns(probe);
    }
}

// Without signal before any command: every AFC entry refuses and arms nothing, and the stock upload rule stays as it is.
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
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
                return;
            FlightComputer fc = probe.FlightComputer;
            string refusal = CommsGate.Refusal(probe);
            t.Check("the refusal is the stock signal text", refusal.StartsWith("NO SIGNAL", StringComparison.Ordinal), refusal);

            var create = new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { });
            CommitSpec gated = CommsGate.Gate(create, probe);
            t.Check("the page verb is disabled with the reason", !gated.Enabled && gated.Refusal == refusal, gated.Refusal);
            t.Check("FLY BURN is refused", BurnModeInput.FlyRefusal(probe) == refusal, BurnModeInput.FlyRefusal(probe));

            // Planning follows the stock rule: the node is added, not uploaded, and is no program burn.
            string added = CourseCorrector.TryAddNode(probe, Universe.GetElapsedTime() + 600.0, new double3(1, 0, 0), armed: false, out Burn? node);
            t.Check("a planned node is added without signal", added.Length == 0 && node != null, added);
            t.Check("the planned node is not uploaded and no program burn", node != null && !node.Uploaded && !CommsGate.IsProgramBurn(probe, node));
            t.Check("a plan verb stays enabled", CommsGate.Gate(create with { Plans = true }, probe).Enabled);
            CommsTestSupport.ClearBurns(probe);

            bool armedBefore = StagingDetector.IsArmed(probe);
            probe.ToggleEnum(AfcAutoStageToggle.Enabled);
            t.Check("AUTOSTAGE does not arm without signal", !armedBefore && !StagingDetector.IsArmed(probe));

            // The stock rule: a player burn queued without signal is not uploaded, and Auto on it goes back to Manual.
            UniverseTime time = Universe.GetElapsedTime() + 600.0;
            PatchedConic? patch = probe.FlightPlan.TryFindPatch(time);
            if (!t.Check("the flight plan has a patch", patch != null))
                return;
            Burn burn = Burn.Create(patch!.Orbit.GetPointAt(time), time.Seconds(), new double3(1, 0, 0), patch, probe);
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = burn, FlightComputer = fc, AddBurn = true });
            driver.Step(0.02, 2);
            t.Check("a player burn without signal is not uploaded", fc.BurnPlan.TryGetBurn(burn) && !burn.Uploaded);
            t.Check("it is not a program burn", !CommsGate.IsProgramBurn(probe, burn));
            fc.BurnMode = FlightComputerBurnMode.Auto;
            driver.Step(0.02, 3);
            t.Check("stock sets Auto back to Manual", fc.BurnMode == FlightComputerBurnMode.Manual, fc.BurnMode.ToString());
        }
        finally
        {
            StagingDetector.ForgetVehicle(probe);
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
    }
}

// A burn an armed program adds without signal flies through stock Auto; the same burn changed afterwards follows the stock upload rule. After a save load the MultiPass registry still marks its pass.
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
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
                return;
            FlightComputer fc = probe.FlightComputer;
            string refusal = CourseCorrector.TryAddNode(probe, Universe.GetElapsedTime() + 900.0, new double3(2, 0, 0), armed: true, out Burn? node);
            if (!t.Check("an armed program adds its node without signal", refusal.Length == 0 && node != null, refusal))
                return;
            t.Check("the node is not uploaded", !node!.Uploaded);
            t.Check("the node is a program burn", CommsGate.IsUnchangedProgramBurn(node));

            StockBurnMode.ProgramAuto(probe);
            t.Check("the program selects Auto without signal", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            driver.Step(0.02, 3);
            t.Check("stock leaves Auto on the program burn", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            t.Check("the signal hold sees the program", CommsGate.ProgramHolds(probe));

            // After a save load the burn table is empty, and the MultiPass execution identifies its pass by time and delta-V.
            CommsGate.Reset();
            t.Check("without the table the burn is not a program burn", !CommsGate.IsProgramBurn(probe, node));
            var exec = new MultiPassExecution
            {
                SaveId = SaveLoadObserver.CurrentSaveId,
                VehicleId = probe.Id,
                Intent = new ApseIntent { IsSetApoapsis = true, TargetRadiusMeters = 1.0e7, ParentId = home.Id },
                Mode = SplitMode.EqualDv,
                PassCountTotal = 2,
                PassIndex = 1,
                CurrentBurnTimeSec = node.Time.Seconds(),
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

            // The player changes the burn without signal: it is the player's burn again, and stock stops Auto on it.
            node.DeltaVVlf = node.DeltaVVlf * 1.5;
            InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = node, FlightComputer = fc });
            driver.Step(0.02, 4);
            t.Check("the changed burn is no program burn", !CommsGate.IsUnchangedProgramBurn(node));
            t.Check("the changed burn is not uploaded", !node.Uploaded);
            t.Check("stock sets Auto back to Manual on the changed burn", fc.BurnMode == FlightComputerBurnMode.Manual, fc.BurnMode.ToString());

            // With signal again stock uploads the burn (Vehicle.MarkBurnsUploaded).
            comms.LinkUp();
            CommsScope.StepUntil(driver, probe, ControlAuthority.Full);
            t.Check("the burn uploads at the next contact", node.Uploaded);
        }
        finally
        {
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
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
            driver.Step(0.02, 4);
            SignalStatus signal = TestSupport.GetSignalStatus(craft);
            t.Info($"crewed craft without a link: signal {signal}, authority {craft.Authority}");
            t.Check("the crewed craft has no link", signal != SignalStatus.Connected && signal != SignalStatus.NotTracked, signal.ToString());
            t.Check("able crew gives full control", craft.Authority == ControlAuthority.Full, craft.Authority.ToString());
            t.Check("AFC takes commands", CommsGate.MayCommand(craft) && CommsGate.Refusal(craft).Length == 0);
            t.Check("the page verb stays enabled", CommsGate.Gate(new CommitSpec("CREATE BURN", FlownBy.StockAuto, Act: () => { }), craft).Enabled);
        }
        finally
        {
            VehicleSpawner.Despawn(craft);
        }
    }
}

// With Require Signal off, or with Signal Loss Leaves at Full, an uncrewed probe without a link keeps full control.
public sealed class CommsRuleOffTest : AfcTest
{
    public override string Name => "afc-comms-rule-off";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        SimDriver driver = t.Session.CreateDriver();
        using (CommsScope comms = CommsScope.RequireSignal())
        {
            Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsRuleOff");
            if (probe == null)
                return;
            try
            {
                comms.LossLeaves(SignalLossControl.Full);
                comms.LinkDown();
                driver.Step(0.02, 4);
                SignalStatus tracked = TestSupport.GetSignalStatus(probe);
                t.Check("Signal Loss Leaves Full: the link is lost", tracked != SignalStatus.Connected && tracked != SignalStatus.NotTracked, tracked.ToString());
                t.Check("Signal Loss Leaves Full: full control", probe.Authority == ControlAuthority.Full && CommsGate.MayCommand(probe), probe.Authority.ToString());

                using (CommsScope off = CommsScope.SignalOff())
                {
                    off.LinkDown();
                    driver.Step(0.02, 4);
                    SignalStatus untracked = TestSupport.GetSignalStatus(probe);
                    t.Check("Require Signal off: the signal is not tracked", untracked == SignalStatus.NotTracked, untracked.ToString());
                    t.Check("Require Signal off: full control", probe.Authority == ControlAuthority.Full && CommsGate.MayCommand(probe), probe.Authority.ToString());
                }
            }
            finally
            {
                VehicleSpawner.Despawn(probe);
            }
        }
    }
}
