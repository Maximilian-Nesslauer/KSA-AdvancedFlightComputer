using System.Reflection;
using System.Runtime.CompilerServices;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Ui;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using HarmonyLib;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// With Signal Delay on, the AUTOSTAGE gauge button travels to the craft while the console switch acts at once. The press has to set what the player saw and asked for, also when the switch changed in between.
public sealed class CommsAutoStagePressTest : AfcTest
{
    public override string Name => "afc-comms-autostage-press";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using AutoStageTestPatches.Scope patches = AutoStageTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        using CommsLinkScope comms = TestSupport.UseCommsLink();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsAutoStage", CommsDelaySupport.FarAltitudeM, CommsDelaySupport.FarRangeScale);
        if (probe == null)
            return;
        try
        {
            Program.ControlledVehicle = probe;
            comms.Rules.SignalDelay = true;
            var button = (GaugeButtonFlightComputer)RuntimeHelpers.GetUninitializedObject(typeof(GaugeButtonFlightComputer));
            button.Toggle = true;
            GameReflection.GaugeButtonFlightComputer_enumValueRef!.Invoke(button) = AfcAutoStageToggle.Enabled;

            StagingDetector.Arm(probe, true);
            button.OnReleased(null);
            t.Check("the press is on its way", InputEvents.HeldFor(probe).Count == 1 && StagingDetector.IsArmed(probe), InputEvents.HeldFor(probe).Count.ToString());
            t.Check("the button keeps its own value", GameReflection.GaugeButtonFlightComputer_enumValueRef!.Invoke(button) is AfcAutoStageToggle.Enabled);
            StagingDetector.Arm(probe, false);
            if (!CommsDelaySupport.StepUntilArrived(t, driver, probe))
                return;
            t.Check("a press that switches off does not arm a craft that is off already", !StagingDetector.IsArmed(probe));

            StagingDetector.Arm(probe, true);
            button.OnReleased(null);
            if (!CommsDelaySupport.StepUntilArrived(t, driver, probe))
                return;
            t.Check("a press alone still switches it off", !StagingDetector.IsArmed(probe));
        }
        finally
        {
            Program.ControlledVehicle = controlled;
            StagingDetector.ForgetVehicle(probe);
            VehicleSpawner.Despawn(probe);
        }
    }
}

// With Signal Delay on, FLY BURN travels while a guidance start acts at once. The Auto that arrives later counts as a takeover and ends the guidance, so a start waits until the craft has received what was sent before.
public sealed class CommsStartOrderTest : AfcTest
{
    public override string Name => "afc-comms-start-order";

    private static readonly AccessTools.FieldRef<VehicleAutopilotState> AmbientState =
        AccessTools.StaticFieldRefAccess<VehicleAutopilotState>(AccessTools.Field(typeof(GuidanceWindow), "_s"));

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        VehicleAutopilotState previousAmbient = AmbientState();
        using CommsLinkScope comms = TestSupport.UseCommsLink();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsStartOrder", CommsDelaySupport.FarAltitudeM, CommsDelaySupport.FarRangeScale);
        if (probe == null)
            return;
        try
        {
            Program.ControlledVehicle = probe;
            FlightComputer fc = probe.FlightComputer;
            Burn? burn = CommsTestSupport.QueuePlayerBurn(probe, driver);
            if (!t.Check("the planned burn is on board", burn != null && fc.BurnPlan.TryGetBurn(burn) && !CommsGate.WaitsForUpload(burn)))
                return;
            comms.Rules.SignalDelay = true;
            VehicleAutopilotState state = VehicleAutopilotState.For(probe);
            AmbientState() = state;

            BurnModeInput.FlyWithAuto(probe);
            t.Check("FLY BURN is on its way", InputEvents.HeldFor(probe).Count == 1);
            StartBoostback(probe);
            t.Check("guidance does not start ahead of the FLY press", !state.BoostbackEngagePending);
            state.BoostbackEngagePending = false;

            // What the refused start would have met.
            TestSupport.SetManualControlInputs(probe, 0.5f, engineOn: true);
            state.Engage = true;
            state.Running = true;
            state.ControlAcquired = true;
            state.AttitudeOwnership.BeginWrite(fc);
            state.AttitudeOwnership.EndWrite(fc, writesRoll: false);
            if (!CommsDelaySupport.StepUntilArrived(t, driver, probe))
                return;
            t.Check("the press selects Auto when it arrives", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            state.ArmedAtFull = true;
            GuidanceWindow.ApplyAutopilot(probe);
            t.Check("an Auto that arrives during guidance ends it", !state.Running && state.Status.Contains("STOCK AUTO"), state.Status);

            CommsTestSupport.ClearBurns(probe);
            StartBoostback(probe);
            t.Check("with nothing on its way guidance starts", state.BoostbackEngagePending);
            state.BoostbackEngagePending = false;
        }
        finally
        {
            Program.ControlledVehicle = controlled;
            VehicleAutopilotState.Remove(probe);
            AmbientState() = previousAmbient;
            VehicleControlOwnership.ReleaseAll(probe);
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
    }

    // The entry point of every page commit. Boostback only leaves its request for the next guidance step, so the test sees the start itself.
    private static void StartBoostback(Vehicle probe)
        => typeof(GuidanceWindow).GetMethod("RunCommit", BindingFlags.NonPublic | BindingFlags.Static)!.Invoke(null, [probe, GuidanceModeId.Boostback, false]);
}

internal static class CommsDelaySupport
{
    // About 0.7 s of light time, well inside the sphere of influence of the home body.
    internal const double FarAltitudeM = 2.0e8;
    internal const float FarRangeScale = 1e4f;

    private const double StepSec = 0.02;

    // Steps until the craft has received every command that was sent, and once more so that the game applies them.
    internal static bool StepUntilArrived(TestContext t, SimDriver driver, Vehicle probe)
    {
        int most = (int)(3.0 * CommandDelay.SecondsFor(probe, Universe.Rules) / StepSec) + 5;
        for (int i = 0; i < most && InputEvents.HeldFor(probe).Count > 0; i++)
            driver.Step(StepSec);
        driver.Step(StepSec);
        return t.Check("the command arrives", InputEvents.HeldFor(probe).Count == 0);
    }
}
