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
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsAutoStage", CommsDelaySupport.FarAltitudeM, CommsDelaySupport.FarRangeScale);
        if (probe == null)
            return;
        try
        {
            Program.ControlledVehicle = probe;
            comms.SignalDelay(true);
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
