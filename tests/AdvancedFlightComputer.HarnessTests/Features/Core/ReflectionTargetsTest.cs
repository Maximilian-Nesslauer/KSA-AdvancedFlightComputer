using System.Reflection;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Flyby;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.HyperbolicTargets;
using AdvancedFlightComputer.Features.ManeuverTools;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.Ui.Console;
using AdvancedFlightComputer.HarnessTests.Framework;
using HarmonyLib;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// Every string-keyed handle into the game resolves against the loaded build. That covers the
// reflection keys each feature validates before it patches, the IL anchors the transpilers look
// for, the typed planner accessors, which also have to read through, and the public planner setter
// the planner key routing sits on. A game-side rename fails here instead of silently disabling a
// feature at load.
public sealed class ReflectionTargetsTest : AfcTest
{
    public override string Name => "afc-reflection-targets";

    protected override void Execute(TestContext t)
    {
        t.Check("Core keys resolve", GameReflection.ValidateCore());
        t.Check("HyperbolicTargets keys resolve", GameReflection.ValidateHyperbolicTargets());
        t.Check("MultiPass keys resolve", GameReflection.ValidateMultiPass());
        t.Check("RcsTranslation keys resolve", GameReflection.ValidateRcsTranslation());
        t.Check("AutoStage keys resolve", GameReflection.ValidateAutoStage());
        t.Check("AutoRemove keys resolve", GameReflection.ValidateAutoRemove());
        t.Check("SettingsPage keys resolve", GameReflection.ValidateSettingsPage());
        t.Check("GuidanceDiagnostics keys resolve", GameReflection.ValidateGuidanceDiagnostics());
        t.Check("Guidance keys resolve", GameReflection.ValidateGuidance());

        t.Check("BurnContextMenu.Draw anchor", Patch_BurnContextMenu_Launcher.IsAnchorPresent);
        t.Check("TransferPlanner.set_ShowPlanWindow anchor", PlannerRoute.Setter != null);
        t.Check("FindClosestApproaches anchor", Patch_FindClosestApproaches.IsAnchorPresent);
        t.Check("GameSettings.OnDrawUi PopWidgetStyle anchor", ModSettingsPage.IsAnchorPresent);
        t.Check("ModLibrary.AllParts anchor", GameReflection.ModLibrary_AllParts != null);
        t.Check("FlightComputer.SerializeSave anchor", GameReflection.FlightComputer_SerializeSave != null);
        t.Check("Program.SwapSystem anchor", GameReflection.Program_SwapSystem != null);
        t.Check("Vehicle.ToggleEnum anchor", GameReflection.Vehicle_ToggleEnum != null);
        t.Check("GaugeButtonFlightComputer.IsDisabled anchor", GameReflection.GaugeButtonFlightComputer_IsDisabled != null);
        t.Check("GaugeButtonFlightComputer.PackData anchor", GameReflection.GaugeButtonFlightComputer_PackData != null);
        t.Check("VehicleEditor.OnDrawUi anchor", GameReflection.VehicleEditor_OnDrawUi != null);
        // Without this check every kFS program could fly against AFC unseen, because KfsOwns reads false.
        t.Check("kFS control check builds", GameReflection.KfsControlsVehicle != null);
        // RcsWarpPatch binds by its attribute, so the overload it names is checked here.
        t.Check("Universe.AutoWarpTo(UniverseTime, double, bool) anchor",
            AccessTools.Method(typeof(Universe), nameof(Universe.AutoWarpTo),
                [typeof(UniverseTime), typeof(double), typeof(bool)]) != null);

        // The prefix binds only __instance, so a renamed parameter would not break it, but a changed signature means the stock hold may have changed too.
        MethodInfo? hold = GameReflection.Vehicle_HoldWithoutSignal;
        t.Check("Vehicle.HoldWithoutSignal(bool) anchor", hold != null && hold.IsPrivate && hold.ReturnType == typeof(void)
            && hold.GetParameters() is [{ Name: "quiet" }]);
        // The harness never runs Mod.OnFullyLoaded, so the shared hooks are applied here on an owner of their own.
        bool safeModeBefore = CommsGate.SafeMode;
        Harmony hooks = new("com.maxi.afc.harnesstests.reflection.signal-hold");
        try
        {
            SharedVehicleHooks.ApplyPatches(hooks);
            t.Check("the signal hold prefix is applied", hold != null && !CommsGate.SafeMode
                && Harmony.GetPatchInfo(hold)?.Prefixes.Any(p => p.owner == hooks.Id && p.PatchMethod.DeclaringType == typeof(SharedVehicleHooks)) == true);
        }
        finally
        {
            hooks.UnpatchAll(hooks.Id);
            CommsGate.SafeMode = safeModeBefore;
        }

        // Stock fills _timeUnits in its field initialiser, so a null list means the accessor did not
        // read through.
        t.Check("StockPlanner reads _timeUnits", StockPlanner.TimeUnits != null);

        bool wasInjected = AutoStageFeature.GaugeEnumInjected;
        t.Check("AfcAutoStageToggle injects into GaugeButtonFlightComputer.EnumTypes",
            AutoStageFeature.InjectGaugeEnum() && AutoStageFeature.GaugeEnumInjected);
        if (!wasInjected)
            AutoStageFeature.RemoveGaugeEnum();

        bool pilotWasInjected = HandFlying.GaugeEnumInjected;
        t.Check("AfcPilot injects into GaugeButtonFlightComputer.EnumTypes",
            HandFlying.InjectGaugeEnum() && HandFlying.GaugeEnumInjected);
        if (!pilotWasInjected)
            HandFlying.RemoveGaugeEnum();

        // Verify directional lead damping allows turn reversal and orthogonal turns at MaxLeadDeg while stopping outward lead growth.
        var leadAtMax = new Brutal.Numerics.double3(HandFlying.MaxLeadDeg * Math.PI / 180.0, 0.0, 0.0);
        var outwardDamped = HandFlying.DampLeadRate(new Brutal.Numerics.double3(0.5, 0.0, 0.0), leadAtMax, HandFlying.SoftLeadDeg, HandFlying.MaxLeadDeg);
        var reverseDamped = HandFlying.DampLeadRate(new Brutal.Numerics.double3(-0.5, 0.0, 0.0), leadAtMax, HandFlying.SoftLeadDeg, HandFlying.MaxLeadDeg);
        var orthoDamped = HandFlying.DampLeadRate(new Brutal.Numerics.double3(0.0, 0.4, 0.0), leadAtMax, HandFlying.SoftLeadDeg, HandFlying.MaxLeadDeg);
        t.Check("HandFlying DampLeadRate stops outward growth at MaxLeadDeg", Math.Abs(outwardDamped.X) < 1e-12);
        t.Check("HandFlying DampLeadRate preserves full reversal at MaxLeadDeg", Math.Abs(reverseDamped.X - (-0.5)) < 1e-12);
        t.Check("HandFlying DampLeadRate preserves orthogonal turn at MaxLeadDeg", Math.Abs(orthoDamped.Y - 0.4) < 1e-12);

        // StagingExecution clones SequenceList.ActivateNextSequence rather than patching it, and
        // nothing the compiler checks ties the clone to stock's row activation.
        t.Check("SequenceList.ActivateNextSequence activates through Part.ActivateSubtreeInStage", StockActivationPathIntact());
    }

    private static bool StockActivationPathIntact()
    {
        MethodBase? target = AccessTools.Method(typeof(SequenceList), nameof(SequenceList.ActivateNextSequence), [typeof(Vehicle)]);
        MethodInfo? activate = AccessTools.Method(typeof(Part), nameof(Part.ActivateSubtreeInStage));
        if (target == null || activate == null)
            return false;
        foreach (CodeInstruction instruction in PatchProcessor.GetOriginalInstructions(target))
        {
            if (instruction.Calls(activate))
                return true;
        }
        return false;
    }
}
