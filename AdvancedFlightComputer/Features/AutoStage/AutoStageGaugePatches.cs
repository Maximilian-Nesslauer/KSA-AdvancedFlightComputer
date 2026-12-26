using System.Reflection;
using AdvancedFlightComputer.Core;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace AdvancedFlightComputer.Features.AutoStage;

internal static class AutoStageGaugePatches
{
    [HarmonyPatch(typeof(Vehicle), nameof(Vehicle.ToggleEnum), new[] { typeof(Enum) })]
    internal static class TogglePatch
    {
        static bool Prefix(Vehicle __instance, Enum? enumValue)
        {
            if (enumValue is not AfcAutoStageToggle press)
                return true;
            bool armed = StagingDetector.IsArmed(__instance);
            bool arm = press == AfcAutoStageToggle.Enabled ? !armed : press == AfcAutoStageToggle.Arm;
            if (arm == armed)
                return false;
            // Arming is a new command, so it needs full control with the stock alert. Without signal the gauge button never gets here, because GaugeButtonFlightComputer.OnReleased drops the press.
            if (arm && !CommsGate.MayCommand(__instance))
            {
                FlightComputer fc = __instance.FlightComputer;
                Vehicle.ControlsLockout.Create(Universe.GetSimulationSpeed(), fc.AttitudeMode, fc.BurnMode, __instance.Authority, __instance.Id)
                    .AlertIfNoFullControl("auto stage");
                return false;
            }
            StagingDetector.Arm(__instance, arm);
            return false;
        }
    }

    // KittenEva's override forwards anything that is not a KittenEvaAction to base, so this still answers for an EVA kitten.
    [HarmonyPatch]
    internal static class IsSetPatch
    {
        static MethodBase TargetMethod() => GameReflection.Vehicle_IsSet_Enum!;

        static bool Prefix(Vehicle __instance, Enum value, ref bool __result)
        {
            if (value is not AfcAutoStageToggle)
                return true;
            __result = StagingDetector.IsArmed(__instance);
            return false;
        }
    }

    // KittenEva's override answers "disabled" for everything but its own actions without calling base, which is the wanted answer: an EVA kitten draws no engine panel.
    [HarmonyPatch]
    internal static class IsDisabledPatch
    {
        static MethodBase TargetMethod() => GameReflection.Vehicle_IsFlightComputerDisabled_Enum!;

        static bool Prefix(Vehicle __instance, Enum value, ref bool __result)
        {
            if (value is not AfcAutoStageToggle)
                return true;
            __result = IsToggleDisabled(__instance);
            return false;
        }
    }

    // The gauge button reaches IsSet<T> and IsFlightComputerDisabled<T> through generic calls that do not always run the patched bodies above, and stock then answers "never lit".
    // So the button itself is answered as well, the same way RcsGaugePatches answers the Auto burn button.
    [HarmonyPatch(typeof(GaugeButtonFlightComputer), nameof(GaugeButtonFlightComputer.OnReleased), new[] { typeof(SoundReference) })]
    internal static class ButtonReleasedPatch
    {
        static void Prefix(GaugeButtonFlightComputer __instance, out bool __state)
        {
            __state = IsAutoStageButton(__instance) && Program.ControlledVehicle != null;
            if (__state)
                GameReflection.GaugeButtonFlightComputer_enumValueRef!.Invoke(__instance)
                    = StagingDetector.IsArmed(Program.ControlledVehicle!) ? AfcAutoStageToggle.Disarm : AfcAutoStageToggle.Arm;
        }

        static void Finalizer(GaugeButtonFlightComputer __instance, bool __state)
        {
            if (__state)
                GameReflection.GaugeButtonFlightComputer_enumValueRef!.Invoke(__instance) = AfcAutoStageToggle.Enabled;
        }
    }

    [HarmonyPatch(typeof(GaugeButtonFlightComputer), nameof(GaugeButtonFlightComputer.IsDisabled), new Type[0])]
    internal static class ButtonIsDisabledPatch
    {
        static void Postfix(GaugeButtonFlightComputer __instance, ref bool __result)
        {
            if (IsAutoStageButton(__instance) && Program.ControlledVehicle is { } vehicle && vehicle is not KittenEva)
                __result = IsToggleDisabled(vehicle);
        }
    }

    [HarmonyPatch(typeof(GaugeButtonFlightComputer), nameof(GaugeButtonFlightComputer.PackData), new Type[0])]
    internal static class ButtonPackDataPatch
    {
        // Bit 0 is clicked, bit 1 lit, bit 2 disabled and bit 3 enabled, as stock packs them. Stock already folds its own disabled answer into bit 0.
        static void Postfix(GaugeButtonFlightComputer __instance, ref uint2 __result)
        {
            if (!IsAutoStageButton(__instance) || Program.ControlledVehicle is not { } vehicle || vehicle is KittenEva)
                return;
            bool disabled = IsToggleDisabled(vehicle);
            uint bits = disabled ? 0b0100u : (__result.X & 0b0001u) | 0b1000u;
            if (StagingDetector.IsArmed(vehicle))
                bits |= 0b0010u;
            __result = new uint2(bits, __result.Y);
        }
    }

    // Vehicle.HoveredEnum answers no AFC enum, so the stock red reason of a refused flight computer button is drawn here while arming is refused.
    [HarmonyPatch(typeof(GaugeButtonFlightComputer), nameof(GaugeButtonFlightComputer.OnHovered), new[] { typeof(SoundReference) })]
    internal static class ButtonHoveredPatch
    {
        static void Postfix(GaugeButtonFlightComputer __instance)
        {
            if (IsAutoStageButton(__instance) && Program.ControlledVehicle is { } vehicle && vehicle is not KittenEva
                && !StagingDetector.IsArmed(vehicle) && !CommsGate.MayCommand(vehicle))
                ImGuiHelper.DrawTooltip(vehicle.NoFullControlTooltip, Brutal.ImGuiApi.ImColor8.Red);
        }
    }

    private static bool IsAutoStageButton(GaugeButtonFlightComputer button) =>
        GameReflection.GaugeButtonFlightComputer_enumValueRef?.Invoke(button) is AfcAutoStageToggle;

    // Stays enabled while armed, so the player can switch it off, while a pure jettison row is pending, which is what the spent-stage drop stages,
    // and while a stock fairing row waits for a release of its own, which only an armed craft performs.
    // The jettison rebuild runs from the draw pass while solvers are queued; that is safe because the worker path snapshots PartTree.Parts itself and never reads the lazy Sequence.Parts cache.
    // An unarmed switch is disabled without full control, because arming is a new command.
    private static bool IsToggleDisabled(Vehicle vehicle) =>
        !StagingDetector.IsArmed(vehicle)
        && (!CommsGate.MayCommand(vehicle)
            || (!StagingHelpers.HasNextEngineSequence(vehicle)
                && !(StagingConfig.DropSpentStages
                     && JettisonAnalysis.GetPendingJettison(vehicle, StagingDetector.StateOf(vehicle)) != null)
                && !FairingJettison.Rows(vehicle, StagingDetector.StateOf(vehicle)).Any(row => !row.Mixed)));
}
