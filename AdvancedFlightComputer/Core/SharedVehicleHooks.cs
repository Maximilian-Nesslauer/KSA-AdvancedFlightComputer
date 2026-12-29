using AdvancedFlightComputer.Features.AutoRemove;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Flyby;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.ManeuverTools;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.RcsTorque;
using AdvancedFlightComputer.Features.RcsTranslation;
using AdvancedFlightComputer.Features.Transfer;
using AdvancedFlightComputer.Features.Ui.Console;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using System.Reflection;
using Brutal.Logging;
using HarmonyLib;
using KSA;

namespace AdvancedFlightComputer.Core;

internal static class SharedVehicleHooks
{
    // Core remains patched when a feature fails to load. Only complete feature blocks may drive vehicles.
    internal static bool MultiPassEnabled { get; set; }
    internal static bool RcsEnabled { get; set; }
    internal static bool GuidanceEnabled { get; set; }
    internal static bool AutoStageEnabled { get; set; }
    internal static bool AutoRemoveEnabled { get; set; }

    internal static void ApplyPatches(Harmony harmony)
    {
        harmony.CreateClassProcessor(typeof(ApplySolversPatch)).Patch();
        harmony.CreateClassProcessor(typeof(PendingAlertsPatch)).Patch();
        harmony.CreateClassProcessor(typeof(DisposePatch)).Patch();
        harmony.CreateClassProcessor(typeof(SetNamePatch)).Patch();
        ApplyHoldWithoutSignalPatch(harmony);
    }

    internal static void ApplyWarpStopPatch(Harmony harmony)
        => harmony.CreateClassProcessor(typeof(WarpStopPatch)).Patch();

    // Vehicle.UpdateSignalControl calls Vehicle.HoldWithoutSignal on the main thread on every frame without signal. It releases the held keys and then, unless stock Auto flies a burn, posts MainEngineShutdown while the engine switch is on and a rate hold over a track target.
    // AFC holds stock's burn mode in Manual while its controllers fly (StockBurnMode), so that exception never covers an AFC program. The prefix gives an armed AFC program the same exception.
    // Without the patch stock would fight every armed program below full control, so CommsGate.SafeMode stops such a program at the loss of signal instead.
    private static void ApplyHoldWithoutSignalPatch(Harmony harmony)
    {
        MethodInfo? target = GameReflection.Vehicle_HoldWithoutSignal;
        try
        {
            if (target != null && target.ReturnType == typeof(void))
            {
                harmony.Patch(target, prefix: new HarmonyMethod(typeof(SharedVehicleHooks), nameof(HoldWithoutSignalPrefix)));
                CommsGate.SafeMode = false;
                return;
            }
        }
        catch (Exception ex)
        {
            CommsGate.SafeMode = true;
            DefaultCategory.Log.Warning($"[AFC] The signal hold patch failed, AFC programs stop when the craft loses full control: {ex.Message}");
            return;
        }
        CommsGate.SafeMode = true;
        DefaultCategory.Log.Warning("[AFC] Vehicle.HoldWithoutSignal was not found on this game version. AFC programs stop when the craft loses full control.");
    }

    private static bool HoldWithoutSignalPrefix(Vehicle __instance)
    {
        if (!CommsGate.ProgramHolds(__instance))
            return true;
        // Vehicle.OnKey ignores a key release without signal, so a key held at the loss would stay pressed. AFC programs write none of these inputs.
        __instance.ClearHeldPlayerInput();
        return false;
    }

    internal static void Reset()
    {
        VehicleControlOwnership.Clear();
        CommsGate.Reset();
        CommsGate.SafeMode = true;
        MultiPassEnabled = false;
        RcsEnabled = false;
        GuidanceEnabled = false;
        AutoStageEnabled = false;
        AutoRemoveEnabled = false;
    }

    internal static void TickVehicles(ReadOnlySpan<Astronomical> bodies)
    {
        // Launch clamps before staging: a craft rooted on its mount is rerooted onto its rocket before anything asks which side of a decoupler leaves, and a held
        // clamp is let go once the engines carry the rocket (LaunchClamps).
        if (LaunchClamps.Any)
        {
            double now = Universe.GetElapsedSeconds();
            foreach (Astronomical body in bodies)
            {
                if (body is not Vehicle clamped || clamped.IsDisposed)
                    continue;
                LaunchClamps.TickVehicle(clamped);
                LaunchClamps.TickRelease(clamped, now);
            }
        }

        // Staging first, so a staging that keeps an Auto burn alive has taken back the stock out-of-propellant stop before anything else reads it.
        if (AutoStageEnabled)
            StagingDetector.Evaluate();

        foreach (Astronomical body in bodies)
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed)
                continue;

            // The pass state machine reads the burn mode before the RCS driver can change it.
            if (MultiPassEnabled)
                PassCompletionPatch.TickVehicle(vehicle);
            if (RcsEnabled)
                RcsDriverPatch.TickVehicle(vehicle);
            FlybyCourse.TickVehicle(vehicle);
            CommsGate.NoteAuthority(vehicle);
        }

        // After the solvers applied, so the guard reads the alignment start of this step.
        Features.Planner.PlannerBurns.Guard();
        Features.Burns.TurnWarp.Guard();
    }

    // The end of a burn, after FlightComputer.RaisePendingAlerts has acted on it, which removes the burn only while another burn follows and the stop is not a stage-ran-dry stop. The worker raises the flags for an engine Auto burn and the RCS executor raises them for an RCS burn, so both arrive here.
    // MultiPass first, so a finished pass is advanced before AutoRemove looks at the plan.
    internal static void OnStockBurnEnded(Vehicle vehicle, in StockBurnEnd ended)
    {
        bool keptByStock = vehicle.FlightComputer.BurnPlan.TryGetBurn(ended.Burn!);
        if (MultiPassEnabled)
        {
            try
            {
                PassCompletionPatch.OnStockBurnEnded(vehicle, ended.Burn!, ended.Completed, keptByStock);
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce("stock-burn-ended-multipass:" + ex.GetType().Name,
                    $"[AFC] MultiPass threw on the end of a stock burn for '{vehicle.Id}': {ex}");
            }
        }
        // Before AutoRemove, which takes the completed burn out of the plan.
        if (ended.Completed)
        {
            FlybyCourse.OnBurnCompleted(vehicle, ended.Burn!);
            if (GuidanceEnabled)
                GuidanceWindow.OnStockBurnCompleted(vehicle, ended.Burn!);
        }
        if (AutoRemoveEnabled && ended.Completed)
        {
            try
            {
                FinishedBurnRemover.OnBurnCompleted(vehicle, ended.Burn!);
            }
            catch (Exception ex)
            {
                LogHelper.WarnOnce("stock-burn-ended-autoremove:" + ex.GetType().Name,
                    $"[AFC] AutoRemove threw on the end of a stock burn for '{vehicle.Id}': {ex}");
            }
        }
        if (ended.Completed)
            ConsoleHead.OnBurnCompleted(vehicle, ended.Burn);
    }

    internal static void OnDisposed(Vehicle vehicle)
    {
        VehicleControlOwnership.ReleaseAll(vehicle);
        CommsGate.OnVehicleDisposed(vehicle);

        // A failed feature can still have loaded entries that the save observer will persist.
        VehicleDisposePatch.Remove(vehicle);
        RcsVehicleDisposePatch.Remove(vehicle);
        KsaRcsTorqueControl.Release(vehicle);
        StagingConfig.RemoveVehicle(vehicle.Id);

        // Vehicle.Dispose has finished, so guidance releases only process resources.
        if (GuidanceEnabled)
            GuidanceWindow.ReleaseDisposedVehicle(vehicle);

        // Vehicle.Dispose leaves the part graph intact. Clear caches that can keep it reachable.
        PlannedBurnPhases.OnVehicleDisposed(vehicle);
        FlybyCourse.OnVehicleDisposed(vehicle);
        TransferSession.OnVehicleDisposed(vehicle);
        TransferFlownPlan.OnVehicleDisposed(vehicle);
        OrbitToolsPanel.OnVehicleDisposed(vehicle);
        RcsPage.OnVehicleDisposed(vehicle);
        ConsoleHead.OnVehicleDisposed(vehicle);
        MultiPassPreviewCache.OnVehicleDisposed(vehicle);
        HohmannMultiPassUI.OnVehicleDisposed(vehicle.Id);
        HohmannMultiPassPlanner.OnVehicleDisposed(vehicle.Id);
        StagingDetector.ForgetVehicle(vehicle);
    }

    // Program.PrepareFrame joins the workers before this call, then drains input events, then lets FlightComputer.RaisePendingAlerts end the burns the workers or the RCS executor finished or stopped.
    // The prefix runs before the worker results overwrite the burn state the staging detector compares against.
    [HarmonyPatch(typeof(Universe), nameof(Universe.ApplyVehicleSolvers), new Type[0])]
    private static class ApplySolversPatch
    {
        static void Prefix()
        {
            if (AutoStageEnabled)
                StagingDetector.Sample();
        }

        static void Postfix() => TickVehicles(LoadedVehicles.All);
    }

    // FlightComputer.RaisePendingAlerts clears the completion and propellant-stop flags and runs FlightComputer.EndAutoBurn, which removes the loaded burn only while more than one burn is planned.
    // A propellant stop with a later stage (FlightComputer.AutoBurnStageRanDry) returns before FlightComputer.EndAutoBurn, so stock keeps that burn loaded, stops the warp and warns.
    // The prefix records which burn the flags refer to before they are cleared, and the postfix sees whether stock kept that burn.
    [HarmonyPatch(typeof(FlightComputer), nameof(FlightComputer.RaisePendingAlerts), new[] { typeof(Vehicle) })]
    private static class PendingAlertsPatch
    {
        static void Prefix(FlightComputer __instance, out StockBurnEnd __state)
            => __state = MultiPassEnabled || AutoRemoveEnabled || GuidanceEnabled || FlybyCourse.Watching ? StockBurnEnd.Capture(__instance) : default;

        static void Postfix(Vehicle vehicle, StockBurnEnd __state)
        {
            if (__state.Burn != null && !vehicle.IsDisposed)
                OnStockBurnEnded(vehicle, in __state);
        }
    }

    // CommsWarpStop takes every burn in Manual for one the player flies by hand, stops the warp before a signal loss that covers it and advises Auto.
    // An armed RCS burn holds Manual and flies without signal, and Auto would cancel it. In safe mode it does stop at the loss, so the warning stays.
    [HarmonyPatch(typeof(CommsWarpStop), nameof(CommsWarpStop.Update), new[] { typeof(Vehicle), typeof(UniverseTime) })]
    private static class WarpStopPatch
    {
        static bool Prefix(Vehicle? flown) => flown == null || CommsGate.SafeMode || !RcsExecutor.IsActive(flown);
    }

    // Move ID-keyed state while keeping the execution objects and their pending cleanup.
    internal static void OnRenamed(Vehicle vehicle, string oldId)
    {
        VehicleControlOwnership.NoteRename(vehicle);

        // A failed feature can still have loaded entries that the save observer will persist.
        RcsExecRegistry.RenameVehicle(oldId, vehicle.Id);
        MultiPassRegistry.RenameVehicle(oldId, vehicle.Id);
        PlannerBurns.RenameVehicle(oldId, vehicle.Id);
        StagingConfig.RenameVehicle(oldId, vehicle.Id);
        HohmannMultiPassUI.OnVehicleDisposed(oldId);
        HohmannMultiPassPlanner.OnVehicleDisposed(oldId);
    }

    // Vehicle.Dispose() delegates to Dispose(bool), and EVA boarding calls the bool overload directly.
    [HarmonyPatch(typeof(Vehicle), nameof(Vehicle.Dispose), new[] { typeof(bool) })]
    private static class DisposePatch
    {
        static void Postfix(Vehicle __instance) => OnDisposed(__instance);
    }

    // A refused name leaves the vehicle unchanged, so it must not move registry entries.
    [HarmonyPatch(typeof(Vehicle), nameof(Vehicle.SetName))]
    private static class SetNamePatch
    {
        static void Prefix(Vehicle __instance, out string __state) => __state = __instance.Id;

        static void Postfix(Vehicle __instance, bool __result, string __state)
        {
            if (__result)
                OnRenamed(__instance, __state);
        }
    }
}

/// <summary>
/// The planned burn an engine Auto burn or an RCS burn ended on, taken before <c>FlightComputer.RaisePendingAlerts</c> clears the flags.
/// <see cref="Completed"/> separates <c>FlightComputer.AutoBurnCompleted</c>, the burn delivered its delta-V, from <c>FlightComputer.AutoBurnStoppedOutOfPropellant</c>, every active engine or RCS thruster ran dry.
/// </summary>
internal readonly struct StockBurnEnd(Burn? burn, bool completed)
{
    public Burn? Burn { get; } = burn;
    public bool Completed { get; } = completed;

    // The worker raises a flag only in Auto and drops the mode to Manual with it, and the RCS executor holds Manual while it flies, so one frame raises at most one of them.
    // The flags belong to FlightComputer.LoadedFrom, which is the burn FlightComputer.EndAutoBurn removes. An earlier burn can be first in the plan while the loaded one is underway.
    // It also has to have been flown, because FlightComputer.RemoveBurn loads the next burn's fresh target in the frame it removes a finished burn, and a flag raised for the removed burn must not be assigned to the burn that follows it.
    // A fresh target from BurnTarget.CreateFromBurn has no start time, no accumulated delta-V and its ignition time at the end of time. FlightComputer.UpdateBurnTarget times the loaded target in every control step and the RCS executor writes its own ignition time, so a target that raised a flag has at least one of them.
    // The ignition time is the one that tells a stop at ignition before any thrust, which leaves the other two empty.
    public static StockBurnEnd Capture(FlightComputer fc)
    {
        if (!fc.AutoBurnCompleted && !fc.AutoBurnStoppedOutOfPropellant)
            return default;
        BurnTarget? loaded = fc.Burn;
        if (loaded == null
            || (!loaded.StartedAt.HasValue && loaded.DeltaVAccumCci == Brutal.Numerics.float3.Zero && loaded.IgnitionTime.IsEndOfTime()))
            return default;
        Burn? burn = fc.LoadedFrom;
        return StockBurnIdentity.IsLoaded(loaded, burn) ? new StockBurnEnd(burn, fc.AutoBurnCompleted) : default;
    }
}
