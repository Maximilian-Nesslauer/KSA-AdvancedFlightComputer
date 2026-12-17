using KSA;

namespace AdvancedFlightComputer.Core;

/// <summary>
/// Where AFC's controllers take stock's burn mode and give it back. A controller that flies a craft holds the mode in Manual, because stock Auto takes the attitude near ignition and <c>Vehicle.PrepareWorker</c> clears the engine switch on every step while it is set. An Auto the hold replaced is given back when the controller lets go.
/// The writes mirror what <c>Vehicle.SetEnum</c> does for the burn mode and the navball frame, but they do not go through it, because AFC intercepts that path to start and cancel RCS burns.
/// Below full control they also skip its refusals, on purpose and only for a burn of an armed program (<see cref="ProgramAuto"/>, <see cref="GiveBackAuto"/>).
/// </summary>
internal static class StockBurnMode
{
    /// <summary>Selects Manual and returns true when the mode was Auto, so the caller knows to give it back.</summary>
    internal static bool HoldManual(Vehicle vehicle)
    {
        if (vehicle.FlightComputer.BurnMode != FlightComputerBurnMode.Auto)
            return false;
        Write(vehicle, FlightComputerBurnMode.Manual);
        return true;
    }

    /// <summary>
    /// Gives an Auto back while the mode still reads Manual and <paramref name="heldTarget"/> is still the loaded burn target. Stock writes Manual itself when a burn is loaded, unloaded or completed, and Auto on a burn the player never armed would start the stock autopilot on it.
    /// A caller that cannot keep the target, because its hold outlives a save, passes the loaded one.
    /// Stock writes Manual too when a started Auto burn finds every active engine dry, and raises <c>FlightComputer.AutoBurnStoppedOutOfPropellant</c>, after which <c>FlightComputer.RaisePendingAlerts</c> stops the warp and warns. It keeps the burn loaded when a later stage exists, and otherwise ends the burn and removes it when another burn follows. An Auto given back to such a burn would stop on the next worker step, so it is not given back: the burn stays planned in Manual and a warning says why.
    /// Only a caller that takes that stop back itself on every frame, as AutoStage does while new engines light, passes <paramref name="takesStopBack"/>.
    /// </summary>
    internal static bool GiveBackAuto(Vehicle vehicle, BurnTarget? heldTarget, bool takesStopBack = false)
    {
        FlightComputer fc = vehicle.FlightComputer;
        if (fc.BurnMode != FlightComputerBurnMode.Manual || heldTarget == null || !ReferenceEquals(fc.Burn, heldTarget)
            || !CommsGate.HasControl(vehicle))
            return false;
        // Below full control stock flies only an uploaded burn (Vehicle.HoldWithoutSignal), and the signal hold lets an armed program fly its own burn. Auto on any other burn would go back to Manual at once.
        if (!CommsGate.MayCommand(vehicle) && !MayFlyBelowFull(vehicle, fc.BurnPlan.FindFirstExecutableBurn()))
        {
            AfcAlerts.Warning(vehicle.Id + ": " + LStrings.FlightComputerTooltipBurnNotUploaded.Format(), vehicle);
            return false;
        }
        if (!takesStopBack && WouldStopAtOnce(vehicle, heldTarget))
        {
            AfcAlerts.Warning(ReferenceEquals(vehicle, Program.ControlledVehicle)
                ? LStrings.AlertAutoBurnStopped.Format()
                : LStrings.AlertAutoBurnStoppedVehicle.Format<string>(vehicle.Id), vehicle);
            return false;
        }
        Write(vehicle, FlightComputerBurnMode.Auto);
        return true;
    }

    private static bool MayFlyBelowFull(Vehicle vehicle, Burn? burn)
        => burn != null && (!CommsGate.WaitsForUpload(burn) || CommsGate.IsProgramBurn(vehicle, burn));

    /// <summary>
    /// Selects Auto for the loaded burn of an armed program, such as the next MultiPass pass or a burn of the chain to a moon.
    /// At full control this is the press of the burn mode button (<c>Vehicle.SetEnum</c>), which the RCS executor intercepts for a burn that resolves to RCS.
    /// Below full control stock refuses Auto on a burn changed without signal and on any burn without attitude control (<c>Vehicle.SetEnum</c>, <c>ControlsLockout.AlertIfNoAttitudeControl</c>), so the program selects it itself, through the RCS executor first as the button would.
    /// </summary>
    internal static void ProgramAuto(Vehicle vehicle)
    {
        if (CommsGate.MayCommand(vehicle))
        {
            vehicle.SetEnum(FlightComputerBurnMode.Auto);
            return;
        }
        if (!CommsGate.HasControl(vehicle) || vehicle.FlightComputer.Burn == null
            || !MayFlyBelowFull(vehicle, vehicle.FlightComputer.BurnPlan.FindFirstExecutableBurn()))
            return;
        bool stockMayContinue;
        using (CommsGate.ProgramPress())
            stockMayContinue = Features.RcsTranslation.RcsExecutor.OnBurnModeSetEnum(vehicle, FlightComputerBurnMode.Auto);
        if (stockMayContinue)
            Write(vehicle, FlightComputerBurnMode.Auto);
    }

    /// <summary>
    /// The propellant stop of <c>FlightComputer.ComputeControl</c>, read on the committed engine states the next worker step starts from: the flight computer has run a control step before, the burn has started or reached its ignition time, at least one engine is active, and no active engine reports propellant.
    /// Stock skips the stop in the first control step after the flight computer is created or loaded by <c>FlightComputer.DeserializeSave</c>, which is the step where <c>FlightComputer.LastControlTime</c> still has no value.
    /// </summary>
    internal static bool WouldStopAtOnce(Vehicle vehicle, BurnTarget target)
    {
        if (!vehicle.FlightComputer.LastControlTime.HasValue)
            return false;
        if (!target.Throttle.HasValue && Universe.GetElapsedTime() < target.IgnitionTime)
            return false;
        if (vehicle.Parts?.States == null
            || !ModuleStateful<EngineController, EngineControllerState, EngineControllerGlobalState, EmptyStruct>
                .TryGetFrom(vehicle.Parts.States, out var engines))
            return false;
        bool anyActive = false;
        foreach (var engine in engines.ModulesAndStates)
        {
            if (!engine.Module.IsActive)
                continue;
            if (engine.State.IsPropellantAvailable)
                return false;
            anyActive = true;
        }
        return anyActive;
    }

    // Vehicle.SetEnum pairs the mode with the navball frame, BurnBody for Auto and the vehicle region's own frame otherwise.
    private static void Write(Vehicle vehicle, FlightComputerBurnMode mode)
    {
        vehicle.SetNavBallFrame(mode == FlightComputerBurnMode.Auto
            ? VehicleReferenceFrame.BurnBody
            : vehicle.VehicleRegion.GetVehicleReferenceFrame());
        vehicle.FlightComputer.BurnMode = mode;
    }
}
