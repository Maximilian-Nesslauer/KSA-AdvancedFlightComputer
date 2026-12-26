using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.RcsTranslation;
using KSA;

namespace AdvancedFlightComputer.Features.Ui;

/// <summary>The node commands of the console, sent through the stock input buffers that InputEvents.ApplyInputEvents drains with the solvers joined.</summary>
internal static class BurnModeInput
{
    // The craft whose FLY press is still on its way under Signal Delay.
    private static readonly WeakReference<Vehicle?> _flySentTo = new(null);

    /// <summary>
    /// Flies the loaded node of the controlled craft: stock AUTO, or the RCS executor when the node resolves to RCS.
    /// Under Signal Delay the press travels to the craft like the one of the stock AUTO button, so it cannot overtake the burn it is meant for.
    /// </summary>
    public static void FlyWithAuto(Vehicle vehicle)
    {
        if (!ReferenceEquals(vehicle, Program.ControlledVehicle))
            return;
        using (CommandDelay.From(vehicle))
        {
            InputEvents.FlightComputerInputBuffer.Add(new InputEvents.FlightComputerInputData
            {
                Vehicle = vehicle,
                Toggle = false,
                EnumValue = FlightComputerBurnMode.Auto,
            });
        }
        _flySentTo.SetTarget(vehicle);
    }

    // Commands arrive in the order they were sent, so the press has arrived once nothing is held for the craft.
    private static bool FlyPressOnItsWay(Vehicle vehicle)
    {
        if (!_flySentTo.TryGetTarget(out Vehicle? sentTo) || !ReferenceEquals(sentTo, vehicle))
            return false;
        if (InputEvents.HeldFor(vehicle).Count > 0)
            return true;
        _flySentTo.SetTarget(null);
        return false;
    }

    /// <summary>
    /// Why flying a node with stock AUTO is refused, or empty. While guidance holds the craft, the Auto burn mode counts as
    /// a player takeover of the engine and releases guidance (GuidanceWindow.ApplyAutopilot), so the verb
    /// is refused instead of stopping the running mode without a word.
    /// A second press while the first one is on its way is refused too, because it would cancel the RCS burn that the first one starts.
    /// </summary>
    public static string FlyRefusal(Vehicle vehicle)
        => !CommsGate.MayCommand(vehicle, out string refusal) ? refusal
            : VehicleControlOwnership.HolderOf(vehicle) == ControlClaimant.Guidance ? "AFC: GUIDANCE"
            : FlyPressOnItsWay(vehicle) ? "FLY COMMAND IS ON ITS WAY" : "";

    /// <summary>
    /// Why flying the next node is refused, or empty. Every place that offers the verb for the next node
    /// asks this, so RCS, ORBIT, TRANSFER and the head drawer refuse the same node for the same reason.
    /// </summary>
    public static string FlyNextRefusal(Vehicle vehicle)
    {
        if (!CommsGate.MayCommand(vehicle, out string refusal))
            return refusal;
        if (SharedVehicleHooks.RcsEnabled && NextNode(vehicle) is Burn node
            && RcsExecutor.ResolveMode(vehicle, OptionsOf(vehicle, node)) == RcsExecutionMode.Rcs)
        {
            string rcs = RcsRefusal(vehicle, node);
            if (rcs.Length > 0)
                return rcs;
        }
        return FlyRefusal(vehicle);
    }

    /// <summary>
    /// The seconds left to press FLY for <paramref name="node"/>, or null when nothing presses. A craft that needs the signal refuses the press after the loss, while a burn it has accepted flies without signal.
    /// The game forecasts the signal of the controlled craft only (CommsForecast).
    /// </summary>
    public static double? SecondsToFlyBeforeLoss(Vehicle vehicle, Burn node)
    {
        if (vehicle.AuthorityWithoutSignal == ControlAuthority.Full || !CommsGate.MayCommand(vehicle))
            return null;
        UniverseTime now = Universe.GetElapsedTime();
        UniverseTime ignition = now + SecondsToIgnition(vehicle, node);
        if (CommsForecast.SignalAt(vehicle, now, ignition) != ForecastSignal.NoSignal)
            return null;
        // The signal can go and return before the outage that covers the ignition, so the last loss counts.
        UniverseTime? last = null;
        UniverseTime from = now;
        while (CommsForecast.NextChange(CommsForecastChange.Lost, from) is CommsForecastEvent lost && lost.Time <= ignition)
        {
            last = lost.Time;
            from = lost.Time + CommsForecast.RESOLUTION_SECONDS;
        }
        return last is UniverseTime loss ? (loss - now).Seconds() - CommandDelay.SecondsFor(vehicle, Universe.Rules) : null;
    }

    /// <summary>Why the RCS executor cannot fly <paramref name="node"/>, or empty. The estimate uses the current craft and the node's attitude option.</summary>
    public static string RcsRefusal(Vehicle vehicle, Burn node)
    {
        RcsExecRegistry.TryGet(vehicle.Id, out RcsExecution? exec);
        RcsBurnOptions? options = exec?.FindOptions(node.Time.Seconds(), node.DeltaVVlf.Length());
        bool rcsOnly = options?.Mode == RcsExecutionMode.Rcs;
        if (!CanTranslate(vehicle))
            return RcsRefusal(false, rcsOnly, false, 0.0, 0.0);
        bool estimates = RcsBurnPreview.TryGetEstimates(node, vehicle, vehicle.FlightComputer, exec, out RcsEstimates est, out _);
        double need = estimates ? est.RequiredPropellantKg(options?.Attitude ?? RcsAttitudeStrategy.Auto) : 0.0;
        return RcsRefusal(true, rcsOnly, estimates, need, RcsExecutor.AvailablePropellantCached(vehicle));
    }

    public static string RcsRefusal(bool canTranslate, bool rcsOnly, bool estimates, double needKg, double availableKg)
        => !canTranslate ? (rcsOnly ? "NO RCS TRANSLATION" : "NO ENGINE, NO RCS TRANSLATION")
            : estimates && needKg > availableKg ? "PROPELLANT SHORT"
            : "";

    public static bool CanTranslate(Vehicle vehicle)
        => SharedVehicleHooks.RcsEnabled && vehicle.Parts.Modules.Get<ThrusterController>().Length > 0
           && RcsExecutor.ProbeCached(vehicle).HasAnyTranslation;

    private static RcsBurnOptions? OptionsOf(Vehicle vehicle, Burn node)
    {
        RcsExecRegistry.TryGet(vehicle.Id, out RcsExecution? exec);
        return exec?.FindOptions(node.Time.Seconds(), node.DeltaVVlf.Length());
    }

    /// <summary>Sets the burn mode back to MANUAL. The node stays in the plan. A stop acts at once, also without signal or with Signal Delay on.</summary>
    public static void StopAuto(Vehicle vehicle)
    {
        if (!ReferenceEquals(vehicle, Program.ControlledVehicle))
            return;
        InputEvents.FlightComputerInputBuffer.Add(new InputEvents.FlightComputerInputData
        {
            Vehicle = vehicle,
            Toggle = false,
            EnumValue = FlightComputerBurnMode.Manual,
        });
    }

    /// <summary>Whether WARP of the stock BURN gauge works now on the controlled craft: Vehicle.IsFlightComputerDisabled holds it for a craft out of control and from the ignition on.</summary>
    public static bool WarpOffered(Vehicle vehicle)
        => ReferenceEquals(vehicle, Program.ControlledVehicle) && !vehicle.IsFlightComputerDisabled(FlightComputerAction.WarpToNextBurn);

    /// <summary>The stock warp to the ignition of the loaded burn runs now.</summary>
    public static bool WarpingToBurn(Vehicle vehicle)
        => Universe.IsAutoWarpActive && vehicle.FlightComputer.Burn is BurnTarget burn && Universe.AutoWarpTime == burn.IgnitionTime;

    /// <summary>
    /// The event of the WARP button of the stock BURN gauge. GaugeButtonFlightComputer.OnReleased sends it as a command, which needs a signal and waits for Signal Delay.
    /// Here it acts at once, because the warp only moves the time of the player and commands nothing on the craft.
    /// </summary>
    public static void ToggleWarpToBurn(Vehicle vehicle)
    {
        if (!ReferenceEquals(vehicle, Program.ControlledVehicle))
            return;
        InputEvents.FlightComputerInputBuffer.Add(new InputEvents.FlightComputerInputData
        {
            Vehicle = vehicle,
            Toggle = true,
            EnumValue = FlightComputerAction.WarpToNextBurn,
        });
    }

    /// <summary>Why deleting <paramref name="burn"/> is refused, or empty. The burn of a running program can always be deleted, because that cancels the program.</summary>
    public static string DeleteRefusal(Vehicle vehicle, Burn burn)
        => CommsGate.OfRunningProgram(vehicle, burn) ? "" : CommsGate.PlanRefusal(vehicle);

    public static void DeleteNode(Vehicle vehicle, Burn burn)
    {
        if (vehicle?.FlightComputer == null || burn == null)
            return;
        InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData
        {
            Burn = burn,
            FlightComputer = vehicle.FlightComputer,
            DeleteBurn = true,
            Autonomous = CommsGate.OfRunningProgram(vehicle, burn),
        });
    }

    /// <summary>The node the flight computer flies next, or null.</summary>
    public static Burn? NextNode(Vehicle vehicle) => vehicle?.FlightComputer?.BurnPlan.FindFirstExecutableBurn();

    /// <summary>Stock AUTO flies a loaded node, and the RCS executor does not hold it.</summary>
    public static bool StockAutoOnNode(Vehicle vehicle)
    {
        FlightComputer? fc = vehicle?.FlightComputer;
        return fc != null && fc.BurnMode == FlightComputerBurnMode.Auto && fc.Burn != null
               && VehicleControlOwnership.HolderOf(vehicle!) != ControlClaimant.RcsTranslation;
    }

    /// <summary>The seconds to the ignition of <paramref name="node"/>, which stock times half a burn before the node (FlightComputer.TimeBurn).</summary>
    public static double SecondsToIgnition(Vehicle vehicle, Burn node)
    {
        UniverseTime now = Universe.GetElapsedTime();
        return vehicle.FlightComputer?.Burn is BurnTarget loaded && StockBurnIdentity.IsLoaded(loaded, node) && !loaded.IgnitionTime.IsEndOfTime()
            ? (loaded.IgnitionTime - now).Seconds()
            : (node.Time - now).Seconds();
    }

    public static bool BurnFlies(Vehicle vehicle)
        => StockAutoOnNode(vehicle) || VehicleControlOwnership.HolderOf(vehicle) == ControlClaimant.RcsTranslation;

    public static bool ResolvesToRcs(Vehicle vehicle)
    {
        if (!SharedVehicleHooks.RcsEnabled || NextNode(vehicle) is not Burn burn)
            return false;
        RcsBurnOptions? options = OptionsOf(vehicle, burn);
        return Logic.BurnList.RcsTakes(false, options?.Mode == RcsExecutionMode.Rcs,
            RcsExecutor.ResolveMode(vehicle, options) == RcsExecutionMode.Rcs, CanTranslate(vehicle));
    }
}
