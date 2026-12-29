#nullable disable

using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using KSA;

namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>The launch of a plan from TRANSFER, for the ascent to fly at the lift-off picked there. The departure is in game seconds.</summary>
public sealed record RouteLaunchAim(string BodyId, double DepartAtS, string Label, LiftOffPick Pick);

/// <summary>A lift-off as planned: the plane, the ignition in game seconds, the height of the round parking orbit, and the craft to meet, or empty.</summary>
public sealed record LiftOffPick(double IncDeg, double LanDeg, double LiftOffAtS, double ParkKm, string TargetId);

// The hand-off from a plan on TRANSFER to LAUNCH. It sets the plane target that a launch to a moon also sets, so the launch window, the countdown and the ascent are the same.
public static partial class GuidanceWindow
{
    /// <summary>The ignition that the plan on LAUNCH asks for, game seconds, or null.</summary>
    private static double? PlannedLiftOff => _s.RouteLaunch is { Pick: var pick } && _s.MoonTransferId.Length == 0 && _s.TargetId == pick.TargetId ? pick.LiftOffAtS : null;

    /// <summary>The craft waits for its lift-off or climbs.</summary>
    internal static bool Launching(Vehicle vehicle)
    {
        Use(vehicle);
        return _s.Running || _s.LaunchArmed || _s.ConvexLaunchPending;
    }

    /// <summary>Why the launch for a plan can't be armed, or empty.</summary>
    private static string RouteLaunchHeld()
    {
        if (_s.RouteLaunch is not { } aim)
            return "";
        if (SimNow() > aim.DepartAtS)
            return Ui.Logic.RouteText.DeparturePassed;
        if (double.IsNaN(_s.LaunchTargetTime))
            return Ui.Logic.RouteText.NoWindow;
        return _s.LaunchTargetTime > aim.DepartAtS ? Ui.Logic.RouteText.LaunchTooLate : "";
    }

    /// <summary>Why LAUNCH can't take a route now, or empty.</summary>
    internal static string RouteLaunchRefusal(Vehicle vehicle)
    {
        if (!SharedVehicleHooks.GuidanceEnabled)
            return "GUIDANCE UNAVAILABLE";
        if (!ReferenceEquals(vehicle, Program.ControlledVehicle))
            return "NOT THE CONTROLLED CRAFT";
        Use(vehicle);
        if (_s.Running || _s.LaunchArmed || AscentPlanBusy)
            return "LAUNCH IS ALREADY SET";
        return _s.MoonChain != MoonChainStage.Idle ? "THEN IS RUNNING" : CommsGate.Refusal(vehicle);
    }

    internal static void SetRouteLaunch(Vehicle vehicle, RouteLaunchAim aim)
    {
        if (RouteLaunchRefusal(vehicle).Length > 0)
            return;
        // The chase of a craft copies its argument of periapsis, which means nothing in another plane.
        if (_s.TargetId.Length > 0)
            _s.ArgPeFixed = false;
        LiftOffPick pick = aim.Pick;
        _s.TargetId = pick.TargetId;
        _s.MoonTransferId = "";
        _s.MoonTransferCapture = false;
        _s.RouteLaunch = aim;
        _s.LaunchWindowTick = 0;
        _s.LaunchTargetTime = double.NaN;
        // The chase orbit lies the offset below the target, so this puts it at the height of the plan.
        if (pick.TargetId.Length > 0 && FindVehicleById(pick.TargetId, vehicle)?.Orbit is { } meets && meets.Parent is { } parent && meets.IsBound())
            _s.ChaseOffsetKm = Math.Round(((meets.Periapsis + meets.Apoapsis) / 2.0 - parent.MeanRadius) / 1000.0 - pick.ParkKm, 1);
        GuidanceLog.Info(vehicle, $"launch taken from the {aim.Label}: ignition in {pick.LiftOffAtS - SimNow():F0} s, inc {pick.IncDeg:F2} deg, LAN {pick.LanDeg:F2} deg, {pick.ParkKm:F0} km{(pick.TargetId.Length > 0 ? ", target " + pick.TargetId : "")}.");
    }

    /// <summary>The plane target of a plan, while no other target craft and no moon is picked. Picking one drops the plan.</summary>
    private static AscentPlaneTarget RouteLaunchTarget(Vehicle vehicle)
    {
        if (_s.RouteLaunch is not { } aim)
            return null;
        // The player picked something else. A departure that has passed stays, and LAUNCH says so.
        if (_s.TargetId != aim.Pick.TargetId || _s.MoonTransferId.Length > 0)
        {
            _s.RouteLaunch = null;
            return null;
        }
        // The craft to meet has the plane.
        if (_s.TargetId.Length > 0)
            return null;
        LiftOffPick pick = aim.Pick;
        return vehicle.Orbit?.Parent?.Id == aim.BodyId ? new AscentPlaneTarget(pick.IncDeg, pick.LanDeg, pick.ParkKm, pick.ParkKm, aim.Label) : null;
    }

    private static void DrawRouteLaunchRow()
    {
        if (_s.RouteLaunch is not { } aim || _s.Running)
            return;
        bool clear;
        using (CommsGate.Lock(_consoleVehicle, "CLEAR"))
        using (new ImGuiDisabledScope(_s.LaunchArmed || AscentPlanBusy))
            clear = ConsoleUi.ButtonRow(aim.Label.ToUpperInvariant(), "CLEAR", "AfcRouteLaunchClear", "Lift-off of the plan on TRANSFER. CLEAR frees the time and the orbit.");
        if (RouteLaunchHeld() is { Length: > 0 } held && !_s.LaunchArmed && !_s.ConvexLaunchPending)
            ConsoleUi.WarningWrapped(held);
        if (clear && !_s.LaunchArmed && !AscentPlanBusy && !CommsGate.Refuses(_consoleVehicle))
        {
            _s.TargetId = "";
            _s.RouteLaunch = null;
            _s.PlaneTarget = null;
            _s.ChaseDriven = false;
            _s.LaunchTargetTime = double.NaN;
        }
    }
}
