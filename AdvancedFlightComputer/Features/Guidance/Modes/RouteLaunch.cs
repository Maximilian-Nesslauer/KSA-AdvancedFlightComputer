#nullable disable

using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance.Upfg;
using AdvancedFlightComputer.Routes.Engine;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.Features.Guidance;

/// <summary>The departure of a route from TRANSFER, for the ascent to launch into a plane that holds it. The asymptote is a direction in the CCI frame of the launch body, and the time is in game seconds.</summary>
public sealed record RouteLaunchAim(double3 Asymptote, string BodyId, double DepartAtS, string Label);

// The hand-off from a route on TRANSFER to LAUNCH. It sets the plane target that a launch to a moon also sets, so the launch window, the countdown and the ascent are the same.
public static partial class GuidanceWindow
{
    /// <summary>The plane that holds the asymptote and passes over the site next, and the wait to its launch window. Null when the site never gets there.</summary>
    internal static (OrbitPlane Plane, double WaitSec)? RouteLaunchPlane(Vehicle vehicle, RouteLaunchAim aim)
    {
        Orbit orbit = vehicle.Orbit;
        if (orbit?.Parent is not { } parent || parent.Id != aim.BodyId)
            return null;
        double3 site = orbit.StateVectors.PositionCci;
        double latitude = UpfgTarget.RadToDeg(Math.Asin(Math.Clamp(site.Z / site.Length(), -1.0, 1.0)));
        (OrbitPlane first, OrbitPlane second) = DepartureAim.Planes(new Vector(aim.Asymptote.X, aim.Asymptote.Y, aim.Asymptote.Z), latitude);
        (OrbitPlane, double)? best = null;
        double soonest = double.PositiveInfinity;
        foreach (OrbitPlane plane in new[] { first, second })
        {
            // A body that does not turn gives no wait (NaN), so no window either.
            if (TryLaunchWindow(site, parent.GetAngularVelocity(), UpfgTarget.DegToRad(plane.IncDeg), UpfgTarget.DegToRad(plane.LanDeg), out double wait, out _, out _)
                && wait < soonest)
            {
                soonest = wait;
                best = (plane, wait);
            }
        }
        return best;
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
        _s.TargetId = "";
        _s.MoonTransferId = "";
        _s.MoonTransferCapture = false;
        _s.RouteLaunch = aim;
        _s.LaunchWindowTick = 0;
        GuidanceLog.Info(vehicle, $"launch plane taken from the {aim.Label}.");
    }

    /// <summary>The plane target of a route, while no target craft and no moon is picked and its departure is ahead.</summary>
    private static AscentPlaneTarget RouteLaunchTarget(Vehicle vehicle)
    {
        if (_s.RouteLaunch is not { } aim)
            return null;
        if (_s.TargetId.Length > 0 || _s.MoonTransferId.Length > 0 || SimNow() > aim.DepartAtS)
        {
            _s.RouteLaunch = null;
            return null;
        }
        return RouteLaunchPlane(vehicle, aim) is { } found
            ? new AscentPlaneTarget(found.Plane.IncDeg, found.Plane.LanDeg, _s.PeKm, _s.ApKm, aim.Label) : null;
    }

    private static void DrawRouteLaunchRow()
    {
        if (_s.RouteLaunch is not { } aim || _s.Running)
            return;
        bool clear;
        using (CommsGate.Lock(_consoleVehicle, "CLEAR"))
        using (new ImGuiDisabledScope(_s.LaunchArmed || AscentPlanBusy))
            clear = ConsoleUi.ButtonRow(aim.Label.ToUpperInvariant(), "CLEAR", "AfcRouteLaunchClear", "Launch plane from the route on TRANSFER. CLEAR frees INC and LAN.");
        if (clear && !_s.LaunchArmed && !AscentPlanBusy && !CommsGate.Refuses(_consoleVehicle))
        {
            _s.RouteLaunch = null;
            _s.PlaneTarget = null;
            _s.ChaseDriven = false;
        }
    }
}
