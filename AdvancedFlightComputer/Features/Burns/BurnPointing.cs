using System;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Ui.Logic;
using KSA;

namespace AdvancedFlightComputer.Features.Burns;

/// <summary>
/// Whether stock AUTO can turn a craft to the burn attitude with RCS. It reads the values that FlightComputer.ComputeControl
/// left from the last physics step of the craft, so a craft that was just built or staged needs one step first.
/// </summary>
internal static class BurnPointing
{
    /// <summary>The warning for the next node of <paramref name="craft"/> before stock AUTO flies it, or none.</summary>
    public static PointingCheck CheckNextNode(Vehicle craft)
    {
        FlightComputer? computer = craft.FlightComputer;
        if (computer == null || computer.BurnPlan.FindFirstExecutableBurn() == null)
            return PointingCheck.None;
        return Check(computer);
    }

    public static PointingCheck Check(FlightComputer computer)
    {
        // Before ignition FlightComputer.UpdateTvcParams gives an unlit engine no torque, so
        // FlightComputer.UpdateActiveControlSystems leaves pitch and yaw to RCS or to nothing.
        AttitudeControlSystem pitch = computer.ActiveControlSystem.Y;
        AttitudeControlSystem yaw = computer.ActiveControlSystem.Z;
        bool gimbalSteers = pitch == AttitudeControlSystem.Tvc || yaw == AttitudeControlSystem.Tvc;
        bool rcs = pitch == AttitudeControlSystem.Rcs && yaw == AttitudeControlSystem.Rcs;
        return BurnTurnRules.Classify(gimbalSteers, rcs, computer.RCSMode != FlightComputerRCSMode.Enabled, computer.AngleDeadband,
            RestingStallEdge(computer));
    }

    /// <summary>The largest pitch or yaw error, in radians, at which stock leaves a craft at rest unturned toward a burn attitude.</summary>
    public static double RestingStallEdge(FlightComputer computer)
        => Math.Max(BurnTurnRules.StallEdge(computer.AngleDeadband, computer.RateBit.Y, computer.RcsTorqueAuthority.Y),
            BurnTurnRules.StallEdge(computer.AngleDeadband, computer.RateBit.Z, computer.RcsTorqueAuthority.Z));
}
