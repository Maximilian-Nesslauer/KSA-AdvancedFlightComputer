namespace AdvancedFlightComputer.Features.LandingSites;

/// <summary>
/// A catch probe's deadline on the solve worker (GuidanceWindow.TryDispatchStandbyCatchProbe): its wall-clock budget, and a cancel the main thread sets when the
/// hand-over gives the craft to touchdown guidance (GuidanceWindow.PromoteSixDofStandby). The probe asks Late before each SCvx iteration and gives up when it is, so a
/// cancelled probe hands the worker back within one iteration and the plan flown re-solves on its own cadence from then on.
///  WHY (2026-11-29 19:24): the probe after the hand-over took the worker for 5.2 s, the plan flown went 7.2 s stale and drifted 21 m, a cold restart never converged
///  through the flip and the ship lit 48 m off. The plan being flown must keep re-solving every cycle: no probe ever runs in place of its re-solves.
/// </summary>
internal sealed class CatchProbeDeadline
{
    private volatile bool _cancelled;

    public CatchProbeDeadline(double wallBudgetS) => WallBudgetS = wallBudgetS;

    /// <summary>The wall time the probe may take, s.</summary>
    public double WallBudgetS { get; }

    /// <summary>Whether the hand-over (or anything else) has cancelled it.</summary>
    public bool Cancelled => _cancelled;

    /// <summary>From the main thread: the probe gives up at its next iteration.</summary>
    public void Cancel() => _cancelled = true;

    /// <summary>From the worker, before each iteration: true once cancelled or <paramref name="elapsedWallS"/> is past the budget.</summary>
    public bool Late(double elapsedWallS) => _cancelled || !(elapsedWallS <= WallBudgetS);
}

/// <summary>The catch probe on the standby's sizing (GuidanceWindow.TryDispatchStandbyCatchProbe), as a pure rule for the checks.</summary>
internal static class CatchProbeSchedule
{
    /// <summary>
    /// The wall time a catch probe on the standby may hold the worker, s: the least of
    ///  - THE COAST: the time to the ignition, the sooner of the standby plan's own (<paramref name="planIgnitionInS"/>) and the seed's (<paramref name="seedCoastS"/>),
    ///    less the hand-over's lead before it (<paramref name="leadS"/>) and the ignition lock (<paramref name="lockS"/>), so the probe lands before the hand-over is due;
    ///  - THE STANDBY'S READINESS: the plan age the handing-over mode still takes (<paramref name="readyAgeS"/>, BellyflopHandoverPlanAgeS, or the standby's own
    ///    SixDofStandbyMaxPlanAgeS for any other mode) less the plan's age at dispatch (<paramref name="planAgeS"/>) and one re-solve after the probe lands
    ///    (<paramref name="resolveWallS"/>, measured), so the standby's plan is never too old for its hand-over and backstops while the probe holds the worker;
    /// in sim time, then to wall time at <paramref name="simPerWall"/>. NaN or less than one seed's measured wall time: the probe is not dispatched.
    /// </summary>
    public static double StandbyWallBudgetS(double planIgnitionInS, double seedCoastS, double leadS, double lockS, double planAgeS, double readyAgeS,
                                            double resolveWallS, double simPerWall)
    {
        double k = Math.Max(simPerWall, 1e-3);
        double coastSim = Math.Min(planIgnitionInS, seedCoastS) - Math.Max(leadS, 0.0) - Math.Max(lockS, 0.0);
        double freshSim = readyAgeS - Math.Max(planAgeS, 0.0) - Math.Max(resolveWallS, 0.0) * k;
        return Math.Min(coastSim, freshSim) / k;
    }
}
