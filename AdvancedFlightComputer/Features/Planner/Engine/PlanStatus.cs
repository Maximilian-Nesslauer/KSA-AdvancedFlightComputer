using System;
using System.Collections.Generic;
using System.Linq;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Engine;

public enum PlanVerdict { None, Good, Warn, Bad }

/// <summary>Whether each event of a solved plan holds its limits, in a word.</summary>
public static class PlanStatus
{
    /// <summary>An orbit this far off its target plane costs a burn worth a warning, deg.</summary>
    public const double PlaneLimitDeg = 0.5;
    private const double PoweredDv = 50.0;
    private const string Hot = "HEAT HIGH";

    /// <param name="breaches">What <see cref="PlanCheck"/> found.</param>
    public static (PlanVerdict Tone, string Text) Of(PlanSystem system, PlanSolution solution, int index, LaunchPlan? launch, IReadOnlyList<PlanReading>? breaches = null)
    {
        (PlanVerdict tone, string text) = Of(system, solution, index, launch);
        return (tone == PlanVerdict.Good || text == Hot) && breaches != null && breaches.Any(b => b.Event == index) ? (PlanVerdict.Warn, "OFF LIMIT") : (tone, text);
    }

    /// <summary>The climb of the lift-off picked ends after the departure.</summary>
    public static bool LateLaunch(PlanSolution solution, LaunchPlan launch)
        => launch.Best is { } best && solution.Plan.Events[0].LiftOff == LiftOff.Best && solution.Stops[0].T < best.T + PlanLaunch.AscentDays - 1e-6;

    private static (PlanVerdict Tone, string Text) Of(PlanSystem system, PlanSolution solution, int index, LaunchPlan? launch)
    {
        if (!solution.Ok)
            return (PlanVerdict.None, "--");
        PlanEvent e = solution.Plan.Events[index];
        PlanStop at = solution.Stops[index];
        if (index == 0 && e.FromSite && launch != null)
        {
            if (launch.Best is not { } best)
                return (PlanVerdict.Bad, "NO LAUNCH");
            if (!best.InLimits)
                return (PlanVerdict.Bad, "AZ LIMIT");
            if (LateLaunch(solution, launch))
                return (PlanVerdict.Bad, "LATE LAUNCH");
            if (!launch.ToCraftPlane && PlanLaunch.Misses(e, best))
                return (PlanVerdict.Warn, "INC MISSED");
            return best.OffPlaneDeg > PlaneLimitDeg ? (PlanVerdict.Warn, "OUT OF PLANE") : (PlanVerdict.Good, "GO");
        }
        if (index == 0 && !e.FromSite && e.Inc is { } inc && LeastInclination(system, solution, 0) is { } least && least > Math.Min(inc, 180.0 - inc) + 0.05)
            return (PlanVerdict.Warn, "INC LOW");
        if (at.Land is { } land)
        {
            if (!land.Ok)
                return (PlanVerdict.Bad, land.NoPass ? "NO PASS" : "OUT OF REACH");
            if (land.TooFast)
                return (PlanVerdict.Bad, "ENTRY V HIGH");
            if (!land.Lit)
                return (e.Light == LightLimit.Require ? PlanVerdict.Bad : PlanVerdict.Warn, "LIGHT OUT");
        }
        if (at.WindowKm is { } window && window < Aerocapture.ThinKm)
            return window > 0.0 ? (PlanVerdict.Warn, "THIN WINDOW") : (PlanVerdict.Bad, "NO WINDOW");
        if (PlanHeat.High(system, solution, index))
            return (PlanVerdict.Warn, Hot);
        if (e.Then == Outcome.PassOn && at.Dv > PoweredDv)
            return (PlanVerdict.Warn, "POWERED");
        return (PlanVerdict.Good, at.Land == null && at.Dv < 1.0 ? "BALLISTIC" : "GO");
    }

    /// <summary>The lowest inclination of an orbit that holds the direction the craft leaves or arrives in, deg. Null when the leg is not about the star.</summary>
    public static double? LeastInclination(PlanSystem system, PlanSolution solution, int index)
    {
        PlanLeg leg = solution.Legs[Math.Max(0, index - 1)];
        if (leg.Centre != null || (index == 0 ? leg.Leaving : leg.Arriving) is not { } v || system[solution.Plan.Events[index].Body].Craft)
            return null;
        return Math.Abs(Asin(system[solution.Plan.Events[index].Body].ToBody(v).Unit().Z)) / Deg;
    }
}
