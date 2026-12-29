using System;

namespace AdvancedFlightComputer.Planner.Engine;

/// <summary>How hot the craft gets in the air of an event. It is there to warn, and changes no plan.</summary>
public static class PlanHeat
{
    /// <summary>The peak heating at an event, kW/m^2, or null where the craft meets no air or has no way through it. The first call flies the pass, and the stop keeps the answer.</summary>
    public static double? Of(PlanSystem system, PlanSolution s, int index)
    {
        if (!s.Ok || index < 1)
            return null;
        PlanStop at = s.Stops[index];
        // The solver may have picked another apoapsis than the event names, or the engine.
        if (at.Flown(s.Plan.Events[index]) is not { MeetsAir: true, Ship: { } ship } e || system[e.Body] is not { Air: { } air } b)
            return null;
        if (double.IsNaN(at.Heat))
            at.Heat = Peak(b, air.For(ship), e, at, s.Legs[index - 1].Arriving?.Length ?? 0.0);
        return at.Heat > 0.0 ? at.Heat / Math.Sqrt(ship.Nose) : null;
    }

    /// <summary>The heating is over the limit of entry guidance.</summary>
    public static bool High(PlanSystem system, PlanSolution s, int index) => s.Ok && s.Plan.Events[index].Ship is { MaxHeat: > 0.0 } ship && Of(system, s, index) > ship.MaxHeat;

    // With a nose of 1 m, or 0 without a way through the air.
    private static double Peak(PlanBody b, EntryWindow w, PlanEvent e, PlanStop at, double far)
    {
        if (at.Land is { } land)
        {
            if (!land.Ok || land.Site is not { } site)
                return 0.0;
            double top = b.Radius + b.EntryAlt;
            return land.Orbit?.Pass is { } pass ? w.PeakHeat(Math.Sqrt(2.0 * b.Mu * (1.0 / top - 1.0 / (pass.FromRadius + pass.ToRadius))), pass.Fpa) : w.PeakHeat(land.EntrySpeed, site.Fpa);
        }
        if (PlanAir.Passes(b, e))
            return at.WindowKm > 0.0 ? w.PeakHeat(w.TopSpeed(far), w.AngleOf(w.TopSpeed(far), at.PeRadius), leaves: at.Air.Length) : 0.0;
        if (Aerocapture.Of(b, e, far) is { } capture)
            return capture.Ok ? w.PeakHeat(capture.Speed, w.AngleOf(capture.Speed, b.Radius + capture.Pe), b.Radius + e.Ap) : 0.0;
        // Drag passes start at the periapsis of the capture burn, at the speed of the arrival.
        return e.Lowers && e.Dip < b.EntryAlt ? EntryWindow.Heating(b.Air!.Density(e.Dip), Math.Sqrt(far * far + 2.0 * b.Mu / (b.Radius + e.Dip)), 1.0) : 0.0;
    }
}
