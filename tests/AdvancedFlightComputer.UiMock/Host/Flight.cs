using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.UiMock;

/// <summary>Flies the craft of the mock: burns in one instant, and coasts from sphere of influence to sphere of influence.</summary>
internal static class Flight
{
    private static double Now => Universe.GetElapsedTime().Days;

    // How long the clock still runs, s.
    private static double _runs;

    /// <summary>Called each frame. The clock runs for some seconds after a burn, because the planner cannot tell a cutoff from a pause while it stands still.</summary>
    public static void Frame(double seconds)
    {
        if (!(_runs > 0.0))
            return;
        _runs -= seconds;
        Universe.Clock += seconds;
    }

    /// <summary>Goes to the burn in the flight plan and flies it.</summary>
    /// <param name="share">Of the change of velocity. A sloppy burn is a few percent off.</param>
    public static void FlyBurn(Vehicle craft, double share = 1.0)
    {
        if (craft.FlightComputer.BurnPlan.Burns.FirstOrDefault() is not { } burn)
            return;
        To(craft, burn.Time.Days);
        Thrust(craft, burn, share);
        Delete(craft);
        _runs = 3.0;
    }

    /// <summary>A share of the burn, flown where the craft is now.</summary>
    public static void Thrust(Vehicle craft, Burn burn, double share)
    {
        StateVectors at = craft.Orbit.GetStateVectorsAt(Universe.GetElapsedTime());
        double3 change = burn.DeltaVVlf.Transform(at.GetVlf2ParentCci() ?? doubleQuat.Identity).Transform(craft.Parent.GetCci2Cce()) * (share / 1000.0);
        (V3 r, V3 v) = craft.Orbit.At(Now);
        craft.Orbit = new Orbit(craft.Parent, r, v + change.Planner(), Now);
    }

    public static void Delete(Vehicle craft)
    {
        craft.FlightComputer.BurnPlan.Burns.Clear();
        craft.FlightComputer.Burn = null;
    }

    /// <summary>Moves the clock on to a date, days.</summary>
    public static void To(Vehicle? craft, double end)
    {
        for (int guard = 0; craft != null && Now < end && guard < 1000000; guard++)
        {
            (V3 r, V3 v) = craft.Orbit.At(Now);
            double mu = craft.Parent.Mu / 1e9;
            // A small part of the time it takes to fall here, and never past a sphere in one step.
            double step = Math.Min(end - Now, 0.02 * Math.Sqrt(Math.Pow(r.Length, 3.0) / mu) / PlanMath.DayS);
            foreach (Celestial body in Inside(craft.Parent))
            {
                (V3 at, V3 speed) = body.Orbit.At(Now);
                double sphere = body.SphereOfInfluence / 1000.0;
                step = Math.Min(step, Math.Max(0.4 * ((r - at).Length - sphere), 0.1 * sphere) / Math.Max(1e-4, (v - speed).Length) / PlanMath.DayS);
            }
            Universe.Clock = Math.Min(end, Now + step) * PlanMath.DayS;
            Cross(craft);
        }
        Universe.Clock = Math.Max(Universe.Clock, end * PlanMath.DayS);
    }

    /// <summary>Puts the craft about the body whose sphere of influence it is in now.</summary>
    private static void Cross(Vehicle craft)
    {
        (V3 r, V3 v) = craft.Orbit.At(Now);
        if (craft.Parent is Celestial centre && 1000.0 * r.Length > centre.SphereOfInfluence)
        {
            (V3 at, V3 speed) = centre.Orbit.At(Now);
            craft.Orbit = new Orbit(centre.Parent, r + at, v + speed, Now);
            return;
        }
        foreach (Celestial body in Inside(craft.Parent))
        {
            (V3 at, V3 speed) = body.Orbit.At(Now);
            // A little inside, so that rounding does not throw it out again.
            if (1000.0 * (r - at).Length < body.SphereOfInfluence * (1.0 - 1e-6) && body.SphereOfInfluence > body.MeanRadius)
            {
                craft.Orbit = new Orbit(body, r - at, v - speed, Now);
                return;
            }
        }
    }

    private static IEnumerable<Celestial> Inside(IParentBody centre) => Universe.CurrentSystem!.All.OfType<Celestial>().Where(b => ReferenceEquals(b.Parent, centre));
}
