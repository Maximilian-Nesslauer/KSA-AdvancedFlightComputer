using System.Diagnostics;
using AdvancedFlightComputer.Planner.Engine;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>The entry window of a craft, and the landings that are planned with it.</summary>
internal static class Entries
{
    public static readonly EntryCraft Ship = new(207.0, 0.35, 2.5);

    public static EntryAir? Air(PlanBody b) => b.Name switch
    {
        "EARTH" => new EntryAir(b.Mu, b.Radius, b.EntryAlt, h => 1.225 * Math.Exp(-h / 7.2)),
        "MARS" => new EntryAir(b.Mu, b.Radius, b.EntryAlt, h => 0.02 * Math.Exp(-h / 11.0)),
        _ => null,
    };

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = Flights.WithSpheres(points, Air);
        PlanBody earth = system["EARTH"];
        EntryWindow w = earth.Air!.For(Ship);
        var clock = Stopwatch.StartNew();
        // The shallow edges were found before with another integrator, from 120 km. The steep ones are of --fast-entry --window of the guidance tests, which flies the guidance with its roll rate.
        foreach ((double speed, double low, double high) in new[] { (11.0, 4.65, 5.35), (11.8, 5.05, 5.45) })
        {
            EntryAngles a = w.At(speed);
            if (verbose)
                Console.WriteLine($"  {speed:F1} km/s: {a.Shallow:F2}-{a.Steep:F2} deg, glide {a.GlideDeg:F0} deg, Pe {w.PeOf(speed, a.Shallow) - earth.Radius:F1}-{w.PeOf(speed, a.Steep) - earth.Radius:F1} km");
            check(a.Ok && Math.Abs(a.Shallow - low) < 0.2 && Math.Abs(a.Steep - high) < 0.2, $"the window at {speed:F1} km/s is {a.Shallow:F2}-{a.Steep:F2} deg, {low:F2}-{high:F2} expected");
            check(w.Fly(speed, a.Shallow + 0.05, 180.0).Stays && !w.Fly(speed, a.Shallow - 0.1, 180.0).Stays, $"at {speed:F1} km/s the shallow edge is where the lift down still holds the craft in");
            check(w.Fly(speed, a.Steep, 0.0).MostG <= Ship.MaxG, $"at {speed:F1} km/s the lift up bears the steep edge");
            check(a.GlideDeg is > 5.0 and < 120.0, $"a glide of {a.GlideDeg:F0} deg at {speed:F1} km/s");
        }
        check(!w.At(12.5).Ok, "2.5 g is too little at 12.5 km/s, because the roll to lift down takes too long");
        check(earth.Air.For(Ship with { MaxG = 3.5 }).At(12.5).Ok, "3.5 g is enough at 12.5 km/s");
        check(!earth.Air.For(Ship with { LiftToDrag = 0.0 }).At(13.0).Ok, "a craft without lift has no window at 13 km/s and 2.5 g");
        check(earth.Air.For(Ship with { MaxG = 8.0 }).At(11.0) is var hard && hard.Steep > w.At(11.0).Steep + 0.5, "a stronger craft has a wider window");
        EntryAngles orbit = w.ForOrbit(11.0, earth.Radius + 1000.0);
        check(orbit.Ok && orbit.Shallow <= w.At(11.0).Shallow + 0.05, "the window to an orbit starts no steeper than the one to the ground");

        foreach ((string name, PlanEvent[] events) in new[]
        {
            ("MARS EARTH", new[] { PlanEdit.Make(system["MARS"], PlanGoal.Depart), PlanEdit.Make(earth, PlanGoal.Land) with { Lat = 25.0, Light = LightLimit.Off } }),
            ("EARTH MOON EARTH", new[] { PlanEdit.Make(earth, PlanGoal.Depart), PlanEdit.Make(system["MOON"], PlanGoal.Capture), PlanEdit.Make(earth, PlanGoal.Land) with { Lat = 25.0, Light = LightLimit.Off } }),
            ("EARTH MARS", new[] { PlanEdit.Make(earth, PlanGoal.Depart), PlanEdit.Make(system["MARS"], PlanGoal.Land) with { Lat = 10.0, Light = LightLimit.Off } }),
        })
        {
            var plan = new MissionPlan { Events = PlanEdit.Fix(system, new MissionPlan { Events = events }).Events, Earliest = 12053.0, Window = 700.0 };
            PlanSolution typed = PlanSolver.Solve(system, plan), own = PlanSolver.Solve(system, plan.With(plan.Last, plan.Events[^1] with { Ship = Ship }));
            check(typed.Ok && own.Ok, $"{name}: {typed.Failure} {own.Failure}");
            if (!own.Ok || own.Stops[^1].Land is not { Site: { } site } land)
                continue;
            EntryAngles a = system[events[^1].Body].Air!.For(Ship).At(land.EntrySpeed);
            if (verbose)
                Console.WriteLine($"  {name}: {typed.Dv:F0} m/s typed, {own.Dv:F0} m/s own, entry {land.EntrySpeed:F2} km/s at {site.Fpa:F2} deg ({a.Shallow:F2}-{a.Steep:F2}), glide {land.Angles.Glide:F0}, ok {land.Ok}");
            check(land.Ok && land.Angles.FromCraft && site.Fpa >= a.Shallow && site.Fpa <= a.Steep, $"{name}: entry at {site.Fpa:F2} deg, window {a.Shallow:F2}-{a.Steep:F2}");
            check(own.Dv < typed.Dv + 300.0, $"{name}: {own.Dv:F0} m/s with the window, {typed.Dv:F0} without");
            FlownStop stop = PlanFlight.Of(system, own, "TEST").Stops[^1];
            EntryWindow at = system[events[^1].Body].Air!.For(Ship);
            check(stop.Entry && stop.Ship == Ship && stop.Pe < at.PeOf(land.EntrySpeed, a.Shallow) + 0.5 && stop.Pe > at.PeOf(land.EntrySpeed, a.Steep) - 0.5, $"{name}: the corrections aim into the window");
        }
        if (verbose)
            Console.WriteLine($"  entries {clock.ElapsedMilliseconds} ms");
    }
}
