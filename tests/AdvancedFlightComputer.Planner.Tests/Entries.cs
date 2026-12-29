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
        // About as Huygens found it.
        "TITAN" => new EntryAir(b.Mu, b.Radius, b.EntryAlt, h => h < 234.0 ? 5.4 * Math.Exp(-h / 23.9) : 3e-4 * Math.Exp(-(h - 234.0) / 45.0)),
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
            ("MARS EARTH", new[] { PlanEdit.Start(system["MARS"]), PlanEdit.Make(earth, GoalChoice.LandDirect) with { Lat = 25.0, Light = LightLimit.Off } }),
            ("EARTH MOON EARTH", new[] { PlanEdit.Start(earth), PlanEdit.Make(system["MOON"], GoalChoice.Capture), PlanEdit.Make(earth, GoalChoice.LandDirect) with { Lat = 25.0, Light = LightLimit.Off } }),
            ("EARTH MARS", new[] { PlanEdit.Start(earth), PlanEdit.Make(system["MARS"], GoalChoice.LandDirect) with { Lat = 10.0, Light = LightLimit.Off } }),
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
        // A capture by air costs the trim and the raise only, aims into the window, and leaves the drag passes to the next burns.
        PlanEvent braked = PlanEdit.Make(earth, GoalChoice.Aerobrake) with { Ap = 20000.0, FinalAp = 400.0, Ship = Ship };
        var home = new MissionPlan { Events = new[] { PlanEdit.Start(system["MARS"]), braked }, Earliest = 12053.0, Window = 700.0 };
        PlanSolution engine = PlanSolver.Solve(system, home), byAir = PlanSolver.Solve(system, home.With(1, braked with { Means = Means.Air }));
        check(engine.Ok && byAir.Ok && byAir.Dv < engine.Dv - 300.0, $"aerocapture: {byAir.Dv:F0} m/s, {engine.Dv:F0} by the engine, {byAir.Failure}");
        if (byAir.Ok)
        {
            double vinf = byAir.Legs[^1].Arriving!.Value.Length;
            FlownStop pass = PlanFlight.Of(system, byAir, "TEST").Stops[^1];
            Aerocapture air = Aerocapture.Of(earth, braked with { Means = Means.Air }, vinf)!.Value;
            check(air.Ok && pass.AirAp == earth.Radius + 20000.0 && Math.Abs(pass.Pe - earth.Radius - air.Pe) < 0.1 && air.Pe > air.PeLow && air.Pe < air.PeHigh, $"the air pass aims at {pass.Pe - earth.Radius:F1} km, window {air.PeLow:F1}-{air.PeHigh:F1}");
            double error = EntryWindow.PeError(earth, Ship, vinf, pass.Pe, pass.AirAp);
            check(error > 0.4 && pass.Pe + error < earth.Radius + air.PeHigh && pass.Pe - error > earth.Radius + air.PeLow, $"an error of {error:F1} km stays in the window");
            if (verbose)
                Console.WriteLine($"  aerocapture {byAir.Dv:F0} m/s, {engine.Dv:F0} by the engine, Pe {air.Pe:F1} km of {air.PeLow:F1}-{air.PeHigh:F1}, error {error:F1} km, trim {air.TrimDv:F0} m/s");
        }
        // The burns between drag passes, from the orbit that a capture by air leaves.
        foreach ((double pe, double ap, NextKind kind, double want) in new[] { (72.0, 20000.0, NextKind.PassTrim, braked.Dip), (72.0, 390.0, NextKind.PassRaise, 390.0), (braked.Dip, 9000.0, NextKind.None, 0.0) })
        {
            double ra = earth.Radius + ap, rp = earth.Radius + pe, v = Math.Sqrt(2.0 * earth.Mu * (1.0 / ra - 1.0 / (ra + rp)));
            PlanFlight flight = PlanFlight.Of(system, byAir, "TEST");
            NextBurn next = PlanNext.Find(system, flight, new CraftState("EARTH", new V3(ra, 0.0, 0.0), new V3(0.0, v, 0.0), byAir.Stops[^1].T + 1.0), new CraftLimits(0.3, 0.002, 0.01));
            if (verbose)
                Console.WriteLine($"  {pe:F0} x {ap:F0} km: {next.Kind} {next.Dv:F1} m/s, Pe {next.PeRadius - earth.Radius:F1} {next.Why}");
            check(next.Kind == kind && (kind == NextKind.None ? next.AirPassAp == earth.Radius + 400.0 : next.Ready && Math.Abs(next.PeRadius - earth.Radius - want) < 1.0), $"{pe:F0} x {ap:F0} km: {next.Kind}, Pe {next.PeRadius - earth.Radius:F1}, {next.Why}");
        }
        Stopover(system, check, verbose);
        Titan(system, check, verbose);
        if (verbose)
            Console.WriteLine($"  entries {clock.ElapsedMilliseconds} ms");
    }

    // A capture by air has to be bearable also when the craft goes on from there.
    private static void Stopover(PlanSystem system, Action<bool, string> check, bool verbose)
    {
        PlanBody mars = system["MARS"];
        foreach (double most in new[] { 2.5, 1.0, 0.5 })
        {
            PlanEvent air = PlanEdit.Make(mars, GoalChoice.Aerobrake) with { Ap = 20000.0, Means = Means.Air, Ship = Ship with { MaxG = most } };
            var there = new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), air }, Earliest = 12053.0, Window = 800.0 };
            MissionPlan back = there.With(there.Events.Append(PlanEdit.Make(system["EARTH"], GoalChoice.Capture)));
            PlanSolution one = PlanSolver.Solve(system, there), two = PlanSolver.Solve(system, back);
            check(one.Ok && two.Ok, $"Mars by air at {most} g: {one.Failure} {two.Failure}");
            if (!one.Ok || !two.Ok)
                continue;
            foreach (PlanSolution s in new[] { one, two })
            {
                Aerocapture at = Aerocapture.Of(mars, air, s.Legs[0].Arriving!.Value.Length)!.Value;
                (PlanVerdict tone, string word) = PlanStatus.Of(system, s, 1, null);
                if (verbose)
                    Console.WriteLine($"  Mars by air at {most} g, {s.Stops.Count} events: {s.Dv:F0} m/s, v inf {s.Legs[0].Arriving!.Value.Length:F2} km/s, window {at.WindowKm:F1} km, {word}");
                check(at.Ok == (tone != PlanVerdict.Bad), $"Mars by air at {most} g: window {at.WindowKm:F1} km, but {word}");
                check(at.Ok || s.Stops[1].Penalty > 0.0, $"Mars by air at {most} g: an arrival without a window counts for nothing");
            }
            check(two.Stops[1].WindowKm > 0.0 == one.Stops[1].WindowKm > 0.0, $"Mars by air at {most} g: the way on finds a window when the last stop does");
        }
    }

    // Capture in the air of a moon, straight from the arrival and by way of an orbit about its planet.
    private static void Titan(PlanSystem system, Action<bool, string> check, bool verbose)
    {
        PlanBody titan = system["TITAN"], saturn = system["SATURN"];
        PlanEvent by = PlanEdit.Make(titan, GoalChoice.Aerobrake) with { Means = Means.Air, Ship = Ship };
        EntryWindow w = titan.Air!.For(Ship);
        foreach (double vinf in new[] { 3.0, 5.0 })
        {
            Aerocapture a = Aerocapture.Of(titan, by, vinf)!.Value;
            if (verbose)
                Console.WriteLine($"  Titan at v inf {vinf:F0}: {a.Angles.Shallow:F1}-{a.Angles.Steep:F1} deg, Pe {a.PeLow:F0}-{a.PeHigh:F0} km");
            check(a.Ok && a.Angles.Steep > 30.0 && a.PeLow > 50.0 && a.PeHigh < 500.0, $"Titan at v inf {vinf:F0}: {a.Angles.Shallow:F1}-{a.Angles.Steep:F1} deg, Pe {a.PeLow:F0}-{a.PeHigh:F0} km");
            // Both edges flown again.
            EntryWindow.Flight high = w.Fly(a.Speed, a.Angles.Shallow + 0.1, 180.0), low = w.Fly(a.Speed, a.Angles.Steep - 0.1, 0.0);
            check(high.Apoapsis <= titan.Radius + by.Ap && low.Apoapsis >= titan.Radius + by.Ap && low.MostG <= Ship.MaxG, $"Titan at v inf {vinf:F0}: the edges of the window hold");
        }
        var plan = new MissionPlan { Events = PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), by } }).Events, Earliest = 12053.0, Window = 800.0 };
        check(plan.Events.Count == 3 && PlanEdit.DirectToMoon(system, plan, 1), "Titan by air can go direct");
        PlanSolution Way(MoonPath path, bool air) => PlanSolver.Solve(system, plan.With(1, plan.Events[1] with { Moon = path }).With(2, by with { Means = air ? Means.Air : Means.Engine }));
        var ways = new (MoonPath Path, bool Air)[] { (MoonPath.Orbit, true), (MoonPath.Direct, true), (MoonPath.Best, true), (MoonPath.Best, false) };
        PlanSolution[] all = ways.AsParallel().AsOrdered().WithDegreeOfParallelism(4).Select(x => Way(x.Path, x.Air)).ToArray();
        for (int i = 0; i < all.Length; i++)
        {
            PlanSolution s = all[i];
            string name = $"Titan {ways[i].Path} {(ways[i].Air ? "by air" : "by engine")}";
            check(s.Ok, name + ": " + s.Failure);
            if (!s.Ok)
                continue;
            if (verbose)
                Console.WriteLine($"  {name}: {s.Dv:F0} m/s, v inf at Titan {s.Legs[1].Arriving!.Value.Length:F2} km/s, window {s.Stops[2].WindowKm:F0} km, {PlanStatus.Of(system, s, 2, null).Text}");
            check(ways[i].Air == s.Stops[2].WindowKm is not null, name + ": says whether it needs a window");
            if (!ways[i].Air)
                continue;
            Aerocapture a = Aerocapture.Of(titan, by, s.Legs[1].Arriving!.Value.Length)!.Value;
            FlownStop stop = PlanFlight.Of(system, s, "TEST").Stops[^1];
            check(a.Ok && stop.AirAp == titan.Radius + by.Ap && stop.Pe > titan.Radius + a.PeLow && stop.Pe < titan.Radius + a.PeHigh, $"{name}: aims at {stop.Pe - titan.Radius:F0} km, window {a.PeLow:F0}-{a.PeHigh:F0}");
            // Minutes before the air there is no time for a trim. The page still has to ask for the pass, unless the path misses the air or hits the ground.
            PlanFlight flight = PlanFlight.Of(system, s, "TEST");
            double fast = s.Legs[1].Arriving!.Value.Length;
            foreach (double off in new[] { 0.0, 8.0, -8.0, 40.0, 1500.0, -2000.0 })
            {
                double pe = stop.Pe + off, energy = fast * fast, e = 1.0 + pe * energy / titan.Mu, p = pe * (1.0 + e), r = titan.Radius + titan.EntryAlt + 300.0 + Math.Max(0.0, off);
                double nu = -Math.Acos((p / r - 1.0) / e), k = Math.Sqrt(titan.Mu / p);
                V3 x = PlanMath.Basis(stop.Normal).U, y = V3.Cross(stop.Normal, x);
                var now = new CraftState("TITAN", (x * Math.Cos(nu) + y * Math.Sin(nu)) * r, x * (-Math.Sin(nu) * k) + y * ((e + Math.Cos(nu)) * k), stop.T - 0.002);
                NextBurn next = PlanNext.Find(system, flight with { Leg = flight.Legs.Count - 1 }, now, new CraftLimits(0.3, 0.003, 0.02));
                bool meets = pe > titan.Radius && pe < titan.Radius + titan.EntryAlt;
                check((next.AirPassAp > 0.0) == meets && !next.Ready && next.Why.Contains("AEROPASS") == meets, $"{name}, {off:F0} km off with no time left: {next.Kind} {next.Why}");
            }
        }
        if (all.All(s => s.Ok))
        {
            check(all[2].Dv + all[2].Penalty <= Math.Min(all[0].Dv + all[0].Penalty, all[1].Dv + all[1].Penalty) + 1.0, "Titan by air: the cheaper way");
            check(all[2].Dv < all[3].Dv - 1000.0, $"Titan by air {all[2].Dv:F0} m/s, by engine {all[3].Dv:F0}");
        }
    }
}
