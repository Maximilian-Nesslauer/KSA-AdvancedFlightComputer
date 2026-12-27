using System.Collections.Concurrent;
using AdvancedFlightComputer.Planner.Engine;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary><see cref="PlanCheck"/> against plans whose limits were changed after the solve, and against what the solver makes of random limits.</summary>
internal static class Limits
{
    private static string Text(PlanReading r) => FormattableString.Invariant($"E{r.Event + 1} {r.Quantity.Name} {r.Value:G6} [{r.Least:G6}, {r.Most:G6}]");

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        Catches(system, check);
        Random(system, check, verbose);
    }

    // The same trajectory as the answer to other limits: each limit moved away from the value has to show, and only that one.
    private static void Catches(PlanSystem system, Action<bool, string> check)
    {
        PlanEvent From(string body) => PlanEdit.Start(system[body]);
        PlanEvent E(string body, GoalChoice goal) => PlanEdit.Make(system[body], goal);
        PlanSolution Solve(params PlanEvent[] events) => PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = events, Earliest = 12053.0, Window = 800.0 }));
        PlanEvent home = From("EARTH"), land = E("MARS", GoalChoice.LandDirect) with { Lat = 10.0, Light = LightLimit.Off };
        PlanSolution mars = Solve(home, E("MARS", GoalChoice.Capture) with { Inc = 60.0 }), stay = Solve(home, E("MARS", GoalChoice.Capture), E("EARTH", GoalChoice.Capture)), venus = Solve(home, E("VENUS", GoalChoice.Flyby), E("MARS", GoalChoice.Capture)),
            titan = Solve(home, E("SATURN", GoalChoice.Capture) with { Moon = MoonPath.Orbit }, E("TITAN", GoalChoice.Capture)), down = Solve(home, land with { SetAngles = true }), orbit = Solve(home, land with { Means = Means.Engine }),
            air = Solve(home, E("MARS", GoalChoice.Aerobrake) with { Ap = 20000.0, Means = Means.Air, Ship = Entries.Ship }), meet = Solve(home, PlanEdit.Make(system["MARS"], GoalChoice.Rendezvous, "MARS STATION"));
        foreach ((string name, PlanSolution s) in new[] { ("Mars", mars), ("Mars and back", stay), ("by Venus", venus), ("Titan", titan), ("landing", down), ("landing from orbit", orbit), ("by air", air), ("rendezvous", meet) })
            check(s.Ok && PlanCheck.Breaches(system, s).Count == 0, $"limits of {name}: {s.Failure} {string.Join(", ", PlanCheck.Breaches(system, s).Select(Text))}");

        void Moved(PlanSolution s, int at, string quantity, Func<PlanEvent, double, PlanEvent> edit)
        {
            PlanReading? was = PlanCheck.Read(system, s).FirstOrDefault(r => r.Event == at && r.Quantity.Name == quantity);
            check(was != null, quantity + " is read");
            if (was == null)
                return;
            var other = new PlanSolution { Plan = s.Plan.With(at, edit(s.Plan.Events[at], was.Value)), Legs = s.Legs, Stops = s.Stops, Dv = s.Dv };
            string found = string.Join(", ", PlanCheck.Breaches(system, other).Select(r => $"E{r.Event + 1} {r.Quantity.Name}"));
            check(found == $"E{at + 1} {quantity}", $"a moved {quantity} shows as: {found}");
        }
        Moved(mars, 0, "DEPART", (e, x) => e with { Hold = x + 1.0 });
        Moved(mars, 1, "ARRIVE", (e, x) => e with { Hold = x - 0.01 });
        Moved(mars, 1, "ARRIVE", (e, x) => e with { NoLaterThan = x - 0.01 });
        Moved(stay, 1, "STAY", (e, x) => e with { Stay = x + 0.01 });
        Moved(venus, 1, "PE ALT", (e, x) => e with { MinAlt = x + 20.0 });
        Moved(titan, 1, "TOUR PE ALT", (e, x) => e with { TourPe = x + 200.0 });
        Moved(down, 1, "ENTRY SPEED", (e, x) => e with { EntryVMax = x - 0.01 });
        Moved(down, 1, "ENTRY ANGLE", (e, x) => e with { Fpa = x + 0.1, FpaMax = x + 1.0 });
        Moved(down, 1, "SITE MISS", (e, _) => e with { Lon = e.Lon + 1.0 });
        Moved(orbit, 1, "PASS", (e, x) => e with { PassMax = x - 0.1 });
        Moved(down, 1, "SUN ELEVATION", (e, x) => e with { Light = LightLimit.Require, LstFrom = 0.0, LstTo = 24.0, SunElMin = x + 1.0 });
        Moved(down, 1, "SOLAR TIME", (e, x) => e with { Light = LightLimit.Require, LstFrom = (x + 1.0) % 24.0, LstTo = (x + 3.0) % 24.0, SunElMin = -90.0 });
        Moved(meet, 1, "RENDEZVOUS", (e, x) => e with { RdvMax = x - 0.1 });
        // A leg that starts wrong misses.
        PlanLeg leg = mars.Legs[0], off = new() { Depart = leg.Depart, Arrive = leg.Arrive, From = leg.From, To = leg.To, Velocity = leg.Velocity * 1.001, Leaving = leg.Leaving, Arriving = leg.Arriving, Mu = leg.Mu };
        check(PlanCheck.Breaches(system, new PlanSolution { Plan = mars.Plan, Legs = new[] { off }, Stops = mars.Stops }).Any(r => r.Quantity.Name == "MISS"), "a leg that starts wrong misses");
        // The lowest inclination of an arrival is above 0.
        PlanSolution low = Solve(home, E("MARS", GoalChoice.Capture) with { Inc = 0.0 });
        check(PlanCheck.Breaches(system, low) is [{ Quantity.Name: "INC", Limit: 0.0, Value: > 1.0 }] breaches && PlanStatus.Of(system, low, 1, null, breaches) is { Tone: PlanVerdict.Warn, Text: "OFF LIMIT" }, "an inclination out of reach is off its limit");
    }

    // What the solver breaks today, and why. Everything else holds.
    private static string? Known(PlanSystem system, PlanSolution s, PlanReading r)
    {
        PlanBody b = system[s.Plan.Events[r.Event].Body];
        return r.Quantity.Name switch
        {
            "ARRIVE" when b.IsMoon => "the search about the star does not see a date at a moon",
            "INC" => "moved to the nearest inclination",
            "TIME AFTER BRAKING" => "drag passes are not part of the stay",
            "ENTRY WINDOW" or "ENTRY ANGLE" when PlanStatus.Of(system, s, r.Event, null).Tone == PlanVerdict.Bad => "no window at this speed",
            "ENTRY SPEED" or "SITE MISS" or "SUN ELEVATION" or "SOLAR TIME" when PlanStatus.Of(system, s, r.Event, null).Tone == PlanVerdict.Bad => "the event says so",
            "PE ALT" or "AP ALT" when b.Sphere < 4.0 * b.Radius || s.Plan.Events[r.Event].Ap + b.Radius > 0.9 * b.Sphere => "the sphere of influence is too small",
            _ => null,
        };
    }

    private static void Random(PlanSystem system, Action<bool, string> check, bool verbose)
    {
        const int Plans = 120;
        string[] planets = { "VENUS", "MARS", "JUPITER", "SATURN" }, moons = { "MOON", "TITAN", "CALLISTO", "GANYMEDE", "DEIMOS" };
        var plans = new MissionPlan[Plans];
        var random = new Random(23);
        bool Chance(double p) => random.NextDouble() < p;
        for (int i = 0; i < Plans; i++)
        {
            MissionPlan p = new() { Events = new[] { PlanEdit.Start(system["EARTH"]) }, Earliest = 12053.0 + 3000.0 * random.NextDouble(), Window = 400.0 + 500.0 * random.NextDouble() };
            for (int k = 0, n = Chance(0.3) ? 2 : 1; k < n; k++)
            {
                string name = Chance(0.5) ? moons[random.Next(moons.Length)] : planets[random.Next(planets.Length)];
                List<GoalChoice> goals = PlanEdit.Goals(system, system[name], k == n - 1);
                p = PlanEdit.Insert(system, p, p.Events.Count, name, goals[random.Next(goals.Count)], out _) ?? p;
            }
            for (int k = 1; k < p.Events.Count; k++)
            {
                PlanEvent e = p.Events[k];
                if (e.Then is Outcome.Orbit && Chance(0.3))
                    e = e with { Inc = 180.0 * random.NextDouble() };
                if (e.MeetsAir && system[e.Body].Air != null)
                    e = e with { Ship = Entries.Ship, Means = e.Lowers && Chance(0.6) ? Means.Air : e.Means };
                if (e.Then == Outcome.Ground)
                    e = e with { Lat = 60.0 * random.NextDouble() - 30.0, Lon = 360.0 * random.NextDouble(), Light = (LightLimit)random.Next(3) };
                if (PlanEdit.IsRoot(system, p, k) && Chance(0.3))
                    e = e with { TourPe = e.Pe + 1e5 * random.NextDouble() };
                if (Chance(0.2))
                    e = e with { NoLaterThan = p.Earliest + (system[e.Body].Orbit.SemiMajor > 3e8 || system[e.Body].IsMoon && e.Body != "MOON" && e.Body != "DEIMOS" ? 3500.0 : 700.0) + 500.0 * random.NextDouble() };
                p = p.With(k, e);
            }
            plans[i] = PlanEdit.Fix(system, p);
        }
        var counts = new ConcurrentDictionary<string, int>();
        var bad = new ConcurrentBag<string>();
        int solved = 0, readings = 0;
        Parallel.ForEach(plans, new ParallelOptions { MaxDegreeOfParallelism = 4 }, p =>
        {
            PlanSolution s = PlanSolver.Solve(system, p);
            if (!s.Ok)
                return;
            Interlocked.Increment(ref solved);
            IReadOnlyList<PlanReading> all = PlanCheck.Read(system, s);
            Interlocked.Add(ref readings, all.Count);
            foreach (PlanReading r in all.Where(r => !r.Holds))
            {
                if (Known(system, s, r) is { } why)
                    counts.AddOrUpdate(r.Quantity.Name + ": " + why, 1, (_, n) => n + 1);
                else
                    bad.Add($"{string.Join(" ", p.Events.Select(e => e.Body + ":" + Program.KindOf(e)))}: {Text(r)}, {PlanStatus.Of(system, s, r.Event, null).Text}");
            }
        });
        if (verbose)
            Console.WriteLine($"  limits: {solved} of {Plans} random plans solved, {readings} readings\n    " + string.Join("\n    ", counts.OrderBy(c => c.Key).Select(c => $"{c.Value} {c.Key}")));
        check(solved > Plans * 2 / 3, $"{solved} of {Plans} random plans have a solution");
        foreach (string x in bad.OrderBy(x => x, StringComparer.Ordinal))
            check(false, "a limit is broken without a known reason: " + x);
        check(bad.IsEmpty, $"{bad.Count} unexplained limits");
    }
}
