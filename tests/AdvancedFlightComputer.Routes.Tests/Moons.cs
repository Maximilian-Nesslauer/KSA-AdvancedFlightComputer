using System.Diagnostics;
using System.Text.Json;
using AdvancedFlightComputer.Planner.Engine;
using AdvancedFlightComputer.Routes.Engine;

/// <summary>A search that knows the price of the way on to a moon against one that captures at its planet and counts the moon afterwards.</summary>
internal static class Moons
{
    private const double Day = 86400.0, Other = 0.35;

    public static void Run()
    {
        using JsonDocument file = JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "mockup.json")));
        PlanSystem plan = MockupSystem.Read(file.RootElement);
        PlanBody[] planets = [.. new[] { "MERCURY", "VENUS", "EARTH", "MARS", "JUPITER", "SATURN" }.Select(name => plan[name])];
        double sun = file.RootElement.GetProperty("mu").GetDouble();
        var cases = from moon in new[] { "TITAN", "ENCELADUS", "IAPETUS", "EUROPA", "CALLISTO", "PHOBOS" } from start in new[] { 12053.0, 15000.0 } select (moon, start);
        var lines = new System.Collections.Concurrent.ConcurrentBag<string>();
        Parallel.ForEach(cases, new ParallelOptions { MaxDegreeOfParallelism = 6 }, c =>
        {
            PlanBody moon = plan[c.moon], planet = moon.Parent!;
            using RouteSystem system = RouteSystem.Create(sun * 1e9, new Vector(0, 0, 1), planets.Select(b =>
            {
                (V3 r, V3 v) = b.Orbit.At(c.start);
                return new RouteBody(b.Name, new Vector(r.X, r.Y, r.Z) * 1e3, new Vector(v.X, v.Y, v.Z) * 1e3, b.Period * Day, b.Mu * 1e9, b.Radius * 1e3, (b.Radius + b.LowAlt) * 1e3, b.Sphere * 1e3);
            }).ToArray());
            int to = Array.IndexOf(planets, planet);
            RouteDefaults ranges = RouteDefaults.For(sun * 1e9, planets[2].Period * Day, planet.Period * Day);
            var plain = new RouteProblem
            {
                From = 2, To = to, MaxFlybys = 2, LaunchStart = 0.0, LaunchEnd = ranges.LaunchWindow, MaxLegTime = ranges.MaxLegTime, Step = ranges.Step,
                CaptureOrbit = RouteDefaults.LooseCapture((planet.Radius + planet.LowAlt) * 1e3, planet.Sphere * 1e3),
            };
            PlanEvent at = PlanEdit.Make(planet, GoalChoice.Capture) with { Pe = planet.LowAlt }, next = PlanEdit.Make(moon, GoalChoice.Capture);
            var clock = Stopwatch.StartNew();
            MoonCost[] ways = [new(plan, at, next, false), new(plan, at, next, true)];
            double made = clock.Elapsed.TotalSeconds;
            V3 n = moon.Orbit.Normal;
            RouteProblem priced = plain with { Margin = RouteProblem.ArrivalMargin, Arrival = new ArrivalPrice(new Vector(n.X, n.Y, n.Z), MoonCost.MostSpeed * 1e3, MoonCost.Speeds, MoonCost.Tilts, MoonCost.Grid(ways), Other) };
            double Real(Route r)
            {
                Vector v = r.Legs[^1].VinfIn * 1e-3;
                return r.TotalDv - r.ArrivalDv + ways.Min(way => way.Of(new V3(v.X, v.Y, v.Z)));
            }

            IReadOnlyList<Route> before = system.Search(plain);
            clock.Restart();
            IReadOnlyList<Route> after = system.Search(priced);
            double took = clock.Elapsed.TotalSeconds;
            string name = $"{c.moon} from day {c.start:F0}";
            Program.True(after.Count > 0, name + " has no route");
            // The two tables are read apart in one and as the cheaper of each corner in the other, so they differ a little where the ways cross.
            foreach (Route r in after)
                Program.True(r.TotalDv <= Real(r) + 1.0 && r.TotalDv > Real(r) - 60.0, $"{name}: a route costs {r.TotalDv:F1}, and its price is {Real(r):F1}");
            Route old = before.MinBy(Real)!, now = after[0];
            Program.True(system.Compute(priced, old.Bodies(), old.Dates()).TotalDv >= now.TotalDv - 0.5, $"{name}: {now.TotalDv:F1} m/s, dearer than {Real(old):F1} before");

            Route[] shown = Route.Pick(after, 8);
            Program.True(shown.Length == Math.Min(8, after.Count) && shown[0] == after[0], name + ": the list leaves out the best");
            Program.True(shown.Select(r => string.Join(' ', r.Bodies())).Distinct().Count() == Math.Min(8, after.Select(r => string.Join(' ', r.Bodies())).Distinct().Count()), name + ": the list leaves out a sequence");
            if (c.start > 13000.0)
            {
                lines.Add($"    {name}: {Real(old):F0} to {now.TotalDv:F0} m/s, {before.Count} and {after.Count} routes, table {made:F1} s, search {took:F1} s");
                return;
            }

            // As the page does, which refines the eight routes and shows the cheapest. It is a search by chance: two seeds here end up to 3 % apart from the same route, against six islands on the page.
            double Refined(RouteProblem problem, IEnumerable<Route> routes) => routes.Min(route =>
            {
                double best = Real(route);
                for (ulong seed = 1; seed <= 2; seed++)
                {
                    using var refiner = new RouteRefiner(system, problem, route.Bodies(), route.Dates(), seed);
                    refiner.Evolve(4000);
                    best = Math.Min(best, Real(refiner.Best()));
                }
                return best;
            });
            double was = Refined(plain, before.OrderBy(Real).Take(8)), gets = Refined(priced, shown);
            Program.True(gets <= 1.03 * was, $"{name}: refined {gets:F1} m/s, dearer than {was:F1} before");
            lines.Add($"    {name}: {Real(old):F0} to {now.TotalDv:F0} m/s, refined {was:F0} to {gets:F0}, {before.Count} and {after.Count} routes, table {made:F1} s, search {took:F1} s");
        });
        foreach (string line in lines.Order())
            Console.WriteLine(line);
    }
}
