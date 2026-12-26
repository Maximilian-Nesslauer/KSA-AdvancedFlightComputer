using System.Diagnostics;
using System.Text.Json;
using AdvancedFlightComputer.Routes.Engine;

// Checks of the route search through the managed wrapper and the native library. Each failure prints one line, and any failure ends with exit code 1.
internal static class Program
{
    private const double Day = 86400.0;
    private static int _failures;
    private static int _checks;

    private static int Main()
    {
        (string Name, Action Run)[] all =
        [
            ("solar system gives the engine's results", SolarResults),
            ("states and drift", States),
            ("legs meet the bodies, moons", () => LegsMeetBodies(TestSystem.Jupiter, 2, 3, 2)),
            ("legs meet the bodies, small planets", () => LegsMeetBodies(TestSystem.Small, 2, 4, 2)),
            ("a station as target and as departure", Stations),
            ("fixed sequence", FixedSequence),
            ("porkchop", PorkchopGrid),
            ("departure planes", DeparturePlanes),
            ("events", Events),
            ("bad input", BadInput),
            ("default ranges", Defaults),
            ("jobs", Jobs),
            ("cancel", Cancel),
            ("create and free", CreateAndFree),
        ];
        foreach ((string name, Action run) in all)
        {
            var clock = Stopwatch.StartNew();
            try
            {
                run();
            }
            catch (Exception e)
            {
                Fail($"{name} threw {e}");
            }
            Console.WriteLine($"  {name}, {clock.Elapsed.TotalSeconds:F1} s");
        }
        True(RouteSystem.LiveHandles == 0, $"{RouteSystem.LiveHandles} native objects are left");
        Console.WriteLine(_failures == 0 ? $"PASS {_checks} checks" : $"FAIL {_failures} of {_checks} checks");
        return _failures == 0 ? 0 : 1;
    }

    private static void SolarResults()
    {
        using var file = JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "original_results.json")));
        // The searches of engine/examples/freeze.rs.
        RouteProblem Case(int from, int to, double start, double end, int flybys, bool capture, double timeCost, double longest, double step, double margin) => new()
        {
            From = from, To = to, LaunchStart = start * Day, LaunchEnd = end * Day, MaxFlybys = flybys, Capture = capture,
            TimeCost = timeCost * 1000.0 / Day, MaxLegTime = longest * Day, Step = step * Day, Margin = margin,
        };
        (string Name, RouteProblem Problem, int[]? Sequence)[] cases =
        [
            ("ej", Case(2, 4, 10957.5, 11687.5, 2, true, 0, 2500, 10, 0.15), null),
            ("es", Case(2, 5, 9800, 11000, 3, true, 0, 4000, 12, 0.15), null),
            ("em", Case(2, 3, 9600, 11000, 1, false, 0.001, 900, 8, 0.3), null),
            ("eme", Case(2, 0, 9600, 10300, 2, true, 0, 900, 6, 0.3), null),
            ("mev", Case(0, 1, 9600, 9900, 2, true, 0, 500, 4, 0.3), null),
            ("un", Case(2, 7, 9800, 10900, 2, false, 0, 9000, 30, 0.2), null),
            ("cass", Case(2, 5, -1095.5, -548.5, 4, true, 0, 3650, 5, 0), [1, 1, 2, 4, 5]),
            ("mars", Case(2, 3, 9496.5, 11322.5, 0, true, 0, 500, 5, 0), [3]),
        ];
        using var solar = RouteSystem.Solar();
        int matched = 0;
        foreach ((string name, RouteProblem problem, int[]? sequence) in cases)
        {
            JsonElement[] wanted = [.. file.RootElement.GetProperty("routes").EnumerateArray().Where(r => r.GetProperty("case").GetString() == name)];
            IReadOnlyList<Route> found = solar.Search(problem, sequence);
            True(wanted.Length > 0 && found.Count == wanted.Length, $"{name} found {found.Count} routes, not {wanted.Length}");
            for (int k = 0; k < Math.Min(found.Count, wanted.Length); k++)
            {
                double[] dates = [.. wanted[k].GetProperty("dates").EnumerateArray().Select(d => d.GetDouble() * Day)];
                int[] bodies = [.. wanted[k].GetProperty("bodies").EnumerateArray().Select(b => b.GetInt32())];
                True(found[k].Bodies().SequenceEqual(bodies), $"{name} route {k} visits other bodies");
                True(found[k].Dates().Zip(dates).All(d => Math.Abs(d.First - d.Second) < 1.0), $"{name} route {k} has other dates");
                Near(found[k].Score, wanted[k].GetProperty("score").GetDouble() * 1000.0, 1e-6, $"{name} route {k} score");
                Near(solar.Compute(problem, bodies, dates).Score, found[k].Score, 1e-6, $"{name} route {k} from its dates");
                matched++;
            }
        }
        True(matched == file.RootElement.GetProperty("routes").GetArrayLength(), $"compared {matched} routes only");
    }

    private static void States()
    {
        foreach (TestSystem test in new[] { TestSystem.Jupiter, TestSystem.Small })
        {
            using RouteSystem system = test.Create();
            for (int k = 0; k < test.Bodies.Length; k++)
            {
                double drift = system.Drift(k, 7.3 * test.Period(k), (body, t) => test.State(body, t).Position);
                True(drift < 1e-9, $"{test.Bodies[k].Name} drifts {drift:E1}");
            }
        }
        // A source whose period differs from Kepler's, as one that counts the body's own mass has.
        (Vector r, Vector v) = TestSystem.Jupiter.State(0, 0.0);
        double period = TestSystem.Jupiter.Period(0) * 0.999;
        using RouteSystem fast = RouteSystem.Create(TestSystem.Jupiter.Mu, new Vector(0, 0, 1), [new RouteBody("Io", r, v, period, 0, 0, 0)]);
        True(fast.Drift(0, 10.0 * period, (_, _) => r) < 1e-9, "the period given is not kept");
        True(fast.Drift(0, 10.0 * period, (_, t) => TestSystem.Jupiter.State(0, t).Position) > 0.01, "a wrong period goes unnoticed");
    }

    private static RouteProblem Problem(TestSystem test, int from, int to, int flybys = 2)
    {
        RouteDefaults d = RouteDefaults.For(test.Mu, test.Period(from), test.Period(to));
        return new RouteProblem { From = from, To = to, MaxFlybys = flybys, LaunchStart = 0, LaunchEnd = d.LaunchWindow, MaxLegTime = d.MaxLegTime, Step = d.Step };
    }

    private static void LegsMeetBodies(TestSystem test, int from, int to, int flybys)
    {
        using RouteSystem system = test.Create(from);
        RouteProblem problem = Problem(test, from, to, flybys);
        IReadOnlyList<Route> routes = system.Search(problem);
        True(routes.Count > 0 && routes.Any(r => r.Flybys > 0), "no route with a flyby");
        foreach (Route route in routes.Take(6))
            CheckRoute(test, route, problem, from, to);

        Route best = routes[0];
        using var refiner = new RouteRefiner(system, problem, best.Bodies(), best.Dates(), 3);
        refiner.Evolve(1500);
        Route refined = refiner.Best();
        CheckRoute(test, refined, problem, from, to);
        Near(refined.Score, refiner.BestScore, 1e-9, "refined score");
        True(refined.FlybyDv == 0.0, "a refined route burns at a flyby");
        Console.WriteLine($"    {string.Join('-', best.Bodies().Select(b => test.Bodies[b].Name))}: {best.TotalDv:F1} m/s, refined {refined.TotalDv:F1} m/s, {routes.Count} routes");
    }

    /// <summary>Flies a route with <see cref="Kepler"/>, and checks its bookkeeping, against states the library never saw.</summary>
    private static void CheckRoute(TestSystem test, Route route, RouteProblem problem, int from, int to)
    {
        string name = string.Join('-', route.Bodies());
        True(route.Bodies()[0] == from && route.Bodies()[^1] == to, $"{name} has the wrong ends");
        True(route.Depart >= problem.LaunchStart - 1.0 && route.Depart <= problem.LaunchEnd + 1.0, $"{name} leaves outside the window");
        double burns = 0.0;
        for (int k = 0; k < route.Legs.Count; k++)
        {
            RouteLeg leg = route.Legs[k];
            (Vector r1, Vector v1) = test.State(leg.From, leg.Depart);
            (Vector r2, Vector v2) = test.State(leg.To, leg.Arrive);
            (Vector r, Vector v) = Kepler.Propagate(test.Mu, r1, v1 + leg.VinfOut, leg.BurnTime - leg.Depart);
            (r, v) = Kepler.Propagate(test.Mu, r, v + leg.Burn, leg.Arrive - leg.BurnTime);
            double miss = (r - r2).Length / r2.Length;
            True(miss < 1e-6, $"{name} leg {k} misses by {miss:E1} of the orbit radius");
            True((v - v2 - leg.VinfIn).Length < 1e-4 * v2.Length, $"{name} leg {k} arrives with another speed");
            burns += leg.Burn.Length;
            if (k == 0)
                continue;
            // Gravity turns the incoming excess velocity as far as the lowest periapsis allows, and a burn far out does the rest.
            var body = test.Bodies[leg.From];
            Vector a = route.Legs[k - 1].VinfIn, b = leg.VinfOut;
            double angle = Math.Acos(Math.Clamp((a.X * b.X + a.Y * b.Y + a.Z * b.Z) / (a.Length * b.Length), -1.0, 1.0));
            double TurnAt(double radius) => 2.0 * Math.Asin(1.0 / (1.0 + radius * a.Length * a.Length / body.BodyMu));
            double turn = Math.Min(angle, TurnAt(body.Radius * 1.05));
            double rest = Math.Sqrt(Math.Max(0.0, a.Length * a.Length + b.Length * b.Length - 2.0 * a.Length * b.Length * Math.Cos(angle - turn)));
            True(leg.Flyby.Radius >= body.Radius * 1.05 * (1 - 1e-9), $"{name} flies past {body.Name} too low");
            Near(leg.Flyby.Turn, turn, 1e-5, $"{name} turn at {body.Name}");
            Near(TurnAt(leg.Flyby.Radius), turn, 1e-5, $"{name} periapsis at {body.Name}");
            // A refined route flies past without a burn, to within the rounding of its flyby angles.
            True(Math.Abs(leg.Flyby.Dv - rest) < 0.05, $"{name} flyby at {body.Name} costs {leg.Flyby.Dv}, not {rest}");
        }
        Near(burns, route.BurnDv, 1e-6, $"{name} burns");
        Near(route.DepartureDv + route.FlybyDv + route.BurnDv + route.ArrivalDv, route.TotalDv, 1e-9, $"{name} total");
        Near(route.Legs[0].VinfOut.Length, route.VinfLaunch, 1e-6, $"{name} launch speed");
        Near(route.Legs[^1].VinfIn.Length, route.VinfArrive, 1e-6, $"{name} arrival speed");
        Near(EndBurn(test, from, route.VinfLaunch), route.DepartureDv, 1e-6, $"{name} departure cost");
        Near(EndBurn(test, to, route.VinfArrive), route.ArrivalDv, 1e-6, $"{name} arrival cost");
    }

    // From or to a circular orbit at the lowest flyby radius, the default.
    private static double EndBurn(TestSystem test, int body, double vinf)
    {
        var b = test.Bodies[body];
        double rp = b.Radius * 1.05;
        return b.BodyMu == 0.0 ? vinf : Math.Sqrt(vinf * vinf + 2.0 * b.BodyMu / rp) - Math.Sqrt(b.BodyMu / rp);
    }

    private static void Stations()
    {
        TestSystem test = TestSystem.Jupiter;
        foreach ((int from, int to) in new[] { (2, 4), (4, 1) })
        {
            using RouteSystem system = test.Create(from);
            RouteProblem problem = Problem(test, from, to, 1);
            IReadOnlyList<Route> routes = system.Search(problem);
            True(routes.Count > 0, "no route");
            foreach (Route route in routes.Take(3))
                CheckRoute(test, route, problem, from, to);
            True(routes.All(r => !r.Bodies()[1..^1].Contains(4)), "a flyby of a station");
        }
    }

    private static void FixedSequence()
    {
        TestSystem test = TestSystem.Jupiter;
        using RouteSystem system = test.Create(3);
        RouteProblem problem = Problem(test, 3, 0);
        IReadOnlyList<Route> routes = system.Search(problem, [2, 1, 0]);
        True(routes.Count > 0 && routes.All(r => r.Bodies().SequenceEqual([3, 2, 1, 0])), "another sequence came back");
        foreach (Route route in routes.Take(3))
            CheckRoute(test, route, problem, 3, 0);
        True(routes.Zip(routes.Skip(1)).All(p => p.First.Score <= p.Second.Score), "routes are not sorted");
    }

    private static void PorkchopGrid()
    {
        TestSystem test = TestSystem.Small;
        using RouteSystem system = test.Create(2);
        double period = test.Period(2);
        Porkchop grid = system.Porkchop(2, 3, (0.0, 2.0 * period), 60, (0.3 * period, 1.2 * period), 40);
        int best = Enumerable.Range(0, grid.Departure.Length).Where(k => !double.IsNaN(grid.Departure[k])).MinBy(k => grid.Departure[k] + grid.Arrival[k]);
        double depart = best % 60 * 2.0 * period / 59, flight = 0.3 * period + best / 60 * 0.9 * period / 39;
        Route direct = system.Compute(Problem(test, 2, 3) with { LaunchEnd = 2.0 * period, MaxLegTime = 2.0 * period }, [2, 3], [depart, depart + flight]);
        Near(direct.VinfLaunch, grid.Departure[best], 1e-9, "porkchop departure speed");
        Near(direct.VinfArrive, grid.Arrival[best], 1e-9, "porkchop arrival speed");
    }

    private static void DeparturePlanes()
    {
        const double Rad = Math.PI / 180.0;
        foreach (double declination in new[] { -89.0, -35.0, -5.0, 0.0, 12.0, 28.6, 60.0, 90.0 })
            foreach (double latitude in new[] { -62.0, -28.5, 0.0, 26.0, 89.95 })
                foreach (double along in new[] { 0.0, 100.0, 250.0 })
                {
                    string name = $"asymptote {declination}/{along}, latitude {latitude}";
                    var s = new Vector(Math.Cos(declination * Rad) * Math.Cos(along * Rad), Math.Cos(declination * Rad) * Math.Sin(along * Rad), Math.Sin(declination * Rad)) * 3000.0;
                    (OrbitPlane first, OrbitPlane second) = DepartureAim.Planes(s, latitude);
                    foreach (OrbitPlane plane in new[] { first, second })
                    {
                        double i = plane.IncDeg * Rad, node = plane.LanDeg * Rad;
                        var normal = new Vector(Math.Sin(i) * Math.Sin(node), -Math.Sin(i) * Math.Cos(node), Math.Cos(i));
                        // At the least inclination the plane only touches the asymptote, where rounding counts most.
                        True(DepartureAim.OffPlaneDeg(normal, s) < 1e-5, $"{name} lies {DepartureAim.OffPlaneDeg(normal, s):E1} deg off the plane");
                        True(plane.IncDeg >= Math.Min(90.0, Math.Abs(latitude)) && plane.IncDeg <= 90.0, $"{name} has inclination {plane.IncDeg}");
                        True(plane.LanDeg is >= 0.0 and < 360.0, $"{name} has node {plane.LanDeg}");
                    }
                }
        Near(DepartureAim.OffPlaneDeg(new Vector(0, 0, 2), new Vector(3, 0, 3)), 45.0, 1e-9, "angle off the equator");
        // On a circle in the XY plane at +X, moving to +Y.
        (double prograde, double up, double outward) = DepartureAim.Parts(new Vector(3, 1, 2), new Vector(7, 0, 0), new Vector(0, 5, 0));
        True(Math.Abs(prograde - 1) < 1e-12 && Math.Abs(up - 2) < 1e-12 && Math.Abs(outward - 3) < 1e-12, $"burn parts {prograde}, {up}, {outward}");
    }

    private static void Events()
    {
        TestSystem test = TestSystem.Jupiter;
        using RouteSystem system = test.Create(2);
        RouteProblem problem = Problem(test, 2, 3);
        Route route = system.Search(problem).First(r => r.Flybys > 0);
        using var refiner = new RouteRefiner(system, problem, route.Bodies(), route.Dates(), 3);
        refiner.Evolve(300);
        foreach (Route each in new[] { route, refiner.Best() })
        {
            List<RouteEvent> events = RouteEvents.Of(each, fromGround: false);
            True(events[0].Kind == RouteEventKind.Depart && events[^1].Kind == RouteEventKind.Arrive, "events begin or end wrongly");
            True(events.Count(e => e.Kind == RouteEventKind.Flyby) == each.Flybys, "a flyby has no event");
            True(events.Count(e => e.Kind == RouteEventKind.Burn) == each.Legs.Count(l => l.Burn.Length >= RouteEvents.LeastBurn), "a burn has no event");
            True(events.Zip(events.Skip(1)).All(p => p.First.Time <= p.Second.Time), "events are out of order");
            List<RouteEvent> launched = RouteEvents.Of(each, fromGround: true);
            True(launched[0].Kind == RouteEventKind.Launch && launched.Skip(1).SequenceEqual(events), "a launch changes the other events");
        }
    }

    private static void BadInput()
    {
        TestSystem test = TestSystem.Jupiter;
        using RouteSystem system = test.Create();
        RouteProblem good = Problem(test, 0, 1);
        void Refused(string what, Action act, RouteStatus status = RouteStatus.BadArgument)
        {
            _checks++;
            try
            {
                act();
                Fail($"{what} was accepted");
            }
            catch (RouteException e)
            {
                if (e.Status != status || e.Message.Length < 8)
                    Fail($"{what} gave {e.Status} '{e.Message}'");
            }
        }
        Refused("a negative index", () => system.Search(good with { From = -1 }));
        Refused("an index past the end", () => system.Search(good with { To = 6 }));
        Refused("NaN", () => system.Search(good with { LaunchStart = double.NaN }));
        Refused("an endless window", () => system.Search(good with { LaunchEnd = 1e15 }));
        Refused("a tiny step", () => system.Search(good with { Step = 1e-3 }));
        Refused("too many flybys", () => system.Search(good with { MaxFlybys = 40 }));
        Refused("a negative number of flybys", () => system.Search(good with { MaxFlybys = -1 }));
        Refused("a sequence to elsewhere", () => system.Search(good, [2]));
        Refused("a sequence past a station", () => system.Search(good, [4, 1]));
        Refused("little memory", () => system.Search(good with { MaxMemory = 1 << 16 }), RouteStatus.OutOfMemory);
        Refused("dates out of order", () => system.Compute(good, [0, 1], [2e5, 1e5]));
        Refused("a date missing", () => system.Compute(good, [0, 1], [2e5]));
        Refused("a porkchop of nothing", () => system.Porkchop(0, 1, (0, 1e5), 0, (1e5, 2e5), 10));
        Refused("a huge porkchop", () => system.Porkchop(0, 1, (0, 1e5), int.MaxValue, (1e5, 2e5), int.MaxValue));
        Refused("a body on an escape orbit", () => RouteSystem.Create(1e17, new Vector(0, 0, 1), [new RouteBody("Comet", new Vector(1e9, 0, 0), new Vector(0, 1e5, 0), 0, 0, 0, 0)]), RouteStatus.NoSolution);
        Refused("a body without a radius", () => RouteSystem.Create(1e17, new Vector(0, 0, 1), [new RouteBody("Dot", new Vector(1e9, 0, 0), new Vector(0, 1e4, 0), 0, 1e10, 0, 0)]));
        Refused("no bodies", () => RouteSystem.Create(1e17, new Vector(0, 0, 1), []));
        Refused("no pole", () => RouteSystem.Create(1e17, default, [new RouteBody("Dot", new Vector(1e9, 0, 0), new Vector(0, 1e4, 0), 0, 0, 0, 0)]));
        RouteSystem gone = test.Create();
        gone.Dispose();
        gone.Dispose();
        _checks++;
        try
        {
            gone.Search(good);
            Fail("a disposed system was searched");
        }
        catch (ObjectDisposedException)
        {
        }
    }

    private static void Defaults()
    {
        const double SunMu = 1.32712440018e20, Year = 365.25 * Day;
        // Close to the web app for Earth to Jupiter: 2 years, 2 Hohmann times and a year, 6.6 days.
        RouteDefaults jupiter = RouteDefaults.For(SunMu, Year, 11.862 * Year);
        Near(jupiter.LaunchWindow, 2.0 * Year, 1e-6, "launch window for Jupiter");
        Near(jupiter.MaxLegTime / Year, 6.47, 0.01, "longest leg to Jupiter");
        Near(jupiter.Step / Day, 6.65, 0.02, "step for Jupiter");
        // Every pair of every system gives a search the library takes, in bearable time. Several threads share one system.
        foreach (TestSystem test in new[] { TestSystem.Jupiter, TestSystem.Small })
        {
            using RouteSystem system = test.Create();
            int n = test.Bodies.Length;
            var seconds = new double[n * n];
            var found = new int[n * n];
            Parallel.For(0, n * n, k =>
            {
                if (k / n == k % n)
                    return;
                var clock = Stopwatch.StartNew();
                found[k] = system.Search(Problem(test, k / n, k % n, 1)).Count;
                seconds[k] = clock.Elapsed.TotalSeconds;
            });
            for (int k = 0; k < n * n; k++)
                True(k / n == k % n || found[k] > 0, $"no route from {test.Bodies[k / n].Name} to {test.Bodies[k % n].Name}");
            Console.WriteLine($"    slowest default search with one flyby {seconds.Max():F1} s");
        }
        EndOrbit loose = RouteDefaults.LooseCapture(7e7, 4.8e10);
        Near(loose.PeriapsisRadius * (1 + loose.Eccentricity) / (1 - loose.Eccentricity), 2.4e10, 1e-9, "apoapsis of a loose capture");
        True(RouteDefaults.LooseCapture(7e7, 1e8).Eccentricity == 0.0, "a capture orbit without room");
    }

    private static void Jobs()
    {
        TestSystem test = TestSystem.Jupiter;
        RouteProblem problem = Problem(test, 0, 3);
        RouteJob search = RouteJob.Search(test.Create(), problem, ownsSystem: true);
        double share = 0.0;
        while (search.State == RouteJobState.Running)
        {
            double now = search.Progress.Share;
            True(now >= share && now <= 1.0, $"progress went from {share} to {now}");
            share = now;
            Thread.Sleep(1);
        }
        True(search.State == RouteJobState.Done && search.Routes.Count > 0, $"the search ended {search.State}: {search.Error}");
        Route best = search.Routes[0];
        RouteJob refine = RouteJob.Refine(test.Create(), problem, best, islands: 4, ownsSystem: true);
        True(refine.Wait(TimeSpan.FromMinutes(2)) && refine.State == RouteJobState.Done, $"the refinement ended {refine.State}: {refine.Error}");
        True(refine.Routes.Count == 1 && refine.Routes[0].Score <= best.Score, "the refinement made it worse");
        CheckRoute(test, refine.Routes[0], problem, 0, 3);
        RouteJob bad = RouteJob.Search(test.Create(), problem with { To = 99 }, ownsSystem: true);
        True(bad.Wait(TimeSpan.FromSeconds(10)) && bad.State == RouteJobState.Failed && bad.Error is RouteException, "a bad job did not fail");
        RouteJob worse = RouteJob.Refine(test.Create(), problem with { From = 2 }, best, islands: 4, ownsSystem: true);
        True(worse.Wait(TimeSpan.FromSeconds(10)) && worse.State == RouteJobState.Failed && worse.Error is RouteException, "a bad refinement did not fail");
    }

    private static void Cancel()
    {
        TestSystem test = TestSystem.Small;
        // Minutes of work if left alone.
        RouteProblem big = Problem(test, 2, 4, 6) with { Margin = 5.0 };
        RouteJob job = RouteJob.Search(test.Create(2), big, ownsSystem: true);
        Thread.Sleep(300);
        True(job.State == RouteJobState.Running, "the long search ended early");
        var clock = Stopwatch.StartNew();
        job.Cancel();
        True(job.Wait(TimeSpan.FromSeconds(5)) && job.State == RouteJobState.Cancelled, $"cancel gave {job.State}");
        True(clock.ElapsedMilliseconds < 500, $"cancel took {clock.ElapsedMilliseconds} ms");
        Console.WriteLine($"    search stopped in {clock.ElapsedMilliseconds} ms");
        _ = job.Progress;

        using RouteSystem system = test.Create(2);
        Route route = system.Search(Problem(test, 2, 4, 1))[0];
        RouteJob refine = RouteJob.Refine(system, Problem(test, 2, 4, 1), route, islands: 4);
        Thread.Sleep(30);
        refine.Cancel();
        True(refine.Wait(TimeSpan.FromSeconds(5)) && refine.State == RouteJobState.Cancelled, $"cancel of a refinement gave {refine.State}");

        using var spent = new CancellationTokenSource();
        spent.Cancel();
        using var monitor = new RouteMonitor(spent.Token);
        _checks++;
        try
        {
            system.Search(big, null, monitor);
            Fail("a cancelled token was ignored");
        }
        catch (OperationCanceledException)
        {
        }
    }

    private static void CreateAndFree()
    {
        TestSystem test = TestSystem.Jupiter;
        long before = RouteSystem.LiveHandles;
        RouteProblem problem = Problem(test, 0, 1, 0);
        problem = problem with { Step = 4.0 * problem.Step };
        void Once(int k)
        {
            using RouteSystem system = test.Create();
            using var monitor = new RouteMonitor();
            Route route = system.Search(problem, null, monitor)[0];
            using var refiner = new RouteRefiner(system, problem, route.Bodies(), route.Dates(), (ulong)k);
            refiner.Evolve(5, monitor);
        }
        for (int k = 0; k < 50; k++)
            Once(k);
        GC.Collect();
        long memory = Process.GetCurrentProcess().WorkingSet64;
        Parallel.For(0, 1000, Once);
        True(RouteSystem.LiveHandles == before, $"{RouteSystem.LiveHandles - before} objects leaked");
        GC.Collect();
        long grown = Process.GetCurrentProcess().WorkingSet64 - memory;
        True(grown < 200L << 20, $"memory grew by {grown >> 20} MB");

        // Dropped without Dispose: the finalizer frees it.
        Drop(test);
        GC.Collect();
        GC.WaitForPendingFinalizers();
        True(RouteSystem.LiveHandles == before, "a dropped system was not freed");
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static void Drop(TestSystem test) => _ = test.Create();

    private static void True(bool ok, string message)
    {
        _checks++;
        if (!ok)
            Fail(message);
    }

    private static void Near(double actual, double wanted, double tolerance, string what)
        => True(Math.Abs(actual - wanted) <= tolerance * Math.Max(1.0, Math.Abs(wanted)), $"{what} is {actual:R}, not {wanted:R}");

    private static void Fail(string message)
    {
        _failures++;
        Console.WriteLine("FAIL " + message);
    }
}
