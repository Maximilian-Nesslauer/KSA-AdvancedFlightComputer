using System.Collections.Concurrent;
using AdvancedFlightComputer.Planner.Engine;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary><see cref="PlanCheck"/> against plans whose limits were changed after the solve, and against what the solver makes of random limits.</summary>
internal static class Limits
{
    private static string Text(PlanReading r) => FormattableString.Invariant($"E{r.Event + 1} {r.Quantity.Name} {r.Value:G6} [{r.Least:G6}, {r.Most:G6}]");

    /// <param name="part">Runs 0 to 2 of the random plans on their own, 3 for the rest of the checks, or everything.</param>
    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose, int part = -1)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        if (part is >= 0 and < 3)
        {
            Random(system, check, verbose, part);
            return;
        }
        Catches(system, check);
        States(system, check);
        Each(system, check);
        if (part < 0)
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
        // The lowest inclination of an arrival is seldom 0, so the dates move until it is. With the dates of another arrival it can't be.
        PlanSolution low = Solve(home, E("MARS", GoalChoice.Capture) with { Inc = 0.0 }), held = Solve(home with { Hold = mars.Stops[0].T }, E("MARS", GoalChoice.Capture) with { Inc = 0.0, Hold = mars.Stops[1].T });
        check(low.Holds && low.Dv > mars.Dv, $"an inclination of 0 has its own dates: {low.Dv:F0} against {mars.Dv:F0} m/s");
        check(held.Broken is [{ Quantity.Name: "INC", Limit: 0.0, Value: > 1.0 }] && PlanStatus.Of(system, held, 1, null, held.Broken) is { Tone: PlanVerdict.Warn, Text: "OFF LIMIT" }, "an inclination out of reach is off its limit");
    }

    // The states of the page, and a plan through the save.
    private static void States(PlanSystem system, Action<bool, string> check)
    {
        MissionPlan plan = PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["VENUS"], GoalChoice.Flyby), PlanEdit.Make(system["MARS"], GoalChoice.Capture), PlanEdit.Make(system["EARTH"], GoalChoice.Capture) } });
        for (int i = 0; i < plan.Events.Count; i++)
        {
            foreach (LimitRow row in PlanLimits.Rows(system, plan, i))
            {
                check(row.On == LimitOn.Stay || row.StateOf(plan.Events[i].Limits[row.On]) == LimitState.Free, $"E{i + 1} {row.Name} starts free");
                foreach (LimitState state in row.States)
                {
                    foreach (double value in new[] { 350.26, 12.34 })
                    {
                        Bound? bound = row.Start(state, null, value);
                        double x = row.On == LimitOn.Pe ? Math.Max(value, PlanLimits.SafeAlt(system["VENUS"]) + (state == LimitState.Min ? row.Step : 0.0)) : Math.Clamp(value, row.Lowest, row.Highest);
                        bool inside = state == LimitState.Set || bound is not { } b || (row.On == LimitOn.Lan ? b.OffAngle(x) : b.Off(x)) < 1e-9;
                        check(row.StateOf(bound) == state && inside, $"{row.Name} {state} from {value} is {bound}");
                    }
                }
            }
        }
        LimitRow inc = PlanLimits.Rows(system, plan, 2).First(r => r.On == LimitOn.Inc);
        check(inc.Typed(new Bound(10.0, 20.0), 30.0, null) == new Bound(30.0, 40.0) && inc.Typed(new Bound(30.0, 40.0), null, 20.0) == new Bound(10.0, 20.0), "the other end of a range moves on with the typed one");
        check(inc.Typed(new Bound(10.0, 20.0), 15.0, null) == new Bound(15.0, 20.0) && inc.Typed(new Bound(10.0, 20.0), null, 90.0) == new Bound(10.0, 90.0), "an end typed inside its side leaves the other alone");
        for (int i = 1; i < plan.Events.Count; i++)
        {
            foreach (LimitRow row in PlanLimits.Rows(system, plan, i).Where(r => r.States.Contains(LimitState.Range)))
            {
                Bound start = row.Start(LimitState.Range, null, 350.26)!.Value;
                foreach (double typed in new[] { row.Lowest, row.Free?.Least ?? row.Lowest, 5.0, start.Least!.Value, 350.26, start.Most!.Value, 900.0, row.Highest })
                {
                    // Both ends of an angle may be the same, which is one value.
                    Bound low = row.Typed(start, typed, null), high = row.Typed(start, null, typed);
                    check(row.On == LimitOn.Lan || (row.StateOf(low) == LimitState.Range && row.StateOf(high) == LimitState.Range), $"{row.Name} stays a range with {typed} typed: {low} and {high}");
                }
            }
        }
        check(new Bound(350.0, 20.0).OffAngle(5.0) == 0.0 && Math.Abs(new Bound(350.0, 20.0).OffAngle(30.0) - 10.0) < 1e-9, "a range of angles runs through 0");

        MissionPlan limited = plan.With(1, plan.Events[1] with { Limits = plan.Events[1].Limits.With(LimitOn.Lan, new Bound(350.0, 20.0)).With(LimitOn.Speed, new Bound(null, 5.0)) }).With(2, plan.Events[2] with { Hold = 1234.5, Ship = Entries.Ship });
        MissionPlan? back = System.Text.Json.JsonSerializer.Deserialize<MissionPlan>(System.Text.Json.JsonSerializer.Serialize(limited));
        check(back?.Key() == limited.Key(), "a plan is the same after a save");
    }

    // Each quantity set or limited away from where the free plan has it.
    private static void Each(PlanSystem system, Action<bool, string> check)
    {
        PlanEvent E(string body, GoalChoice goal) => PlanEdit.Make(system[body], goal);
        MissionPlan venus = PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), E("VENUS", GoalChoice.Flyby), E("MARS", GoalChoice.Capture) }, Earliest = 12053.0, Window = 800.0 }),
            stay = PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), E("MARS", GoalChoice.Capture), E("EARTH", GoalChoice.Capture) }, Earliest = 12053.0, Window = 800.0 });
        PlanSolution free = PlanSolver.Solve(system, venus), home = PlanSolver.Solve(system, stay);
        double Value(PlanSolution s, int k, string name) => PlanCheck.Read(system, s).First(r => r.Event == k && r.Quantity.Name == name).Value;
        // The plan home has its burns at Mars 4 m/s above the least of any dates.
        var cases = new (PlanSolution From, int Event, LimitOn On, string Name, Func<double, Bound> To)[]
        {
            (free, 1, LimitOn.Pe, "PE ALT", x => Bound.At(Math.Round(x) + 2000.0)),
            (free, 1, LimitOn.Pe, "PE ALT", x => new Bound(x + 500.0, x + 600.0)),
            (free, 1, LimitOn.Inc, "INC", x => new Bound(x > 90.0 ? x - 20.0 : x + 5.0, x > 90.0 ? x - 5.0 : x + 20.0)),
            (free, 1, LimitOn.Lan, "LAN", x => new Bound((x + 5.0) % 360.0, (x + 20.0) % 360.0)),
            (free, 1, LimitOn.Speed, "V INF", x => new Bound(null, x - 0.3)),
            (free, 2, LimitOn.Speed, "V INF", x => new Bound(null, x - 0.1)),
            (home, 1, LimitOn.Burn, "DV", x => new Bound(null, x - 3.0)),
            (free, 2, LimitOn.Lan, "LAN", x => Bound.At((x + 40.0) % 360.0)),
            (free, 0, LimitOn.Time, "DEPART", x => new Bound(x + 5.0, null)),
            (free, 1, LimitOn.Time, "ARRIVE", x => new Bound(null, x - 5.0)),
            (home, 1, LimitOn.Stay, "STAY", x => new Bound(null, x - 60.0)),
            (home, 1, LimitOn.Stay, "STAY", x => Bound.At(Math.Round(x) + 40.0)),
        };
        Parallel.ForEach(cases, new ParallelOptions { MaxDegreeOfParallelism = 6 }, c =>
        {
            double was = Value(c.From, c.Event, c.Name);
            Bound bound = c.To(was);
            PlanEvent e = c.From.Plan.Events[c.Event];
            PlanSolution s = PlanSolver.Solve(system, c.From.Plan.With(c.Event, e with { Limits = e.Limits.With(c.On, bound) }), near: PlanNear.Of(c.From));
            lock (cases)
                check(s.Holds && s.Dv > c.From.Dv - 1.0 && s.Dv < c.From.Dv + 6000.0, $"{c.Name} {was:G5} moved into {bound}: {s.Failure}{string.Join(", ", s.Broken.Select(Text))} {s.Dv:F0} against {c.From.Dv:F0} m/s");
        });
    }

    private static void Random(PlanSystem system, Action<bool, string> check, bool verbose, int part = -1)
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
                // The rest of the table on every other plan.
                if (i % 2 == 1)
                {
                    foreach (LimitRow row in PlanLimits.Rows(system, p.With(k, e), k))
                    {
                        if (!Chance(0.15))
                            continue;
                        Bound? bound = row.On switch
                        {
                            LimitOn.Pe => PlanLimits.SafeAlt(system[e.Body]) * (1.0 + 3.0 * random.NextDouble()) is var pe && Chance(0.5) ? Bound.At(pe) : new Bound(pe, 1.5 * pe),
                            LimitOn.Inc => 150.0 * random.NextDouble() is var inc ? new Bound(inc, inc + 30.0) : null,
                            LimitOn.Lan => 360.0 * random.NextDouble() is var lan ? new Bound(lan, (lan + 60.0) % 360.0) : null,
                            LimitOn.Stay => new Bound(20.0, 20.0 + 400.0 * random.NextDouble()),
                            LimitOn.Speed => new Bound(null, 3.0 + 5.0 * random.NextDouble()),
                            LimitOn.Burn => new Bound(null, 200.0 + 3000.0 * random.NextDouble()),
                            _ => e.Limits[row.On],
                        };
                        e = e with { Limits = e.Limits.With(row.On, bound) };
                    }
                }
                p = p.With(k, e);
            }
            plans[i] = PlanEdit.Fix(system, p);
        }
        if (part >= 0)
            plans = plans.Where((_, i) => i / 2 % 3 == part).ToArray();
        var lines = new ConcurrentBag<string>();
        int solved = 0, held = 0, readings = 0;
        Parallel.ForEach(plans, new ParallelOptions { MaxDegreeOfParallelism = 6 }, p =>
        {
            string name = string.Join(" ", p.Events.Select(e => e.Body + ":" + Program.KindOf(e)));
            var clock = System.Diagnostics.Stopwatch.StartNew();
            PlanSolution s = PlanSolver.Solve(system, p);
            if (s.Ok)
                Interlocked.Increment(ref solved);
            Interlocked.Add(ref readings, PlanCheck.Read(system, s).Count);
            if (s.Holds)
            {
                Interlocked.Increment(ref held);
                return;
            }
            string found = name + ": " + (s.Ok ? string.Join(", ", s.Broken.Select(Text)) : s.Failure);
            double alone = clock.Elapsed.TotalSeconds;
            // Nobody types that many limits, and each is a solve or two.
            if (PlanLimits.Active(system, p).Count > 5)
                return;
            PlanClash clash = PlanClash.Find(system, p);
            if (verbose && clock.Elapsed.TotalSeconds > 8.0)
                Console.WriteLine($"{alone:F1} s and {clock.Elapsed.TotalSeconds - alone:F1} s for the clash: {found}, {PlanLimits.Active(system, p).Count} limits");
            lines.Add(found + " | " + (clash.Found != null ? "found one, " : "") + (clash.Clash.Count == 0 ? "none to blame" : string.Join(", ", clash.Clash.Select(t => $"without E{t.Limit.Event + 1} {t.Limit.Quantity}: {t.Value?.Value:G6}"))));
            lock (lines)
            {
                foreach (LimitTrial t in clash.Clash)
                    check(t.Solution.Holds, $"a plan without a limit that clashes holds the rest: {found}, E{t.Limit.Event + 1} {t.Limit.Quantity}");
                // Then the craft or the body is in the way whatever is asked.
                if (clash.Clash.Count == 0 && clash.Found == null)
                    check(clash.Nearest is not { Holds: true }, "a clash without a limit to name: " + found);
            }
        });
        if (verbose)
            Console.WriteLine($"  limits: {solved} of {plans.Length} random plans solved, {held} hold, {readings} readings\n    " + string.Join("\n    ", lines.OrderBy(x => x, StringComparer.Ordinal)));
        check(held > plans.Length * 6 / 10, $"{held} of {plans.Length} random plans hold their limits");
    }
}
