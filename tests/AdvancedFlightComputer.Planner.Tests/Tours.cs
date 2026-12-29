using System.Diagnostics;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Moon systems held to what holds for planets: more turns, searches with burns, charts, craft at moons, and moons that slow a craft before its orbit.</summary>
internal static class Tours
{
    /// <summary>The mock-up with a craft about the Moon and one about Titan.</summary>
    public static PlanSystem WithCraft(PlanSystem points)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        PlanBody Station(string at, double alt)
        {
            PlanBody p = system[at];
            double r = p.Radius + alt;
            return new PlanBody
            {
                Name = at + " X", Craft = true, Parent = p, Mu = 1e-9, Radius = 0.01, Sphere = 1.0, Hill = 1.0, FacesParent = true, AxisX = new V3(1.0, 0.0, 0.0), AxisY = new V3(0.0, 1.0, 0.0), AxisZ = new V3(0.0, 0.0, 1.0),
                Orbit = new PlanEllipse(new V3(1.0, 0.0, 0.0), new V3(0.0, 0.9, Math.Sqrt(0.19)), r, 0.0001, 0.3, Math.Sqrt(p.Mu / (r * r * r)) * DayS, p.Mu),
            };
        }
        return new PlanSystem(system.Star, system.Mu, system.All.Concat(new[] { Station("MOON", 300.0), Station("TITAN", 2000.0) }));
    }

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = WithCraft(points);
        Turns(system, check);
        Clicks(system, check);
        PlanEvent E(string body, GoalChoice goal, MoonPath? way = null)
        {
            PlanEvent e = PlanEdit.Make(system[body], goal);
            return way is { } m ? e with { Moon = m } : e;
        }
        MissionPlan Plan(double window, string from, params PlanEvent[] events)
            => PlanEdit.Fix(system, new MissionPlan { Events = events.Prepend(PlanEdit.Start(system[from])).ToArray(), Earliest = 12053.0, Window = window });
        MissionPlan Clicked(string from, params string[] bodies)
        {
            var plan = new MissionPlan { Events = new[] { PlanEdit.Start(system[from]) }, Earliest = 12053.0, Window = 800.0 };
            foreach (string b in bodies)
                plan = PlanEdit.Append(system, plan, b, out string answer) ?? throw new InvalidOperationException(b + ": " + answer);
            return plan;
        }
        MissionPlan saturn = Plan(800.0, "EARTH", E("SATURN", GoalChoice.Capture)), high = saturn.With(1, saturn.Events[1] with { Pe = 100000.0 }), mars = Plan(800.0, "EARTH", E("MARS", GoalChoice.Capture));
        // The most each may cost, from the solver before moons were solved the way planets are.
        var cases = new (string Name, MissionPlan Plan, double Most, bool Chart)[]
        {
            ("EARTH TITAN", Plan(800.0, "EARTH", E("SATURN", GoalChoice.Capture, MoonPath.Best), E("TITAN", GoalChoice.Capture)), 10477.0, true),
            ("EARTH TITAN SET", Plan(800.0, "EARTH", E("SATURN", GoalChoice.Capture, MoonPath.Set), E("TITAN", GoalChoice.Capture)), 12166.0, true),
            ("EARTH CALLISTO", Plan(800.0, "EARTH", E("JUPITER", GoalChoice.Capture, MoonPath.Best), E("CALLISTO", GoalChoice.Capture)), 9680.0, true),
            ("EARTH PHOBOS", Plan(800.0, "EARTH", E("MARS", GoalChoice.Capture, MoonPath.Best), E("PHOBOS", GoalChoice.Capture)), 5905.0, true),
            ("EARTH TITAN PASS SATURN", Plan(800.0, "EARTH", E("TITAN", GoalChoice.Flyby), E("SATURN", GoalChoice.Capture)), 8701.0, true),
            ("SATURN THEN TITAN PASS", Plan(800.0, "EARTH", E("SATURN", GoalChoice.Capture), E("TITAN", GoalChoice.Flyby)), 7544.0, true),
            ("SATURN TITAN TITAN RHEA", Plan(800.0, "EARTH", E("SATURN", GoalChoice.Capture), E("TITAN", GoalChoice.Flyby), E("TITAN", GoalChoice.Flyby), E("RHEA", GoalChoice.Capture)), 11446.0, true),
            ("EARTH MOON", Plan(40.0, "EARTH", E("MOON", GoalChoice.Capture)), 3946.0, false),
            ("MOON EARTH", Plan(40.0, "MOON", E("EARTH", GoalChoice.Capture)), 1543.0, false),
            ("TITAN RHEA", Plan(40.0, "TITAN", E("RHEA", GoalChoice.Capture)), 2188.0, true),
            ("TITAN RHEA RHEA ENCELADUS", Plan(40.0, "TITAN", E("RHEA", GoalChoice.Flyby), E("RHEA", GoalChoice.Flyby), E("ENCELADUS", GoalChoice.Capture)), 5215.0, true),
            ("EUROPA GANYMEDE CALLISTO", Plan(40.0, "EUROPA", E("GANYMEDE", GoalChoice.Flyby), E("CALLISTO", GoalChoice.Capture)), 2866.0, true),
            ("MOON CRAFT", Clicked("MOON", "MOON X"), double.NaN, false),
            ("EARTH MOON CRAFT", Clicked("EARTH", "MOON X"), 4000.0, false),
            ("MOON CRAFT EARTH", Clicked("MOON", "MOON X", "EARTH"), double.NaN, false),
            ("EARTH SATURN TITAN CRAFT", Clicked("EARTH", "SATURN", "TITAN", "TITAN X"), 10600.0, true),
            ("TITAN CRAFT RHEA ENCELADUS", Clicked("TITAN", "TITAN X", "RHEA", "ENCELADUS"), double.NaN, true),
            ("TITAN CRAFT EARTH", Clicked("TITAN", "TITAN X", "EARTH"), double.NaN, false),
            ("SATURN", saturn, double.NaN, true),
            ("SATURN AFTER TITAN", PlanEdit.SetAssist(system, saturn, 1, "TITAN", out _, false), double.NaN, true),
            ("HIGH SATURN", high, double.NaN, true),
            ("HIGH SATURN AFTER TITAN", PlanEdit.SetAssist(system, high, 1, "TITAN", out _, false), double.NaN, true),
            ("SATURN AFTER TITAN BY AIR", AirPasses.Fill(system, PlanEdit.SetAssist(system, saturn, 1, "TITAN", out _)), double.NaN, true),
            ("MARS", mars, double.NaN, true),
            ("MARS BY AIR", AirPasses.Fill(system, mars.With(1, mars.Events[1] with { Means = Means.Air })), double.NaN, true),
            ("MARS BY AIR AND DRAG", AirPasses.Fill(system, mars.With(1, E("MARS", GoalChoice.Aerobrake) with { Means = Means.Air })), double.NaN, true),
        };
        var found = new PlanSolution[cases.Length];
        var took = new double[cases.Length];
        Parallel.For(0, cases.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
        {
            var clock = Stopwatch.StartNew();
            found[i] = PlanSolver.Solve(system, cases[i].Plan);
            took[i] = clock.Elapsed.TotalSeconds;
        });
        for (int i = 0; i < cases.Length; i++)
        {
            (string name, MissionPlan plan, double most, bool chart) = cases[i];
            PlanSolution s = found[i];
            check(s.Ok, $"{name}: {s.Failure}");
            if (!s.Ok)
                continue;
            if (verbose)
                Console.WriteLine($"{name}: {s.Dv:F0} m/s, stops {string.Join(" ", s.Stops.Select(x => x.Dv.ToString("F0")))}, legs {string.Join(" ", s.Legs.Select(l => $"{(l.Centre?.Name ?? "STAR")}:{(l.Arrive - l.Begins) * 24.0:F0}h/{l.Turns}"))}, {took[i]:F1} s");
            check(double.IsFinite(s.Dv) && s.Dv > 0.0, $"{name}: a price, {s.Dv}");
            check(double.IsNaN(most) || s.Dv <= most, $"{name}: no dearer than before, {s.Dv:F0} against {most:F0}");
            check(!chart || s.Chart != null, $"{name}: a chart of its dates");
            Whole(system, s, name, check);
        }
        PlanSolution At(string name) => found[Array.FindIndex(cases, c => c.Name == name)];
        check(At("HIGH SATURN AFTER TITAN").Dv < At("HIGH SATURN").Dv - 50.0, $"a pass of Titan makes a high orbit about Saturn cheaper, {At("HIGH SATURN AFTER TITAN").Dv:F0} against {At("HIGH SATURN").Dv:F0}");
        check(At("SATURN AFTER TITAN BY AIR").Dv < At("SATURN").Dv - 800.0, "its air takes the whole capture");
        check(At("MARS BY AIR").Dv < At("MARS").Dv && At("MARS BY AIR").Stops[1].Dv is > 1.0 and < 100.0, $"air stops the craft for the price of one lift of the periapsis, {At("MARS BY AIR").Dv:F0}");
        check(At("MARS BY AIR").Stops[1].BrakeDays < At("MARS BY AIR AND DRAG").Stops[1].BrakeDays, "without drag passes the craft is in its orbit after one pass");
    }

    /// <summary>A latest arrival at a moon that the cheapest plan holds changes nothing, a tighter one finds a plan, and more turns or a looser date never cost much more.</summary>
    public static void Dates(PlanSystem points, Action<bool, string> check)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        MissionPlan New(double window, params string[] bodies)
        {
            var plan = new MissionPlan { Events = new[] { PlanEdit.Start(system[bodies[0]]) }, Earliest = 12053.0, Window = window };
            foreach (string b in bodies.Skip(1))
                plan = PlanEdit.Append(system, plan, b, out string answer) ?? throw new InvalidOperationException(b + ": " + answer);
            return plan;
        }
        foreach (string moon in new[] { "CALLISTO", "TITAN", "DEIMOS" })
        {
            MissionPlan plan = New(800.0, "EARTH", moon);
            PlanSolution free = PlanSolver.Solve(system, plan);
            double at = free.Stops[^1].T, days = at - free.Stops[0].T, before = free.Dv;
            foreach (double date in new[] { at + 60.0, at + 1.0, at - 0.1 * days, at - 0.2 * days, at - 0.35 * days, at - 0.5 * days })
            {
                PlanSolution s = PlanSolver.Solve(system, plan.With(plan.Last, plan.Events[plan.Last] with { NoLaterThan = date }));
                check(s.Holds && s.Stops[^1].T <= date + 1e-3, $"{moon} by {date:F0}: {s.Failure} {string.Join(", ", s.Broken.Select(b => b.Quantity.Name))}");
                check(date < at || s.Dv < free.Dv + 25.0, $"{moon} by {date:F0}, {date - at:F0} d after the cheapest plan: {s.Dv:F0} against {free.Dv:F0}");
                check(s.Dv > before - 150.0, $"{moon} by {date:F0}: {s.Dv:F0}, and {before:F0} with more time");
                before = Math.Max(before, s.Dv);
            }
        }
        // A longer window and more turns only add plans.
        foreach (string[] tour in new[] { new[] { "TITAN", "RHEA" }, new[] { "TITAN", "IAPETUS" }, new[] { "EUROPA", "CALLISTO" }, new[] { "RHEA", "DIONE" } })
        {
            MissionPlan plan = New(40.0, tour);
            double before = double.PositiveInfinity;
            for (int turns = 0; turns <= 4; turns++)
            {
                PlanSolution s = PlanSolver.Solve(system, plan.With(plan.Last, plan.Events[plan.Last] with { MostTurns = turns }));
                check(s.Ok, $"{string.Join(" ", tour)} with {turns} turns: {s.Failure}");
                check(s.Dv < before + 10.0, $"{string.Join(" ", tour)} with {turns} turns: {s.Dv:F0}, and {before:F0} with one less");
                before = Math.Min(before, s.Dv);
            }
        }
    }

    /// <summary>The legs join up in time and place, and the map draws all of them.</summary>
    private static void Whole(PlanSystem system, PlanSolution s, string name, Action<bool, string> check)
    {
        for (int i = 0; i < s.Legs.Count; i++)
        {
            PlanLeg leg = s.Legs[i];
            check(Math.Abs(s.Span(i).To - s.Stops[i + 1].T) < 1e-6 && (i == 0 || s.Span(i).From >= s.Span(i - 1).To - 1e-6), $"{name}: leg {i + 1} ends at its event, and after the leg before it");
            check((s.Stops[i].Direct || leg.Begins >= s.Stops[i].T - 1e-6) && leg.Begins <= leg.Depart + 1e-9, $"{name}: leg {i + 1} begins after the event before it, {leg.Begins:F4} {leg.Depart:F4} against {s.Stops[i].T:F4}, direct {s.Stops[i].Direct}");
            V3[] path = leg.Whole(200);
            check(path.All(p => double.IsFinite(p.Length)), $"{name}: leg {i + 1} is drawn");
            check((path[^1] - leg.To).Length < 1e-3 * leg.To.Length, $"{name}: leg {i + 1} is drawn to its end");
            if (leg.Lead.Count > 0)
            {
                check((leg.Lead[^1].Path(leg.Mu, 50)[^1] - leg.From).Length < 0.02 * leg.From.Length, $"{name}: leg {i + 1} joins the orbit before it, {(leg.Lead[^1].Path(leg.Mu, 50)[^1] - leg.From).Length:F0} km of {leg.From.Length:F0}");
                check(Math.Abs(leg.Lead[^1].To - leg.Depart) < 1e-3, $"{name}: the orbit before leg {i + 1} ends at its burn");
            }
            // Where the coast leads, with its turns.
            if (leg.Burn == null)
            {
                (V3 r, _) = Coast(leg.From, leg.Velocity, leg.Days, leg.Mu);
                check((r - leg.To).Length < 1e-3 * leg.To.Length + 5.0, $"{name}: leg {i + 1} comes to its end, {(r - leg.To).Length:F0} km off");
            }
            PlanScene map = PlanScene.Map(system, s.Plan, s, leg.Centre, i);
            check(map.Lines.Any(l => l.Leg == i && l.Points.Length > 2), $"{name}: the map has leg {i + 1}");
            check(map.Lines.All(l => l.Points.All(p => double.IsFinite(p.Length))), $"{name}: the map of leg {i + 1} has no gaps");
        }
        for (int i = 0; i < s.Stops.Count; i++)
        {
            PlanScene scene = PlanScene.Event(system, s, i, null);
            check(scene.Lines.All(l => l.Points.All(p => double.IsFinite(p.Length))), $"{name}: the picture of event {i + 1} has no gaps");
        }
    }

    /// <summary>Lambert arcs with full turns end where they should, and at each count there are a fast and a slow one.</summary>
    private static void Turns(PlanSystem system, Action<bool, string> check)
    {
        PlanBody saturn = system["SATURN"], titan = system["TITAN"], rhea = system["RHEA"];
        int seen = 0;
        for (int k = 0; k < 40; k++)
        {
            double t = 12053.0 + 1.7 * k, days = 14.0 + k;
            V3 p = titan.Orbit.At(t).R, q = rhea.Orbit.At(t + days).R;
            int most = MostTurns(p, q, days, saturn.Mu);
            for (int n = -most; n <= most; n++)
            {
                if (Lambert(p, q, days, saturn.Mu, turns: n) is not { } arc)
                    continue;
                (V3 r, V3 v) = Coast(p, arc.V1, days, saturn.Mu);
                check((r - q).Length < 1e-4 * q.Length, $"an arc with {n} turns ends at its target, {(r - q).Length:F1} km off");
                seen += n != 0 ? 1 : 0;
            }
        }
        check(seen > 40, $"arcs with turns, {seen}");
    }

    /// <summary>What clicks on moons do to a plan.</summary>
    private static void Clicks(PlanSystem system, Action<bool, string> check)
    {
        string Text(MissionPlan p) => string.Join(" ", p.Events.Select((e, i) => e.Body + ":" + (i == 0 ? "Start" : PlanEdit.KindOf(system, p, i)) + (e.Means == Means.Air && e.Then == Outcome.PassOn ? "/Air" : "")));
        MissionPlan New(string from) => new() { Events = new[] { PlanEdit.Start(system[from]) }, Earliest = 12053.0, Window = 800.0 };
        MissionPlan Add(MissionPlan p, string body) => PlanEdit.Append(system, p, body, out string answer) ?? throw new InvalidOperationException(answer);
        void Is(MissionPlan p, string text, string what) => check(Text(p) == text, $"{what}: {Text(p)}");

        Is(Add(New("EARTH"), "TITAN"), "EARTH:Start SATURN:Entry TITAN:Orbit", "a moon of another planet");
        MissionPlan orbit = Add(New("EARTH"), "SATURN");
        Is(orbit, "EARTH:Start SATURN:Orbit", "a planet");
        int at = PlanEdit.OrbitOfMoon(system, orbit, "TITAN");
        check(at == 1, "a moon has to say where it goes when the plan has an orbit about its planet");
        check(PlanEdit.OrbitOfMoon(system, orbit, "CALLISTO") < 0 && PlanEdit.OrbitOfMoon(system, New("EARTH"), "TITAN") < 0 && PlanEdit.OrbitOfMoon(system, orbit, "MARS") < 0, "others need not");
        MissionPlan before = PlanEdit.PutMoon(system, orbit, at, "TITAN", MoonPlace.Before, out _)!;
        Is(before, "EARTH:Start SATURN:Entry TITAN:Flyby/Air SATURN:Orbit", "a moon before the orbit");
        check(PlanEdit.AssistOf(system, before, 3) == "TITAN" && PlanEdit.TakesAssist(system, before, 3) && !PlanEdit.TakesAssist(system, before, 1), "the assist shows on the orbit");
        MissionPlan two = PlanEdit.Append(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["MARS"]) } }, "PHOBOS", out _)!;
        Is(PlanEdit.Append(system, two, "DEIMOS", out _)!, "MARS:Start PHOBOS:Rendezvous DEIMOS:Rendezvous", "one small moon of Mars after the other");
        two = PlanEdit.Append(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]) } }, "PHOBOS", out _)!;
        Is(PlanEdit.Append(system, two, "DEIMOS", out _)!, "EARTH:Start MARS:Orbit PHOBOS:Rendezvous DEIMOS:Rendezvous", "both small moons of Mars from Earth");
        MissionPlan held = orbit.With(at, orbit.Events[at] with { Hold = 15000.0 });
        check(PlanEdit.SetAssist(system, held, at, "TITAN", out int after).Events[after].Hold == null, "a moon before an orbit releases the date held there");
        Is(PlanEdit.PutMoon(system, orbit, at, "TITAN", MoonPlace.After, out _)!, "EARTH:Start SATURN:Orbit TITAN:Orbit", "a moon after the orbit");
        Is(PlanEdit.PutMoon(system, orbit, at, "TITAN", MoonPlace.Instead, out _)!, "EARTH:Start SATURN:Entry TITAN:Orbit", "a moon in the place of the orbit");
        Is(PlanEdit.SetAssist(system, before, 3, "RHEA", out int now), "EARTH:Start SATURN:Entry RHEA:Flyby SATURN:Orbit", "another moon");
        check(now == 3, "the orbit keeps its page");
        Is(PlanEdit.SetAssist(system, before, 3, "", out now), "EARTH:Start SATURN:Orbit", "no moon");
        check(now == 1, "the page follows the orbit");
        check(PlanEdit.OrbitOfMoon(system, before, "RHEA") == 3, "a moon after an assist");
        Is(PlanEdit.PutMoon(system, before, 3, "RHEA", MoonPlace.After, out _)!, "EARTH:Start SATURN:Entry TITAN:Flyby/Air SATURN:Orbit RHEA:Orbit", "on to a moon after an assist");
        Is(Add(Add(Add(New("TITAN"), "TITAN X"), "RHEA"), "ENCELADUS"), "TITAN:Start TITAN X:Rendezvous RHEA:Orbit ENCELADUS:Orbit", "moons after a craft at the first of them");
        MissionPlan Without(MissionPlan p, int i) => PlanEdit.Remove(system, p, i);
        Is(Without(before, 2), "EARTH:Start SATURN:Orbit", "the assist deleted");
        Is(Without(Add(New("EARTH"), "TITAN"), 2), "EARTH:Start", "the only moon deleted, and the event that was only there for it");
        check(PlanEdit.Append(system, orbit, "SATURN", out string again) == null && again.Length > 0, "the same planet twice in a row is refused with a reason: " + again);
        // Every kind on offer can be set, and stays.
        foreach (MissionPlan plan in new[] { orbit, before, Add(New("EARTH"), "TITAN"), Add(Add(New("EARTH"), "TITAN"), "EARTH"), Add(New("EARTH"), "MOON"), Add(Add(New("EARTH"), "MOON"), "EARTH"), Add(Add(New("EARTH"), "MARS"), "EARTH") })
        {
            for (int i = 1; i <= plan.Last; i++)
            {
                List<EventKind> kinds = PlanEdit.KindsAt(system, plan, i);
                check(kinds.Distinct().Count() == kinds.Count && kinds.Contains(PlanEdit.KindOf(system, plan, i)), $"{Text(plan)}: E{i + 1} is one of its kinds {string.Join(" ", kinds)}");
                foreach (EventKind kind in kinds)
                {
                    MissionPlan next = PlanEdit.SetKind(system, plan, i, kind);
                    int on = Enumerable.Range(1, next.Last).LastOrDefault(k => next.Events[k].Body == plan.Events[i].Body && k <= i + 1);
                    check(on > 0 && PlanEdit.KindOf(system, next, on) == kind, $"{Text(plan)}: E{i + 1} to {kind} gives {Text(next)}");
                }
            }
        }
    }
}
