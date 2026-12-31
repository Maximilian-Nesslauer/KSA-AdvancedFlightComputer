using System.Collections.Concurrent;
using System.Globalization;
using System.Text;
using System.Text.Json;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Flights with one burn that ends off, flown on with the held plan and with the rest solved again after each burn. Run with "again".</summary>
internal static class Again
{
    /// <param name="Percent">What the burn has too much, and <paramref name="Deg"/> how far it points off in the plane of the flight.</param>
    /// <param name="Bad">The burn that ends off, counted over those above 20 m/s, or -1 for a clean flight.</param>
    /// <param name="Over">The most the flight solved again may cost over the clean one of the held plan, m/s.</param>
    private sealed record Case(string Name, string[] Bodies, double Start, double Window, double Percent, double Deg, double Over, int Bad = 0)
    {
        public Func<PlanEvent, PlanEvent>? Edit { get; init; }
        public PlanAim Aim { get; init; }
        /// <summary>The body where the plan stops on its way, or null.</summary>
        public string? Stay { get; init; }
    }

    private sealed record Flown(double Dv, bool Done, string End, List<string> Burns, int Large, int Taken, int Solves, double Ms, double T, PlanFlight Flight, PlanSystem System);

    private static string F(FormattableString s) => FormattableString.Invariant(s);

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose, string? only = null)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        string[] evm = { "EARTH", "VENUS", "MARS" }, evej = { "EARTH", "VENUS", "EARTH", "JUPITER" }, eej = { "EARTH", "EARTH", "JUPITER" };
        if (only is null or "parts")
            Parts(system, check);
        var cases = new List<Case>();
        void Add(string name, string[] bodies, double start, double window, params (double Percent, double Deg, double Over)[] errors)
        {
            cases.Add(new(name + " clean", bodies, start, window, 0.0, 0.0, 15.0, -1));
            foreach ((double percent, double deg, double over) in errors)
                cases.Add(new(name + (deg > 0.0 ? F($" {deg} deg") : F($" {percent:+0;-0} %")), bodies, start, window, percent, deg, over));
        }
        Add("EARTH VENUS MARS", evm, 12053.0, 700.0, (-5.0, 0.0, 650.0), (-2.0, 0.0, 250.0), (2.0, 0.0, 400.0), (5.0, 0.0, 950.0));
        Add("EARTH VENUS EARTH JUPITER", evej, 12053.0, 700.0, (-5.0, 0.0, 250.0), (-2.0, 0.0, 110.0), (2.0, 0.0, 300.0), (5.0, 0.0, 650.0));
        Add("EARTH VENUS EARTH JUPITER 12853", evej, 12853.0, 400.0, (0.0, 2.0, 200.0));
        Add("EARTH EARTH JUPITER", eej, 12053.0, 400.0, (1.0, 0.0, 150.0));
        cases.Add(new("EARTH VENUS MARS limits +2 %", evm, 12053.0, 700.0, 2.0, 0.0, 500.0) { Edit = e => e.Then == Outcome.Orbit ? e with { Limits = e.Limits.With(LimitOn.Speed, new Bound(null, 5.0)) } : e });
        cases.Add(new("EARTH VENUS MARS least time -2 %", evm, 12053.0, 700.0, -2.0, 0.0, 500.0) { Aim = PlanAim.LeastTime });
        cases.Add(new("EARTH MARS stay EARTH -2 %", new[] { "EARTH", "MARS", "EARTH" }, 12053.0, 900.0, -2.0, 0.0, 400.0) { Stay = "MARS" });
        cases.Add(new("EARTH JUPITER CALLISTO -2 %", new[] { "EARTH", "JUPITER", "CALLISTO" }, 12053.0, 700.0, -2.0, 0.0, 400.0) { Stay = "JUPITER" });
        // Moons after a capture at their planet, with a pass that has to keep its date. The plan has its own way there from the orbit after the capture.
        void Moons(string bodies, double start, string planet, double pe, double ap, params (double Percent, int Bad, double Over)[] errors)
        {
            foreach ((double percent, int bad, double over) in errors.Prepend((0.0, -1, 15.0)))
                cases.Add(new(bodies + (bad < 0 ? " clean" : F($" {percent:+0;-0} %") + (bad > 0 ? " at " + planet : "")), bodies.Split(' '), start, 700.0, percent, 0.0, over, bad) { Stay = planet, Edit = e => e.Body == planet ? e with { Pe = pe, Ap = ap } : e });
        }
        Moons("EARTH SATURN TITAN RHEA", 12053.0, "SATURN", 1e5, 3e6, (-2.0, 0, 250.0));
        Moons("EARTH SATURN TITAN IAPETUS", 12353.0, "SATURN", 1e5, 3e6, (-2.0, 0, 250.0), (-10.0, 3, 300.0));
        Moons("EARTH JUPITER GANYMEDE CALLISTO", 12053.0, "JUPITER", 3e5, 4e6, (2.0, 0, 700.0));
        Moons("EARTH VENUS EARTH JUPITER GANYMEDE CALLISTO", 12053.0, "JUPITER", 3e5, 4e6, (-2.0, 0, 250.0));
        // A craft that is about the star already, on an orbit of its own.
        (V3 r, V3 v) = system["EARTH"].Orbit.At(12060.0);
        PlanBody craft = PlanBody.Point("TEST", null, PlanEllipse.Of(r * 1.1, v * 1.02, 12050.0, system.Mu));
        var withCraft = new PlanSystem(system.Star, system.Mu, system.All.Append(craft));
        cases.Add(new("TEST VENUS MARS +2 %", new[] { "TEST", "VENUS", "MARS" }, 12053.0, 700.0, 2.0, 0.0, 400.0));
        if (only != null)
            cases.RemoveAll(c => !c.Name.Contains(only, StringComparison.OrdinalIgnoreCase));
        var lines = new ConcurrentDictionary<int, string>();
        Parallel.For(0, cases.Count, new ParallelOptions { MaxDegreeOfParallelism = 2 }, i => lines[i] = One(cases[i].Bodies[0] == craft.Name ? withCraft : system, cases[i], verbose, (ok, what) => { lock (lines) check(ok, what); }));
        Console.WriteLine($"{"",-42}{"PLAN",6}{"CLEAN",7}{"HELD",7}{"AGAIN",7}  TAKEN/SOLVED");
        foreach ((int _, string line) in lines.OrderBy(l => l.Key))
            Console.WriteLine(line);
    }

    // Without the trims.
    private static int Count(Flown f) => f.Large;

    private static string One(PlanSystem system, Case c, bool verbose, Action<bool, string> check)
    {
        PlanEvent[] events = c.Bodies.Select((b, i) => i == 0 ? PlanEdit.Start(system[b]) : PlanEdit.Make(system[b], i < c.Bodies.Length - 1 && b != c.Stay ? GoalChoice.Flyby : GoalChoice.Capture)).Select(e => c.Edit?.Invoke(e) ?? e).ToArray();
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = events, Earliest = c.Start, Window = c.Window, Aim = c.Aim }), default, new PlanRefine { Islands = 1 });
        check(s.Holds, c.Name + ": " + s.Failure);
        if (!s.Holds)
            return c.Name + ": " + s.Failure;
        Flown clean = Fly(system, s, c with { Bad = -1 }, false, null), held = c.Bad < 0 ? clean : Fly(system, s, c, false, null), again = Fly(system, s, c, true, check);
        check(again.Done, $"{c.Name}: arrives: {again.End}");
        if (c.Bodies.Contains("TITAN") || c.Bodies.Contains("GANYMEDE"))
            check(clean.Done && clean.Dv < s.Dv + 300.0, F($"{c.Name}: the clean flight costs {clean.Dv:F0} m/s, planned {s.Dv:F0}"));
        check(again.Dv < clean.Dv + c.Over, F($"{c.Name}: flown for {again.Dv:F0} m/s, clean {clean.Dv:F0} and at most {c.Over:F0} more"));
        check(!held.Done || again.Dv < held.Dv + 15.0, F($"{c.Name}: flown for {again.Dv:F0} m/s, {held.Dv:F0} with the held plan"));
        // Every change saves something, so there are few of them, and no more burns than the held plan has.
        check(again.Taken <= 2 && (!held.Done || Count(again) <= Count(held) + 1), $"{c.Name}: {again.Taken} changes and {Count(again)} burns, {Count(held)} with the held plan");
        if (c.Name == "EARTH EARTH JUPITER +1 %")
            check(Count(held) == 4 && Count(again) == 3, $"{c.Name}: the correction and the burn on the way are one, {Count(again)} burns");
        if (c.Aim == PlanAim.LeastTime && held.Done)
            check(again.T < held.T + 3.0, F($"{c.Name}: there on {again.T:F1}, {held.T:F1} with the held plan"));
        var text = new StringBuilder(F($"{c.Name,-42}{s.Dv,6:F0}{clean.Dv,7:F0}{(held.Done ? held.Dv : double.NaN),7:F0}{(again.Done ? again.Dv : double.NaN),7:F0}  {again.Taken}/{again.Solves} {again.Ms / Math.Max(1, again.Solves):F0} ms"));
        if (verbose)
            text.Append("\n   held  " + string.Join(" ", held.Burns) + "\n   again " + string.Join(" ", again.Burns));
        return text.ToString();
    }

    // The parts that need no flight: the save, the burn that is offered, and what tells a flown burn from one that was not.
    private static void Parts(PlanSystem system, Action<bool, string> check)
    {
        var plan = PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system["EARTH"]), PlanEdit.Make(system["MARS"], GoalChoice.Capture) }, Earliest = 12800.0 });
        PlanSolution s = PlanSolver.Solve(system, plan);
        PlanFlight flight = PlanFlight.Of(system, s, "TEST");
        string old = JsonSerializer.Serialize(flight);
        check(!old.Contains("Fix") && !old.Contains("Due") && !old.Contains("Changed") && !old.Contains("Trim"), "a flight that was not solved again is saved as before");
        PlanFlight read = JsonSerializer.Deserialize<PlanFlight>(old)!;
        check(read is { Due: false, Changed: null } && read.Legs.SequenceEqual(flight.Legs), "a flight of an older save loads");
        FlownLeg leg = flight.Legs[0];
        double at = leg.Depart + 30.0;
        PlanFlight fix = flight with { Legs = new[] { leg with { FixAt = at, FixChange = new V3(0.05, 0.0, 0.0) } }, Changed = new PlanChange(-50.0, 3.0, at) };
        PlanFlight again = JsonSerializer.Deserialize<PlanFlight>(JsonSerializer.Serialize(fix with { Due = true }))!;
        check(again.Due && again.Changed == fix.Changed && again.Legs[0].FixAt == at && again.Legs[0].FixChange == fix.Legs[0].FixChange, "a flight that was solved again is saved with its correction");
        PlanFlight after = fix.With(new NextBurn { Kind = NextKind.Correction, Centre = "", Target = "MARS", T = at });
        check(after is { Due: true, Changed: null } && after.Legs[0].FixAt == null && after.Legs[0].Arrive == leg.Arrive, "a flown correction is not offered again");
        PlanBody earth = system["EARTH"];
        double r = earth.Radius + 200.0, v = Math.Sqrt(earth.Mu / r);
        var before = new CraftState("EARTH", new V3(r, 0.0, 0.0), new V3(0.0, v, 0.0), 0.0);
        double t = 400.3 * 2.0 * Math.PI * r / v / DayS;
        (V3 rb, V3 vb) = Coast(before.R, before.V, t, earth.Mu);
        var change = vb.Unit() * 1.0;
        foreach (double share in new[] { 0.0, 0.01, 0.1, 0.5, 1.0, 1.05 })
        {
            (V3 rn, V3 vn) = Coast(rb, vb + change * share, 0.7, earth.Mu);
            double seen = CraftBurn.Share(earth.Mu, before, t, change, new CraftState("EARTH", rn, vn, t + 0.7));
            check(Math.Abs(seen - share) < 0.1 && (seen > 0.05) == (share > 0.05), F($"{share:P0} of a burn is seen as {seen:P1}"));
        }
    }

    private static CraftState Start(PlanBody home, PlanSolution s)
    {
        double rp = home.Radius + s.Plan.Events[0].Pe, at = s.Stops[0].T - 2.0;
        if (home.Craft)
            return home.Orbit.At(at) is var (r, v) ? new CraftState("", r, v, at) : default;
        V3 normal = home.FromBody(PlanLimits.Lowest(home.ToBody(s.Legs[0].Leaving!.Value))), u = Basis(normal).U;
        return new CraftState(home.Name, u * rp, V3.Cross(normal, u) * Math.Sqrt(home.Mu / rp), at);
    }

    private static Flown Fly(PlanSystem system, PlanSolution s, Case c, bool solves, Action<bool, string>? check)
    {
        PlanBody home = system[s.Plan.Events[0].Body];
        var sim = new Flights.Sim(system, Start(home, s));
        PlanFlight flight = PlanFlight.Of(system, s, "TEST");
        FlownStop last = flight.Stops[^1];
        var limits = new CraftLimits(0.15, 0.003, 0.01);
        var burns = new List<string>();
        double dv = 0.0, ms = 0.0;
        int large = 0, flown = 0, taken = 0, count = 0;
        bool off = false;
        for (int step = 0; step < 80; step++)
        {
            flight = flight.At(system, sim.S);
            if (solves && flight.Due && PlanAgain.Can(system, flight, sim.S))
            {
                // As the page does it: a save between is no matter.
                flight = JsonSerializer.Deserialize<PlanFlight>(JsonSerializer.Serialize(flight))! with { Due = false };
                var clock = System.Diagnostics.Stopwatch.StartNew();
                PlanAgain found = PlanAgain.Find(system, flight, sim.S, limits, new PlanRefine { Islands = 1 });
                ms += clock.ElapsedMilliseconds;
                count++;
                burns.Add(F($"[{(found.Flight != null ? "TAKEN" : found.Why)} {found.Held:F0} -> {found.New:F0}]"));
                if (found.Flight is { } next)
                {
                    PlanSolution was = flight.Solved!.In(system, flight.Plan!)!, now = next.Solved!.In(system, next.Plan!)!;
                    check?.Invoke(ReferenceEquals(next.Plan, flight.Plan) && next.Leg == flight.Leg && next.Stops.Select(x => x.Body).SequenceEqual(flight.Stops.Select(x => x.Body)) && now.Plan.Events.SequenceEqual(was.Plan.Events), $"{c.Name}: the events keep their numbers and limits");
                    check?.Invoke(next.Stops.Take(flight.Leg + 1).SequenceEqual(flight.Stops.Take(flight.Leg + 1)) && next.Legs.Take(flight.Leg).SequenceEqual(flight.Legs.Take(flight.Leg)), $"{c.Name}: what is flown stays");
                    check?.Invoke(now.Holds && PlanCheck.Breaches(system, now).All(b => b.Event <= flight.Leg), $"{c.Name}: the new rest holds its limits");
                    check?.Invoke(Math.Abs(now.Dv - now.Stops.Sum(x => x.Dv) - now.Legs.Sum(l => l.BurnDv)) < 1e-6 && Math.Abs(next.Legs[next.Leg].Arrive - now.Legs[next.Leg].Arrive) < 1e-9, $"{c.Name}: the new plan adds up");
                    NextBurn after = PlanNext.Find(system, next, sim.S, limits);
                    check?.Invoke(after.Kind != NextKind.Departure, $"{c.Name}: the first burn is a correction and no departure, {after.Kind} {after.Dv:F0} {after.Why}");
                    (flight, taken) = (next, taken + 1);
                }
            }
            NextBurn b = PlanNext.Find(system, flight, sim.S, limits);
            // A player who does not finish the departure inside the sphere.
            if (off && b.Ready && b.Kind == NextKind.Departure && flight.Leg == 0 && sim.S.Centre == home.Name)
            {
                sim.Cross(4000.0);
                continue;
            }
            if (!b.Ready)
            {
                if (sim.S.Centre == last.Body && flight.Leg == flight.Legs.Count - 1 || !b.Why.StartsWith("ON COURSE") && !b.Why.StartsWith("NEXT TRIM") && !b.Why.StartsWith("LEAVING") && !b.Why.StartsWith("NO BURN AT") && !b.Why.StartsWith("TOO LATE FOR"))
                    return new(dv, b.Why == "PLAN COMPLETE", b.Why, burns, flown, taken, count, ms, sim.S.T, flight, system);
                sim.Cross(4000.0);
                continue;
            }
            sim.To(b.T);
            if (sim.S.Centre != b.Centre)
                return new(dv, false, "OTHER SPHERE", burns, flown, taken, count, ms, sim.S.T, flight, system);
            V3 change = b.Change;
            if (!off && c.Bad >= 0 && b.Dv > 20.0 && large++ == c.Bad)
            {
                off = true;
                change = (change * Math.Cos(c.Deg * Deg) + V3.Cross(V3.Cross(sim.S.R, change).Unit(), change) * Math.Sin(c.Deg * Deg)) * (1.0 + 0.01 * c.Percent);
            }
            sim.S = sim.S with { V = sim.S.V + change };
            dv += 1000.0 * change.Length;
            flown += change.Length > 0.02 ? 1 : 0;
            burns.Add(F($"{b.Kind}@{sim.S.T:F0}:{1000.0 * change.Length:F0}"));
            flight = flight.With(b);
        }
        return new(dv, false, "NO END", burns, flown, taken, count, ms, sim.S.T, flight, system);
    }
}
