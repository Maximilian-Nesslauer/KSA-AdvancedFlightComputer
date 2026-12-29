using System.Collections.Concurrent;
using System.Globalization;
using System.Text;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Plans flown by a pilot whose burns end early or late. The page has to bring the craft into the orbit asked for all the same, and may not call an orbit into the ground complete.</summary>
internal static class Sloppy
{
    private sealed record Case(string Name, string[] Bodies, double Most, Func<NextKind, int, double> Share);

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose, string? only = null)
    {
        PlanSystem system = Flights.WithSpheres(points, Entries.Air);
        Func<NextKind, int, double> All(double share) => (_, _) => share;
        Func<NextKind, int, double> First(double share) => (_, n) => n == 0 ? share : 1.0;
        // The first capture only.
        Func<NextKind, int, double> Capture(double share) { bool done = false; return (k, _) => k == NextKind.Capture && !done && (done = true) ? share : 1.0; }
        string[] moon = { "EARTH", "MOON" }, mars = { "EARTH", "MARS" }, titan = { "EARTH", "SATURN", "TITAN" }, tour = { "TITAN", "RHEA" }, jupiter = { "GANYMEDE", "CALLISTO" };
        var cases = new List<Case>();
        // The most that the flight may cost over the plan, as a share and with 150 m/s.
        foreach (string[] bodies in new[] { moon, mars, tour, jupiter })
        {
            string name = string.Join(" ", bodies);
            cases.Add(new($"{name}, all 2 % short", bodies, 0.25, All(0.98)));
            cases.Add(new($"{name}, all 2 % over", bodies, 0.25, All(1.02)));
            cases.Add(new($"{name}, start 2 % over", bodies, 0.25, First(1.02)));
            cases.Add(new($"{name}, start 3 % short", bodies, 0.25, First(0.97)));
            cases.Add(new($"{name}, capture at half", bodies, 0.4, Capture(0.5)));
            cases.Add(new($"{name}, capture at 90 %", bodies, 0.3, Capture(0.9)));
            cases.Add(new($"{name}, capture 10 % over", bodies, 0.3, Capture(1.1)));
            cases.Add(new($"{name}, no capture", bodies, 0.8, Capture(0.0)));
        }
        cases.Add(new("EARTH TITAN, all 2 % short", titan, 0.25, All(0.98)));
        cases.Add(new("EARTH TITAN, capture at 90 %", titan, 0.25, Capture(0.9)));
        if (only != null)
            cases.RemoveAll(c => !c.Name.Contains(only, StringComparison.OrdinalIgnoreCase));
        var lines = new ConcurrentBag<string>();
        Parallel.ForEach(cases, new ParallelOptions { MaxDegreeOfParallelism = 6 }, c =>
        {
            string log = One(system, c, (ok, what) => { lock (lines) check(ok, what); });
            lines.Add(log);
        });
        if (verbose)
            foreach (string line in lines.Order())
                Console.WriteLine(line);
    }

    private static string One(PlanSystem system, Case c, Action<bool, string> check)
    {
        var log = new StringBuilder("SLOPPY " + c.Name + "\n");
        PlanEvent[] events = c.Bodies.Skip(1).Select(b => PlanEdit.Make(system[b], GoalChoice.Capture)).Prepend(PlanEdit.Start(system[c.Bodies[0]])).ToArray();
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = events, Earliest = 12053.0 }));
        check(s.Ok, c.Name + ": " + s.Failure);
        if (!s.Ok)
            return log.ToString();
        PlanBody home = system[events[0].Body];
        PlanLeg first = s.Legs[0];
        V3 normal = first.Leaving is { } far ? home.FromBody(PlanLimits.Lowest(home.ToBody(far))) : V3.Cross(first.From, first.Velocity).Unit(), u = Basis(normal).U;
        double rp = home.Radius + events[0].Pe;
        var sim = new Flights.Sim(system, new CraftState(home.Name, u * rp, V3.Cross(normal, u) * Math.Sqrt(home.Mu / rp), Math.Max(12053.0, s.Stops[0].T - 2.0)));
        PlanFlight flight = PlanFlight.Of(system, s, "TEST");
        var limits = new CraftLimits(0.15, 0.003, 0.01);
        FlownStop last = flight.Stops[^1];
        PlanBody target = system[last.Body];
        double spent = 0.0;
        int burns = 0;
        string end = "NO END";
        for (int step = 0; step < 80; step++)
        {
            flight = flight.At(system, sim.S);
            NextBurn b = PlanNext.Find(system, flight, sim.S, limits);
            log.Append(CultureInfo.InvariantCulture, $"  {sim.S.T:F2} at {(sim.S.Centre.Length == 0 ? "STAR" : sim.S.Centre)}: {b.Kind} {b.Target} {b.Dv:F1} m/s at {b.T:F2} {b.Why} until {b.Until:F2} due {b.Due:F1}\n");
            if (!b.Ready)
            {
                end = b.Why;
                if (!b.Why.StartsWith("ON COURSE") && !b.Why.StartsWith("NEXT TRIM") && !b.Why.StartsWith("LEAVING") && !b.Why.StartsWith("PERIAPSIS IS TOO CLOSE"))
                    break;
                check(b.Until > sim.S.T || b.Why == "ON COURSE" || b.Why.StartsWith("PERIAPSIS"), $"{c.Name}: {b.Why} says when it is over");
                if (b.Why.StartsWith("PERIAPSIS"))
                    sim.To(sim.S.T + limits.LeadDays);
                else
                    sim.Cross(4000.0);
                continue;
            }
            sim.To(b.T);
            check(sim.S.Centre == b.Centre, $"{c.Name}: {b.Kind} about {b.Centre}, craft at {sim.S.Centre}");
            if (sim.S.Centre != b.Centre)
                break;
            double share = c.Share(b.Kind, burns++);
            sim.S = sim.S with { V = sim.S.V + b.Change * share };
            spent += share * b.Dv;
            flight = flight.With(b);
        }
        check(end == "PLAN COMPLETE" && sim.S.Centre == last.Body, $"{c.Name}: ends at {sim.S.Centre} with {end}");
        if (sim.S.Centre != last.Body)
            return log.ToString();
        (double pe, double e, _) = PlanNext.Shape(sim.S.R, sim.S.V, target.Mu);
        double ap = e < 1.0 ? pe * (1.0 + e) / (1.0 - e) : double.PositiveInfinity;
        double Loose(double r) => 1.01 * Math.Max(15.0, 0.1 * (r - target.Radius));
        log.Append(CultureInfo.InvariantCulture, $"  END {pe - target.Radius:F0} x {ap - target.Radius:F0} km, {last.Pe - target.Radius:F0} x {last.Ap - target.Radius:F0} asked, {spent:F0} m/s, {s.Dv:F0} planned, {sim.S.T - s.Stops[^1].T:F1} d late\n");
        check(Math.Abs(pe - last.Pe) < Loose(last.Pe) && Math.Abs(ap - last.Ap) < Loose(last.Ap), FormattableString.Invariant($"{c.Name}: ends in {pe - target.Radius:F0} x {ap - target.Radius:F0} km, {last.Pe - target.Radius:F0} x {last.Ap - target.Radius:F0} asked"));
        check(spent < s.Dv * (1.0 + c.Most) + 150.0, $"{c.Name}: {spent:F0} m/s flown, {s.Dv:F0} planned");
        return log.ToString();
    }
}
