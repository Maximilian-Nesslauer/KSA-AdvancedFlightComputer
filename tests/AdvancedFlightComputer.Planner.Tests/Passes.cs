using System.Diagnostics;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Moons passed on the way in to a planet and on the way out of it.</summary>
internal static class Passes
{
    /// <summary>What the best unpowered pass of a moon takes off the stop at its planet for an arrival, m/s, from many dates and a dense set of passes. It shares nothing with the search of the solver.</summary>
    private static double Gain(PlanBody planet, PlanBody moon, PlanEvent stop, double t, V3 v)
    {
        const int Dates = 1000;
        double low = planet.Radius + stop.Pe, orbit = PlanCosts.SpeedAtPe(planet, stop.Pe, stop.Ap), least = moon.Radius + PlanEdit.Make(moon, GoalChoice.Flyby).MinAlt;
        double Burn(double energy) => 1000.0 * (Math.Sqrt(2.0 * (energy + planet.Mu / low)) - orbit);
        var best = new double[Dates];
        Parallel.For(0, Dates, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
        {
            best[i] = double.PositiveInfinity;
            foreach (int side in new[] { -1, 1 })
            {
                if (PlanHyperbola.Meet(planet, moon, t + i * moon.Period / Dates, v, side) is not { } m)
                    continue;
                V3 vt = moon.Orbit.At(m.T).V, u = m.V - vt, x = u.Unit(), y = V3.Cross(x, new V3(0.0, 0.0, 1.0)).Unit(), z = V3.Cross(x, y);
                for (int a = 0; a < 90; a++)
                {
                    for (double pe = least; pe < moon.Sphere; pe *= 1.08)
                    {
                        double turn = 2.0 * Math.Asin(1.0 / (1.0 + pe * V3.Dot(u, u) / moon.Mu)), g = a * 4.0 * Deg;
                        V3 w = vt + (x * Math.Cos(turn) + (y * Math.Cos(g) + z * Math.Sin(g)) * Math.Sin(turn)) * u.Length, h = V3.Cross(m.R, w);
                        double p = V3.Dot(h, h) / planet.Mu, energy = V3.Dot(w, w) / 2.0 - planet.Mu / m.R.Length, rp = p / (1.0 + Math.Sqrt(Math.Max(0.0, 1.0 + 2.0 * energy * p / planet.Mu)));
                        // Close to the periapsis asked for is near enough: the date takes up the rest.
                        if (V3.Dot(m.R, w) < 0.0 && Math.Abs(rp - low) < 0.02 * low)
                            best[i] = Math.Min(best[i], Burn(energy));
                    }
                }
            }
        });
        return Burn(V3.Dot(v, v) / 2.0) - best.Min();
    }

    public static void Run(PlanSystem system, Action<bool, string> check, bool verbose)
    {
        PlanEvent E(string body, GoalChoice goal, Func<PlanEvent, PlanEvent>? with = null) => PlanEdit.Make(system[body], goal) is var e && with != null ? with(e) : e;
        PlanEvent From(string body) => PlanEdit.Start(system[body]);
        const GoalChoice Fly = GoalChoice.Flyby, Stop = GoalChoice.Capture;
        var cases = new (string Name, PlanEvent[] Events)[]
        {
            ("SATURN", new[] { From("EARTH"), E("SATURN", Stop) }),
            ("TITAN PASS, SATURN", new[] { From("EARTH"), E("TITAN", Fly), E("SATURN", Stop) }),
            ("HIGH SATURN", new[] { From("EARTH"), E("SATURN", Stop, e => e with { Pe = 100000.0 }) }),
            ("TITAN PASS, HIGH SATURN", new[] { From("EARTH"), E("TITAN", Fly), E("SATURN", Stop, e => e with { Pe = 100000.0 }) }),
            ("TITAN PASS, SATURN INC 40", new[] { From("EARTH"), E("TITAN", Fly), E("SATURN", Stop, e => e with { Inc = 40.0 }) }),
            ("TITAN PASS LAST", new[] { From("EARTH"), E("TITAN", Fly) }),
            ("CALLISTO PASS, GANYMEDE", new[] { From("EARTH"), E("CALLISTO", Fly), E("GANYMEDE", Stop) }),
            ("GANYMEDE", new[] { From("EARTH"), E("GANYMEDE", Stop) }),
            ("GANYMEDE PASS, JUPITER, SATURN", new[] { From("EARTH"), E("GANYMEDE", Fly), E("JUPITER", Stop), E("SATURN", Stop) }),
            ("JUPITER, CALLISTO PASS, SATURN", new[] { From("EARTH"), E("JUPITER", Stop), E("CALLISTO", Fly), E("SATURN", Stop) }),
            ("JUPITER, SATURN", new[] { From("EARTH"), E("JUPITER", Stop), E("SATURN", Stop) }),
            ("CALLISTO PASS, SATURN", new[] { From("EARTH"), E("CALLISTO", Fly), E("SATURN", Stop) }),
            ("CALLISTO, SATURN", new[] { From("EARTH"), E("CALLISTO", Stop), E("SATURN", Stop) }),
            ("MOON PASS, MARS", new[] { From("EARTH"), E("MOON", Fly), E("MARS", Stop) }),
            ("FROM MOON, MARS", new[] { From("MOON"), E("MARS", Stop) }),
            ("FROM GANYMEDE, EARTH", new[] { From("GANYMEDE"), E("EARTH", Stop) }),
        };
        var lines = new string[cases.Length];
        var solved = new PlanSolution[cases.Length];
        var fails = new List<(bool, string)>[cases.Length];
        Parallel.For(0, cases.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
        {
            (string name, PlanEvent[] events) = cases[i];
            var clock = Stopwatch.StartNew();
            var found = fails[i] = new List<(bool, string)>();
            MissionPlan plan = PlanEdit.Fix(system, new MissionPlan { Events = events, Earliest = 12053.0, Window = 800.0 });
            PlanSolution s = solved[i] = PlanSolver.Solve(system, plan);
            lines[i] = $"{name}: {string.Join(" ", plan.Events.Select(e => e.Body + (e.Auto ? "*" : "")))} {s.Failure}";
            found.Add((s.Ok, name + ": " + s.Failure));
            if (!s.Ok)
                return;
            lines[i] += FormattableString.Invariant($" {s.Dv:F0} + {s.Penalty:F0} m/s, stops {string.Join(" ", s.Stops.Select(x => x.Dv.ToString("F0") + (x.Direct ? "d" : x.PeRadius > 0.0 ? $"({x.TurnDeg:F0} deg)" : "")))}, legs {string.Join(" ", s.Legs.Select(l => l.Days.ToString("F1")))} {clock.ElapsedMilliseconds} ms");
            found.Add((s.Holds, name + ": " + string.Join(", ", s.Broken.Select(r => $"E{r.Event + 1} {r.Quantity.Name} {r.Value:F2} ({r.Least:F2} to {r.Most:F2})"))));
            found.Add((Math.Abs(s.Stops.Sum(x => x.Dv) + s.Legs.Sum(l => l.Burn?.Dv ?? 0.0) - s.Dv) < 1e-6, name + ": total"));
            for (int k = 0; k < s.Legs.Count; k++)
            {
                PlanLeg leg = s.Legs[k];
                PlanBody to = system[plan.Events[k + 1].Body];
                found.Add((leg.Arrive > leg.Depart, $"{name}: leg {k + 1} takes {leg.Days} days"));
                if (leg.Centre is { } centre && to.Parent == centre)
                {
                    // The coast is a real one, and the moon is at its end.
                    (V3 r, V3 v) = Coast(leg.From, leg.Velocity, leg.Days, leg.Mu);
                    (V3 rm, V3 vm) = to.Orbit.At(leg.Arrive);
                    found.Add(((r - rm).Length < 20.0 && (v - vm - leg.Arriving!.Value).Length < 1e-3, $"{name}: leg {k + 1} meets {to.Name} by {(r - rm).Length:F1} km"));
                }
            }
        });
        for (int i = 0; i < cases.Length; i++)
        {
            if (verbose)
                Console.WriteLine(lines[i]);
            foreach ((bool ok, string what) in fails[i])
                check(ok, what);
        }
        PlanSolution Of(string name) => solved[Array.FindIndex(cases, c => c.Name == name)];
PlanSolution plain = Of("HIGH SATURN"), pass = Of("TITAN PASS, HIGH SATURN");
        double gain = Gain(system["SATURN"], system["TITAN"], plain.Plan.Events[1], plain.Stops[1].T, plain.Legs[0].Arriving!.Value);
        if (verbose)
            Console.WriteLine($"Titan takes {plain.Dv - pass.Dv:F0} m/s off a high stop at Saturn, {gain:F0} by hand");
        check(gain > 50.0 && pass.Dv < plain.Dv - gain + 15.0, $"a pass of Titan helps to stop at Saturn, {pass.Dv:F0} against {plain.Dv:F0} m/s, {gain:F0} by hand");
    }
}
