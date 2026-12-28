using System.Diagnostics;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Passes through the air of a body that go on to another one.</summary>
internal static class AirPasses
{
    /// <summary>A plan with a pass through the air, on a system with air and spheres of influence.</summary>
    /// <summary>Gives the events by air a craft, as the page does.</summary>
    public static MissionPlan Fill(PlanSystem system, MissionPlan plan)
        => PlanEdit.Fix(system, plan.With(plan.Events.Select(e => e.Means == Means.Air ? e with { Ship = Entries.Ship } : e)));

    public static PlanEvent Air(PlanSystem system, string body) => PlanEdit.Make(system[body], GoalChoice.Flyby) with { Means = Means.Air, Ship = Entries.Ship };

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = Flights.WithSpheres(points, b => b.Name == "SATURN" ? new EntryAir(b.Mu, b.Radius, b.EntryAlt, h => 0.19 * Math.Exp(-h / 27.0)) : Entries.Air(b));
        Windows(system, check, verbose);
        PlanEvent E(string body, GoalChoice goal, Func<PlanEvent, PlanEvent>? with = null) => PlanEdit.Make(system[body], goal) is var e && with != null ? with(e) : e;
        PlanEvent From(string body) => PlanEdit.Start(system[body]);
        PlanEvent Loose(PlanEvent e) => e with { Pe = 100000.0 };
        var cases = new (string Name, PlanEvent[] Events)[]
        {
            ("SATURN", new[] { From("EARTH"), E("SATURN", GoalChoice.Capture) }),
            ("TITAN AIR, SATURN", new[] { From("EARTH"), Air(system, "TITAN"), E("SATURN", GoalChoice.Capture) }),
            ("HIGH SATURN", new[] { From("EARTH"), E("SATURN", GoalChoice.Capture, Loose) }),
            ("TITAN AIR, HIGH SATURN", new[] { From("EARTH"), Air(system, "TITAN"), E("SATURN", GoalChoice.Capture, Loose) }),
            ("MARS AIR, EARTH", new[] { From("EARTH"), Air(system, "MARS"), E("EARTH", GoalChoice.Capture) }),
            // Saturn's own air, for a craft that bears the load of 26 km/s and more.
            ("SATURN AIR, TITAN", new[] { From("EARTH"), E("SATURN", GoalChoice.Aerobrake, e => e with { Means = Means.Air, Ship = Entries.Ship with { MaxG = 12.0 }, Ap = 5e6, FinalAp = 4e5 }), E("TITAN", GoalChoice.Capture) }),
            ("TITAN AIR, ORBIT", new[] { From("EARTH"), E("TITAN", GoalChoice.Aerobrake, e => e with { Means = Means.Air, Ship = Entries.Ship }) }),
        };
        var solved = new Dictionary<string, PlanSolution>();
        var lines = new string[cases.Length];
        var all = new PlanSolution[cases.Length];
        Parallel.For(0, cases.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 }, i =>
        {
            var clock = Stopwatch.StartNew();
            MissionPlan plan = PlanEdit.Fix(system, new MissionPlan { Events = cases[i].Events, Earliest = 12053.0, Window = 800.0 });
            PlanSolution s = all[i] = PlanSolver.Solve(system, plan);
            lines[i] = FormattableString.Invariant($"{cases[i].Name}: {string.Join(" ", plan.Events.Select(e => e.Body + (e.Auto ? "*" : "")))} {s.Failure} {s.Dv:F0} + {s.Penalty:F0} m/s, stops {string.Join(" ", s.Stops.Select(x => x.Dv.ToString("F0") + (x.Air != V3.Zero ? $"(air to {x.Air.Length:F2} km/s, {x.TurnDeg:F0} deg, window {x.WindowKm:F0} km)" : x.Direct ? "d" : "")))}, legs {string.Join(" ", s.Legs.Select(l => l.Days.ToString("F1")))} {clock.ElapsedMilliseconds} ms");
        });
        for (int i = 0; i < cases.Length; i++)
        {
            (string name, PlanSolution s) = (cases[i].Name, all[i]);
            solved[name] = s;
            if (verbose)
                Console.WriteLine(lines[i]);
            check(s.Ok, name + ": " + s.Failure);
            if (!s.Ok)
                continue;
            check(s.Holds, name + ": " + string.Join(", ", s.Broken.Select(r => $"E{r.Event + 1} {r.Quantity.Name} {r.Value:F2} ({r.Least:F2} to {r.Most:F2})")));
            for (int k = 1; k < s.Stops.Count - 1; k++)
            {
                PlanStop at = s.Stops[k];
                if (at.Air == V3.Zero)
                    continue;
                V3 arrive = s.Legs[k - 1].Arriving!.Value, leave = s.Legs[k].Leaving!.Value;
                check(at.Air.Length < arrive.Length, $"{name}: the air takes speed off, {arrive.Length:F2} to {at.Air.Length:F2} km/s");
                check(Math.Abs(1000.0 * (leave - at.Air).Length - at.Dv) < 0.1, $"{name}: the burn after the pass is what the air leaves, {at.Dv:F1} m/s");
                check(at.WindowKm > Aerocapture.ThinKm, $"{name}: a window of {at.WindowKm:F1} km");
            }
        }
        check(solved["TITAN AIR, HIGH SATURN"].Dv < solved["HIGH SATURN"].Dv - 1000.0, $"the air of Titan stops the craft about Saturn, {solved["TITAN AIR, HIGH SATURN"].Dv:F0} against {solved["HIGH SATURN"].Dv:F0} m/s");
    }

    /// <summary>The way that a pass turns, against the same flight in a plane about the body in plain coordinates.</summary>
    private static void Windows(PlanSystem system, Action<bool, string> check, bool verbose)
    {
        foreach ((string body, double far, double leaves) in new[] { ("TITAN", 6.0, 3.0), ("TITAN", 7.5, 4.0), ("TITAN", 4.0, 1.0), ("EARTH", 5.0, 2.0), ("MARS", 5.0, 3.5) })
        {
            PlanBody b = system[body];
            EntryWindow w = b.Air!.For(Entries.Ship);
            var clock = Stopwatch.StartNew();
            AirWay way = w.Through(far, leaves);
            double speed = w.TopSpeed(far);
            if (verbose)
                Console.WriteLine(FormattableString.Invariant($"{body} {far:F1} to {leaves:F1} km/s: {way.Angles.Shallow:F2}-{way.Angles.Steep:F2} deg, Pe {w.PeOf(speed, way.Angles.Steep) - b.Radius:F0}-{w.PeOf(speed, way.Angles.Shallow) - b.Radius:F0} km, turns {way.TurnLow:F0} to {way.TurnHigh:F0} deg, {clock.ElapsedMilliseconds} ms"));
            check(way.Ok, $"{body} takes {far:F1} km/s down to {leaves:F1}");
            if (!way.Ok)
                continue;
            // From far out to the top at the low angle, through the air at one bank, and out: the direction far out at both ends.
            double angle = way.Angles.Low, low = 0.0, high = 180.0;
            (double Leaves, double Turn) Fly(double bank)
            {
                double r = b.Radius + b.EntryAlt, h = r * speed * Math.Cos(angle * Deg), rp = w.PeOf(speed, angle), e = 1.0 + rp * far * far / b.Mu;
                double nu = Math.Acos((h * h / b.Mu / r - 1.0) / e), open = Math.Acos(-1.0 / e);
                // The craft comes from the direction -x: it is at the angle open - nu on from there.
                double at = Math.PI - (open - nu), x = r * Math.Cos(at), y = r * Math.Sin(at), vr = -speed * Math.Sin(angle * Deg), vt = speed * Math.Cos(angle * Deg);
                double vx = vr * Math.Cos(at) + vt * Math.Sin(at), vy = vr * Math.Sin(at) - vt * Math.Cos(at);
                const double Dt = 0.05;
                for (int i = 0; i < 200000; i++)
                {
                    double d = Math.Sqrt(x * x + y * y), v = Math.Sqrt(vx * vx + vy * vy), alt = d - b.Radius;
                    if (alt > b.EntryAlt + 1e-9 && x * vx + y * vy > 0.0)
                        break;
                    if (alt < 1.0)
                        return (0.0, 0.0);
                    double drag = 0.5 * b.Air!.Density(alt) * v * v * 1e3 / Entries.Ship.Ballistic, lift = drag * Entries.Ship.LiftToDrag * Math.Cos(bank * Deg), g = b.Mu / (d * d * d);
                    // The lift up is to the left of the path of a craft that goes clockwise.
                    double ax = -g * x - drag * vx / v - lift * vy / v, ay = -g * y - drag * vy / v + lift * vx / v;
                    vx += ax * Dt;
                    vy += ay * Dt;
                    x += vx * Dt;
                    y += vy * Dt;
                }
                double dist = Math.Sqrt(x * x + y * y), v2 = vx * vx + vy * vy, energy = v2 / 2.0 - b.Mu / dist;
                if (energy <= 0.0)
                    return (0.0, 0.0);
                // Out to where the body hardly pulls.
                (V3 _, V3 far2) = Coast(new V3(x, y, 0.0), new V3(vx, vy, 0.0), 2000.0, b.Mu);
                return (Math.Sqrt(2.0 * energy), Turn(-Math.Atan2(far2.Y, far2.X) / Deg, 360.0));
            }
            for (int i = 0; i < 30; i++)
            {
                double middle = 0.5 * (low + high);
                if (Fly(middle).Leaves > leaves)
                    low = middle;
                else
                    high = middle;
            }
            (double got, double turn) = Fly(low);
            check(Math.Abs(got - leaves) < 0.1 && Math.Abs(turn - way.TurnLow) < 4.0, $"{body} {far:F1} to {leaves:F1} km/s: turns by {way.TurnLow:F1} deg, {turn:F1} flown to {got:F2} km/s");
        }
    }
}
