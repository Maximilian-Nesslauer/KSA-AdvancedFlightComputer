using System.Diagnostics;
using System.Globalization;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Moon tours by passes of a large moon from a long orbit about its planet: what the plan asks for, whether its coasts are free of other moons, and what it costs in flight. Trips straight to one moon too.</summary>
internal static class Chains
{
    private static PlanEvent In(PlanSystem system, string planet, double pe, double ap, double turn)
    {
        const double Tilt = 0.3;
        PlanBody b = system[planet];
        V3 n = b.FromBody(new V3(0.0, -Math.Sin(Tilt * Deg), Math.Cos(Tilt * Deg))), u = Basis(n).U;
        return PlanEdit.Start(b) with { Pe = pe, Ap = ap, Inc = Tilt, Parked = new HeldOrbit(12050.0, u * Math.Cos(turn * Deg) + V3.Cross(n, u) * Math.Sin(turn * Deg), n, pe, ap) };
    }

    /// <summary>Every sphere of influence that the coasts of a plan come into apart from the bodies they lead between, found in small steps and apart from the code under test.</summary>
    public static List<string> Strays(PlanSystem system, PlanSolution s)
    {
        var found = new List<string>();
        void Arc(string name, PlanBody b, V3 r, V3 v, double t0, double t1, string from, string to)
        {
            foreach (PlanBody m in system.All.Where(x => !x.Craft && x.Parent == b && x.Sphere > 0.0))
            {
                double closest = double.PositiveInfinity, enters = double.NaN;
                bool ours = m.Name == from;
                void End(double t)
                {
                    if (!double.IsNaN(enters) && !ours && !(m.Name == to && t >= t1))
                        found.Add($"{name} {m.Name} {closest / m.Sphere:F2} at {enters:F2}");
                    (enters, closest) = (double.NaN, double.PositiveInfinity);
                }
                for (double t = t0; t < t1;)
                {
                    (V3 rc, V3 vc) = Coast(r, v, t - t0, b.Mu);
                    (V3 rm, V3 vm) = m.Orbit.At(t);
                    double d = (rc - rm).Length;
                    if (d < m.Sphere)
                    {
                        enters = double.IsNaN(enters) ? t : enters;
                        closest = Math.Min(closest, d);
                    }
                    else
                    {
                        End(t);
                        ours = false;
                    }
                    t += Math.Max(0.02 * m.Sphere, 0.3 * (d - m.Sphere)) / Math.Max(1.0, 1.5 * (vc.Length + vm.Length)) / DayS;
                }
                End(t1);
            }
        }
        for (int i = 0; i < s.Legs.Count; i++)
        {
            PlanLeg l = s.Legs[i];
            if (l.Centre is not { } b)
                continue;
            foreach (PlanLead d in l.Lead)
            {
                double speed = Math.Sqrt(2.0 * b.Mu * (1.0 / d.Pe - 1.0 / (d.Pe + d.Ap)));
                bool top = d.Start > 1.0;
                V3 u = top ? -d.ToPeriapsis : d.ToPeriapsis;
                Arc($"wait {i + 1}", b, u * (top ? d.Ap : d.Pe), V3.Cross(d.Normal, u) * (top ? speed * d.Pe / d.Ap : speed), d.From, d.To, "", "");
            }
            string from = l.Leaving != null ? s.Plan.Events[i].Body : "", to = l.Arriving != null ? s.Plan.Events[i + 1].Body : "";
            if (l.Burn is { } k)
            {
                Arc($"leg {i + 1}", b, l.From, l.Velocity, l.Depart, k.T, from, "");
                Arc($"leg {i + 1} after its burn", b, k.Position, k.After, k.T, l.Arrive, "", to);
            }
            else
                Arc($"leg {i + 1}", b, l.From, l.Velocity, l.Depart, l.Arrive, from, to);
        }
        return found;
    }

    /// <summary>A coast through a moon is found at its date, unless the leg leads there or starts there, and one that passes when the moon is elsewhere is clear.</summary>
    public static void InTheWay(PlanSystem points, Action<bool, string> check)
    {
        PlanSystem system = Flights.WithSpheres(points);
        PlanBody saturn = system["SATURN"], rhea = system["RHEA"], titan = system["TITAN"];
        foreach (double share in new[] { 0.0, 0.5, 0.9, 1.3 })
        {
            const double At = 12100.0, Before = 3.0;
            (V3 r, V3 v) = rhea.Orbit.At(At);
            // A long orbit that crosses the way of Rhea on its way in, with Rhea this far off as a share of its sphere of influence.
            (V3 r0, V3 v0) = Coast(r + rhea.Orbit.Normal * (share * rhea.Sphere), v * 1.25 - r.Unit() * 2.0, -Before, saturn.Mu);
            PlanLeg Leg(double days) => new() { Depart = At - Before, Arrive = At - Before + days, From = r0, Velocity = v0, To = Coast(r0, v0, days, saturn.Mu).R, Centre = saturn, Mu = saturn.Mu };
            Stray? found = PlanStray.Of(system, Leg(4.0), titan, saturn);
            check(share < 1.0 ? found is { } s && s.Moon == rhea && Math.Abs(s.T - At) < 0.05 && s.Distance <= share * rhea.Sphere + 0.1 * rhea.Sphere : found == null, $"Rhea at {share} of its sphere in the way: {found?.Moon.Name} at {found?.T:F2}, {found?.Distance:F0} km of {rhea.Sphere:F0}");
            check(PlanStray.Of(system, Leg(Before), titan, rhea) == null, "a leg that leads to the moon has none in its way");
            check(share >= 1.0 || PlanStray.Of(system, Leg(4.0), titan, rhea) != null, "a pass a day before the leg gets to the moon is in the way");
        }
    }

    /// <summary>The steps of the plan's own departure come through a save, and a save without them still gives a burn.</summary>
    public static void Saved(PlanSystem points, Action<bool, string> check)
    {
        PlanSystem system = Flights.WithSpheres(points);
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = new[] { In(system, "SATURN", 1e5, 3e6, 90.0), PlanEdit.Make(system["TITAN"], GoalChoice.Flyby), PlanEdit.Make(system["RHEA"], GoalChoice.Capture) }, Earliest = 12053.0, Window = 700.0 }));
        PlanFlight flight = PlanFlight.Of(system, s, "TEST"), back = System.Text.Json.JsonSerializer.Deserialize<PlanFlight>(System.Text.Json.JsonSerializer.Serialize(flight))!;
        FlownLeg leg = flight.Legs[0], read = back.Legs[0];
        check(leg.Lead is { Count: > 0 } lead && read.Lead != null && read.Lead.SequenceEqual(lead) && read.Going == leg.Going && read.Arriving == leg.Arriving && leg.Arriving.Length > 1.0, "a save keeps the orbits that the plan waits in");
        PlanBody saturn = system["SATURN"];
        HeldOrbit o = s.Plan.Events[0].Parked!.Value.From(saturn, 12053.0);
        double pe = saturn.Radius + o.Pe, ap = saturn.Radius + o.Ap;
        (V3 r, V3 v) = Coast(o.ToPeriapsis * pe, V3.Cross(o.Normal, o.ToPeriapsis) * Math.Sqrt(2.0 * saturn.Mu * ap / (pe * (pe + ap))), 12053.0 - o.T, saturn.Mu);
        var now = new CraftState("SATURN", r, v, 12053.0);
        var limits = new CraftLimits(0.15, 0.003, 0.02);
        NextBurn own = PlanNext.Find(system, back, now, limits), old = PlanNext.Find(system, flight with { Legs = flight.Legs.Select(l => l with { Lead = null, Going = V3.Zero, Arriving = V3.Zero }).ToArray() }, now, limits);
        check(own is { Ready: true, KeepsDates: true } or { Kind: NextKind.Departure } && back.With(own).Legs[0].Arrive == leg.Arrive, $"the next burn of the plan's own way keeps its dates: {own.Kind} {own.Dv:F0} m/s at {own.T:F1} {own.Why}");
        check(old is { Ready: true, KeepsDates: false }, $"a save without them has a next burn: {old.Kind} {old.Dv:F0} m/s {old.Why}");
    }

    /// <summary>A plan whose way to its burn leads out of the sphere of influence of the planet and back: the craft can't fly it, and finds another way to the moon.</summary>
    public static void Edge(PlanSystem points, Action<bool, string> check)
    {
        PlanSystem system = Flights.WithSpheres(points);
        PlanBody earth = system["EARTH"];
        const double Start = 12352.0;
        var events = new[] { In(system, "EARTH", 1e3, 6e4, 203.0), PlanEdit.Make(system["MOON"], GoalChoice.Capture) };
        PlanSolution s = PlanSolver.Solve(system, PlanEdit.Fix(system, new MissionPlan { Events = events, Earliest = Start, Window = 700.0 }), default, new PlanRefine { Islands = 1 });
        PlanLeg leg = s.Legs[0];
        bool leaves = leg.Burn is { } k && Enumerable.Range(0, 200).Any(i => Coast(leg.From, leg.Velocity, i / 200.0 * (k.T - leg.Depart), earth.Mu).R.Length > earth.Sphere);
        double own = double.PositiveInfinity, plain = double.PositiveInfinity;
        bool there = true;
        Flights.One(system, "EDGE", events, 1, Start, (ok, what) => there &= ok || !what.Contains("arrives at") && !what.Contains(": captured"), flown: (dv, _) => own = dv, solved: s);
        Flights.One(system, "EDGE", events, 1, Start, (_, _) => { }, flown: (dv, _) => plain = dv, edit: (f, _) => f with { Legs = f.Legs.Select(l => l with { Lead = null }).ToArray() }, solved: s);
        check(leaves, "the plan goes out of the sphere of influence of the Earth");
        check(there && own < plain + 30.0, $"a plan that goes out of the sphere of influence: {own:F0} m/s flown{(there ? "" : ", and does not arrive")}, {plain:F0} without the way of the plan");
    }

    /// <summary>How often a flight has a departure right after a correction on the same leg: two searches that aim at different things.</summary>
    private static int Undone(string log)
    {
        var burns = log.Split('\n').Where(l => l.Contains(" leg ") && !l.Contains(": None ")).Select(l => (Leg: l.Split(" leg ")[1].Split(' ')[0], Kind: l.Split(": ")[1].Split(' ')[0])).ToArray();
        return burns.Zip(burns.Skip(1)).Count(x => x.First.Kind == "Correction" && x.Second.Kind == "Departure" && x.First.Leg == x.Second.Leg);
    }

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose, string? only, int seeds)
    {
        CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
        PlanSystem system = Flights.WithSpheres(points);
        var cases = new List<(string Name, PlanEvent[] Events, double Start)>();
        void Add(string planet, double pe, double ap, string chain, params (double Turn, double Start)[] ways)
        {
            foreach ((double turn, double start) in ways)
                cases.Add(($"{planet} {chain} {turn} {start}", chain.Split(' ').Select((x, i) => PlanEdit.Make(system[x.TrimStart('+')], x[0] == '+' ? GoalChoice.Capture : GoalChoice.Flyby)).Prepend(In(system, planet, pe, ap, turn)).ToArray(), start));
        }
        var all = new[] { (0.0, 12053.0), (90.0, 12053.0), (0.0, 12253.0), (200.0, 12353.0) };
        foreach (string chain in new[] { "TITAN +RHEA", "TITAN TITAN +RHEA", "TITAN TITAN TITAN +RHEA", "TITAN TITAN +IAPETUS" })
            Add("SATURN", 1e5, 3e6, chain, all);
        foreach (string chain in new[] { "GANYMEDE +CALLISTO", "GANYMEDE GANYMEDE +CALLISTO" })
            Add("JUPITER", 3e5, 4e6, chain, all);
        // The first pass is days after the start, so the craft leaves at once from the orbit it is in.
        foreach (string chain in new[] { "TITAN TITAN +RHEA", "TITAN TITAN TITAN +DIONE" })
            Add("SATURN", 1e5, 3e6, chain, (270.0, 12210.0), (315.0, 12400.0));
        // The pass is on the orbit that the plan waits in, so the first leg takes no time.
        Add("SATURN", 1e5, 8e6, "TITAN +IAPETUS", (306.0, 12110.0));
        // Straight to one moon, by a plan with a burn on the way. For the moon of the Earth its way is the cheaper one, and for most others one found anew is.
        Add("EARTH", 1e3, 6e4, "+MOON", (1.0, 12209.0), (156.0, 12244.0));
        // The orbit before the departure comes by the moon, which is no way to the burn of the plan.
        Add("EARTH", 400.0, 2e5, "+MOON", (76.0, 12032.0), (37.0, 12587.0));
        Add("JUPITER", 3e5, 4e6, "+CALLISTO", (82.0, 12455.0), (348.0, 12413.0));
        Add("SATURN", 1e5, 8e6, "+ENCELADUS", (18.0, 12017.0), (39.0, 12282.0));
        Add("SATURN", 1e5, 8e6, "+IAPETUS", (107.0, 12102.0));
        Add("SATURN", 1e5, 5e6, "+DIONE", (9.0, 12141.0));
        if (only != null)
            cases = cases.Where(c => only.Split(',').Any(o => c.Name.Contains(o))).ToList();
        object gate = new();
        Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(cases, System.Collections.Concurrent.EnumerablePartitionerOptions.NoBuffering), new ParallelOptions { MaxDegreeOfParallelism = 2 }, c =>
        {
            var clock = Stopwatch.StartNew();
            var plan = PlanEdit.Fix(system, new MissionPlan { Events = c.Events, Earliest = c.Start, Window = 700.0 });
            PlanSolution s = PlanSolver.Solve(system, plan, default, new PlanRefine { Islands = 1 });
            double took = clock.Elapsed.TotalSeconds;
            List<string> strays = s.Ok ? Strays(system, s) : new();
            var flown = new List<string>();
            var logs = new List<string>();
            var late = new List<bool>();
            var plain = new List<double>();
            bool direct = c.Events.Length == 2;
            for (int seed = 1; s.Ok && seed <= seeds; seed++)
            {
                string end = "?";
                double spent = double.PositiveInfinity;
                bool there = true;
                logs.Add(Flights.One(system, c.Name, c.Events, seed, c.Start, (ok, what) => there &= ok || !what.Contains("arrives at") && !what.Contains(": captured"), flown: (dv, _) => end = (spent = dv).ToString("F0"), solved: s));
                // The errors of two passes and more add up.
                late.Add(there && spent < s.Dv + Math.Max(150.0, (c.Events.Length > 3 ? 0.15 : 0.1) * s.Dv));
                flown.Add(end + (there ? "" : "!"));
                // The same flight without the way of the plan. A moon that needs no date is not to cost more than that.
                if (direct)
                {
                    Flights.One(system, c.Name, c.Events, seed, c.Start, (_, _) => { }, flown: (dv, _) => plain.Add(dv), edit: (f, _) => f with { Legs = f.Legs.Select(l => l with { Lead = null }).ToArray() }, solved: s);
                    late.Add(spent < plain[^1] + 30.0);
                }
            }
            lock (gate)
            {
                Console.WriteLine($"{c.Name}: {(s.Ok ? $"{s.Dv:F0} m/s" : s.Failure)} holds {s.Holds} {string.Join(",", s.Broken.Select(r => $"E{r.Event + 1} {r.Quantity.Name}"))} in {(s.Ok ? s.Stops[^1].T - c.Start : 0.0):F0} d, solved in {took:F0} s; flown {string.Join(" ", flown)}{(direct ? $", without the way of the plan {string.Join(" ", plain.Select(x => x.ToString("F0")))}" : "")}; strays: {string.Join(", ", strays)}");
                if (verbose)
                    logs.ForEach(Console.WriteLine);
                check(s.Ok, $"{c.Name}: {s.Failure}");
                check(late.All(x => x), $"{c.Name}: planned {s.Dv:F0} m/s, flown {string.Join(" ", flown)}{(direct ? $", without the way of the plan {string.Join(" ", plain.Select(x => x.ToString("F0")))}" : "")}");
                check(logs.All(x => Undone(x) == 0), $"{c.Name}: a departure undoes a correction {string.Join(" ", logs.Select(Undone))} times");
                check(!s.Holds || strays.Count == 0, $"{c.Name}: holds, and comes into {string.Join(", ", strays)}");
            }
        });
    }
}
