using System.Text.Json;
using System.Text.Json.Nodes;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>
/// The gaps of the design review, one method for each. They were written before the code that closes them, and say what a player should get, not how. Run with "gaps", or "gaps only=A1".
/// The methods under "What is asked of the planner" are the only places that name an interface.
/// </summary>
internal static class Gaps
{
    private const double Start = 12053.0;
    // The craft of the reviews.
    private static readonly EntryCraft Ship = new(207.0, 0.35, 4.0);
    // The limit of entry guidance, kW/m^2, with its nose radius, m.
    private const double HeatMax = 440.0, Nose = 1.0;

    private static PlanSystem _system = null!;
    private static Action<bool, string> _check = null!;

    #region What is asked of the planner

    /// <summary>B1: the peak heating of the pass or entry at an event, kW/m^2.</summary>
    private static double? HeatOf(PlanSolution s, int index) => PlanHeat.Of(_system, s, index);

    /// <summary>B2: what air would save, m/s, at an event by engine, or by a pass through the air of a moon before it. Null when it saves nothing.</summary>
    private static (double Saves, string By)? AirSaves(PlanSolution s, int index)
        => PlanSavings.Find(_system, s, Crewed, p => Solve(p)).Where(x => x.Event == index).OrderByDescending(x => x.Saves).Select(x => { Say($"  {x.By} saves {x.Saves:F0} {x.Warning}: {Text(x.Solution)}"); return ((double Saves, string By)?)(x.Saves, x.By); }).ToArray().FirstOrDefault();

    private static MissionPlan Crewed(MissionPlan plan) => plan.With(plan.Events.Select(e => e.MeetsAir ? e with { Ship = Ship } : e));

    /// <summary>A4: what the length of the departure burn adds, m/s, for a craft with this thrust, N, flow, kg/s, and mass, kg.</summary>
    private static double? LongBurn(PlanSolution s, double thrust, double flow, double mass) => PlanBurnTime.Departure(_system, s, new[] { new Thrusting(thrust, flow, 0.97 * mass / flow) }, mass)?.Dv;

    /// <summary>C1: the mission that the page shows after a save is loaded in which the craft flies this one: the solution kept with the flight.</summary>
    private static PlanSolution AfterLoad(PlanFlight held, MissionPlan page, CraftState now) => held.Solved!.In(_system, held.Plan!)!;

    /// <summary>C2: the events and limits of a kept flight, for the page.</summary>
    private static MissionPlan? ToPage(PlanFlight held) => held.Plan;

    /// <summary>C3: the flight after the player changed the plan on the page and said to fly it. The rest is solved from where the craft is.</summary>
    private static PlanFlight Taken(PlanFlight held, MissionPlan edited, CraftState now)
    {
        PlanRest rest = PlanRest.Of(_system, held, edited, now, out string why) ?? throw new InvalidOperationException(why);
        PlanSolution first = rest.Solve(rest.Near(held.Solved!.In(_system, held.Plan!))), whole = rest.Solve(rest.Near(first), new PlanRefine());
        return rest.Take(PlanSolver.Cheaper(first, whole));
    }

    /// <summary>C4: when a created burn is flown after a load, given its date, the place in the orbit that belongs to it, and the craft.</summary>
    private static double BurnAfterLoad(double date, V3 place, CraftState now, double mu) => now.T + OverPlace(now.R, now.V, place, date - now.T, mu).Days;

    /// <summary>D3: the plan that leaves sooner for a little more, or null.</summary>
    private static PlanSolution? Earlier(PlanSolution s) => PlanSolver.Earlier(_system, s, default, new PlanRefine());

    #endregion

    public static void Run(PlanSystem points, Action<bool, string> check, string? only)
    {
        _system = Flights.WithSpheres(GameAir.WithIceGiants(points), GameAir.Of);
        _check = check;
        foreach ((string name, Action run) in new (string, Action)[]
        {
            ("A1", AirThenMoon), ("A2", MoonsAsFlown), ("A3", TrimsOfPasses), ("A4", LongDeparture), ("B1", Heat), ("B2", Savings), ("B3", TitanInward), ("B4", IceGiants),
            ("C1", Loaded), ("C2", BackToPage), ("C3", Edited), ("C4", KeptBurn), ("D1", Stays), ("D2", ClickOrder), ("D3", LeaveSooner), ("E1", UsualCraft), ("E2", ShortWindows), ("E3", LeastTime),
        })
        {
            if (only != null && !name.StartsWith(only, StringComparison.OrdinalIgnoreCase))
                continue;
            var clock = System.Diagnostics.Stopwatch.StartNew();
            Console.WriteLine(name);
            run();
            Console.WriteLine(FormattableString.Invariant($"  {clock.Elapsed.TotalSeconds:F0} s"));
        }
    }

    #region Helpers

    private static void Say(FormattableString line) => Console.WriteLine("  " + FormattableString.Invariant(line));
    private static void Check(bool ok, FormattableString what) => _check(ok, FormattableString.Invariant(what));

    private static PlanEvent E(string body, GoalChoice goal = GoalChoice.Capture) => PlanEdit.Make(_system[body], goal);
    private static PlanEvent ByAir(string body, GoalChoice goal = GoalChoice.Capture) => E(body, goal) with { Means = Means.Air, Ship = Ship };
    private static MissionPlan Plan(double window, params PlanEvent[] on) => PlanEdit.Fix(_system, new MissionPlan { Events = on.Prepend(PlanEdit.Start(_system["EARTH"])).ToArray(), Earliest = Start, Window = window });

    /// <summary>As the page solves: first without burns on the way, then with them from there.</summary>
    private static PlanSolution Solve(MissionPlan plan, PlanNear? near = null)
    {
        plan = PlanEdit.Fix(_system, plan);
        PlanSolution first = PlanSolver.Solve(_system, plan, near: near);
        return first.Ok ? PlanSolver.Solve(_system, plan, default, new PlanRefine(), near ?? PlanNear.Of(first)) : first;
    }

    private static string Text(PlanSolution s) => !s.Ok ? s.Failure ?? "" : FormattableString.Invariant($"{s.Dv:F0} m/s, leaves day {s.Stops[0].T - Start:F0}, takes {s.Stops[^1].T - s.Stops[0].T:F0} d, holds {s.Holds}: ")
        + string.Join(" ", s.Stops.Select((x, i) => FormattableString.Invariant($"{s.Plan.Events[i].Body} {x.Dv:F0}")));

    private static PlanSolution[] All(params MissionPlan[] plans)
    {
        var found = new PlanSolution[plans.Length];
        Parallel.For(0, plans.Length, i => found[i] = Solve(plans[i]));
        return found;
    }

    /// <summary>A craft on its way from the first body, some days after it has left its sphere, on the coast that the plan has.</summary>
    private static CraftState OnTheWay(PlanSolution s, double days)
    {
        PlanLeg leg = s.Legs[0];
        (V3 r, V3 v) = Coast(leg.From, leg.Velocity, days, _system.Mu);
        return new CraftState("", r, v, leg.Depart + days);
    }

    #endregion

    #region Prices

    private static void AirThenMoon()
    {
        PlanSolution[] s = All(Plan(900.0, E("SATURN"), E("TITAN")), Plan(900.0, ByAir("SATURN"), E("TITAN")), Plan(900.0, E("SATURN", GoalChoice.Aerobrake), E("TITAN")));
        foreach ((string name, PlanSolution x) in new[] { "engine", "air", "drag passes" }.Zip(s))
            Say($"Saturn by {name}, then Titan: {Text(x)}");
        Check(s[1].Ok && s[1].Holds && s[1].Dv < s[0].Dv - 100.0, $"A1: with an air capture at Saturn an orbit about Titan costs {s[1].Dv:F0} m/s, with the engine {s[0].Dv:F0}");
        MissionPlan before = Plan(900.0, E("SATURN", GoalChoice.Aerobrake)), after = PlanEdit.Append(_system, before, "TITAN", out _)!;
        if (after.Events.Count == 3)
            Check(PlanEdit.DragDropped(_system, before, after) == 1 && PlanEdit.DragDropped(_system, before, before) == null, $"A1: the page says that the drag passes went when the moon came");
        Check(s[1].Stops[1] is { AirAp: > 0.0, BrakeDays: > 0.0 }, $"A1: the stop has the apoapsis that the air leaves");
        Check(s[2].Ok && s[2].Holds && s[2].Dv < s[0].Dv + 20.0, $"A1: with drag passes at Saturn an orbit about Titan costs {s[2].Dv:F0} m/s, with the engine alone {s[0].Dv:F0}");
    }

    private static void MoonsAsFlown()
    {
        var pairs = new[] { ("SATURN", "TITAN"), ("SATURN", "RHEA"), ("JUPITER", "CALLISTO"), ("JUPITER", "IO") };
        double[] starts = { 12053.0, 13000.0 };
        var all = new (string Name, double Spent, double Plan)[pairs.Length * starts.Length];
        var found = new System.Collections.Concurrent.ConcurrentQueue<(bool Ok, string What)>();
        Parallel.For(0, all.Length, i =>
        {
            ((string planet, string moon), double start) = (pairs[i % pairs.Length], starts[i / pairs.Length]);
            Flights.One(_system, $"A2 {planet} {moon} {start}", new[] { PlanEdit.Start(_system["EARTH"]), E(planet), E(moon) }, 7 + i, start, (ok, what) => found.Enqueue((ok, what)), flown: (spent, plan) => all[i] = ($"{planet} {moon} from {start:F0}", spent, plan));
        });
        foreach ((bool ok, string what) in found)
            _check(ok, what);
        foreach ((string name, double spent, double plan) in all)
        {
            Say($"{name}: {plan:F0} m/s planned, {spent:F0} flown, {plan - spent:F0} too high");
            Check(plan > 0.0 && Math.Abs(plan - spent) < 60.0, $"A2: {name} is planned with {plan:F0} m/s and flown with {spent:F0}");
        }
    }

    /// <summary>A craft without lift in the plane of its orbit, from the top of the air through it and out.</summary>
    private static CraftState ThroughAir(PlanBody b, CraftState s, double ballistic)
    {
        (V3 Dr, V3 Dv) Rate(V3 r, V3 v) => (v, r * (-b.Mu / Math.Pow(r.Length, 3.0)) - v * (0.5 * b.Air!.Density(r.Length - b.Radius) * v.Length * 1e3 / ballistic));
        (V3 r, V3 v, double seconds) = (s.R, s.V, 0.0);
        const double Dt = 1.0;
        do
        {
            (V3 r1, V3 v1) = Rate(r, v);
            (V3 r2, V3 v2) = Rate(r + r1 * (0.5 * Dt), v + v1 * (0.5 * Dt));
            (V3 r3, V3 v3) = Rate(r + r2 * (0.5 * Dt), v + v2 * (0.5 * Dt));
            (V3 r4, V3 v4) = Rate(r + r3 * Dt, v + v3 * Dt);
            r += (r1 + r2 * 2.0 + r3 * 2.0 + r4) * (Dt / 6.0);
            v += (v1 + v2 * 2.0 + v3 * 2.0 + v4) * (Dt / 6.0);
            seconds += Dt;
        }
        while (seconds < 20000.0 && r.Length < b.Radius + b.EntryAlt && r.Length > b.Radius);
        return s with { R = r, V = v, T = s.T + seconds / DayS };
    }

    private static void TrimsOfPasses()
    {
        // The burns here have no error. A pass of the guidance with its own errors needs more of them.
        foreach ((string body, bool air, double dip) in new[] { ("EARTH", false, 102.0), ("EARTH", true, 102.0), ("EARTH", false, 100.0) })
        {
            PlanBody b = _system[body];
            PlanEvent passes = E(body, GoalChoice.Aerobrake) with { Dip = dip } is var e && air ? e with { Means = Means.Air, Ship = Ship } : e;
            MissionPlan plan = body == "EARTH" ? new MissionPlan { Events = new[] { PlanEdit.Start(_system["MARS"]), passes }, Earliest = Start, Window = 900.0 } : Plan(900.0, passes);
            PlanSolution s = PlanSolver.Solve(_system, PlanEdit.Fix(_system, plan));
            Check(s.Ok, $"A3: {body}: {s.Failure}");
            if (!s.Ok)
                continue;
            PlanFlight flight = PlanFlight.Of(_system, s, "TEST");
            FlownStop to = flight.Stops[^1];
            // From the capture on: the periapsis of the arrival and the apoapsis that the engine or the air leaves.
            (V3 u, V3 w) = Basis(to.Normal);
            double ap = to.Ap > 0.0 ? to.Ap : to.AirAp, speed = Math.Sqrt(2.0 * b.Mu * ap / (to.Pe * (to.Pe + ap)));
            var now = new CraftState(body, u * to.Pe, w * speed, to.T);
            var limits = new CraftLimits(0.15, 0.003, 0.02);
            double trims = 0.0, raise = 0.0;
            int count = 0, through = 0;
            // The first pass is over: on to the apoapsis.
            (V3 r, V3 v) = Coast(now.R, now.V, 0.25 * Period(b, now), b.Mu);
            now = now with { R = r, V = v, T = now.T + 0.25 * Period(b, now) };
            for (int i = 0; i < 2000 && raise == 0.0; i++)
            {
                NextBurn burn = PlanNext.Find(_system, flight, now, limits);
                if (burn.Ready)
                {
                    (r, v) = Coast(now.R, now.V, burn.T - now.T, b.Mu);
                    now = now with { R = r, V = v + burn.Change, T = burn.T };
                    if (burn.Kind == NextKind.PassRaise)
                        raise = burn.Dv;
                    else
                        (trims, count) = (trims + burn.Dv, count + 1);
                    continue;
                }
                if (!burn.Why.StartsWith("DRAG PASS NEXT", StringComparison.Ordinal))
                {
                    Say($"{body}: stops after {through} passes: {burn.Kind} {burn.Why}");
                    break;
                }
                // Down to the top of the air, through it, and up to the apoapsis.
                double down = PlanNext.TimeTo(now.R, now.V, b.Mu, b.Radius + b.EntryAlt, outward: false);
                (r, v) = Coast(now.R, now.V, down, b.Mu);
                now = ThroughAir(b, now with { R = r, V = v, T = now.T + down }, Ship.Ballistic);
                through++;
                if (now.R.Length < b.Radius || Period(b, now) is var after && !double.IsFinite(after))
                    break;
                double up = 0.25 * Period(b, now);
                (r, v) = Coast(now.R, now.V, up, b.Mu);
                now = now with { R = r, V = v, T = now.T + up };
            }
            double planned = s.Stops[^1].RaiseDv ?? 0.0;
            Say($"{body} by {(air ? "air" : "engine")}: {through} passes, {count} trims with {trims:F1} m/s, raise {raise:F1}, the plan has {planned:F1} m/s after the capture, {s.Dv:F0} in all, dip {to.Dip - b.Radius:F0} km, arrives at {to.Pe - b.Radius:F0} km");
            Check(raise > 0.0 && Math.Abs(trims + raise - planned) < 1.0, $"A3: {body} by {(air ? "air" : "engine")}: the burns after the capture take {trims + raise:F1} m/s, {trims:F1} of them trims, and the plan has {planned:F1}");
        }
    }

    private static double Period(PlanBody b, CraftState s) => 2.0 / s.R.Length - V3.Dot(s.V, s.V) / b.Mu is var alpha && alpha > 0.0 ? 2.0 * Math.PI / Math.Sqrt(b.Mu * alpha * alpha * alpha) / DayS : double.PositiveInfinity;

    /// <summary>The delta-v, m/s, that a burn at one attitude takes from a round orbit to a speed far out, km/s, at the best attitude.</summary>
    private static double Finite(PlanBody b, double radius, double far, double thrust, double flow, double mass)
    {
        double exhaust = thrust / flow, best = double.PositiveInfinity;
        for (double angle = -5.0; angle < 90.0; angle += 0.25)
        {
            // The attitude lies ahead of the flight direction at the ignition.
            (double x, double y, double vx, double vy) = (radius, 0.0, 0.0, Math.Sqrt(b.Mu / radius));
            (double ax, double ay) = (-Math.Sin(angle * Deg), Math.Cos(angle * Deg));
            double Dt = 4e-4 * mass / flow, before = double.NegativeInfinity;
            for (double t = 0.0; t * flow < 0.97 * mass; t += Dt)
            {
                double energy = 0.5 * (vx * vx + vy * vy) - b.Mu / Math.Sqrt(x * x + y * y) - 0.5 * far * far;
                if (energy >= 0.0)
                {
                    best = Math.Min(best, exhaust * Math.Log(mass / (mass - flow * (t - Dt * energy / (energy - before)))));
                    break;
                }
                before = energy;
                double push = 1e-3 * thrust / (mass - flow * (t + 0.5 * Dt));
                // Half a step of the coast on both sides of the kick.
                (double hx, double hy) = (x + 0.5 * Dt * vx, y + 0.5 * Dt * vy);
                double pull = b.Mu / Math.Pow(hx * hx + hy * hy, 1.5);
                vx += Dt * (push * ax - pull * hx);
                vy += Dt * (push * ay - pull * hy);
                (x, y) = (hx + 0.5 * Dt * vx, hy + 0.5 * Dt * vy);
            }
        }
        return best;
    }

    private static void LongDeparture()
    {
        // The craft of the harness flight to Saturn: 938 kN, 216.1 kg/s, 139.6 t. The game made its burn with 7532 m/s for 7403 in the plan.
        const double Thrust = 938e3, Flow = 216.1, Mass = 139637.0;
        PlanBody earth = _system["EARTH"];
        PlanSolution s = PlanSolver.Solve(_system, Plan(500.0, E("SATURN"), E("TITAN")) is var p ? p.With(0, p.Events[0] with { Pe = 400.0, Ap = 400.0 }) : null!);
        Check(s.Ok, $"A4: {s.Failure}");
        // The leg has the speed at the edge of the sphere, and the burns here go for the one far out.
        double edge = s.Legs[0].Leaving!.Value.Length, far = Math.Sqrt(earth.FarSq(edge));
        foreach ((double thrust, double flow) in new[] { (Thrust, Flow), (0.5 * Thrust, 0.5 * Flow), (100.0 * Thrust, 100.0 * Flow) })
        {
            double at = PlanCosts.BurnFromOrbit(earth, edge, 400.0, 400.0), made = Finite(earth, earth.Radius + 400.0, far, thrust, flow, Mass), seconds = Mass / flow * (1.0 - Math.Exp(-made * flow / thrust));
            double? has = LongBurn(s, thrust, flow, Mass);
            Say($"departure with {thrust / 1000.0:F0} kN: {at:F0} m/s at once, {made:F0} in {seconds:F0} s, {made - at:F0} more, the planner says {has?.ToString("F0") ?? "nothing"}");
            Check(has is { } dv && Math.Abs(dv - (made - at)) < Math.Max(20.0, 0.25 * (made - at)), $"A4: a departure of {seconds:F0} s takes {made - at:F0} m/s more than the plan has, and the planner says {has?.ToString("F0") ?? "nothing"}");
        }
        // Shorter burns lose less, stages follow each other, and there is no number for a craft that can't make the burn.
        Thrusting whole = new(Thrust, Flow, 0.97 * Mass / Flow), part = whole with { Seconds = 200.0 };
        double one = PlanBurnTime.Departure(_system, s, new[] { whole }, Mass)!.Value.Dv;
        PlanSolution three = new() { Plan = s.Plan.With(0, s.Plan.Events[0] with { Passes = 3 }), Legs = s.Legs, Stops = s.Stops, Dv = s.Dv };
        double passes = PlanBurnTime.Departure(_system, three, new[] { whole }, Mass)!.Value.Dv, staged = PlanBurnTime.Departure(_system, s, new[] { part, whole }, Mass)!.Value.Dv;
        Say($"in three passes {passes:F0} m/s more, in two stages {staged:F0}, in one burn {one:F0}");
        Check(passes < 0.3 * one && Math.Abs(staged - one) < 1.0, $"A4: three passes lose less than one burn, and two equal stages as much");
        Check(PlanBurnTime.Departure(_system, s, new[] { part }, Mass) == null && PlanBurnTime.Departure(_system, s, Array.Empty<Thrusting>(), Mass) == null, $"A4: nothing is said for a craft that runs dry or has no engine");
    }

    #endregion

    #region Air

    /// <summary>The peak heating at a stagnation point as entry guidance counts it, kW/m^2, on a flight at one bank from the top of the air.</summary>
    private static double PeakHeat(PlanBody b, EntryCraft ship, double speed, double fpa, double bank)
    {
        double r = b.Radius + b.EntryAlt, v = speed, g = -fpa * Deg, most = 0.0;
        for (int i = 0; i < 40000; i++)
        {
            double rho = b.Air!.Density(r - b.Radius), drag = 0.5 * rho * v * v * 1e3 / ship.Ballistic, lift = ship.LiftToDrag * Math.Cos(bank * Deg) * drag, pull = b.Mu / (r * r);
            most = Math.Max(most, 1.7415e-4 * Math.Sqrt(rho / Nose) * Math.Pow(1000.0 * v, 3.0) / 1000.0);
            const double Dt = 0.1;
            double dv = -drag - pull * Math.Sin(g), dg = (lift + (v * v / r - pull) * Math.Cos(g)) / v;
            r += Dt * (v + 0.5 * Dt * dv) * Math.Sin(g + 0.5 * Dt * dg);
            v += Dt * dv;
            g += Dt * dg;
            if (r > b.Radius + b.EntryAlt || r < b.Radius || v < 0.3 * Math.Sqrt(b.Mu / b.Radius))
                break;
        }
        return most;
    }

    private static void Heat()
    {
        PlanEvent land = PlanEdit.Make(_system["EARTH"], GoalChoice.LandDirect) with { Lat = 25.0, Light = LightLimit.Off, Ship = Ship };
        PlanSolution[] all = All(Plan(900.0, ByAir("MARS")), Plan(900.0, ByAir("MARS") with { Ship = Ship with { Ballistic = 40.0 } }), Plan(900.0, ByAir("TITAN")), Plan(900.0, ByAir("SATURN")), Plan(900.0, ByAir("URANUS")), Plan(900.0, ByAir("TITAN", GoalChoice.Flyby), E("SATURN")),
            new MissionPlan { Events = new[] { PlanEdit.Start(_system["MARS"]), land }, Earliest = Start, Window = 900.0 });
        foreach (PlanSolution s in all)
        {
            Check(s.Ok, $"B1: {s.Failure}");
            if (!s.Ok)
                continue;
            // A moon can have its planet before it.
            int on = s.Plan.Events.ToList().FindIndex(x => x.Means == Means.Air);
            PlanEvent e = s.Plan.Events[on];
            PlanBody b = _system[e.Body];
            EntryWindow w = b.Air!.For(e.Ship!.Value);
            double far = s.Legs[on - 1].Arriving!.Value.Length, speed = w.TopSpeed(far);
            EntryAngles a = e.Then == Outcome.PassOn ? w.Through(far, s.Stops[on].Air.Length).Angles : e.Then == Outcome.Orbit ? w.ForOrbit(speed, b.Radius + e.Ap) : w.At(speed);
            // Between lift up and lift down all the way. The guidance flies in between.
            double least = PeakHeat(b, e.Ship!.Value, speed, a.Middle, 0.0), most = PeakHeat(b, e.Ship!.Value, speed, a.Middle, 180.0);
            double? has = HeatOf(s, on);
            (PlanVerdict tone, string text) = PlanStatus.Of(_system, s, on, null, s.Broken);
            Say($"{b.Name} {e.Then} with {e.Ship!.Value.Ballistic:F0} kg/m2 at {speed:F1} km/s, {a.Middle:F2} deg: {least:F0} to {most:F0} kW/m2, limit {HeatMax:F0}, the planner says {has?.ToString("F0") ?? "nothing"}, status {tone} {text}");
            Check(has is { } heat && heat > 0.85 * least && heat < 1.15 * most, $"B1: {b.Name} {e.Then}: the peak heating is {least:F0} to {most:F0} kW/m2, and the planner says {has?.ToString("F0") ?? "nothing"}");
            if (least > HeatMax && a.Ok)
                Check(tone == PlanVerdict.Warn, $"B1: {b.Name} {e.Then}: heating of {least:F0} kW/m2 or more is over the limit of {HeatMax:F0}, and the event reads {tone} {text}");
            if (most < HeatMax && a.Ok)
                Check(!text.Contains("HEAT"), $"B1: {b.Name} {e.Then}: heating of at most {most:F0} kW/m2 is within the limit of {HeatMax:F0}, and the event reads {tone} {text}");
        }
    }

    private static void Savings()
    {
        PlanEvent high = E("SATURN") with { Pe = 100000.0 };
        foreach ((string name, MissionPlan engine, MissionPlan air) in new[]
        {
            ("orbit about Saturn", Plan(900.0, E("SATURN")), Plan(900.0, ByAir("SATURN"))),
            ("orbit about Mars", Plan(900.0, E("MARS")), Plan(900.0, ByAir("MARS"))),
            ("orbit about Titan", Plan(900.0, E("TITAN")), Plan(900.0, ByAir("TITAN"))),
            ("high orbit about Saturn, Titan first", Plan(900.0, high), Plan(900.0, ByAir("TITAN", GoalChoice.Flyby), high)),
        })
        {
            PlanSolution[] s = All(engine, air);
            double saves = s[0].Dv - s[1].Dv;
            (double Saves, string By)? has = AirSaves(s[0], s[0].Plan.Last);
            Say($"{name}: {s[0].Dv:F0} m/s by engine, {s[1].Dv:F0} by air, holds {s[1].Holds}, saves {saves:F0}, the planner says {(has is { } x ? $"{x.Saves:F0} {x.By}" : "nothing")}");
            Check(s[0].Ok && s[1].Ok && saves > 50.0 && has is { } y && Math.Abs(y.Saves - saves) < 0.1 * saves + 50.0, $"B2: {name}: air saves {saves:F0} m/s, and the planner says {(has is { } z ? z.Saves.ToString("F0") : "nothing")}");
        }
    }

    private static void Fly(string name, int seeds, PlanEvent[] on, double over)
    {
        Parallel.For(0, seeds, i =>
        {
            var found = new List<(bool Ok, string What)>();
            string log = Flights.One(_system, name, on.Prepend(PlanEdit.Start(_system["EARTH"])).ToArray(), 500 + i, Start + 137.0 * i, (ok, what) => found.Add((ok, what)), over: over);
            lock (_check)
            {
                foreach (string line in log.Split('\n').Where(l => l.StartsWith("FLIGHT") || l.StartsWith("  END")))
                    Say($"{line.Trim()}");
                foreach ((bool ok, string what) in found)
                    _check(ok, what);
            }
        });
    }

    // With the air of the game and a stronger craft. The run of all flights has the same two with the air of the mock-up.
    private static void TitanInward()
    {
        Fly("B3 TITAN AIR RHEA", 6, new[] { ByAir("TITAN", GoalChoice.Flyby), E("RHEA") }, 300.0);
        Fly("B3 TITAN AIR ENCELADUS", 6, new[] { ByAir("TITAN", GoalChoice.Flyby), E("ENCELADUS") }, 300.0);
    }

    private static void IceGiants()
    {
        PlanSolution[] s = All(Plan(900.0, E("URANUS")), Plan(900.0, ByAir("URANUS")), Plan(900.0, E("NEPTUNE")), Plan(900.0, ByAir("NEPTUNE")), Plan(900.0, E("NEPTUNE"), E("TRITON")), Plan(900.0, ByAir("TRITON")));
        foreach ((string name, PlanSolution x) in new[] { "Uranus", "Uranus by air", "Neptune", "Neptune by air", "Triton", "Triton by air" }.Zip(s))
            Say($"{name}: {Text(x)}, window {x.Stops[^1].WindowKm?.ToString("F1") ?? "-"} km, status {PlanStatus.Of(_system, x, x.Plan.Last, null, x.Broken)}");
        for (int i = 0; i < 5; i++)
            Check(s[i].Ok && s[i].Holds, $"B4: {string.Join(" ", s[i].Plan.Events.Select(e => e.Body))} solves and holds: {s[i].Failure}");
        foreach (int i in new[] { 1, 3 })
            Check(s[i].Stops[^1].WindowKm > Aerocapture.ThinKm && s[i].Dv < s[i - 1].Dv + 10.0, $"B4: {s[i].Plan.Events[1].Body} by air has a window of {s[i].Stops[^1].WindowKm:F1} km and costs {s[i].Dv:F0} m/s, by engine {s[i - 1].Dv:F0}");
        // 1.4 Pa on the ground stop nothing.
        Check(PlanStatus.Of(_system, s[5], s[5].Plan.Last, null, s[5].Broken).Text == "NO WINDOW", $"B4: the air of Triton is too thin for a capture");
        Fly("B4 URANUS", 2, new[] { E("URANUS") }, 150.0);
        Fly("B4 URANUS AIR", 3, new[] { ByAir("URANUS") }, 150.0);
        Fly("B4 NEPTUNE AIR", 3, new[] { ByAir("NEPTUNE") }, 150.0);
        Fly("B4 TRITON", 2, new[] { E("NEPTUNE"), E("TRITON") }, 150.0);
    }

    #endregion

    #region Plan in flight

    private static PlanFlight Reload(PlanFlight f) => JsonSerializer.Deserialize<PlanFlight>(JsonSerializer.Serialize(f))!;

    // Mars with limits of a player, and the craft 60 days on its way.
    private static (PlanSolution Plan, PlanFlight Held, CraftState Now) UnderWay()
    {
        PlanEvent mars = E("MARS") with { Pe = 412.0 };
        mars = mars with { Limits = mars.Limits.With(LimitOn.Inc, new Bound(30.0, 61.5)).With(LimitOn.Burn, new Bound(null, 4321.0)) };
        PlanSolution s = Solve(Plan(300.0, mars));
        CraftState now = OnTheWay(s, 60.0);
        return (s, Reload(PlanFlight.Of(_system, s, "TEST").At(_system, now)), now);
    }

    private static void Loaded()
    {
        (PlanSolution s, PlanFlight held, CraftState now) = UnderWay();
        PlanSolution shown = AfterLoad(held, s.Plan, now);
        Say($"held: {Text(s)}");
        Say($"on the page after a load on day {now.T - Start:F0}: {Text(shown)}");
        Check(shown.Ok && Math.Abs(shown.Stops[^1].T - held.Stops[^1].T) < 1.0, $"C1: the craft arrives on day {held.Stops[^1].T - Start:F0}, and after a load the page shows a mission that arrives on day {shown.Stops[^1].T - Start:F0} and leaves on day {shown.Stops[0].T - Start:F0}");
    }

    private static void BackToPage()
    {
        (PlanSolution s, PlanFlight held, _) = UnderWay();
        MissionPlan? back = ToPage(held);
        string kept = JsonSerializer.Serialize(held);
        Say($"in the save of the flight: INC limit {kept.Contains("61.5")}, DV limit {kept.Contains("4321")}, {kept.Length} characters");
        Check(back != null && back.Events.SequenceEqual(s.Plan.Events), $"C2: a kept flight gives its events and limits back to the page, {(back == null ? "it has none" : back.Key())}");
        // A save from before: only what a flight had then.
        JsonNode old = JsonNode.Parse(JsonSerializer.Serialize(held))!;
        foreach (string name in old.AsObject().Select(x => x.Key).Except(new[] { "Craft", "Legs", "Stops", "Leg" }).ToArray())
            old.AsObject().Remove(name);
        PlanFlight? read = JsonSerializer.Deserialize<PlanFlight>(old.ToJsonString());
        Check(read is { Legs.Count: 1, Stops.Count: 2 } && Math.Abs(read.Stops[1].T - held.Stops[1].T) < 1e-9, $"C2: a flight from an older save still loads");
    }

    private static void Edited()
    {
        (PlanSolution s, PlanFlight held, CraftState now) = UnderWay();
        var limits = new CraftLimits(0.15, 0.003, 0.02);
        NextBurn before = PlanNext.Find(_system, held, now, limits);
        Say($"the held flight on day {now.T - Start:F0}: {before.Kind} {before.Dv:F1} m/s {before.Why}");
        foreach ((string name, MissionPlan edited) in new[] { ("a higher periapsis at Mars", s.Plan.With(1, s.Plan.Events[1] with { Pe = 900.0 })), ("Phobos after Mars", PlanEdit.Append(_system, s.Plan, "PHOBOS", out _)!) })
        {
            PlanFlight taken = Taken(held, edited, now);
            NextBurn next = PlanNext.Find(_system, taken, now, limits);
            bool on = next.Ready ? next.Dv < 100.0 : next.Why.StartsWith("ON COURSE", StringComparison.Ordinal);
            Say($"{name}: {taken.Stops.Count - 1} stops left, first arrival day {taken.Stops[1].T - Start:F0} for {held.Stops[1].T - Start:F0} before, next {next.Kind} {next.Dv:F1} m/s {next.Why}");
            Check(on && taken.Stops[^1].Body == edited.Events[^1].Body && Math.Abs(taken.Stops[1].T - held.Stops[1].T) < 20.0, $"C3: {name}: the craft goes on from where it is, next {next.Kind} {next.Dv:F0} m/s {next.Why}, at {taken.Stops[1].Body} on day {taken.Stops[1].T - Start:F0} for {held.Stops[1].T - Start:F0} before");
        }
    }

    private static void KeptBurn()
    {
        // A burn 200 days ahead, and a turn with thrusters that leaves 0.02 m/s.
        PlanBody earth = _system["EARTH"];
        double r = earth.Radius + 400.0, burn = Start + 200.0;
        var now = new CraftState("EARTH", new V3(r, 0.0, 0.0), new V3(0.0, Math.Sqrt(earth.Mu / r), 0.0), Start);
        V3 place = Coast(now.R, now.V, burn - now.T, earth.Mu).R.Unit();
        CraftState turned = now with { V = now.V + now.V.Unit() * 2e-5 };
        double flown = BurnAfterLoad(burn, place, turned, earth.Mu), off = Acos(V3.Dot(Coast(turned.R, turned.V, flown - turned.T, earth.Mu).R.Unit(), place)) / Deg;
        Say($"0.02 m/s of thrusters before a burn in 200 days: {off:F1} deg off its place in the orbit after a load");
        Check(off < 0.2 && Math.Abs(flown - burn) < 0.1, $"C4: a created burn is {off:F1} deg off its place in the orbit after a load");
    }

    #endregion

    #region Search

    private static void Stays()
    {
        MissionPlan free = Plan(900.0, E("MARS"), E("EARTH"));
        MissionPlan With(MissionPlan p, LimitOn on, Bound b) => p.With(1, p.Events[1] with { Limits = p.Events[1].Limits.With(on, b) });
        MissionPlan stay = With(free, LimitOn.Stay, new Bound(30.0, 60.0));
        PlanSolution a = Solve(free), alone = Solve(stay), burn = Solve(With(free, LimitOn.Burn, new Bound(null, 2300.0)), PlanNear.Of(a)), both = Solve(With(stay, LimitOn.Burn, new Bound(null, 2300.0)), PlanNear.Of(burn));
        Say($"free: {Text(a)}");
        Say($"STAY 30 to 60: {Text(alone)}");
        Say($"DV MAX 2300 first: {Text(burn)}");
        Say($"then STAY 30 to 60 with it: {Text(both)}");
        Check(alone.Ok && alone.Holds && both.Ok && both.Holds && alone.Dv < Math.Min(both.Dv, 7304.0) + 50.0, $"D1: STAY 30 to 60 d at Mars costs {alone.Dv:F0} m/s alone, and with one limit more there is a plan for {both.Dv:F0}");
    }

    private static void ClickOrder()
    {
        // The page starts from its last solution. Clicked soon, that is still the one without burns on the way.
        PlanSolution straight = Solve(Plan(900.0, E("TITAN"))), saturn = Solve(Plan(900.0, E("SATURN"))), early = PlanSolver.Solve(_system, saturn.Plan);
        MissionPlan by = PlanEdit.PutMoon(_system, saturn.Plan, saturn.Plan.Last, "TITAN", MoonPlace.Instead, out _)!;
        Say($"TITAN: {Text(straight)}");
        Check(straight.Plan.Events.Select(e => e.Body).SequenceEqual(by.Events.Select(e => e.Body)), $"D2: both ways lead to the same events, {string.Join(" ", straight.Plan.Events.Select(e => e.Body))} and {string.Join(" ", by.Events.Select(e => e.Body))}");
        foreach ((string name, PlanSolution before) in new[] { ("at once", early), ("once it is solved in full", saturn) })
        {
            PlanSolution later = Solve(by, PlanNear.Of(before));
            Say($"SATURN, and TITAN {name}: {Text(later)}");
            Check(straight.Ok && later.Ok && Math.Abs(straight.Dv - later.Dv) < 20.0, $"D2: Titan costs {straight.Dv:F0} m/s in {straight.Stops[^1].T - straight.Stops[0].T:F0} d when it is clicked first, and {later.Dv:F0} in {later.Stops[^1].T - later.Stops[0].T:F0} d after Saturn {name}");
        }
        Check(straight.Dv < 10264.0 + 20.0, $"D2: Titan costs {straight.Dv:F0} m/s, and there is a plan for 10264");
    }

    private static void LeaveSooner()
    {
        PlanSolution first = Solve(Plan(900.0, E("MARS")));
        Say($"window 900 d: {Text(first)}");
        PlanSolution sooner = Solve(Plan(300.0, E("MARS")));
        Say($"window 300 d: {Text(sooner)}");
        PlanSolution? has = Earlier(first);
        Say($"the planner offers {(has == null ? "nothing" : Text(has))}");
        Check(has is { Ok: true, Holds: true } && has.Stops[0].T < first.Stops[0].T - 300.0 && has.Dv < sooner.Dv + 50.0, $"D3: the plan waits {first.Stops[0].T - Start:F0} d for {first.Dv:F0} m/s, day {sooner.Stops[0].T - Start:F0} costs {sooner.Dv:F0}, and the planner offers {(has == null ? "nothing" : Text(has))}");
        // A click on the line gives the same plan. There is no line for a held departure, or when sooner costs much more.
        PlanSolution clicked = Solve(has!.Plan);
        Check(Math.Abs(clicked.Dv - has.Dv) < 1.0 && Math.Abs(clicked.Stops[0].T - has.Stops[0].T) < 1.0, $"D3: a click on the line gives {Text(clicked)}");
        PlanSolution held = Solve(first.Plan.With(0, first.Plan.Events[0] with { Hold = first.Stops[0].T })), moon = Solve(new MissionPlan { Events = new[] { PlanEdit.Start(_system["EARTH"]), E("MOON") }, Earliest = Start, Window = 40.0 });
        Check(held.Ok && Earlier(held) == null && moon.Ok && Earlier(moon) == null, $"D3: no line for a held departure or a wait of days");
        PlanSolution titan = Solve(Plan(900.0, E("TITAN")));
        PlanSolution? leaves = Earlier(titan);
        Say($"Titan: {Text(titan)}, and {(leaves == null ? "nothing" : Text(leaves))}");
        Check(leaves == null || leaves.Holds && leaves.Dv < 1.1 * titan.Dv && leaves.Stops[0].T < titan.Stops[0].T, $"D3: the line for Titan holds what it says");
    }

    #endregion

    #region Found by players

    // The craft that the page assumes before anything is measured.
    private static readonly EntryCraft Usual = new(300.0, 0.3, 4.0);

    // The air of a giant catches the craft into any orbit that its moons ask for.
    private static void UsualCraft()
    {
        MissionPlan By(params string[] on) => Plan(900.0, on.Select((b, i) => i == 0 ? ByAir(b) with { Ship = Usual } : E(b)).ToArray());
        PlanSolution[] s = All(By("SATURN"), By("SATURN", "TITAN"), By("SATURN", "RHEA"), By("SATURN", "TITAN", "RHEA"), By("JUPITER", "GANYMEDE"));
        foreach (PlanSolution x in s)
            Check(x.Holds && x.Stops[1].WindowKm > 0.0, $"E1: the assumed craft has a window: {Text(x)}, {x.Stops[1].WindowKm:F1} km {x.Failure}");
    }

    // In a window that misses the usual departure the good flights are the long ones, and a held arrival gives nothing cheaper.
    private static void ShortWindows()
    {
        const double Window = 100.0;
        (string Body, double From)[] cases = { ("MARS", 12486.0), ("JUPITER", 12486.0), ("SATURN", 12486.0), ("MARS", 13898.0), ("NEPTUNE", 13898.0) };
        Parallel.ForEach(cases, c =>
        {
            MissionPlan plan = Plan(Window, E(c.Body)) with { Earliest = c.From };
            PlanSolution s = Solve(plan);
            // Held arrivals at other flight times ask the same question with less to search.
            PlanBody to = _system[c.Body], home = _system["EARTH"];
            double half = Math.PI * Math.Sqrt(Math.Pow(0.5 * (home.Orbit.SemiMajor + to.Orbit.SemiMajor), 3.0) / _system.Mu) / DayS;
            PlanSolution[] others = Enumerable.Range(0, 10).Select(k => Solve(plan.With(1, plan.Events[1] with { Hold = c.From + 0.5 * Window + half * (0.5 + 0.3 * k) }))).Where(o => o.Holds).ToArray();
            double least = others.Length > 0 ? others.Min(o => o.Dv) : double.PositiveInfinity;
            lock (_check)
                Check(s.Holds && s.Dv < least + 50.0, $"E2: {c.Body} in {Window:F0} d from {c.From:F0} costs {s.Dv:F0} m/s, and with the arrival held {least:F0}");
        });
    }

    // A cell without a way on stays closed when each day has a price.
    private static void LeastTime()
    {
        (string A, string B, double By)[] cases = { ("MARS", "SATURN", 2500.0), ("JUPITER", "SATURN", 2500.0), ("SATURN", "JUPITER", 2500.0), ("JUPITER", "MARS", 2500.0), ("MARS", "EARTH", 700.0), ("JUPITER", "EARTH", 3500.0) };
        Parallel.ForEach(cases, c =>
        {
            MissionPlan plan = Plan(900.0, E(c.A), E(c.B)) with { Aim = PlanAim.LeastTime };
            string threw = "";
            try
            {
                PlanSolver.Solve(_system, plan.With(plan.Last, plan.Events[^1] with { NoLaterThan = Start + c.By }));
            }
            catch (Exception e)
            {
                threw = (e.InnerException ?? e).GetType().Name;
            }
            lock (_check)
                Check(threw.Length == 0, $"E3: least time to {c.A} and {c.B} within {c.By:F0} d has an answer {threw}");
        });
    }

    #endregion
}
