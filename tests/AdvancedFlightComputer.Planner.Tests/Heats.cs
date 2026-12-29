using System.Text.Json;
using AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;
using AdvancedFlightComputer.Planner.Engine;
using static AdvancedFlightComputer.Planner.Engine.PlanMath;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>The peak heating the planner shows, against entry guidance flown through the same air.</summary>
internal static class Heats
{
    private static readonly EntryCraft Ship = new(207.0, 0.35, 4.0);

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = Flights.WithSpheres(GameAir.WithIceGiants(points), GameAir.Of);
        // The same state gives the same heating.
        foreach ((string body, double h, double v) in new[] { ("EARTH", 70.0, 11.0), ("MARS", 45.0, 6.0), ("TITAN", 300.0, 7.0), ("SATURN", 200.0, 36.0) })
        {
            EntryModel m = Model(system[body], Ship with { Nose = 0.5 });
            double own = EntryWindow.Heating(system[body].Air!.Density(h), v, 0.5), guidance = m.HeatingRate(h * 1000.0, v * 1000.0) / 1000.0;
            check(Math.Abs(own / guidance - 1.0) < 1e-9, $"heating at {body}, {h:F0} km and {v:F0} km/s: {own:F2} kW/m2, guidance has {guidance:F2}");
        }

        Words(system, check);

        var cases = new (string Body, double Far, double Ap, double Leaves, double Ballistic, double Lift)[]
        {
            ("EARTH", 3.0, 0.0, 0.0, 207.0, 0.35), ("EARTH", 3.0, 33000.0, 0.0, 207.0, 0.35), ("EARTH", 3.0, 1000.0, 0.0, 207.0, 0.35), ("EARTH", 4.0, 0.0, 2.0, 207.0, 0.35), ("EARTH", 3.0, 33000.0, 0.0, 60.0, 0.6),
            ("MARS", 2.7, 33000.0, 0.0, 207.0, 0.35), ("MARS", 2.7, 1000.0, 0.0, 207.0, 0.35), ("MARS", 5.0, 33000.0, 0.0, 40.0, 0.35), ("MARS", 4.0, 0.0, 0.0, 207.0, 0.35), ("VENUS", 3.0, 33000.0, 0.0, 207.0, 0.35),
            ("TITAN", 6.0, 1500.0, 0.0, 207.0, 0.35), ("TITAN", 7.0, 0.0, 3.0, 207.0, 0.35), ("SATURN", 6.0, 5e6, 0.0, 207.0, 0.35), ("URANUS", 6.4, 1e6, 0.0, 207.0, 0.35),
        };
        var lines = new (bool Ok, string What)[cases.Length];
        Parallel.For(0, cases.Length, i =>
        {
            (string name, double far, double ap, double leaves, double ballistic, double lift) = cases[i];
            PlanBody b = system[name];
            EntryCraft ship = Ship with { Ballistic = ballistic, LiftToDrag = lift };
            EntryWindow w = b.Air!.For(ship);
            double speed = w.TopSpeed(far), radius = ap > 0.0 ? b.Radius + ap : 0.0;
            EntryAngles a = leaves > 0.0 ? w.Through(far, leaves).Angles : w.ForOrbit(speed, radius);
            string text = FormattableString.Invariant($"{name} at {speed:F2} km/s to {(leaves > 0.0 ? $"{leaves:F1} km/s far out" : ap > 0.0 ? $"{ap:F0} km" : "the ground")} with {ballistic:F0} kg/m2 and L/D {lift:F2}");
            if (!a.Ok)
            {
                lines[i] = (false, text + ": no window");
                return;
            }
            double own = w.PeakHeat(speed, a.Middle, radius, leaves);
            (double free, string how) = Guided(b, ship with { MaxHeat = 0.0 }, speed, a.Middle, radius, leaves, a.GlideDeg);
            (double held, _) = Guided(b, ship, speed, a.Middle, radius, leaves, a.GlideDeg);
            lines[i] = (own > 0.88 * free && own < 1.12 * free, FormattableString.Invariant($"{text}, {a.Middle:F2} deg: {own:F0} kW/m2, guidance flies {free:F0}, and {held:F0} with its limit ({how})"));
        });
        // From a low orbit the entry planner flies it. No plan of that peaks under its least, and a shallow entry comes near to it.
        foreach ((string name, double speed, double fpa) in new[] { ("EARTH", 7.9, 1.5), ("MARS", 3.6, 3.0) })
        {
            PlanBody b = system[name];
            EntryModel m = Model(b, Ship);
            var cfg = new EntryConfig { LoadFactorMax = Ship.MaxG };
            double own = b.Air!.For(Ship).PeakHeat(speed, fpa), least = new EntryDynamics(m).LeastPeakHeating(EntryDynamics.Energy(1.0 + b.EntryAlt / b.Radius, speed * 1000.0 / m.SpeedUnit), EntryPlanner.FinalEnergy(m, cfg), cfg).PeakWm2 / 1000.0;
            string what = FormattableString.Invariant($"{name} from an orbit at {speed:F1} km/s and {fpa:F1} deg: {own:F0} kW/m2, the least of the entry planner is {least:F0}");
            if (verbose)
                Console.WriteLine("  " + what);
            check(own > 0.95 * least && own < 1.25 * least, what);
        }
        // From a long ellipse it is still the fast guidance.
        double deorbit = system["MARS"].Air!.For(Ship).PeakHeat(4.8, 9.7), flown = Guided(system["MARS"], Ship, 4.8, 9.7, 0.0, 0.0, 15.0).Heat;
        check(Math.Abs(deorbit / flown - 1.0) < 0.12, FormattableString.Invariant($"MARS from a long ellipse at 4.8 km/s and 9.7 deg: {deorbit:F0} kW/m2, guidance flies {flown:F0}"));
        if (verbose)
            Console.WriteLine(FormattableString.Invariant($"  MARS from a long ellipse: {deorbit:F0} kW/m2, guidance flies {flown:F0}"));
        foreach ((bool ok, string what) in lines)
        {
            if (verbose)
                Console.WriteLine("  " + what);
            check(ok, what);
        }
    }

    // What the event says, for plans solved once.
    private static void Words(PlanSystem system, Action<bool, string> check)
    {
        MissionPlan Plan(string from, PlanEvent to) => PlanEdit.Fix(system, new MissionPlan { Events = new[] { PlanEdit.Start(system[from]), to }, Earliest = 12053.0, Window = 900.0 });
        MissionPlan mars = Plan("EARTH", PlanEdit.Make(system["MARS"], GoalChoice.Capture) with { Means = Means.Air, Ship = Ship });
        PlanSolution s = PlanSolver.Solve(system, mars);
        string Word(PlanSolution x) => PlanStatus.Of(system, x, 1, null, x.Broken).Text;
        double heat = PlanHeat.Of(system, s, 1) ?? 0.0;
        check(heat > 440.0 && Word(s) == "HEAT HIGH" && s.Holds, $"Mars by air: {heat:F0} kW/m2, {Word(s)}. It is a warning, and the plan holds");
        PlanSolution With(EntryCraft ship) => PlanSolver.Solve(system, mars.With(1, mars.Events[1] with { Ship = ship }));
        PlanSolution off = With(Ship with { MaxHeat = 0.0 }), blunt = With(Ship with { Nose = 4.0 });
        check(Word(off) != "HEAT HIGH" && Math.Abs(off.Dv - s.Dv) < 1e-6 && Math.Abs((PlanHeat.Of(system, off, 1) ?? 0.0) - heat) < 1e-6, $"without a heating limit the plan is the same and reads {Word(off)}");
        check(Math.Abs((PlanHeat.Of(system, blunt, 1) ?? 0.0) - 0.5 * heat) < 1e-6 && Word(blunt) != "HEAT HIGH", "a nose of four times the radius takes half of the heating");
        // A limit of the player comes before the warning.
        MissionPlan fast = mars.With(1, mars.Events[1] with { Limits = mars.Events[1].Limits.With(LimitOn.Speed, new Bound(null, 0.5)) });
        PlanSolution broken = PlanSolver.Solve(system, fast);
        check(!broken.Holds && Word(broken) == "OFF LIMIT", $"a plan over a limit reads {Word(broken)}, also when it is hot");

        // Drag passes at the periapsis of the capture, and a deorbit from a long ellipse.
        PlanEvent drag = PlanEdit.Make(system["EARTH"], GoalChoice.Aerobrake) with { Ship = Ship, Dip = 90.0 };
        PlanSolution passes = PlanSolver.Solve(system, Plan("MARS", drag));
        double v = passes.Ok ? Math.Sqrt(Math.Pow(passes.Legs[0].Arriving!.Value.Length, 2.0) + 2.0 * system["EARTH"].Mu / (system["EARTH"].Radius + 90.0)) : 0.0, want = Model(system["EARTH"], Ship).HeatingRate(90e3, v * 1000.0) / 1000.0;
        check(passes.Ok && Math.Abs((PlanHeat.Of(system, passes, 1) ?? 0.0) - want) < 1e-6 * want, $"drag passes at 90 km: {PlanHeat.Of(system, passes, 1):F0} kW/m2, {want:F0} expected");
        PlanEvent land = PlanEdit.Make(system["MARS"], GoalChoice.CaptureToLand) with { Lat = 10.0, Light = LightLimit.Off, Ship = Ship };
        PlanSolution down = PlanSolver.Solve(system, Plan("EARTH", land));
        check(down.Stops[^1].Land is { Ok: true } && PlanHeat.Of(system, down, 1) is > 50.0 and < 440.0, $"a landing at Mars from an orbit: {PlanHeat.Of(system, down, 1):F0} kW/m2");
        PlanSolution moon = PlanSolver.Solve(system, Plan("EARTH", PlanEdit.Make(system["MOON"], GoalChoice.Capture)));
        check(moon.Ok && PlanHeat.Of(system, moon, 1) == null, "no heating without air");

        // A plan saved before the craft had a heating limit.
        MissionPlan old = JsonSerializer.Deserialize<MissionPlan>(JsonSerializer.Serialize(mars).Replace(",\"MaxHeat\":440,\"Nose\":1", ""))!, now = JsonSerializer.Deserialize<MissionPlan>(JsonSerializer.Serialize(blunt.Plan))!;
        check(!JsonSerializer.Serialize(mars).Replace(",\"MaxHeat\":440,\"Nose\":1", "").Contains("MaxHeat") && old.Events[1].Ship == Ship && now.Events[1].Ship == Ship with { Nose = 4.0 }, $"a craft of an old save has the limits of guidance: {old.Events[1].Ship}");
    }

    private static EntryModel Model(PlanBody b, EntryCraft ship) => new()
    {
        BodyRadius = b.Radius * 1000.0, Mu = b.Mu * 1e9, Density = h => b.Air!.Density(h / 1000.0), SpeedOfSound = _ => 300.0, AtmosphereTop = b.EntryAlt * 1000.0,
        DragCoefficient = _ => 1.0, LiftToDrag = _ => ship.LiftToDrag, Mass = ship.Ballistic, ReferenceArea = 1.0, NoseRadius = ship.Nose,
    };

    /// <summary>The peak heating, kW/m^2, on the way that entry guidance flies, in air as it expects it over a body that does not turn.</summary>
    private static (double Heat, string How) Guided(PlanBody b, EntryCraft ship, double speed, double fpa, double apoapsis, double leaves, double glide)
    {
        EntryModel m = Model(b, ship);
        var cfg = new EntryConfig { DynamicPressureMax = 0.0, LoadFactorMax = ship.MaxG, HeatingRateMax = ship.MaxHeat * 1000.0, AltitudeFloor = 0.0 };
        var aim = leaves > 0.0 ? new FastEntry.Aim(FastGoal.Orbit) { EnergyJ = 0.5e6 * leaves * leaves } : apoapsis > 0.0 ? new FastEntry.Aim(FastGoal.Orbit, ApoapsisM: apoapsis * 1000.0)
            : new FastEntry.Aim(FastGoal.Land, Math.Cos(glide * Deg), Math.Sin(glide * Deg));
        double v = speed * 1000.0, heat = 0.0, load = 0.0, next = 0.0;
        var s = new FastEntry.State(m.BodyRadius + m.AtmosphereTop - 1.0, 0.0, 0.0, -v * Math.Sin(fpa * Deg), v * Math.Cos(fpa * Deg), 0.0, 0.0, 0.0, 0.0);
        var fast = new FastEntry();
        FastEntry.Command? cmd = null;
        const double Dt = 0.5;
        for (double t = 0.0; t < 6000.0; t += Dt)
        {
            double h = s.R - m.BodyRadius;
            if (fast.Left || h < 0.0 || (aim.Goal == FastGoal.Land && fast.PulledOut && FastEntry.SpeedRatio(m, s) < FastEntry.LeaveRatio))
                break;
            heat = Math.Max(heat, m.HeatingRate(h, s.Speed));
            load = Math.Max(load, m.LoadFactor(h, s.Speed));
            if (t >= next)
            {
                cmd = FastEntry.Solve(m, cfg, aim, s, fast.BankDeg, fast.Side, fast.PulledOut, cmd);
                next = t + 4.0;
            }
            s = Step(m, s, fast.Step(m, cfg, aim, s, cmd, double.NaN, Dt), Dt);
        }
        return (heat / 1000.0, FormattableString.Invariant($"{load:F1} g, {(fast.Left ? leaves > 0.0 ? $"out at {Math.Sqrt(Math.Max(0.0, 2.0 * FastEntry.EnergyOf(m.Mu, s))) / 1000.0:F2} km/s" : $"out to {FastEntry.Apoapsis(m.Mu, s) / 1000.0 - b.Radius:F0} km" : "stays")}"));
    }

    private static FastEntry.State Step(EntryModel m, FastEntry.State s, double bank, double dt)
    {
        V3 r = new(s.X, s.Y, s.Z), v = new(s.Vx, s.Vy, s.Vz);
        V3 Pull(V3 p, V3 q)
        {
            double far = p.Length, fast = q.Length, h = far - m.BodyRadius, drag = m.DragAccel(h, fast);
            V3 ahead = q * (1.0 / fast), up = (p - ahead * V3.Dot(p, ahead)).Unit();
            return p * (-m.Mu / (far * far * far)) + ahead * -drag + up * (drag * m.Ld(0.0) * Math.Cos(bank * Deg));
        }
        V3 a = Pull(r, v), b = Pull(r + v * (0.5 * dt), v + a * (0.5 * dt)), c = Pull(r + v * (0.5 * dt) + a * (0.25 * dt * dt), v + b * (0.5 * dt)), d = Pull(r + v * dt + b * (0.5 * dt * dt), v + c * dt);
        r += v * dt + (a + b + c) * (dt * dt / 6.0);
        v += (a + b * 2.0 + c * 2.0 + d) * (dt / 6.0);
        return s with { X = r.X, Y = r.Y, Z = r.Z, Vx = v.X, Vy = v.Y, Vz = v.Z };
    }
}
