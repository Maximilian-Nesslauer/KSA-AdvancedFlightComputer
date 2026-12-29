using AdvancedFlightComputer.Planner.Engine;

namespace AdvancedFlightComputer.Planner.Tests;

/// <summary>Where the planner offers a pass through air, and where it must not.</summary>
internal static class Savings
{
    private static readonly EntryCraft Ship = new(207.0, 0.35, 4.0);

    public static void Run(PlanSystem points, Action<bool, string> check, bool verbose)
    {
        PlanSystem system = Flights.WithSpheres(GameAir.WithIceGiants(points), GameAir.Of);
        PlanEvent E(string body, GoalChoice goal = GoalChoice.Capture) => PlanEdit.Make(system[body], goal);
        MissionPlan Plan(params PlanEvent[] on) => PlanEdit.Fix(system, new MissionPlan { Events = on.Prepend(PlanEdit.Start(system["EARTH"])).ToArray(), Earliest = 12053.0, Window = 900.0 });
        MissionPlan Crewed(MissionPlan plan, EntryCraft ship) => plan.With(plan.Events.Select(e => e.MeetsAir ? e with { Ship = ship } : e));
        string Name(MissionPlan plan) => string.Join(" ", plan.Events.Select(e => e.Body + (e.Auto ? "*" : "") + (e.Means == Means.Air ? " BY AIR" : e.Then == Outcome.PassOn ? " FLYBY" : "")));

        // Which places it looks at.
        foreach ((MissionPlan plan, string expected) in new[]
        {
            (Plan(E("MARS")), "2 MARS"),
            (Plan(E("MARS") with { Means = Means.Air }), ""),
            (Plan(E("MARS", GoalChoice.Aerobrake)), "2 MARS"),
            (Plan(E("MOON")), ""),
            (Plan(E("MOON"), E("EARTH")), ""),
            (Plan(E("MARS", GoalChoice.Flyby)), ""),
            (Plan(E("VENUS", GoalChoice.Flyby), E("MARS")), "2 VENUS, 3 MARS"),
            (Plan(E("SATURN")), "2 SATURN, 2 TITAN"),
            (Plan(E("TITAN")), "2 SATURN, 3 TITAN"),
            (Plan(E("RHEA")), "2 SATURN, 3 TITAN"),
            (Plan(E("SATURN"), E("TITAN"), E("RHEA")), "2 SATURN, 3 TITAN"),
            (Plan(E("SATURN") with { Moon = MoonPath.Set }, E("RHEA")), "2 SATURN, 2 TITAN"),
            (PlanEdit.SetAssist(system, Plan(E("SATURN")), 1, "TITAN", out _, air: false), "2 SATURN, 3 TITAN"),
            (PlanEdit.SetAssist(system, Plan(E("SATURN")), 1, "TITAN", out _, air: true), "2 SATURN"),
        })
        {
            (int Event, string By, MissionPlan Plan)[] ways = PlanSavings.Ways(system, plan).ToArray();
            string found = string.Join(", ", ways.Select(w => w.Event + 1 + " " + w.By));
            if (verbose)
                Console.WriteLine($"  {Name(plan)}: {found}");
            check(found == expected, $"air for {Name(plan)}: looks at {found}, expected {expected}");
            foreach ((_, string by, MissionPlan way) in ways)
                check(way.Events.Count(e => e.Means == Means.Air) == plan.Events.Count(e => e.Means == Means.Air) + 1 && way.Events.Any(e => e.Means == Means.Air && e.Body == by) && way.Events.All(e => e.Modelled) && PlanEdit.Fix(system, way).Key() == way.Key(),
                    $"{Name(plan)} with air at {by} is {Name(way)}");
        }

        PlanSolution Solve(MissionPlan plan) => PlanSolver.Solve(system, plan);
        AirSaving[] Found(PlanSolution best, EntryCraft ship) => PlanSavings.Find(system, best, p => Crewed(p, ship), Solve).ToArray();
        MissionPlan mars = Plan(E("MARS"));
        PlanSolution plain = Solve(mars);
        AirSaving[] own = Found(plain, Ship);
        check(own is [{ By: "MARS", Event: 1, Warning: "HEAT HIGH" }] && Math.Abs(own[0].Saves - (plain.Dv - own[0].Solution.Dv)) < 1e-6 && own[0].Saves > 500.0, $"Mars: air saves {(own.Length > 0 ? own[0].Saves : 0.0):F0} m/s, {(own.Length > 0 ? own[0].Warning : "")}");
        check(Found(plain, Ship with { Ballistic = 40.0 }) is [{ Warning: "" }], "Mars with a light craft: air saves, and nothing is wrong with it");
        check(Found(plain, Ship with { MaxG = 0.5 }).Length == 0, "Mars at 0.5 g: there is no window, so air is not offered");
        // The capture at Saturn suits Titan by air as well as by engine, so it is worth a line.
        PlanSolution titan = Solve(Plan(E("TITAN")));
        AirSaving[] inward = Found(titan, Ship);
        check(inward.Any(w => w is { By: "SATURN", Event: 1, Saves: > 200.0 }) && inward.All(w => w.Solution.Plan.Events.Zip(w.Solution.Stops).All(x => x.First.Means != Means.Air || !x.Second.NoAir)), $"Titan for {titan.Dv:F0} m/s: air saves {string.Join(", ", inward.Select(w => $"{w.By} {w.Saves:F0} {w.Warning}"))}");
        PlanSolution triton = Solve(Plan(E("TRITON")));
        check(triton.Holds && Found(triton, Ship).All(x => x.By != "TRITON"), "the air of Triton is too thin, so it is not offered");
        // The limits of the plan hold for what is offered.
        double date = plain.Stops[1].T;
        PlanSolution held = Solve(mars.With(1, mars.Events[1] with { Hold = date }));
        AirSaving[] then = Found(held, Ship);
        check(held.Holds && then is [{ Solution.Holds: true } x] && Math.Abs(x.Solution.Stops[1].T - date) < 0.01, $"Mars with a held date: air is offered for that date");
        // The apoapsis is low, so the engine needs more than this, and the plan is not one to compare with.
        PlanSolution over = Solve(mars.With(1, mars.Events[1] with { Limits = mars.Events[1].Limits.With(LimitOn.Burn, new Bound(null, 10.0)) }));
        check(!over.Holds && Found(over, Ship).Length == 0, "nothing is offered against a plan that breaks a limit");
    }
}
