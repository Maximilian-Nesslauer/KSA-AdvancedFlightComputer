using System.Text.Json;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.Features.Ui.Console;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using KSA;

namespace AdvancedFlightComputer.UiMock;

/// <summary>
/// What the page shows. A scenario sets the clock and the craft, edits the plan and presses the verbs, and the real planner answers. It returns once for each frame it waits, with what it waits for, so the page
/// draws all the time.
/// </summary>
internal static class Scenarios
{
    public static readonly (string Name, string What, Func<IEnumerable<string>> Run)[] All =
    {
        ("plan", "A plan without a craft: Earth, past Venus, to an orbit at Mars.", PlanOnly),
        ("orbit", "A craft in low Earth orbit before the departure to Mars.", InOrbit),
        ("correction", "The same craft on its way after a departure 1 % short, with a correction due.", Correction),
        ("changed", "The same craft on its way after a good departure, with an edit of the plan that it does not fly yet.", Changed),
        ("again", "The same craft on its way past Venus after a departure 5 % short that was not topped up, with the rest of its plan solved again.", Again),
        ("deleted", "The burn made and deleted, then made and flown well, with the plan as it was each time.", Deleted),
        ("paused", "The departure burn with the game paused in it, a weak engine and a late stage, then cut short, with one alert at the end.", Paused),
        ("saturn", "A craft about Titan before a tour of the moons of Saturn.", Saturn),
    };

    /// <summary>The day everything starts. With this one and the orbit below, the way to Mars needs no burn between, so the correction is the next burn after the departure.</summary>
    private const double Start = 12800.0;

    private static PlanSystem? _bodies;

    private static IEnumerable<string> PlanOnly()
    {
        Begin();
        yield return "START";
        Add("VENUS", GoalChoice.Flyby);
        Add("MARS", GoalChoice.Capture);
        foreach (string wait in Solved())
            yield return wait;
    }

    private static IEnumerable<string> InOrbit()
    {
        Vehicle craft = Begin(at => Orbiter(at, "KESTREL", "EARTH", 220.0, 260.0, 28.5, 180.0));
        yield return "START";
        Add("MARS", GoalChoice.Capture);
        foreach (string wait in Solved().Concat(Burn(craft)))
            yield return wait;
    }

    private static IEnumerable<string> Correction() => OnTheWay(share: 0.99, days: 12.0);

    private static IEnumerable<string> Changed()
    {
        foreach (string wait in OnTheWay(share: 1.0, days: 40.0))
            yield return wait;
        // A higher orbit at Mars.
        Change(1, e => e with { Pe = 500.0, Ap = 20000.0 });
        foreach (string wait in Solved())
            yield return wait;
    }

    private static IEnumerable<string> Again()
    {
        Vehicle craft = Begin(at => Orbiter(at, "KESTREL", "EARTH", 220.0, 260.0, 28.5, 180.0), 12053.0);
        yield return "START";
        PlannerSession.Set(PlannerSession.Plan! with { Window = 700.0 });
        Add("VENUS", GoalChoice.Flyby);
        Add("MARS", GoalChoice.Capture);
        foreach (string wait in Solved().Concat(Burn(craft)))
            yield return wait;
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        yield return "BURN CREATED";
        // The page is closed from here to the answer: nothing of it runs.
        PlannerMap.Close();
        Flight.FlyBurn(craft, 0.95);
        AfcAlerts.Shown.Clear();
        PlanFlight before = PlannerBurns.Held(craft.Id)!;
        for (int i = 0; AfcAlerts.Shown.Count == 0; i++)
            yield return Expect(i < 1000, "ALERT FOR THE REST OF THE DEPARTURE");
        Say(before, "BEFORE");
        Expect(PlannerBurns.Held(craft.Id) is { Due: true, Changed: null }, "THE BURN IS SEEN FLOWN");
        while (craft.Parent is Celestial)
            Flight.To(craft, PlannerFrame.Now + 0.05);
        Flight.To(craft, PlannerFrame.Now + 0.1);
        // Too fast for a search.
        Universe.Speed = 1e6;
        for (int i = 0; i < 80; i++)
            yield return "FAST WARP";
        Expect(!PlannerAgain.Solving(craft) && PlannerBurns.Held(craft.Id)!.Due, "NO SEARCH UNDER FAST WARP");
        Universe.Speed = 1.0;
        // The coast goes on under it, and what came too late is not taken.
        for (int i = 0; !PlannerAgain.Solving(craft); i++)
            yield return Expect(i < 2000, "SEARCH STARTS");
        Flight.To(craft, PlannerFrame.Now + 40.0);
        while (PlannerAgain.Solving(craft))
            yield return "SOLVING THE REST";
        Expect(PlannerBurns.Held(craft.Id) is { Due: true, Changed: null }, "A LATE ANSWER IS NOT TAKEN");
        for (int i = 0; PlannerBurns.Held(craft.Id)!.Due; i++)
            yield return Expect(i < 6000, "SOLVING THE REST AGAIN");
        PlanFlight after = PlannerBurns.Held(craft.Id)!;
        Say(after, "AFTER");
        Expect(after is { Changed.Dv: < -10.0 } && after.Legs[after.Leg].FixAt > PlannerFrame.Now && ReferenceEquals(after.Plan, before.Plan) && craft.FlightComputer.BurnPlan.BurnCount == 0, "THE PLAN CHANGED AND NO BURN WAS MADE");
        PlannerMap.Open();
        foreach (string wait in Solved().Concat(Burn(craft)))
            yield return wait;
        Expect(PlannerBurns.Shown(craft) == PlanShown.Flown && PlannerSession.Solution is { Holds: true } s && s.Legs[0].Trim != null, "THE PAGE SHOWS THE NEW ONE");
        Expect(PlannerBurns.Next is { Kind: NextKind.Correction, PlannedDv: > 0.0 }, "THE NEXT BURN IS A CORRECTION");
    }

    private static IEnumerable<string> Deleted()
    {
        foreach (string wait in InOrbit())
            yield return wait;
        Vehicle craft = Program.ControlledVehicle!;
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        PlanFlight held = PlannerBurns.Held(craft.Id)!;
        for (int i = 0; i < 150; i++)
            yield return "BURN CREATED";
        Expect(PlannerBurns.Created(craft), "THE BURN STANDS");
        Flight.Delete(craft);
        for (int i = 0; i < 150; i++)
            yield return "BURN DELETED";
        Expect(!PlannerBurns.Created(craft) && PlannerBurns.Held(craft.Id) is { Due: false } same && same.Legs.SequenceEqual(held.Legs), "THE PLAN IS AS IT WAS");
        foreach (string wait in Burn(craft))
            yield return wait;
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        yield return "BURN CREATED";
        // It is let go by.
        Flight.To(craft, craft.FlightComputer.BurnPlan.Burns[0].Time.Days + 0.02);
        for (int i = 0; i < 250; i++)
            yield return "BURN NOT FLOWN";
        Expect(!PlannerBurns.Created(craft) && PlannerBurns.Held(craft.Id)!.Due == false, "A BURN NOT FLOWN MOVES NOTHING");
        Flight.Delete(craft);
        foreach (string wait in Burn(craft))
            yield return wait;
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        yield return "BURN CREATED";
        Flight.FlyBurn(craft);
        AfcAlerts.Shown.Clear();
        for (int i = 0; !PlannerBurns.Held(craft.Id)!.Due; i++)
            yield return Expect(i < 1000, "BURN FLOWN");
        while (craft.Parent is Celestial)
            Flight.To(craft, PlannerFrame.Now + 0.05);
        for (int i = 0; PlannerBurns.Held(craft.Id)!.Due; i++)
            yield return Expect(i < 6000, "SOLVING THE REST AGAIN");
        Expect(PlannerBurns.Held(craft.Id)!.Changed == null && AfcAlerts.Shown.Count == 0, "A CLEAN FLIGHT KEEPS ITS PLAN");
        PlannerSession.Again();
        Expect(PlannerBurns.Held(craft.Id)!.Due, "RE-SOLVE ASKS FOR IT");
        // An edit comes first.
        Change(1, e => e with { Pe = 500.0, Ap = 20000.0 });
        for (int i = 0; i < 200; i++)
            yield return "EDIT";
        Expect(!PlannerAgain.Solving(craft) && PlannerBurns.Held(craft.Id) is { Due: true, Changed: null }, "AN EDIT COMES FIRST");
        PlannerSession.Undo();
        for (int i = 0; PlannerBurns.Held(craft.Id)!.Due; i++)
            yield return Expect(i < 6000, "SOLVING THE REST AGAIN");
        Expect(PlannerSession.Note == PlannerText.RestKept, "THE PAGE SAYS THAT IT STAYS");
        foreach (string wait in Solved().Concat(Burn(craft)))
            yield return wait;
    }

    private static IEnumerable<string> Paused()
    {
        foreach (string wait in InOrbit())
            yield return wait;
        Vehicle craft = Program.ControlledVehicle!;
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        yield return "BURN CREATED";
        Burn burn = craft.FlightComputer.BurnPlan.Burns[0];
        BurnTarget target = craft.FlightComputer.Burn!;
        double length = burn.DeltaVVlf.Length();
        target.IgnitionTime = new UniverseTime(burn.Time.Seconds() - 150.0);
        Flight.To(craft, (target.IgnitionTime.Seconds() - 60.0) / PlanMath.DayS);
        foreach (string wait in Runs(craft, burn, 2.0, 0.0, "COAST"))
            yield return wait;
        Flight.To(craft, target.IgnitionTime.Days);
        target.StartedAt = target.IgnitionTime;
        AfcAlerts.Shown.Clear();
        PlanFlight held = PlannerBurns.Held(craft.Id)!;
        bool Goes() => ReferenceEquals(PlannerBurns.Held(craft.Id), held) && AfcAlerts.Shown.Count == 0;
        foreach (string wait in Runs(craft, burn, 5.0, length / 15.0, "BURN RUNS"))
            yield return wait;
        Expect(Goes(), "THE BURN IS NOT OVER WHILE IT RUNS");
        for (long from = Environment.TickCount64; Environment.TickCount64 - from < 14000;)
            yield return "GAME PAUSED";
        Expect(Goes(), "THE BURN IS NOT OVER IN A PAUSE");
        // Less in one look than the least change of an orbit that counts.
        foreach (string wait in Runs(craft, burn, 14.0, 0.02, "WEAK ENGINE"))
            yield return wait;
        Expect(Goes(), "THE BURN IS NOT OVER WITH A WEAK ENGINE");
        foreach (string wait in Runs(craft, burn, 6.0, 0.0, "NEXT STAGE LIGHTS LATE"))
            yield return wait;
        Expect(Goes(), "THE BURN IS NOT OVER BETWEEN STAGES");
        foreach (string wait in Runs(craft, burn, 6.0, length / 15.0, "BURN RUNS"))
            yield return wait;
        Expect(Goes(), "THE BURN IS NOT OVER AFTER THE STAGE");
        // Cut short, and the game keeps it in the flight plan.
        foreach (string wait in Runs(craft, burn, 14.0, 0.0, "BURN CUT SHORT"))
            yield return wait;
        for (int i = 0; AfcAlerts.Shown.Count == 0; i++)
            yield return Expect(i < 1000, "ALERT FOR THE REST OF THE DEPARTURE");
        Expect(PlannerBurns.Held(craft.Id) is { Due: true } && craft.FlightComputer.BurnPlan.BurnCount == 1, "THE CUT BURN IS SEEN FLOWN");
        foreach (string wait in Runs(craft, burn, 5.0, 0.0, "AFTER THE CUTOFF"))
            yield return wait;
        Expect(AfcAlerts.Shown.Count == 1, "ONE ALERT");
        Flight.Delete(craft);
        foreach (string wait in Burn(craft))
            yield return wait;
    }

    /// <summary>The clock at the speed of the real one, with an engine of this many m/s2 along the burn.</summary>
    private static IEnumerable<string> Runs(Vehicle craft, Burn burn, double seconds, double thrust, string what)
    {
        double from = Universe.Clock, all = burn.DeltaVVlf.Length();
        for (long last = Environment.TickCount64; Universe.Clock - from < seconds;)
        {
            yield return what;
            double step = (Environment.TickCount64 - last) / 1000.0;
            last = Environment.TickCount64;
            Universe.Clock += step;
            if (thrust > 0.0)
                Flight.Thrust(craft, burn, thrust * step / all);
        }
    }

    private static string Expect(bool holds, string what) => holds ? what : throw new InvalidOperationException("NOT SO: " + what);

    private static void Say(PlanFlight f, string when)
        => Console.WriteLine($"{when}: {string.Join(", ", f.Legs.Select(l => $"{l.From} {l.Depart:F1} TO {l.To} {l.Arrive:F1}" + (l.FixAt is { } fix ? $" CORRECTION {fix:F1} {1000.0 * l.FixChange.Length:F0} m/s" : "")))} DUE {f.Due} CHANGED {f.Changed}");

    private static IEnumerable<string> Saturn()
    {
        Vehicle craft = Begin(at => Orbiter(at, "CORMORANT", "TITAN", 1500.0, 1500.0, 5.0, 0.0));
        yield return "START";
        // The moons are in every position to each other within weeks, so the usual window of years only takes the solver longer.
        PlannerSession.Set(PlannerSession.Plan! with { Window = 40.0 });
        Add("RHEA", GoalChoice.Capture);
        Add("DIONE", GoalChoice.Capture);
        foreach (string wait in Solved().Concat(Burn(craft)))
            yield return wait;
    }

    #region Steps

    private static IEnumerable<string> OnTheWay(double share, double days)
    {
        foreach (string wait in InOrbit())
            yield return wait;
        Vehicle craft = Program.ControlledVehicle!;
        // CREATE BURN and FLY BURN, as the player presses them.
        PlannerBurns.Create(craft);
        InputEvents.Apply();
        yield return "BURN CREATED";
        Flight.FlyBurn(craft, share);
        yield return "BURN FLOWN";
        Flight.To(craft, PlannerFrame.Now + days);
        foreach (string wait in Burn(craft))
            yield return wait;
    }

    /// <summary>A new system with the clock at the start, and the planner open on it.</summary>
    private static Vehicle Begin(Func<CelestialSystem, Vehicle> craft, double start = Start)
    {
        Begin(start);
        Vehicle made = craft(Universe.CurrentSystem!);
        Universe.CurrentSystem!.Add(made);
        Program.ControlledVehicle = made;
        return made;
    }

    private static void Begin(double start = Start)
    {
        PlannerMap.Reset();
        PlannerView.Reset();
        PlannerSession.Reset();
        PlannerMapOverlay.Reset();
        AfcConsole.Reset();
        InputEvents.BurnUpdateBuffer.Clear();
        Program.ControlledVehicle = null;
        Universe.Clock = start * PlanMath.DayS;
        Universe.Speed = 1.0;
        _bodies ??= ReadBodies();
        Universe.CurrentSystem = new CelestialSystem(_bodies, home: "EARTH");
        PlannerMap.Open();
    }

    private static PlanSystem ReadBodies()
    {
        using JsonDocument file = JsonDocument.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "mockup.json")));
        return MockupSystem.Read(file.RootElement);
    }

    /// <summary>A craft in orbit, with two stages of about 9 km/s.</summary>
    /// <param name="node">The longitude of the ascending node, deg.</param>
    private static Vehicle Orbiter(CelestialSystem system, string name, string body, double peKm, double apKm, double incDeg, double node)
    {
        Celestial at = system.Body(body);
        double pe = at.MeanRadius / 1000.0 + peKm, ap = at.MeanRadius / 1000.0 + apKm, i = incDeg * PlanMath.Deg, n = node * PlanMath.Deg;
        double3 toPe = new(Math.Cos(n), Math.Sin(n), 0.0), along = new(-Math.Sin(n) * Math.Cos(i), Math.Cos(n) * Math.Cos(i), Math.Sin(i));
        doubleQuat toCommon = at.GetCci2Cce();
        double speed = Math.Sqrt(2.0 * at.Mu / 1e9 * ap / (pe * (pe + ap)));
        return new Vehicle(name, at, (toPe * pe).Transform(toCommon).Planner(), (along * speed).Transform(toCommon).Planner(), Start)
        {
            Stages = [new StageFuel(2, 118000.0, 74000.0, 4400.0), new StageFuel(3, 38000.0, 27000.0, 4400.0)], Thrust = [900e3, 250e3],
        };
    }

    private static void Add(string body, GoalChoice goal)
    {
        PlanSystem system = PlannerSession.System!;
        PlannerSession.Set(PlanEdit.Insert(system, PlannerSession.Plan!, PlannerSession.Plan!.Events.Count, body, goal, out string answer), answer);
    }

    private static void Change(int index, Func<PlanEvent, PlanEvent> how) => PlannerSession.SetEvent(index, how(PlannerSession.Plan!.Events[index]));

    private static IEnumerable<string> Solved()
    {
        do
            yield return "SOLVING";
        while (PlannerSession.Running || PlannerSession.Refining);
    }

    private static IEnumerable<string> Burn(Vehicle craft)
    {
        do
            yield return "WORKING OUT BURN";
        while (!HasBurn);
    }

    // After a jump of the clock the planner shows the old burn until it has the new one.
    private static bool HasBurn => PlannerBurns.Next is { } next && (!next.Ready || next.T >= PlannerFrame.Now);

    /// <summary>Nothing on the page is still worked out.</summary>
    public static bool Settled => !PlannerSession.Running && !PlannerSession.Refining && !PlannerSession.Clashing && !PlannerSession.Pricing && !PlannerSession.LookingEarlier && !PlannerSession.LookingForAir
        && PlannerSession.Trades.All(t => t.Solution != null) && (Program.ControlledVehicle == null || PlannerSession.Plan is not { Last: > 0 } || HasBurn || !PlannerSession.Solved);

    #endregion
}
