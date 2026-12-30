using System.Text.Json;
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
    private static Vehicle Begin(Func<CelestialSystem, Vehicle> craft)
    {
        Begin();
        Vehicle made = craft(Universe.CurrentSystem!);
        Universe.CurrentSystem!.Add(made);
        Program.ControlledVehicle = made;
        return made;
    }

    private static void Begin()
    {
        PlannerMap.Reset();
        PlannerView.Reset();
        PlannerSession.Reset();
        PlannerMapOverlay.Reset();
        AfcConsole.Reset();
        InputEvents.BurnUpdateBuffer.Clear();
        Program.ControlledVehicle = null;
        Universe.Clock = Start * PlanMath.DayS;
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
