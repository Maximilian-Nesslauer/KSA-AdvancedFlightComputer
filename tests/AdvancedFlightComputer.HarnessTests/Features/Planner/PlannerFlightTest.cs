using AdvancedFlightComputer.Features.Ui;
using System.Diagnostics;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// Solves mission plans on the bodies of the game, read with PlannerFrame, and prints what they cost.
public sealed class PlannerSolveTest : AfcTest
{
    public override string Name => "afc-planner-solve";

    public override bool OptIn => true;

    protected override void Execute(TestContext t)
    {
        PlanSystem system = PlannerFrame.Read(null, 4000.0);
        t.Info($"{system.All.Count()} bodies about {system.Star}, day {PlannerFrame.Now:F1}");
        MissionPlan saturn = PlannerFlight.Plan(system, 700.0, "Earth", ("Saturn", GoalChoice.Capture));
        Solve(t, system, "EARTH SATURN", saturn);
        Solve(t, system, "EARTH SATURN TITAN", PlannerFlight.Plan(system, 700.0, "Earth", ("Saturn", GoalChoice.Capture), ("Titan", GoalChoice.Capture)));
        Solve(t, system, "SATURN BY TITAN, GRAVITY", PlanEdit.SetAssist(system, saturn, 1, "Titan", out _, false));
        Solve(t, system, "SATURN BY TITAN, AIR", PlannerEntry.Fill(system, PlanEdit.SetAssist(system, saturn, 1, "Titan", out _, true)));
        Solve(t, system, "TITAN ENCELADUS", PlannerFlight.Plan(system, 100.0, "Titan", ("Enceladus", GoalChoice.Capture)));
    }

    private static void Solve(TestContext t, PlanSystem system, string name, MissionPlan plan)
    {
        var clock = Stopwatch.StartNew();
        PlanSolution s = PlanSolver.Solve(system, plan, default, new PlanRefine { Islands = 2 });
        t.Check(name + " solves", s.Ok, s.Ok ? $"{s.Dv:F0} m/s in {clock.ElapsedMilliseconds} ms" : s.Failure);
        if (!s.Ok)
            return;
        foreach (PlanLeg leg in s.Legs)
            t.Info($"  leg day {leg.Depart:F1} to {leg.Arrive:F1}, {leg.Days:F0} d");
        foreach (var stop in s.Stops)
            t.Info($"  stop day {stop.T:F1}, {stop.Dv:F0} m/s");
    }
}

// Flies a plan from a parking orbit with the burns of the page: PlannerBurns works each one out, makes it, and the stock auto burn flies it with the real engines.
// Parameters: craft (a vehicle save), to (bodies by comma), burns (how many to fly), alt (km), inc (deg), window (days), dt (s, while the engines run), wall (s of real time after which no new burn starts).
// The craft flies one burn over its stagings with auto-stage on, which a solid first stage needs.
public sealed class PlannerFlightTest : AfcTest
{
    public override string Name => "afc-planner-flight";

    public override bool OptIn => true;

    private readonly Stopwatch _wall = new();

    protected override void Execute(TestContext t)
    {
        _wall.Restart();
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        _flown = 0.0;
        string save = TestSupport.Param("craft", "SINGLESTAGE");
        string[] to = TestSupport.Param("to", "Luna").Split(',');
        int most = TestSupport.Param("burns", 3);
        SimDriver driver = t.Session.CreateDriver();
        driver.StepOrbits = true;
        // Auto-stage works in the frame of the game, which the driver does not run.
        using AutoStageTestPatches.Scope patches = AutoStageTestPatches.Apply();
        HashSet<string> before = TestSupport.CollectVehicleIds(t.System);
        Vehicle? craft = null;
        try
        {
            craft = VehicleSpawner.SpawnFromSave(save, t.System, home, "PlannerFlight", OrbitFixtures.CircularAt(home, TestSupport.Param("alt", 400.0) * 1000.0, driver.Elapsed));
            Program.ControlledVehicle = craft;
            driver.Step(0.05, 2);
            t.Info($"{save}: {craft.TotalMass:F0} kg");
            foreach (FiniteBurnPhase phase in FiniteBurns.FullThrottlePhases(craft).ToArray())
                t.Info($"  phase {phase.Thrust / 1000.0:F0} kN, {phase.MassFlowRate:F1} kg/s, {phase.MaxSeconds:F0} s, starts stage {phase.StartsStage}");
            StagingDetector.Arm(craft, true);

            PlannerSession.Reset();
            PlannerSession.SetSource(craft);
            if (!t.Check("the planner reads the system", PlannerSession.Plan != null, PlannerSession.Failure))
                return;
            PlanSystem system = PlannerSession.System!;
            PlannerSession.Set(PlannerFlight.Plan(system, TestSupport.Param("window", to[0] == "Luna" ? 30.0 : 700.0), PlannerSession.Plan!.Events[0], to.Select(b => (b, GoalChoice.Capture)).ToArray()));
            if (!t.Check("the plan solves", PlannerFlight.Wait(() => { PlannerSession.Poll(); return PlannerSession.Solved && !PlannerSession.Refining; }, 180.0), PlannerSession.Solution?.Failure ?? "no answer"))
                return;
            PlanSolution plan = PlannerSession.Solution!;
            t.Info($"plan {plan.Dv:F0} m/s: {string.Join(", ", plan.Stops.Select(s => $"day {s.T:F1} {s.Dv:F0} m/s"))}");
            t.Info($"solved after {_wall.Elapsed.TotalSeconds:F0} s of real time, leaves from {PlannerSession.Plan!.Events[0].Parked}");
            for (int i = 0; i < most && _wall.Elapsed.TotalSeconds < TestSupport.Param("wall", 150.0); i++)
            {
                if (!Next(t, driver, craft, i + 1))
                    break;
            }
            t.Info($"{_flown:F0} m/s flown, {plan.Dv:F0} planned");
            t.Check("the craft flies the plan to its end", Complete, $"at {craft.Parent.Id}, periapsis {(craft.Orbit.Periapsis - craft.Parent.MeanRadius) / 1000.0:F0} km, e {craft.Orbit.Eccentricity:F3}, day {PlannerFrame.Now:F1}");
        }
        finally
        {
            PlannerSession.Reset();
            if (craft != null)
                StagingDetector.ForgetVehicle(craft);
            Program.ControlledVehicle = null;
            TestSupport.DespawnNewVehicles(t.System, before);
        }
    }

    private bool Complete { get; set; }

    // The speed that the burns were made for, m/s.
    private double _flown;

    private bool Next(TestContext t, SimDriver driver, Vehicle craft, int number)
    {
        // A plan can leave long after now, and the page then shows a burn that lies as far ahead. Where there is none, the craft coasts on.
        for (int coast = 0; ; coast++)
        {
            PlannerFlight.Wait(() => { PlannerBurns.Poll(craft); return PlannerBurns.Next != null; }, 60.0);
            if (PlannerBurns.Next is { Ready: true })
                break;
            t.Info($"day {PlannerFrame.Now:F2} at {craft.Parent.Id}: {PlannerBurns.Next?.Why ?? "NO ANSWER"}");
            if (PlannerBurns.Next?.Why.StartsWith("PLAN COMPLETE", StringComparison.Ordinal) == true)
            {
                Complete = true;
                return false;
            }
            if (coast >= 60 && !t.Check($"burn {number}: there is one within 60 coasts", false))
                return false;
            // To the end of the wait that the page names, or on by a step that cannot jump over a sphere of influence.
            double until = PlannerBurns.Next?.Until ?? double.NaN, days = craft.Parent is IOrbiter ? 0.5 : 20.0;
            if (double.IsFinite(until) && until > PlannerFrame.Now)
                days = Math.Min(until - PlannerFrame.Now + 0.01, 1000.0);
            driver.StepFor(days * PlannerFrame.DayS, craft.Parent is IOrbiter ? 600.0 : 21600.0);
            // The test jumps through days in no time, so the answer from before is of no use.
            PlannerBurns.Clear();
        }
        NextBurn burn = PlannerBurns.Next!;
        string refusal = PlannerBurns.Refusal(craft);
        t.Info($"burn {number}: {burn.Kind} to {burn.Target}, {burn.Dv:F1} m/s on day {burn.T:F3} about {burn.Centre}, periapsis {burn.PeRadius:F0} km, miss {burn.MissBefore:F0} km");
        if (!t.Check($"burn {number}: the page makes it", refusal.Length == 0, refusal))
            return false;
        PlannerBurns.Create(craft);
        driver.Step(0.05);
        FlightComputer computer = craft.FlightComputer;
        if (!t.Check($"burn {number}: it is in the flight plan", computer.BurnPlan.BurnCount == 1))
            return false;

        if (computer.BurnPlan.TryGetBurn(0, out Burn? made) && made is not null)
        {
            _flown += made.DeltaVVlf.Length();
            var there = craft.Orbit.GetStateVectorsAt(made.Time);
            double3 way = made.DeltaVVlf.Transform(there.GetVlf2ParentCci().OrIdentity()).Transform(craft.Parent.GetCci2Cce()), asked = new(burn.Change.X, burn.Change.Y, burn.Change.Z);
            t.Info($"burn {number}: made {made.Time.Seconds() - burn.T * PlannerFrame.DayS:F1} s after the search, {made.DeltaVVlf.Length():F1} m/s, {Math.Acos(Math.Clamp(double3.Dot(way, asked) / way.Length() / asked.Length(), -1.0, 1.0)) * 180.0 / Math.PI:F2} deg off it, {Math.Acos(Math.Clamp(double3.Dot(way.NormalizeOrZero(), there.VelocityCci.Transform(craft.Parent.GetCci2Cce()).NormalizeOrZero()), -1.0, 1.0)) * 180.0 / Math.PI:F2} deg off prograde");
        }

        double mass = craft.TotalMass, seconds = Duration(craft, burn.Dv), lead = 0.5 * seconds + TestSupport.Param("turn", 900.0);
        // A coast is a conic in the game too, so long steps lose nothing. The time of the game is rounded, so the last hundredth stays.
        // Only on rails, though: a flight computer that holds an attitude keeps the craft in full physics, which steps through days of coast at a fixed rate.
        FlightComputerAttitudeMode held = computer.AttitudeMode;
        computer.AttitudeMode = FlightComputerAttitudeMode.Manual;
        driver.Step(0.05, 40);
        int steps = 0;
        double due = made?.Time.Seconds() ?? burn.T * PlannerFrame.DayS;
        for (; due - driver.Elapsed.Seconds() - lead is var left && left > 0.01; steps++)
        {
            double dt = Math.Min(left, Math.Clamp(left / 3.0, 20.0, 21600.0)), before = _wall.Elapsed.TotalSeconds;
            driver.Step(dt);
            if (_wall.Elapsed.TotalSeconds - before is var took && (steps < 3 || took > 0.3))
                t.Info($"  step of {dt:F0} s took {took:F2} s, on rails {craft.Situation.IsOnRails()}, {left:F0} s left, mode {computer.AttitudeMode} {computer.BurnMode}, alt {(craft.Orbit.Periapsis - craft.Parent.MeanRadius) / 1000.0:F1}-{(craft.Orbit.Apoapsis - craft.Parent.MeanRadius) / 1000.0:F1} km");
            if (_wall.Elapsed.TotalSeconds > 60.0 && !t.Check($"burn {number}: the coast to it is quick enough", false))
                return false;
        }
        computer.AttitudeMode = held;
        t.Info($"burn {number}: {steps} steps to it");
        t.Info($"burn {number}: starts after {_wall.Elapsed.TotalSeconds:F0} s of real time, {seconds:F0} s long");
        // The button of the page from here on, with an engine on as its hint asks for.
        for (int stage = 0; stage < 6 && !StagingHelpers.HasActiveEngineWithPropellant(craft); stage++)
            AutoStageFlightSupport.IgniteFirstStage(craft, driver);
        string noFly = BurnModeInput.FlyNextRefusal(craft);
        if (!t.Check($"burn {number}: FLY BURN is offered", noFly.Length == 0, noFly))
            return false;
        BurnModeInput.FlyWithAuto(craft);
        driver.Step(0.05, 2);
        double ignition = computer.Burn?.IgnitionTime.Seconds() ?? due;
        while (ignition - driver.Elapsed.Seconds() - 5.0 is var wait && wait > 0.05)
            driver.Step(Math.Min(wait, 0.1));
        t.Info($"burn {number}: ignition in {ignition - driver.Elapsed.Seconds():F1} s, active engine {StagingHelpers.HasActiveEngineWithPropellant(craft)}, mode {computer.BurnMode}, mass {craft.TotalMass:F0} kg");
        if (!t.Check($"burn {number}: the thrust points along the burn", Off(craft, burn) < (burn.Dv > 50.0 ? 5.0 : 30.0), $"{Off(craft, burn):F1} deg off, frame {computer.ActiveControlFrame}, attitude {computer.AttitudeMode} {computer.AttitudeTrackTarget}, rates {craft.BodyRates.Length() * 57.3:F2} deg/s"))
            return false;
        double3 speed = craft.Orbit.StateVectors.VelocityCci;
        driver.StepFor(ignition - driver.Elapsed.Seconds() + Math.Min(0.5 * seconds, 20.0), TestSupport.Param("dt", 0.1));
        t.Info($"burn {number}: under way, mode {computer.BurnMode}, mass {craft.TotalMass:F0} kg, nose {Off(craft, burn):F1} deg off, gained {(craft.Orbit.StateVectors.VelocityCci - speed).Length():F0} m/s with gravity");
        // A solid stage burns out, whatever the burn asks for. With auto-stage the next engine takes over.
        int still = 0;
        bool Done() => computer.BurnPlan.BurnCount == 0 || (still = computer.BurnMode == FlightComputerBurnMode.Manual ? still + 1 : 0) > 200;
        bool ended = driver.StepUntil(Done, TestSupport.Param("dt", 0.1), 6.0 * seconds + 600.0, () => $"burn mode {computer.BurnMode}, mass {craft.TotalMass:F0} kg");
        if (computer.Burn is { } rest)
        {
            ended &= rest.DeltaVToGoCci.Length() < 1.0;
            t.Info($"burn {number}: {rest.DeltaVToGoCci.Length():F0} m/s are left, engines {StagingHelpers.HasActiveEngineWithPropellant(craft)}");
            if (computer.BurnPlan.TryGetBurn(0, out Burn? node) && node is not null)
                computer.RemoveBurn(node);
        }
        t.Check($"burn {number}: the flight computer ends it", ended, $"{mass - craft.TotalMass:F0} kg used, {seconds:F0} s expected, {_wall.Elapsed.TotalSeconds:F0} s of real time");

        // Full tanks for the next one: this is about the plan, not about the size of the craft.
        // The call of the craft and not of its parts, which leaves the mass as it was.
        craft.RefillConsumables();
        driver.Step(0.05);
        PlannerBurns.Clear();
        // What the planner makes of the orbit that the burn left.
        PlannerFlight.Wait(() => { PlannerBurns.Poll(craft); return PlannerBurns.Next != null; }, 60.0);
        t.Info($"after burn {number}: about {craft.Parent.Id}, periapsis {(craft.Orbit.Periapsis - craft.Parent.MeanRadius) / 1000.0:F0} km, e {craft.Orbit.Eccentricity:F4}, then {PlannerBurns.Next?.Kind} {PlannerBurns.Next?.Dv:F1} m/s {PlannerBurns.Next?.Why}, periapsis at the target {PlannerBurns.Next?.PeRadius:F0} km, miss {PlannerBurns.Next?.MissBefore:F0} km");
        return true;
    }

    // Between the thrust of the active engines and the burn.
    private static double Off(Vehicle craft, NextBurn burn)
    {
        double3 nose = double3.UnitX.Transform(craft.FlightComputer.Tnm2Asmb).Transform(craft.Body2Cce), way = new(burn.Change.X, burn.Change.Y, burn.Change.Z);
        return Math.Acos(Math.Clamp(double3.Dot(nose, way) / way.Length(), -1.0, 1.0)) * 180.0 / Math.PI;
    }

    private static double Duration(Vehicle craft, double dv)
    {
        double time = 0.0, mass = craft.TotalMass;
        foreach (FiniteBurnPhase phase in FiniteBurns.FullThrottlePhases(craft))
        {
            if (!(phase.Thrust > 0.0) || !(phase.MassFlowRate > 0.0))
                continue;
            double exhaust = phase.Thrust / phase.MassFlowRate, most = Math.Min(phase.MaxSeconds, 0.95 * mass / phase.MassFlowRate);
            double needs = mass * (1.0 - Math.Exp(-dv / exhaust)) / phase.MassFlowRate;
            if (needs <= most)
                return time + needs;
            dv -= exhaust * Math.Log(mass / (mass - most * phase.MassFlowRate));
            mass -= most * phase.MassFlowRate;
            time += most;
        }
        return time;
    }
}

internal static class PlannerFlight
{
    public static MissionPlan Plan(PlanSystem system, double window, string from, params (string Body, GoalChoice Goal)[] to) => Plan(system, window, PlanEdit.Start(system[from]), to);

    public static MissionPlan Plan(PlanSystem system, double window, PlanEvent start, params (string Body, GoalChoice Goal)[] to)
        => PlanEdit.Fix(system, new MissionPlan { Events = to.Select(e => PlanEdit.Make(system[e.Body], e.Goal)).Prepend(start).ToArray(), Earliest = PlannerFrame.Now, Window = window });

    // The workers of the planner run in real time.
    public static bool Wait(Func<bool> done, double seconds)
    {
        var clock = Stopwatch.StartNew();
        while (clock.Elapsed.TotalSeconds < seconds)
        {
            if (done())
                return true;
            Thread.Sleep(20);
        }
        return false;
    }
}
