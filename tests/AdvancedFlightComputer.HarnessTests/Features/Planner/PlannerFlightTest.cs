using AdvancedFlightComputer.Features.Ui;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Reflection;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.AutoStage;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Planner;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using AdvancedFlightComputer.Planner.Engine;
using Brutal.Numerics;
using HarmonyLib;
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
// Parameters: craft (a vehicle save), to (the events by comma), burns (how many to fly), alt (km), window (days), dt (s, while the engines run), wall (s of real time after which no new burn starts), coasts (how many between two burns).
// An event is a body, with what happens there after a colon: orbit (without one), air (an orbit caught by the air), flyby, airflyby or land.
// target=<a vehicle save> puts another craft in an orbit about the home body, talt km up, and to=PlannerTarget is the rendezvous with it.
// start=<a body> parks the craft there instead of at the home body, for a craft that flies well through air but has not the speed to get there.
// assist=Titan puts a pass of that moon before the last event, for by=air through its air and for by=gravity over it.
// A pass by air goes the way of the page: MEASURE (measure=0 leaves the assumed craft), SET AEROPASS, and entry guidance engaged turn s before the air. A landing gets its site with SET LANDING SITE, and with descend=1 LAND flies it, from orbit by EXECUTE and out of an arrival by ORBITAL ENTRY.
// Both run at pace times real time, because the guidance solves against the wall clock.
// The craft flies one burn over its stagings with auto-stage on, which a solid first stage needs.
public sealed class PlannerFlightTest : AfcTest
{
    public override string Name => "afc-planner-flight";

    public override bool OptIn => true;

    private readonly Stopwatch _wall = new();

    private static readonly ConcurrentQueue<string> GuidanceLines = new();

    private static void QueueGuidanceLine(Vehicle vehicle, string message) => GuidanceLines.Enqueue(message);

    // What happens at a body, by the word after the colon.
    private static PlanEvent Event(PlanSystem system, string asked)
    {
        string[] parts = asked.Split(':', 2, StringSplitOptions.TrimEntries);
        PlanBody body = system[parts[0]];
        return parts.Length == 1 ? PlanEdit.Make(body, GoalChoice.Capture) : parts[1].ToLowerInvariant() switch
        {
            "orbit" => PlanEdit.Make(body, GoalChoice.Capture),
            "air" => PlanEdit.Make(body, GoalChoice.Capture) with { Means = Means.Air },
            "flyby" => PlanEdit.Make(body, GoalChoice.Flyby),
            "airflyby" => PlanEdit.Make(body, GoalChoice.Flyby) with { Means = Means.Air },
            "land" => PlanEdit.Make(body, body.LandsFromOrbit ? GoalChoice.CaptureToLand : GoalChoice.LandDirect),
            _ => throw new ArgumentException($"parameter to: no event '{parts[1]}'"),
        };
    }

    private const string TargetId = "PlannerTarget";

    protected override void Execute(TestContext t)
    {
        _wall.Restart();
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        _flown = 0.0;
        Complete = false;
        string save = TestSupport.Param("craft", "SINGLESTAGE");
        string[] to = TestSupport.Param("to", "Luna").Split(',');
        int most = TestSupport.Param("burns", 3);
        SimDriver driver = t.Session.CreateDriver();
        driver.StepOrbits = true;
        // Auto-stage works in the frame of the game, which the driver does not run.
        using AutoStageTestPatches.Scope patches = AutoStageTestPatches.Apply();
        HashSet<string> before = TestSupport.CollectVehicleIds(t.System);
        Vehicle? craft = null;
        string assist = TestSupport.Param("assist", ""), target = TestSupport.Param("target", "");
        bool byAir = TestSupport.Param("by", "air") != "gravity";
        // A pass or a landing through air needs the air of the player.
        using KsaeroScope? aero = to.Any(x => x.Contains(":air") || x.Contains(":land")) || (assist.Length > 0 && byAir) ? KsaeroScope.Apply() : null;
        if (aero != null)
            t.Info(aero.Status);
        try
        {
            if (target.Length > 0)
                VehicleSpawner.SpawnFromSave(target, t.System, home, TargetId, OrbitFixtures.CircularAt(home, TestSupport.Param("talt", 800.0) * 1000.0, driver.Elapsed));
            IParentBody from = home;
            if (TestSupport.Param("start", "") is { Length: > 0 } start)
            {
                if (!t.Check("the start body is there", t.System.All.AsSpan().ToArray().FirstOrDefault(a => a.Id == start) is IParentBody, start))
                    return;
                from = (IParentBody)t.System.All.AsSpan().ToArray().First(a => a.Id == start);
            }
            Orbit parking = OrbitFixtures.CircularAt(from, TestSupport.Param("alt", 400.0) * 1000.0, driver.Elapsed);
            if (TestSupport.Param("save", "") is { Length: > 0 } game)
            {
                // The craft as it is in a saved game, by its name there.
                using var reader = new StreamReader(Path.Combine(GameSaves.SaveFolderPath, game, "universe.xml"));
                var universe = (UniverseData)GameSaves.UniverseSerializer.Deserialize(reader)!;
                universe.OnDataLoad(KSA.Mod.Empty);
                craft = VehicleFixtures.SpawnFromSaveData(t.System, from, universe.CelestialSystems.SelectMany(s => s.Vehicles).Single(v => v.Id == save), "PlannerFlight", parking);
            }
            else
                craft = VehicleSpawner.SpawnFromSave(save, t.System, from, "PlannerFlight", parking);
            Program.ControlledVehicle = craft;
            driver.Step(0.05, 2);
            t.Info($"{save}: {craft.TotalMass:F0} kg");
            _propellant.Clear();
            foreach (Tank tank in craft.Parts.Tanks.Modules)
                foreach (Mole mole in tank.Moles)
                    _propellant[mole] = craft.Parts.Moles.GetModuleAndAllMutableStatesForInitialization(mole).State.Mass;
            foreach (FiniteBurnPhase phase in FiniteBurns.FullThrottlePhases(craft).ToArray())
                t.Info($"  phase {phase.Thrust / 1000.0:F0} kN, {phase.MassFlowRate:F1} kg/s, {phase.MaxSeconds:F0} s, starts stage {phase.StartsStage}");
            StagingDetector.Arm(craft, true);

            if (TestSupport.Param("landonly", false))
            {
                // Only the landing from the orbit that a plan ends in.
                for (int stage = 0; stage < 6 && !StagingHelpers.HasActiveEngineWithPropellant(craft); stage++)
                    AutoStageFlightSupport.IgniteFirstStage(craft, driver);
                GuidanceWindow.SetLandingSite(craft, TestSupport.Param("lat", 0.0), TestSupport.Param("lon", 0.0));
                Guided(t, driver, craft, state => Execute(craft, state), landing: true);
                return;
            }

            PlannerSession.Reset();
            PlannerSession.SetSource(craft);
            if (!t.Check("the planner reads the system", PlannerSession.Plan != null, PlannerSession.Failure))
                return;
            PlanSystem system = PlannerSession.System!;
            MissionPlan asked = PlannerFlight.Plan(system, TestSupport.Param("window", to[0].StartsWith("Luna", StringComparison.Ordinal) ? 30.0 : 700.0), PlannerSession.Plan!.Events[0], to.Select(x => Event(system, x)).ToArray());
            if (assist.Length > 0)
                asked = PlanEdit.SetAssist(system, asked, asked.Last, assist, out _, byAir);
            PlannerSession.Set(PlannerEntry.Fill(system, asked));
            if (asked.Events.FirstOrDefault(e => e.MeetsAir) is { } air && TestSupport.Param("measure", true) && system.Find(air.Body) is { EntryAlt: > 0.0 })
            {
                PlannerEntry.Measure(craft, air.Body);
                PlannerFlight.Wait(() => { PlannerEntry.Poll(); return !PlannerEntry.Running; }, 120.0);
                t.Check("the craft is measured", PlannerEntry.Status.StartsWith("MEASURED", StringComparison.Ordinal), $"{PlannerEntry.Status} {PlannerEntry.For(PlannerSession.Plan!)}");
            }
            if (!t.Check("the plan solves", PlannerFlight.Wait(() => { PlannerSession.Poll(); return PlannerSession.Solved && !PlannerSession.Refining; }, 180.0), PlannerSession.Solution?.Failure ?? "no answer"))
                return;
            PlanSolution plan = PlannerSession.Solution!;
            t.Info($"plan {plan.Dv:F0} m/s: {string.Join(", ", plan.Stops.Select(s => $"day {s.T:F1} {s.Dv:F0} m/s"))}");
            t.Info($"solved after {_wall.Elapsed.TotalSeconds:F0} s of real time, leaves from {PlannerSession.Plan!.Events[0].Parked}");
            foreach (var stop in plan.Stops.Where(s => s.WindowKm != null))
                t.Info($"window for the air {stop.WindowKm:F1} km");
            t.Info($"now day {PlannerFrame.Now:F2}, window from day {plan.Plan.Earliest:F2} for {plan.Plan.Window:F1} days, limits {string.Join(" | ", plan.Plan.Events.Select(e => $"{e.Body} {e.Limits}"))}");
            t.Info($"legs {string.Join(" | ", plan.Legs.Select(l => $"{l.Days:F1} days, {l.Turns} turns"))}, target at day 0 {system[plan.Plan.Events[^1].Body].Orbit.At(0.0).R}");
            if (TestSupport.Param("probe", false))
                foreach (bool refine in new[] { false, true })
                    foreach (double span in new[] { 5.0, 20.0, 30.0, 45.0, 60.0, 61.0, 90.0 })
                    {
                        MissionPlan p = plan.Plan with { Window = span };
                        PlanSolution q = refine ? PlanSolver.Solve(system, p, default, new PlanRefine { Islands = 2 }) : PlanSolver.Solve(system, p);
                        t.Info($"PROBE refine {refine} window {span:F0}: {q.Failure} holds {q.Holds} {string.Join(" / ", q.Stops.Select(x => $"{x.T - p.Earliest:F2} {x.Dv:F0}"))} {string.Join(",", q.Broken.Select(b => b.Quantity.Name))}");
                    }
            // The page has no burn for a plan that breaks one.
            if (!t.Check("the plan holds its limits and windows", plan.Holds, string.Join(", ", plan.Broken.Select(b => b.Quantity.Name))))
                return;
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

    // What the craft had in each of its tanks when it was measured for the air, kg. An even load would move the centre of mass.
    private readonly Dictionary<Mole, float> _propellant = [];

    // The game fills the tanks only.
    private static void Refill(Vehicle craft)
    {
        craft.RefillConsumables();
        foreach (Battery battery in craft.Parts.Batteries.Modules)
            battery.Refill(ref craft.Parts.Batteries.GetModuleAndAllMutableStatesForInitialization(battery).State);
    }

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
            if (PlannerBurns.Next is { } pass && (pass.AirPassOut.Length > 0.0 || pass.AirPassAp > 0.0))
            {
                if (!Guided(t, driver, craft, state => t.Check("SET AEROPASS is taken", PlannerBurns.SetAeroPass(craft, pass) && state.AeroPass, $"exit {state.AeroPassApKm:F0} km, V inf out {state.AeroPassOut.Length():F0} m/s")
                    && Engage(state), landing: false))
                    return false;
                PlannerBurns.Clear();
                continue;
            }
            if (PlannerBurns.Next is { Site: { } site })
            {
                GuidanceWindow.SetLandingSite(craft, site.Lat, site.Lon);
                VehicleAutopilotState land = VehicleAutopilotState.For(craft);
                Complete = t.Check("SET LANDING SITE is taken", Math.Abs(land.SiteLatDeg - site.Lat) < 1e-6 && Math.Abs(land.SiteLonDeg - site.Lon) < 1e-6, $"lat {land.SiteLatDeg:F3}, lon {land.SiteLonDeg:F3}");
                bool fromOrbit = craft.Orbit.IsBound() && craft.Orbit.Periapsis > craft.Parent.GetNearSurfaceRadius();
                if (Complete && TestSupport.Param("descend", false))
                    Complete = Guided(t, driver, craft, state => fromOrbit ? Execute(craft, state) : Engage(state), landing: true);
                return false;
            }
            if (PlannerBurns.Next is { } end && (end.Why.StartsWith("PLAN COMPLETE", StringComparison.Ordinal) || end.Why.StartsWith("AT ", StringComparison.Ordinal)))
            {
                Complete = true;
                return false;
            }
            if (coast >= TestSupport.Param("coasts", 60) && !t.Check($"burn {number}: there is one in time", false, $"{coast} coasts"))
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

        // The page shows the burn that was made and no other, also when there is no time left to make it.
        void Shown(string when)
        {
            PlannerBurns.Guard();
            PlannerBurns.Poll(craft);
            double off = PlannerBurns.Next is { Ready: true } shown && made != null ? shown.T * PlannerFrame.DayS - made.Time.Seconds() : double.NaN;
            t.Check($"burn {number}: the page shows the burn made, {when}", PlannerBurns.Created(craft) && Math.Abs(off) < 1.0, $"{off:F1} s off, created {PlannerBurns.Created(craft)}");
        }
        Shown("just after");
        // Deleted, the search goes on, and the burn is made again.
        if (made != null && number == 1)
        {
            computer.RemoveBurn(made);
            driver.Step(0.05, 2);
            t.Check("a deleted burn leaves the page", !PlannerBurns.Created(craft));
            PlannerBurns.Clear();
            PlannerFlight.Wait(() => { PlannerBurns.Poll(craft); return PlannerBurns.Next != null; }, 60.0);
            if (!t.Check("the page offers it again", PlannerBurns.Next is { Ready: true } same && Math.Abs(same.T - burn.T) < 1e-3, $"{(PlannerBurns.Next?.T - burn.T) * PlannerFrame.DayS:F0} s off"))
                return false;
            PlannerBurns.Create(craft);
            driver.Step(0.05);
            if (!t.Check("it is made again", computer.BurnPlan.TryGetBurn(0, out made) && made is not null))
                return false;
        }

        double mass = craft.TotalMass, seconds = Duration(craft, burn.Dv), lead = 0.5 * seconds + TestSupport.Param("turn", 900.0);
        // A coast is a conic in the game too, so long steps lose nothing. The time of the game is rounded, so the last hundredth stays.
        // Only on rails, though: a flight computer that holds an attitude keeps the craft in full physics, which steps through days of coast at a fixed rate.
        FlightComputerAttitudeMode held = computer.AttitudeMode;
        computer.AttitudeMode = FlightComputerAttitudeMode.Manual;
        driver.Step(0.05, 40);
        int steps = 0;
        double due = made?.Time.Seconds() ?? burn.T * PlannerFrame.DayS, began = _wall.Elapsed.TotalSeconds;
        for (; due - driver.Elapsed.Seconds() - lead is var left && left > 0.01; steps++)
        {
            double dt = Math.Min(left, Math.Clamp(left / 3.0, 20.0, 21600.0)), before = _wall.Elapsed.TotalSeconds;
            driver.Step(dt);
            if (_wall.Elapsed.TotalSeconds - before is var took && (steps < 3 || took > 0.3))
                t.Info($"  step of {dt:F0} s took {took:F2} s, on rails {craft.Situation.IsOnRails()}, {left:F0} s left, mode {computer.AttitudeMode} {computer.BurnMode}, alt {(craft.Orbit.Periapsis - craft.Parent.MeanRadius) / 1000.0:F1}-{(craft.Orbit.Apoapsis - craft.Parent.MeanRadius) / 1000.0:F1} km");
            if (_wall.Elapsed.TotalSeconds - began > 60.0 && !t.Check($"burn {number}: the coast to it is quick enough", false))
                return false;
        }
        computer.AttitudeMode = held;
        t.Info($"burn {number}: {steps} steps to it");
        t.Info($"burn {number}: starts after {_wall.Elapsed.TotalSeconds:F0} s of real time, {seconds:F0} s long");
        // Months of coast empty the batteries of a craft without solar panels.
        Refill(craft);
        driver.Step(0.05);
        // The button of the page from here on, with an engine on as its hint asks for.
        for (int stage = 0; stage < 6 && !StagingHelpers.HasActiveEngineWithPropellant(craft); stage++)
        {
            AutoStageFlightSupport.IgniteFirstStage(craft, driver);
            t.Info($"burn {number}: staged, {craft.TotalMass:F0} kg, engine {StagingHelpers.HasActiveEngineWithPropellant(craft)}");
        }
        string noFly = BurnModeInput.FlyNextRefusal(craft);
        if (!t.Check($"burn {number}: FLY BURN is offered", noFly.Length == 0, noFly))
            return false;
        BurnModeInput.FlyWithAuto(craft);
        driver.Step(0.05, 2);
        double ignition = computer.Burn?.IgnitionTime.Seconds() ?? due, look = driver.Elapsed.Seconds();
        while (ignition - driver.Elapsed.Seconds() - 5.0 is var wait && wait > 0.05)
        {
            if (driver.Elapsed.Seconds() >= look)
            {
                look += 60.0;
                t.Info($"burn {number}: {wait + 5.0:F0} s to go, {Off(craft, burn):F1} deg off, {computer.BurnMode}, {computer.AttitudeMode} {computer.AttitudeTrackTarget}, commands on the way {InputEvents.HeldFor(craft).Count}, delay {CommandDelay.SecondsFor(craft, Universe.Rules):F0} s, on rails {craft.Situation.IsOnRails()}");
            }
            driver.Step(Math.Min(wait, 0.1));
        }
        t.Info($"burn {number}: ignition in {ignition - driver.Elapsed.Seconds():F1} s, active engine {StagingHelpers.HasActiveEngineWithPropellant(craft)}, mode {computer.BurnMode}, mass {craft.TotalMass:F0} kg");
        Shown("at ignition");
        string pointing = $"{Off(craft, burn):F1} deg off, frame {computer.ActiveControlFrame}, attitude {computer.AttitudeMode} {computer.AttitudeTrackTarget}, rates {craft.BodyRates.Length() * 57.3:F2} deg/s, {computer.Burn?.DeltaVToGoCci.Length() ?? double.NaN:F2} m/s to go";
        // The turn of a big craft is worth a good part of a small trim, so what is left to make turns with it. The next answer of the page tells whether the trim did its work.
        if (burn.Dv < 5.0)
            t.Info($"burn {number}: at ignition {pointing}");
        else if (!t.Check($"burn {number}: the thrust points along the burn", Off(craft, burn) < (burn.Dv > 50.0 ? 5.0 : 30.0), pointing))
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
        Refill(craft);
        driver.Step(0.05);
        t.Check($"burn {number}: a flown burn leaves the page", !PlannerBurns.Created(craft));
        PlannerBurns.Clear();
        // What the planner makes of the orbit that the burn left.
        PlannerFlight.Wait(() => { PlannerBurns.Poll(craft); return PlannerBurns.Next != null; }, 60.0);
        t.Info($"after burn {number}: about {craft.Parent.Id}, periapsis {(craft.Orbit.Periapsis - craft.Parent.MeanRadius) / 1000.0:F0} km, e {craft.Orbit.Eccentricity:F4}, then {PlannerBurns.Next?.Kind} {PlannerBurns.Next?.Dv:F1} m/s {PlannerBurns.Next?.Why}, periapsis at the target {PlannerBurns.Next?.PeRadius:F0} km, miss {PlannerBurns.Next?.MissBefore:F0} km");
        return true;
    }

    // ORBITAL ENTRY of LAND, as its button asks for it. The next step takes the craft.
    private static bool Engage(VehicleAutopilotState state)
    {
        state.OrbitalEntry.StopPending = false;
        state.OrbitalEntry.EngagePending = true;
        return true;
    }

    // EXECUTE of LAND, from orbit.
    private static bool Execute(Vehicle craft, VehicleAutopilotState state)
    {
        state.Engage = state.AutoStage = state.UseSixDofLanding = true;
        FieldInfo ambient = AccessTools.Field(typeof(GuidanceWindow), "_s");
        object? previous = ambient.GetValue(null);
        ambient.SetValue(null, state);
        AccessTools.Method(typeof(GuidanceWindow), "ExecuteLanding").Invoke(null, [craft]);
        ambient.SetValue(null, previous);
        return true;
    }

    /// <summary>Flies the craft with guidance: through the air and out again, or to the ground.</summary>
    private bool Guided(TestContext t, SimDriver driver, Vehicle craft, Func<VehicleAutopilotState, bool> engage, bool landing)
    {
        IParentBody body = craft.Parent;
        double top = body.GetPhysicalAtmosphere() is { Height: > 0.0 } over ? over.Height : 0.0;
        Refill(craft);
        if (top > 0.0)
        {
            // Into the air as the craft was measured, and not with the full tanks of the burns.
            foreach ((Mole mole, float kg) in _propellant)
                craft.Parts.Moles.GetModuleAndAllMutableStatesForInitialization(mole).State.Mass = kg;
            craft.Parts.RecomputeTotalFillFraction();
            craft.UpdateAfterPartTreeModification();
        }
        driver.Step(0.05);
        t.Info($"guidance takes the craft with {craft.TotalMass:F0} kg");
        double Height() => craft.Orbit.StateVectors.PositionCci.Length() - body.MeanRadius;
        bool bound = craft.Orbit.IsBound() && craft.Orbit.Periapsis - body.MeanRadius > top;
        FlightComputer computer = craft.FlightComputer;
        if (!bound)
        {
            // To where the turn to the attitude of the entry still has time, on rails. The batteries last for the pass, not for days before it.
            computer.AttitudeMode = FlightComputerAttitudeMode.Manual;
            driver.Step(0.05, 40);
            double turn = TestSupport.Param("turn", 900.0);
            for (int i = 0; i < 2000 && (Height() - top) / craft.Orbit.StateVectors.VelocityCci.Length() - turn is var left && left > 1.0; i++)
                driver.Step(Math.Min(0.5 * left, 3600.0));
            foreach (Battery battery in craft.Parts.Batteries.Modules)
                battery.Refill(ref craft.Parts.Batteries.GetModuleAndAllMutableStatesForInitialization(battery).State);
            driver.Step(0.05);
        }
        Harmony harmony = new("com.maxi.afc.harnesstests.planner.flight");
        bool activeBefore = GuidanceWindow.ModActive, enabledBefore = SharedVehicleHooks.GuidanceEnabled, railsBefore = PhysicsBubble._forceOffRails, debugBefore = DebugConfig.Guidance;
        VehicleAutopilotState state = VehicleAutopilotState.For(craft);
        try
        {
            VehicleCommandSink.ApplyPatches(harmony);
            GuidanceFeature.ApplyDriverPatches(harmony);
            harmony.Patch(AccessTools.Method(typeof(GuidanceLog), nameof(GuidanceLog.Info)), prefix: new HarmonyMethod(typeof(PlannerFlightTest), nameof(QueueGuidanceLine)));
            harmony.Patch(AccessTools.Method(typeof(GuidanceLog), "Debug"), prefix: new HarmonyMethod(typeof(PlannerFlightTest), nameof(QueueGuidanceLine)));
            DebugConfig.Guidance = landing || debugBefore;
            GuidanceLines.Clear();
            SharedVehicleHooks.GuidanceEnabled = true;
            GuidanceWindow.SetModActive(true);
            PhysicsBubble._forceOffRails = true;
            if (!engage(state))
                return false;
            t.Info($"guidance is asked for {Height() / 1000.0:F0} km up at {craft.Orbit.StateVectors.VelocityCci.Length():F0} m/s, the air is {top / 1000.0:F0} km high");
            double pace = Math.Max(TestSupport.Param("pace", 2.0), 0.05), step = TestSupport.Param("gdt", 0.02), most = TestSupport.Param("guided", landing ? 20000.0 : 7200.0), sim = 0.0, next = 0.0, lowest = double.MaxValue;
            bool began = false;
            // Guidance forgets them at the end of the pass.
            double3 outAsked = state.AeroPassOut;
            double apAsked = state.AeroPassApKm;
            double worst = 0.0;
            var clock = Stopwatch.StartNew();
            string status = "";
            while (sim < most)
            {
                try
                {
                    driver.Step(step);
                }
                catch (NullReferenceException)
                {
                    // The effect of an impact has no renderer here.
                    t.Check("the craft does not hit the ground", false, $"after {sim:F0} s");
                    return false;
                }
                sim += step;
                if (sim / pace - clock.Elapsed.TotalSeconds is var ahead && ahead > 0.002)
                    Thread.Sleep(TimeSpan.FromSeconds(ahead));
                while (GuidanceLines.TryDequeue(out string? line))
                    t.Info($"  t {sim,7:F1}  | {line}");
                if (craft.IsDisposed)
                    return t.Check("the craft holds together", false, $"after {sim:F0} s");
                lowest = Math.Min(lowest, Height());
                if (state.OrbitalEntry.SpeedMs > 0.0 && state.OrbitalEntry.DragMs2 > 0.5)
                    worst = Math.Max(worst, Math.Abs(state.OrbitalEntry.AlphaFlownDeg - state.OrbitalEntry.AlphaDeg));
                bool flies = state.OrbitalEntry.Phase != GuidanceWindow.OrbitalEntryPhase.Idle;
                began |= flies;
                if (sim >= next)
                {
                    next += 30.0;
                    t.Info($"  t {sim,7:F1}  {Height() / 1000.0,8:F1} km  {craft.Orbit.StateVectors.VelocityCci.Length(),7:F0} m/s  bank {state.OrbitalEntry.Fast?.BankDeg ?? double.NaN:F0} deg, flown {state.OrbitalEntry.BankFlownDeg:F0}, AoA {state.OrbitalEntry.AlphaFlownDeg:F0} of {state.OrbitalEntry.AlphaDeg:F0} deg, drag {state.OrbitalEntry.DragMs2:F1} m/s2  {state.OrbitalEntry.Phase} {(landing ? state.LandingStatus : "")}");
                }
                if (landing && craft.Situation.HasAnyContact())
                {
                    double3 r = craft.Orbit.StateVectors.PositionCci, v = craft.Orbit.StateVectors.VelocityCci - double3.Cross(body.GetAngularVelocityCci(), r);
                    return t.Check("the craft lands", v.Length() < 5.0, $"{v.Length():F1} m/s at contact, after {sim:F0} s");
                }
                if (landing)
                    continue;
                status = state.OrbitalEntry.Status;
                if (!began && !state.OrbitalEntry.EngagePending || began && !flies)
                    break;
            }
            t.Check("the craft holds its attitude in the air", worst < 15.0, $"{worst:F0} deg of angle of attack off at most");
            double energy = 0.5 * craft.Orbit.StateVectors.VelocityCci.LengthSquared() - body.Mu / craft.Orbit.StateVectors.PositionCci.Length();
            double far = energy > 0.0 ? Math.Sqrt(2.0 * energy) : 0.0, ap = craft.Orbit.IsBound() ? (craft.Orbit.Apoapsis - body.MeanRadius) / 1000.0 : double.PositiveInfinity;
            if (outAsked.Length() > 0.0)
                t.Check("AEROPASS leaves at the speed asked for", Math.Abs(far - outAsked.Length()) < 0.05 * outAsked.Length() + 50.0, $"{far:F0} m/s, {outAsked.Length():F0} asked");
            else
                t.Check("AEROPASS leaves the apoapsis asked for", Math.Abs(ap - apAsked) < 0.25 * (apAsked + body.MeanRadius / 1000.0), $"{ap:F0} km, {apAsked:F0} asked");
            return t.Check("AEROPASS comes out on the way asked for", began && status.StartsWith("AEROPASS DONE", StringComparison.Ordinal) && !status.Contains("NOT CAPTURED") && !status.Contains("TOO SLOW"),
                $"{status} Lowest {lowest / 1000.0:F1} km, {sim:F0} s, {state.FailedSteps} failed steps, e {craft.Orbit.Eccentricity:F3}, apoapsis {(craft.Orbit.IsBound() ? (craft.Orbit.Apoapsis - body.MeanRadius) / 1000.0 : double.NaN):F0} km");
        }
        finally
        {
            harmony.UnpatchAll(harmony.Id);
            GuidanceFeature.DisableDriver();
            SharedVehicleHooks.GuidanceEnabled = enabledBefore;
            GuidanceWindow.SetModActive(activeBefore);
            DebugConfig.Guidance = debugBefore;
            PhysicsBubble._forceOffRails = railsBefore;
            VehicleAutopilotState.Remove(craft);
            computer.AttitudeMode = FlightComputerAttitudeMode.Manual;
        }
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

    public static MissionPlan Plan(PlanSystem system, double window, PlanEvent start, params (string Body, GoalChoice Goal)[] to) => Plan(system, window, start, to.Select(e => PlanEdit.Make(system[e.Body], e.Goal)).ToArray());

    public static MissionPlan Plan(PlanSystem system, double window, PlanEvent start, PlanEvent[] to) => PlanEdit.Fix(system, new MissionPlan { Events = to.Prepend(start).ToArray(), Earliest = PlannerFrame.Now, Window = window });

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
