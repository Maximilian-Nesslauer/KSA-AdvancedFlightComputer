using System.Reflection;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.ManeuverTools;
using AdvancedFlightComputer.Features.RcsTranslation;
using AdvancedFlightComputer.Features.Ui;
using AdvancedFlightComputer.Features.Ui.Console.Pages;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using Brutal.Numerics;
using HarmonyLib;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// The signal forecast of the game (CommsForecast) for a probe in low orbit that the planet hides from its ground stations.
internal static class CommsForecastSupport
{
    // Below this a burn in the middle of the outage could start before the loss.
    private const double MinimumOutageS = 120.0;

    // The game spreads one forecast over many frames, and only frames that run it count here, so no simulation time passes.
    internal static bool RunForecast(Vehicle probe)
    {
        // A changed comms rule does not restart the forecast, but a frame without a craft drops it.
        CommsForecast.Update(Universe.CurrentSystem!, Universe.GetElapsedTime(), null);
        for (int i = 0; i < 20_000; i++)
        {
            CommsForecast.Update(Universe.CurrentSystem!, Universe.GetElapsedTime(), probe);
            if (CommsForecast.State == CommsForecastState.Ready)
                return true;
        }
        return false;
    }

    // The first outage that starts more than leadS from now, with the line of sight on.
    internal static (UniverseTime Loss, UniverseTime Regain)? FindOutage(Vehicle probe, double leadS)
    {
        UniverseTime from = Universe.GetElapsedTime() + leadS;
        while (CommsForecast.NextChange(CommsForecastChange.Lost, from) is CommsForecastEvent lost
            && CommsForecast.NextChange(CommsForecastChange.Regained, lost.Time) is CommsForecastEvent regained)
        {
            if ((regained.Time - lost.Time).Seconds() >= MinimumOutageS)
                return (lost.Time, regained.Time);
            from = regained.Time;
        }
        return null;
    }

    // The line of sight comes on only for the forecast, and the probe keeps its link between two calls.
    internal static bool Forecast(TestContext t, Vehicle probe)
    {
        Universe.Rules.Comms.LineOfSight = true;
        bool ready = RunForecast(probe);
        Universe.Rules.Comms.LineOfSight = false;
        return t.Check("the game has a signal forecast for the probe", ready, CommsForecast.State.ToString());
    }

    internal static Burn? AddBurn(Vehicle probe, SimDriver driver, UniverseTime time)
    {
        PatchedConic? patch = probe.FlightPlan.TryFindPatch(time);
        if (patch == null)
            return null;
        Burn burn = Burn.Create(patch.Orbit.GetPointAt(time), time.Seconds(), new double3(1, 0, 0), patch, probe);
        InputEvents.BurnUpdateBuffer.Add(new InputEvents.BurnUpdateData { Burn = burn, FlightComputer = probe.FlightComputer, AddBurn = true });
        driver.Step(0.02, 2);
        return probe.FlightComputer.BurnPlan.TryGetBurn(burn) ? burn : null;
    }
}

// The game stops the warp before a signal loss that covers a burn in Manual and advises Auto. An armed RCS burn holds Manual and flies without signal, and Auto would cancel it, so the game must leave that burn alone. A burn nobody armed keeps the stock stop.
public sealed class CommsWarpStopRcsTest : AfcTest
{
    public override string Name => "afc-comms-warp-stop-rcs";

    private static readonly AccessTools.FieldRef<UniverseTime> HandledLoss =
        AccessTools.StaticFieldRefAccess<UniverseTime>(AccessTools.Field(typeof(CommsWarpStop), "_handledLoss"));

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        double speed = Universe.GetSimulationSpeed();
        UniverseTime handled = HandledLoss();
        using CommsLinkScope comms = TestSupport.UseCommsLink();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsWarpStop");
        if (probe == null)
            return;
        try
        {
            Program.ControlledVehicle = probe;
            driver.Step(0.02, 2);
            if (!CommsForecastSupport.Forecast(t, probe))
                return;
            (UniverseTime Loss, UniverseTime Regain)? found = CommsForecastSupport.FindOutage(probe, 900.0);
            if (!t.Check("the planet hides the probe later", found.HasValue))
                return;
            (UniverseTime loss, UniverseTime regain) = found!.Value;
            Burn? burn = CommsForecastSupport.AddBurn(probe, driver, loss + (regain - loss).Seconds() / 2.0);
            if (!t.Check("the burn lies in the outage", burn != null))
                return;
            RcsExecution? exec = RcsFlightSupport.ArmAndEngage(probe, burn!, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Auto, RcsAllocator.Groups);
            if (!t.Check("the RCS burn is armed", exec != null))
                return;
            driver.Step(0.02, 3);

            t.Check("the game leaves the armed RCS burn alone", !StockStops(t, probe, loss));
            t.Check("the RCS burn stays armed", RcsExecutor.IsActive(probe));

            RcsExecutor.RequestCancel(exec!, "test");
            driver.Step(0.02, 3);
            t.Check("the RCS burn is cancelled", !RcsExecutor.IsActive(probe));
            t.Check("the game still stops the warp for a burn nobody armed", StockStops(t, probe, loss));
        }
        finally
        {
            Universe.SetSimulationSpeed(speed, alert: false);
            HandledLoss() = handled;
            Program.ControlledVehicle = controlled;
            CommsTestSupport.ClearBurns(probe);
            VehicleControlOwnership.ReleaseAll(probe);
            VehicleSpawner.Despawn(probe);
        }
    }

    // Asks the game 100 s before the loss under warp. It keeps the loss it warned about.
    private static bool StockStops(TestContext t, Vehicle probe, UniverseTime loss)
    {
        if (!CommsForecastSupport.Forecast(t, probe))
            return false;
        HandledLoss() = UniverseTime.MinValue;
        double speed = Universe.GetSimulationSpeed();
        Universe.SetSimulationSpeed(10.0, alert: false);
        CommsWarpStop.Update(probe, loss - 100.0);
        Universe.SetSimulationSpeed(speed, alert: false);
        t.Info($"loss {loss.Seconds():F0} s, handled {HandledLoss().Seconds():F0} s, burn mode {probe.FlightComputer.BurnMode}");
        return HandledLoss() != UniverseTime.MinValue;
    }
}

// FLY BURN names the time left when the forecast of the game has no signal at the ignition, because the press is refused after the loss. The TRANSFER page names a destination the antennas do not reach.
public sealed class CommsForecastLinesTest : AfcTest
{
    public override string Name => "afc-comms-forecast-lines";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        using CommsLinkScope comms = TestSupport.UseCommsLink();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsForecastLines");
        if (probe == null)
            return;
        Vehicle? other = null;
        try
        {
            Program.ControlledVehicle = probe;
            driver.Step(0.02, 2);
            if (!CommsForecastSupport.Forecast(t, probe))
                return;
            (UniverseTime Loss, UniverseTime Regain)? found = CommsForecastSupport.FindOutage(probe, 900.0);
            if (!t.Check("the planet hides the probe later", found.HasValue))
                return;
            (UniverseTime loss, UniverseTime regain) = found!.Value;

            Burn? hidden = CommsForecastSupport.AddBurn(probe, driver, loss + (regain - loss).Seconds() / 2.0);
            if (!t.Check("the burn lies in the outage", hidden != null) || !CommsForecastSupport.Forecast(t, probe))
                return;
            double toLoss = (loss - Universe.GetElapsedTime()).Seconds();
            double? left = BurnModeInput.SecondsToFlyBeforeLoss(probe, hidden!);
            t.Check("the time left ends at the loss before the burn", left is double s && Math.Abs(s - toLoss) < 5.0, $"{left:F1} s, loss in {toLoss:F1} s");
            string answer = PageKit.FlyNextNode(probe, "").AnswerStatus;
            t.Check("the FLY footer says so", answer.StartsWith("NO SIGNAL AT IGNITION: FLY WITHIN", StringComparison.Ordinal), answer);
            t.Check("FLY stays enabled", PageKit.FlyNextNode(probe, "").Enabled, PageKit.FlyNextNode(probe, "").Refusal);

            var plan = new OrbitToolsPanel.Plan { State = OrbitToolsPanel.CommitState.NodeCreated };
            FieldInfo made = typeof(OrbitToolsPanel).GetField("_ourBurn", BindingFlags.NonPublic | BindingFlags.Static)!;
            object? madeBefore = made.GetValue(null);
            made.SetValue(null, hidden);
            answer = OrbitToolsPanel.BuildCommit("", probe, in plan, "").WithFuelFact("FUEL SHORT").AnswerStatus;
            made.SetValue(null, madeBefore);
            t.Check("MANEUVER keeps the line over a fuel warning", answer.StartsWith("NO SIGNAL AT IGNITION: FLY WITHIN", StringComparison.Ordinal), answer);

            other = CommsProbe.Spawn(t, home, "AfcCommsForecastOther", 600_000);
            driver.Step(0.02, 5);
            Burn? foreign = CommsForecastSupport.AddBurn(other, driver, loss + (regain - loss).Seconds() / 2.0);
            t.Check("a craft that is not controlled gets no line", foreign != null && BurnModeInput.SecondsToFlyBeforeLoss(other, foreign) == null);

            CommsTestSupport.ClearBurns(probe);
            Burn? seen = CommsForecastSupport.AddBurn(probe, driver, regain + 60.0);
            if (!t.Check("the burn lies after the outage", seen != null) || !CommsForecastSupport.Forecast(t, probe))
                return;
            t.Check("a burn with signal gets no line", BurnModeInput.SecondsToFlyBeforeLoss(probe, seen!) == null);

            Celestial? moon = null;
            foreach (IOrbiter child in ((Celestial)home).Children)
                moon ??= child as Celestial;
            if (moon == null)
            {
                t.Skip("the home body has no moon");
                return;
            }
            comms.Down();
            string line = TransferPage.DestinationSignal(probe, moon);
            t.Check("a moon out of range is named", line.StartsWith($"NO DIRECT SIGNAL AT {moon.Id}: OUT OF RANGE, NEEDS ", StringComparison.Ordinal), line);
            comms.Up(1e4f);
            line = TransferPage.DestinationSignal(probe, moon);
            t.Check("a moon in range gets no line", line.Length == 0, line);
        }
        finally
        {
            Program.ControlledVehicle = controlled;
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
            if (other != null)
            {
                CommsTestSupport.ClearBurns(other);
                VehicleSpawner.Despawn(other);
            }
        }
    }
}
