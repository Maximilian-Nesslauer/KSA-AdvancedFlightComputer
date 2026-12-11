using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.Ui;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

internal static class CommsPlanSupport
{
    // CREATE 2 PASSES of the ORBIT tools: a MultiPass execution whose first pass the player flies.
    internal static MultiPassExecution? CreatePasses(TestContext t, Vehicle probe, IParentBody home, SimDriver driver, string label)
    {
        var intent = new ApseIntent
        {
            IsSetApoapsis = true,
            TargetRadiusMeters = probe.Orbit.Apoapsis + 40_000.0,
            ParentId = home.Id,
        };
        MultiPassController.StartWith(probe, intent, 2, SplitMode.EqualDv);
        driver.Step(0.02, 3);
        if (!MultiPassRegistry.TryGet(probe.Id, out MultiPassExecution? exec) || exec.CurrentBurn == null
            || !probe.FlightComputer.BurnPlan.TryGetBurn(exec.CurrentBurn))
        {
            t.Fail(label, "CREATE 2 PASSES did not add its first pass");
            return null;
        }
        return exec;
    }

    // The power switch the game reads for a probe core outside every habitat zone (Vehicle.FindProbeConsumer).
    internal static List<(PowerConsumer Consumer, PowerSwitchMode Mode)> SwitchOffProbeCores(Vehicle vehicle)
    {
        var off = new List<(PowerConsumer, PowerSwitchMode)>();
        foreach (Control control in vehicle.Parts.Modules.Get<Control>())
        {
            foreach (PowerConsumer consumer in control.Parent.Modules.Get<PowerConsumer>())
            {
                if (!consumer.PowerSwitch)
                    continue;
                off.Add((consumer, consumer.Mode));
                consumer.Mode = PowerSwitchMode.Off;
                break;
            }
        }
        return off;
    }

    internal static void End(Vehicle probe)
    {
        MultiPassRegistry.Remove(probe.Id);
        CommsTestSupport.ClearBurns(probe);
    }
}

// Planning works below full control as stock planning does: CREATE adds the burn, which is not uploaded and which AFC does not fly. With full control again the burn uploads and an explicit execute flies it.
public sealed class CommsPlanBelowFullTest : AfcTest
{
    public override string Name => "afc-comms-plan-below-full";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        foreach (bool noPower in new[] { false, true })
        {
            string label = noPower ? "None" : "AttitudeOnly";
            using CommsScope comms = CommsScope.RequireSignal();
            SimDriver driver = t.Session.CreateDriver();
            Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsPlan" + label);
            if (probe == null)
                return;
            List<(PowerConsumer Consumer, PowerSwitchMode Mode)> switched = new();
            try
            {
                Program.ControlledVehicle = probe;
                FlightComputer fc = probe.FlightComputer;
                if (noPower)
                {
                    switched = CommsPlanSupport.SwitchOffProbeCores(probe);
                    driver.Step(0.02, 3);
                    if (!t.Check("the probe has no control without probe core power", probe.Authority == ControlAuthority.None,
                            $"{probe.Authority}, {switched.Count} core(s) off"))
                        continue;
                }
                else if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
                    continue;

                MultiPassExecution? exec = CommsPlanSupport.CreatePasses(t, probe, home, driver, label);
                if (exec == null)
                    continue;
                Burn pass = exec.CurrentBurn!;
                t.Check($"CREATE at {label} adds a burn that is not uploaded", CommsGate.WaitsForUpload(pass));
                t.Check($"the burn created at {label} is no program burn", !CommsGate.IsProgramBurn(probe, pass));
                t.Check($"FLY is refused at {label}", BurnModeInput.FlyNextRefusal(probe).Length > 0, BurnModeInput.FlyNextRefusal(probe));
                BurnModeInput.FlyWithAuto(probe);
                driver.Step(0.02, 3);
                t.Check($"AFC does not fly the burn created at {label}", fc.BurnMode == FlightComputerBurnMode.Manual && !CommsGate.ProgramHolds(probe),
                    fc.BurnMode.ToString());

                // Full control again: stock uploads the burn (Vehicle.MarkBurnsUploaded), and the execute the player presses flies it.
                foreach ((PowerConsumer consumer, PowerSwitchMode mode) in switched)
                    consumer.Mode = mode;
                switched.Clear();
                comms.LinkUp();
                bool full = CommsScope.StepUntil(driver, probe, ControlAuthority.Full);
                if (!t.Check($"full control returns after {label}", full, probe.Authority.ToString()))
                    continue;
                t.Check($"the burn created at {label} uploads at the next contact", pass.Uploaded);
                t.Check($"FLY is offered again after {label}", BurnModeInput.FlyNextRefusal(probe).Length == 0, BurnModeInput.FlyNextRefusal(probe));
                BurnModeInput.FlyWithAuto(probe);
                driver.Step(0.02, 3);
                t.Check($"the execute flies the burn created at {label}", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
            }
            finally
            {
                foreach ((PowerConsumer consumer, PowerSwitchMode mode) in switched)
                    consumer.Mode = mode;
                Program.ControlledVehicle = controlled;
                CommsPlanSupport.End(probe);
                VehicleSpawner.Despawn(probe);
            }
        }
    }
}

// The next MultiPass pass, planned after an earlier pass flew, is a step of an armed program: planned without signal it is not uploaded, yet the execution selects Auto for it and the stock signal hold leaves it alone.
public sealed class CommsMultiPassNextPassTest : AfcTest
{
    public override string Name => "afc-comms-multipass-next-pass";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        bool multiPassBefore = SharedVehicleHooks.MultiPassEnabled;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsNextPass");
        if (probe == null)
            return;
        try
        {
            SharedVehicleHooks.MultiPassEnabled = true;
            if (FlyFirstPassThenLoseLink(t, probe, home, driver, comms) is MultiPassExecution exec)
                CheckNextPass(t, probe, driver, exec);
        }
        finally
        {
            SharedVehicleHooks.MultiPassEnabled = multiPassBefore;
            CommsPlanSupport.End(probe);
            VehicleSpawner.Despawn(probe);
        }
    }

    // CREATE at full control, then the end of the first pass after the link is lost. The first pass is not flown here: its completion is reported as stock reports it (FlightComputer.RaisePendingAlerts through SharedVehicleHooks.OnStockBurnEnded).
    internal static MultiPassExecution? FlyFirstPassThenLoseLink(TestContext t, Vehicle probe, IParentBody home, SimDriver driver, CommsScope comms)
    {
        MultiPassExecution? exec = CommsPlanSupport.CreatePasses(t, probe, home, driver, "first pass");
        if (exec == null)
            return null;
        t.Check("the first pass created at full control is uploaded", exec.CurrentBurn!.Uploaded);
        if (!CommsTestSupport.LoseLink(t, driver, comms, probe, ControlAuthority.AttitudeOnly))
            return null;
        PassCompletionPatch.OnStockBurnEnded(probe, exec.CurrentBurn!, completed: true, keptByStock: false);
        driver.Step(0.02, 6);
        t.Info($"after the first pass: pass index {exec.PassIndex}, current burn {(exec.CurrentBurn == null ? "none" : $"t={exec.CurrentBurn.Time.Seconds():F1}s dv={exec.CurrentBurn.DeltaVVlf.Length():F2}m/s")}, burn mode {probe.FlightComputer.BurnMode}");
        if (!t.Check("the execution planned its second pass without signal", exec.PassIndex == 1 && exec.CurrentBurn != null
                && probe.FlightComputer.BurnPlan.TryGetBurn(exec.CurrentBurn), $"pass index {exec.PassIndex}"))
            return null;
        return exec;
    }

    internal static void CheckNextPass(TestContext t, Vehicle probe, SimDriver driver, MultiPassExecution exec)
    {
        Burn pass = exec.CurrentBurn!;
        FlightComputer fc = probe.FlightComputer;
        t.Check("the second pass is not uploaded", CommsGate.WaitsForUpload(pass));
        t.Check("the second pass is a program burn", CommsGate.IsProgramBurn(probe, pass));
        t.Check("the execution selects Auto for it without signal", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
        driver.Step(0.02, 5);
        t.Check("stock keeps Auto on the second pass", fc.BurnMode == FlightComputerBurnMode.Auto && CommsGate.ProgramHolds(probe),
            fc.BurnMode.ToString());
        t.Check("the authority stays Attitude only", probe.Authority == ControlAuthority.AttitudeOnly, probe.Authority.ToString());
    }
}

// Opt-in, because it loads the whole universe again: a MultiPass execution armed at full control keeps flying its second pass without signal after a save and load. The game keeps the upload state of the burn (BurnData.NotUploaded), and the execution identifies its pass by time and delta-V.
public sealed class CommsReloadTest : AfcTest
{
    public override string Name => "afc-comms-reload";

    public override bool OptIn => true;

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        bool multiPassBefore = SharedVehicleHooks.MultiPassEnabled;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsReload");
        if (probe == null)
            return;
        string id = probe.Id;
        try
        {
            SharedVehicleHooks.MultiPassEnabled = true;
            MultiPassExecution? exec = CommsMultiPassNextPassTest.FlyFirstPassThenLoseLink(t, probe, home, driver, comms);
            if (exec == null)
                return;
            double passTime = exec.CurrentBurn!.Time.Seconds();

            string xml = SaveRoundTrip.SerializeUniverse();
            t.Info($"before the save: pass uploaded={exec.CurrentBurn.Uploaded}, the save names NotUploaded {CountOf(xml, "<NotUploaded>")} time(s)");
            UniverseData data = SaveRoundTrip.ReadUniverse(xml);
            SaveRoundTrip.LoadUniverse(data);
            // The load replaced the rules with the saved ones and every vehicle with a new one; a real load also empties the burn table (SaveScopedState).
            TestSupport.RestoreRunRules();
            Universe.Rules.RequireSignal = true;
            comms.Reapply();
            CommsGate.Reset();
            CelestialSystem system = Universe.CurrentSystem ?? t.System;
            if (!system.All.TryGet(id, out Astronomical? found) || found is not Vehicle loaded)
            {
                t.Fail("reload", $"'{id}' is not in the loaded universe");
                return;
            }
            probe = loaded;
            // The load disposed the old vehicle, which drops its execution (SharedVehicleHooks.OnDisposed). MultiPassRegistry.Load gives it back from its file without its live burn, which the next tick finds by time and delta-V (MultiPassExecution.TryResolveCurrentBurn).
            exec.CurrentBurn = null;
            MultiPassRegistry.Add(exec);
            FlightComputer fc = probe.FlightComputer;
            Burn? pass = fc.BurnPlan.FindFirstExecutableBurn();
            t.Info($"after the load: authority {probe.Authority}, burn mode {fc.BurnMode}, first burn {(pass == null ? "none" : $"t={pass.Time.Seconds():F1}s uploaded={pass.Uploaded}")}");
            if (!t.Check("the second pass is in the loaded plan", pass != null && Math.Abs(pass.Time.Seconds() - passTime) < 0.05))
                return;
            // The save names NotUploaded (BurnPlan.SerializeSave) and BurnPlan.DeserializeSave reads it, yet the loaded pass comes back uploaded, so the game uploads every burn on a load. The execution does not depend on it.
            t.Info($"the loaded pass waits for upload: {CommsGate.WaitsForUpload(pass)}");
            t.Check("the loaded pass is a program burn through its execution", CommsGate.IsProgramBurn(probe, pass));
            driver = t.Session.CreateDriver();
            driver.Step(0.02, 3);
            // Vehicle.UpdateControl reads the signal of the frame before, which is NotTracked on the first frame after a load, so that frame has full control and Vehicle.MarkBurnsUploaded uploads every burn.
            t.Info($"after 3 frames: authority {probe.Authority}, signal {TestSupport.GetSignalStatus(probe)}, pass uploaded={pass!.Uploaded}, execution reattached={ReferenceEquals(exec.CurrentBurn, pass)}");
            if (fc.BurnMode != FlightComputerBurnMode.Auto)
                StockBurnMode.ProgramAuto(probe);
            driver.Step(0.02, 5);
            t.Check("the loaded pass flies in Auto without signal", fc.BurnMode == FlightComputerBurnMode.Auto
                && probe.Authority == ControlAuthority.AttitudeOnly && MultiPassRegistry.Has(id), $"{fc.BurnMode}, {probe.Authority}");
        }
        finally
        {
            SharedVehicleHooks.MultiPassEnabled = multiPassBefore;
            CommsPlanSupport.End(probe);
            VehicleSpawner.Despawn(probe);
        }
    }

    private static int CountOf(string text, string part)
    {
        int count = 0;
        for (int at = text.IndexOf(part, StringComparison.Ordinal); at >= 0; at = text.IndexOf(part, at + part.Length, StringComparison.Ordinal))
            count++;
        return count;
    }
}
