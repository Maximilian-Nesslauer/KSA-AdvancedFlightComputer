using AdvancedFlightComputer.Core;
using System.Reflection;
using AdvancedFlightComputer.Features.MultiPass;
using AdvancedFlightComputer.Features.RcsTranslation;
using AdvancedFlightComputer.Features.Ui;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

internal static class CommsPlanSupport
{
    // CREATE 2 PASSES of the ORBIT tools: a MultiPass execution whose first pass the player flies.
    internal static void StartPasses(Vehicle probe, IParentBody home)
    {
        var intent = new ApseIntent
        {
            IsSetApoapsis = true,
            TargetRadiusMeters = probe.Orbit.Apoapsis + 40_000.0,
            ParentId = home.Id,
        };
        MultiPassController.StartWith(probe, intent, 2, SplitMode.EqualDv);
    }

    internal static MultiPassExecution? CreatePasses(TestContext t, Vehicle probe, IParentBody home, SimDriver driver, string label)
    {
        StartPasses(probe, home);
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

// CREATE without signal is refused and leaves neither a burn nor an execution behind, because the game would drop the burn. After the next contact it works again.
// Without signal the first pass can be neither deleted nor cancelled before somebody flies it, and once it runs it can be cancelled.
public sealed class CommsPlanWithoutSignalTest : AfcTest
{
    public override string Name => "afc-comms-plan-without-signal";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsPlanNoSignal");
        if (probe == null)
            return;
        bool multiPassBefore = SharedVehicleHooks.MultiPassEnabled;
        try
        {
            SharedVehicleHooks.MultiPassEnabled = true;
            Program.ControlledVehicle = probe;
            FlightComputer fc = probe.FlightComputer;
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;

            CommsPlanSupport.StartPasses(probe, home);
            t.Check("CREATE without signal starts no execution", !MultiPassRegistry.Has(probe.Id));
            driver.Step(0.02, 3);
            t.Check("CREATE without signal plans no burn", fc.BurnPlan.BurnCount == 0, fc.BurnPlan.BurnCount.ToString());

            comms.LinkUp();
            if (!t.Check("full control returns", CommsScope.StepUntil(driver, probe, ControlAuthority.Full), probe.Authority.ToString()))
                return;
            MultiPassExecution? exec = CommsPlanSupport.CreatePasses(t, probe, home, driver, "CREATE after the contact");
            if (exec == null)
                return;
            t.Check("the first pass is a plan of the player, no program burn", !CommsGate.IsProgramBurn(probe, exec.CurrentBurn!));

            Burn pass = exec.CurrentBurn!;
            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            t.Check("deleting the first pass before it flies is refused without signal", BurnModeInput.DeleteRefusal(probe, pass).Length > 0);
            BurnModeInput.DeleteNode(probe, pass);
            t.Check("cancelling the passes before the first one flies is refused without signal", !MultiPassController.Cancel(probe));
            driver.Step(0.02, 3);
            t.Check("the execution and its first pass stay together", MultiPassRegistry.Has(probe.Id) && fc.BurnPlan.TryGetBurn(pass));

            comms.LinkUp();
            if (!t.Check("full control returns again", CommsScope.StepUntil(driver, probe, ControlAuthority.Full), probe.Authority.ToString()))
                return;
            BurnModeInput.FlyWithAuto(probe);
            driver.Step(0.02, 3);
            t.Check("the execute flies it", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());

            if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
                return;
            t.Check("deleting the running first pass is offered without signal", BurnModeInput.DeleteRefusal(probe, pass).Length == 0,
                BurnModeInput.DeleteRefusal(probe, pass));
            t.Check("the running first pass is cancelled without signal", MultiPassController.Cancel(probe) && !MultiPassRegistry.Has(probe.Id));
            driver.Step(0.02, 2);
            t.Check("the cancelled first pass leaves the plan", !fc.BurnPlan.TryGetBurn(pass));
        }
        finally
        {
            SharedVehicleHooks.MultiPassEnabled = multiPassBefore;
            Program.ControlledVehicle = controlled;
            CommsPlanSupport.End(probe);
            VehicleSpawner.Despawn(probe);
        }
    }
}

// With Signal Delay on, FLY BURN reaches a far probe only after the burn it is meant for, and an RCS burn cannot start before its burn is on board.
public sealed class CommsSignalDelayTest : AfcTest
{
    public override string Name => "afc-comms-signal-delay";

    // About 0.7 s of light time, well inside the sphere of influence of the home body.
    private const double FarAltitudeM = 2.0e8;
    private const float FarRangeScale = 1e4f;
    private const double StepSec = 0.02;

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsDelay", FarAltitudeM, FarRangeScale);
        if (probe == null)
            return;
        try
        {
            Program.ControlledVehicle = probe;
            comms.SignalDelay(true);
            double delayS = CommandDelay.SecondsFor(probe, Universe.Rules);
            if (!t.Check("a command needs longer than a few steps", delayS > 10 * StepSec, $"{delayS:F3} s"))
                return;

            FlightComputer fc = probe.FlightComputer;
            Burn? burn = CommsTestSupport.QueuePlayerBurn(probe, driver);
            if (!t.Check("the planned burn is on its way", burn != null && fc.BurnPlan.TryGetBurn(burn) && CommsGate.WaitsForUpload(burn)))
                return;
            RcsExecution? early = RcsFlightSupport.ArmAndEngage(probe, burn!, RcsExecutionMode.Rcs, RcsAttitudeStrategy.Auto, RcsAllocator.Groups);
            t.Check("an RCS burn does not start before its burn is on board", early == null);

            t.Check("FLY BURN is offered", BurnModeInput.FlyRefusal(probe).Length == 0, BurnModeInput.FlyRefusal(probe));
            BurnModeInput.FlyWithAuto(probe);
            driver.Step(StepSec, 3);
            t.Check("FLY BURN waits for the signal delay", !RcsExecutor.IsActive(probe) && fc.BurnMode == FlightComputerBurnMode.Manual, fc.BurnMode.ToString());
            t.Check("a second press is refused while the first one is on its way", BurnModeInput.FlyRefusal(probe).Length > 0);

            int steps = 0;
            int most = (int)(3.0 * delayS / StepSec);
            while (!RcsExecutor.IsActive(probe) && steps++ < most)
                driver.Step(StepSec);
            t.Check("FLY BURN starts the RCS burn once it arrives, with the burn on board", RcsExecutor.IsActive(probe) && !CommsGate.WaitsForUpload(burn),
                $"{steps} steps of {StepSec} s, delay {delayS:F3} s");
        }
        finally
        {
            Program.ControlledVehicle = controlled;
            if (RcsExecRegistry.TryGet(probe.Id, out RcsExecution? exec) && exec.IsActive)
                RcsExecutor.RequestCancel(exec, "test end");
            driver.Step(StepSec, 2);
            RcsExecRegistry.Reset();
            RcsCommandChannel.Reset();
            VehicleControlOwnership.ReleaseAll(probe);
            CommsTestSupport.ClearBurns(probe);
            VehicleSpawner.Despawn(probe);
        }
    }
}

// A probe core without power has no control, but the game asks only for the signal when a burn is planned. So CREATE works and nothing flies the burn before the power is back.
public sealed class CommsPlanWithoutPowerTest : AfcTest
{
    public override string Name => "afc-comms-plan-without-power";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        Vehicle? controlled = Program.ControlledVehicle;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsPlanNoPower");
        if (probe == null)
            return;
        List<(PowerConsumer Consumer, PowerSwitchMode Mode)> switched = new();
        try
        {
            Program.ControlledVehicle = probe;
            FlightComputer fc = probe.FlightComputer;
            switched = CommsPlanSupport.SwitchOffProbeCores(probe);
            driver.Step(0.02, 3);
            if (!t.Check("the probe has no control without probe core power", probe.Authority == ControlAuthority.None,
                    $"{probe.Authority}, {switched.Count} core(s) off"))
                return;
            t.Check("the link stays", TestSupport.GetSignalStatus(probe) == SignalStatus.Connected, TestSupport.GetSignalStatus(probe).ToString());
            if (CommsPlanSupport.CreatePasses(t, probe, home, driver, "CREATE without power") == null)
                return;
            t.Check("FLY is refused", BurnModeInput.FlyNextRefusal(probe).Length > 0, BurnModeInput.FlyNextRefusal(probe));
            BurnModeInput.FlyWithAuto(probe);
            StockBurnMode.ProgramAuto(probe);
            driver.Step(0.02, 3);
            t.Check("nothing flies the burn", fc.BurnMode == FlightComputerBurnMode.Manual
                && !(RcsExecRegistry.TryGet(probe.Id, out RcsExecution? rcs) && rcs.IsActive), fc.BurnMode.ToString());

            foreach ((PowerConsumer consumer, PowerSwitchMode mode) in switched)
                consumer.Mode = mode;
            switched.Clear();
            if (!t.Check("full control returns", CommsScope.StepUntil(driver, probe, ControlAuthority.Full), probe.Authority.ToString()))
                return;
            BurnModeInput.FlyWithAuto(probe);
            driver.Step(0.02, 3);
            t.Check("the execute flies the burn", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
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

// The next MultiPass pass, planned after an earlier pass flew, is a step of an armed program: planned without signal it is on board at once, the execution selects Auto for it and the stock signal hold leaves it alone. Cancelling the execution without signal removes the pass.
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
            if (FlyFirstPassThenLoseLink(t, probe, home, driver, comms) is not MultiPassExecution exec)
                return;
            CheckNextPass(t, probe, driver, exec);
            Burn pass = exec.CurrentBurn!;
            t.Check("the pass can be deleted without signal", BurnModeInput.DeleteRefusal(probe, pass).Length == 0, BurnModeInput.DeleteRefusal(probe, pass));
            t.Check("the execution can be cancelled without signal", MultiPassController.Cancel(probe) && !MultiPassRegistry.Has(probe.Id));
            driver.Step(0.02, 2);
            t.Check("the cancelled pass leaves the plan", !probe.FlightComputer.BurnPlan.TryGetBurn(pass));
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
        t.Check("the first pass created at full control is on board", !CommsGate.WaitsForUpload(exec.CurrentBurn));
        if (!CommsTestSupport.LoseLink(t, driver, comms, probe))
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
        t.Check("the second pass is on board", !CommsGate.WaitsForUpload(pass));
        t.Check("the second pass is a program burn", CommsGate.IsProgramBurn(probe, pass));
        t.Check("the execution selects Auto for it without signal", fc.BurnMode == FlightComputerBurnMode.Auto, fc.BurnMode.ToString());
        driver.Step(0.02, 5);
        t.Check("stock keeps Auto on the second pass", fc.BurnMode == FlightComputerBurnMode.Auto && CommsGate.ProgramHolds(probe),
            fc.BurnMode.ToString());
        t.Check("the probe still has no signal", probe.Authority == ControlAuthority.NoSignal, probe.Authority.ToString());
    }
}

// Opt-in, because it loads the whole universe again: a MultiPass execution armed at full control keeps flying its second pass without signal after a save and load.
// The execution goes through the registry's own file (MultiPassRegistry.Save and Load on a scratch multipass.toml) and finds its pass by time and delta-V.
public sealed class CommsReloadTest : AfcTest
{
    public override string Name => "afc-comms-reload";

    public override bool OptIn => true;

    private const string SaveId = "afc-comms-reload";

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        FieldInfo saveIdField = StaticField(typeof(SaveLoadObserver), "<CurrentSaveId>k__BackingField");
        FieldInfo configPath = StaticField(typeof(MultiPassRegistry), "_configPath");
        FieldInfo modDir = StaticField(typeof(MultiPassRegistry), "_modDir");
        object? oldSaveId = saveIdField.GetValue(null);
        object? oldPath = configPath.GetValue(null);
        object? oldDir = modDir.GetValue(null);
        var oldEntries = new List<MultiPassExecution>(MultiPassRegistry.Snapshot.Values);
        string temp = Path.Combine(Path.GetTempPath(), "afc-comms-reload-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(temp);

        using RcsTestPatches.Scope patches = RcsTestPatches.Apply();
        bool multiPassBefore = SharedVehicleHooks.MultiPassEnabled;
        using CommsScope comms = CommsScope.RequireSignal();
        SimDriver driver = t.Session.CreateDriver();
        Vehicle? probe = null;
        try
        {
            // A saved game, so the execution has a save scope and its file entry is written.
            saveIdField.SetValue(null, SaveId);
            modDir.SetValue(null, temp);
            configPath.SetValue(null, Path.Combine(temp, "multipass.toml"));
            MultiPassRegistry.Reset();
            probe = CommsTestSupport.SpawnLinked(t, home, driver, comms, "AfcCommsReload");
            if (probe == null)
                return;
            string id = probe.Id;
            SharedVehicleHooks.MultiPassEnabled = true;
            MultiPassExecution? exec = CommsMultiPassNextPassTest.FlyFirstPassThenLoseLink(t, probe, home, driver, comms);
            if (exec == null)
                return;
            double passTime = exec.CurrentBurn!.Time.Seconds();

            MultiPassRegistry.Save();
            string toml = File.Exists(Path.Combine(temp, "multipass.toml")) ? File.ReadAllText(Path.Combine(temp, "multipass.toml")) : "";
            t.Check("the registry file holds the execution at its second pass", toml.Contains("pass_index = 1", StringComparison.Ordinal), toml.Length.ToString());

            UniverseData data = SaveRoundTrip.ReadUniverse(SaveRoundTrip.SerializeUniverse());
            BurnData? saved = data.CelestialSystems[0].Vehicles.Find(v => v.Id == id)?.FlightComputerData.BurnPlanData.Burns
                .Find(b => Math.Abs(((UniverseTime)b.Time).Seconds() - passTime) < 0.05);
            t.Check("the save keeps the pass as on board, with nothing in transit", saved is { UploadArrives: null, DeleteArrives: null, BeforeChange: null });

            SaveRoundTrip.LoadUniverse(data);
            // The load replaced the rules with the saved ones and every vehicle with a new one. The AFC load postfix (SaveScopedState, then MultiPassRegistry.Load) is not reached through Universe.DeserializeSave, so the test runs its two steps.
            TestSupport.RestoreRunRules();
            Universe.Rules.RequireSignal = true;
            comms.Reapply();
            CommsGate.Reset();
            MultiPassRegistry.Load();
            if (!MultiPassRegistry.TryGet(id, out MultiPassExecution? loadedExec))
            {
                t.Fail("reload", "MultiPassRegistry.Load did not give the execution back");
                return;
            }
            t.Check("the loaded execution is at its second pass without a live burn", loadedExec.PassIndex == 1 && loadedExec.CurrentBurn == null
                && !ReferenceEquals(loadedExec, exec));
            CelestialSystem system = Universe.CurrentSystem ?? t.System;
            if (!system.All.TryGet(id, out Astronomical? found) || found is not Vehicle loaded)
            {
                t.Fail("reload", $"'{id}' is not in the loaded universe");
                return;
            }
            probe = loaded;
            FlightComputer fc = probe.FlightComputer;
            Burn? pass = fc.BurnPlan.FindFirstExecutableBurn();
            if (!t.Check("the second pass is in the loaded plan", pass != null && Math.Abs(pass.Time.Seconds() - passTime) < 0.05))
                return;
            t.Info($"after the load: authority {probe.Authority}, burn mode {fc.BurnMode}, pass on board {!CommsGate.WaitsForUpload(pass)}");
            t.Check("the loaded execution owns the pass", CommsGate.IsProgramBurn(probe, pass));

            driver = t.Session.CreateDriver();
            driver.Step(0.02, 7);
            t.Check("the execution reattaches to the loaded pass", ReferenceEquals(loadedExec.CurrentBurn, pass));
            t.Check("the loaded pass flies in Auto without signal", fc.BurnMode == FlightComputerBurnMode.Auto
                && probe.Authority == ControlAuthority.NoSignal && CommsGate.ProgramHolds(probe), $"{fc.BurnMode}, {probe.Authority}");
        }
        finally
        {
            SharedVehicleHooks.MultiPassEnabled = multiPassBefore;
            if (probe != null)
            {
                CommsPlanSupport.End(probe);
                VehicleSpawner.Despawn(probe);
            }
            MultiPassRegistry.Reset();
            foreach (MultiPassExecution entry in oldEntries)
                MultiPassRegistry.Add(entry);
            saveIdField.SetValue(null, oldSaveId);
            configPath.SetValue(null, oldPath);
            modDir.SetValue(null, oldDir);
            try { Directory.Delete(temp, recursive: true); } catch (IOException) { } catch (UnauthorizedAccessException) { }
        }
    }

    private static FieldInfo StaticField(Type type, string name)
        => type.GetField(name, BindingFlags.Static | BindingFlags.NonPublic)
           ?? throw new MissingFieldException(type.FullName, name);
}
