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
                t.Check($"the FLY input does not arm the burn created at {label}", fc.BurnMode == FlightComputerBurnMode.Manual, fc.BurnMode.ToString());
                // The path an armed program takes, which skips the stock refusal of Vehicle.SetEnum: it must not take a plan made without full control.
                StockBurnMode.ProgramAuto(probe);
                driver.Step(0.02, 3);
                t.Check($"AFC does not fly the burn created at {label}", fc.BurnMode == FlightComputerBurnMode.Manual
                    && !(RcsExecRegistry.TryGet(probe.Id, out RcsExecution? rcs) && rcs.IsActive), fc.BurnMode.ToString());

                // Full control again: stock uploads the burn (Vehicle.MarkBurnsUploaded), and the execute the player presses flies it.
                foreach ((PowerConsumer consumer, PowerSwitchMode mode) in switched)
                    consumer.Mode = mode;
                switched.Clear();
                comms.LinkUp();
                bool full = CommsScope.StepUntil(driver, probe, ControlAuthority.Full);
                if (!t.Check($"full control returns after {label}", full, probe.Authority.ToString()))
                    continue;
                t.Check($"the burn created at {label} uploads at the next contact", pass.Uploaded);
                driver.Step(0.02, 3);
                t.Check($"the burn created at {label} waits in Manual for the execute", fc.BurnMode == FlightComputerBurnMode.Manual, fc.BurnMode.ToString());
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
            t.Check("the second pass waits for upload before the save", CommsGate.WaitsForUpload(exec.CurrentBurn));

            MultiPassRegistry.Save();
            string toml = File.Exists(Path.Combine(temp, "multipass.toml")) ? File.ReadAllText(Path.Combine(temp, "multipass.toml")) : "";
            t.Check("the registry file holds the execution at its second pass", toml.Contains("pass_index = 1", StringComparison.Ordinal), toml.Length.ToString());

            UniverseData data = SaveRoundTrip.ReadUniverse(SaveRoundTrip.SerializeUniverse());
            BurnData? saved = data.CelestialSystems[0].Vehicles.Find(v => v.Id == id)?.FlightComputerData.BurnPlanData.Burns
                .Find(b => Math.Abs(((UniverseTime)b.Time).Seconds() - passTime) < 0.05);
            t.Check("the save keeps the pass as not uploaded (BurnData.NotUploaded)", saved is { NotUploaded: true });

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
            // Vehicle.DeserializeSave ends with UpdatePerFrameData, whose Vehicle.UpdateControl reads the new vehicle's signal as NotTracked and so gives full control, and Vehicle.MarkBurnsUploaded then uploads every burn.
            t.Info($"after the load: authority {probe.Authority}, burn mode {fc.BurnMode}, pass waits for upload {CommsGate.WaitsForUpload(pass)} (stock uploads every burn in Vehicle.DeserializeSave)");
            t.Check("the loaded execution owns the pass", CommsGate.IsProgramBurn(probe, pass));

            driver = t.Session.CreateDriver();
            driver.Step(0.02, 5);
            t.Check("the execution reattaches to the loaded pass", ReferenceEquals(loadedExec.CurrentBurn, pass));
            t.Check("the loaded pass flies in Auto without signal", fc.BurnMode == FlightComputerBurnMode.Auto
                && probe.Authority == ControlAuthority.AttitudeOnly && CommsGate.ProgramHolds(probe), $"{fc.BurnMode}, {probe.Authority}");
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
