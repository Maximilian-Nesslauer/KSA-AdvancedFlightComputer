using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
using System.Runtime.Loader;
using AdvancedFlightComputer.Core;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using Brutal.Numerics;
using HarmonyLib;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// Opt-in flight: A STARSHIP SAVE FLOWN INTO THE TOWER'S CATCH. The save named by AFC_CATCH_SAVE (bellyflop_catch_high) is loaded through the game's own load
// path; the site craft (the tower, AFC_CATCH_SITE, Starbase_PadA_Site) is kept and every other craft but the ship is removed. KSAStarbase's load hook (never
// reached headless) is run by reflection, the catch is SET as TARGETS > CATCHES > SET does (GuidanceWindow.SetCatchFromTargets), the tower's catch is ARMED as
// its window's ARM does, and ORBITAL ENTRY is engaged (bellyflop, flip, touchdown).
//
// RUN: run-harness-p.ps1 -Tests afc-guidance-save-catch -Vehicle '' -ContentMods 'AdvancedFlightComputer,KSAero,KSAStarship' -EnvVars 'AFC_CATCH_SAVE=bellyflop_catch_high'
//
// THE OUTCOME, one CATCH RESULT line: caught (the tower's catch in HOLD for AFC_CATCH_SETTLE_S, 8 s), waved off and landed, hit (ship parts lost, the tower's parts
// lost, or a hull knock - the ship's velocity jumping by more than its thrust and drag can - with nothing holding it), on the ground (terrain contact), destroyed,
// or timeout; plus how the approach came in: the hand-over height, the pins' height above the catch point and their offset from it as they crossed the capture
// band, the tilt there, the catch's states in order and its abort reason.
//
// A BOOSTER FROM A RETRO BURN (AFC_CATCH_DESIGN, AFC_CATCH_MODE): the save's ship is removed too and a booster from the game's Vehicles folder flies instead
// (AFC_CATCH_DESIGN=starship_stack: the stack is spawned and staged as GuidanceBoosterLandingTest does, and its Super Heavy kept), posed AFC_CATCH_HEIGHT_M over
// the catch point and AFC_CATCH_RANGE_M out on its open side, sinking AFC_CATCH_SINK_MS and closing at AFC_CATCH_GROUND_SPEED_MS, with
// AFC_CATCH_PROPELLANT_KG aboard and AFC_CATCH_GROUP (template ids, as AFC_LANDING_GROUP) as its landing group. AFC_CATCH_MODE=retro (the default with a design)
// engages entry guidance's glide and landing burn, the RETRO BURN path, with the catch SET: the glide hands the catch to touchdown before ignition
// (CatchApproachRules.RetroCatchHandoverDue). AFC_CATCH_MODE=touchdown engages touchdown guidance directly, as LAND NOW's EXECUTE.
//
// RUN: ... -EnvVars 'AFC_CATCH_SAVE=bellyflop_catch_high;AFC_CATCH_DESIGN=starship_stack;AFC_CATCH_GROUP=RaptorCentre1,RaptorCentre2,RaptorCentre3'
// (the KSAStarship deployed must declare the Super Heavy's catch pins fitting and its booster tank part).
// A design spawned mid-glide has none of the glide's history (its wing, roll, entry plan), so it flies unlike the game; the posed booster's nose is set into
// the airflow (AFC_CATCH_UPRIGHT=1 for the old straight-up pose) and the sim is held for its fin tables (WaitForSurfaceTables).
//
// THE SUPER HEAVY CATCH AS FLOWN IN GAME: the sh_catch save's own booster (starship_stack_2, 56 km, Mach 2.4, its INNER 3 group restored from the save) on the
// RETRO path, no design: RUN: ... -EnvVars 'AFC_CATCH_SAVE=sh_catch;AFC_CATCH_SITE=starship_stack_1;AFC_CATCH_MODE=retro;AFC_CATCH_STEP_S=0.01'
// (10 ms frames as the game's ~100 fps; at 15 ms the seated booster lost its engines and two grid fins in CLAMP/HOLD twice, at 10 ms it held).
public sealed class GuidanceSaveCatchTest : AfcTest
{
    public override string Name => "afc-guidance-save-catch";
    public override bool OptIn => true;

    private const BindingFlags PrivateStatic = BindingFlags.NonPublic | BindingFlags.Static;
    private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance;
    // AFC_CATCH_STEP_S: the game time each frame simulates, s. Up to half a second, so warped frames (4x at 30 fps is 0.13 s, 10x at 40 fps 0.25 s) can be flown: the
    // attitude controller and the RCS's pulses run on the flight computer's runs, not the frames (AttitudeController's ON PHYSICS STEPS, NOT FRAMES).
    private static readonly double StepS = Math.Clamp(Env("AFC_CATCH_STEP_S", 0.015), 0.002, 0.5);

    private static double Env(string name, double fallback)
        => double.TryParse(Environment.GetEnvironmentVariable(name), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : fallback;

    private static string EnvText(string name, string fallback)
        => Environment.GetEnvironmentVariable(name) is { Length: > 0 } v ? v : fallback;

    private static readonly ConcurrentQueue<string> GuidanceLines = new();
    private static void QueueGuidanceLine(Vehicle vehicle, string message) => GuidanceLines.Enqueue(message);

    private static readonly AccessTools.FieldRef<Vehicle, ManualControlInputs> Inputs =
        AccessTools.FieldRefAccess<Vehicle, ManualControlInputs>("_manualControlInputs");

    private static object? Get(object? o, string name)
    {
        if (o == null) return null;
        Type t = o as Type ?? o.GetType();
        object? target = o is Type ? null : o;
        if (t.GetProperty(name, All) is { } p) return p.GetValue(target);
        if (t.GetField(name, All) is { } f) return f.GetValue(target);
        return null;
    }

    private static double D(object? o) => o is double d ? d : double.NaN;

    protected override void Execute(TestContext t)
    {
        string saveName = EnvText("AFC_CATCH_SAVE", "bellyflop_catch_high");
        string siteId = EnvText("AFC_CATCH_SITE", "Starbase_PadA_Site");
        string saveDir = Path.Combine(GameSaves.SaveFolderPath, saveName);
        string path = Path.Combine(saveDir, "universe.xml");
        if (!File.Exists(path))
        {
            t.Skip($"save '{saveName}' not found at {path}.");
            return;
        }
        if (VehicleAutopilotState.Snapshot().Length != 0)
        {
            t.Skip("another craft holds guidance state.");
            return;
        }

        // KSAStarbase, as StarMap loaded it from the KSAStarship folder (or from that folder's DLL when StarMap did not).
        Assembly? sb = AppDomain.CurrentDomain.GetAssemblies().FirstOrDefault(a => a.GetName().Name == "KSAStarbase");
        if (sb == null)
        {
            string dll = Path.Combine(ModLibrary.LocalModsFolderPath, "KSAStarship", "KSAStarbase.dll");
            if (!File.Exists(dll))
            {
                t.Fail("load", $"no KSAStarbase.dll at {dll}");
                return;
            }
            sb = (AssemblyLoadContext.GetLoadContext(typeof(GuidanceSaveCatchTest).Assembly) ?? AssemblyLoadContext.Default).LoadFromAssemblyPath(dll);
        }
        Type SbType(string name) => sb.GetType("KSAStarbase." + name, throwOnError: true)!;
        t.Info($"KSAStarbase from {sb.Location}");

        FieldInfo ambient = typeof(GuidanceWindow).GetField("_s", PrivateStatic)!;
        object? previousAmbient = ambient.GetValue(null);
        bool previousModActive = GuidanceWindow.ModActive;
        bool previousEnabled = SharedVehicleHooks.GuidanceEnabled;
        using KsaeroScope aero = KsaeroScope.Apply();
        t.Info(aero.Status);
        Harmony harmony = new("com.maxi.afc.harnesstests.guidance.savecatch");
        VehicleCommandSink.ApplyPatches(harmony);
        GuidanceFeature.ApplyDriverPatches(harmony);
        harmony.Patch(AccessTools.Method(typeof(GuidanceLog), nameof(GuidanceLog.Info)),
            prefix: new HarmonyMethod(typeof(GuidanceSaveCatchTest), nameof(QueueGuidanceLine)));
        GuidanceLines.Clear();
        SharedVehicleHooks.GuidanceEnabled = true;
        GuidanceWindow.SetModActive(true);
        bool railsBefore = PhysicsBubble._forceOffRails;
        Type modType = SbType("Mod");
        object sbMod = Activator.CreateInstance(modType)!;
        Vehicle? craft = null;
        try
        {
            modType.GetMethod("OnFullyLoaded", All)!.Invoke(sbMod, null);
            if (CatchPointRegistry.Count == 0)
                CatchPointRegistry.Load();
            t.Info($"catch points declared: {CatchPointRegistry.Count}, fittings: {CatchPointRegistry.FittingCount}");

            string xml = File.ReadAllText(path);
            UniverseData data;
            using (var reader = new StringReader(xml))
                data = (UniverseData)GameSaves.UniverseSerializer.Deserialize(reader)!;
            data.OnDataLoad(KSA.Mod.Empty);
            string craftId = EnvText("AFC_CATCH_CRAFT", System.Text.RegularExpressions.Regex.Match(xml, "<Following Id=\"([^\"]+)\"").Groups[1].Value);
            Universe.DeserializeSave(data);
            // The load replaced Universe.Rules with the rules of the save, Require Signal on for a save without them.
            TestSupport.RestoreRunRules();
            CelestialSystem system = Universe.CurrentSystem ?? t.System;
            if (!system.All.TryGet(craftId, out Astronomical? found) || found is not Vehicle v)
            {
                t.Fail("load", $"craft '{craftId}' is not in save '{saveName}' after the load.");
                return;
            }
            craft = v;
            if (!system.All.TryGet(siteId, out Astronomical? siteFound) || siteFound is not Vehicle site)
            {
                t.Fail("load", $"site craft '{siteId}' is not in save '{saveName}'.");
                return;
            }
            int restored = CraftSettings.RestoreFrom(new DirectoryInfo(saveDir), system);
            string design = EnvText("AFC_CATCH_DESIGN", "");
            string mode = EnvText("AFC_CATCH_MODE", design.Length > 0 ? "retro" : "orbital").ToLowerInvariant();
            if (design.Length > 0)
            {
                t.Info($"removed the save's craft '{craft.Id}': '{design}' flies instead");
                VehicleSpawner.Despawn(craft);
                craft = null;
            }
            var others = new List<Vehicle>();
            for (int i = 0; i < system.Count; i++)
                if (system.GetIndex(i) is Vehicle other && !ReferenceEquals(other, craft) && !ReferenceEquals(other, site) && !other.IsDisposed)
                    others.Add(other);
            foreach (Vehicle other in others)
            {
                t.Info($"removed other craft '{other.Id}'");
                VehicleSpawner.Despawn(other);
            }
            PhysicsBubble._forceOffRails = true;
            IParentBody body = site.Orbit.Parent;
            SimDriver driver = t.Session.CreateDriver();
            driver.StepOrbits = true;
            if (craft != null)
                Program.ControlledVehicle = craft;
            driver.Step(StepS, 2);
            if (design.Length > 0)
            {
                craft = SpawnDesign(t, design, system, body, site, driver);
                if (craft == null)
                    return;
                Program.ControlledVehicle = craft;
                driver.Step(StepS, 2);
            }
            craft ??= v;
            t.Info($"save '{saveName}': craft '{craft.Id}' {craft.TotalMass:F0} kg, {(craft.Orbit.StateVectors.PositionCci.Length() - body.MeanRadius):F0} m above the mean radius; site '{site.Id}'; AFC settings restored for {restored} craft");

            VehicleAutopilotState state = VehicleAutopilotState.For(craft);
            if (Environment.GetEnvironmentVariable("AFC_SCVX_BACKEND") is { Length: > 0 } backend)
                state.ScvxClarabel = !string.Equals(backend, "scs", StringComparison.OrdinalIgnoreCase);
            state.SixDofLogging = true;
            state.EntryLogging = true;
            if (Env("AFC_CATCH_SURFACE_SHARE", double.NaN) is var share && double.IsFinite(share))
            {
                state.SixDofSurfaceShare = share;
                t.Info($"PLAN RCS AND FLAPS (SixDofSurfaceShare) = {share:0.00}");
            }
            foreach (string pair in EnvText("AFC_SCENARIO_SET", "").Split(';', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries))
            {
                string[] kv = pair.Split('=', 2);
                if (kv.Length == 2)
                {
                    int applied = CraftSettings.Apply(state, new Dictionary<string, string> { [kv[0].Trim()] = kv[1].Trim() });
                    t.Info($"setting {kv[0].Trim()} = {kv[1].Trim()}: {(applied == 1 ? "applied" : "NOT TAKEN")}");
                }
            }

            // The catch, as TARGETS > CATCHES > SET.
            CatchTarget? target = CatchPointRegistry.InSession().FirstOrDefault(c => ReferenceEquals(c.Vehicle, site));
            if (target == null)
            {
                t.Fail("catch", $"no catch point on '{site.Id}' in this session ({CatchPointRegistry.InSession().Count} in all).");
                return;
            }
            string why = GuidanceWindow.SetCatchFromTargets(craft, target);
            t.Info($"SET catch '{target.Name}' at {target.LatDeg:F6} {target.LonDeg:F6} {target.AltitudeM:F1} m: {(why.Length == 0 ? "OK" : why)}");
            if (why.Length > 0)
            {
                while (GuidanceLines.TryDequeue(out string? said))
                    t.Info($"  | {said}");
                t.Fail("catch", "SET refused: " + why);
                return;
            }

            // The tower's catch ARMED, as its window's ARM.
            MethodInfo tryGet = SbType("LaunchTowers").GetMethod("TryGet", All)!;
            MethodInfo catchFor = SbType("CatchManager").GetMethod("For", All)!;
            object?[] a = [site, null];
            object? tower = (bool)tryGet.Invoke(null, a)! ? a[1] : null;
            object? controller = tower == null ? null : catchFor.Invoke(null, [tower]);
            if (controller == null)
            {
                t.Fail("catch", $"no tower or catch controller on '{site.Id}' (tower {(tower == null ? "missing" : "found")}).");
                return;
            }
            Press(controller, tower!, "Arm");
            t.Info("tower catch ARM pressed");

            if (EnvText("AFC_CATCH_GROUP", "") is { Length: > 0 } groupKeys && !SetLandingGroup(t, craft, state, groupKeys))
                return;
            if (mode == "retro")
            {
                // As GuidanceBoosterLandingTest's entry start: the booster's tables swept with the sim held, then RETRO BURN engaged (entry guidance's glide and
                // landing burn), which hands the catch to touchdown in the glide.
                if (!GuidanceBoosterLandingTest.SweepAero(t, craft, state, body, ambient))
                    return;
                WaitForSurfaceTables(t, state);
                state.UseThreeDofLanding = true;
                state.ThreeDofOwnAttitude = true;
                state.ThreeDofEngagePending = true;
                t.Info($"RETRO BURN (entry guidance) requested with the catch SET; SCvx backend {(state.ScvxClarabel ? "Clarabel" : "SCS")}");
            }
            else if (mode == "touchdown")
            {
                if (Env("AFC_CATCH_SWEEP", 1.0) > 0.0 && !GuidanceBoosterLandingTest.SweepAero(t, craft, state, body, ambient))
                    return;
                object? before = ambient.GetValue(null);
                ambient.SetValue(null, state);
                typeof(GuidanceWindow).GetMethod("Engage6Dof", PrivateStatic, [typeof(Vehicle), typeof(bool), typeof(double), typeof(bool)])!
                    .Invoke(null, [craft, false, double.NaN, false]);
                ambient.SetValue(null, before);
                t.Info("touchdown guidance engaged directly with the catch SET");
            }
            else
            {
                state.OrbitalEntryBellyflop = true;
                state.OrbitalEntryFlip = true;
                state.OrbitalEntry.StopPending = false;
                state.OrbitalEntry.EngagePending = true;
                state.OrbitalEntry.TrajWindowClosed = false;
                t.Info($"ORBITAL ENTRY requested; SCvx backend {(state.ScvxClarabel ? "Clarabel" : "SCS")}");
            }

            Fly(t, craft, site, controller, state, driver, body, ambient, target, saveName);
        }
        finally
        {
            harmony.UnpatchAll(harmony.Id);
            GuidanceFeature.DisableDriver();
            SharedVehicleHooks.GuidanceEnabled = previousEnabled;
            GuidanceWindow.SetModActive(previousModActive);
            if (craft != null)
                VehicleAutopilotState.Remove(craft);
            ambient.SetValue(null, previousAmbient);
            PhysicsBubble._forceOffRails = railsBefore;
            try { modType.GetMethod("Unload", All)?.Invoke(sbMod, null); } catch (Exception e) { t.Info($"KSAStarbase unload threw {e.GetBaseException().Message}"); }
        }
    }

    private static Vehicle? SpawnDesign(TestContext t, string design, CelestialSystem system, IParentBody body, Vehicle site, SimDriver driver)
    {
        double heightM = Env("AFC_CATCH_HEIGHT_M", 8000.0), rangeM = Env("AFC_CATCH_RANGE_M", 2000.0);
        double sinkMs = Env("AFC_CATCH_SINK_MS", 250.0), groundSpeedMs = Env("AFC_CATCH_GROUND_SPEED_MS", 60.0);
        double propellantKg = Env("AFC_CATCH_PROPELLANT_KG", 60000.0);
        CatchTarget? listed = CatchPointRegistry.InSession().FirstOrDefault(c => ReferenceEquals(c.Vehicle, site));
        if (listed == null || !CatchPointRegistry.TryLocate(site, listed.PartId, listed.Spec, out CatchTarget point))
        {
            t.Fail("design", $"no catch point located on '{site.Id}' to pose '{design}' against.");
            return null;
        }
        doubleQuat toCci = body.GetCcf2Cci();
        double3 pointCci = point.PointCcf.Transform(toCci);
        double3 up = Normalize(pointCci);
        double3 omega = body.GetAngularVelocityCci();
        // Out on the catch's open side, where the arms let a craft in; east for a catch with none.
        double3 open = double.IsFinite(point.OpenCcf.X) ? point.OpenCcf.Transform(toCci) : double3.Cross(omega, up);
        open = Normalize(open - up * double3.Dot(open, up));
        double3 r0 = pointCci + up * heightM + open * rangeM;
        double3 v0 = -up * sinkMs - open * groundSpeedMs + double3.Cross(omega, r0);
        Orbit orbit = Orbit.CreateFromStateCci(body, driver.Elapsed, r0, v0, VehicleSpawner.OrbitLineColor);
        // The nose (+X) into the airflow's source, engines first along the surface velocity, as a booster settled in its glide flies (the glide then trims its own
        // few degrees of angle of attack). Pointing straight up instead met the air AFC_CATCH_GROUND_SPEED_MS / AFC_CATCH_SINK_MS off the axis (17 deg for
        // 240 / 760 m/s), on the side whose lift pushes away from the catch: at 77 kPa that killed the glide's closing speed in seconds (240 -> 40 m/s by 5 km)
        // and the craft never came near the tower. AFC_CATCH_UPRIGHT=1 keeps the old upright pose.
        double3 noseDir = Env("AFC_CATCH_UPRIGHT", 0.0) > 0.0 ? up : Normalize(up * sinkMs + open * groundSpeedMs);
        double3 axis = double3.Cross(double3.UnitX, noseDir);
        double angle = Math.Acos(Math.Clamp(double3.Dot(double3.UnitX, noseDir), -1.0, 1.0));
        doubleQuat body2Cci = axis.Length() > 1e-12 ? doubleQuat.CreateFromAxisAngle(double3.Normalize(axis), angle) : doubleQuat.Identity;
        doubleQuat body2Cce = doubleQuat.Concatenate(body2Cci, body.GetCci2Cce());

        var preexisting = new HashSet<string>(StringComparer.Ordinal);
        foreach (Astronomical a in system.All.AsSpan())
            if (a is Vehicle existing)
                preexisting.Add(existing.Id);
        Vehicle stack;
        try
        {
            stack = GuidanceBoosterLandingTest.Spawn(design, system, body, "HarnessCatchBooster", orbit, body2Cce, freshDesign: true);
        }
        catch (InvalidOperationException e)
        {
            t.Fail("design", e.Message);
            return null;
        }
        driver.Step(StepS, 5);
        // AFC_CATCH_SEPARATIONS: separations until the booster is alone (2 for a stack on its launch mount: the mount, then the ship).
        int separations = (int)Math.Clamp(Env("AFC_CATCH_SEPARATIONS", 1.0), 1.0, 5.0);
        Vehicle? booster = GuidanceBoosterLandingTest.SeparateBooster(t, stack, driver, preexisting, system, separations);
        if (booster == null)
            return null;
        GuidanceBoosterLandingTest.SetPropellant(booster, propellantKg, out double loadedKg, out double capacityKg);
        booster.Parts.RecomputeTotalFillFraction();
        booster.UpdateAfterPartTreeModification();
        t.Info($"'{design}' booster '{booster.Id}': {booster.TotalMass:F0} kg with {loadedKg:F0} of {capacityKg:F0} kg propellant, {heightM:F0} m over the catch point, " +
               $"{rangeM:F0} m out on its {(double.IsFinite(point.OpenCcf.X) ? "open side" : "east (no open side)")}, sinking {sinkMs:F0} m/s, closing at {groundSpeedMs:F0} m/s");
        return booster;
    }

    // AFC_CATCH_SURFACE_WAIT_S (90): the sim held until the sweep's control-surface tables are in (SweepAero waits for the body table only; the surfaces follow,
    // about 9 s each). In game the booster's tables, its three grid fins with them, were swept and saved well before the glide; without the wait a craft
    // engaged low (a design posed at 13 km) glides its whole way with no fins (entry log fins = 0), holds no angle of attack and never closes on the tower.
    private static void WaitForSurfaceTables(TestContext t, VehicleAutopilotState state)
    {
        double waitS = Env("AFC_CATCH_SURFACE_WAIT_S", 90.0);
        var clock = Stopwatch.StartNew();
        while (clock.Elapsed.TotalSeconds < waitS && (state.Aero?.Surfaces?.Length ?? 0) == 0)
            Thread.Sleep(100);
        int n = state.Aero?.Surfaces?.Length ?? 0;
        t.Info($"control-surface tables: {n} after {clock.Elapsed.TotalSeconds:F1} s with the sim held{(n == 0 && waitS > 0 ? $" (none within {waitS:F0} s)" : "")}");
    }

    // AFC_CATCH_GROUP: the landing group, the engines of these template ids, as GuidanceBoosterLandingTest's AFC_LANDING_GROUP.
    private static bool SetLandingGroup(TestContext t, Vehicle craft, VehicleAutopilotState state, string keys)
    {
        var names = new HashSet<string>(keys.Split(','), StringComparer.Ordinal);
        var members = LandingEngineGroups.Controllers(craft, craft.Parts.Root).Where(item => item.Value != null && names.Contains(item.Value.TemplateId)).ToArray();
        if (!t.Check("all selected controllers resolve", members.Length == names.Count && members.Length > 0, keys))
            return false;
        var group = new LandingEngineGroup("Approach", members.Select(item => item.Key).ToArray());
        state.EngineGroups[LandingEngineGroups.CraftScope] = new LandingEngineGroups([group], group.Name);
        t.Info($"landing group: {keys}");
        return true;
    }

    private static void Press(object controller, object tower, string field)
    {
        MethodInfo press = controller.GetType().GetMethod("Press", All)!;
        Type cmdT = press.GetParameters()[1].ParameterType;
        object cmd = Activator.CreateInstance(cmdT)!;
        cmdT.GetField(field, All)!.SetValue(cmd, true);
        press.Invoke(controller, [tower, cmd]);
    }

    private static void Fly(TestContext t, Vehicle craft, Vehicle site, object controller, VehicleAutopilotState state, SimDriver driver, IParentBody body,
        FieldInfo ambient, CatchTarget target, string saveName)
    {
        double pace = Math.Max(Env("AFC_SCENARIO_PACE", 1.0), 0.05);
        double timeoutS = Env("AFC_CATCH_TIMEOUT_S", 2400.0);
        double settleS = Env("AFC_CATCH_SETTLE_S", 8.0);
        double knockMs2 = Env("AFC_CATCH_KNOCK_MS2", 60.0);
        int shipParts0 = craft.Parts.Parts.Length, siteParts0 = site.Parts.Parts.Length;
        // The ship's parts by instance, so a loss can say which parts left.
        var shipPartNames = new Dictionary<object, string>();
        foreach (Part part in craft.Parts.Parts)
            shipPartNames[part.InstanceId] = part.DisplayName;
        t.Info($"ship parts at the start ({shipParts0}): {string.Join(", ", shipPartNames.Values)}");
        // The largest non-gravity acceleration while the catch holds the ship (the knock check stops once it is held).
        double heldAccelPeak = 0.0, heldAccelPeakAt = double.NaN;
        object core = Get(controller, "Core")!;
        object machine = Get(core, "Machine")!;

        var wall = Stopwatch.StartNew();
        double sim = 0.0, nextSample = 0.0;
        double handoverAt = double.NaN, handoverAlt = double.NaN, handoverRange = double.NaN;
        double holdSince = double.NaN, groundAt = double.NaN, knockAt = double.NaN, knockMag = 0.0, knockDz = double.NaN;
        double bandDz = double.NaN, bandEy = double.NaN, bandEz = double.NaN, bandTilt = double.NaN, bandVz = double.NaN, bandVh = double.NaN, bandRange = double.NaN;
        double minPinRange = double.PositiveInfinity, minPinRangeDz = double.NaN, maxTiltBelow50 = 0.0;
        // The tower's rail caps (KSAStarbase's sprung rails) and the pads in CLAMP and HOLD, read by reflection: the deepest
        // compression, the peak pad reading and the first pad touch (null-safe against a tower DLL without them).
        double capMax = 0.0, padPeak = 0.0, padFirstAt = double.NaN;
        bool waveOff = false, everHeld = false;
        string states = "", lastState = "", abortReason = "", endReason = "timeout";
        double3 lastV = default;
        bool haveV = false;
        GuidanceWindow.OrbitalEntryPhase lastPhase = GuidanceWindow.OrbitalEntryPhase.Idle;
        GuidanceWindow.ThreeDofPhase lastEntryPhase = GuidanceWindow.ThreeDofPhase.Idle;

        while (sim < timeoutS)
        {
            try
            {
                driver.Step(StepS);
            }
            catch (NullReferenceException)
            {
                endReason = "impact (exception)";
                break;
            }
            if (craft.IsDisposed)
            {
                endReason = "ship destroyed";
                break;
            }
            sim += StepS;
            double ahead = sim / pace - wall.Elapsed.TotalSeconds;
            if (ahead > 0.002)
                Thread.Sleep(TimeSpan.FromSeconds(ahead));
            while (GuidanceLines.TryDequeue(out string? line))
                if (!line.Contains("UPFG Burn") && !line.Contains("UPFG Prep"))
                    t.Info($"  t {sim,7:F2}  | {line}");

            var st = state.OrbitalEntry;
            bool touchdownFlies = state.Active || state.EngagePending;
            double3 up = Normalize(target.Vehicle.Orbit.StateVectors.PositionCci);
            CatchTarget? now = CatchPointRegistry.TryLocate(target.Vehicle, target.PartId, target.Spec, out CatchTarget located) ? located : null;
            double catchAlt = (now ?? target).AltitudeM;
            object? stepAmbient = ambient.GetValue(null);
            ambient.SetValue(null, state);
            double3 siteUp = (double3)typeof(GuidanceWindow).GetMethod("SiteDirCciAt", PrivateStatic)!.Invoke(null, [body, 0.0])!;
            ambient.SetValue(null, stepAmbient);
            double3 catchCci = siteUp * (body.MeanRadius + catchAlt);
            double3 r = craft.Orbit.StateVectors.PositionCci;
            double3 vSurface = craft.Orbit.StateVectors.VelocityCci - double3.Cross(body.GetAngularVelocityCci(), r);
            double3 offset = r - catchCci;
            double alt = double3.Dot(offset, siteUp);
            double range = (offset - siteUp * alt).Length();
            double vz = double3.Dot(vSurface, siteUp);
            double vh = (vSurface - siteUp * vz).Length();
            double3 nose = double3.UnitX.Transform(KsaFrameBridge.BodyToCci(craft));
            double tilt = Math.Acos(Math.Clamp(double3.Dot(nose, siteUp), -1.0, 1.0)) * 180.0 / Math.PI;
            ManualControlInputs inputs = Inputs(craft);
            bool engineOn = inputs.EngineOn && inputs.EngineThrottle > 0.0f;

            string cs = Get(core, "State")?.ToString() ?? "?";
            double dz = D(Get(core, "Dz")), ey = D(Get(core, "Ey")), ez = D(Get(core, "Ez"));
            if (cs != lastState)
            {
                string reason = Get(machine, "Reason")?.ToString() ?? "";
                t.Info($"  t {sim,7:F2}  CATCH {lastState} -> {cs} ({reason}) at alt {alt:F1} m over the catch point, {range:F1} m off, pins dz {dz:F2} ey {ey:F2} ez {ez:F2}, tilt {tilt:F1} deg, vz {vz:F2} vh {vh:F2}");
                states += (states.Length > 0 ? ">" : "") + cs;
                if (cs == "Abort" || reason.StartsWith("ABORTED", StringComparison.Ordinal))
                    abortReason = reason;
                lastState = cs;
            }
            if (cs == "Hold")
            {
                everHeld = true;
                if (double.IsNaN(holdSince)) holdSince = sim;
            }
            else
                holdSince = double.NaN;
            if (state.CatchWaveOff != null && !waveOff)
            {
                waveOff = true;
                t.Info($"  t {sim,7:F2}  WAVE-OFF ({state.CatchWaveOff.Phase}) at alt {alt:F1} m, {range:F1} m off");
            }

            if (state.ThreeDofPhase != lastEntryPhase)
            {
                t.Info($"  t {sim,7:F2}  entry {lastEntryPhase} -> {state.ThreeDofPhase} at {alt:F0} m over the catch point, {range:F0} m off, {vSurface.Length():F0} m/s [{Trim(state.ThreeDofStatus)}]");
                lastEntryPhase = state.ThreeDofPhase;
            }
            if (st.Phase != lastPhase)
            {
                t.Info($"  t {sim,7:F2}  phase {lastPhase} -> {st.Phase} at {alt:F0} m over the catch point, {range:F0} m off, {vSurface.Length():F0} m/s");
                lastPhase = st.Phase;
            }
            if (touchdownFlies && double.IsNaN(handoverAt))
            {
                (handoverAt, handoverAlt, handoverRange) = (sim, alt, range);
                t.Info($"  t {sim,7:F2}  TOUCHDOWN TAKES OVER at {alt:F0} m over the catch point, {range:F0} m off, {vSurface.Length():F0} m/s");
            }
            if (double.IsFinite(dz))
            {
                double pinRange = Math.Sqrt(ey * ey + ez * ez);
                if (Math.Abs(dz) < 20.0 && pinRange < minPinRange)
                    (minPinRange, minPinRangeDz) = (pinRange, dz);
                if (double.IsNaN(bandDz) && dz < 1.0 && dz > -8.5)
                {
                    (bandDz, bandEy, bandEz, bandTilt, bandVz, bandVh, bandRange) = (dz, ey, ez, tilt, vz, vh, range);
                    t.Info($"  t {sim,7:F2}  PINS ENTER THE CAPTURE BAND: dz {dz:F2} ey {ey:F2} ez {ez:F2} m, tilt {tilt:F1} deg, vz {vz:F2} vh {vh:F2}, CoM {range:F1} m off the axis");
                }
            }
            if (alt < 50.0)
                maxTiltBelow50 = Math.Max(maxTiltBelow50, tilt);

            // A knock: the change in velocity this step beyond gravity and the engine's own at full thrust plus 1 g of drag.
            double3 vCci = craft.Orbit.StateVectors.VelocityCci;
            if (haveV && !everHeld)
            {
                double3 dv = (vCci - lastV) / StepS;
                double3 g = -Normalize(r) * (body.Mu / double3.Dot(r, r));
                double nonGrav = (dv - g).Length();
                double thrustAccel = craft.TotalMass > 0 ? MaxThrustN(craft) / craft.TotalMass : 0.0;
                double excess = nonGrav - thrustAccel - 9.81;
                if (excess > knockMs2 && double.IsNaN(knockAt) && sim > 1.0)
                {
                    (knockAt, knockMag, knockDz) = (sim, excess, dz);
                    t.Info($"  t {sim,7:F2}  KNOCK: {nonGrav:F0} m/s^2 non-gravity ({excess:F0} beyond thrust + 1 g) at alt {alt:F1} m, {range:F1} m off, pins dz {dz:F2}, catch {cs}");
                }
            }
            if (haveV && cs is "Close" or "Clamp" or "Hold")
            {
                double3 g = -Normalize(r) * (body.Mu / double3.Dot(r, r));
                double nonGrav = ((vCci - lastV) / StepS - g).Length();
                if (nonGrav > heldAccelPeak)
                    (heldAccelPeak, heldAccelPeakAt) = (nonGrav, sim);
            }
            (lastV, haveV) = (vCci, true);

            if (sim >= nextSample)
            {
                nextSample = sim + (cs is "Track" or "Close" ? 0.1 : touchdownFlies || state.SixDofStandby || alt < 600.0 ? 0.5 : 5.0);
                bool entryFlies = state.ThreeDofPhase is GuidanceWindow.ThreeDofPhase.Glide or GuidanceWindow.ThreeDofPhase.Burn;
                string what = touchdownFlies ? state.SixDofToContact ? "post-plan rules (to contact)" : state.Converging ? "6-DOF converging" : "6-DOF flying" : entryFlies ? $"entry {state.ThreeDofPhase}{(state.SixDofStandby ? " (touchdown on standby)" : "")}"
                    : st.Phase != GuidanceWindow.OrbitalEntryPhase.Idle ? st.Phase.ToString() : $"landing {state.LandingPhase}";
                t.Info($"  t {sim,7:F2}  alt {alt,8:F1} m  off {range,7:F1} m  vz {vz,7:F2}  vh {vh,6:F2} m/s  tilt {tilt,5:F1} deg  throttle {(engineOn ? inputs.EngineThrottle : 0f),4:P0}  " +
                       $"catch {cs} dz {dz,6:F2} ey {ey,6:F2} ez {ez,6:F2}  {what}  [{Trim(touchdownFlies ? state.Error : entryFlies ? state.ThreeDofStatus : st.Status)}]");
                if (cs is "Track" or "Close" or "Clamp" or "Hold" && Get(controller, "Forces") is { } forces)
                    t.Info($"  t {sim,7:F2}  TOWER SENSOR {Get(forces, "Status")}: rail {D(Get(forces, "RailPort")) / 1000.0:F0} / {D(Get(forces, "RailStbd")) / 1000.0:F0} kN, pad {D(Get(forces, "PadPort")) / 1000.0:F0} / {D(Get(forces, "PadStbd")) / 1000.0:F0} kN, other {D(Get(forces, "Other")) / 1000.0:F0} kN, contacts {Get(forces, "Contacts")}");
                if (cs is "Close" or "Clamp" or "Hold" && Get(core, "Strips") is { } caps && Get(caps, "Sides") is Array capSides && capSides.Length == 2)
                {
                    object? c0 = capSides.GetValue(0), c1 = capSides.GetValue(1);
                    double[]? touch = Get(core, "TouchSpeedMps") as double[], swing = Get(core, "HullSwingMps") as double[];
                    Array? clamps = Get(core, "Clamps") as Array;
                    double Cmd(int i) => clamps != null && clamps.Length == 2 ? D(Get(clamps.GetValue(i), "Command")) : double.NaN;
                    t.Info($"  t {sim,7:F2}  RAIL CAPS pressed {D(Get(c0, "X")):F3} / {D(Get(c1, "X")):F3} m (posed {D(Get(c0, "Value")):F3} / {D(Get(c1, "Value")):F3}), push {D(Get(c0, "Fn")) / 1000.0:F0} / {D(Get(c1, "Fn")) / 1000.0:F0} kN, fade {D(Get(caps, "Fade")):F2}; " +
                           $"clamp command {Cmd(0) / 1000.0:F0} / {Cmd(1) / 1000.0:F0} kN, pad speed onto her {(touch != null ? touch[0] * 1000.0 : double.NaN):F2} / {(touch != null ? touch[1] * 1000.0 : double.NaN):F2} mm/s, her swing at the arms {(swing != null ? swing[0] * 1000.0 : double.NaN):F1} / {(swing != null ? swing[1] * 1000.0 : double.NaN):F1} mm/s");
                }
            }
            if (cs is "Close" or "Clamp" or "Hold")
            {
                if (Get(core, "Strips") is { } capsNow && Get(capsNow, "Sides") is Array sidesNow && sidesNow.Length == 2)
                    capMax = Math.Max(capMax, Math.Max(D(Get(sidesNow.GetValue(0), "X")) is var x0 && double.IsFinite(x0) ? x0 : 0.0, D(Get(sidesNow.GetValue(1), "X")) is var x1 && double.IsFinite(x1) ? x1 : 0.0));
                if (cs is "Clamp" or "Hold" && Get(controller, "Forces") is { } fz)
                {
                    double pp = D(Get(fz, "PadPort")), ps = D(Get(fz, "PadStbd"));
                    double pmax = Math.Max(double.IsFinite(pp) ? pp : 0.0, double.IsFinite(ps) ? ps : 0.0);
                    if (pmax > 1000.0 && double.IsNaN(padFirstAt))
                    {
                        padFirstAt = sim;
                        t.Info($"  t {sim,7:F2}  PAD FIRST TOUCH in {cs}: {pp / 1000.0:F0} / {ps / 1000.0:F0} kN, tilt {tilt:F1} deg, vh {vh:F2} m/s");
                    }
                    if (cs == "Clamp" || sim - padFirstAt <= 2.0)
                        padPeak = Math.Max(padPeak, pmax);
                }
            }

            int shipParts = craft.Parts.Parts.Length, siteParts = site.IsDisposed ? 0 : site.Parts.Parts.Length;
            if (shipParts < shipParts0)
            {
                var kept = new HashSet<object>();
                foreach (Part part in craft.Parts.Parts)
                    kept.Add(part.InstanceId);
                string gone = string.Join(", ", shipPartNames.Where(p => !kept.Contains(p.Key)).Select(p => p.Value));
                t.Info($"  t {sim,7:F2}  SHIP LOST PARTS ({shipParts0}->{shipParts}): {gone}; catch {cs}, pins dz {dz:F2} ey {ey:F2} ez {ez:F2}, tilt {tilt:F1} deg, vz {vz:F2} vh {vh:F2}; " +
                       $"peak non-gravity acceleration since the catch closed {heldAccelPeak:F1} m/s^2 at t {heldAccelPeakAt:F2}");
                endReason = $"ship lost parts ({shipParts0}->{shipParts})";
                break;
            }
            if (siteParts < siteParts0)
            {
                endReason = $"tower lost parts ({siteParts0}->{siteParts})";
                break;
            }
            if (!double.IsNaN(holdSince) && sim - holdSince >= settleS)
            {
                endReason = "caught";
                break;
            }
            if (craft.Situation.HasAnyContact() && double.IsNaN(groundAt) && sim > 1.0)
            {
                groundAt = sim;
                t.Info($"  t {sim,7:F2}  GROUND CONTACT at {range:F1} m off the catch axis, {-vz:F2} m/s down, {vh:F2} m/s sideways, tilt {tilt:F1} deg");
            }
            if (!double.IsNaN(groundAt) && sim - groundAt >= settleS)
            {
                endReason = waveOff ? "waved off, on the ground" : "on the ground";
                break;
            }
            if (double.IsNaN(handoverAt) && sim > 60.0 && st.Phase == GuidanceWindow.OrbitalEntryPhase.Idle && !state.SixDofStandby && state.LandingPhase.ToString() is "Idle" or "Done"
                && state.ThreeDofPhase is GuidanceWindow.ThreeDofPhase.Idle or GuidanceWindow.ThreeDofPhase.Done && !state.ThreeDofEngagePending)
            {
                endReason = "nothing flies: " + Trim(state.ThreeDofStatus.Length > 0 ? st.Status + " / entry: " + state.ThreeDofStatus : st.Status);
                break;
            }
        }
        while (GuidanceLines.TryDequeue(out string? line))
            t.Info($"  | {line}");

        string F(double x) => double.IsFinite(x) ? x.ToString("F2", CultureInfo.InvariantCulture) : "nan";
        int shipEnd = craft.IsDisposed ? 0 : craft.Parts.Parts.Length, siteEnd = site.IsDisposed ? 0 : site.Parts.Parts.Length;
        t.Info($"CATCH RESULT save={saveName} end={endReason.Replace(' ', '_')} caught={(endReason == "caught" ? 1 : 0)} held_ever={(everHeld ? 1 : 0)} waveoff={(waveOff ? 1 : 0)} " +
               $"handover_alt={F(handoverAlt)} handover_off={F(handoverRange)} band_dz={F(bandDz)} band_ey={F(bandEy)} band_ez={F(bandEz)} band_tilt={F(bandTilt)} band_vz={F(bandVz)} band_vh={F(bandVh)} band_off={F(bandRange)} " +
               $"min_pin_off={F(minPinRange)} at_dz={F(minPinRangeDz)} max_tilt_below50={F(maxTiltBelow50)} knock={F(knockMag)} knock_dz={F(knockDz)} " +
               $"states={(states.Length > 0 ? states : "-")} abort=\"{abortReason}\" ship_parts={shipParts0}->{shipEnd} site_parts={siteParts0}->{siteEnd} sim={F(sim)} wall={F(wall.Elapsed.TotalSeconds)} " +
               $"cap_max={F(capMax)} pad_peak_kn={F(padPeak / 1000.0)} pad_first={F(padFirstAt)}");

        t.Check("touchdown guidance took over", !double.IsNaN(handoverAt));
        t.Check($"caught and held {settleS:F0} s", endReason == "caught", endReason);
    }

    private static double MaxThrustN(Vehicle craft)
    {
        // Rated thrust of the lit engines is not needed exactly: the knock threshold sits well above it. 3 Raptors SL at about 2.3 MN.
        return Env("AFC_CATCH_MAX_THRUST_N", 3 * 2.3e6);
    }

    private static double3 Normalize(double3 v) => v / v.Length();

    private static string Trim(string s) => s.Length > 110 ? s[..110] : s;
}
