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
public sealed class GuidanceSaveCatchTest : AfcTest
{
    public override string Name => "afc-guidance-save-catch";
    public override bool OptIn => true;

    private const BindingFlags PrivateStatic = BindingFlags.NonPublic | BindingFlags.Static;
    private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance;
    private static readonly double StepS = Math.Clamp(Env("AFC_CATCH_STEP_S", 0.015), 0.002, 0.1);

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
            Program.ControlledVehicle = craft;
            IParentBody body = craft.Orbit.Parent;
            SimDriver driver = t.Session.CreateDriver();
            driver.StepOrbits = true;
            driver.Step(StepS, 2);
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

            state.OrbitalEntryBellyflop = true;
            state.OrbitalEntryFlip = true;
            state.OrbitalEntry.StopPending = false;
            state.OrbitalEntry.EngagePending = true;
            state.OrbitalEntry.TrajWindowClosed = false;
            t.Info($"ORBITAL ENTRY requested; SCvx backend {(state.ScvxClarabel ? "Clarabel" : "SCS")}");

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
        object core = Get(controller, "Core")!;
        object machine = Get(core, "Machine")!;

        var wall = Stopwatch.StartNew();
        double sim = 0.0, nextSample = 0.0;
        double handoverAt = double.NaN, handoverAlt = double.NaN, handoverRange = double.NaN;
        double holdSince = double.NaN, groundAt = double.NaN, knockAt = double.NaN, knockMag = 0.0, knockDz = double.NaN;
        double bandDz = double.NaN, bandEy = double.NaN, bandEz = double.NaN, bandTilt = double.NaN, bandVz = double.NaN, bandVh = double.NaN, bandRange = double.NaN;
        double minPinRange = double.PositiveInfinity, minPinRangeDz = double.NaN, maxTiltBelow50 = 0.0;
        bool waveOff = false, everHeld = false;
        string states = "", lastState = "", abortReason = "", endReason = "timeout";
        double3 lastV = default;
        bool haveV = false;
        GuidanceWindow.OrbitalEntryPhase lastPhase = GuidanceWindow.OrbitalEntryPhase.Idle;
        // PLAN METRICS (2026-11-30, the propellant-price runs): every plan touchdown publishes, standby and flying, its promised ignition (sim clock) and burn, so
        // the ignition's slide across the standby can be read off one flight; the propellant at the hand-over, the ignition and the end; the hand-over's rule.
        var plans = new List<(double Solve, double Ign, double Sigma, double LitAt, double EndProp, bool Standby)>();
        Ksa6DofPlan? lastPlan = null;
        string handoverRule = "-";
        double handoverProp = double.NaN, ignSim = double.NaN, ignAlt = double.NaN, ignProp = double.NaN, lastBurnSim = double.NaN, endProp = double.NaN;
        double handoverPlanLitIn = double.NaN, handoverPlanBurn = double.NaN, handoverPlanEndProp = double.NaN, ignPlanEndProp = double.NaN;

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
                {
                    t.Info($"  t {sim,7:F2}  | {line}");
                    if (handoverRule == "-" && line.StartsWith("HANDOVER FROM BELLYFLOP", StringComparison.Ordinal))
                        handoverRule = line.Contains("TURNING AWAY") ? "turnaway" : line.Contains("GROUND LESS THE LEAD") ? "backstop12s" : line.Contains("AT THE LATEST") ? "ignition"
                            : line.Contains("NO PLAN") ? "noplan" : "margin";
                }

            var st = state.OrbitalEntry;
            bool touchdownFlies = state.Active || state.EngagePending;
            double dryKg = craft.TotalMass - craft.PropellantMass;
            if (state.Guidance?.Published is { } pub && !ReferenceEquals(pub, lastPlan) && pub.Nodes > 1)
            {
                lastPlan = pub;
                int c = pub.CoastIntervals;
                double litAt = pub.X[c * 14 + 2], planEndProp = pub.X[(pub.Nodes - 1) * 14 + 13] - dryKg;
                plans.Add((pub.SolveTime, pub.IgnitionTime, pub.Sigma, litAt, planEndProp, !touchdownFlies));
                t.Info(FormattableString.Invariant($"  t {sim,7:F2}  PLAN {(touchdownFlies ? "flying" : "standby")} solve {pub.SolveTime:F2} lit_in {pub.Coast:F2} ign {pub.IgnitionTime:F2} burn {pub.Sigma:F2} lit_at {litAt:F0} end_prop {planEndProp:F0}"));
            }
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

            if (st.Phase != lastPhase)
            {
                t.Info($"  t {sim,7:F2}  phase {lastPhase} -> {st.Phase} at {alt:F0} m over the catch point, {range:F0} m off, {vSurface.Length():F0} m/s");
                lastPhase = st.Phase;
            }
            if (touchdownFlies && double.IsNaN(handoverAt))
            {
                (handoverAt, handoverAlt, handoverRange) = (sim, alt, range);
                handoverProp = craft.PropellantMass;
                if (lastPlan != null)
                    (handoverPlanLitIn, handoverPlanBurn, handoverPlanEndProp) = (lastPlan.Coast, lastPlan.Sigma, plans[^1].EndProp);
                t.Info($"  t {sim,7:F2}  TOUCHDOWN TAKES OVER at {alt:F0} m over the catch point, {range:F0} m off, {vSurface.Length():F0} m/s");
            }
            if (touchdownFlies && engineOn)
            {
                if (double.IsNaN(ignSim))
                {
                    (ignSim, ignAlt, ignProp) = (sim, alt, craft.PropellantMass);
                    if (plans.Count > 0)
                        ignPlanEndProp = plans[^1].EndProp;
                }
                lastBurnSim = sim;
            }
            endProp = craft.PropellantMass;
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
            (lastV, haveV) = (vCci, true);

            if (sim >= nextSample)
            {
                nextSample = sim + (cs is "Track" or "Close" ? 0.1 : touchdownFlies || state.SixDofStandby || alt < 600.0 ? 0.5 : 5.0);
                string what = touchdownFlies ? state.Converging ? "6-DOF converging" : "6-DOF flying" : st.Phase != GuidanceWindow.OrbitalEntryPhase.Idle ? st.Phase.ToString() : $"landing {state.LandingPhase}";
                t.Info($"  t {sim,7:F2}  alt {alt,8:F1} m  off {range,7:F1} m  vz {vz,7:F2}  vh {vh,6:F2} m/s  tilt {tilt,5:F1} deg  throttle {(engineOn ? inputs.EngineThrottle : 0f),4:P0}  " +
                       $"catch {cs} dz {dz,6:F2} ey {ey,6:F2} ez {ez,6:F2}  {what}  [{Trim(touchdownFlies ? state.Error : st.Status)}]");
                if (cs is "Track" or "Close" or "Clamp" or "Hold" && Get(controller, "Forces") is { } forces)
                    t.Info($"  t {sim,7:F2}  TOWER SENSOR {Get(forces, "Status")}: rail {D(Get(forces, "RailPort")) / 1000.0:F0} / {D(Get(forces, "RailStbd")) / 1000.0:F0} kN, pad {D(Get(forces, "PadPort")) / 1000.0:F0} / {D(Get(forces, "PadStbd")) / 1000.0:F0} kN, other {D(Get(forces, "Other")) / 1000.0:F0} kN, contacts {Get(forces, "Contacts")}");
            }

            int shipParts = craft.Parts.Parts.Length, siteParts = site.IsDisposed ? 0 : site.Parts.Parts.Length;
            if (shipParts < shipParts0)
            {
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
            if (double.IsNaN(handoverAt) && sim > 60.0 && st.Phase == GuidanceWindow.OrbitalEntryPhase.Idle && !state.SixDofStandby && state.LandingPhase.ToString() is "Idle" or "Done")
            {
                endReason = "nothing flies: " + Trim(st.Status);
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
               $"states={(states.Length > 0 ? states : "-")} abort=\"{abortReason}\" ship_parts={shipParts0}->{shipEnd} site_parts={siteParts0}->{siteEnd} sim={F(sim)} wall={F(wall.Elapsed.TotalSeconds)}");

        // The ignition's slide: the least-squares slope of the promised ignition (sim clock) on the solve time, over the standby's plans (0: a fixed ignition, 1: one
        // that keeps its lead), over its last 10 s, and over the flying plans before the ignition; and the mean move of the ignition between consecutive plans.
        static (double Slope, double Move, int N) Slide(List<(double Solve, double Ign, double Sigma, double LitAt, double EndProp, bool Standby)> ps)
        {
            if (ps.Count < 3) return (double.NaN, double.NaN, ps.Count);
            double ms = ps.Average(p => p.Solve), mi = ps.Average(p => p.Ign), sxx = 0, sxy = 0, move = 0;
            for (int i = 0; i < ps.Count; i++)
            {
                sxx += (ps[i].Solve - ms) * (ps[i].Solve - ms);
                sxy += (ps[i].Solve - ms) * (ps[i].Ign - mi);
                if (i > 0) move += Math.Abs(ps[i].Ign - ps[i - 1].Ign);
            }
            return (sxx > 0 ? sxy / sxx : double.NaN, move / (ps.Count - 1), ps.Count);
        }
        var standbyPlans = plans.Where(p => p.Standby).ToList();
        double lastStandby = standbyPlans.Count > 0 ? standbyPlans[^1].Solve : double.NaN;
        var sAll = Slide(standbyPlans);
        var sLate = Slide(standbyPlans.Where(p => p.Solve >= lastStandby - 10.0).ToList());
        var sFly = Slide(plans.Where(p => !p.Standby && p.Ign > p.Solve).ToList());
        t.Info(FormattableString.Invariant(
            $"CATCH METRICS rule={handoverRule} handover_alt={F(handoverAlt)} handover_prop={F(handoverProp)} ho_plan_lit_in={F(handoverPlanLitIn)} ho_plan_burn={F(handoverPlanBurn)} ho_plan_end_prop={F(handoverPlanEndProp)} ") +
            FormattableString.Invariant(
            $"ign_alt={F(ignAlt)} ign_prop={F(ignProp)} ign_plan_end_prop={F(ignPlanEndProp)} burn_s={F(lastBurnSim - ignSim)} end_prop={F(endProp)} burned={F(handoverProp - endProp)} ") +
            FormattableString.Invariant(
            $"standby_plans={sAll.N} slide={F(sAll.Slope)} move={F(sAll.Move)} slide_last10={F(sLate.Slope)} move_last10={F(sLate.Move)} fly_plans={sFly.N} fly_slide={F(sFly.Slope)} fly_move={F(sFly.Move)}"));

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
