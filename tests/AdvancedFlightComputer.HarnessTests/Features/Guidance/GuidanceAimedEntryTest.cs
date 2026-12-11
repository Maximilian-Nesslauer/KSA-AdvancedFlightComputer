using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.Reflection;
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

// Opt-in flight: DEORBIT ONLY with AIM AT SITE from an inclined parking orbit to a site off the ground track, then ORBITAL ENTRY from the coast to the hand-over. It measures what the aim promised against what the flight met: where the plan takes hold (the site's range and crossrange at the start drag, against the corridor) and how far off the site the entry hands over.
//
// WHY: with a moderate crossrange (300 km) the aimed burn got the entry's energy wrong (2026-12-06). The aim measured the site at the top of the air on the tangent great circle and the coast to the start of the air from a 2-D prediction; the real coast bends under the planet's turn and is flown banked, and the flight met the air 500-700 km off the aim, LOW ENERGY throughout.
//
// RUN WITH THE CRAFT'S CONTENT: run-headless.ps1 -ContentMods 'KSAero,KSAStarship' -Tests afc-guidance-aimed-entry -Vehicle '' -EnvVars 'AFC_AIMED_CROSS_M=300000'. AFC_AIMED_VEHICLE picks the craft (starship by default, any belly-flop craft on the player's Vehicles: flopper), KSAero's parts are needed for either.
//
// THE CASE: a circular AFC_AIMED_ALT_M (200 km) orbit at AFC_AIMED_INCL_DEG (30 deg). The site is where the orbit's ground track is AFC_AIMED_SITE_AHEAD_S (6000 s) from the start, moved AFC_AIMED_CROSS_M to the left of the track (negative: right). AIM CROSSRANGE MARGIN is AFC_AIMED_CROSS_MARGIN (1.1): the pass is taken if the craft can turn its crossrange out with that margin.
//
// THE FLIGHT: the aim runs as the console runs it (TryCaptureDeorbitRequest, PlanEntryBurn); the burn is then taken as impulsive: the craft is respawned on the burn's own orbit AFC_AIMED_LEAD_S (600 s) before the top of the air and ORBITAL ENTRY engaged from there. It flies at AFC_AIMED_COAST_PACE (10) times real time until the drag reaches 0.2 m/s^2, then at AFC_AIMED_PACE (2): the entry solves on its own thread against the wall clock. It ends when the entry hands the craft on (bellyflop or hold). The checks: the burn is planned, the site lies inside the corridor where the plan takes hold, and the hand-over is within AFC_AIMED_MISS_M (25 km) of where the entry aims it.
public sealed class GuidanceAimedEntryTest : AfcTest
{
    public override string Name => "afc-guidance-aimed-entry";
    public override bool OptIn => true;

    private const BindingFlags PrivateStatic = BindingFlags.NonPublic | BindingFlags.Static;
    private static string VehicleSave => Environment.GetEnvironmentVariable("AFC_AIMED_VEHICLE") is { Length: > 0 } name ? name : "starship";
    private const double StepS = 0.02;
    private const double SampleS = 20.0;
    private const double FlightTimeoutS = 4000.0;
    private const double AimTimeoutWallS = 300.0;
    /// <summary>How long ORBITAL ENTRY may take to measure the craft and engage, s (flown at real time).</summary>
    private const double EngageWaitS = 300.0;
    /// <summary>The drag the plan takes hold at (EntryConfig.PlanStartDrag), m/s^2.</summary>
    private const double StartDragMs2 = 0.5;

    private static double Env(string name, double fallback)
        => double.TryParse(Environment.GetEnvironmentVariable(name), NumberStyles.Float, CultureInfo.InvariantCulture, out double v) ? v : fallback;

    private static readonly ConcurrentQueue<string> GuidanceLines = new();

    private static void QueueGuidanceLine(Vehicle vehicle, string message) => GuidanceLines.Enqueue(message);

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        if (VehicleAutopilotState.Snapshot().Length != 0)
        {
            t.Skip("another craft holds guidance state.");
            return;
        }
        if (!(home.GetAtmosphereRadius() > home.MeanRadius))
        {
            t.Skip("the home body has no atmosphere");
            return;
        }

        double altitudeM = Env("AFC_AIMED_ALT_M", 200_000.0);
        double inclinationDeg = Env("AFC_AIMED_INCL_DEG", 30.0);
        double siteAheadS = Env("AFC_AIMED_SITE_AHEAD_S", 6000.0);
        double crossM = Env("AFC_AIMED_CROSS_M", 300_000.0);
        double crossMargin = Env("AFC_AIMED_CROSS_MARGIN", 1.1);
        double leadS = Env("AFC_AIMED_LEAD_S", 600.0);
        double coastPace = Math.Max(Env("AFC_AIMED_COAST_PACE", 10.0), 0.05);
        double pace = Math.Max(Env("AFC_AIMED_PACE", 2.0), 0.05);
        double missLimitM = Env("AFC_AIMED_MISS_M", 25_000.0);
        double aoaDeg = Env("AFC_AIMED_AOA_DEG", 60.0);

        FieldInfo ambient = typeof(GuidanceWindow).GetField("_s", PrivateStatic)!;
        object? previousAmbient = ambient.GetValue(null);
        Vehicle? previousFocus = Program.ControlledVehicle;
        bool previousModActive = GuidanceWindow.ModActive;
        bool previousEnabled = SharedVehicleHooks.GuidanceEnabled;
        using KsaeroScope aero = KsaeroScope.Apply();
        t.Info(aero.Status);
        if (!aero.Active)
        {
            t.Skip("the craft's aerodynamics are KSAero's: " + aero.Status);
            return;
        }
        Harmony harmony = new("com.maxi.afc.harnesstests.guidance.aimedentry");
        harmony.Patch(AccessTools.Method(typeof(GuidanceLog), nameof(GuidanceLog.Info)),
            prefix: new HarmonyMethod(typeof(GuidanceAimedEntryTest), nameof(QueueGuidanceLine)));
        GuidanceLines.Clear();
        SharedVehicleHooks.GuidanceEnabled = true;
        GuidanceWindow.SetModActive(true);
        SimDriver driver = t.Session.CreateDriver();
        driver.StepOrbits = true;
        HashSet<string> preexisting = TestSupport.CollectVehicleIds(t.System);
        bool railsBefore = PhysicsBubble._forceOffRails;
        Vehicle? parked = null, craft = null;
        try
        {
            driver.Step(StepS, 2);
            UniverseTime now = Universe.GetElapsedTime();
            Orbit parking = OrbitFixtures.InclinedEllipticalAt(home, altitudeM, altitudeM, inclinationDeg * Math.PI / 180.0, now);

            // ---- the site: on the ground track siteAheadS from now, crossM to its left ----
            var aimState = new VehicleAutopilotState();
            double tSite = now.Seconds() + siteAheadS;
            StateVectors over = parking.GetStateVectorsAt(new UniverseTime(tSite));
            double3 omega = home.GetAngularVelocityCci();
            double3 g = double3.Normalize(over.PositionCci);
            double3 vGround = over.VelocityCci - double3.Cross(omega, over.PositionCci);
            double3 heading = double3.Normalize(vGround - g * double3.Dot(vGround, g));
            double3 left = double3.Cross(g, heading);
            double c = crossM / home.MeanRadius;
            double3 want = double3.Normalize(g * Math.Cos(c) + left * Math.Sin(c));
            ambient.SetValue(null, aimState);
            double siteError = PlaceSite(aimState, home, want, siteAheadS);
            ambient.SetValue(null, previousAmbient);
            t.Info(FormattableString.Invariant(
                $"site {aimState.SiteLatDeg:F4} / {aimState.SiteLonDeg:F4} deg ({siteError * home.MeanRadius:F1} m from the wanted point): under the {altitudeM / 1000:F0} km, {inclinationDeg:F0} deg orbit's track in {siteAheadS:F0} s, {crossM / 1000:F0} km to its {(crossM >= 0 ? "left" : "right")}"));

            // ---- the aim, as the console runs it ----
            try
            {
                parked = GuidanceBoosterLandingTest.Spawn(VehicleSave, t.System, home, "HarnessAimedEntryParked", parking, doubleQuat.Identity, freshDesign: false);
            }
            catch (InvalidOperationException e)
            {
                t.Skip($"{VehicleSave}: {e.Message}");
                return;
            }
            catch (NullReferenceException e) when (e.Message.Contains("PartTemplate", StringComparison.Ordinal))
            {
                t.Skip($"{VehicleSave}: {e.Message}. The craft's parts are not loaded: run with -ContentMods 'KSAero,KSAStarship'.");
                return;
            }
            ActivateEngines(parked);
            Program.ControlledVehicle = parked;
            driver.Step(StepS, 2);
            VehicleAutopilotState aimed = VehicleAutopilotState.For(parked);
            CopySettings(aimState, aimed, crossMargin);
            aimed.LandingPhase = GuidanceWindow.LandingPhase.DeorbitPlanning;
            t.Info(FormattableString.Invariant(
                $"'{parked.Id}': {parked.TotalMass:F0} kg; DEORBIT ONLY to a {aimed.DeorbitEntryPeriapsisKm:F0} km periapsis, AIM AT SITE, AIM CROSSRANGE MARGIN {aimed.OrbitalEntryAimCrossMargin:F2}"));

            var wall = Stopwatch.StartNew();
            bool planned = false;
            while (wall.Elapsed.TotalSeconds < AimTimeoutWallS)
            {
                object? stepAmbient = ambient.GetValue(null);
                ambient.SetValue(null, aimed);
                try
                {
                    // An idle craft with no panel open is given no stage model by the step, so it is built here, as GuidanceAscentArgPeTest does.
                    if (aimed.StageModel == null)
                    {
                        aimed.StageModelDirty = true;
                        Method("RefreshStageModel").Invoke(null, [parked]);
                    }
                    if (!(bool)Method("TryCaptureDeorbitRequest").Invoke(null, [parked, parked.Orbit, home])!)
                    {
                        t.Fail("aim", "no usable engine model on the craft");
                        return;
                    }
                    planned = (bool)Method("PlanEntryBurn").Invoke(null, [parked, aimed.DeorbitRequest])!;
                }
                finally
                {
                    ambient.SetValue(null, stepAmbient);
                }
                while (GuidanceLines.TryDequeue(out string? line))
                    t.Info($"  aim | {line}");
                if (planned || aimed.LandingPhase == GuidanceWindow.LandingPhase.Done)
                    break;
                Thread.Sleep(50);
            }
            var aim = aimed.OrbitalEntry;
            if (!t.Check("the aimed deorbit burn is planned", planned && aimed.DeorbitPlan != null, aimed.LandingStatus))
            {
                t.Info($"RESULT aimed-entry vehicle={VehicleSave} cross_set_km={crossM / 1000:F0} planned=no status=\"{aimed.LandingStatus}\"");
                return;
            }
            DeorbitPlan plan = aimed.DeorbitPlan!;
            t.Info(FormattableString.Invariant(
                $"aimed: burn {plan.DeltaV.Length():F1} m/s in {plan.DepartureTime - now.Seconds():F0} s, top of the air in {plan.ArrivalTime - now.Seconds():F0} s; site {aim.AimStartRangeM / 1000:F0} km ahead where the plan takes hold (corridor {aim.AimShortM / 1000:F0}-{aim.AimLongM / 1000:F0}, aimed {aim.AimTargetM / 1000:F0}), crossrange {aim.AimCrossM / 1000:F1} km. {aimed.LandingStatus}"));
            double aimStartKm = aim.AimStartRangeM / 1000, aimCrossKm = aim.AimCrossM / 1000, aimShortKm = aim.AimShortM / 1000, aimLongKm = aim.AimLongM / 1000;

            // ---- the burn taken as impulsive: the empty world on to the lead before the top of the air, then the craft on the burn's orbit ----
            VehicleAutopilotState.Remove(parked);
            VehicleSpawner.Despawn(parked);
            parked = null;
            double spawnAt = Math.Max(plan.ArrivalTime - leadS, plan.DepartureTime + 1.0);
            while (driver.Elapsed.Seconds() < spawnAt - 5.0)
                driver.Step(Math.Min(5.0, spawnAt - driver.Elapsed.Seconds()));
            Orbit lowered = Orbit.CreateFromStateCci(home, new UniverseTime(plan.DepartureTime), plan.DeparturePosition, plan.DepartureVelocity, VehicleSpawner.OrbitLineColor);
            StateVectors at = lowered.GetStateVectorsAt(driver.Elapsed);
            Orbit here = Orbit.CreateFromStateCci(home, driver.Elapsed, at.PositionCci, at.VelocityCci, VehicleSpawner.OrbitLineColor);
            craft = GuidanceBoosterLandingTest.Spawn(VehicleSave, t.System, home, "HarnessAimedEntry", here, BellyFirst(home, at, aoaDeg), freshDesign: false);
            PhysicsBubble._forceOffRails = true;
            ActivateEngines(craft);
            VehicleCommandSink.ApplyPatches(harmony);
            GuidanceFeature.ApplyDriverPatches(harmony);
            Program.ControlledVehicle = craft;
            driver.Step(StepS, 2);
            VehicleAutopilotState state = VehicleAutopilotState.For(craft);
            CopySettings(aimState, state, crossMargin);
            state.OrbitalEntryBellyflopTouchdown = false;
            state.AutoStage = false;
            state.OrbitalEntry.StopPending = false;
            state.OrbitalEntry.EngagePending = true;
            t.Info(FormattableString.Invariant($"'{craft.Id}' on the burn's orbit {plan.ArrivalTime - driver.Elapsed.Seconds():F0} s before the top of the air; ORBITAL ENTRY engaged; pace {coastPace:F0}x in the coast, {pace:F1}x in the air"));

            Fly(t, craft, state, driver, home, ambient, coastPace, pace, missLimitM, crossM, aimStartKm, aimCrossKm, aimShortKm, aimLongKm);
        }
        finally
        {
            harmony.UnpatchAll(harmony.Id);
            GuidanceFeature.DisableDriver();
            SharedVehicleHooks.GuidanceEnabled = previousEnabled;
            GuidanceWindow.SetModActive(previousModActive);
            Program.ControlledVehicle = previousFocus;
            if (parked != null)
                VehicleAutopilotState.Remove(parked);
            if (craft != null)
                VehicleAutopilotState.Remove(craft);
            ambient.SetValue(null, previousAmbient);
            PhysicsBubble._forceOffRails = railsBefore;
            TestSupport.DespawnNewVehicles(t.System, preexisting);
        }
    }

    private static void Fly(TestContext t, Vehicle craft, VehicleAutopilotState state, SimDriver driver, IParentBody home, FieldInfo ambient,
                            double coastPace, double pace, double missLimitM, double crossSetM,
                            double aimStartKm, double aimCrossKm, double aimShortKm, double aimLongKm)
    {
        var wall = Stopwatch.StartNew();
        double sim = 0.0, paced = 0.0, nextSample = 0.0;
        GuidanceWindow.OrbitalEntryPhase lastPhase = GuidanceWindow.OrbitalEntryPhase.Idle;
        bool engaged = false, handedOver = false;
        // Where the plan takes hold (the drag first at StartDragMs2): the site's range and crossrange, and the corridor of the plan in force a little later (the first plan from the start).
        double startRange = double.NaN, startCross = double.NaN, startSpeed = double.NaN, startAlt = double.NaN, startAt = double.NaN;
        double corridorShort = double.NaN, corridorLong = double.NaN, corridorRange = double.NaN;
        double airS = 0.0, lowS = 0.0, highS = 0.0;
        double endRange = double.NaN, endCross = double.NaN, endMach = double.NaN, endAlt = double.NaN, endGround = double.NaN, endSpeed = double.NaN, terminal = double.NaN;
        string endPhase = "";

        while (sim < FlightTimeoutS)
        {
            try
            {
                driver.Step(StepS);
            }
            catch (NullReferenceException)
            {
                t.Info($"  t {sim,6:F1}  IMPACT");
                break;
            }
            sim += StepS;
            var st = state.OrbitalEntry;
            // Real time until the entry has its tables (it measures the craft against the wall clock), then the coast's pace until the air bites.
            paced += StepS / (!engaged ? 1.0 : st.DragMs2 < 0.2 ? coastPace : pace);
            double ahead = paced - wall.Elapsed.TotalSeconds;
            if (ahead > 0.002)
                Thread.Sleep(TimeSpan.FromSeconds(ahead));
            while (GuidanceLines.TryDequeue(out string? line))
                t.Info($"  t {sim,6:F1}  | {line}");

            object? stepAmbient = ambient.GetValue(null);
            ambient.SetValue(null, state);
            double3 up = (double3)Method("SiteDirCciAt").Invoke(null, [home, 0.0])!;
            ambient.SetValue(null, stepAmbient);
            double3 r = craft.Orbit.StateVectors.PositionCci;
            double height = r.Length() - home.MeanRadius;
            double ground = Math.Acos(Math.Clamp(double3.Dot(double3.Normalize(r), up), -1.0, 1.0)) * home.MeanRadius;

            if (st.Phase != lastPhase)
            {
                t.Info($"  t {sim,6:F1}  phase {lastPhase} -> {st.Phase} at Mach {st.Mach:F2}, {height / 1000:F1} km up, {ground / 1000:F1} km from the site");
                if (st.Phase == GuidanceWindow.OrbitalEntryPhase.Entry)
                    engaged = true;
                else if (engaged && lastPhase == GuidanceWindow.OrbitalEntryPhase.Entry)
                {
                    handedOver = st.Phase != GuidanceWindow.OrbitalEntryPhase.Idle;
                    (endRange, endCross, endMach, endAlt, endGround, endSpeed, terminal, endPhase) =
                        (st.RangeM, st.CrossrangeM, st.Mach, height, ground, st.SpeedMs, st.Bellyflop.TerminalRangeM, st.Phase.ToString());
                    t.Info($"  t {sim,6:F1}  HAND-OVER: {st.Status}");
                    break;
                }
                lastPhase = st.Phase;
            }
            if (engaged && double.IsNaN(startAt) && st.DragMs2 >= StartDragMs2)
            {
                (startRange, startCross, startSpeed, startAlt, startAt) = (st.RangeM, st.CrossrangeM, st.SpeedMs, height, sim);
                t.Info(FormattableString.Invariant(
                    $"  t {sim,6:F1}  THE PLAN TAKES HOLD: site {st.RangeM / 1000:F0} km ahead, {st.CrossrangeM / 1000:F1} km across ({ground / 1000:F0} km over the ground), {st.SpeedMs:F0} m/s, {height / 1000:F1} km up"));
            }
            // The corridor of the first plan from the start, at the start's energy.
            if (!double.IsNaN(startAt) && double.IsNaN(corridorShort) && sim > startAt + 10.0 && double.IsFinite(st.RangeShortM) && double.IsFinite(st.RangeLongM))
            {
                (corridorShort, corridorLong, corridorRange) = (st.RangeShortM, st.RangeLongM, st.RangeM);
                t.Info(FormattableString.Invariant($"  t {sim,6:F1}  corridor {st.RangeShortM / 1000:F0}-{st.RangeLongM / 1000:F0} km with the site {st.RangeM / 1000:F0} km ahead"));
            }
            if (!double.IsNaN(startAt))
            {
                airS += StepS;
                if (st.Reach < 0)
                    lowS += StepS;
                else if (st.Reach > 0)
                    highS += StepS;
            }
            if (sim >= nextSample)
            {
                nextSample += SampleS;
                t.Info(FormattableString.Invariant(
                    $"  t {sim,6:F1}  {st.Phase,-9} Mach {st.Mach,5:F2} {height / 1000,6:F1} km up, site {st.RangeM / 1000,7:F1} km ahead {st.CrossrangeM / 1000,6:F1} across ({ground / 1000:F0} over the ground)  drag {st.DragMs2,5:F2} m/s2  bank {st.Last.BankDeg,6:F1}  corridor {st.RangeShortM / 1000:F0}-{st.RangeLongM / 1000:F0}  reach {st.Reach}") +
                    (st.StatusWarn ? "  ! " + st.Status : ""));
            }
            if (!engaged && sim > EngageWaitS)
            {
                t.Fail("engage", $"orbital entry did not engage in {EngageWaitS:F0} s: {st.Status}");
                return;
            }
            if (height < 0.0)
                break;
        }
        while (GuidanceLines.TryDequeue(out string? line))
            t.Info($"  | {line}");

        double missM = Math.Sqrt(Math.Pow(endRange - (double.IsFinite(terminal) ? terminal : 0.0), 2) + endCross * endCross);
        t.Info(
            Inv($"RESULT aimed-entry vehicle={VehicleSave} cross_set_km={crossSetM / 1000:F0} aim_start_km={aimStartKm:F0} aim_cross_km={aimCrossKm:F1} aim_corridor_km={aimShortKm:F0}-{aimLongKm:F0} ") +
            Inv($"flown_start_km={startRange / 1000:F0} flown_cross_km={startCross / 1000:F1} start_speed_ms={startSpeed:F0} start_alt_km={startAlt / 1000:F1} ") +
            Inv($"flown_corridor_km={corridorShort / 1000:F0}-{corridorLong / 1000:F0} (site {corridorRange / 1000:F0}) low_energy_share={(airS > 0 ? lowS / airS : double.NaN):F2} high_energy_share={(airS > 0 ? highS / airS : double.NaN):F2} ") +
            Inv($"handover={endPhase} handover_range_km={endRange / 1000:F1} aim_fall_km={terminal / 1000:F1} handover_cross_km={endCross / 1000:F1} handover_ground_km={endGround / 1000:F1} handover_mach={endMach:F2} handover_v_ms={endSpeed:F0} handover_alt_km={endAlt / 1000:F1} miss_km={missM / 1000:F1} ") +
            Inv($"failed_steps={state.FailedSteps} sim_s={sim:F0} wall_s={wall.Elapsed.TotalSeconds:F0}"));

        t.Check("orbital entry engages", engaged, state.OrbitalEntry.Status);
        t.Check("no guidance step exceptions during entry", state.FailedSteps == 0, $"failed steps: {state.FailedSteps}");
        if (t.Check("the plan takes hold", !double.IsNaN(startAt), double.IsNaN(startAt) ? "the drag never reached the start" : Inv($"at {startAt:F0} s, {startAlt / 1000:F1} km up")))
            t.Check("the site lies inside the corridor where the plan takes hold",
                corridorRange >= corridorShort && corridorRange <= corridorLong,
                FormattableString.Invariant($"site {corridorRange / 1000:F0} km ahead, corridor {corridorShort / 1000:F0}-{corridorLong / 1000:F0}; the aim said {aimStartKm:F0} in {aimShortKm:F0}-{aimLongKm:F0}"));
        if (t.Check("the entry hands over", handedOver, state.OrbitalEntry.Status))
            t.Check($"the hand-over is within {missLimitM / 1000:F0} km of where the entry aims it", missM <= missLimitM,
                FormattableString.Invariant($"{endRange / 1000:F1} km to go against an aimed fall of {terminal / 1000:F1}, {endCross / 1000:F1} km across"));
    }

    /// <summary>The site's latitude and longitude that put it at <paramref name="want"/> (CCI) in <paramref name="dt"/> s. The body turns about CCI Z, so the latitude is read off directly and the longitude is the angle the site at 0/0 must be turned by; a few Gauss-Newton steps on SiteDirCciAt take out what that leaves. The angle left, rad.</summary>
    private static double PlaceSite(VehicleAutopilotState s, IParentBody home, double3 want, double dt)
    {
        double3 Site() => (double3)Method("SiteDirCciAt").Invoke(null, [home, dt])!;
        s.SiteLatDeg = 0.0;
        s.SiteLonDeg = 0.0;
        double3 zero = Site();
        s.SiteLatDeg = Math.Asin(Math.Clamp(want.Z, -1.0, 1.0)) * 180.0 / Math.PI;
        s.SiteLonDeg = LandingSiteFile.NormalizeLonDeg((Math.Atan2(want.Y, want.X) - Math.Atan2(zero.Y, zero.X)) * 180.0 / Math.PI);
        for (int it = 0; it < 4; it++)
        {
            double3 s0 = Site();
            double3 e = want - s0;
            if (e.Length() < 1e-10)
                break;
            const double h = 1e-5;
            s.SiteLatDeg += h;
            double3 dLat = (Site() - s0) / h;
            s.SiteLatDeg -= h;
            s.SiteLonDeg += h;
            double3 dLon = (Site() - s0) / h;
            s.SiteLonDeg -= h;
            double a11 = double3.Dot(dLat, dLat), a12 = double3.Dot(dLat, dLon), a22 = double3.Dot(dLon, dLon);
            double b1 = double3.Dot(dLat, e), b2 = double3.Dot(dLon, e);
            double det = a11 * a22 - a12 * a12;
            if (Math.Abs(det) < 1e-30)
                break;
            s.SiteLatDeg += (a22 * b1 - a12 * b2) / det;
            s.SiteLonDeg += (a11 * b2 - a12 * b1) / det;
        }
        return Math.Acos(Math.Clamp(double3.Dot(Site(), want), -1.0, 1.0));
    }

    private static void CopySettings(VehicleAutopilotState from, VehicleAutopilotState to, double crossMargin)
    {
        to.SiteLatDeg = from.SiteLatDeg;
        to.SiteLonDeg = from.SiteLonDeg;
        to.DeorbitOnly = true;
        to.OrbitalEntryAimDeorbit = true;
        to.OrbitalEntryAimCrossMargin = crossMargin;
        to.OrbitalEntryBellyflop = true;
        to.OrbitalEntryFlip = true;
        to.EntryLogging = true;
    }

    private static void ActivateEngines(Vehicle craft)
    {
        foreach (EngineController engine in craft.Parts.Modules.Get<EngineController>())
            if (!engine.IsActive)
                engine.SetIsActive(craft, true);
        craft.Parts.RecomputeTotalFillFraction();
        craft.UpdateAfterPartTreeModification();
    }

    /// <summary>Belly first at <paramref name="aoaDeg"/> from nose-first to the air (the planet's turn taken out), the belly axis (+Z) to the air, as GuidanceFlopperEntryTest starts its craft; the entry turns it from there in the coast.</summary>
    private static doubleQuat BellyFirst(IParentBody home, StateVectors at, double aoaDeg)
    {
        double3 r = at.PositionCci;
        double3 up = double3.Normalize(r);
        double3 vHat = double3.Normalize(at.VelocityCci - double3.Cross(home.GetAngularVelocityCci(), r));
        double alpha = aoaDeg * Math.PI / 180.0;
        double3 lift = double3.Normalize(up - vHat * double3.Dot(up, vHat));
        double3 nose = double3.Normalize(vHat * Math.Cos(alpha) + lift * Math.Sin(alpha));
        double3 belly = double3.Normalize(vHat * Math.Sin(alpha) - lift * Math.Cos(alpha));
        double3 span = double3.Cross(belly, nose);
        doubleQuat body2Cci = doubleQuat.CreateFromRotationMatrix(new double4x4(
            nose.X, nose.Y, nose.Z, 0.0,
            span.X, span.Y, span.Z, 0.0,
            belly.X, belly.Y, belly.Z, 0.0,
            0.0, 0.0, 0.0, 1.0));
        return doubleQuat.Concatenate(body2Cci, home.GetCci2Cce());
    }

    private static string Inv(FormattableString text) => FormattableString.Invariant(text);

    private static MethodInfo Method(string name) =>
        typeof(GuidanceWindow).GetMethod(name, PrivateStatic)
        ?? throw new MissingMethodException(nameof(GuidanceWindow), name);
}
