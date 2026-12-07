using AdvancedFlightComputer.Features.AeroControl;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.Guidance.Numerics.Flight;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// The aero sweep's timing (2026-12-07): the coarse table first, the fine one after, the fins last, and how well the estimate the
// band shows predicted each. On the player's 2stage_KSAero with KSAero's four fins, swept afresh on its own thread as a mode
// asks for it (TryStart). Reports the time to the first usable table, to the fine one and to the end, and the estimate's error
// against what each took, sampled every 50 ms. Then the look-ahead: the staging row that drops a stage was swept ahead, so the
// craft it drops (the finned first stage, rooted at its interstage) and the craft that stays (the upper stage, which keeps the
// vehicle's root) find their tables waiting; both are checked against a fresh sweep of the craft as separated. Skipped where the
// save or KSAero is missing.
public sealed class GuidanceAeroSweepTimingTest : AfcTest
{
    public override string Name => "afc-guidance-aero-sweep-timing";

    private const string Save = "2stage_KSAero";
    private const double LimitS = 420.0;

    private readonly record struct Sample(double T, double Coarse, double Refined, double All, AeroSweepEta.Phase Phase, double BandS);

    protected override void Execute(TestContext t)
    {
        if (!TestWorld.RequireHome(t, out IParentBody home))
            return;
        using KsaeroScope ksaero = KsaeroScope.Apply();
        if (!ksaero.Active)
        {
            t.Skip($"KSAero is not loaded ({ksaero.Status}).");
            return;
        }

        SimDriver driver = t.Session.CreateDriver();
        HashSet<string> preexisting = TestSupport.CollectVehicleIds(t.System);
        bool railsBefore = PhysicsBubble._forceOffRails;
        try
        {
            Vehicle craft;
            try
            {
                craft = VehicleSpawner.SpawnFromSave(Save, t.System, home, "HarnessAeroTiming",
                    OrbitFixtures.CircularAt(home, 500_000.0, driver.Elapsed));
            }
            catch (InvalidOperationException e)
            {
                t.Skip($"{Save}: {e.Message}");
                return;
            }
            PhysicsBubble._forceOffRails = true;
            driver.Step(0.05, 10);
            KsaAeroSweep.ClearCache();

            var clock = System.Diagnostics.Stopwatch.StartNew();
            if (!t.Check("a fresh sweep starts", KsaAeroSweep.TryStart(craft, home, Universe.GetElapsedSeconds(), out KsaAeroSweep.Job job, out string error, fresh: true), error))
                return;
            var rows = new List<KsaAeroSweep.SweepProgress>();
            KsaAeroSweep.SweepProgress? row = KsaAeroSweep.SweepsOf(craft.Id, rows).FirstOrDefault(r => !r.Cached && !r.LookAhead);
            if (!t.Check("the sweep has a status row", row != null))
                return;

            var samples = new List<Sample>();
            double coarseAt = double.NaN, fineAt = double.NaN, allAt = double.NaN;
            KsaAeroSweep.Result? first = null;
            double lastSample = -1.0;
            while (clock.Elapsed.TotalSeconds < LimitS)
            {
                double now = clock.Elapsed.TotalSeconds;
                if (now - lastSample >= 0.05)
                {
                    lastSample = now;
                    (double c, double r, double a) = row!.Remaining();
                    (double bandS, AeroSweepEta.Phase phase) = KsaAeroSweep.AeroDataStatus(craft);
                    samples.Add(new Sample(now, c, r, a, phase, bandS));
                }
                if (double.IsNaN(coarseAt) && job.Done)
                {
                    coarseAt = now;
                    job.TryTake(out first, out string takeError);
                    t.Check("the first table is usable", first?.BodyAero != null && first.Table != null && first.BellyBodyAero != null, takeError);
                    t.Info($"first table: {first?.Pass} on {first?.Grids} grids, {first?.MachGrid.Length} Mach rows, {first?.AlphaGridDeg.Length} alphas");
                }
                if (first != null && double.IsNaN(fineAt) && KsaAeroSweep.Latest(first).Pass == KsaAeroSweep.SweepPass.Fine)
                    fineAt = now;
                if (job.Finished)
                {
                    allAt = now;
                    break;
                }
                Thread.Sleep(5);
            }
            KsaAeroSweep.WriteLog();
            if (!t.Check($"the sweep ends inside {LimitS:F0} s", double.IsFinite(allAt)))
                return;

            KsaAeroSweep.Result? fine = KsaAeroSweep.Latest(first);
            t.Info(FormattableString.Invariant($"TIMING first usable table {coarseAt:F1} s, fine table {fineAt:F1} s, all tables {allAt:F1} s (row: coarse {row!.BodyS:F1} s, fine {row.RefinedS:F1} s)"));
            t.Info($"fine result: {fine?.Pass} on {fine?.Grids}, {fine?.MachGrid.Length} Mach rows, {fine?.Surfaces.Length} fin tables");
            t.Check("the first table is the coarse one, and is followed to the fine one", first?.Pass == KsaAeroSweep.SweepPass.Coarse && fine?.Pass == KsaAeroSweep.SweepPass.Fine);
            t.Check("the fins arrive in the table the craft took first, through Latest", fine?.Surfaces.Length == 4 && first?.Surfaces.Length == 4);
            t.Check("the first usable table comes well before the end", coarseAt < 0.6 * allAt, FormattableString.Invariant($"{coarseAt:F1} of {allAt:F1} s"));
            t.Check("the coarse table reads like the fine one at Mach 0.4 engine first",
                first != null && fine != null && Math.Abs(first.Table.Cd(0.4, 0.05) - fine.Table.Cd(0.4, 0.05)) < 0.02 * Math.Abs(fine.Table.Cd(0.4, 0.05)) + 1e-6,
                FormattableString.Invariant($"{first?.Table.Cd(0.4, 0.05):F4} against {fine?.Table.Cd(0.4, 0.05):F4}"));

            // THE ESTIMATE against what each milestone took, at fractions of its time.
            string Accuracy(string what, double actual, Func<Sample, double> predicted)
            {
                var parts = new List<string>();
                double worstAfterQuarter = 0.0;
                foreach (double frac in new[] { 0.05, 0.1, 0.25, 0.5, 0.75, 0.9 })
                {
                    double at = frac * actual;
                    Sample s = samples.LastOrDefault(x => x.T <= at);
                    if (s.T <= 0.0 && frac > 0.05)
                        continue;
                    double truth = actual - s.T, guess = predicted(s);
                    double err = double.IsFinite(guess) ? (guess - truth) / Math.Max(truth, 1e-3) : double.NaN;
                    if (frac >= 0.25 && double.IsFinite(err))
                        worstAfterQuarter = Math.Max(worstAfterQuarter, Math.Abs(err));
                    parts.Add(FormattableString.Invariant($"{frac * 100:0}%: {guess:F1} s for {truth:F1} s ({err * 100:+0;-0} %)"));
                }
                t.Info($"ETA {what}: " + string.Join(", ", parts));
                return FormattableString.Invariant($"{worstAfterQuarter * 100:F0}");
            }
            string coarseWorst = Accuracy("to the first table", coarseAt, s => s.Coarse);
            string fineWorst = Accuracy("to the fine table", fineAt, s => s.Refined);
            string allWorst = Accuracy("to all tables", allAt, s => s.All);
            t.Info($"ETA worst error from a quarter of the way: first table {coarseWorst} %, fine {fineWorst} %, all {allWorst} %");
            Sample mid = samples.LastOrDefault(x => x.T <= 0.5 * allAt);
            t.Check("halfway through, the estimate of the whole is within a factor of two",
                double.IsFinite(mid.All) && mid.All > 0.5 * (allAt - mid.T) && mid.All < 2.0 * (allAt - mid.T),
                FormattableString.Invariant($"{mid.All:F1} s for {allAt - mid.T:F1} s"));
            t.Check("the band waits for the first table only while there is none, then says what the craft flies",
                samples.Where(s => s.T > coarseAt + 0.2 && s.T < allAt - 0.2).All(s => s.Phase is AeroSweepEta.Phase.Refining or AeroSweepEta.Phase.Surfaces)
                && samples.Where(s => s.T < coarseAt - 0.2).All(s => s.Phase == AeroSweepEta.Phase.Generating));
            t.Check("the band is gone once the sweep has ended", KsaAeroSweep.AeroDataStatus(craft).Phase == AeroSweepEta.Phase.None);

            // THE LOOK-AHEAD: the row that drops a stage was swept ahead when the sweep was asked for. A second ask (not fresh) starts it if the fresh one did not.
            KsaAeroSweep.TryStart(craft, home, Universe.GetElapsedSeconds(), out _, out _);
            List<KsaAeroSweep.SweepProgress> aheads = KsaAeroSweep.SweepsOf(craft.Id, rows).Where(r => r.LookAhead).ToList();
            if (!t.Check("a look-ahead sweep was started for the staging", aheads.Count > 0))
                return;
            t.Check("the craft that stays is swept ahead too", aheads.Any(r => r.Tables.Contains("(STAYS)")), string.Join(" | ", aheads.Select(r => r.Tables)));
            var aheadClock = System.Diagnostics.Stopwatch.StartNew();
            while (aheads.Any(r => r.Running) && aheadClock.Elapsed.TotalSeconds < 240.0)
                Thread.Sleep(20);
            KsaAeroSweep.WriteLog();
            foreach (KsaAeroSweep.SweepProgress ahead in aheads)
                t.Info(FormattableString.Invariant($"look-ahead '{ahead.Tables}': {(ahead.Running ? "still running" : "done")}, coarse {ahead.BodyS:F1} s, fine {ahead.RefinedS:F1} s, all {ahead.ElapsedS:F1} s"));

            // The shapes the look-ahead gathers for the first separating row's pieces, gathered again here, to set against the separated craft's own after staging: a pose or frame error shows here, a meshing difference (KsaBoosterAeroMesh.MarkSurfaceMeshing) only in the tables below.
            var predicted = new Dictionary<uint, KSA.Aero.AeroMeshSource>();
            {
                ReadOnlySpan<Sequence> sequences = craft.Parts.SequenceList.Sequences;
                var roots = new List<Part>();
                for (int i = 0; i < sequences.Length && predicted.Count == 0; i++)
                {
                    if (sequences[i].Activated || sequences[i].Parts.IsEmpty)
                        continue;
                    GuidanceWindow.SequenceRoots(sequences[i], roots);
                    foreach (Part root in roots)
                    {
                        HashSet<Part> parts = GuidanceWindow.PartsLeavingWith(craft, root, i);
                        if (parts.Count > 0 && !parts.Contains(craft.Parts.Root)
                            && KsaBoosterAeroMesh.TryGather(root, parts, out KSA.Aero.AeroMeshSource? source, out _, out _))
                            predicted[root.InstanceId] = source!;
                    }
                }
            }

            HashSet<string> beforeStaging = TestSupport.CollectVehicleIds(t.System);
            Vehicle? dropped = null;
            for (int k = 0; k < 4 && dropped == null; k++)
            {
                craft.Parts.SequenceList.ActivateNextSequence(craft);
                driver.Step(0.05, 10);
                for (int i = 0; i < t.System.Count && dropped == null; i++)
                    if (t.System.GetIndex(i) is Vehicle v && v is not KittenEva && !ReferenceEquals(v, craft) && !beforeStaging.Contains(v.Id))
                        dropped = v;
            }
            if (!t.Check("a staging drops a craft", dropped != null))
                return;
            driver.Step(0.05, 4);
            if (predicted.TryGetValue(dropped!.Parts.Root.InstanceId, out KSA.Aero.AeroMeshSource? before) && dropped.Parts.AwaitAerodynamics()?.Source is { } after)
                t.Info("dropped mesh, predicted against separated: " + CompareSources(before, after));
            var adoptClock = System.Diagnostics.Stopwatch.StartNew();
            bool started = KsaAeroSweep.TryStart(dropped!, home, Universe.GetElapsedSeconds(), out KsaAeroSweep.Job droppedJob, out string droppedError);
            while (started && !droppedJob.Done && adoptClock.Elapsed.TotalSeconds < 120.0)
                Thread.Sleep(5);
            double adoptS = adoptClock.Elapsed.TotalSeconds;
            KsaAeroSweep.Result? droppedAero = null;
            if (started)
                droppedJob.TryTake(out droppedAero, out droppedError);
            KsaAeroSweep.WriteLog();
            List<KsaAeroSweep.SweepProgress> droppedRows = KsaAeroSweep.SweepsOf(dropped!.Id, rows).ToList();
            bool adopted = droppedRows.Any(r => r.Tables.Contains("ADOPTED"));
            t.Info(FormattableString.Invariant($"LOOKAHEAD dropped '{dropped.Id}': first table in {adoptS * 1000.0:F0} ms after its first ask, {(adopted ? "from the look-ahead" : "swept afresh")}; rows: {string.Join(" | ", droppedRows.Select(r => r.Tables))}"));
            t.Check("the dropped craft's first table comes from the look-ahead", adopted && droppedAero?.BodyAero != null, droppedError);
            t.Check("the dropped craft has a table within a second of asking", adoptS < 1.0, FormattableString.Invariant($"{adoptS:F2} s"));
            t.Info($"dropped craft: {(droppedRows.Any(r => r.Backed) ? "has control surfaces, its own sweep runs behind the adopted tables" : "no control surfaces")}");

            // THE TABLES THEMSELVES, against a sweep of the separated craft as it is (2026-12-07 review: the hash check above could not fail, and nothing compared the forces or the moments moved from the look-ahead's reference point to the live craft's centre of mass). Dimensional, so a different reference box cannot hide or fake a difference; the moment's difference over the force is a lever arm, metres, which is what a frame or centre-of-mass error would show as.
            CompareWithFresh(t, "dropped", dropped, home, droppedAero);

            // THE CRAFT THAT STAYS: the stack object, its parts now the upper stage's, adopts the look-ahead swept in the frame it keeps.
            bool keptStarted = KsaAeroSweep.TryStart(craft, home, Universe.GetElapsedSeconds(), out KsaAeroSweep.Job keptJob, out string keptError);
            for (int k = 0; k < 40 && !keptStarted && keptError == KsaAeroSweep.RebuildingError; k++)
            {
                driver.Step(0.05, 1);
                keptStarted = KsaAeroSweep.TryStart(craft, home, Universe.GetElapsedSeconds(), out keptJob, out keptError);
            }
            var keptClock = System.Diagnostics.Stopwatch.StartNew();
            while (keptStarted && !keptJob.Done && keptClock.Elapsed.TotalSeconds < 120.0)
                Thread.Sleep(5);
            KsaAeroSweep.Result? keptAero = null;
            if (keptStarted)
                keptJob.TryTake(out keptAero, out keptError);
            KsaAeroSweep.WriteLog();
            List<KsaAeroSweep.SweepProgress> keptRows = KsaAeroSweep.SweepsOf(craft.Id, rows).ToList();
            t.Info(FormattableString.Invariant($"LOOKAHEAD kept '{craft.Id}': first table in {keptClock.Elapsed.TotalMilliseconds:F0} ms; rows: {string.Join(" | ", keptRows.Take(4).Select(r => r.Tables))}"));
            t.Check("the craft that stays takes the look-ahead swept for it", keptRows.Any(r => r.Tables.Contains("(STAYS)") && r.Tables.Contains("ADOPTED")) && keptAero?.BodyAero != null, keptError);
            CompareWithFresh(t, "kept", craft, home, keptAero);
        }
        finally
        {
            PhysicsBubble._forceOffRails = railsBefore;
            TestSupport.DespawnNewVehicles(t.System, preexisting);
        }
    }

    /// <summary>Two mesh sources shape by shape (as GuidanceBoosterAeroMeshTest.SameColliders): part names, shape counts, and the worst position and orientation difference, with the part it is on.</summary>
    private static string CompareSources(KSA.Aero.AeroMeshSource a, KSA.Aero.AeroMeshSource b)
    {
        bool names = a.PartNames.SequenceEqual(b.PartNames);
        if (a.Shapes.Count != b.Shapes.Count)
            return $"names {(names ? "equal" : "differ")}, shapes {a.Shapes.Count} against {b.Shapes.Count}; parts {string.Join(",", a.PartNames)} | {string.Join(",", b.PartNames)}";
        double worstPos = 0.0, worstAngle = 0.0;
        string worstPart = "";
        int differ = 0;
        for (int i = 0; i < a.Shapes.Count; i++)
        {
            KSA.Aero.AeroShape l = a.Shapes.Shapes[i], r = b.Shapes.Shapes[i];
            double pos = System.Numerics.Vector3.Distance(l.Position, r.Position);
            double angle = 2.0 * Math.Acos(Math.Min(1.0, Math.Abs(System.Numerics.Quaternion.Dot(l.Orientation, r.Orientation)))) * 180.0 / Math.PI;
            if (pos > 1e-3 || angle > 0.05)
                differ++;
            if (pos + angle * 0.01 > worstPos + worstAngle * 0.01)
            {
                worstPos = pos;
                worstAngle = angle;
                int part = a.Shapes.SourcePartIndices[i];
                worstPart = part >= 0 && part < a.PartNames.Length ? a.PartNames[part] : "?";
            }
        }
        return FormattableString.Invariant($"names {(names ? "equal" : "differ")}, {a.Shapes.Count} shapes, {differ} off by more than 1 mm or 0.05 deg; worst {worstPos:F4} m, {worstAngle:F3} deg on {worstPart}");
    }

    /// <summary>
    /// The adopted look-ahead tables of <paramref name="vehicle"/> against its body swept now, inline (KsaAeroSweep.TryBuildBody): the
    /// tail-first and nose-first body-axis force and moment at a few points, dimensional (coefficient times the reference area, and the
    /// length for moments). Forces to 5 %; moments to a lever arm of 0.5 m (the moment's difference over the force there), which a frame
    /// or a centre of mass moved wrongly would far exceed.
    /// </summary>
    private static void CompareWithFresh(TestContext t, string what, Vehicle vehicle, IParentBody home, KsaAeroSweep.Result? adopted)
    {
        if (adopted == null)
        {
            t.Check($"{what}: an adopted table to compare", false);
            return;
        }
        adopted = KsaAeroSweep.Latest(adopted);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        if (!t.Check($"{what}: a fresh body sweep of the separated craft", KsaAeroSweep.TryBuildBody(vehicle, home, Universe.GetElapsedSeconds(), adopted.BellySide, out KsaAeroSweep.Result fresh, out string error), error))
            return;
        KsaAeroSweep.WriteLog();
        t.Info(FormattableString.Invariant($"{what}: fresh body sweep {clock.Elapsed.TotalSeconds:F1} s; adopted {adopted.Pass} S {adopted.ReferenceArea:F2} m^2 L {adopted.ReferenceLength:F2} m CoM {adopted.BodyMomentComAsmb.X:F2},{adopted.BodyMomentComAsmb.Y:F2},{adopted.BodyMomentComAsmb.Z:F2}; fresh S {fresh.ReferenceArea:F2} m^2 L {fresh.ReferenceLength:F2} m CoM {fresh.BodyMomentComAsmb.X:F2},{fresh.BodyMomentComAsmb.Y:F2},{fresh.BodyMomentComAsmb.Z:F2}"));

        double worstForce = 0.0, worstArm = 0.0;
        var lines = new List<string>();
        void At(string set, BodyAeroTable? fa, BodyAeroTable? ma, BodyAeroTable? ff, BodyAeroTable? mf, double mach, double aDeg, double bDeg)
        {
            if (fa == null || ff == null)
                return;
            double a = aDeg * Math.PI / 180.0, b = bDeg * Math.PI / 180.0;
            fa.Coefficients(mach, a, b, out double ax, out double ay, out double az);
            ff.Coefficients(mach, a, b, out double fx, out double fy, out double fz);
            var forceA = new Brutal.Numerics.double3(ax, ay, az) * adopted.ReferenceArea;
            var forceF = new Brutal.Numerics.double3(fx, fy, fz) * fresh.ReferenceArea;
            double force = Math.Max(forceF.Length(), 1e-9);
            double forceErr = (forceA - forceF).Length() / force;
            double arm = double.NaN;
            if (ma != null && mf != null)
            {
                ma.Coefficients(mach, a, b, out double mx, out double my, out double mz);
                mf.Coefficients(mach, a, b, out double nx, out double ny, out double nz);
                var momentA = new Brutal.Numerics.double3(mx, my, mz) * (adopted.ReferenceArea * adopted.ReferenceLength);
                var momentF = new Brutal.Numerics.double3(nx, ny, nz) * (fresh.ReferenceArea * fresh.ReferenceLength);
                arm = (momentA - momentF).Length() / force;
                worstArm = Math.Max(worstArm, arm);
            }
            worstForce = Math.Max(worstForce, forceErr);
            string vectors = aDeg == 0.0 && bDeg == 0.0 && mach < 1.0
                ? FormattableString.Invariant($" (F {forceA.X:F2},{forceA.Y:F2},{forceA.Z:F2} against {forceF.X:F2},{forceF.Y:F2},{forceF.Z:F2} m^2)") : "";
            lines.Add(FormattableString.Invariant($"{set} M{mach:0.0} a{aDeg:0} b{bDeg:0}: F {forceErr * 100:F2} %, arm {arm:F3} m{vectors}"));
        }
        foreach (double mach in new[] { 0.4, 1.5 })
        {
            foreach ((double aDeg, double bDeg) in new[] { (0.0, 0.0), (5.0, 0.0), (0.0, 8.0), (12.0, 12.0) })
            {
                At("tail", adopted.BodyAero, adopted.BodyMoment, fresh.BodyAero, fresh.BodyMoment, mach, aDeg, bDeg);
                At("nose", adopted.NoseBodyAero, adopted.NoseBodyMoment, fresh.NoseBodyAero, fresh.NoseBodyMoment, mach, aDeg, bDeg);
            }
        }
        double cdA = adopted.Table.Cd(0.4, 0.1) * adopted.ReferenceArea, cdF = fresh.Table.Cd(0.4, 0.1) * fresh.ReferenceArea;
        t.Info($"{what}: adopted against fresh: " + string.Join("; ", lines));
        t.Info(FormattableString.Invariant($"{what}: roll-averaged CdS at M0.4 a0.1: {cdA:F3} against {cdF:F3} m^2; damping {adopted.RotDampCoeff.X:F3},{adopted.RotDampCoeff.Y:F3},{adopted.RotDampCoeff.Z:F3} against {fresh.RotDampCoeff.X:F3},{fresh.RotDampCoeff.Y:F3},{fresh.RotDampCoeff.Z:F3}"));
        t.Check($"{what}: the adopted forces match a fresh sweep of the separated craft to 5 %", lines.Count > 0 && worstForce < 0.05, FormattableString.Invariant($"worst {worstForce * 100:F2} %"));
        t.Check($"{what}: the adopted moments match it to a lever arm of 0.5 m", lines.Count > 0 && worstArm < 0.5, FormattableString.Invariant($"worst {worstArm:F3} m"));
    }
}
