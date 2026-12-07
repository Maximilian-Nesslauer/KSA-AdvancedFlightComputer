using AdvancedFlightComputer.Features.AeroControl;
using AdvancedFlightComputer.Features.Guidance;
using AdvancedFlightComputer.Features.Ui.Logic;
using AdvancedFlightComputer.HarnessTests.Fixtures;
using AdvancedFlightComputer.HarnessTests.Framework;
using HeadlessHarness.Harness;
using KSA;

namespace AdvancedFlightComputer.HarnessTests;

// The aero sweep's timing (2026-12-07): the coarse table first, the fine one after, the fins last, and how well the estimate the
// band shows predicted each. On the player's 2stage_KSAero with KSAero's four fins, swept afresh on its own thread as a mode
// asks for it (TryStart). Reports the time to the first usable table, to the fine one and to the end, and the estimate's error
// against what each took, sampled every 50 ms. Then the look-ahead: the staging row that drops a stage was swept ahead, so the
// craft it drops finds its tables waiting. Skipped where the save or KSAero is missing.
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
            KsaAeroSweep.SweepProgress? ahead = KsaAeroSweep.SweepsOf(craft.Id, rows).FirstOrDefault(r => r.LookAhead);
            if (!t.Check("a look-ahead sweep was started for the staging", ahead != null))
                return;
            var aheadClock = System.Diagnostics.Stopwatch.StartNew();
            while (ahead!.Running && aheadClock.Elapsed.TotalSeconds < 120.0)
                Thread.Sleep(20);
            KsaAeroSweep.WriteLog();
            t.Info(FormattableString.Invariant($"look-ahead '{ahead.Tables}': {(ahead.Running ? "still running" : "done")}, coarse {ahead.BodyS:F1} s, fine {ahead.RefinedS:F1} s, all {ahead.ElapsedS:F1} s"));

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
            t.Check("the dropped craft's table is keyed to its live mesh", droppedAero?.MeshHash == KsaAeroSweep.LiveMeshHash(dropped));
            t.Check("the dropped craft has a table within a second of asking", adoptS < 1.0, FormattableString.Invariant($"{adoptS:F2} s"));
        }
        finally
        {
            PhysicsBubble._forceOffRails = railsBefore;
            TestSupport.DespawnNewVehicles(t.System, preexisting);
        }
    }
}
