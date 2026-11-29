using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-replay: THE 2026-11-28 CATCH FLIGHTS REPLAYED through the new hand-over rule and the catch corridor, on KSAStarship's own catch file.
/// <para>
/// The corridor is the one KSAStarship's Bundle writes (tests/fixtures/ksastarship, read by AFC's parser) with its eight keep-out boxes placed as the tower stood in
/// the save (KsaStarshipCatchFixture); the craft is the --catch Starship model (one sea-level Raptor, drag-only belly air, RCS and flaps 3 MN m). The tracks are the
/// standby's own logged states (navbox-logs plan.csv, node 0 of every published standby plan, about 1 s apart from 2 km down to the hand-over): what bellyflop
/// flew, which does not depend on the standby, so the hand-over rule can be replayed on them exactly up to the hand-over.
/// </para>
/// <para>
/// Each track is replayed twice. OLD: the standby plans with no corridor and the hand-over is the rule before this branch (min of ignition less 5 s, bellyflop's
/// ground less 12 s, the plan turning away), as flown. NEW: the standby plans inside the tightened corridor and the hand-over is CatchApproachRules.HandoverDue with
/// the margin tracker. The standby is re-solved warm at every logged state as Ksa6DofGuidance.Track does (the last plan resampled onto the shortened coast, shifted
/// onto the state, a few iterations), cold only at its first state. At the hand-over the flown plan (the corridor untightened) is converged from the standby's and
/// sampled every 0.25 s against the funnel, the capture box, the raw boxes (a hull capsule) and the upright window; then it is re-solved warm along itself every
/// 0.5 s to its ignition, to show whether the ignition still slides later (the 2026-11-28 complaint: it flips and burns way too late).
/// </para>
/// Variants: the 20:56 flight as flown (aim short 200, from the tower's side), the 21:13 flight (aim short 0), the 21:13 track moved 150 m past the catch along
/// the open side (the overfly aim, nose both ways), the 20:56 track turned to come straight over the tower, and the 21:13 track on a three-engine landing group.
/// A track with no catch at all (a ground landing) is checked to hand over by exactly the old rule.
/// <para>
/// The standby starts at the first logged state under 1250 m (--start-m): from 2 km this drag-only model's cold solve flips early to line the craft up and lights
/// near 1 km, and the warm re-solves keep it there (--from-top shows it). Diagnostics: --case N, --families fuekm (CatchCorridorCheck), --boxes a,b (only the boxes
/// named), --full-shift (the warm re-solves shift the reference's end too, as before keepEnd), --cold-each (the standby also restarted cold at every state, the
/// cheaper plan kept), --warm-its N, --dump-step N (the standby plan node by node), --cold-probe (cold solves from three states of each flight), --catch-file path.
/// </para>
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const double LeadS = 5.0, ImpactLeadS = 12.0, TurnAwayDeg = 5.0, TurnAwayLeadS = 1.0;
    private const int ReplayNodes = 25, ReplayCoastIntervals = 10;
    // The craft's dry mass in the logs (stage model 95.1 -> 86.2 t; 8.9 t of propellant at the hand-overs).
    private const double DryKg = 86_200.0;

    private sealed class StandbyStep
    {
        public double T, Z, Coast, Burn, IgnitionT, IgnitionZ, Due, Gate, Worst;
        public bool Ready, MarginLow;
        public string Family = "", Reason = "";
        public CatchExcess Excess = CatchExcess.None;
    }

    private sealed class Replayed
    {
        public string Label = "";
        public bool Corridor;
        public List<StandbyStep> Steps = [];
        public int HandoverAt = -1;
        public double HandoverT = double.NaN, HandoverZ = double.NaN, DueT = double.NaN, DueZ = double.NaN;
        public string Reason = "none";
        public bool OldRuleAgrees = true;
        // The flown plan from the hand-over.
        public bool FlownConverged;
        public double FlownCoast, FlownBurn, FlownIgnitionZ, Propellant, FunnelOverM, CaptureOverM, HullIntoBoxesM, UprightOverDeg, LowTiltDeg, EndSpeedMs, EndMissM, Gate;
        public string HullBox = "";
        public CatchExcess Excess = CatchExcess.None;
        // The re-solves along the flown plan to its ignition.
        public double IgnitionDriftS = double.NaN, IgnitionFirstT = double.NaN, IgnitionLastT = double.NaN;
        public int TrackSolves, TrackUnflyable;
    }

    internal static int Replay(bool verbose)
    {
        _verbose = verbose;
        Console.WriteLine("CATCH REPLAY: the 2026-11-28 catch flights' standby tracks through the old and the new hand-over, on KSAStarship's catch file");
        string[] argv = Environment.GetCommandLineArgs();
        int fileAt = Array.IndexOf(argv, "--catch-file");
        // The flights' own file (KsaStarshipCatchFixture.FileName20261128), or --catch-file.
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load(fileAt >= 0 && fileAt + 1 < argv.Length ? argv[fileAt + 1] : KsaStarshipCatchFixture.PathOf(KsaStarshipCatchFixture.FileName20261128));
        KsaStarshipCatchFixture.Placed placed = KsaStarshipCatchFixture.Place(file);
        bool ok = file.Notes.Count == 0 && placed.Unplaced.Count == 0;
        Console.WriteLine($"  {file.Catches.Count} catch, {file.KeepOuts.Count} keep-out boxes read ({file.Notes.Count} notes{(file.Notes.Count > 0 ? ": " + string.Join(" | ", file.Notes) : "")}); {placed.Spec.Boxes.Length} placed{(placed.Unplaced.Count > 0 ? ", not placed: " + string.Join(", ", placed.Unplaced) : "")}");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"  open side (site x east, y north) {placed.Open[0]:F3} {placed.Open[1]:F3}; the tower 32 m west of the catch axis, the catch point 120 m above its foot"));
        foreach (CatchSiteBox b in placed.Spec.Boxes)
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"    {b.Name,-26} centre {b.Center[0],7:F1} {b.Center[1],7:F1} {b.Center[2],7:F1} m, half {b.HalfAlong:F1} x {b.HalfAcross:F1} x {b.HalfUp:F1} m, margin {b.MarginM:F0} m"));

        ok &= KeepEndRule();
        CatchCorridorSpec spec = placed.Spec;
        // --boxes a,b: only the boxes whose names contain one of these (diagnostic).
        if (Array.IndexOf(argv, "--boxes") is int bx && bx >= 0 && bx + 1 < argv.Length)
        {
            string[] keep = argv[bx + 1].Split(',', StringSplitOptions.RemoveEmptyEntries);
            spec = spec with { Boxes = spec.Boxes.Where(b => keep.Any(k => b.Name.Contains(k, StringComparison.OrdinalIgnoreCase))).ToArray() };
            Console.WriteLine($"  boxes kept: {string.Join(", ", spec.Boxes.Select(b => b.Name))}");
        }
        double[] open = placed.Open;
        Dynamics6Dof.Params dyn = Params();

        if (argv.Contains("--cold-probe"))
        {
            // Diagnostic: cold solves from the first standby state of each logged flight, on the fixture's hand-made corridor and on KSAStarship's.
            foreach ((string name, double[][] tr) in new[] { ("20:56", Track2056), ("21:13", Track2113) })
                foreach (int row in new[] { 0, tr.Length / 2, tr.Length - 1 })
                {
                    double[] x0 = State(tr[row]);
                    (double c0, double b0) = BellyflopSeeds(x0, Tmax, spec);
                    Console.WriteLine($"  {name} row {row} ({x0[2]:F0} m), seeds coast {c0:F1} s burn {b0:F1} s");
                    Print("off", Solve(dyn, x0, c0, b0, ReplayNodes, ReplayCoastIntervals, null, 1.0, massFloorKg: DryKg + 0.01 * (x0[13] - DryKg), open: open));
                    Print("fixture", Solve(dyn, x0, c0, b0, ReplayNodes, ReplayCoastIntervals, Spec(), 1.0, massFloorKg: DryKg + 0.01 * (x0[13] - DryKg)));
                    Print("ksastarship", Solve(dyn, x0, c0, b0, ReplayNodes, ReplayCoastIntervals, spec, 1.0, massFloorKg: DryKg + 0.01 * (x0[13] - DryKg), open: open));
                }
            return 0;
        }

        var variants = new (string Name, double[][] Track, double Tmax, bool Required)[]
        {
            ("20:56 as flown (aim short 200, from the tower's side; handed over at 519 m)", Track2056, Tmax, false),
            ("21:13 aim short 0 (handed over at 518 m)", Track2113, Tmax, true),
            ("21:13 moved 150 m past the catch along the open side (overfly), nose as flown", Translate(Track2113, 150.0 * open[0], 150.0 * open[1]), Tmax, false),
            ("21:13 overfly 150 m, nose turned toward the catch (the flip heading)", YawTrack(Translate(Track2113, 150.0 * open[0], 150.0 * open[1]), Math.PI), Tmax, false),
            ("20:56 turned to fall straight over the tower (from the west)", TurnTo(Track2056, 270.0), Tmax, false),
            ("21:13 on a three-engine landing group", Track2113, 3.0 * Tmax, false),
        };
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        for (int vi = 0; vi < variants.Length; vi++)
        {
            if (only >= 0 && vi != only)
                continue;
            var v = variants[vi];
            Console.WriteLine();
            Console.WriteLine($"  {vi}. {v.Name}");
            Replayed old = RunStandby("old", dyn, v.Track, null, spec, open, v.Tmax, isCatch: false);
            Replayed neu = RunStandby("new", dyn, v.Track, spec, spec, open, v.Tmax, isCatch: true, startM: StartM);
            PrintReplay(old);
            PrintReplay(neu);
            string fail = v.Required ? "FAIL" : "WARN";
            double available = State(v.Track[^1])[13] - DryKg;
            bool earlier = neu.HandoverAt >= 0 && (old.HandoverAt < 0 || neu.DueZ > old.DueZ + 1.0);
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(earlier ? "PASS" : fail)} hand-over {(neu.HandoverAt >= 0 ? $"at {neu.DueZ:F0} m ({neu.Reason})" : "never")} against {(old.HandoverAt >= 0 ? $"{old.DueZ:F0} m ({old.Reason})" : "never")} by the old rule"));
            // Inside the funnel (0.25 m between nodes), outside every raw box with half its margin, the pins in the capture box, near-vertical over the last 40 m
            // (the window's 3 deg and half a degree between nodes), and stopped at the end. The window's own sampled excess is reported, not held to: it is met at the
            // nodes, and the slerp between nodes 1.3 s apart overshoots it on the ramp.
            bool met = neu.HandoverAt >= 0 && neu.FlownConverged && neu.FunnelOverM <= 0.25 && neu.HullIntoBoxesM <= 0.0 && neu.CaptureOverM <= 0.0
                       && neu.LowTiltDeg <= spec.UprightTiltDeg + 0.5 && neu.EndSpeedMs <= 1.0;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(met ? "PASS" : fail)} the flown plan {(neu.FlownConverged ? "converged" : "NOT CONVERGED")}: funnel {Plus(neu.FunnelOverM)} m, capture {Plus(neu.CaptureOverM)} m, hull into boxes {Plus(neu.HullIntoBoxesM)} m{(neu.HullBox.Length > 0 ? $" ({neu.HullBox})" : "")}, tilt over the window {Plus(neu.UprightOverDeg)} deg, tilt under 40 m {neu.LowTiltDeg:F1} deg, end {neu.EndMissM:F2} m / {neu.EndSpeedMs:F2} m/s off"));
            // Earlier, and on propellant the craft has with a fifth of it to spare (the flown plan's own mass floor is dry + 1 %).
            bool lit = neu.HandoverAt >= 0 && old.HandoverAt >= 0 && neu.FlownIgnitionZ > old.FlownIgnitionZ + 1.0 && neu.Propellant <= 0.8 * available;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(lit ? "PASS" : fail)} ignition at {neu.FlownIgnitionZ:F0} m above the catch point against {old.FlownIgnitionZ:F0} m by the old (flight: 174 m / 164 m); propellant {neu.Propellant:F0} kg of {available:F0} ({neu.Propellant - old.Propellant:+0;-0} kg)"));
            bool steady = neu.HandoverAt >= 0 && !(neu.IgnitionDriftS > 1.0);
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(steady ? "PASS" : "WARN")} re-solved along the flown plan to ignition: the ignition moved {neu.IgnitionDriftS:+0.00;-0.00} s ({neu.TrackSolves} re-solves, {neu.TrackUnflyable} unflyable); old {old.IgnitionDriftS:+0.00;-0.00} s"));
            if (v.Required)
                ok &= earlier && met && lit;
            if (FromTop)
            {
                // The standby from the top of the log (about 2 km), as flight starts it: on this drag-only model its cold solve flips early to line up and lights
                // near 1 km, and the warm re-solves keep it there (see the report). Shown, never required.
                Replayed top = RunStandby("top", dyn, v.Track, spec, spec, open, v.Tmax, isCatch: true);
                PrintReplay(top);
            }
        }

        // A ground landing (no catch): the new rule is the old one, step for step.
        Console.WriteLine();
        Console.WriteLine("  ground landing: the 21:13 track with no catch, handed over by HandoverDue(isCatch: false) against the rule before this branch");
        Replayed ground = RunStandby("ground", dyn, Track2113, null, spec, open, Tmax, isCatch: false);
        PrintReplay(ground);
        Console.WriteLine($"      {(ground.OldRuleAgrees ? "PASS" : "FAIL")} the due time and reason match the old rule at every step");
        ok &= ground.OldRuleAgrees;

        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the catch replay" : "FAIL - see above");
        return ok ? 0 : 1;
    }

    // --start-m: where the new standby starts (default 1250 m); --from-top: also the standby from the log's first state (about 2 km).
    private static double StartM => Arg("--start-m", 1250.0);
    private static bool FromTop => Environment.GetCommandLineArgs().Contains("--from-top");

    private static bool ColdEach => Environment.GetCommandLineArgs().Contains("--cold-each");
    // --warm-its: SCvx iterations between logged states, a second apart (default 12: flight's standby runs Track with 2 iterations as often as the worker frees,
    // about every 0.1 to 0.2 s).
    private static int WarmIterations => (int)Arg("--warm-its", 12);

    // --full-shift: the catch's warm re-solves shift the whole reference, its end included, as before keepEnd (to show what keepEnd fixed).
    private static bool FullShift => Environment.GetCommandLineArgs().Contains("--full-shift");

    private static int DumpStep => Array.IndexOf(Environment.GetCommandLineArgs(), "--dump-step") is int at && at >= 0 ? int.Parse(Environment.GetCommandLineArgs()[at + 1], CultureInfo.InvariantCulture) : -1;

    /// <summary>--dump-step N: the standby plan at the Nth logged state, node by node, with each node's nearest grown box.</summary>
    private static void DumpPlan(string what, double[] x, double[] u, int n, int c, double coast, double burn, CatchCorridorValues? v)
    {
        Console.WriteLine($"        {what}: coast {coast:F2} s, burn {burn:F2} s");
        int nu = u.Length / n;
        for (int k = 0; k < n; k++)
        {
            int o = k * NX;
            double thrust = Math.Sqrt(u[k * nu] * u[k * nu] + u[k * nu + 1] * u[k * nu + 1] + u[k * nu + 2] * u[k * nu + 2]);
            double tilt = 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(x[o + 7] * x[o + 7] + x[o + 8] * x[o + 8]), 0, 1)) * 180 / Math.PI;
            string box = "";
            if (v != null && v.Boxes.Length > 0)
            {
                KeepOutBox nearest = v.Boxes.MinBy(b => b.Clearance(x[o], x[o + 1], x[o + 2]))!;
                box = string.Create(CultureInfo.InvariantCulture, $", nearest box {nearest.Name} {nearest.Clearance(x[o], x[o + 1], x[o + 2]):F1} m");
            }
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"          {k,2} t {NodeTime(k, n, c, coast, burn),6:F2}: r {Math.Sqrt(x[o] * x[o] + x[o + 1] * x[o + 1]),6:F1} m z {x[o + 2],7:F1} vh {Math.Sqrt(x[o + 3] * x[o + 3] + x[o + 4] * x[o + 4]),5:F1} vz {x[o + 5],6:F1} tilt {tilt,5:F1} thrust {thrust,8:F0} m {x[o + 13],7:F0}{box}"));
        }
    }

    /// <summary>ColdReferenceShift keepEnd: node 0 is the observed state, the ignition node carries the whole shift, the end none, and without keepEnd all as before.</summary>
    private static bool KeepEndRule()
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        double[] x0 = State(Track2113[^1]);
        (double coast, double burn) = BellyflopSeeds(x0, Tmax, null);
        Scvx6DofConfig cfg = Config(x0, Target(x0), n, c, burn, null);
        ColdSeed6Dof.BuildWithCoast(x0, Target(x0), coast, burn, n, c, cfg, Params(), out double[] xs, out _);
        double[] observed = (double[])x0.Clone();
        observed[0] += 20.0; observed[1] -= 8.0; observed[3] += 2.0; observed[5] -= 1.5;
        double[] full = (double[])xs.Clone(), kept = (double[])xs.Clone();
        ColdReferenceShift.Apply(full, n, burn, observed, c, coast);
        double[] old = (double[])xs.Clone();
        ColdReferenceShift.Apply(old, n, burn, observed, c, coast, keepEnd: false);
        ColdReferenceShift.Apply(kept, n, burn, observed, c, coast, keepEnd: true);
        int end = (n - 1) * NX, ign = c * NX;
        bool same = full.AsSpan().SequenceEqual(old);
        double endMove = 0.0, ignGap = 0.0, node0 = 0.0;
        for (int i = 0; i < 6; i++)
        {
            endMove = Math.Max(endMove, Math.Abs(kept[end + i] - xs[end + i]));
            ignGap = Math.Max(ignGap, Math.Abs(kept[ign + i] - full[ign + i]));
            node0 = Math.Max(node0, Math.Abs(kept[i] - observed[i]));
        }
        double fullEnd = Math.Abs(full[end] - xs[end]);
        bool pass = same && endMove < 1e-9 && ignGap < 1e-9 && node0 < 1e-12 && fullEnd > 20.0;
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  keepEnd: the end moved {endMove:E1} m (the full shift moved it {fullEnd:F1} m), the ignition node off the full shift by {ignGap:E1}, node 0 off the observed by {node0:E1}; without it as before: {same}: {(pass ? "PASS" : "FAIL")}"));
        return pass;
    }

    private static string Plus(double v) => (double.IsFinite(v) ? Math.Max(v, 0.0) : double.NaN).ToString("+0.00;-0.00", CultureInfo.InvariantCulture);

    private static void PrintReplay(Replayed r)
    {
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"    {r.Label,-6} {(r.Corridor ? "corridor" : "no corridor"),-11} hand-over {(r.HandoverAt >= 0 ? $"due at {r.DueZ:F0} m ({r.Reason}), taken at the state at {r.HandoverZ:F0} m" : "never")}; flown: {(r.FlownConverged ? "converged" : "NOT CONVERGED")} (gate {r.Gate:F2}x), ignition in {r.FlownCoast:F2} s at {r.FlownIgnitionZ:F0} m, burn {r.FlownBurn:F2} s, {r.Propellant:F0} kg, end {r.EndMissM:F2} m / {r.EndSpeedMs:F2} m/s; funnel {Plus(r.FunnelOverM)}, capture {Plus(r.CaptureOverM)}, boxes {Plus(r.HullIntoBoxesM)} m; margin used {r.Excess.Worst:F2} {r.Excess.Family}"));
        if (_verbose || r.HandoverAt < 0)
            foreach (StandbyStep s in r.Steps)
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"        t {s.T:F2} z {s.Z,6:F0}: {(s.Ready ? "ready" : "NOT READY")} gate {s.Gate:F2}x, coast {s.Coast,5:F2} s, ignition at {s.IgnitionZ,5:F0} m, burn {s.Burn:F2} s; due {s.Due - s.T:+0.00;-0.00} s {s.Reason}; margin {s.Worst:F2} {s.Family}{(s.Family.Length > 0 ? $" at node {s.Excess.Node} (funnel {s.Excess.FunnelM:F2} m, boxes {s.Excess.KeepOutM:F2} m, tilt {s.Excess.UprightDeg:F2} deg, sink {s.Excess.EnvelopeMs:F2} m/s, {s.Excess.MassKg:F0} kg)" : "")}{(s.MarginLow ? " LOW" : "")}"));
    }

    // ------------------------------------------------------------------- the standby along a logged track

    private static Replayed RunStandby(string label, Dynamics6Dof.Params dyn, double[][] track, CatchCorridorSpec? corridor, CatchCorridorSpec sampleSpec, double[] open,
                                       double tmax, bool isCatch, double startM = double.PositiveInfinity)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals;
        var r = new Replayed { Label = label, Corridor = corridor != null };
        // The standby starts at the first logged state under the start height (--start-m; the model's cold solves are sane from about 1.2 km down, see Replay).
        int start = Array.FindIndex(track, row => row[3] <= startM);
        track = track[Math.Max(start, 0)..];
        var margin = new CatchMarginTracker();
        double[] first = State(track[0]);
        (double coast0, double burn0) = BellyflopSeeds(first, tmax, corridor);
        Result cold = Solve(dyn, first, coast0, burn0, n, c, corridor, 1.0, maxIterations: 40, keep: true, massFloorKg: DryKg + 0.01 * (first[13] - DryKg), tmax: tmax, open: open);
        using Scvx6DofSolver s = cold.Solver!;
        // The mass floor as flight sets it (CatchApproach.CatchCorridorNow): dry plus 1 % of the propellant.
        double massFloor = DryKg + 0.01 * (first[13] - DryKg);
        double prevT = track[0][0];
        for (int k = 0; k < track.Length; k++)
        {
            double t = track[k][0];
            double[] x0 = State(track[k]);
            if (k > 0)
            {
                // Ksa6DofGuidance.Track: the last plan onto the shortened coast (Shorten), shifted onto the state, reseeded, a second's worth of iterations
                // (WarmIterations; the log has one state a second).
                double elapsed = t - prevT;
                double coastOld = s.CoastSigma, burnOld = s.Sigma;
                double coastNew = Math.Max(coastOld - elapsed, 0.05), burnNew = coastOld - elapsed > 0.05 ? burnOld : Math.Max(burnOld - (elapsed - coastOld), 0.15 * burnOld);
                var xs = new double[n * NX];
                var us = new double[s.ReferenceU.Length];
                Resample(s.ReferenceX, s.ReferenceU, n, c, coastOld, burnOld, elapsed, coastNew, burnNew, xs, us);
                // A catch keeps the reference's end where the last plan had it (ColdReferenceShift keepEnd, as flight does for Scvx6DofConfig.HasCatch).
                ColdReferenceShift.Apply(xs, n, burnNew, x0, c, coastNew, keepEnd: corridor != null && !FullShift);
                s.Reseed(x0, xs, us, burnNew, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: coastNew);
                s.Solve(WarmIterations);
                if (ColdEach)
                {
                    // Diagnostic: the standby restarted cold at every state from bellyflop's seeds, the cheaper of it and the warm plan kept.
                    (double cs, double cb) = BellyflopSeeds(x0, tmax, corridor);
                    Result fresh = Solve(dyn, x0, cs, cb, n, c, corridor, 1.0, maxIterations: 40, keep: true, massFloorKg: DryKg + 0.01 * (x0[13] - DryKg), tmax: tmax, open: open);
                    if (fresh.Gate <= 1.0 && fresh.FinalMass > s.ReferenceX[(n - 1) * NX + 13])
                    {
                        s.Reseed(x0, fresh.X, fresh.Solver!.ReferenceU, fresh.Burn, trustRegion: s.TrustRegionMax, coastSigma: fresh.Coast);
                        s.Solve(2);
                    }
                    fresh.Solver!.Dispose();
                }
            }
            prevT = t;
            var step = new StandbyStep { T = t, Z = x0[2], Coast = s.CoastSigma, Burn = s.Sigma };
            double[] x = s.ReferenceX;
            step.IgnitionT = t + s.CoastSigma;
            step.IgnitionZ = x[c * NX + 2];
            step.Gate = s.WeightedDefect(GateTolerance(x0[13]), n - 2, 1.0, out _, out _, out _);
            step.Ready = step.Gate <= 1.0;
            CatchExcess e = corridor != null ? s.CatchExcessOf(x) : CatchExcess.None;
            step.Worst = e.Worst;
            step.Family = e.Family;
            step.Excess = e;
            double turnAway = TurnAway(x, n, c, s.CoastSigma, s.Sigma, x0, t);
            if (DumpStep == k)
                DumpPlan($"{label} standby at step {k} ({x0[2]:F0} m)", x, s.ReferenceU, n, c, s.CoastSigma, s.Sigma, corridor != null ? s.CatchValues : null);
            // Bellyflop's ground: its plan falls to the site's height at about the sink it has (the logged hand-overs: 12 s at 519 m and 42.8 m/s).
            double modeEnd = t + Math.Max(x0[2], 0.0) / Math.Max(-x0[5], 1.0);
            if (step.Ready)
            {
                bool low = false;
                if (isCatch)
                {
                    margin.Note(CatchApproachRules.MarginReading(e));
                    low = margin.Low;
                }
                step.MarginLow = low;
                (double due, HandoverReason why) = CatchApproachRules.HandoverDue(t, step.IgnitionT, LeadS, modeEnd, ImpactLeadS, turnAway, isCatch, low);
                step.Due = due;
                step.Reason = t >= due ? why.ToString() : "";
                // The rule before this branch (Bellyflop.cs at e0cf86c).
                double oldDue = Math.Min(Math.Min(step.IgnitionT - LeadS, modeEnd - ImpactLeadS), turnAway);
                string oldWhy = t >= turnAway ? "TurnAway" : "AtTheLatest";
                if (!isCatch && (Math.Abs(oldDue - due) > 1e-12 || (t >= oldDue) != (t >= due)
                                 || (t >= due && (why == HandoverReason.TurnAway) != (oldWhy == "TurnAway"))))
                    r.OldRuleAgrees = false;
                if (t >= due)
                {
                    r.HandoverAt = k;
                    r.HandoverT = t;
                    r.HandoverZ = x0[2];
                    r.Reason = why.ToString();
                    // Flight checks every frame: the hand-over came at the due time, between this logged state and the one before.
                    r.DueT = Math.Max(due, k > 0 ? track[k - 1][0] : t);
                    r.DueZ = k > 0 && due > track[k - 1][0]
                        ? track[k - 1][3] + (x0[2] - track[k - 1][3]) * (due - track[k - 1][0]) / (t - track[k - 1][0])
                        : k > 0 ? track[k - 1][3] : x0[2];
                    r.Steps.Add(step);
                    break;
                }
            }
            else
                step.Due = double.NaN;
            r.Steps.Add(step);
        }
        // The track ends at the logged hand-over: a rule due within a second after it would have fired there (flight checks every frame).
        if (r.HandoverAt < 0 && r.Steps.Count > 0 && r.Steps[^1] is { Ready: true } lastStep && lastStep.Due - lastStep.T <= 1.0)
        {
            int k = track.Length - 1;
            r.HandoverAt = k;
            r.HandoverT = track[k][0];
            r.HandoverZ = track[k][3];
            r.DueT = lastStep.Due;
            r.DueZ = track[k][3] + track[k][6] * (lastStep.Due - track[k][0]);
            double modeEndLast = track[k][0] + Math.Max(track[k][3], 0.0) / Math.Max(-track[k][6], 1.0);
            r.Reason = lastStep.Due >= modeEndLast - ImpactLeadS - 1e-9 ? "Impact" : lastStep.Due >= lastStep.IgnitionT - LeadS - 1e-9 ? "Ignition" : "TurnAway";
            r.Reason += " (due " + (lastStep.Due - lastStep.T).ToString("F2", CultureInfo.InvariantCulture) + " s after the last logged state)";
        }
        if (r.HandoverAt < 0)
            return r;

        // Engaged: the standby's plan flown, the corridor as flown (untightened), converged from it at the hand-over state.
        double[] xh = State(track[r.HandoverAt]);
        if (corridor != null)
            s.SetCatchValues(Values(corridor, 0.0, massFloor));
        {
            double[] xs = (double[])s.ReferenceX.Clone();
            double[] us = (double[])s.ReferenceU.Clone();
            s.Reseed(xh, xs, us, s.Sigma, trustRegion: s.TrustRegionMax, coastSigma: s.CoastSigma);
        }
        double gate = double.PositiveInfinity;
        for (int i = 0; i < 40; i++)
        {
            ScvxIteration it = s.Iterate();
            if (it.Accepted)
                gate = s.WeightedDefect(GateTolerance(xh[13]), n - 2, 1.0, out _, out _, out _);
            if (it.Accepted && it.Step < s.StepTolerance && (it.DefectNorm < s.DefectTolerance || gate <= 1.0))
            {
                r.FlownConverged = true;
                break;
            }
            if (!it.Solved && s.TrustRegion <= s.TrustRegionMin * 1.001)
                break;
        }
        r.Gate = gate;
        double[] xp = (double[])s.ReferenceX.Clone();
        r.FlownCoast = s.CoastSigma;
        r.FlownBurn = s.Sigma;
        r.FlownIgnitionZ = xp[c * NX + 2];
        int last = (n - 1) * NX;
        r.Propellant = xh[13] - xp[last + 13];
        r.EndMissM = Math.Sqrt(xp[last] * xp[last] + xp[last + 1] * xp[last + 1] + Math.Pow(xp[last + 2] - Zf, 2));
        r.EndSpeedMs = Math.Sqrt(xp[last + 3] * xp[last + 3] + xp[last + 4] * xp[last + 4] + Math.Pow(xp[last + 5] + 0.5, 2));
        r.Excess = corridor != null ? s.CatchExcessOf(xp) : CatchExcess.None;
        var sampled = new Result();
        Sample(xp, n, c, s.CoastSigma, s.Sigma, sampleSpec, open, sampled, xh);
        r.FunnelOverM = sampled.FunnelOverM;
        r.CaptureOverM = sampled.CaptureOverM;
        r.HullIntoBoxesM = sampled.HullPenetrationM;
        r.HullBox = sampled.HullPenetrationM > 0.0 ? sampled.HullBox : "";
        r.UprightOverDeg = sampled.UprightOverDeg;
        r.LowTiltDeg = LowTilt(xp, n, c, s.CoastSigma, s.Sigma, 40.0);

        // Re-solved warm along itself every 0.5 s (the flown loop re-solves every 0.1 s; the plan is its own truth here) until it lights: does the ignition hold?
        double now = r.HandoverT, ignition0 = now + s.CoastSigma;
        r.IgnitionFirstT = ignition0;
        double ignition = ignition0;
        while (s.CoastSigma > 0.6)
        {
            const double dt = 0.5;
            double coastOld = s.CoastSigma, burnOld = s.Sigma;
            var xs = new double[n * NX];
            var us = new double[s.ReferenceU.Length];
            Resample(s.ReferenceX, s.ReferenceU, n, c, coastOld, burnOld, dt, coastOld - dt, burnOld, xs, us);
            double[] x0 = xs[..NX];
            now += dt;
            s.Reseed(x0, xs, us, burnOld, trustRegion: Math.Clamp(s.TrustRegion, 0.05, s.TrustRegionMax), coastSigma: coastOld - dt);
            s.Solve(3);
            r.TrackSolves++;
            if (s.WeightedDefect(GateTolerance(x0[13]), n - 2, 1.0, out _, out _, out _) > 1.0)
                r.TrackUnflyable++;
            ignition = now + s.CoastSigma;
            if (r.TrackSolves > 200)
                break;
        }
        r.IgnitionLastT = ignition;
        r.IgnitionDriftS = ignition - ignition0;
        return r;
    }

    /// <summary>Bellyflop's seeds for touchdown's standby (Bellyflop.cs): a burn at 70 % of the thrust less gravity, or at the catch envelope's rate, and the coast to it.</summary>
    private static (double Coast, double Burn) BellyflopSeeds(double[] x, double tmax, CatchCorridorSpec? corridor)
    {
        const double flip = 6.0, minSeed = 2.0;
        double speed = Math.Sqrt(x[3] * x[3] + x[4] * x[4] + x[5] * x[5]);
        double accel = tmax / x[13];
        double decel = Math.Max(0.7 * accel - G, 0.3 * (accel - G));
        double burn = Math.Max(speed / decel, minSeed) + flip;
        if (corridor is { ApproachDecelMs2: > 0.0 })
            burn = Math.Max(Math.Max(speed - corridor.ApproachEndSpeedMs, 0.0) / corridor.ApproachDecelMs2, minSeed) + flip;
        double sink = Math.Max(-x[5], 1.0);
        double coast = Math.Max((x[2] - sink * flip - 0.5 * speed * (burn - flip)) / sink, 0.0);
        return (coast, burn);
    }

    private static double[] State(double[] row) => row[1..15];

    private static double NodeTime(int k, int n, int c, double coast, double burn)
        => k <= c ? (c > 0 ? coast * k / c : 0.0) : coast + burn * (k - c) / (n - 1 - c);

    /// <summary>A plan resampled <paramref name="elapsed"/> s on, onto a coast and burn of the given lengths (Ksa6DofGuidance.ResamplePlan).</summary>
    private static void Resample(double[] xo, double[] uo, int n, int c, double coastO, double burnO, double elapsed, double coastN, double burnN, double[] xs, double[] us)
    {
        int nu = uo.Length / n;
        var to = new double[n];
        for (int k = 0; k < n; k++) to[k] = NodeTime(k, n, c, coastO, burnO);
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        Span<double> q = stackalloc double[4];
        for (int k = 0; k < n; k++)
        {
            double t = Math.Min(elapsed + NodeTime(k, n, c, coastN, burnN), to[n - 1]);
            int j = 0;
            while (j < n - 2 && to[j + 1] <= t) j++;
            double dt = to[j + 1] - to[j];
            double f = dt > 1e-9 ? Math.Clamp((t - to[j]) / dt, 0.0, 1.0) : 0.0;
            PlanStateInterpolation.SamplePositionVelocity(xo, j, j + 1, f, dt, p, v);
            ColdSeed6Dof.Slerp(xo.AsSpan(j * NX + 6, 4), xo.AsSpan((j + 1) * NX + 6, 4), f, q);
            int a = k * NX, l = j * NX, h = (j + 1) * NX;
            p.CopyTo(xs.AsSpan(a, 3));
            v.CopyTo(xs.AsSpan(a + 3, 3));
            q.CopyTo(xs.AsSpan(a + 6, 4));
            for (int i = 10; i < NX; i++) xs[a + i] = xo[l + i] + f * (xo[h + i] - xo[l + i]);
            for (int i = 0; i < nu; i++) us[k * nu + i] = uo[j * nu + i] + f * (uo[(j + 1) * nu + i] - uo[j * nu + i]);
        }
    }

    /// <summary>When the plan turns more than 5 deg from the attitude flown, less 1 s (SixDofTurnAwayDue / Ksa6DofGuidance.TurnAwayTime).</summary>
    private static double TurnAway(double[] x, int n, int c, double coast, double burn, double[] state, double now)
    {
        double cosHalf = Math.Cos(TurnAwayDeg * Math.PI / 180.0 / 2.0);
        Span<double> q = stackalloc double[4];
        double total = coast + burn;
        for (double t = 0.0; t < total; t += 0.1)
        {
            (int k, double f) = Locate(t, n, c, coast, burn);
            ColdSeed6Dof.Slerp(x.AsSpan(k * NX + 6, 4), x.AsSpan((k + 1) * NX + 6, 4), f, q);
            double dot = q[0] * state[6] + q[1] * state[7] + q[2] * state[8] + q[3] * state[9];
            if (Math.Abs(dot) < cosHalf)
                return now + t - TurnAwayLeadS;
        }
        return double.PositiveInfinity;
    }

    private static (int K, double F) Locate(double t, int n, int c, double coast, double burn)
    {
        if (c > 0 && t < coast)
        {
            double dt = coast / c;
            int k = Math.Min((int)(t / dt), c - 1);
            return (k, t / dt - k);
        }
        double db = burn / (n - 1 - c);
        double b = Math.Min((t - coast) / db, n - 1 - c - 1e-9);
        int kb = (int)Math.Max(b, 0.0);
        return (c + kb, Math.Max(b, 0.0) - kb);
    }

    /// <summary>The plan's largest tilt from upright while its CoM is under <paramref name="aboveEndM"/> above the plan's end, deg.</summary>
    private static double LowTilt(double[] x, int n, int c, double coast, double burn, double aboveEndM)
    {
        double worst = 0.0;
        Span<double> q = stackalloc double[4];
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        for (double t = 0.0; t <= coast + burn - 1e-9; t += 0.25)
        {
            (int k, double f) = Locate(t, n, c, coast, burn);
            double dt = k < c ? coast / c : burn / (n - 1 - c);
            PlanStateInterpolation.SamplePositionVelocity(x, k, k + 1, f, dt, p, v);
            if (p[2] - Zf > aboveEndM)
                continue;
            ColdSeed6Dof.Slerp(x.AsSpan(k * NX + 6, 4), x.AsSpan((k + 1) * NX + 6, 4), f, q);
            worst = Math.Max(worst, 2.0 * Math.Asin(Math.Clamp(Math.Sqrt(q[1] * q[1] + q[2] * q[2]), 0, 1)) * 180 / Math.PI);
        }
        return worst;
    }

    // ------------------------------------------------------------------- track variants

    private static double[][] Translate(double[][] track, double dx, double dy)
        => track.Select(r => { double[] c = (double[])r.Clone(); c[1] += dx; c[2] += dy; return c; }).ToArray();

    /// <summary>The attitude turned <paramref name="a"/> about up, the motion kept (the nose the other way).</summary>
    private static double[][] YawTrack(double[][] track, double a)
        => track.Select(r => { double[] c = (double[])r.Clone(); double[] x = c[1..15]; YawBy(x, a); x.CopyTo(c, 1); return c; }).ToArray();

    /// <summary>The whole fall turned about the catch's axis so that it starts from bearing <paramref name="bearingDeg"/> (from north, clockwise) of the catch point.</summary>
    private static double[][] TurnTo(double[][] track, double bearingDeg)
    {
        double now = Math.Atan2(track[0][1], track[0][2]);
        double a = -(bearingDeg * Math.PI / 180.0 - now);   // a turn about +z (counter-clockwise from above) by a lowers the bearing by a
        double ca = Math.Cos(a), sa = Math.Sin(a);
        return track.Select(r =>
        {
            double[] c = (double[])r.Clone();
            (c[1], c[2]) = (ca * r[1] - sa * r[2], sa * r[1] + ca * r[2]);
            (c[4], c[5]) = (ca * r[4] - sa * r[5], sa * r[4] + ca * r[5]);
            double[] x = c[1..15];
            YawBy(x, a);
            x.CopyTo(c, 1);
            return c;
        }).ToArray();
    }

    // ------------------------------------------------------------------- the logged tracks

    // The 20:56 flight (aim short 200), navbox-logs/20261128-205637-plan.csv.
    // Track2056: 32 standby states (t, x y z, v, q, w, mass), site frame about the catch point
    private static readonly double[][] Track2056 =
    [
        [74150.993, -281.238, -257.759, 1966.029, 3.236, 2.950, -46.284, 0.639691, -0.662454, 0.288892, -0.261709, -0.000233, -0.000056, -0.000758, 95078.2],
        [74152.036, -277.969, -254.776, 1919.362, 3.232, 2.955, -46.077, 0.639496, -0.662661, 0.288214, -0.262407, 0.000498, 0.000243, -0.003151, 95078.2],
        [74153.039, -274.734, -251.810, 1873.242, 3.221, 2.958, -45.894, 0.639332, -0.662749, 0.287482, -0.263386, 0.000671, 0.000466, -0.000554, 95078.2],
        [74154.043, -271.340, -248.690, 1824.907, 3.210, 2.955, -45.710, 0.639574, -0.662364, 0.287767, -0.263457, 0.000425, 0.000559, 0.001307, 95078.2],
        [74155.056, -268.257, -245.850, 1781.002, 3.196, 2.950, -45.559, 0.639770, -0.662005, 0.288455, -0.263132, 0.000051, 0.000687, 0.000520, 95078.2],
        [74156.071, -265.018, -242.860, 1734.819, 3.183, 2.942, -45.424, 0.639813, -0.661743, 0.288980, -0.263108, -0.000010, 0.000846, 0.000478, 95078.2],
        [74157.081, -261.811, -239.896, 1689.028, 3.171, 2.932, -45.298, 0.639786, -0.661508, 0.289533, -0.263157, -0.000075, 0.000991, 0.000550, 95078.2],
        [74158.088, -258.620, -236.947, 1643.440, 3.161, 2.922, -45.178, 0.639759, -0.661234, 0.290213, -0.263162, -0.000142, 0.001118, 0.000660, 95078.2],
        [74159.122, -255.355, -233.931, 1596.771, 3.152, 2.911, -45.058, 0.639660, -0.660985, 0.290945, -0.263219, -0.000237, 0.001240, 0.000709, 95078.2],
        [74160.184, -252.103, -230.929, 1550.285, 3.144, 2.902, -44.945, 0.639484, -0.660766, 0.291627, -0.263442, -0.000193, 0.001422, 0.000679, 95078.2],
        [74161.246, -248.770, -227.849, 1502.611, 3.135, 2.896, -44.828, 0.639160, -0.660608, 0.292237, -0.263950, -0.000256, 0.001743, 0.000251, 95078.2],
        [74162.307, -245.883, -225.180, 1461.320, 3.129, 2.892, -44.748, 0.638873, -0.660397, 0.292900, -0.264437, -0.000191, 0.002045, 0.000592, 95078.2],
        [74163.311, -242.740, -222.279, 1416.368, 3.135, 2.880, -44.760, 0.638672, -0.659978, 0.294075, -0.264663, -0.000230, 0.002214, 0.002417, 95078.2],
        [74164.378, -239.213, -219.067, 1366.175, 3.155, 2.849, -44.745, 0.638424, -0.659468, 0.295516, -0.264929, -0.000283, 0.002436, 0.000641, 95078.2],
        [74165.553, -236.044, -216.222, 1321.412, 3.171, 2.832, -44.630, 0.637711, -0.659476, 0.295860, -0.266239, -0.000423, 0.002632, -0.002419, 95078.2],
        [74166.743, -232.244, -212.858, 1268.169, 3.195, 2.809, -44.573, 0.636437, -0.659888, 0.295444, -0.268717, -0.000442, 0.002854, -0.005275, 95078.2],
        [74167.753, -228.288, -209.395, 1213.234, 3.211, 2.806, -44.397, 0.634665, -0.660710, 0.294155, -0.272279, -0.000526, 0.003052, -0.006737, 95078.2],
        [74168.826, -224.838, -206.376, 1165.679, 3.216, 2.825, -44.230, 0.632987, -0.661508, 0.292886, -0.275595, -0.000604, 0.003176, -0.006800, 95078.2],
        [74169.846, -221.745, -203.644, 1123.175, 3.214, 2.852, -44.105, 0.631542, -0.662084, 0.292120, -0.278325, -0.000592, 0.003371, -0.003821, 95078.2],
        [74170.921, -218.097, -200.387, 1073.202, 3.216, 2.887, -43.964, 0.630401, -0.662087, 0.292698, -0.280290, -0.000601, 0.003665, -0.000087, 95078.2],
        [74171.971, -214.633, -197.263, 1025.975, 3.228, 2.916, -43.814, 0.629742, -0.661548, 0.294510, -0.281146, -0.000644, 0.003889, 0.002857, 95078.2],
        [74173.020, -211.233, -194.190, 980.079, 3.251, 2.939, -43.652, 0.629238, -0.660811, 0.296785, -0.281615, -0.000752, 0.004095, 0.002137, 95078.2],
        [74174.041, -207.808, -191.094, 934.374, 3.281, 2.964, -43.503, 0.628396, -0.660341, 0.298631, -0.282645, -0.001053, 0.004387, -0.000137, 95078.2],
        [74175.075, -204.400, -188.019, 889.498, 3.317, 2.991, -43.372, 0.627136, -0.660231, 0.299892, -0.284361, -0.001275, 0.004644, -0.001803, 95078.2],
        [74176.157, -200.879, -184.848, 843.822, 3.362, 3.022, -43.247, 0.625551, -0.660338, 0.300838, -0.286594, -0.001424, 0.004885, -0.002908, 95078.2],
        [74177.244, -197.215, -181.561, 797.134, 3.429, 3.061, -43.116, 0.623661, -0.660633, 0.301502, -0.289321, -0.001584, 0.004289, -0.004183, 95077.0],
        [74178.265, -193.506, -178.292, 751.932, 3.609, 3.158, -43.000, 0.623597, -0.660103, 0.300513, -0.291689, 0.006667, 0.001374, -0.003434, 95058.7],
        [74179.318, -189.677, -174.959, 706.590, 3.635, 3.150, -42.925, 0.624217, -0.659356, 0.296189, -0.296437, 0.006756, 0.000591, -0.017103, 95058.4],
        [74180.375, -185.846, -171.642, 661.201, 3.595, 3.119, -42.843, 0.623303, -0.660185, 0.287993, -0.304484, 0.007033, 0.000252, -0.021924, 95058.4],
        [74181.405, -182.191, -168.460, 617.176, 3.507, 3.058, -42.752, 0.622852, -0.660492, 0.280856, -0.311328, 0.007075, -0.000080, -0.011748, 95058.4],
        [74182.435, -178.645, -165.355, 573.180, 3.372, 2.966, -42.676, 0.624137, -0.659275, 0.277001, -0.314770, 0.007457, -0.000396, -0.003691, 95058.4],
        [74183.450, -175.330, -162.425, 530.186, 3.201, 2.840, -42.602, 0.626520, -0.657150, 0.275158, -0.316092, 0.007678, -0.000737, 0.000546, 95058.4],
        // the hand-over state (cycle.csv row 0)
        [74183.676, -174.404, -161.603, 517.758, 3.147, 2.801, -42.576, 0.627334, -0.656440, 0.274824, -0.316243, 0.007245, -0.000820, 0.001120, 95057.7],
    ];

    // The 21:13 flight (aim short 0), navbox-logs/20261128-211304-plan.csv.
    // Track2113: 33 standby states (t, x y z, v, q, w, mass), site frame about the catch point
    private static readonly double[][] Track2113 =
    [
        [74152.070, -141.408, -134.565, 2015.389, 3.315, 3.184, -46.121, 0.645805, -0.665501, 0.279826, -0.248480, 0.000286, -0.000028, -0.000823, 95031.8],
        [74153.147, -137.941, -131.235, 1967.147, 3.302, 3.169, -45.962, 0.645525, -0.665799, 0.279138, -0.249181, -0.000104, -0.000032, -0.001891, 95031.4],
        [74154.148, -134.644, -128.071, 1921.235, 3.289, 3.157, -45.830, 0.645271, -0.666061, 0.278687, -0.249645, -0.000207, -0.000007, -0.001059, 95030.9],
        [74155.148, -131.361, -124.918, 1875.440, 3.275, 3.148, -45.705, 0.645088, -0.666267, 0.278440, -0.249843, -0.000227, 0.000100, -0.000586, 95030.5],
        [74156.181, -128.023, -121.711, 1828.825, 3.261, 3.133, -45.583, 0.644975, -0.666394, 0.278390, -0.249852, -0.000232, -0.000197, 0.000113, 95030.5],
        [74157.210, -124.638, -118.455, 1781.482, 3.248, 3.129, -45.464, 0.644900, -0.666489, 0.278352, -0.249833, -0.000165, 0.000023, -0.000037, 95030.1],
        [74158.234, -121.327, -115.264, 1735.112, 3.237, 3.122, -45.347, 0.644863, -0.666539, 0.278460, -0.249676, -0.000164, 0.000004, 0.000829, 95029.8],
        [74159.246, -118.033, -112.086, 1688.944, 3.227, 3.113, -45.232, 0.644923, -0.666484, 0.278758, -0.249334, -0.000120, -0.000170, 0.000975, 95029.8],
        [74160.284, -114.697, -108.866, 1642.182, 3.217, 3.109, -45.118, 0.645010, -0.666416, 0.279025, -0.248993, -0.000067, -0.000071, 0.000541, 95029.6],
        [74161.288, -111.476, -105.752, 1597.002, 3.209, 3.104, -45.007, 0.645091, -0.666341, 0.279274, -0.248704, -0.000052, 0.000011, 0.000589, 95029.4],
        [74162.291, -108.295, -102.675, 1552.377, 3.201, 3.096, -44.898, 0.645167, -0.666266, 0.279519, -0.248432, -0.000045, -0.000103, 0.000683, 95029.4],
        [74163.294, -105.051, -99.536, 1506.885, 3.194, 3.092, -44.786, 0.645255, -0.666182, 0.279804, -0.248105, -0.000082, 0.000021, 0.000491, 95029.2],
        [74164.342, -101.700, -96.293, 1459.916, 3.187, 3.085, -44.674, 0.645343, -0.666091, 0.280131, -0.247753, -0.000097, -0.000069, 0.000569, 95029.2],
        [74165.343, -98.524, -93.221, 1415.421, 3.181, 3.082, -44.567, 0.645415, -0.666024, 0.280348, -0.247500, -0.000116, 0.000114, 0.000184, 95029.0],
        [74166.387, -95.192, -89.994, 1368.760, 3.176, 3.074, -44.455, 0.645476, -0.665936, 0.280649, -0.247237, -0.000094, 0.000034, 0.000490, 95029.0],
        [74167.434, -91.870, -86.782, 1322.297, 3.171, 3.067, -44.343, 0.645578, -0.665824, 0.280976, -0.246899, -0.000133, -0.000005, 0.000244, 95029.0],
        [74168.488, -88.576, -83.598, 1276.264, 3.166, 3.061, -44.234, 0.645638, -0.665768, 0.281186, -0.246654, -0.000151, -0.000023, -0.000292, 95029.0],
        [74169.538, -85.256, -80.390, 1229.925, 3.163, 3.058, -44.129, 0.645665, -0.665729, 0.281387, -0.246460, -0.000108, 0.000142, -0.000197, 95028.7],
        [74170.590, -81.882, -77.132, 1182.909, 3.160, 3.052, -44.018, 0.645727, -0.665632, 0.281690, -0.246215, -0.000133, 0.000098, 0.000371, 95028.7],
        [74171.641, -78.563, -73.927, 1136.703, 3.157, 3.047, -43.911, 0.645752, -0.665577, 0.281900, -0.246058, -0.000147, 0.000081, 0.000267, 95028.7],
        [74172.691, -75.248, -70.730, 1090.626, 3.154, 3.041, -43.804, 0.645815, -0.665490, 0.282155, -0.245833, -0.000120, 0.000020, 0.000729, 95028.7],
        [74173.722, -71.997, -67.598, 1045.524, 3.152, 3.035, -43.701, 0.645912, -0.665379, 0.282445, -0.245547, -0.000108, -0.000014, 0.000740, 95028.7],
        [74174.765, -68.706, -64.429, 999.924, 3.149, 3.032, -43.593, 0.645882, -0.665393, 0.282562, -0.245454, -0.000229, 0.000079, -0.000276, 95028.7],
        [74175.809, -65.426, -61.267, 954.520, 3.145, 3.031, -43.491, 0.645815, -0.665404, 0.282690, -0.245454, -0.000108, 0.000223, 0.000388, 95028.7],
        [74176.863, -62.111, -58.067, 908.684, 3.139, 3.032, -43.385, 0.645747, -0.665351, 0.282891, -0.245542, -0.000051, 0.000550, -0.000111, 95028.7],
        [74177.902, -58.855, -54.920, 863.700, 3.135, 3.032, -43.286, 0.645775, -0.665120, 0.283368, -0.245546, 0.000210, 0.000804, 0.001057, 95028.7],
        [74178.939, -55.605, -51.776, 818.853, 3.132, 3.028, -43.185, 0.645989, -0.664621, 0.284284, -0.245273, 0.000335, 0.001000, 0.001529, 95028.7],
        [74179.968, -52.375, -48.656, 774.355, 3.129, 3.021, -43.083, 0.646129, -0.664147, 0.285142, -0.245193, 0.000335, 0.001215, 0.001076, 95028.7],
        [74181.034, -49.088, -45.484, 729.117, 3.124, 3.012, -42.982, 0.646152, -0.663728, 0.285880, -0.245409, 0.000351, 0.001443, 0.000627, 95028.7],
        [74182.068, -45.833, -42.349, 684.351, 3.119, 3.000, -42.881, 0.646116, -0.663314, 0.286585, -0.245800, 0.000392, 0.001661, 0.000413, 95028.7],
        [74183.096, -42.628, -39.270, 640.305, 3.113, 2.987, -42.783, 0.646010, -0.662922, 0.287241, -0.246369, 0.000456, 0.001882, 0.000171, 95028.7],
        [74184.114, -39.457, -36.232, 596.735, 3.106, 2.971, -42.686, 0.645893, -0.662498, 0.287919, -0.247027, 0.000519, 0.002053, -0.000133, 95028.7],
        [74185.131, -36.301, -33.219, 553.354, 3.098, 2.952, -42.591, 0.645725, -0.662086, 0.288466, -0.247927, 0.000698, 0.002225, -0.000721, 95028.7],
        // the hand-over state (cycle.csv row 0)
        [74185.921, -33.677, -30.722, 517.264, 3.088, 2.935, -42.510, 0.645517, -0.661792, 0.288688, -0.248996, 0.000742, 0.002370, -0.001962, 95028.7],
    ];
}
