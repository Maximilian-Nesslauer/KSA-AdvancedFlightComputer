using System.Globalization;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-stall: THE TWO 2026-11-29 CATCH STANDBYS THAT NEVER PUBLISHED (harness 04:08 p2 and 03:58 p6), their cold solves replayed as the standby runs them, under the
/// restart rule as flown and this build's (CatchApproachRules.CatchColdRestart).
/// <para>
/// The track is node 0 of every seed and iterate their standbys logged (plan.csv: the craft at each restart and at each of its first three iterations), states between
/// by Hermite; it ends at the wave-off 22-51 m above the catch. The model, corridor, pricing and gate are --catch-flown's (the flights' engine and floor, the learnt
/// bias, KSAStarship's boxes tightened as the standby's, stage 0, Ksa6DofGuidance.Finish's gate). The cold solve is Ksa6DofGuidance.StepCold's: one SCvx iteration every
/// 0.4 s at 25 nodes (0.6 s at 50: the flights' pace), each re-anchored at the craft with its reference moved on in time (the coast, then the burn, shortened by the
/// time gone) and shifted onto the state keeping its end; through when an accepted iterate passes the gate. Seeded as flown, along the track (bellyflop's path) on
/// bellyflop's catch-envelope seeds (Bellyflop.cs) at each start.
/// </para>
/// AS FLOWN: restarted once twelve iterations have run above the gate (NeedsMoreNodes), 25 nodes to 50 and 50 back to 25, or at 40, always from the formula's seeds.
/// THIS BUILD: restarted only once the gate stops falling fast enough to get through by 40 (ColdGateStillFalling) and is not near it (within 1.5x, four more
/// iterations: CatchColdStalled), or at 40; the node rung as flown; the run's first restart from the formula's seeds, later ones from the stalled iterate's burn and
/// coast while it is within 5x the gate (CatchIterateSeedFromRestart).
/// <para>
/// Two parts. 1. THE LOGGED COLD SOLVES through both rules: every one of the two standbys' cold solves that ran its twelve iterations (the gates the events log
/// has), which the flights restarted, and what this build does at its twelfth: run on, or restart from its iterate. Held: the first solve of each, its gate
/// still falling, runs on; p2's 50-node solve at 1.44x runs on, near the gate, and flat four more restarts from its iterate's 29.15 s burn (a run's second
/// restart on). 2. THE SAME TRACKS ON THE OFFLINE MODEL: it is not the flight's
/// (no flaps, drag-only belly air) and its cold solves go through in a few iterations from 2 km under either rule, so the flights' stall is NOT reproduced here:
/// held only that this build publishes above the no-plan wave-off (NoPlanWaveOffLeadS before bellyflop's ground) and no later than the rule as flown.
/// </para>
/// Knobs: --case N (0 p2, 1 p6), --stall-dt s (the iteration pace at 25 nodes), --verbose (every iteration).
/// </summary>
internal static partial class CatchCorridorCheck
{
    private const int StallLimit = 40, StallIterations = 12;

    private sealed class StallResult
    {
        public string Label = "";
        public double ThroughT = double.NaN, ThroughZ = double.NaN, ThroughSigma, ThroughCoast, ThroughGate;
        public int ThroughIterations, ThroughNodes;
        public List<string> Restarts = [];
    }

    internal static int Stall(bool verbose)
    {
        _verbose = verbose;
        _flownUprightLow = true;
        Console.WriteLine("CATCH STALL: the 2026-11-29 catch standbys that never published (04:08 p2, 03:58 p6), their cold solves under the restart rule as flown and this build's");
        // The file these standbys' replays were built on (KsaStarshipCatchFixture.FileName20261128).
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load(KsaStarshipCatchFixture.PathOf(KsaStarshipCatchFixture.FileName20261128));
        KsaStarshipCatchFixture.Placed placed = KsaStarshipCatchFixture.Place(file);
        CatchCorridorSpec spec = placed.Spec;
        string[] argv = Environment.GetCommandLineArgs();
        int only = Array.IndexOf(argv, "--case") is int ci && ci >= 0 && ci + 1 < argv.Length ? int.Parse(argv[ci + 1], CultureInfo.InvariantCulture) : -1;
        var tracks = new (string Name, double[][] Track, double GroundT)[]
        {
            // Bellyflop's ground: the flights' plans reached it at about 74203 (the wave-off at 74199.2 was "4 s before bellyflop's ground").
            ("04:08 p2", StallTrackP2, 74203.2),
            ("03:58 p6", StallTrackP6, 74203.2),
        };
        bool ok = StallLogged();
        Console.WriteLine();
        Console.WriteLine("  2. the same tracks on the offline model (the flights' stall NOT reproduced: shown, with this build held to publish above the no-plan wave-off)");
        for (int i = 0; i < tracks.Length; i++)
        {
            if (only >= 0 && i != only)
                continue;
            (string name, double[][] track, double groundT) = tracks[i];
            double waveOffT = groundT - CatchApproachRules.NoPlanWaveOffLeadS;
            double waveOffZ = StateAt(track, waveOffT)[2];
            Console.WriteLine();
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  {i}. {name}: {track.Length} logged states from {track[0][3]:F0} m to {track[^1][3]:F0} m; the no-plan wave-off would come at {waveOffZ:F0} m ({waveOffT:F1})"));
            StallResult old = RunStall($"{name} as flown", track, spec, thisBuild: false);
            StallResult neu = RunStall($"{name} this build", track, spec, thisBuild: true);
            PrintStall(old);
            PrintStall(neu);
            bool published = double.IsFinite(neu.ThroughT) && neu.ThroughT <= waveOffT;
            bool better = !double.IsFinite(old.ThroughT) || neu.ThroughT <= old.ThroughT + 1e-9;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(published ? "PASS" : "FAIL")} this build's standby publishes {(double.IsFinite(neu.ThroughT) ? $"at {neu.ThroughZ:F0} m" : "nothing")}, above the no-plan wave-off at {waveOffZ:F0} m"));
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"      {(better ? "PASS" : "FAIL")} no later than as flown ({(double.IsFinite(old.ThroughT) ? $"at {old.ThroughZ:F0} m" : "never")}; the flight: never){(double.IsFinite(old.ThroughT) ? " - NOT REPRODUCED offline: the as-flown rule publishes on this model" : "")}"));
            ok &= published && better;
        }
        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the stalled catch standbys publish under this build's restart rule" : "FAIL - see above");
        return ok ? 0 : 1;
    }

    /// <summary>Part 1: the flights' own cold solves, their logged gates through the rule as flown (all restarted at twelve) and this build's.</summary>
    private static bool StallLogged()
    {
        Console.WriteLine("  1. the logged cold solves (events.log): each restarted at its twelfth iteration as flown, from bellyflop's 15 s seed; this build at its twelfth");
        bool ok = true;
        foreach ((string name, var solves) in new[] { ("04:08 p2", StallGatesP2), ("03:58 p6", StallGatesP6) })
        {
            int runOn = 0;
            for (int j = 0; j < solves.Length; j++)
            {
                var v = solves[j];
                // The flights' j-th logged solve was their j-th restart's: from the second on, a restart of it seeds from its iterate.
                (bool restart, double sigma, double coast, bool fromIterate) = CatchApproachRules.CatchColdRestart(true, v.Gates.Length, StallLimit, v.Gates, v.Burn, v.Coast, 15.0, double.NaN,
                    iterateSeeds: j + 1 >= CatchApproachRules.CatchIterateSeedFromRestart);
                runOn += restart ? 0 : 1;
                string verdict = !restart ? (CatchApproachRules.ColdGateStillFalling(v.Gates, StallLimit - v.Gates.Length) ? "RUNS ON (its gate still falling)" : "RUNS ON (near the gate)")
                    : fromIterate ? string.Create(CultureInfo.InvariantCulture, $"restarts from its iterate: a {coast:F1} s coast, a {sigma:F1} s burn")
                    : j + 1 < CatchApproachRules.CatchIterateSeedFromRestart ? "restarts from the formula (the run's first restart)" : "restarts from the formula (its iterate far off the gate)";
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"    {name} {v.StartM,4:F0} m, {v.Nodes} nodes, twelfth at {v.EndM,4:F0} m: gates {string.Join(" ", v.Gates.Skip(6).Select(g => g.ToString("G3", CultureInfo.InvariantCulture)))}: {verdict}"));
                if (j == 0)
                    ok &= !restart;
            }
            Console.WriteLine($"    {name}: {runOn} of {solves.Length} run on that the flight restarted");
        }
        var fifty = StallGatesP2[1];
        (bool r12, _, _, _) = CatchApproachRules.CatchColdRestart(true, 12, StallLimit, fifty.Gates, fifty.Burn, fifty.Coast, 15.0, double.NaN);
        // Flat four more at its last gate, its sixteenth: stalled, near or not.
        double[] flat = [.. fifty.Gates, .. Enumerable.Repeat(fifty.Gates[^1], CatchApproachRules.ColdGateNearExtraIterations)];
        (bool r50, double s50, _, bool it50) = CatchApproachRules.CatchColdRestart(true, flat.Length, StallLimit, flat, fifty.Burn, fifty.Coast, 15.0, double.NaN);
        bool stalledOk = !r12 && r50 && it50 && s50 == fifty.Burn;
        Console.WriteLine($"      {(ok ? "PASS" : "FAIL")} each standby's first cold solve, its gate still falling at its twelfth, runs on");
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture, $"      {(stalledOk ? "PASS" : "FAIL")} p2's 50-node solve, at 1.44x, runs on near the gate at its twelfth; flat to its sixteenth, it restarts from its iterate's {fifty.Burn:F2} s burn, not the formula's 15 s"));
        return ok && stalledOk;
    }

    private static void PrintStall(StallResult r)
    {
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"    {r.Label,-22} {r.Restarts.Count} restarts; {(double.IsFinite(r.ThroughT) ? $"through the gate at {r.ThroughZ:F0} m ({r.ThroughT:F1}) after {r.ThroughIterations} iterations at {r.ThroughNodes} nodes, gate {r.ThroughGate:F2}x, coast {r.ThroughCoast:F1} s, burn {r.ThroughSigma:F1} s" : "NEVER through the gate")}"));
        foreach (string s in r.Restarts)
            Console.WriteLine("        " + s);
    }

    /// <summary>One standby's cold solves along the track to its end: restarted by the rule as flown or this build's, until an iterate is through the gate.</summary>
    private static StallResult RunStall(string label, double[][] track, CatchCorridorSpec spec, bool thisBuild)
    {
        var r = new StallResult { Label = label };
        Dynamics6Dof.Params dyn = FlownParams(FlownBiasStandby);
        double dt25 = Arg("--stall-dt", 0.4), end = track[^1][0];
        double t = track[0][0];
        double[] first = State(track[0]);
        double massFloor = FlownDryKg + 0.01 * (first[13] - FlownDryKg);
        CatchCorridorValues values = FlownValues(spec, 1.0, massFloor);
        (double coast0, double burn0) = BellyflopSeeds(first, FlownTmax, spec);
        int nodes = ReplayNodes;
        while (t < end)
        {
            // A start: the coast intervals as the flights' (10 at 25 nodes, 20 at 50), seeded along the track.
            int n = nodes, c = n == ReplayNodes ? ReplayCoastIntervals : 2 * ReplayCoastIntervals;
            double[] x0 = StateAt(track, t);
            Scvx6DofSolver s = FlownSolver(dyn, x0, coast0, burn0, n, c, values, FlownFloorBuilt, out Scvx6DofConfig cfg, path: TrackSeedPath(track, t, coast0, burn0));
            try
            {
                var pricing = new FlightPricing(cfg, x0[13], true);
                double dt = n == ReplayNodes ? dt25 : 1.5 * dt25, anchor = t;
                var gates = new List<double>();
                for (int k = 1; ; k++)
                {
                    t += dt;
                    if (t > end)
                        return r;
                    x0 = StateAt(track, t);
                    // StepCold: the reference moved on in time from its anchor, shifted onto the state keeping its end, the trust region carried.
                    double elapsed = t - anchor, coastWas = s.CoastSigma, sigma = s.Sigma;
                    double coastNow = Math.Max(coastWas - elapsed, 0.0), burnNow = Math.Max(sigma - Math.Max(elapsed - coastWas, 0.0), cfg.SigmaMin);
                    var xs = new double[n * NX];
                    var us = new double[s.ReferenceU.Length];
                    Resample(s.ReferenceX, s.ReferenceU, n, c, coastWas, sigma, elapsed, coastNow, burnNow, xs, us);
                    ColdReferenceShift.Apply(xs, n, burnNow, x0, c, coastNow, keepEnd: true);
                    s.Reseed(x0, xs, us, burnNow, trustRegion: s.TrustRegion, coastSigma: coastNow);
                    anchor = t;
                    pricing.Apply(s, n, c, burnNow + coastNow, burnNow, coastNow);
                    ScvxIteration it = s.Iterate();
                    double gate = FlightGate(s, first[13], out _, out string where);
                    gates.Add(gate);
                    if (_verbose)
                        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                            $"          {label} {n} nodes it {k,2} t {t:F2} z {x0[2],5:F0}: {(it.Solved ? it.Accepted ? "accepted" : "rejected" : "FAILED")} coast {s.CoastSigma,5:F2} burn {s.Sigma,5:F2} gate {gate:F2}x ({where})"));
                    if (it.Accepted && gate <= 1.0)
                    {
                        r.ThroughT = t;
                        r.ThroughZ = x0[2];
                        r.ThroughIterations = k;
                        r.ThroughNodes = n;
                        r.ThroughGate = gate;
                        r.ThroughSigma = s.Sigma;
                        r.ThroughCoast = s.CoastSigma;
                        return r;
                    }
                    bool needsMoreNodes = k >= StallIterations && gate > 1.0;
                    double seedCoast, seedBurn;
                    (seedCoast, seedBurn) = BellyflopSeeds(x0, FlownTmax, spec);
                    bool restart;
                    bool fromIterate = false;
                    if (thisBuild)
                    {
                        (restart, double sg, double cs, fromIterate) = CatchApproachRules.CatchColdRestart(needsMoreNodes, k, StallLimit, gates, s.Sigma, s.CoastSigma, seedBurn, seedCoast,
                            iterateSeeds: r.Restarts.Count + 1 >= CatchApproachRules.CatchIterateSeedFromRestart, StallIterations);
                        if (restart)
                        {
                            // The node rung as flown (RestartCatchStandbyIfStalled): finer on NeedsMoreNodes, the cold limit's too; the catch's own count at the finest.
                            nodes = needsMoreNodes && n == ReplayNodes ? 2 * ReplayNodes : ReplayNodes;
                            (coast0, burn0) = (cs, Math.Max(sg, 2.0));
                        }
                    }
                    else
                    {
                        restart = needsMoreNodes || k >= StallLimit;
                        if (restart)
                        {
                            nodes = n == ReplayNodes ? 2 * ReplayNodes : ReplayNodes;
                            (coast0, burn0) = (seedCoast, seedBurn);
                        }
                    }
                    if (restart)
                    {
                        r.Restarts.Add(string.Create(CultureInfo.InvariantCulture,
                            $"restart at {x0[2]:F0} m ({t:F1}) after {k} iterations at {n} nodes, gate {gate:F2}x: {nodes} nodes from a {coast0:F1} s coast and a {burn0:F1} s burn ({(fromIterate ? "its iterate" : "the formula")})"));
                        break;
                    }
                }
            }
            finally
            {
                s.Dispose();
            }
        }
        return r;
    }
}
