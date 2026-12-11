using System.Globalization;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-ceiling (2026-12-10): can a catch's standby carry on from the plan its ignition search hands it? The standby's re-solves are held to the thrust ceiling its
/// guidance was built with (CatchThrustReserve), a hard row, and start in a trust region of 0.05 of full thrust. A search on a ceiling of its own, sized on a faster
/// final braking, finds a later ignition on more thrust than that, and every re-solve from its plan is refused (the 23:55 payload ship: 0.83 against 0.70).
/// On the 2026-11-29 tracks: a standby on its default ceiling, a search on the one flight builds it with (CatchThrustReserve.BuildCeiling) moving the ignition later
/// while it solves, and the standby's re-solves from the plan found, one cycle on. PASS when the plan is within the standby's ceiling and it re-solves.
/// --old-rule sizes the search's ceiling from the braking alone, as before: FAILS.
/// </summary>
internal static partial class CatchCorridorCheck
{
    /// <summary>The final braking's reserve on the 23:55 flight's searches from 2 km down: 1 less the 0.83 they were built on.</summary>
    private const double CeilingFastReserve = 0.17;

    public static int RunCatchCeiling(bool oldRule)
    {
        static string F(FormattableString s) => s.ToString(CultureInfo.InvariantCulture);
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load(KsaStarshipCatchFixture.PathOf(KsaStarshipCatchFixture.FileName20261128));
        CatchCorridorSpec spec = KsaStarshipCatchFixture.Place(file).Spec;
        double standbyShare = CatchThrustReserve.Ceiling(double.NaN, engineLit: false);
        double searchShare = CatchThrustReserve.BuildCeiling(CeilingFastReserve, engineLit: false, oldRule ? double.NaN : standbyShare);
        Console.WriteLine(F($"CATCH CEILING: a standby held to {standbyShare:F2} of full thrust, its search built on {searchShare:F2}{(oldRule ? " (--old-rule: sized on its own)" : "")}"));
        bool ok = true;
        foreach ((string name, double[][] track) in new[] { ("p2", TrackP2), ("p3", TrackP3) })
            foreach (double fromM in new[] { 1500.0, 1100.0 })
            {
                double[][] t = track[Math.Max(Array.FindIndex(track, row => row[3] <= fromM), 0)..];
                (bool pass, string text) = CeilingCase(t, spec, standbyShare, searchShare);
                ok &= pass;
                Console.WriteLine(F($"  {(pass ? "ok  " : "FAIL")} {name} from {t[0][3],4:F0} m: {text}"));
            }
        Console.WriteLine(ok ? "PASS the standby re-solves the plans its search finds" : "FAIL the standby cannot carry on from its search's plan");
        return ok ? 0 : 1;
    }

    private static (bool Pass, string Text) CeilingCase(double[][] track, CatchCorridorSpec spec, double standbyShare, double searchShare)
    {
        const int n = ReplayNodes, c = ReplayCoastIntervals, searchIterations = 8, trackIterations = 2, cycles = 5;
        const double cycleS = 0.12, stepS = 0.5, warmTrust = 0.05;
        static string F(FormattableString s) => s.ToString(CultureInfo.InvariantCulture);
        Dynamics6Dof.Params dyn = FlownParams(FlownBiasStandby);
        double now = track[0][0];
        double[] x0 = StateAt(track, now);
        CatchCorridorValues values = FlownValues(spec, 1.0, FlownDryKg + 0.01 * (x0[13] - FlownDryKg));
        (double coast0, double burn0) = BellyflopSeeds(x0, FlownTmax, spec);
        var cold = FlownCold(dyn, x0, coast0, burn0, n, c, values, FlownFloorBuilt, path: TrackSeedPath(track, now, coast0, burn0));
        using Scvx6DofSolver s = cold.S;
        if (!cold.Ok)
            return (false, "no cold plan to search from");

        // The search: the ignition pinned later by half a second while the plan still goes through flight's gate, on the search's ceiling and at the tight price.
        Scvx6DofConfig cfg = cold.Cfg;
        cfg.PlanThrustShare = searchShare;
        cold.P.Stage = FlightPricing.Stages;
        cold.P.ForceTight = true;
        double[] x = (double[])s.ReferenceX.Clone(), u = (double[])s.ReferenceU.Clone();
        double coast = s.CoastSigma, burn = s.Sigma;
        bool Solve(double[] start, double[] xs, double[] us, double b, double pinned, double trust, int iterations, out double gate, out int accepted)
        {
            cfg.CoastSigmaFixed = pinned;
            s.Reseed(start, xs, us, b, trustRegion: trust, coastSigma: pinned);
            cold.P.Apply(s, n, c, b + pinned, b, pinned);
            accepted = 0;
            for (int i = 0; i < iterations; i++)
                if (s.Iterate().Accepted)
                    accepted++;
            gate = FlightGate(s, x0[13], out _, out _);
            return accepted > 0 && gate <= 1.0;
        }
        double foundCoast = double.NaN;
        for (int i = 0; i < 40; i++)
        {
            double candidate = coast + (i == 0 ? 0.0 : stepS);
            var xs = (double[])x.Clone();
            double b = Math.Max(coast + burn - candidate, 0.5 * burn);
            ColdReferenceShift.Apply(xs, n, b, x0, c, candidate, keepEnd: true);
            if (!Solve(x0, xs, (double[])u.Clone(), b, candidate, s.TrustRegionMax, searchIterations, out _, out _))
                break;
            x = (double[])s.ReferenceX.Clone(); u = (double[])s.ReferenceU.Clone();
            coast = foundCoast = candidate; burn = s.Sigma;
        }
        if (!double.IsFinite(foundCoast))
            return (false, "the search solved nothing");
        double peak = CatchThrustReserve.PeakShare(u, n, c, FlownTmax);
        bool holds = CatchThrustReserve.Holds(u, n, c, FlownTmax, standbyShare);

        // The standby's re-solves from it, a cycle apart, the ignition locked: its own ceiling, and the trust region a warm re-solve starts at.
        cfg.PlanThrustShare = standbyShare;
        double igniteAt = now + foundCoast, t = now;
        int through = 0, taken = 0;
        for (int i = 0; i < cycles; i++)
        {
            t += cycleS;
            double left = igniteAt - t;
            var xs = new double[x.Length];
            var us = new double[u.Length];
            Resample(x, u, n, c, coast, burn, cycleS, left, burn, xs, us);
            if (Solve(StateAt(track, t), xs, us, burn, left, warmTrust, trackIterations, out _, out int accepted))
                through++;
            taken += accepted;
            if (accepted > 0)
            {
                x = (double[])s.ReferenceX.Clone(); u = (double[])s.ReferenceU.Clone(); burn = s.Sigma;
            }
            else
                (x, u) = (xs, us);
            coast = left;
        }
        return (holds && through > 0, F($"search's plan lit in {foundCoast:F1} s, top thrust {peak:F3}{(holds ? "" : " (OVER THE STANDBY'S CEILING)")}; the standby's re-solves: {through} of {cycles} through the gate, {taken} of {cycles * trackIterations} steps taken"));
    }
}
