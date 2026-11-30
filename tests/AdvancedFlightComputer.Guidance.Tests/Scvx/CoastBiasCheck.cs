using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --coast-bias (Q3, 2026-11-30): does the coast see the learnt acceleration bias? Ksa6DofGuidance.CommitInputs writes the bias into the burn's params (Gz) every
/// dispatch; the solver's coast params are a copy made when it was built (Scvx6DofSolver._dynCoast = _dyn.WithEngineOff()). Builds a plan, then moves Gz by
/// +0.65 m/s^2 as CommitInputs does, and prints how each interval's vertical-velocity defect moves: the burn's by -0.65 dt, the coast's by the same since the coast
/// follows the burn's model (Scvx6DofSolver.CoastFollowsDyn, the default), by nothing with AFC_X_COAST_BIAS=0. Passes when each moves as its setting says.
/// </summary>
internal static partial class CatchCorridorCheck
{
    public static int RunCoastBias()
    {
        Dynamics6Dof.Params dyn = Params();
        double[] x0 = new double[14];
        x0[2] = 1400.0; x0[5] = -47.5; x0[6] = Math.Cos(Math.PI / 4); x0[7] = Math.Sin(Math.PI / 4); x0[13] = 106_000.0;
        const int n = 25, c = 10;
        Scvx6DofSolver s = FlownSolver(dyn, x0, 20.0, 12.0, n, c, null, FlownFloorBuilt, out _);
        double[] x = (double[])s.ReferenceX.Clone();
        double[]? before = s.IntervalDefects(x);
        dyn.Gz += 0.65;   // CommitInputs: base gravity plus the learnt bias, on the burn's params
        double[]? after = s.IntervalDefects(x);
        if (before == null || after == null) { Console.WriteLine("no defects"); return 1; }
        Console.WriteLine($"AFC_X_COAST_BIAS={Environment.GetEnvironmentVariable("AFC_X_COAST_BIAS") ?? "(unset)"}: change of each interval's vz defect when Gz moves +0.65 m/s^2");
        double coastMove = 0, burnMove = 0;
        for (int k = 0; k < n - 1; k++)
        {
            double d = after[k * 14 + 5] - before[k * 14 + 5];
            double dt = Scvx6DofSolver.NodeTime(k + 1, n, c, s.Sigma, s.CoastSigma) - Scvx6DofSolver.NodeTime(k, n, c, s.Sigma, s.CoastSigma);
            Console.WriteLine($"  interval {k,2} {(k < c ? "coast" : "burn ")} dt {dt:F2} s  d(vz defect) {d,7:F3} m/s  = {(dt > 0 ? d / dt : 0),6:F2} m/s^2");
            if (k < c) coastMove += d; else burnMove += d;
        }
        Console.WriteLine($"  sum: coast {coastMove:F3} m/s over {s.CoastSigma:F1} s, burn {burnMove:F3} m/s over {s.Sigma:F1} s");
        // THE CHECK: the burn's defect moves by the bias over its time either way; the coast's by the same rate when it follows the burn's model
        // (Scvx6DofSolver.CoastFollowsDyn, the default since 2026-11-30), by nothing with the old copy (AFC_X_COAST_BIAS=0).
        double coastWant = Scvx6DofSolver.CoastFollowsDyn ? -0.65 * s.CoastSigma : 0.0;
        bool ok = Math.Abs(burnMove + 0.65 * s.Sigma) < 1e-6 && Math.Abs(coastMove - coastWant) < 1e-6;
        Console.WriteLine(ok ? $"PASS coast follows the burn's model: {Scvx6DofSolver.CoastFollowsDyn}" : $"FAIL coast moved {coastMove:F3} m/s, wanted {coastWant:F3}");
        return ok ? 0 : 1;
    }
}
