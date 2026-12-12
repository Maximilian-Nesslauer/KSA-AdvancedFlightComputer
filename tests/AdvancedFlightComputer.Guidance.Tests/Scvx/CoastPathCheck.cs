using System.Globalization;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --coast-path: THE COAST ON THE PATH THE CRAFT FLIES (Scvx6DofConfig.CoastPathWeight, AFC_X_COAST_ON_PATH, 2026-12-11 night hunt S9). The two-phase problem of
/// --6dof-coast (a glide's last seconds as a coast, then the burn) solved cold with the coast free, then again from the same seed with a coast reference that runs off
/// the free plan sideways, from nothing at node 0 to about 60 m at the free plan's ignition (bellyflop flying a path the free coast does not), priced at a few weights.
/// The priced coast must move toward the reference and still reach the gate; and the subproblem's assembled entries and the merit's price must agree (their
/// differences between two points), so the ratio test compares like with like.
/// </summary>
internal static class CoastPathCheck
{
    private const int NX = Dynamics6Dof.NX;
    private const int NU = Dynamics6Dof.NUBase;
    private const double Dt = 0.01, Offset = 60.0;

    // --6dof-coast's glide and its fastest case: 5 s before the glide's ignition, 40 nodes, 12 in the coast.
    private static readonly double[] GlideR = [457.0, 15.0], GlideV = [-44.0, -2.0, -95.0];
    private const double GlideH = 2000.0, GlideTiltDeg = 2.0, IgnitionAlt = 240.0, BurnSeed = 5.5, Lead = 5.0;
    private const int N = 40, C = 12;

    internal static int Run(bool verbose)
    {
        SixDofRcsCheck.RcsWeight = 0.1;
        SixDofRcsCheck.RateMaxDegS = 15.0;
        SixDofRcsCheck.ProbeEps = 1e-3;
        Dynamics6Dof.RcsModel rcs = SixDofRcsCheck.RcsModel();
        const double area = 2.2;
        Dynamics6Dof.Params dyn = SixDofRcsCheck.Params(SixDofRcsCheck.MomentPerDeg(1.0 / area), rcs, area);

        // The glide on the plan's own model, its rates held at zero by the RCS, down to the ignition height; the case starts Lead s before.
        var glide = new List<(double t, double[] x)>();
        {
            double[] x = SixDofRcsCheck.State(GlideH, GlideR, GlideV, GlideTiltDeg, 16_400.0);
            var hold = new double[NU];
            double t = 0.0;
            while (x[2] > IgnitionAlt && t < 60.0)
            {
                glide.Add((t, (double[])x.Clone()));
                Damp(x, dyn, hold);
                SixDofRcsCheck.Step(x, hold, dyn, Dt);
                t += Dt;
            }
            glide.Add((t, (double[])x.Clone()));
        }
        double ignitionT = glide[^1].t;
        double[] x0 = (double[])glide.MinBy(p => Math.Abs(p.t - (ignitionT - Lead))).x.Clone();
        double[] xf = SixDofRcsCheck.Target(x0[13]);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"COAST ON PATH: from {x0[2]:F0} m, {Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4] + x0[5] * x0[5]):F0} m/s, a {Lead:F0} s coast seed, {N} nodes, {C} in the coast"));

        // Sideways: across the craft's horizontal velocity.
        double vh = Math.Sqrt(x0[3] * x0[3] + x0[4] * x0[4]);
        double sx = -x0[4] / vh, sy = x0[3] / vh;

        (Scvx6DofSolver free, int freeGate, int freeIters, double _) = Solve(dyn, x0, xf, 0.0, null, null, verbose);
        if (freeGate < 0)
        {
            Console.WriteLine("FAIL - the free coast's cold solve did not reach the gate");
            return 1;
        }
        double coastFree = free.CoastSigma;
        double[] xFree = (double[])free.ReferenceX.Clone();

        // The reference: the free plan's coast sampled every 0.1 s, moved across by Offset * t / coastFree (none at node 0, Offset at its ignition), held past it.
        int m = (int)Math.Ceiling(30.0 / 0.1) + 1;
        var times = new double[m];
        var xy = new double[2 * m];
        for (int i = 0; i < m; i++)
        {
            double t = 30.0 * i / (m - 1);
            double tc = Math.Min(t, coastFree);
            double f = Math.Clamp(tc / Math.Max(coastFree, 1e-9) * C, 0.0, C);
            int k = Math.Min((int)f, C - 1);
            double w = f - k;
            double px = xFree[k * NX] * (1 - w) + xFree[(k + 1) * NX] * w;
            double py = xFree[k * NX + 1] * (1 - w) + xFree[(k + 1) * NX + 1] * w;
            double off = Offset * tc / Math.Max(coastFree, 1e-9);
            times[i] = t;
            xy[2 * i] = px + off * sx;
            xy[2 * i + 1] = py + off * sy;
        }

        (double freeDev, double freeSide) = Deviation(xFree, coastFree, times, xy, x0, sx, sy);
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  free:        gate in {freeGate} of {freeIters} iterations, coast {coastFree:F2} s, burn {free.Sigma:F2} s, end mass {xFree[(N - 1) * NX + 13]:F0} kg; coast {freeDev:F1} m RMS off the reference, ignition {freeSide:F1} m across (reference {Offset:F0})"));

        // 0.1 and 0.3 must reach the gate and move toward the reference, more the more it is priced. 1.0 is shown, not judged: 60 m across in a 4 to 5 s ballistic
        // coast is past what the air can turn it, so a heavy price is paid in dynamics defect (virtual control) instead, and the plan stalls at the gate or over it.
        // Every weight's subproblem and merit must agree.
        bool ok = true;
        double lastDev = freeDev;
        foreach (double weight in new[] { 0.1, 0.3, 1.0 })
        {
            bool judged = weight < 0.5;
            (Scvx6DofSolver s, int gate, int iters, double lastGate) = Solve(dyn, x0, xf, weight, times, xy, verbose);
            double[] xs = (double[])s.ReferenceX.Clone();
            (double dev, double side) = Deviation(xs, s.CoastSigma, times, xy, x0, sx, sy);

            // The merit's price and the subproblem's last assembled entries, at two points: the solution, and the free plan (the reference's coast for both).
            (double aSol, double mSol) = s.CoastPathSubproblemCheck(xs);
            (double aFree, double mFree) = s.CoastPathSubproblemCheck(xFree);
            double dA = aSol - aFree, dM = mSol - mFree;
            double agree = Math.Abs(dA - dM) / Math.Max(Math.Max(Math.Abs(dA), Math.Abs(dM)), 1e-12);
            bool moved = dev < lastDev - 0.5 && side > freeSide + 1.0;
            bool same = agree < 1e-6;
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"  weight {weight,4:F1}: gate {(gate > 0 ? $"in {gate}" : "never")} of {iters} iterations (last {lastGate:F3}x), coast {s.CoastSigma:F2} s, burn {s.Sigma:F2} s, end mass {xs[(N - 1) * NX + 13]:F0} kg; coast {dev:F1} m RMS off the reference, ignition {side:F1} m across; price {s.CoastPathCostOf(xs):G4} (free plan's {s.CoastPathCostOf(xFree):G4})"));
            Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"               solution - free plan: subproblem {dA:G6}, merit {dM:G6} ({agree:E1} apart) -> {(moved ? "moved toward the reference" : "did not move further")}, {(same ? "agree" : "DISAGREE")}{(judged ? "" : " (shown, not judged on the gate or the move)")}"));
            ok &= same && (!judged || (moved && gate > 0));
            if (judged)
                lastDev = dev;
        }
        Console.WriteLine(ok ? "PASS - the priced coast moves toward the reference, more with more weight, and reaches the gate; subproblem and merit agree"
                             : "FAIL - see above");
        return ok ? 0 : 1;
    }

    /// <summary>
    /// A cold solve of the two-phase problem, the coast priced at <paramref name="weight"/> against the reference (none at 0), to 5 % of the gate or 40 iterations: the
    /// solver, the iteration it first reached the gate (-1 never), the iterations run and the last accepted iterate's defect against the gate.
    /// </summary>
    private static (Scvx6DofSolver, int, int, double) Solve(Dynamics6Dof.Params dyn, double[] x0, double[] xf, double weight, double[]? times, double[]? xy, bool verbose)
    {
        Scvx6DofConfig cfg = SixDofRcsCheck.Config(N, BurnSeed, x0, xf, dyn, C);
        cfg.CoastSigmaMax = 30.0;
        cfg.CoastPathWeight = weight;
        Scvx6DofSolver s = SixDofRcsCheck.Solver(cfg, dyn);
        ColdSeed6Dof.BuildWithCoast(x0, xf, Lead, BurnSeed, N, C, cfg, dyn, out double[] xs, out double[] us);
        if (times != null)
            s.SetCoastPathReference(times, xy);
        s.Initialize(x0, xf, xs, us, BurnSeed, coastSigmaSeed: Lead);
        double[] tol = SixDofRcsCheck.Tolerance(x0[13]);
        int toGate = -1, i = 0;
        double last = double.PositiveInfinity;
        for (i = 1; i <= 40; i++)
        {
            ScvxIteration it = s.Iterate();
            double ratio = it.Accepted ? s.WeightedDefect(tol, N - 2, 1.0, out _, out _, out _) : double.PositiveInfinity;
            if (verbose)
                Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
                    $"        {i,2}: accepted {it.Accepted,-5} rho {it.Rho,8:G3} trust {it.TrustRegion,6:G3} coast {s.CoastSigma,5:F2} burn {s.Sigma,5:F2} gate {ratio,7:F3}x merit {it.Cost:G5}"));
            if (it.Accepted) last = ratio;
            if (toGate < 0 && ratio <= 1.0) toGate = i;
            if (ratio <= 0.05) break;
        }
        return (s, toGate, Math.Min(i, 40), last);
    }

    /// <summary>The coast's nodes after node 0, each against the reference at its own time on <paramref name="coast"/>: RMS distance, m, and how far across the ignition node sits from x0's track, m.</summary>
    private static (double Rms, double Side) Deviation(double[] x, double coast, double[] times, double[] xy, double[] x0, double sx, double sy)
    {
        double sum = 0.0;
        for (int k = 1; k <= C; k++)
        {
            Scvx6DofConfig.CoastPathAt(times, xy, coast * k / C, out double px, out double py);
            double dx = x[k * NX] - px, dy = x[k * NX + 1] - py;
            sum += dx * dx + dy * dy;
        }
        // Across, against the free-flight straight track through x0 is not needed: the reference's own sideways offset is measured from the same axis.
        double side = (x[C * NX] - x0[0]) * sx + (x[C * NX + 1] - x0[1]) * sy;
        return (Math.Sqrt(sum / C), side);
    }

    /// <summary>The RCS torque that takes out the body rates over half a second (--6dof-coast's glide).</summary>
    private static void Damp(double[] x, Dynamics6Dof.Params dyn, double[] u)
    {
        Array.Clear(u);
        for (int a = 0; a < Dynamics6Dof.NRCS; a++)
        {
            double inertia = a == 0 ? dyn.Ixx : a == 1 ? dyn.Iyy : dyn.Izz;
            u[Dynamics6Dof.IRCS + a] = Math.Clamp(-inertia * x[Dynamics6Dof.IW + a] / 0.5, -dyn.Rcs!.MaxNegNm[a], dyn.Rcs.MaxPosNm[a]);
        }
    }
}
