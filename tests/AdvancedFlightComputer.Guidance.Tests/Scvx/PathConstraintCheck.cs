using System.Globalization;
using System.Reflection;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// Verifies the glideslope and climb-rate path constraints actually bind, and -
/// more importantly - that they stay SOLVABLE from a state that violates them.
///
/// A constraint with a sign error or a wrong state index does not announce
/// itself: it produces a plausible trajectory that simply ignores the corridor,
/// or one that is mysteriously infeasible. Both are worse than having no
/// constraint at all, because the overlay would draw a cone the solver was never
/// really enforcing. So this checks the corridor is respected when it should be,
/// AND that a vehicle starting outside it still gets a plan.
///
/// And the thrust acceleration limit: that it binds on a plan that would otherwise exceed it, and that the plan it gives still lands. Likewise the terminal window of it, on the last nodes alone.
/// And the ground floor of a plan that ends under its site, as a catch's does: the end is reached.
/// </summary>
internal static class PathConstraintCheck
{
    private const int NX = Dynamics6Dof.NX;
    private const int NU = Dynamics6Dof.NUBase;

    internal static int Run(string? path)
    {
        path ??= "loop_ref.csv";
        if (!File.Exists(path))
        {
            Console.Error.WriteLine($"reference not found: {path}");
            return 2;
        }

        string[] lines = File.ReadAllLines(path).Where(l => l.Length > 0 && l[0] != '#').ToArray();
        double[] Row(int i) => lines[i].Split(',')
            .Select(s => double.Parse(s, CultureInfo.InvariantCulture)).ToArray();

        double[] x0 = Row(0), xf = Row(1), xRef = Row(2);
        int n = xRef.Length / NX;

        Console.WriteLine("PATH CONSTRAINTS (glideslope + climb rate)");
        Console.WriteLine($"start ({x0[0]:F0}, {x0[1]:F0}, {x0[2]:F0}) m -> " +
                          $"target ({xf[0]:F0}, {xf[1]:F0}, {xf[2]:F0}) m");

        // Constrain to something the unconstrained solution ACTUALLY violates.
        // A cone chosen out of the air risks being so wide it never binds, which
        // would let a completely broken constraint pass the test.
        // Derive the test cone from the unconstrained solution's OWN shallowest
        // point, then demand something steeper. A cone picked out of the air is
        // either so wide it never binds - letting a completely broken constraint
        // pass - or so tight nothing can fly it.
        double shallowest = ShallowestDeg(SolveRaw(n, x0, xf, 0.0, -1.0), n, xf);
        double tight = shallowest + 10.0;
        (double freeWorst, _, double freeClimb, _) =
            Solve(n, x0, xf, 0.0, -1.0, "unconstrained", tight);
        Console.WriteLine();
        Console.WriteLine($"  unconstrained path is {shallowest:F1} deg above horizontal at its " +
                          $"shallowest, peak climb {freeClimb:+0.00;-0.00} m/s");
        Console.WriteLine($"  -> demanding {tight:F1} deg (worst {freeWorst:F0} m outside that cone) " +
                          "and vz <= 0.5 m/s");
        if (freeWorst <= 1.0)
        {
            Console.WriteLine("INCONCLUSIVE - the derived cone does not bind, so this tests nothing.");
            return 1;
        }
        Console.WriteLine();

        bool ok = CheckAccelerationMerit() && CheckSolvedAccelerationMerit(n, x0, xf);

        // Enforced: the plan must come inside the cone and stop climbing.
        (double w1, _, double c1, ScvxStatus s1) = Solve(n, x0, xf, tight, 0.5, "constrained");
        // A metre of tolerance: the corridor is enforced at the NODES and measured
        // at the same nodes, but the solve runs to a finite tolerance, so an
        // exactly-active constraint settles a hair outside.
        bool coneOk = Usable(s1) && w1 <= 1.0;
        bool climbOk = Usable(s1) && c1 <= 0.5 + 0.05;
        Console.WriteLine($"  glideslope binds       {(coneOk ? "PASS" : "FAIL")}  " +
                          $"(worst {w1:F1} m outside, was {freeWorst:F0} m)");
        Console.WriteLine($"  climb rate binds       {(climbOk ? "PASS" : "FAIL")}  " +
                          $"(worst {c1:+0.00;-0.00} vs limit 0.50 m/s)");
        ok &= coneOk && climbOk;

        // THE CASE THAT MATTERS. Node 0 is pinned by equality, so a vehicle already
        // outside the corridor cannot be brought inside AT THAT NODE by any control.
        // Hard constraints there make the problem infeasible by construction and the
        // vehicle gets no plan at all - precisely when it most needs one. Start well
        // outside the cone AND climbing, violating both at once.
        var xBad = (double[])x0.Clone();
        xBad[0] += 400.0;
        xBad[1] += 400.0;
        xBad[Dynamics6Dof.IV + 2] = +15.0;
        Console.WriteLine();
        Console.WriteLine($"  recovery start: {Violation(xBad, xf, Cot(tight)):F0} m outside the cone, " +
                          $"climbing at {xBad[Dynamics6Dof.IV + 2]:F0} m/s");

        (_, double late2, _, ScvxStatus s2) = Solve(n, xBad, xf, tight, 0.5, "violating start");
        bool solvable = Usable(s2);
        Console.WriteLine($"  still solvable         {(solvable ? "PASS" : "FAIL")}  ({s2})");
        // And it must RECOVER, not merely return something: the slack should be
        // spent near the start and the plan back inside the cone by the end.
        bool recovers = solvable && late2 <= 1.0;
        Console.WriteLine($"  re-enters the cone     {(recovers ? "PASS" : "FAIL")}  " +
                          $"(last third {late2:F1} m outside)");
        ok &= solvable && recovers;

        // ACCELERATION LIMIT, sized like the cone from the unconstrained plan's own peak, so it binds.
        Console.WriteLine();
        (double[] xFree, double[] uFree, double sigFree, _, _) = SolveFull(n, x0, xf, 0.0, -1.0, 0.0);
        double peakFree = PeakAccel(xFree, uFree, n);
        double limit = 0.75 * peakFree;
        (double[] xSoft, double[] uSoft, _, _, _) = SolveFull(n, x0, xf, 0.0, -1.0, limit);
        // The flight default allows the constraint to open. Give the limit a high price in the binding test.
        (double[] xLim, double[] uLim, double sigLim, ScvxStatus sLim, bool accepted) =
            SolveFull(n, x0, xf, 0.0, -1.0, limit, accelerationWeight: 10_000.0);
        double peakLim = PeakAccel(xLim, uLim, n);
        double miss = Math.Sqrt(Enumerable.Range(0, 3).Sum(i => Math.Pow(xLim[(n - 1) * NX + i] - xf[i], 2)));
        bool limBinds = Usable(sLim) && accepted && peakLim <= limit * 1.01;
        bool limLands = Usable(sLim) && accepted && miss <= 1.0;
        Console.WriteLine($"  unconstrained peak thrust acceleration {peakFree:F1} m/s^2 over {sigFree:F1} s -> limiting to {limit:F1}");
        Console.WriteLine($"  flight default soft limit peaks at {PeakAccel(xSoft, uSoft, n):F2} m/s^2");
        Console.WriteLine($"  acceleration binds     {(limBinds ? "PASS" : "FAIL")}  " +
                          $"({sLim}, peak {peakLim:F2} m/s^2 against {limit:F2}, burn {sigLim:F1} s)");
        Console.WriteLine($"  limited plan lands     {(limLands ? "PASS" : "FAIL")}  (terminal miss {miss:F2} m)");
        ok &= limBinds && limLands;

        // TERMINAL ACCELERATION WINDOW (Scvx6DofConfig.TerminalAccelMax): a tighter limit on the last nodes alone, at its own default price, on top of the global limit above. The globally limited plan brakes at its limit to the end, so a window just under that binds; the free plan ends near hover and would not.
        Console.WriteLine();
        int window = n / 3;
        double peakEndLim = PeakAccel(xLim, uLim, n, n - window);
        double endLimit = Math.Max(0.9 * peakEndLim, 1.12 * 9.81);
        if (peakEndLim <= endLimit * 1.02)
        {
            Console.WriteLine($"  terminal window        SKIP  (the limited plan's last {window} nodes peak at {peakEndLim:F1} m/s^2, nothing to bind)");
        }
        else
        {
            (double[] xEnd, double[] uEnd, double sigEnd, ScvxStatus sEnd, bool okEnd) =
                SolveFull(n, x0, xf, 0.0, -1.0, limit, accelerationWeight: 10_000.0, terminalAccel: (endLimit, window));
            double peakEnd = PeakAccel(xEnd, uEnd, n, n - window);
            double peakAll = PeakAccel(xEnd, uEnd, n);
            double missEnd = Math.Sqrt(Enumerable.Range(0, 3).Sum(i => Math.Pow(xEnd[(n - 1) * NX + i] - xf[i], 2)));
            bool endBinds = Usable(sEnd) && okEnd && peakEnd <= endLimit * 1.01 && peakAll <= limit * 1.01;
            bool endLands = Usable(sEnd) && okEnd && missEnd <= 1.0;
            Console.WriteLine($"  limited plan's last {window} nodes peak at {peakEndLim:F1} m/s^2 -> limiting them to {endLimit:F1}");
            Console.WriteLine($"  terminal window binds  {(endBinds ? "PASS" : "FAIL")}  ({sEnd}, window peak {peakEnd:F2} against {endLimit:F2}, whole plan {peakAll:F2} against {limit:F2}, burn {sigEnd:F1} s against {sigLim:F1})");
            Console.WriteLine($"  windowed plan lands    {(endLands ? "PASS" : "FAIL")}  (terminal miss {missEnd:F2} m)");
            ok &= endBinds && endLands;
        }

        // A CATCH ENDS BELOW ITS SITE (Scvx6DofConfig.GroundFloorFor): the site origin is the catch point and the plan ends with the centre of mass about 21 m under it.
        // The floor that was fixed at -1 m held the last node above the origin, so the plan paid the whole 20 m as terminal miss.
        Console.WriteLine();
        ok &= CheckEndBelowSite(n, x0, xf);

        Console.WriteLine();
        Console.WriteLine(ok
            ? "PASS - path constraints bind when they should and stay solvable when violated"
            : "FAIL - see above");
        return ok ? 0 : 1;
    }

    private static bool CheckEndBelowSite(int n, double[] x0, double[] xf)
    {
        const double catchEnd = -21.0;
        double shift = xf[2] - catchEnd;
        var x0c = (double[])x0.Clone();
        var xfc = (double[])xf.Clone();
        x0c[2] -= shift;
        xfc[2] -= shift;
        double Miss(double[] x) => Math.Sqrt(Enumerable.Range(0, 3).Sum(i => Math.Pow(x[(n - 1) * NX + i] - xfc[i], 2)));
        double Lowest(double[] x) => Enumerable.Range(0, n).Min(k => x[k * NX + 2]);
        (double[] xOld, _, _, ScvxStatus sOld, _) = SolveFull(n, x0c, xfc, 0.0, -1.0, 0.0, groundFloor: -1.0);
        double floor = Scvx6DofConfig.GroundFloorFor(xfc[2]);
        (double[] xNew, _, _, ScvxStatus sNew, bool okNew) = SolveFull(n, x0c, xfc, 0.0, -1.0, 0.0, groundFloor: floor);
        double missOld = Miss(xOld), missNew = Miss(xNew);
        bool lands = Usable(sNew) && okNew && missNew <= 0.1 && Lowest(xNew) >= floor - 0.05;
        // The old floor either refuses the problem outright (the end is under it) or pays the difference as terminal miss.
        bool showed = !Usable(sOld) || missOld > 5.0;
        Console.WriteLine($"  end {-xfc[2]:F1} m under the site (a catch): floor {floor:F1} m");
        Console.WriteLine($"  catch end reached      {(lands ? "PASS" : "FAIL")}  ({sNew}, terminal miss {missNew:F3} m, lowest node {Lowest(xNew):F1} m)");
        Console.WriteLine($"  fixed -1 m floor fails {(showed ? "PASS" : "FAIL")}  ({sOld}{(Usable(sOld) ? FormattableString.Invariant($", terminal miss {missOld:F1} m") : ", no plan")}: what the floor at -1 m did to a catch)");
        Console.WriteLine($"  a landing keeps -1 m   {(Scvx6DofConfig.GroundFloorFor(xf[2]) == -1.0 && Scvx6DofConfig.GroundFloorFor(0.0) == -1.0 ? "PASS" : "FAIL")}");
        return lands && showed && Scvx6DofConfig.GroundFloorFor(xf[2]) == -1.0 && Scvx6DofConfig.GroundFloorFor(0.0) == -1.0;
    }

    private static bool CheckAccelerationMerit()
    {
        const int nodes = 3;
        double[] scale = [100.0, 100.0, 800.0, 10.0];
        var free = new Scvx6DofSolver(new Scvx6DofConfig { Nodes = nodes, UScale = scale, Tmax = 2_000.0 });
        var limited = new Scvx6DofSolver(new Scvx6DofConfig
        {
            Nodes = nodes, UScale = scale, Tmax = 2_000.0, AccelMax = 10.0, AccelWeight = 42.0
        });
        var initial = new double[NX];
        initial[Dynamics6Dof.IQ] = 1.0;
        initial[Dynamics6Dof.IM] = 100.0;
        var state = new double[nodes * NX];
        var control = new double[nodes * NU];
        double[] thrusts = [1100.0, 900.0, 1300.0];
        for (int k = 0; k < nodes; k++)
        {
            initial.CopyTo(state, k * NX);
            control[k * NU + Dynamics6Dof.IT] = thrusts[k];
        }
        free.Initialize(initial, initial, state, control, sigmaSeed: 2.0);
        limited.Initialize(initial, initial, state, control, sigmaSeed: 2.0);
        double penalty = limited.Cost - free.Cost;
        bool pass = Math.Abs(penalty - 21.0) < 1e-9;
        Console.WriteLine($"  normalized acceleration merit {(pass ? "PASS" : "FAIL")} ({penalty:F4} vs 21.0000)");
        return pass;
    }

    private static bool CheckSolvedAccelerationMerit(int nodes, double[] initial, double[] terminal)
    {
        // A limit below gravity guarantees a nonzero slack on this lit descent.
        Scvx6DofSolver solver = Build(nodes, initial, terminal, 0.0, -1.0, 5.0);
        const BindingFlags members = BindingFlags.Instance | BindingFlags.NonPublic;
        Type type = typeof(Scvx6DofSolver);
        var cfg = (Scvx6DofConfig)type.GetField("_cfg", members)!.GetValue(solver)!;
        var subproblem = (Scvx6DofSubproblemScs)type.GetField("_sub", members)!.GetValue(solver)!;
        for (int attempt = 0; attempt < 8; attempt++)
        {
            double before = solver.Cost;
            ScvxIteration result = solver.Iterate();
            if (!result.Solved)
                continue;
            double[] x = subproblem.SolutionX, u = subproblem.SolutionU, virtualControl = subproblem.SolutionWv;
            double slack = subproblem.Solution[^nodes..].Sum();
            double fuel = (initial[Dynamics6Dof.IM] - x[^1]) / initial[Dynamics6Dof.IM];
            double smoothing = (double)type.GetMethod("Smoothing", members)!.Invoke(solver, [x, u])!;
            double defects = virtualControl.Select((v, i) =>
                Math.Pow(v / cfg.VirtualControlScaleOf(i % NX), 2)).Sum();
            double oldPrediction = before - (fuel + smoothing + cfg.RhoVc * defects);
            double slackCost = cfg.AccelWeight * slack / cfg.ResolvedUScale[Dynamics6Dof.IT];
            double predicted = oldPrediction - slackCost;
            // Both merits price the soft limits at the subproblem's slacks (Scvx6DofSolver.Iterate): the actual one is the true cost with its own soft-limit price swapped for them.
            double softLimits = (double)type.GetMethod("SoftLimitCost", members)!.Invoke(solver, [x, u])!;
            double actual = before - (solver.TrueCost(x, u, subproblem.SolutionSigma).Cost - softLimits + slackCost);
            double expected = actual / predicted;
            bool pass = slack > 0.0 && double.IsFinite(expected)
                && Math.Abs(actual / oldPrediction - expected) > 1e-6
                && Math.Abs(result.Rho - expected) < 1e-9;
            Console.WriteLine($"  solved acceleration merit {(pass ? "PASS" : "FAIL")} (ratio {result.Rho:F6} vs {expected:F6})");
            return pass;
        }
        Console.WriteLine("  solved acceleration merit FAIL (no usable acceleration subproblem)");
        return false;
    }

    /// <summary>
    /// A plan we could actually fly. IterationLimit counts: the reference trajectory
    /// is still a valid, constraint-respecting plan, it simply stopped improving -
    /// which is the normal outcome under a real-time iteration budget.
    /// </summary>
    private static bool Usable(ScvxStatus s) =>
        s is ScvxStatus.Converged or ScvxStatus.IterationLimit;

    /// <summary>
    /// How far OUTSIDE the cone a point is, in metres: horizontal distance minus
    /// the cone's radius at that height. Negative means inside.
    ///
    /// Measured as a distance rather than an angle on purpose. Near the target both
    /// the horizontal and vertical offsets go to zero, so the approach ANGLE is
    /// atan2(tiny, tiny) - numerically meaningless exactly where the trajectory
    /// spends its last nodes, and it reads ~90 degrees for a perfectly good
    /// trajectory. The violation is the quantity the constraint actually states and
    /// it degrades gracefully to 0 at the target.
    /// </summary>
    private static double Violation(ReadOnlySpan<double> x, ReadOnlySpan<double> xf, double cot)
    {
        double dx = x[0] - xf[0], dy = x[1] - xf[1], dz = x[2] - xf[2];
        return Math.Sqrt(dx * dx + dy * dy) - cot * dz;
    }

    /// <summary>
    /// The shallowest angle above the target's horizontal plane that a trajectory
    /// reaches - the value the glideslope constraint would have to beat to bind.
    ///
    /// Nodes closer than 20 m to the target are skipped: there both offsets go to
    /// zero and the angle is atan2(tiny, tiny), which is numerically meaningless
    /// and would dominate the minimum with noise.
    /// </summary>
    private static double ShallowestDeg(double[] x, int n, double[] xf)
    {
        double min = 90.0;
        for (int k = 1; k < n; k++)
        {
            double dx = x[k * NX + 0] - xf[0], dy = x[k * NX + 1] - xf[1];
            double dz = x[k * NX + 2] - xf[2];
            double horiz = Math.Sqrt(dx * dx + dy * dy);
            if (Math.Sqrt(horiz * horiz + dz * dz) < 20.0) continue;
            min = Math.Min(min, Math.Atan2(dz, horiz) * 180.0 / Math.PI);
        }
        return min;
    }

    private static double Cot(double deg) =>
        1.0 / Math.Tan(Math.Clamp(deg, 1e-3, 89.999) * Math.PI / 180.0);

    /// <summary>The converged trajectory alone, for sizing the test before running it.</summary>
    private static double[] SolveRaw(int n, double[] x0, double[] xf, double glideDeg, double vzMax)
    {
        var prev = Console.Out;
        Console.SetOut(System.IO.TextWriter.Null);
        try { return SolveInner(n, x0, xf, glideDeg, vzMax).x; }
        finally { Console.SetOut(prev); }
    }

    private static (double worst, double late, double worstClimb, ScvxStatus status) Solve(
        int n, double[] x0, double[] xf, double glideDeg, double vzMax, string label,
        double measureDeg = 30.0)
    {
        (double[] x, ScvxStatus status, int iters, string why) =
            SolveInner(n, x0, xf, glideDeg, vzMax);

        double cot = Cot(glideDeg > 0.0 ? glideDeg : measureDeg);
        double worst = double.NegativeInfinity, late = double.NegativeInfinity;
        double worstClimb = double.NegativeInfinity;
        // From node 1: node 0 is the pinned initial state and is deliberately
        // exempt, so including it would measure the disturbance, not the plan.
        for (int k = 1; k < n; k++)
        {
            double v = Violation(x.AsSpan(k * NX, NX), xf, cot);
            worst = Math.Max(worst, v);
            if (k >= 2 * n / 3) late = Math.Max(late, v);   // has it re-entered by the end?
            worstClimb = Math.Max(worstClimb, x[k * NX + Dynamics6Dof.IV + 2]);
        }
        Console.WriteLine($"  [{label,-16}] {status,-16} iters {iters,3}  " +
                          $"worst outside cone {worst,8:F1} m  (last third {late,8:F1} m)  " +
                          $"worst climb {worstClimb,+6:F2} m/s" + why);
        return (worst, late, worstClimb, status);
    }

    /// <summary>The largest thrust acceleration, T / m, over a plan's nodes.</summary>
    private static double PeakAccel(double[] x, double[] u, int n, int from = 0)
    {
        double peak = 0.0;
        for (int k = Math.Max(from, 0); k < n; k++)
            peak = Math.Max(peak, u[k * NU + Dynamics6Dof.IT] / x[k * NX + Dynamics6Dof.IM]);
        return peak;
    }

    /// <summary>A solve with its controls and burn time, for the acceleration limit.</summary>
    private static (double[] x, double[] u, double sigma, ScvxStatus status, bool accepted) SolveFull(
        int n, double[] x0, double[] xf, double glideDeg, double vzMax, double accelMax,
        double? accelerationWeight = null, (double Max, int Nodes)? terminalAccel = null, double groundFloor = -1.0)
    {
        var prev = Console.Out;
        Console.SetOut(System.IO.TextWriter.Null);
        try
        {
            Scvx6DofSolver solver = Build(n, x0, xf, glideDeg, vzMax, accelMax, accelerationWeight, terminalAccel, groundFloor);
            ScvxStatus status = solver.Solve(maxIterations: 150);
            return (solver.ReferenceX, solver.ReferenceU, solver.Sigma, status, solver.Trace.Any(step => step.Accepted));
        }
        finally { Console.SetOut(prev); }
    }

    private static (double[] x, ScvxStatus status, int iters, string why) SolveInner(
        int n, double[] x0, double[] xf, double glideDeg, double vzMax)
    {
        Scvx6DofSolver solver = Build(n, x0, xf, glideDeg, vzMax, 0.0);
        ScvxStatus status = solver.Solve(maxIterations: 150);
        string why = status == ScvxStatus.Failed
            ? $"   why: {solver.LastFailureReason}{Environment.NewLine}{solver.DiagnoseUnbounded().TrimEnd()}"
            : "";
        return (solver.ReferenceX, status, solver.IterationCount, why);
    }

    private static Scvx6DofSolver Build(int n, double[] x0, double[] xf, double glideDeg, double vzMax, double accelMax,
                                      double? accelerationWeight = null, (double Max, int Nodes)? terminalAccel = null, double groundFloor = -1.0)
    {
        var cfg = new Scvx6DofConfig
        {
            Nodes = n,
            GlideSlopeDeg = glideDeg,
            VzMax = vzMax,
            ProximalWeight = 0.05,
            AccelMax = accelMax,
            AccelWeight = accelerationWeight ?? new Scvx6DofConfig().AccelWeight,
            TerminalAccelMax = terminalAccel?.Max ?? 0.0,
            TerminalAccelNodes = terminalAccel?.Nodes ?? 0,
            GroundFloor = groundFloor,
        };

        double m0 = x0[Dynamics6Dof.IM];
        var xSeed = new double[n * NX];
        var uSeed = new double[n * NU];
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            for (int i = 0; i < 3; i++)
            {
                xSeed[k * NX + i] = x0[i] + t * (xf[i] - x0[i]);
                xSeed[k * NX + 3 + i] = x0[3 + i] + t * (xf[3 + i] - x0[3 + i]);
            }
            xSeed[k * NX + Dynamics6Dof.IQ] = 1.0;
            xSeed[k * NX + Dynamics6Dof.IM] = m0 + t * (0.92 * m0 - m0);
            uSeed[k * NU + Dynamics6Dof.IT] = 1.05 * m0 * 9.81;
        }

        var solver = new Scvx6DofSolver(cfg) { SubproblemEps = Scvx6DofSolver.RealTimeEps };
        solver.Initialize(x0, xf, xSeed, uSeed, sigmaSeed: 12.0);
        return solver;
    }
}
