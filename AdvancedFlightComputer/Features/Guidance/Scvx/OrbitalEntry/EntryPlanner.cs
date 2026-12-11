using System.Diagnostics;
using AdvancedFlightComputer.Guidance.Conic;

namespace AdvancedFlightComputer.Guidance.Scvx.OrbitalEntry;

/// <summary>
/// The orbital entry planner: chooses vertical lift over drag against energy so the vehicle reaches the hand-over over its target, inside the heating, dynamic-pressure and load limits, with the least heat load.
///
///   minimise   Q/Q_seed + w_du sum((u_{k+1}-u_k)/U_s)^2 + penalties
///   subject to x_0 = measured; x_{k+1} = Phi(x_k, u_k, u_{k+1}) (linearised); s_N = 0 (soft);
///              r_N in the hand-over box (soft); r_k >= floor(e_k) (soft);
///              L/D cos(bank_max) &lt;= u_k &lt;= L/D cos(bank_min); |u_{k+1}-u_k| within the roll rate.
///
/// Only the dynamics are nonlinear, so this is SCvx with a light touch: exact discretisation by RK4 multiple shooting, Jacobians by central differences, virtual control and L1 slacks priced as exact penalties, an L-infinity trust region accepted on the true merit. Each subproblem is a small QP solved by Clarabel. The heat-load objective, 1/(C_D sqrt(rho)) per unit energy, is convex in altitude for an exponential atmosphere and enters as its second-order expansion.
/// </summary>
public sealed class EntryPlanner
{
    const int NX = EntryDynamics.NX;
    const int IR = EntryDynamics.IR, IG = EntryDynamics.IG, IS = EntryDynamics.IS;

    // Scales for the trust region, penalties and the gate: 5 km, 1 deg, 20 km of range; 0.1 of vertical L/D.
    static double[] StateScale(double r0) => [5_000.0 / r0, Math.PI / 180.0, 20_000.0 / r0];
    const double US = 0.1;

    public sealed class Result
    {
        public EntryPlan? Plan { get; init; }
        public string Why { get; init; } = "";
    }

    /// <summary>The final energy from the hand-over altitude and Mach.</summary>
    public static double FinalEnergy(EntryModel model, EntryConfig cfg)
    {
        double rf = 1.0 + cfg.HandoverAltitude / model.BodyRadius;
        double vf = cfg.HandoverMach * model.SpeedOfSound(cfg.HandoverAltitude) / model.SpeedUnit;
        return EntryDynamics.Energy(rf, vf);
    }

    /// <summary>
    /// Solve from the state (e0, x0). <paramref name="warm"/>, if given, seeds the control; otherwise a constant-bank seed is found by bisection on range.
    /// </summary>
    public Result Solve(EntryModel model, EntryConfig cfg, double e0, ReadOnlySpan<double> x0In, EntryPlan? warm)
    {
        var sw = Stopwatch.StartNew();
        var dyn = new EntryDynamics(model);
        double r0m = model.BodyRadius;
        double[] xs = StateScale(r0m);
        double[] x0 = x0In.ToArray();
        double ef = FinalEnergy(model, cfg);
        if (e0 >= ef) return new Result { Why = "past the hand-over energy" };
        // The range to go at the hand-over: what the terminal descent after it covers (bellyflop's glide), so the entry aims at the ground through it. Zero aims the hand-over itself at the site.
        double sT = cfg.TerminalRangeM / r0m;
        // The reach band, or the point itself: the range is priced outside [sLo, sHi].
        bool band = cfg.HasRangeBand;
        double sLo = band ? Math.Min(cfg.TerminalRangeShortM / r0m, sT) : sT;
        double sHi = band ? Math.Max(cfg.TerminalRangeLongM / r0m, sT) : sT;
        var tb = new TerminalBand(sT, sLo, sHi, band ? cfg.RangeBandShare : cfg.TargetShare, band ? cfg.RangePullShare : 0.0);

        int n = Math.Max(cfg.Nodes, 8);
        double[] e = Grid(e0, ef, x0[IR], cfg, r0m, n);

        // Fixed per-node data: the floors depend on energy alone.
        var floor = new double[n];
        for (int k = 0; k < n; k++) floor[k] = dyn.FloorRadius(e[k], cfg);
        double rfMin = 1.0 + (cfg.HandoverAltitude - cfg.HandoverAltitudeTol) / r0m;
        double rfMax = 1.0 + (cfg.HandoverAltitude + cfg.HandoverAltitudeTol) / r0m;
        double cosMax = Math.Cos(cfg.BankMaxDeg * Math.PI / 180.0);
        double cosMin = Math.Cos(cfg.PlanBankMinDeg * Math.PI / 180.0);
        double rollRate = cfg.RollRateDegS * Math.PI / 180.0 * model.TimeUnit * cfg.PlanRollRateShare;

        // ---- Seed ----
        var x = new double[n, NX];
        var u = new double[n];
        bool cold = warm == null;
        if (warm != null)
        {
            for (int k = 0; k < n; k++) u[k] = warm.At(e[k]).U;
            Shoot(dyn, cfg, e, x0, u, x);
        }
        else
        {
            ColdSeed(dyn, cfg, e, x0, cosMin, cosMax, sT, u, x);
        }
        ClampToBounds(dyn, e, x, u, cosMin, cosMax);
        Shoot(dyn, cfg, e, x0, u, x);

        var c = TrapezoidWeights(e);
        // The corridor at each node, for the margin term: the range the craft can still fly from the seed's state there (ReachBand).
        ReachBand(dyn, cfg, e, x, cosMin, cosMax, out double[] sShort, out double[] sLong);
        double widest = 0;
        for (int k = 0; k < n; k++) widest = Math.Max(widest, 0.5 * (sLong[k] - sShort[k]));
        for (int k = 0; k < n; k++) { sShort[k] += sT; sLong[k] += sT; }
        var corridor = new CorridorMargin(sShort, sLong, Math.Max(0.25 * widest, 50_000.0 / r0m));
        double qRef = 0;
        for (int k = 0; k < n; k++) qRef += c[k] * dyn.HeatPerEnergy(e[k], x[k, IR]);
        qRef = Math.Max(qRef, 1e-12);

        // The plan before, on this grid, for the consistency term: a re-solve stays near what is being flown.
        double[]? uPrev = null;
        if (warm != null)
        {
            uPrev = new double[n];
            for (int k = 0; k < n; k++) uPrev[k] = warm.At(e[k]).U;
        }

        var lin = new Linearisation(n);
        double eta = cold ? 2.0 : 1.0;
        int maxIter = cold ? cfg.ColdIterations : cfg.WarmIterations;
        int iter = 0;
        double maxDefect = double.PositiveInfinity;
        double lastStep = double.PositiveInfinity;

        for (; iter < maxIter; iter++)
        {
            Linearise(dyn, cfg, e, x, u, lin);
            maxDefect = MaxScaledDefect(lin, xs, n);
            // Done once the plan is well inside the gate and the steps have become small: the rest of the iterations would only polish it.
            if (iter > 0 && maxDefect <= 0.25 * cfg.GateDefect && lastStep < 0.02
                && tb.Outside(x[n - 1, IS]) * r0m <= 0.25 * cfg.GateRangeM)
                break;
            double jRef = Merit(dyn, cfg, e, x, u, lin.Defect, c, qRef, floor, rfMin, rfMax, tb, xs, uPrev, corridor);

            var sub = BuildAndSolve(dyn, cfg, e, x0, x, u, lin, c, qRef, floor, rfMin, rfMax, tb,
                                    cosMin, cosMax, rollRate, xs, eta, uPrev, corridor, out double jLin);
            if (sub == null)
            {
                eta *= 0.5;
                if (eta < 1e-3) break;
                continue;
            }
            var (xc, uc) = sub.Value;

            var defC = new double[n - 1, NX];
            Defects(dyn, cfg, e, xc, uc, defC);
            double jCand = Merit(dyn, cfg, e, xc, uc, defC, c, qRef, floor, rfMin, rfMax, tb, xs, uPrev, corridor);

            double predicted = jRef - jLin;
            double actual = jRef - jCand;
            double step = MaxScaledStep(x, u, xc, uc, xs, n);
            if (predicted <= 1e-9 * (1 + Math.Abs(jRef)))
            {
                if (actual >= 0) { Copy(xc, uc, x, u); }
                break;
            }
            double ratio = actual / predicted;
            if (ratio < 0.1)
            {
                eta *= 0.5;
                if (eta < 1e-3) break;
                continue;
            }
            Copy(xc, uc, x, u);
            lastStep = step;
            if (ratio < 0.25) eta *= 0.5;
            else if (ratio > 0.7) eta = Math.Min(eta * 2.0, 20.0);
            // A small step ends the solve only once the defect is inside the gate: before that the next iterations still close it.
            if (step < 1e-3 && MaxScaledDefectOf(dyn, cfg, e, x, u, xs) <= cfg.GateDefect) { iter++; break; }
        }

        Linearise(dyn, cfg, e, x, u, lin);
        maxDefect = MaxScaledDefect(lin, xs, n);
        double rangeErr = (x[n - 1, IS] - sT) * r0m;
        // Inside the band a plan reaches: the gate is on how far outside it the plan ends.
        double outsideM = tb.Outside(x[n - 1, IS]) * r0m;
        bool ok = maxDefect <= cfg.GateDefect && outsideM <= cfg.GateRangeM;

        var plan = Publish(dyn, cfg, e, x, u, floor, cosMin, ok, iter, maxDefect, rangeErr,
                           sw.Elapsed.TotalMilliseconds, cold);
        string why = ok ? "" : maxDefect > cfg.GateDefect
            ? $"defect {maxDefect:F3} over the gate"
            : band ? $"ends {outsideM / 1000:F1} km outside bellyflop's reach" : $"misses the target by {rangeErr / 1000:F1} km";
        return new Result { Plan = plan, Why = why };
    }

    // ---------------------------------------------------------------- grid and seed

    /// <summary>Nodes evenly spaced in speed at a mean radius, so the low-speed end is not starved.</summary>
    internal static double[] Grid(double e0, double ef, double r0, EntryConfig cfg, double bodyR, int n)
    {
        double rBar = 0.5 * (r0 + 1.0 + cfg.HandoverAltitude / bodyR);
        var e = new double[n];
        double v0 = EntryDynamics.Speed(e0, rBar), vf = EntryDynamics.Speed(ef, rBar);
        bool bySpeed = v0 > vf && vf > 0;
        for (int k = 0; k < n; k++)
        {
            double t = (double)k / (n - 1);
            if (bySpeed)
            {
                double v = v0 + (vf - v0) * t;
                e[k] = 1.0 / rBar - 0.5 * v * v;
            }
            else e[k] = e0 + (ef - e0) * t;
        }
        e[0] = e0;
        e[n - 1] = ef;
        return e;
    }

    static void ColdSeed(EntryDynamics dyn, EntryConfig cfg, double[] e, double[] x0,
                         double cosMin, double cosMax, double sT, double[] u, double[,] x)
    {
        int n = e.Length;
        double FinalRange(double lambda)
        {
            ShootConstantBank(dyn, cfg, e, x0, lambda, u, x);
            return x[n - 1, IS] - sT;
        }
        double lo = Math.Min(cosMax, cosMin), hi = Math.Max(cosMax, cosMin);     // more lift flies further, leaving less range to go
        double fLo = FinalRange(lo), fHi = FinalRange(hi);
        double best;
        if (fHi > 0) best = hi;              // short even fully lifted
        else if (fLo < 0) best = lo;         // long even at the largest bank
        else
        {
            for (int i = 0; i < 30; i++)
            {
                double mid = 0.5 * (lo + hi);
                if (FinalRange(mid) > 0) lo = mid; else hi = mid;
            }
            best = 0.5 * (lo + hi);
        }
        ShootConstantBank(dyn, cfg, e, x0, best, u, x);
    }

    /// <summary>Fly a constant cos(bank): u_k = lambda L/D at each node's Mach.</summary>
    static void ShootConstantBank(EntryDynamics dyn, EntryConfig cfg, double[] e, double[] x0, double lambda, double[] u, double[,] x)
    {
        int n = e.Length;
        Span<double> xa = stackalloc double[NX];
        Span<double> xb = stackalloc double[NX];
        x0.CopyTo(xa);
        for (int j = 0; j < NX; j++) x[0, j] = x0[j];
        u[0] = lambda * dyn.LiftToDrag(e[0], x0[IR]);
        for (int k = 0; k < n - 1; k++)
        {
            dyn.Propagate(e[k], e[k + 1], xa, u[k], u[k], cfg.SubSteps, xb);
            u[k + 1] = lambda * dyn.LiftToDrag(e[k + 1], xb[IR]);
            for (int j = 0; j < NX; j++) x[k + 1, j] = xb[j];
            xb.CopyTo(xa);
        }
    }

    /// <summary>Single shooting with the first-order-hold control.</summary>
    static void Shoot(EntryDynamics dyn, EntryConfig cfg, double[] e, double[] x0, double[] u, double[,] x)
    {
        int n = e.Length;
        Span<double> xa = stackalloc double[NX];
        Span<double> xb = stackalloc double[NX];
        x0.CopyTo(xa);
        for (int j = 0; j < NX; j++) x[0, j] = x0[j];
        for (int k = 0; k < n - 1; k++)
        {
            dyn.Propagate(e[k], e[k + 1], xa, u[k], u[k + 1], cfg.SubSteps, xb);
            for (int j = 0; j < NX; j++) x[k + 1, j] = xb[j];
            xb.CopyTo(xa);
        }
    }

    static void ClampToBounds(EntryDynamics dyn, double[] e, double[,] x, double[] u, double cosMin, double cosMax)
    {
        for (int k = 0; k < e.Length; k++)
        {
            double ld = dyn.LiftToDrag(e[k], x[k, IR]);
            double a = ld * cosMax, b = ld * cosMin;
            u[k] = Math.Clamp(u[k], Math.Min(a, b), Math.Max(a, b));
        }
    }

    static double[] TrapezoidWeights(double[] e)
    {
        int n = e.Length;
        var c = new double[n];
        for (int k = 0; k < n - 1; k++)
        {
            double h = e[k + 1] - e[k];
            c[k] += 0.5 * h;
            c[k + 1] += 0.5 * h;
        }
        return c;
    }

    // ---------------------------------------------------------------- linearisation

    sealed class Linearisation(int n)
    {
        public readonly double[,,] A = new double[n - 1, NX, NX];
        public readonly double[,] Bm = new double[n - 1, NX];
        public readonly double[,] Bp = new double[n - 1, NX];
        public readonly double[,] Phi = new double[n - 1, NX];
        public readonly double[,] Defect = new double[n - 1, NX];
    }

    /// <summary>The intervals in turn, or spread over the thread pool where <see cref="EntryConfig.ParallelLinearise"/> allows it. In the game the planner keeps to its own thread: pool work there has waited seconds behind the game's own.</summary>
    static void For(EntryConfig cfg, int count, Action<int> body)
    {
        if (cfg.ParallelLinearise)
            Parallel.For(0, count, body);
        else
            for (int k = 0; k < count; k++) body(k);
    }

    static readonly double[] Hx = [1e-7, 1e-6, 1e-7];
    const double Hu = 1e-5;

    static void Linearise(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double[] u, Linearisation lin)
    {
        int n = e.Length;
        For(cfg, n - 1, k =>
        {
            Span<double> xk = stackalloc double[NX];
            Span<double> xp = stackalloc double[NX];
            Span<double> fp = stackalloc double[NX];
            Span<double> fm = stackalloc double[NX];
            for (int j = 0; j < NX; j++) xk[j] = x[k, j];
            dyn.Propagate(e[k], e[k + 1], xk, u[k], u[k + 1], cfg.SubSteps, fp);
            for (int j = 0; j < NX; j++)
            {
                lin.Phi[k, j] = fp[j];
                lin.Defect[k, j] = fp[j] - x[k + 1, j];
            }
            for (int i = 0; i < NX; i++)
            {
                xk.CopyTo(xp);
                xp[i] += Hx[i];
                dyn.Propagate(e[k], e[k + 1], xp, u[k], u[k + 1], cfg.SubSteps, fp);
                xk.CopyTo(xp);
                xp[i] -= Hx[i];
                dyn.Propagate(e[k], e[k + 1], xp, u[k], u[k + 1], cfg.SubSteps, fm);
                for (int j = 0; j < NX; j++) lin.A[k, j, i] = (fp[j] - fm[j]) / (2 * Hx[i]);
            }
            dyn.Propagate(e[k], e[k + 1], xk, u[k] + Hu, u[k + 1], cfg.SubSteps, fp);
            dyn.Propagate(e[k], e[k + 1], xk, u[k] - Hu, u[k + 1], cfg.SubSteps, fm);
            for (int j = 0; j < NX; j++) lin.Bm[k, j] = (fp[j] - fm[j]) / (2 * Hu);
            dyn.Propagate(e[k], e[k + 1], xk, u[k], u[k + 1] + Hu, cfg.SubSteps, fp);
            dyn.Propagate(e[k], e[k + 1], xk, u[k], u[k + 1] - Hu, cfg.SubSteps, fm);
            for (int j = 0; j < NX; j++) lin.Bp[k, j] = (fp[j] - fm[j]) / (2 * Hu);
        });
    }

    static void Defects(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double[] u, double[,] def)
    {
        int n = e.Length;
        For(cfg, n - 1, k =>
        {
            Span<double> xk = stackalloc double[NX];
            Span<double> f = stackalloc double[NX];
            for (int j = 0; j < NX; j++) xk[j] = x[k, j];
            dyn.Propagate(e[k], e[k + 1], xk, u[k], u[k + 1], cfg.SubSteps, f);
            for (int j = 0; j < NX; j++) def[k, j] = f[j] - x[k + 1, j];
        });
    }

    static double MaxScaledDefect(Linearisation lin, double[] xs, int n)
    {
        double m = 0;
        for (int k = 0; k < n - 1; k++)
            for (int j = 0; j < NX; j++) m = Math.Max(m, Math.Abs(lin.Defect[k, j]) / xs[j]);
        return m;
    }

    static double MaxScaledDefectOf(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double[] u, double[] xs)
    {
        int n = e.Length;
        var def = new double[n - 1, NX];
        Defects(dyn, cfg, e, x, u, def);
        double m = 0;
        for (int k = 0; k < n - 1; k++)
            for (int j = 0; j < NX; j++) m = Math.Max(m, Math.Abs(def[k, j]) / xs[j]);
        return m;
    }

    static double MaxScaledStep(double[,] x, double[] u, double[,] xc, double[] uc, double[] xs, int n)
    {
        double m = 0;
        for (int k = 0; k < n; k++)
        {
            for (int j = 0; j < NX; j++) m = Math.Max(m, Math.Abs(xc[k, j] - x[k, j]) / xs[j]);
            m = Math.Max(m, Math.Abs(uc[k] - u[k]) / US);
        }
        return m;
    }

    static void Copy(double[,] xs, double[] us, double[,] xd, double[] ud)
    {
        Array.Copy(xs, xd, xs.Length);
        Array.Copy(us, ud, us.Length);
    }

    // ---------------------------------------------------------------- merit

    /// <summary>The true cost of a trajectory: heat, smoothness and exact penalties on what it violates.</summary>
    static double Merit(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double[] u, double[,] def,
                        double[] c, double qRef, double[] floor, double rfMin, double rfMax, TerminalBand tb, double[] xs, double[]? uPrev, CorridorMargin corridor)
    {
        int n = e.Length;
        double heat = 0;
        for (int k = 0; k < n; k++) heat += c[k] * dyn.HeatPerEnergy(e[k], x[k, IR]);
        double j = cfg.HeatWeight * heat / qRef + ShapeCost(cfg, u, uPrev) + corridor.Cost(cfg, x, n);
        double pen = 0;
        for (int k = 0; k < n - 1; k++)
            for (int i = 0; i < NX; i++) pen += Math.Abs(def[k, i]) / xs[i];
        pen += SlackPenalty(cfg, x, floor, rfMin, rfMax, tb, xs, n);
        return j + cfg.PenaltyWeight * pen;
    }

    /// <summary>The corridor's middle and half-width at each node, rad of range to go, for the margin term.</summary>
    sealed class CorridorMargin(double[] sShort, double[] sLong, double halfFloor)
    {
        public readonly double[] Mid = Mids(sShort, sLong);
        public readonly double[] Half = Halves(sShort, sLong, halfFloor);

        static double[] Mids(double[] a, double[] b) { var m = new double[a.Length]; for (int k = 0; k < a.Length; k++) m[k] = 0.5 * (a[k] + b[k]); return m; }

        // Floored: the corridor closes to nothing at the hand-over, and weighted by 1/half^2 the last nodes would be stiff enough that a warm re-solve could not close its defects (2026-11-21 offline: 82 of 113 refused).
        static double[] Halves(double[] a, double[] b, double floor)
        {
            var m = new double[a.Length];
            for (int k = 0; k < a.Length; k++) m[k] = Math.Max(0.5 * (b[k] - a[k]), floor);
            return m;
        }

        /// <summary>sum over the nodes before the last of ((s - mid) / half)^2 / n: zero in the middle, one per node at an edge. The last node is the hand-over, where the range to go is zero by the terminal condition.</summary>
        public double Cost(EntryConfig cfg, double[,] x, int n)
        {
            if (!(cfg.CorridorWeight > 0)) return 0;
            double j = 0;
            for (int k = 0; k < n - 1; k++)
            {
                double d = (x[k, IS] - Mid[k]) / Half[k];
                j += d * d;
            }
            return cfg.CorridorWeight * j / n;
        }
    }

    /// <summary>
    /// THE CORRIDOR: the range the craft can still fly from each node of a trajectory to the hand-over, rad (the range left, the terminal range not added), flown with the planner's own dynamics from that node's state - its altitude and flight path angle, not an assumed glide.
    ///  LONG: full lift up (the lateral-reserve bank, BankMinDeg, or the crossrange's if more: PlanBankMinDeg) all the way.
    ///  SHORT: full lift down (BankMaxDeg) until the craft is down at the floor it can hold, then along that floor (range per energy 1/D there).
    ///  THE FLOOR IT CAN HOLD (HeldFloor): each path limit's own floor where the glide at full lift lies below it; a limit the craft cannot hold at an energy - its floor above even that glide, as a heating limit under the craft's least peak - does not bound it there, since every flight breaks it.
    /// WHY (2026-11-25): the quadrature this replaces put a 450 t Starship at L/D 0.29 already on the floor and already on the glide at the start of the air, and took the heating floor it cannot hold as its most drag: a 50 km corridor, 2034-2086 km, that a converged plan from 1983 km and the aim's check from 2192 km both flew outside.
    /// </summary>
    static void ReachBand(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double cosMin, double cosMax,
                          out double[] sShort, out double[] sLong, bool firstOnly = false)
    {
        int n = e.Length;
        sShort = new double[firstOnly ? 1 : n];
        sLong = new double[firstOnly ? 1 : n];
        double[] floor = HeldFloor(dyn, cfg, e, cosMin);
        // Range along the floor from each node to the end.
        var alongFloor = new double[n];
        for (int k = n - 2; k >= 0; k--)
        {
            double h = e[k + 1] - e[k];
            double i0 = 1.0 / Math.Max(dyn.Drag(e[k], floor[k]), EntryDynamics.DragFloor);
            double i1 = 1.0 / Math.Max(dyn.Drag(e[k + 1], floor[k + 1]), EntryDynamics.DragFloor);
            alongFloor[k] = alongFloor[k + 1] + 0.5 * h * (i0 + i1);
        }
        Span<double> xa = stackalloc double[NX];
        Span<double> xb = stackalloc double[NX];
        int end = firstOnly ? Math.Min(1, n - 1) : n - 1;
        for (int k = 0; k < end; k++)
        {
            // LONG: full lift up from here.
            for (int j = 0; j < NX; j++) xa[j] = x[k, j];
            bool ok = true;
            for (int m = k; m < n - 1 && ok; m++)
            {
                double u = cosMin * dyn.LiftToDrag(e[m], xa[IR]);
                dyn.Propagate(e[m], e[m + 1], xa, u, u, cfg.SubSteps, xb);
                ok = double.IsFinite(xb[IS]) && double.IsFinite(xb[IR]);
                xb.CopyTo(xa);
            }
            double longS = ok ? x[k, IS] - xa[IS] : alongFloor[k];
            // SHORT: full lift down until on the floor, then along it.
            for (int j = 0; j < NX; j++) xa[j] = x[k, j];
            int at = k;
            ok = true;
            while (at < n - 1 && xa[IR] > floor[at] && ok)
            {
                double u = cosMax * dyn.LiftToDrag(e[at], xa[IR]);
                dyn.Propagate(e[at], e[at + 1], xa, u, u, cfg.SubSteps, xb);
                ok = double.IsFinite(xb[IS]) && double.IsFinite(xb[IR]);
                if (ok) xb.CopyTo(xa);
                at++;
            }
            double shortS = ok ? (x[k, IS] - xa[IS]) + alongFloor[Math.Min(at, n - 1)] : alongFloor[k];
            sShort[k] = Math.Min(shortS, longS);
            sLong[k] = Math.Max(shortS, longS);
        }
    }

    /// <summary>The floor the craft can hold at each energy, radius: the highest of the path limits' own floors (heating, dynamic pressure, load factor) that lie at or under the glide at full lift there; the ground floor where none does. See ReachBand.</summary>
    static double[] HeldFloor(EntryDynamics dyn, EntryConfig cfg, double[] e, double cosMin)
    {
        int n = e.Length;
        var limits = new List<EntryConfig>(3);
        EntryConfig Only(double heat, double q, double g)
        {
            EntryConfig c = cfg.Clone();
            c.HeatingRateMax = heat;
            c.DynamicPressureMax = q;
            c.LoadFactorMax = g;
            return c;
        }
        if (cfg.HeatingRateMax > 0) limits.Add(Only(cfg.HeatingRateMax, 0, 0));
        if (cfg.DynamicPressureMax > 0) limits.Add(Only(0, cfg.DynamicPressureMax, 0));
        if (cfg.LoadFactorMax > 0) limits.Add(Only(0, 0, cfg.LoadFactorMax));
        double rGround = 1.0 + cfg.AltitudeFloor / dyn.Model.BodyRadius;
        var floor = new double[n];
        for (int k = 0; k < n; k++)
        {
            double glide = dyn.EquilibriumGlideRadius(e[k], cosMin, cfg);
            double held = rGround;
            foreach (EntryConfig c in limits)
            {
                double f = dyn.FloorRadius(e[k], c);
                if (f <= glide) held = Math.Max(held, f);
            }
            floor[k] = held;
        }
        return floor;
    }

    /// <summary>The plan's shape terms: the change, the curvature, and the distance from the plan before (warm only), all in vertical L/D over U_s.</summary>
    static double ShapeCost(EntryConfig cfg, double[] u, double[]? uPrev)
    {
        int n = u.Length;
        double j = 0;
        for (int k = 0; k < n - 1; k++)
        {
            double du = (u[k + 1] - u[k]) / US;
            j += cfg.SmoothWeight * du * du;
        }
        for (int k = 1; k < n - 1; k++)
        {
            double d2 = (u[k + 1] - 2 * u[k] + u[k - 1]) / US;
            j += cfg.CurvatureWeight * d2 * d2;
        }
        if (uPrev != null)
            for (int k = 0; k < n; k++)
            {
                double dp = (u[k] - uPrev[k]) / US;
                j += cfg.ConsistencyWeight * dp * dp / n;
            }
        return j;
    }

    /// <summary>The terminal range's target: the aim sT, the band [Lo, Hi] priced outside at BandShare, the pull towards the aim inside at PullShare (both in PenaltyWeight units). A point is the band [sT, sT] with no pull.</summary>
    readonly record struct TerminalBand(double Aim, double Lo, double Hi, double BandShare, double PullShare)
    {
        public double Outside(double s) => Math.Max(0, Math.Max(s - Hi, Lo - s));
    }

    /// <summary>The slacks' penalty, in PenaltyWeight units: the floors at FloorShare, the terminal range outside its band at its share and towards its aim at the pull's, the box at TargetShare.</summary>
    static double SlackPenalty(EntryConfig cfg, double[,] x, double[] floor, double rfMin, double rfMax, TerminalBand tb, double[] xs, int n)
    {
        double pen = 0;
        for (int k = 0; k < n; k++) pen += cfg.FloorShare * Math.Max(0, floor[k] - x[k, IR]) / xs[IR];
        double sN = x[n - 1, IS];
        pen += (tb.BandShare * tb.Outside(sN) + tb.PullShare * Math.Abs(sN - tb.Aim)) / xs[IS];
        double rN = x[n - 1, IR];
        pen += cfg.TargetShare * (Math.Max(0, rN - rfMax) + Math.Max(0, rfMin - rN)) / xs[IR];
        return pen;
    }

    // ---------------------------------------------------------------- subproblem

    /// <summary>
    /// Variables: x (3N), u (N), w (3(N-1)), |w| bounds t (3(N-1)), floor slacks f (N), terminal range s+ s-, terminal radius slack rr.
    /// </summary>
    static (double[,], double[])? BuildAndSolve(
        EntryDynamics dyn, EntryConfig cfg, double[] e, double[] x0, double[,] xr, double[] ur, Linearisation lin,
        double[] c, double qRef, double[] floor, double rfMin, double rfMax, TerminalBand tb,
        double cosMin, double cosMax, double rollRate, double[] xs, double eta, double[]? uPrev, CorridorMargin corridor, out double jLin)
    {
        jLin = double.PositiveInfinity;
        int n = e.Length;
        int nI = n - 1;
        int iX = 0, iU = NX * n, iW = iU + n, iT = iW + NX * nI, iF = iT + NX * nI;
        int iSp = iF + n, iSm = iSp + 1, iRr = iSm + 1, iBo = iRr + 1;
        int nv = iBo + 1;
        int X(int k, int j) => iX + NX * k + j;
        int W(int k, int j) => iW + NX * k + j;
        int T(int k, int j) => iT + NX * k + j;

        var cvec = new double[nv];
        var P = new SparseCcs(nv, nv);

        // Heat load, second-order in r about the reference, normalised.
        double wq = cfg.HeatWeight / qRef;
        var heatF0 = new double[n];
        var heatF1 = new double[n];
        var heatF2 = new double[n];
        for (int k = 0; k < n; k++)
        {
            double r = xr[k, IR];
            const double dr = 2e-6;
            double f0 = dyn.HeatPerEnergy(e[k], r);
            double fP = dyn.HeatPerEnergy(e[k], r + dr), fM = dyn.HeatPerEnergy(e[k], r - dr);
            double f1 = (fP - fM) / (2 * dr);
            double f2 = Math.Max(f1 * f1 / Math.Max(f0, 1e-300), 0);   // exact for an exponential atmosphere, and never concave
            heatF0[k] = f0; heatF1[k] = f1; heatF2[k] = f2;
            cvec[X(k, IR)] += wq * c[k] * (f1 - f2 * r);
            P.Add(X(k, IR), X(k, IR), wq * c[k] * f2);
        }

        // Smoothness on u.
        double ws = cfg.SmoothWeight / (US * US);
        var pu = new double[n];
        for (int k = 0; k < n - 1; k++)
        {
            pu[k] += 2 * ws;
            pu[k + 1] += 2 * ws;
            P.Add(iU + k, iU + k + 1, -2 * ws);
        }

        // Proximal term.
        double rp = cfg.ProximalWeight;
        for (int k = 0; k < n; k++)
        {
            for (int j = 0; j < NX; j++)
            {
                double s2 = xs[j] * xs[j];
                P.Add(X(k, j), X(k, j), 2 * rp / s2);
                cvec[X(k, j)] += -2 * rp * xr[k, j] / s2;
            }
            pu[k] += 2 * rp / (US * US);
            cvec[iU + k] += -2 * rp * ur[k] / (US * US);
        }
        // Curvature: (u_{k-1} - 2 u_k + u_{k+1})^2, each term's Hessian 2 w v v' with v = (1, -2, 1), upper triangle.
        double wc = cfg.CurvatureWeight / (US * US);
        for (int k = 1; k < n - 1; k++)
        {
            pu[k - 1] += 2 * wc;
            pu[k] += 8 * wc;
            pu[k + 1] += 2 * wc;
            P.Add(iU + k - 1, iU + k, -4 * wc);
            P.Add(iU + k, iU + k + 1, -4 * wc);
            P.Add(iU + k - 1, iU + k + 1, 2 * wc);
        }
        // Consistency with the plan before: (u_k - u_prev,k)^2 / n.
        if (uPrev != null)
        {
            double wp = cfg.ConsistencyWeight / (US * US * n);
            for (int k = 0; k < n; k++)
            {
                pu[k] += 2 * wp;
                cvec[iU + k] += -2 * wp * uPrev[k];
            }
        }
        for (int k = 0; k < n; k++) P.Add(iU + k, iU + k, pu[k]);
        // The corridor margin: (s_k - mid_k)^2 / half_k^2 / n on the range to go, every node before the hand-over.
        if (cfg.CorridorWeight > 0)
            for (int k = 0; k < n - 1; k++)
            {
                double w = cfg.CorridorWeight / (n * corridor.Half[k] * corridor.Half[k]);
                P.Add(X(k, IS), X(k, IS), 2 * w);
                cvec[X(k, IS)] += -2 * w * corridor.Mid[k];
            }

        // Penalties.
        double lam = cfg.PenaltyWeight;
        for (int k = 0; k < nI; k++)
            for (int j = 0; j < NX; j++) cvec[T(k, j)] = lam / xs[j];
        for (int k = 0; k < n; k++) cvec[iF + k] = cfg.FloorShare * lam / xs[IR];
        cvec[iSp] = tb.PullShare * lam / xs[IS];
        cvec[iSm] = tb.PullShare * lam / xs[IS];
        cvec[iBo] = tb.BandShare * lam / xs[IS];
        cvec[iRr] = cfg.TargetShare * lam / xs[IR];

        // ---- Equalities ----
        int nEq = NX + NX * nI + 1;
        var A = new SparseCcs(nEq, nv);
        var b = new double[nEq];
        int row = 0;
        for (int j = 0; j < NX; j++) { A.Add(row, X(0, j), 1.0); b[row++] = x0[j]; }
        for (int k = 0; k < nI; k++)
        {
            for (int j = 0; j < NX; j++)
            {
                A.Add(row, X(k + 1, j), 1.0);
                double rhs = lin.Phi[k, j];
                for (int i = 0; i < NX; i++)
                {
                    A.Add(row, X(k, i), -lin.A[k, j, i]);
                    rhs -= lin.A[k, j, i] * xr[k, i];
                }
                A.Add(row, iU + k, -lin.Bm[k, j]);
                A.Add(row, iU + k + 1, -lin.Bp[k, j]);
                rhs -= lin.Bm[k, j] * ur[k] + lin.Bp[k, j] * ur[k + 1];
                A.Add(row, W(k, j), -1.0);
                b[row++] = rhs;
            }
        }
        A.Add(row, X(n - 1, IS), 1.0);
        A.Add(row, iSp, -1.0);
        A.Add(row, iSm, 1.0);
        b[row++] = tb.Aim;

        // ---- Inequalities G v <= h ----
        var gRows = new List<(int Col, double Val)[]>();
        var h = new List<double>();
        void Le(double rhs, params (int, double)[] terms) { gRows.Add(terms); h.Add(rhs); }

        for (int k = 0; k < nI; k++)
            for (int j = 0; j < NX; j++)
            {
                Le(0, (W(k, j), 1.0), (T(k, j), -1.0));
                Le(0, (W(k, j), -1.0), (T(k, j), -1.0));
            }
        for (int k = 0; k < n; k++)
        {
            Le(-floor[k], (X(k, IR), -1.0), (iF + k, -1.0));
            Le(0, (iF + k, -1.0));
        }
        for (int k = 0; k < n; k++)
        {
            double ld = dyn.LiftToDrag(e[k], xr[k, IR]);
            double uLo = Math.Min(ld * cosMax, ld * cosMin);
            double uHi = Math.Max(ld * cosMax, ld * cosMin);
            Le(uHi, (iU + k, 1.0));
            Le(-uLo, (iU + k, -1.0));
        }
        for (int k = 0; k < nI; k++)
        {
            double eM = 0.5 * (e[k] + e[k + 1]);
            double rM = 0.5 * (xr[k, IR] + xr[k + 1, IR]);
            double dM = Math.Max(dyn.Drag(eM, rM), EntryDynamics.DragFloor);
            double vM = Math.Max(EntryDynamics.Speed(eM, rM), 1e-4);
            double dt = (e[k + 1] - e[k]) / (dM * vM);
            double du = Math.Max(Math.Abs(dyn.LiftToDrag(eM, rM)) * rollRate * dt, 1e-4);
            Le(du, (iU + k + 1, 1.0), (iU + k, -1.0));
            Le(du, (iU + k + 1, -1.0), (iU + k, 1.0));
        }
        Le(rfMax, (X(n - 1, IR), 1.0), (iRr, -1.0));
        Le(-rfMin, (X(n - 1, IR), -1.0), (iRr, -1.0));
        Le(0, (iRr, -1.0));
        Le(0, (iSp, -1.0));
        Le(0, (iSm, -1.0));
        // Outside the band: s_N - bo <= Hi, -s_N - bo <= -Lo, bo >= 0.
        Le(tb.Hi, (X(n - 1, IS), 1.0), (iBo, -1.0));
        Le(-tb.Lo, (X(n - 1, IS), -1.0), (iBo, -1.0));
        Le(0, (iBo, -1.0));
        for (int k = 1; k < n; k++)
            for (int j = 0; j < NX; j++)
            {
                Le(xr[k, j] + eta * xs[j], (X(k, j), 1.0));
                Le(-xr[k, j] + eta * xs[j], (X(k, j), -1.0));
            }
        for (int k = 0; k < n; k++)
        {
            Le(ur[k] + eta * US, (iU + k, 1.0));
            Le(-ur[k] + eta * US, (iU + k, -1.0));
        }

        var G = new SparseCcs(gRows.Count, nv);
        for (int i = 0; i < gRows.Count; i++)
            foreach (var (col, val) in gRows[i]) G.Add(i, col, val);

        var problem = new ConicProblem
        {
            C = cvec, P = P, A = A, B = b, G = G, H = [.. h],
            PositiveOrthantDim = gRows.Count,
        };
        ConicResult res;
        try { res = ClarabelSolver.Solve(problem); }
        catch (Exception) { return null; }
        if (!res.IsOptimal) return null;

        var v = res.X;
        var xc = new double[n, NX];
        var uc = new double[n];
        for (int k = 0; k < n; k++)
        {
            for (int j = 0; j < NX; j++) xc[k, j] = v[X(k, j)];
            uc[k] = v[iU + k];
        }

        // The model's prediction of the merit at the candidate: heat expansion, smoothness, |w| and the slacks it chose.
        double jl = 0;
        for (int k = 0; k < n; k++)
        {
            double d = xc[k, IR] - xr[k, IR];
            jl += wq * c[k] * (heatF0[k] + heatF1[k] * d + 0.5 * heatF2[k] * d * d);
        }
        jl += ShapeCost(cfg, uc, uPrev) + corridor.Cost(cfg, xc, n);
        double pen = 0;
        for (int k = 0; k < nI; k++)
            for (int j = 0; j < NX; j++) pen += Math.Abs(v[W(k, j)]) / xs[j];
        pen += SlackPenalty(cfg, xc, floor, rfMin, rfMax, tb, xs, n);
        jLin = jl + cfg.PenaltyWeight * pen;
        return (xc, uc);
    }

    // ---------------------------------------------------------------- output

    static EntryPlan Publish(EntryDynamics dyn, EntryConfig cfg, double[] e, double[,] x, double[] u, double[] floor,
                             double cosMin, bool ok, int iter, double maxDefect, double rangeErr, double ms, bool cold)
    {
        int n = e.Length;
        var m = dyn.Model;
        double r0 = m.BodyRadius, g0 = m.G0, vs = m.SpeedUnit;
        var R = new double[n]; var Gm = new double[n]; var S = new double[n]; var U = (double[])u.Clone();
        var D = new double[n]; var V = new double[n]; var H = new double[n]; var Hd = new double[n];
        var Ma = new double[n]; var LD = new double[n];
        var DMax = new double[n]; var DMin = new double[n]; var FloorH = new double[n];
        var invDMax = new double[n]; var invDMin = new double[n];
        for (int k = 0; k < n; k++)
        {
            R[k] = x[k, IR]; Gm[k] = x[k, IG]; S[k] = x[k, IS];
            double v = EntryDynamics.Speed(e[k], R[k]);
            V[k] = v * vs;
            H[k] = (R[k] - 1) * r0;
            D[k] = dyn.Drag(e[k], R[k]) * g0;
            Hd[k] = V[k] * Math.Sin(Gm[k]);
            Ma[k] = m.Mach(H[k], V[k]);
            LD[k] = m.Ld(Ma[k]);
            FloorH[k] = (floor[k] - 1) * r0;
            double dMax = dyn.Drag(e[k], floor[k]);
            double rEq = dyn.EquilibriumGlideRadius(e[k], cosMin, cfg);
            double dMin = dyn.Drag(e[k], rEq);
            DMax[k] = dMax * g0;
            DMin[k] = dMin * g0;
            invDMax[k] = 1.0 / Math.Max(dMax, EntryDynamics.DragFloor);
            invDMin[k] = 1.0 / Math.Max(dMin, EntryDynamics.DragFloor);
        }
        // Reachable range from each node, flown from the plan's own state there (ReachBand), and the terminal descent's range beyond the hand-over added: the ranges to the site.
        ReachBand(dyn, cfg, e, x, cosMin, Math.Cos(cfg.BankMaxDeg * Math.PI / 180.0), out double[] sShortRad, out double[] sLongRad);
        var shortM = new double[n];
        var longM = new double[n];
        for (int k = 0; k < n; k++) { shortM[k] = sShortRad[k] * r0 + cfg.TerminalRangeM; longM[k] = sLongRad[k] * r0 + cfg.TerminalRangeM; }
        return new EntryPlan
        {
            E = (double[])e.Clone(), R = R, Gamma = Gm, S = S, U = U,
            DragMs2 = D, SpeedMs = V, AltitudeM = H, HdotMs = Hd, Mach = Ma, LiftToDrag = LD,
            DragMaxMs2 = DMax, DragMinMs2 = DMin, FloorAltitudeM = FloorH,
            RangeShortM = shortM, RangeLongM = longM,
            BodyRadius = r0, Converged = ok, Iterations = iter, MaxDefect = maxDefect,
            TerminalRangeErrorM = rangeErr, SolveMs = ms, Cold = cold,
            CrossrangeBankDeg = cfg.CrossrangeBankDeg,
        };
    }

    // ---------------------------------------------------------------- corridor

    /// <summary>
    /// The range still reachable from energy <paramref name="e0"/> to the hand-over, m, without a solve: flying the most drag the limits allow (the altitude floors) gives the shortest, the equilibrium glide at the lateral-reserve bank the longest. Range per unit energy is 1/D with the flight-path angle small, so each is one quadrature of the model (the TRAJ display's two lines, which Publish draws the same way). It leaves out the pull-out after the entry interface and the roll between the extremes, so the real corridor is a little narrower, most at the start.
    /// </summary>
    public static (double ShortM, double LongM) Corridor(EntryModel model, EntryConfig cfg, double e0, int nodes = 40)
        => Corridor(model, cfg, e0, null, nodes);

    /// <summary>The corridor from a start state <paramref name="x0"/> (r, gamma, s), flown with the planner's dynamics as the plans' own is (ReachBand); without one, the quadrature below.</summary>
    public static (double ShortM, double LongM) Corridor(EntryModel model, EntryConfig cfg, double e0, double[]? x0, int nodes = 40)
    {
        if (x0 != null && x0.Length == NX)
        {
            var d = new EntryDynamics(model);
            double eEnd = FinalEnergy(model, cfg);
            if (!(e0 < eEnd))
                return (0.0, 0.0);
            int nn = Math.Max(nodes, 8);
            double[] grid = Grid(e0, eEnd, x0[IR], cfg, model.BodyRadius, nn);
            var start = new double[1, NX];
            for (int j = 0; j < NX; j++) start[0, j] = x0[j];
            ReachBand(d, cfg, grid, start, Math.Cos(cfg.PlanBankMinDeg * Math.PI / 180.0), Math.Cos(cfg.BankMaxDeg * Math.PI / 180.0), out double[] sS, out double[] sL, firstOnly: true);
            return (sS[0] * model.BodyRadius, sL[0] * model.BodyRadius);
        }
        var dyn = new EntryDynamics(model);
        double ef = FinalEnergy(model, cfg);
        if (!(e0 < ef))
            return (0.0, 0.0);
        int n = Math.Max(nodes, 8);
        double[] e = Grid(e0, ef, 1.0 + 80_000.0 / model.BodyRadius, cfg, model.BodyRadius, n);
        double cosMin = Math.Cos(cfg.PlanBankMinDeg * Math.PI / 180.0);
        double shortR = 0, longR = 0, prevS = 0, prevL = 0;
        for (int k = 0; k < n; k++)
        {
            double iS = 1.0 / Math.Max(dyn.Drag(e[k], dyn.FloorRadius(e[k], cfg)), EntryDynamics.DragFloor);
            double iL = 1.0 / Math.Max(dyn.Drag(e[k], dyn.EquilibriumGlideRadius(e[k], cosMin, cfg)), EntryDynamics.DragFloor);
            if (k > 0)
            {
                double h = e[k] - e[k - 1];
                shortR += 0.5 * h * (iS + prevS);
                longR += 0.5 * h * (iL + prevL);
            }
            prevS = iS;
            prevL = iL;
        }
        return (shortR * model.BodyRadius, longR * model.BodyRadius);
    }

    // ---------------------------------------------------------------- pre-entry

    /// <summary>
    /// Coast lift-up in the time domain until drag reaches the start value, and return the planner's start state there. Null if the vehicle never meets the air (or leaves it first).
    /// </summary>
    public static (double E, double[] X, double SecondsAhead)? PredictStart(
        EntryModel model, EntryConfig cfg, double radiusM, double speedMs, double gammaRad, double rangeRad)
    {
        var dyn = new EntryDynamics(model);
        double r0 = model.BodyRadius, g0 = model.G0;
        double r = radiusM / r0, v = speedMs / model.SpeedUnit, g = gammaRad, s = rangeRad;
        double startD = cfg.PlanStartDrag / g0;
        double dt = 0.5 / model.TimeUnit;
        double tMax = 4 * 3600.0 / model.TimeUnit;
        double t = 0;
        double rTop = 1.0 + model.AtmosphereTop / r0;
        bool wasInside = r < rTop;

        void Deriv(double rr, double vv, double gg, out double dr, out double dv, out double dg, out double ds)
        {
            double h = (rr - 1) * r0;
            double d = model.DragAccel(h, vv * model.SpeedUnit) / g0;
            double ld = model.Ld(model.Mach(h, vv * model.SpeedUnit)) * Math.Cos(cfg.PreStartBankDeg * Math.PI / 180.0);
            double vSafe = Math.Max(vv, 1e-4);
            model.RotationTerms(rr, vv, gg, out double vRot, out double vgRot);
            dr = vv * Math.Sin(gg);
            dv = -d - Math.Sin(gg) / (rr * rr) + vRot;
            dg = (ld * d + (vv * vv - 1.0 / rr) * Math.Cos(gg) / rr + vgRot) / vSafe;
            ds = -vv * Math.Cos(gg) / rr;
        }

        while (t < tMax)
        {
            double e = EntryDynamics.Energy(r, v);
            if (dyn.Drag(e, r) >= startD)
                return (e, [r, g, s], t * model.TimeUnit);
            if (r < 1.0) return null;
            bool inside = r < rTop;
            if (wasInside && !inside && g > 0) return null;   // skipped back out
            wasInside |= inside;

            Deriv(r, v, g, out double r1, out double v1, out double g1, out double s1);
            Deriv(r + 0.5 * dt * r1, v + 0.5 * dt * v1, g + 0.5 * dt * g1, out double r2, out double v2, out double g2, out double s2);
            Deriv(r + 0.5 * dt * r2, v + 0.5 * dt * v2, g + 0.5 * dt * g2, out double r3, out double v3, out double g3, out double s3);
            Deriv(r + dt * r3, v + dt * v3, g + dt * g3, out double r4, out double v4, out double g4, out double s4);
            r += dt / 6 * (r1 + 2 * r2 + 2 * r3 + r4);
            v += dt / 6 * (v1 + 2 * v2 + 2 * v3 + v4);
            g += dt / 6 * (g1 + 2 * g2 + 2 * g3 + g4);
            s += dt / 6 * (s1 + 2 * s2 + 2 * s3 + s4);
            t += dt;
        }
        return null;
    }

    /// <summary>Where <see cref="PredictStart3D"/> says the plan takes hold: the planner's start (range left 0, for the caller to fill in from the site), and the craft's place and velocity there, in the frame it was given, m and m/s.</summary>
    public readonly record struct Start3D(double E, double[] X, double SecondsAhead, double[] Position, double[] Velocity);

    /// <summary>
    /// THE COAST DOWN TO THE PLAN'S START IN THREE DIMENSIONS, over a turning body: from a position and inertial velocity (planet-centred, not turning, m and m/s) and the body's spin vector (rad/s, same frame), with the air turning with the body, drag and the lift at <see cref="EntryConfig.PreStartBankDeg"/> to the given side (+1 right, -1 left), until the drag reaches the plan start drag. Null if the craft never meets the air, leaves it again, or hits the ground first.
    ///
    /// WHY NOT <see cref="PredictStart"/>: that one is two-dimensional, along the great circle the craft heads down at its first point, with the turning body's terms frozen at that point's latitude and heading. Over a shallow coast from the top of the air, 12-25 minutes and 6000-11000 km, neither holds. The ground track bends away from that great circle under the Coriolis term (to the right in the northern hemisphere), and the net pull downwards at near orbital speed is small (gravity less the centrifugal and Coriolis lift, ~0.1-0.3 m/s^2) so the coast's length moves a lot with the latitude it passes through. Offline (--orbital-entry-cross) from 140 km at -0.6 deg the 2-D coast put the site 500-760 km further and 300-400 km less to the left at the start of the air than flown: a deorbit aimed at 300 km of crossrange met the air with 600-700 km, which no belly-first craft can fly out, and spent its energy turning. In inertial coordinates the coast is just gravity, drag and lift; the site's place at the end is the caller's.
    /// </summary>
    public static Start3D? PredictStart3D(EntryModel model, EntryConfig cfg, ReadOnlySpan<double> positionM, ReadOnlySpan<double> velocityMs, ReadOnlySpan<double> omegaRadS, int bankSide)
    {
        double R0 = model.BodyRadius, mu = model.Mu;
        double rTop = R0 + model.AtmosphereTop;
        double startD = cfg.PlanStartDrag;
        double sigma = Math.Sign(bankSide == 0 ? 1 : bankSide) * cfg.PreStartBankDeg * Math.PI / 180.0;
        double cs = Math.Cos(sigma), sn = Math.Sin(sigma);
        double wx = omegaRadS[0], wy = omegaRadS[1], wz = omegaRadS[2];
        Span<double> y = stackalloc double[6];
        Span<double> k1 = stackalloc double[6];
        Span<double> k2 = stackalloc double[6];
        Span<double> k3 = stackalloc double[6];
        Span<double> k4 = stackalloc double[6];
        Span<double> yt = stackalloc double[6];
        for (int j = 0; j < 3; j++) { y[j] = positionM[j]; y[3 + j] = velocityMs[j]; }

        // Drag along the air's velocity, lift square to it in the vertical plane turned by the bank about it; positive bank lifts to the right.
        double Accel(ReadOnlySpan<double> s, Span<double> d)
        {
            double x = s[0], yy = s[1], z = s[2];
            double r = Math.Sqrt(x * x + yy * yy + z * z);
            double g = -mu / (r * r * r);
            d[0] = s[3]; d[1] = s[4]; d[2] = s[5];
            d[3] = g * x; d[4] = g * yy; d[5] = g * z;
            double h = r - R0;
            if (h >= model.AtmosphereTop)
                return 0.0;
            // The air's velocity: the inertial less the body's turn, w x r.
            double ax = s[3] - (wy * z - wz * yy), ay = s[4] - (wz * x - wx * z), az = s[5] - (wx * yy - wy * x);
            double va = Math.Sqrt(ax * ax + ay * ay + az * az);
            if (va < 1.0)
                return 0.0;
            double drag = model.DragAccel(h, va);
            double lift = drag * model.Ld(model.Mach(h, va));
            double vx = ax / va, vy = ay / va, vz = az / va;
            double ux = x / r, uy = yy / r, uz = z / r;
            double dot = ux * vx + uy * vy + uz * vz;
            double px = ux - dot * vx, py = uy - dot * vy, pz = uz - dot * vz;
            double pl = Math.Sqrt(px * px + py * py + pz * pz);
            if (pl > 1e-9) { px /= pl; py /= pl; pz /= pl; }
            // right = v x up-in-plane
            double qx = vy * pz - vz * py, qy = vz * px - vx * pz, qz = vx * py - vy * px;
            d[3] += -drag * vx + lift * (cs * px + sn * qx);
            d[4] += -drag * vy + lift * (cs * py + sn * qy);
            d[5] += -drag * vz + lift * (cs * pz + sn * qz);
            return drag;
        }

        bool wasInside = Math.Sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]) < rTop;
        double t = 0.0, tMax = 4 * 3600.0;
        while (t < tMax)
        {
            double drag = Accel(y, k1);
            double r = Math.Sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
            if (drag >= startD)
            {
                double ax = y[3] - (wy * y[2] - wz * y[1]), ay = y[4] - (wz * y[0] - wx * y[2]), az = y[5] - (wx * y[1] - wy * y[0]);
                double va = Math.Sqrt(ax * ax + ay * ay + az * az);
                double gamma = Math.Asin(Math.Clamp((y[0] * ax + y[1] * ay + y[2] * az) / (r * Math.Max(va, 1e-9)), -1.0, 1.0));
                double rn = r / R0, vn = va / model.SpeedUnit;
                return new Start3D(EntryDynamics.Energy(rn, vn), [rn, gamma, 0.0], t, [y[0], y[1], y[2]], [y[3], y[4], y[5]]);
            }
            if (r < R0) return null;
            bool inside = r < rTop;
            if (wasInside && !inside && (y[0] * y[3] + y[1] * y[4] + y[2] * y[5]) > 0) return null;   // skipped back out
            wasInside |= inside;

            // Long steps in the vacuum, half seconds in the air, as PredictStart takes.
            double dt = drag < 0.1 * startD && !inside ? 5.0 : drag < 0.1 * startD ? 2.0 : 0.5;
            for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k1[j];
            Accel(yt, k2);
            for (int j = 0; j < 6; j++) yt[j] = y[j] + 0.5 * dt * k2[j];
            Accel(yt, k3);
            for (int j = 0; j < 6; j++) yt[j] = y[j] + dt * k3[j];
            Accel(yt, k4);
            for (int j = 0; j < 6; j++) y[j] += dt / 6.0 * (k1[j] + 2 * k2[j] + 2 * k3[j] + k4[j]);
            t += dt;
        }
        return null;
    }

    /// <summary>
    /// THE COAST'S SHARE OF THE RANGE, rad, from a state (as given to <see cref="PredictStart3D"/>) to its <paramref name="start"/>: how far ahead the start lies along the ground track the craft heads down at the first state, over the ground in the body's turning frame (the start turned back by the body's turn during the coast). Taken forward: a coast never runs backwards, so an angle more than a quarter of the globe behind reads as that far ahead.
    ///
    /// It depends on the coast alone, not on any site. The aimed deorbit's scan takes it off the site's range at the top of the air, so a site on the track reads at the start of the air about where the 3-D measure puts it (to within the coast's sideways bend), and each crossing it lines up lies within a short walk of the 3-D one. Taken as the difference of one site's along-track angles at the two ends instead, as it was briefly (2026-12-07), it depended on where that site sat against the reference pass: a site near the pole of that pass's great circle makes both atan2s ill-conditioned, and the body's turn during the coast enters divided by the cosine of the crossrange, so the coast could come out thousands of km off, or anywhere in half a globe, and no crossing lined up.
    /// </summary>
    public static double CoastArc(ReadOnlySpan<double> positionM, ReadOnlySpan<double> velocityMs, ReadOnlySpan<double> omegaRadS, Start3D start)
    {
        double wx = omegaRadS[0], wy = omegaRadS[1], wz = omegaRadS[2];
        double x = positionM[0], y = positionM[1], z = positionM[2];
        double r = Math.Sqrt(x * x + y * y + z * z);
        double ux = x / r, uy = y / r, uz = z / r;
        // The heading over the ground at the first state: the air-relative velocity, horizontal part.
        double ax = velocityMs[0] - (wy * z - wz * y), ay = velocityMs[1] - (wz * x - wx * z), az = velocityMs[2] - (wx * y - wy * x);
        double dot = ax * ux + ay * uy + az * uz;
        double hx = ax - dot * ux, hy = ay - dot * uy, hz = az - dot * uz;
        double hl = Math.Sqrt(hx * hx + hy * hy + hz * hz);
        if (!(hl > 1e-9))
            return double.NaN;
        hx /= hl; hy /= hl; hz /= hl;
        // The start, turned back by the body's turn during the coast (Rodrigues about the spin axis), so it sits in the turning frame as it was at the first state.
        double px = start.Position[0], py = start.Position[1], pz = start.Position[2];
        double wl = Math.Sqrt(wx * wx + wy * wy + wz * wz);
        if (wl > 0.0)
        {
            double kx = wx / wl, ky = wy / wl, kz = wz / wl;
            double ang = -wl * start.SecondsAhead;
            double c = Math.Cos(ang), s = Math.Sin(ang);
            double kp = kx * px + ky * py + kz * pz;
            double cx = ky * pz - kz * py, cy = kz * px - kx * pz, cz = kx * py - ky * px;
            (px, py, pz) = (px * c + cx * s + kx * kp * (1 - c), py * c + cy * s + ky * kp * (1 - c), pz * c + cz * s + kz * kp * (1 - c));
        }
        double arc = Math.Atan2(px * hx + py * hy + pz * hz, px * ux + py * uy + pz * uz);
        return arc < -0.5 * Math.PI ? arc + 2.0 * Math.PI : arc;
    }
}
