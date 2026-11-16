using AdvancedFlightComputer.Guidance.Conic;

namespace AdvancedFlightComputer.Guidance.Scvx.Ascent;

/// <summary>
/// The convex subproblem solved at each SCvx iteration, assembled for Clarabel. Constraint for constraint the problem of launch3dof.py's loop, which is set out in "The Saturn V Ascent Problem" section 05:
///
///   minimise   (1 - m_N) + lambda sum ||u_k+1 - u_k||^2
///              + rho_nu sum ||D^-1 nu_k||^2 + rho_s ||s||^2 + rho_q sum (s^q_k + s^qa_k + s^g_k)
///   s.t.       x_1 = x_0,  u_1 parallel to straight up                 lift-off
///              x_k+1 = x_k + dtau/2 (g_k + g_k+1) + nu_k               collocation
///              r, v continuous, m drops by the dry mass                staging links
///              lower stages burn their load, the last at most its load propellant
///              sigma_i = the solids' burn where one pins it               solids (#73)
///              ||u_k|| &lt;= 1,  u_bar_hat . u_k &gt;= throttle floor        throttle
///              T_bar_k ||u_k|| &lt;= a (backoff m_k + m_bar_k s^g_k)       thrust acceleration, where a stage has a limit a
///              r_bar_hat . r_k &gt;= R_floor,  m_k &gt;= m_floor              ground, structure
///              tangent q &lt;= backoff + s^q,  cone q-alpha &lt;= backoff + s^qa   where q_bar &gt; QActive
///              -v_rel_bar_hat . u_k &lt;= s^pro                          thrust never against the airflow, there too
///              ||d_k+1 - d_k|| &lt;= omega sigma_i dtau_k + s^w_k         thrust direction rate, d_k linearised (AscentCase.DirectionJacobian)
///              linearised insertion = s,  linearised prograde &gt;= 0     orbit, the plane turned by phi
///              trust box on x, u, sigma, phi;  sigma_min &lt;= sigma &lt;= sigma_max,  phi_min &lt;= phi &lt;= phi_max
///
/// plus PlaneTurnPrice |phi| in the objective, through a bound t &gt;= |phi|. phi turns the target plane about the spin axis, which is how a free launch time or a free LAN enters (AscentProblem.PlaneTurnMin). Pinned - both bounds equal - neither phi nor t is a variable and none of their rows is emitted, so the problem is exactly the script's: even unused, they move the interior-point path enough to change a sensitive solve.
///
/// with g_k = sigma_i f_k + sigma_bar_i (A_k dx_k + B_k du_k), the time-scaled dynamics linearised in all three of sigma, x and u.
///
/// A "stage" in the propellant rows is really a run of stages that share one liquid load: a core lit with its boosters keeps burning after they burn out, and only the load's total is fixed, not how it splits across the burnout (AscentCase.Loads).
///
/// The acceleration limit is the one constraint launch3dof.py does not have. T ||u|| &lt;= a m is bilinear in the true model, because T depends on the altitude, so the liquid thrust is frozen at the reference T_bar, which leaves a cone in u, m and the slack. The slack term uses the reference mass so the cone stays linear in it, and the slack is priced as the other path slacks are, the exact-penalty treatment of a linearised path constraint in successive convexification (Mao, Szmuk and Acikmese 2016). Where the limit binds on the reference, the node's throttle floor is that fraction of the ceiling the limit leaves at the node's own mass, a b m_k / T_bar, so the floor and the limit never exclude each other, and the next reference meets its floor whatever the step did to its mass.
///
/// Two departures, both conditioning rather than modelling. The lift-off thrust constraint is two rows (the two directions perpendicular to straight up) instead of the script's three rank-2 rows. And the whole problem is assembled fresh each iteration, as CVXPY rebuilt it: the set of nodes carrying a path limit changes with the reference, so the structure is not fixed.
/// </summary>
internal sealed class AscentSubproblem
{
    private const int NX = AscentCase.NX;
    private const int NU = AscentCase.NU;

    private readonly AscentCase _c;

    // Variable layout.
    private readonly int _oU, _oW, _oSig, _oTerm, _oSq, _oSqa, _oSpro, _oSg, _oPhi, _oPhiAbs, _oDR, _oSRec, _oSw, _oSpm, _nVar;
    /// <summary>The intervals the thrust direction's rate limit is imposed on (AscentSettings.AttitudeRateActive), a slack each.</summary>
    private readonly int[] _rateAct;
    /// <summary>Nodes under QActive that get the thrust-against-the-airflow row all the same, a slack each, priced at the merit's weight there (AscentScvx.ProgradeWeight).</summary>
    private readonly int[] _proMargin;
    private readonly double[] _proMarginWeight;
    /// <summary>A booster is brought home (AscentCase.RecStage): its reserve change and the recovery slack are variables.</summary>
    private readonly bool _recovery;
    /// <summary>The plane turn is a variable: its bounds are not equal.</summary>
    private readonly bool _turnFree;
    private readonly int _nA;
    private readonly int[] _act;

    public AscentSubproblem(AscentCase c, int[] activeNodes, int[]? rateIntervals = null,
                            int[]? progradeMargin = null, double[]? progradeMarginWeight = null)
    {
        _c = c;
        _act = activeNodes;
        _rateAct = rateIntervals ?? [];
        _proMargin = progradeMargin ?? [];
        _proMarginWeight = progradeMarginWeight ?? [];
        // The script sizes its path buffers max(len(act), 1): keep that, an unconstrained buffer is simply priced to zero.
        _nA = Math.Max(activeNodes.Length, 1);
        _oU = c.N * NX;
        _oW = _oU + c.N * NU;
        _oSig = _oW + c.Coll.Length * NX;
        _oTerm = _oSig + c.S;
        _oSq = _oTerm + 5;
        _oSqa = _oSq + _nA;
        _oSpro = _oSqa + _nA;
        _oSg = _oSpro + _nA;
        _oPhi = _oSg + c.LimitedNodes.Length;
        _oPhiAbs = _oPhi + 1;
        _turnFree = c.PlaneTurnMin < c.PlaneTurnMax;
        _oDR = _turnFree ? _oPhiAbs + 1 : _oPhi;
        _recovery = c.RecStage >= 0;
        _oSRec = _oDR + 1;
        _nVar = _recovery ? _oSRec + 1 : _oDR;
        _oSw = _nVar;
        _nVar += _rateAct.Length;
        _oSpm = _nVar;
        _nVar += _proMargin.Length;
    }

    public int VariableCount => _nVar;

    private static int IX(int k, int i) => k * NX + i;
    private int IU(int k, int j) => _oU + k * NU + j;
    private int IW(int c, int i) => _oW + c * NX + i;
    private int ISig(int s) => _oSig + s;
    private int ITerm(int j) => _oTerm + j;
    private int ISq(int a) => _oSq + a;
    private int ISqa(int a) => _oSqa + a;
    private int ISpro(int a) => _oSpro + a;
    private int ISg(int g) => _oSg + g;
    private int IPhi => _oPhi;
    private int IPhiAbs => _oPhiAbs;
    private int IDR => _oDR;
    private int ISRec => _oSRec;
    private int ISw(int a) => _oSw + a;
    private int ISpm(int a) => _oSpm + a;

    /// <summary>A growable block of rows: triplets and a right-hand side.</summary>
    private sealed class Rows
    {
        public readonly List<(int Row, int Col, double Val)> Entries = [];
        public readonly List<double> Rhs = [];
        public int Count => Rhs.Count;

        public int NewRow(double rhs)
        {
            Rhs.Add(rhs);
            return Rhs.Count - 1;
        }

        public void Add(int row, int col, double value)
        {
            if (value != 0.0)
                Entries.Add((row, col, value));
        }
    }

    public sealed record Solved(bool Ok, string Status, double[] X, double[] U, double[] Wv,
                                double[] Sigma, double[] STerm, double[] Sq, double[] Sqa, double[] Spro, double[] Sg,
                                int SolverIterations, double SolveMs, double Phi = 0.0, double DR = 0.0, double SRec = 0.0,
                                double[]? Sw = null, double[]? SproMargin = null);

    /// <param name="drBar">The reference's reserve change, canonical (AscentCase.R0C), when a booster is brought home.</param>
    /// <param name="need">The booster's need at the reference's separation, which the recovery row linearises; not Ok leaves the row out for this iteration, holding the reserve where it is.</param>
    public Solved Solve(Linearization lin, double[] xbar, double[] ubar, double[] sigBar, double phiBar, double tr,
                        double drBar = 0.0, BoostbackOracle.Need need = default)
    {
        AscentCase c = _c;
        AscentSettings st = c.Settings;
        int n = c.N;

        var eq = new Rows();
        var ineq = new Rows();
        var soc = new Rows();
        var socDims = new List<int>();

        // ---- lift-off: x_1 = x_0, and u_1 has no component across straight up.
        for (int i = 0; i < NX; i++)
            eq.Add(eq.NewRow(c.X0[i]), IX(0, i), 1.0);
        Perpendiculars(c.LiftoffDir, out double[] p1, out double[] p2);
        int r1 = eq.NewRow(0.0), r2 = eq.NewRow(0.0);
        for (int j = 0; j < NU; j++)
        {
            eq.Add(r1, IU(0, j), p1[j]);
            eq.Add(r2, IU(0, j), p2[j]);
        }

        // ---- collocation, with virtual control; staging links between the blocks.
        for (int k = 0; k < n - 1; k++)
        {
            int s = c.NodeStage[k];
            if (c.CollRow[k] >= 0)
            {
                double half = 0.5 * c.Dtau[k];
                double sb = sigBar[s];
                int cw = c.CollRow[k];
                for (int r = 0; r < NX; r++)
                {
                    // g_k = sigma f0_k + sb (A_k x_k + B_k u_k) + c_k, with c_k = -sb (A_k xbar_k + B_k ubar_k).
                    double ck = 0.0, ck1 = 0.0;
                    for (int q = 0; q < NX; q++)
                    {
                        ck -= sb * lin.A[(k * NX + r) * NX + q] * xbar[k * NX + q];
                        ck1 -= sb * lin.A[((k + 1) * NX + r) * NX + q] * xbar[(k + 1) * NX + q];
                    }
                    for (int j = 0; j < NU; j++)
                    {
                        ck -= sb * lin.B[(k * NX + r) * NU + j] * ubar[k * NU + j];
                        ck1 -= sb * lin.B[((k + 1) * NX + r) * NU + j] * ubar[(k + 1) * NU + j];
                    }

                    int row = eq.NewRow(half * (ck + ck1));
                    eq.Add(row, IX(k + 1, r), 1.0);
                    eq.Add(row, IX(k, r), -1.0);
                    for (int q = 0; q < NX; q++)
                    {
                        eq.Add(row, IX(k, q), -half * sb * lin.A[(k * NX + r) * NX + q]);
                        eq.Add(row, IX(k + 1, q), -half * sb * lin.A[((k + 1) * NX + r) * NX + q]);
                    }
                    for (int j = 0; j < NU; j++)
                    {
                        eq.Add(row, IU(k, j), -half * sb * lin.B[(k * NX + r) * NU + j]);
                        eq.Add(row, IU(k + 1, j), -half * sb * lin.B[((k + 1) * NX + r) * NU + j]);
                    }
                    eq.Add(row, ISig(s), -half * (lin.F[k * NX + r] + lin.F[(k + 1) * NX + r]));
                    eq.Add(row, IW(cw, r), -1.0);
                }
            }
            else
            {
                for (int r = 0; r < NX; r++)
                {
                    int row = eq.NewRow(r == AscentDynamics.IM ? -c.DryC[s] : 0.0);
                    // The booster leaves with its reserve: the drop at its separation is its dry mass and the reserve, which moves with dR.
                    if (r == AscentDynamics.IM && _recovery && s == c.RecStage)
                        eq.Add(row, IDR, 1.0);
                    eq.Add(row, IX(k + 1, r), 1.0);
                    eq.Add(row, IX(k, r), -1.0);
                }
            }
        }

        // ---- propellant: the lower stages burn exactly their load; the last at most its load. A load is per run of stages sharing one (see AscentCase.Loads): the sum of the run's drops, each stage's own from its first node to its last, so the jettisons between them stay out of it.
        foreach ((int first, int last, double prop, bool exact) in c.Loads)
        {
            int row = exact ? eq.NewRow(-prop) : ineq.NewRow(prop);
            Rows rows = exact ? eq : ineq;
            double sign = exact ? 1.0 : -1.0;
            for (int s = first; s <= last; s++)
            {
                rows.Add(row, IX(c.Ends[s], 6), sign);
                rows.Add(row, IX(c.Starts[s], 6), -sign);
            }
            // The booster's load burns its propellant less what it keeps back: dR more kept is dR less burned.
            if (_recovery && last == c.RecStage)
                rows.Add(row, IDR, -sign);
        }

        // ---- a pinned burn time: a solid's burn, or a liquid held at full thrust, sets it.
        for (int s = 0; s < c.S; s++)
            if (double.IsFinite(c.SigFixed[s]))
                eq.Add(eq.NewRow(c.SigFixed[s]), ISig(s), 1.0);

        // ---- the reference's liquid thrust and, under an acceleration limit, the throttle that limit leaves it.
        int[] limited = c.LimitedNodes;
        var limitThrust = new double[limited.Length];
        // The floor follows the node's own mass m_k, not the reference's, because a floor fixed at the reference's mass is not met by the next reference when a step raises that mass. With a floor near full thrust, as on a stage held at full thrust, that gap is more than the trust region can close, and every subproblem after it is infeasible.
        var floorPerMass = new double[n];
        for (int g = 0; g < limited.Length; g++)
        {
            int k = limited[g], s = c.NodeStage[k];
            limitThrust[g] = c.Dyn.LiquidThrustC(s, xbar.AsSpan(k * NX, NX));
            if (limitThrust[g] > 0.0 && c.AccC[s] * st.PathBackoff * xbar[k * NX + AscentDynamics.IM] < limitThrust[g])
                floorPerMass[k] = c.AccC[s] * st.PathBackoff / limitThrust[g];
        }

        // ---- per-node: throttle floor (tangent halfspace), mass floor, ground (tangent halfspace).
        // The lift-off rows pin u_1 straight up, so its floor and its trust box are taken about straight up too (LiftoffReference), not about the reference's own direction: see there.
        double[] u0Ref = LiftoffReference(c, ubar);
        for (int k = 0; k < n; k++)
        {
            double ux = ubar[k * NU], uy = ubar[k * NU + 1], uz = ubar[k * NU + 2];
            if (k == 0)
            {
                ux = u0Ref[0]; uy = u0Ref[1]; uz = u0Ref[2];
            }
            double un = Math.Sqrt(ux * ux + uy * uy + uz * uz);
            double floor = c.ThrottleMin[c.NodeStage[k]];
            int row = ineq.NewRow(floorPerMass[k] > 0.0 ? 0.0 : -floor);
            if (floorPerMass[k] > 0.0)
                ineq.Add(row, IX(k, AscentDynamics.IM), floor * floorPerMass[k]);
            if (un > 1e-12)
            {
                ineq.Add(row, IU(k, 0), -ux / un);
                ineq.Add(row, IU(k, 1), -uy / un);
                ineq.Add(row, IU(k, 2), -uz / un);
            }

            row = ineq.NewRow(-c.MFloor);
            ineq.Add(row, IX(k, 6), -1.0);

            double rx = xbar[k * NX], ry = xbar[k * NX + 1], rz = xbar[k * NX + 2];
            double rn = Math.Sqrt(rx * rx + ry * ry + rz * rz);
            row = ineq.NewRow(-c.RFloor);
            ineq.Add(row, IX(k, 0), -rx / rn);
            ineq.Add(row, IX(k, 1), -ry / rn);
            ineq.Add(row, IX(k, 2), -rz / rn);
        }

        // ---- q (tangent, backed off, slacked) and q-alpha (a cone on the linearised w, backed off, slacked).
        for (int a = 0; a < _act.Length; a++)
        {
            int k = _act[a];
            double q0 = lin.Q[k];
            double jqXbar = 0.0;
            for (int i = 0; i < NX; i++) jqXbar += lin.Jq[k * NX + i] * xbar[k * NX + i];

            // (q0 + Jq (x - xbar)) / qmax <= backoff + s_q
            int row = ineq.NewRow(st.PathBackoff - (q0 - jqXbar) / c.QMax);
            for (int i = 0; i < NX; i++)
                ineq.Add(row, IX(k, i), lin.Jq[k * NX + i] / c.QMax);
            ineq.Add(row, ISq(a), -1.0);

            // ||w0 + JwX dx + JwU du|| <= (QAmax / q0)(backoff + s_qa) - (|w0| / q0) Jq dx
            double w0x = lin.W[k * 3], w0y = lin.W[k * 3 + 1], w0z = lin.W[k * 3 + 2];
            double w0n = Math.Sqrt(w0x * w0x + w0y * w0y + w0z * w0z);
            int t = soc.NewRow(c.QAlphaMax / q0 * st.PathBackoff + w0n / q0 * jqXbar);
            soc.Add(t, ISqa(a), -c.QAlphaMax / q0);
            for (int i = 0; i < NX; i++)
                soc.Add(t, IX(k, i), w0n / q0 * lin.Jq[k * NX + i]);
            for (int r = 0; r < 3; r++)
            {
                double hw = lin.W[k * 3 + r];
                for (int i = 0; i < NX; i++) hw -= lin.JwX[(k * 3 + r) * NX + i] * xbar[k * NX + i];
                for (int j = 0; j < NU; j++) hw -= lin.JwU[(k * 3 + r) * NU + j] * ubar[k * NU + j];
                int wr = soc.NewRow(hw);
                for (int i = 0; i < NX; i++)
                    soc.Add(wr, IX(k, i), -lin.JwX[(k * 3 + r) * NX + i]);
                for (int j = 0; j < NU; j++)
                    soc.Add(wr, IU(k, j), -lin.JwU[(k * 3 + r) * NU + j]);
            }
            socDims.Add(4);

            // Thrust within 90 deg of the air-relative velocity, as a halfspace on the reference's airflow direction, slacked: -v_rel_hat . u <= s_pro. q-alpha is measured by sin(alpha), which is back to zero at 180 deg, so without this a stack whose thrust it cannot throttle meets the q limit by firing against the airflow to bleed off speed - a trajectory no speed-indexed profile can fly (#73). It never binds on a sane ascent.
            ProgradeRow(ineq, xbar, k, ISpro(a));
        }
        for (int a = 0; a < _proMargin.Length; a++)
        {
            ProgradeRow(ineq, xbar, _proMargin[a], ISpm(a));
            ineq.Add(ineq.NewRow(0.0), ISpm(a), -1.0);
        }
        for (int a = 0; a < _nA; a++)
        {
            ineq.Add(ineq.NewRow(0.0), ISq(a), -1.0);
            ineq.Add(ineq.NewRow(0.0), ISqa(a), -1.0);
            ineq.Add(ineq.NewRow(0.0), ISpro(a), -1.0);
        }
        for (int g = 0; g < limited.Length; g++)
            ineq.Add(ineq.NewRow(0.0), ISg(g), -1.0);

        // ---- thrust ceiling ||u_k|| <= 1, a cone per node.
        for (int k = 0; k < n; k++)
        {
            soc.NewRow(1.0);
            for (int j = 0; j < NU; j++)
                soc.Add(soc.NewRow(0.0), IU(k, j), -1.0);
            socDims.Add(4);
        }

        // ---- thrust acceleration T_bar ||u_k|| <= a (backoff m_k + m_bar_k s^g_k), a cone per limited node.
        for (int g = 0; g < limited.Length; g++)
        {
            if (!(limitThrust[g] > 0.0))
                continue;
            int k = limited[g];
            double a = c.AccC[c.NodeStage[k]], tl = limitThrust[g];
            int top = soc.NewRow(0.0);
            soc.Add(top, IX(k, AscentDynamics.IM), -a * st.PathBackoff / tl);
            soc.Add(top, ISg(g), -a * xbar[k * NX + AscentDynamics.IM] / tl);
            for (int j = 0; j < NU; j++)
                soc.Add(soc.NewRow(0.0), IU(k, j), -1.0);
            socDims.Add(4);
        }

        // ---- thrust direction rate ||d_k+1 - d_k|| <= omega sigma_i dtau_k + s^w_k, a cone per interval the reference already turns near the limit on (AscentSettings.AttitudeRateActive), with d_k the thrust's unit direction linearised about the reference (AscentCase.DirectionJacobian). sigma sits in the head as the variable it is, so the limit is on seconds, not on tau. A staging link is left free: its two nodes are the same instant in the plan, but the vehicle coasts for seconds between them and can turn then, and holding the direction across it made prisma_sat's first stage end pointing off the airflow to meet its second. Slacked and priced as the other path limits are: the seed's kick is instant, and a hard row would leave its first subproblems infeasible. Node 0's reference is straight up, as the lift-off rows have it (LiftoffReference).
        if (_rateAct.Length > 0)
        {
            Span<double> ha = stackalloc double[3], hb = stackalloc double[3];
            Span<double> ja = stackalloc double[9], jb = stackalloc double[9];
            double w = c.AttitudeRateC;
            for (int a = 0; a < _rateAct.Length; a++)
            {
                int k = _rateAct[a];
                ReadOnlySpan<double> ua = k == 0 ? u0Ref : ubar.AsSpan(k * NU, NU);
                if (!AscentCase.DirectionJacobian(ua, ha, ja) || !AscentCase.DirectionJacobian(ubar.AsSpan((k + 1) * NU, NU), hb, jb))
                    continue;
                int top = soc.NewRow(0.0);
                soc.Add(top, ISig(c.NodeStage[k]), -w * c.Dtau[k]);
                soc.Add(top, ISw(a), -1.0);
                for (int r = 0; r < 3; r++)
                {
                    int row = soc.NewRow(hb[r] - ha[r]);
                    for (int j = 0; j < NU; j++)
                    {
                        soc.Add(row, IU(k + 1, j), -jb[r * 3 + j]);
                        soc.Add(row, IU(k, j), ja[r * 3 + j]);
                    }
                }
                socDims.Add(4);
            }
            for (int a = 0; a < _rateAct.Length; a++)
                ineq.Add(ineq.NewRow(0.0), ISw(a), -1.0);
        }

        // ---- insertion, linearised about the last node, with slacks; and prograde.
        {
            int o = (n - 1) * NX;
            double rbx = xbar[o], rby = xbar[o + 1], rbz = xbar[o + 2];
            double vbx = xbar[o + 3], vby = xbar[o + 4], vbz = xbar[o + 5];
            double rbn = Math.Sqrt(rbx * rbx + rby * rby + rbz * rbz);
            double vbn = Math.Sqrt(vbx * vbx + vby * vby + vbz * vbz);
            int f = n - 1;

            int row = eq.NewRow(c.RTarget);
            eq.Add(row, IX(f, 0), rbx / rbn); eq.Add(row, IX(f, 1), rby / rbn); eq.Add(row, IX(f, 2), rbz / rbn);
            eq.Add(row, ITerm(0), -1.0);

            row = eq.NewRow(c.VTarget);
            eq.Add(row, IX(f, 3), vbx / vbn); eq.Add(row, IX(f, 4), vby / vbn); eq.Add(row, IX(f, 5), vbz / vbn);
            eq.Add(row, ITerm(1), -1.0);

            double rbvb = rbx * vbx + rby * vby + rbz * vbz;
            row = eq.NewRow(rbvb + c.RvTarget);
            eq.Add(row, IX(f, 0), vbx); eq.Add(row, IX(f, 1), vby); eq.Add(row, IX(f, 2), vbz);
            eq.Add(row, IX(f, 3), rbx); eq.Add(row, IX(f, 4), rby); eq.Add(row, IX(f, 5), rbz);
            eq.Add(row, ITerm(2), -1.0);

            // n(phi).r_f and n(phi).v_f, linearised in phi too: n(phi) ~ n_bar + (z x n_bar)(phi - phi_bar), and the cross term (z x n_bar).(r_f - r_bar)(phi - phi_bar) is second order.
            if (!_turnFree)
                phiBar = c.PlaneTurn0;
            double[] nh = c.PlaneNormal(phiBar);
            double[] dn = [-nh[1], nh[0], 0.0];
            double dnr = dn[0] * rbx + dn[1] * rby + dn[2] * rbz;
            double dnv = dn[0] * vbx + dn[1] * vby + dn[2] * vbz;
            row = eq.NewRow(_turnFree ? dnr * phiBar : 0.0);
            for (int i = 0; i < 3; i++) eq.Add(row, IX(f, i), nh[i]);
            if (_turnFree) eq.Add(row, IPhi, dnr);
            eq.Add(row, ITerm(3), -1.0);
            row = eq.NewRow(_turnFree ? dnv * phiBar : 0.0);
            for (int i = 0; i < 3; i++) eq.Add(row, IX(f, 3 + i), nh[i]);
            if (_turnFree) eq.Add(row, IPhi, dnv);
            eq.Add(row, ITerm(4), -1.0);

            // (rb x vb).n + (vb x n).(rf - rb) + (n x rb).(vf - vb) >= 0
            double hx = rby * vbz - rbz * vby, hy = rbz * vbx - rbx * vbz, hz = rbx * vby - rby * vbx;
            double hpro = hx * nh[0] + hy * nh[1] + hz * nh[2];
            double[] vxn = [vby * nh[2] - vbz * nh[1], vbz * nh[0] - vbx * nh[2], vbx * nh[1] - vby * nh[0]];
            double[] nxr = [nh[1] * rbz - nh[2] * rby, nh[2] * rbx - nh[0] * rbz, nh[0] * rby - nh[1] * rbx];
            double rhs = hpro - (vxn[0] * rbx + vxn[1] * rby + vxn[2] * rbz) - (nxr[0] * vbx + nxr[1] * vby + nxr[2] * vbz);
            row = ineq.NewRow(rhs);
            for (int i = 0; i < 3; i++)
            {
                ineq.Add(row, IX(f, i), -vxn[i]);
                ineq.Add(row, IX(f, 3 + i), -nxr[i]);
            }
        }

        // ---- trust region: a box on x (scaled), u, and sigma; and sigma's own bounds.
        for (int k = 0; k < n; k++)
        {
            for (int i = 0; i < NX; i++)
            {
                double xb = xbar[k * NX + i], w = tr * c.XScale[i];
                ineq.Add(ineq.NewRow(xb + w), IX(k, i), 1.0);
                ineq.Add(ineq.NewRow(-xb + w), IX(k, i), -1.0);
            }
            for (int j = 0; j < NU; j++)
            {
                double ub = k == 0 ? u0Ref[j] : ubar[k * NU + j];
                ineq.Add(ineq.NewRow(ub + tr), IU(k, j), 1.0);
                ineq.Add(ineq.NewRow(-ub + tr), IU(k, j), -1.0);
            }
        }
        for (int s = 0; s < c.S; s++)
        {
            if (double.IsFinite(c.SigFixed[s]))
                continue;
            double w = tr * c.SigScale;
            ineq.Add(ineq.NewRow(sigBar[s] + w), ISig(s), 1.0);
            ineq.Add(ineq.NewRow(-sigBar[s] + w), ISig(s), -1.0);
            ineq.Add(ineq.NewRow(-c.SigMin[s]), ISig(s), -1.0);
            ineq.Add(ineq.NewRow(c.SigMax[s]), ISig(s), 1.0);
        }
        if (_turnFree)
        {
            double w = tr * st.PlaneTurnTrust;
            ineq.Add(ineq.NewRow(phiBar + w), IPhi, 1.0);
            ineq.Add(ineq.NewRow(-phiBar + w), IPhi, -1.0);
            ineq.Add(ineq.NewRow(c.PlaneTurnMax), IPhi, 1.0);
            ineq.Add(ineq.NewRow(-c.PlaneTurnMin), IPhi, -1.0);
            // t >= |phi|, which the objective prices.
            int up = ineq.NewRow(0.0);
            ineq.Add(up, IPhi, 1.0);
            ineq.Add(up, IPhiAbs, -1.0);
            int dn = ineq.NewRow(0.0);
            ineq.Add(dn, IPhi, -1.0);
            ineq.Add(dn, IPhiAbs, -1.0);
        }

        // ---- the booster's reserve: its change from the stage list's, boxed and bounded; and what the booster needs from where it separates, linearised in the separation state and time:
        //   R0 + dR + s >= need_bar + g_r.(r - r_bar) + g_v.(v - v_bar) + g_t (t - t_bar),  t = sum of the burns to separation.
        if (_recovery)
        {
            double w = tr * st.RecoveryTrust;
            ineq.Add(ineq.NewRow(drBar + w), IDR, 1.0);
            ineq.Add(ineq.NewRow(-drBar + w), IDR, -1.0);
            ineq.Add(ineq.NewRow(c.RMaxC), IDR, 1.0);
            ineq.Add(ineq.NewRow(-c.RMinC), IDR, -1.0);
            ineq.Add(ineq.NewRow(0.0), ISRec, -1.0);
            if (need.Ok)
            {
                AscentDynamics d = c.Dyn;
                int ks = c.Ends[c.RecStage];
                double needC = need.RequiredKg / d.MU;
                double rhs = c.R0C - needC;
                int row = ineq.NewRow(0.0);
                for (int i = 0; i < 3; i++)
                {
                    double gr = need.GradPosition[i] * d.LU / d.MU, gv = need.GradVelocity[i] * d.VU / d.MU;
                    ineq.Add(row, IX(ks, i), gr);
                    ineq.Add(row, IX(ks, 3 + i), gv);
                    rhs += gr * xbar[ks * NX + i] + gv * xbar[ks * NX + 3 + i];
                }
                double gt = need.GradTime * d.TU / d.MU;
                for (int s = 0; s <= c.RecStage; s++)
                {
                    ineq.Add(row, ISig(s), gt);
                    rhs += gt * sigBar[s];
                }
                ineq.Add(row, IDR, -1.0);
                ineq.Add(row, ISRec, -1.0);
                ineq.Rhs[row] = rhs;
            }
        }

        // ---- objective.
        var cvec = new double[_nVar];
        cvec[IX(n - 1, 6)] = -1.0;
        for (int a = 0; a < _nA; a++)
        {
            cvec[ISq(a)] = st.RhoPath;
            cvec[ISqa(a)] = st.RhoPath;
            cvec[ISpro(a)] = st.RhoPath;
        }
        for (int g = 0; g < limited.Length; g++)
            cvec[ISg(g)] = st.RhoPath;
        if (_turnFree)
            cvec[IPhiAbs] = st.PlaneTurnPrice;
        if (_recovery)
            cvec[ISRec] = st.RhoRecovery;
        for (int a = 0; a < _rateAct.Length; a++)
            cvec[ISw(a)] = st.RhoPath;
        for (int a = 0; a < _proMargin.Length; a++)
            cvec[ISpm(a)] = st.RhoPath * _proMarginWeight[a];

        var p = new SparseCcs(_nVar, _nVar);
        double wdt = st.SmoothingWeight;
        for (int k = 0; k < n - 1; k++)
            for (int j = 0; j < NU; j++)
            {
                int ia = IU(k, j), ib = IU(k + 1, j);
                p.Add(ia, ia, 2.0 * wdt);
                p.Add(ib, ib, 2.0 * wdt);
                p.Add(ia, ib, -2.0 * wdt);
            }
        for (int cw = 0; cw < c.Coll.Length; cw++)
            for (int i = 0; i < NX; i++)
            {
                double d = c.DScale[i];
                p.Add(IW(cw, i), IW(cw, i), 2.0 * st.RhoVirtualControl / (d * d));
            }
        for (int j = 0; j < 5; j++)
            p.Add(ITerm(j), ITerm(j), 2.0 * st.RhoTerminal);

        // ---- to Clarabel: equalities, then the orthant, then the cones in order.
        var aMat = new SparseCcs(eq.Count, _nVar);
        foreach ((int row, int col, double v) in eq.Entries) aMat.Add(row, col, v);
        var gMat = new SparseCcs(ineq.Count + soc.Count, _nVar);
        foreach ((int row, int col, double v) in ineq.Entries) gMat.Add(row, col, v);
        foreach ((int row, int col, double v) in soc.Entries) gMat.Add(ineq.Count + row, col, v);
        var h = new double[ineq.Count + soc.Count];
        ineq.Rhs.CopyTo(h, 0);
        soc.Rhs.CopyTo(h, ineq.Count);

        // The thrust cones were emitted after the q-alpha cones, the acceleration cones after them and the rate cones last, so the dimension list is in row order already.
        var problem = new ConicProblem
        {
            C = cvec,
            P = p,
            A = aMat,
            B = [.. eq.Rhs],
            G = gMat,
            H = h,
            PositiveOrthantDim = ineq.Count,
            SocDims = [.. socDims],
        };

        ConicResult res = ClarabelSolver.Solve(problem, out ClarabelSolver.ClarabelSolveInfo info,
            maxIterations: st.SubproblemMaxIterations, eps: st.SubproblemEps);
        if (!res.IsOptimal || res.X.Length != _nVar)
            return new Solved(false, res.Status.ToString(), [], [], [], [], [], [], [], [], [], res.Iterations, info.TotalMs);

        double[] x = res.X;
        return new Solved(true, res.Status.ToString(),
            x[..(n * NX)], x[_oU..(_oU + n * NU)], x[_oW..(_oW + c.Coll.Length * NX)],
            x[_oSig..(_oSig + c.S)], x[_oTerm..(_oTerm + 5)], x[_oSq..(_oSq + _nA)], x[_oSqa..(_oSqa + _nA)], x[_oSpro..(_oSpro + _nA)],
            x[_oSg..(_oSg + limited.Length)], res.Iterations, info.TotalMs, _turnFree ? x[_oPhi] : c.PlaneTurn0,
            _recovery ? x[_oDR] : 0.0, _recovery ? x[_oSRec] : 0.0,
            x[_oSw..(_oSw + _rateAct.Length)], x[_oSpm..(_oSpm + _proMargin.Length)]);
    }

    /// <summary>-v_rel_bar_hat . u_k &lt;= slack: the thrust within 90 deg of the reference's airflow at node k.</summary>
    private void ProgradeRow(Rows ineq, double[] xbar, int k, int slack)
    {
        double[] air = _c.AirVelocity(xbar.AsSpan(k * NX, NX));
        double an = AscentCase.Norm3(air);
        if (!(an > 1e-12))
            return;
        int pro = ineq.NewRow(0.0);
        for (int j = 0; j < NU; j++)
            ineq.Add(pro, IU(k, j), -air[j] / an);
        ineq.Add(pro, slack, -1.0);
    }

    /// <summary>
    /// The lift-off thrust the floor and the trust box are taken about: the reference's throttle, turned straight up.
    ///
    /// THE LIFT-OFF ROWS PIN u_1 STRAIGHT UP, SO NOTHING ELSE MAY ASK FOR A u_1 THAT IS NOT. The seed's thrust is projected into the target plane (AscentSeed.Direction, as launch3dof.py's _tdir), so off the plane its u_1 leans away from straight up by the pad's angle to the plane. Taken about that leaning u_1, the box |u_1 - u_bar_1| &lt;= tr and the floor u_bar_hat . u_1 &gt;= floor both rule out every straight-up u_1 once the lean is more than a few degrees: about 6 deg for the box at the first iteration's tr of 0.1, and acos(floor) for the floor. The first subproblem was infeasible, and so was every retry, since each one only shrank the box (#90). Turned straight up at its own throttle, the reference is itself a u_1 the problem allows. From the second iteration on u_bar_1 is straight up already, so this changes nothing there, nor for a pad in the plane.
    /// </summary>
    private static double[] LiftoffReference(AscentCase c, double[] ubar)
    {
        double mag = Math.Sqrt(ubar[0] * ubar[0] + ubar[1] * ubar[1] + ubar[2] * ubar[2]);
        return [mag * c.LiftoffDir[0], mag * c.LiftoffDir[1], mag * c.LiftoffDir[2]];
    }

    /// <summary>Two unit vectors perpendicular to d and to each other.</summary>
    private static void Perpendiculars(double[] d, out double[] p1, out double[] p2)
    {
        double[] refv = Math.Abs(d[2]) < 0.9 ? [0.0, 0.0, 1.0] : [1.0, 0.0, 0.0];
        double ax = refv[1] * d[2] - refv[2] * d[1];
        double ay = refv[2] * d[0] - refv[0] * d[2];
        double az = refv[0] * d[1] - refv[1] * d[0];
        double an = Math.Sqrt(ax * ax + ay * ay + az * az);
        p1 = [ax / an, ay / an, az / an];
        p2 = [d[1] * p1[2] - d[2] * p1[1], d[2] * p1[0] - d[0] * p1[2], d[0] * p1[1] - d[1] * p1[0]];
    }
}

/// <summary>Every node's linearisation, flat, node-major.</summary>
internal sealed class Linearization
{
    public readonly double[] F, A, B, W, JwX, JwU, Q, Jq;

    public Linearization(int n)
    {
        const int nx = AscentCase.NX, nu = AscentCase.NU;
        F = new double[n * nx];
        A = new double[n * nx * nx];
        B = new double[n * nx * nu];
        W = new double[n * 3];
        JwX = new double[n * 3 * nx];
        JwU = new double[n * 3 * nu];
        Q = new double[n];
        Jq = new double[n * nx];
    }

    public void Fill(AscentCase c, double[] xbar, double[] ubar)
    {
        const int nx = AscentCase.NX, nu = AscentCase.NU;
        for (int k = 0; k < c.N; k++)
        {
            c.Dyn.Linearize(xbar.AsSpan(k * nx, nx), ubar.AsSpan(k * nu, nu), k,
                F.AsSpan(k * nx, nx), A.AsSpan(k * nx * nx, nx * nx), B.AsSpan(k * nx * nu, nx * nu),
                W.AsSpan(k * 3, 3), JwX.AsSpan(k * 3 * nx, 3 * nx), JwU.AsSpan(k * 3 * nu, 3 * nu),
                out Q[k], Jq.AsSpan(k * nx, nx));
        }
    }
}
