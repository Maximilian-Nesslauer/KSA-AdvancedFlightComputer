using System.Globalization;
using AdvancedFlightComputer.Guidance.Numerics;
using AdvancedFlightComputer.Features.LandingSites;
using AdvancedFlightComputer.Guidance.Scvx.SixDof;

/// <summary>
/// --catch-flip: THE CATCH'S FLIP FROM THE HAND-OVER TO THE ARMS, the 2026-11-29 f92f3d55 catches' failure (05:39-05:57: handed over at 520 m, ignition 5 s on, lit at
/// 238-304 m with the hull still at 72-79 deg, the flip in the burn throwing the craft 9-14 m/s sideways and 20 m past the axis; the plans made up the error with
/// phantom velocity on the coast's intervals, and the catches stopped 18-130 m beside the arms), and the catch's hand-over lead that fixes it
/// (CatchApproachRules.CatchHandoverLeadS). The flight's loop on the flight's clock, with the craft INTEGRATED and turning on the torque its thrusters deliver:
/// <list type="bullet">
/// <item>the --catch Starship on the 2026-11-29 engine (one Raptor, the engines' floor), its 2.73 deg gimbal trim in body y, the plans' learnt bias folded into gravity
///   (0.62 m/s^2 up, 0.14 toward the tower), KSAStarship's own catch file and boxes (KsaStarshipCatchFixture), the corridor as flown (the trim lean, its window at
///   the lower end of each interval, the axis aimed 4 m under the fitting as p5's toml);</item>
/// <item>the plans' RCS box per pitch and yaw axis (--plan-rcs N m: 300 kN m as the flights planned two axes at once), the craft's RCS a JOINT limit on the two
///   (--truth-l1 N m: |tau_x| + |tau_y| &lt;= 372 kN m, what the thrusters gave against those asks: 164 + 209, 195 + 177), its roll 30 kN m;</item>
/// <item>the craft by RK4 at 10 ms on the plan's model, the engine off in the plan's coast, the plan's controls (first-order hold) with the flight's attitude feedback
///   (AttitudeFeedback6Dof's PD, 1.5 rad/s and 0.8) on the RCS and, lit, the gimbals' margin past the plan's cone (15 deg hardware); --truth-tower and --truth-up
///   give it acceleration the plans do not know of;</item>
/// <item>THE STANDBY (--lead s) as Ksa6DofGuidance.Track runs it along bellyflop's fall (the hull held flat; d305b9f4 p5's fall, moved up to --standby-from m): cold
///   on the tightened corridor, then 2 iterations every 0.2 s, handed over once a plan through the gate lights the lead or less from now. Without --lead, a cold plan
///   from a flight's own hand-over state;</item>
/// <item>the flying loop as Ksa6DofGuidance.Update runs it in flight: a re-solve every 0.165 s of one SCvx iteration (3 after a refusal and on the wide retry),
///   resampled onto the craft with the end kept, through the flight's gate, a refused one leaving the plan flown, a warm restart after 15 refusals; the 1 s ignition
///   lock and NO LATER IGNITION 0.2 s;</item>
/// <item>after the ignition the coast's ten intervals kept at zero length until the NODE STEP rebuilds the plan without them (SixDof.StepNodeGates: the old plan read
///   from its burn on, shifted onto the craft, ONE iteration through the warm gate as the flights' "after 1 iters"; refused, retried once the speed is a third down).</item>
/// </list>
/// Read: where the craft lights and how tilted, where its flip is done (under 10 deg), the plans' summed phantom velocity, the node step, and where the pins are along
/// and across the arms when the fitting passes 6 m above its end height (the tower's TRACK at pin dz 6; its capture box |Ey| &lt;= 3, |Ez| &lt;= 5; |Ey| &lt;= 0.8 below dz 2).
/// <para>
/// Held: the flights' own hand-overs (f92f3d55 p5's 521 m thrown off, d305b9f4 p5's 795 m on the axis) and the 5 s rule's (thrown off) reproduced; the catch's lead
/// on the axis at TRACK within 1 m at 5 m/s or less over the mass floor, its flip done by 120 m, and on the axis against the thrusters at 300 kN m, the flights' own
/// 390 kN m RCS box, more down than the bias, and a standby from 1400 m. Reported: the thrusters at 250 kN m, more up than the bias, a standby from 2600 m, an
/// unknown 0.15 m/s^2 along the arms, and the lead a second either side. --flip-one runs one case from the knobs (--lead, --standby-from, --plan-rcs, --truth-l1,
/// --truth-tower, --truth-up, --from-d305, --start-alt, --coast-seed, --burn-seed, --node-step-its, --fly-its, --no-feedback, --verbose).
/// </para>
/// <para>
/// TRIED HERE AND NOT TAKEN (2026-11-29): a flip window (the hull within 10 deg of the trim lean below 70 m over the upright knee, opening over 150 m), the coast's
/// virtual control priced by its own length (zero-length intervals at 50 times), and the plans' RCS box at the delivered 186 kN m. None saved the 5 s hand-overs (all
/// 60-130 m off); at a 9-10 s lead they changed nothing that mattered, and at 7-8 s the flip window refused 190 re-solves and the 186 kN m box planned lower.
/// </para>
/// </summary>
internal static partial class CatchCorridorCheck
{
    // The flight's states at the hand-over (cycle.csv row 0): x y z vx vy vz qw qx qy qz wx wy wz m, site frame about the catch point.
    //  f92f3d55 p5 05:43:54 (navbox 20261129-054354): 521 m, the hull at 91.1 deg, ignition 5 s on.
    private static readonly double[] FlipStartTrim = [4.695234, 5.421803, 521.0727, -0.3365169, -0.407727, -42.77086, 0.6434834, -0.6570734, 0.2792101, -0.2760894, -0.0007225726, -0.004441814, -0.00149457, 94937.82];
    //  d305b9f4 p5 03:36:24 (navbox 20261129-033624): 795 m, 90.8 deg; it lit at 375 m and arrived on the axis.
    private static readonly double[] FlipStartD305 = [5.464293, 7.13993, 794.6818, -0.08868488, -0.1368838, -43.42593, 0.6428387, -0.6511633, 0.2877465, -0.2827486, -0.001237025, -0.002353969, 0.001014445, 94983.75];

    private const double FlipBiasUp = 0.62, FlipBiasTower = 0.14, FlipTrimDeg = 2.73, FlipAimBelowM = 4.0;
    private const double FlipHardwareGimbalDeg = 15.0;
    private const double FlipPinDzTrack = 6.0;

    private sealed class FlipOptions
    {
        public string Label = "";
        public double[] Start = FlipStartTrim;
        // The start fallen flat to this height first (FallFlat), m; NaN for the start as it is.
        public double StartAltM = double.NaN;
        // THE STANDBY: from this height on the d305b9f4 fall (Start fallen or backed up flat), handed over LeadS s before its plan lights; NaN, the cold plan at Start.
        public double LeadS = double.NaN, StandbyFromM = 2000.0;
        // The plans' RCS box a pitch-yaw axis, N m; the craft's joint limit on the two and its roll, N m.
        public double PlanRcsNm = 3.0e5, TruthL1Nm = 3.72e5, TruthRollNm = 3.0e4;
        // What the craft has that the plans do not know: more acceleration toward the tower and up, m/s^2.
        public double TruthTowerMs2, TruthUpMs2;
        // The flight's clock.
        public double DtS = 0.165;
        public int Iterations = 1, RecoverIterations = 3, RetryIterations = 3, NodeStepIterations = 1, RestartAfter = 15, RestartIterations = 8;
        // The hand-over plan's seed (the standby's: ignition in 5 s, a 12.4 s burn), s.
        public double CoastSeedS = 5.0, BurnSeedS = 12.4;
        public bool Feedback = true;
    }

    private sealed class FlipRun
    {
        public string Label = "";
        public bool ColdOk;
        public int Plans, Refused, NodeStepTries, Restarts;
        public string NodeStep = "none";
        public double HandoverZ = double.NaN, HandoverLeadS = double.NaN, HandoverT;
        public double IgnitionZ = double.NaN, IgnitionTiltDeg = double.NaN, IgnitionT = double.NaN, HandoverIgnitionZ = double.NaN, HandoverBurnS = double.NaN;
        public double Under10Z = double.NaN, Under5Z = double.NaN, FlipDoneZ = double.NaN;
        public double PhantomCoastWorst, PhantomLitWorst, PhantomLitMean, ZeroLengthJumpWorst;
        public double ThrowMs = double.NaN;
        public double At100Off = double.NaN, At100Vh = double.NaN;
        public double TrackEy = double.NaN, TrackEz = double.NaN, TrackVz = double.NaN, TrackT = double.NaN;
        public double LowEyWorst = double.NaN;
        public double EndZ, EndEy, EndEz, EndVz, EndMassOver;
        public List<string> Steps = [];
    }

    /// <summary>The flight's attitude feedback on what the plan leaves of the RCS and, lit, the gimbals' margin, around the plan's controls; the craft by RK4.</summary>
    private sealed class FlipCraft(Dynamics6Dof.Params dyn, FlipOptions o)
    {
        private const double StepS = 0.01, BandwidthRadS = 1.5, Damping = 0.8;
        private readonly Dynamics6Dof.Params _burn = dyn, _coast = dyn.WithEngineOff();

        public double[] Step(double[] x0, FlownPlan plan, double tFrom, double tTo, int n, int c, List<(double T, double[] X)> traj)
        {
            int nu = plan.U.Length / n;
            var x = (double[])x0.Clone();
            var u = new double[nu];
            var xp = new double[NX];
            double[] k1 = new double[NX], k2 = new double[NX], k3 = new double[NX], k4 = new double[NX], xt = new double[NX];
            double t = tFrom;
            while (t < tTo - 1e-9)
            {
                double h = Math.Min(StepS, tTo - t);
                Derivative(x, plan, t, n, c, u, xp, k1);
                for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * h * k1[i];
                Derivative(xt, plan, t + 0.5 * h, n, c, u, xp, k2);
                for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * h * k2[i];
                Derivative(xt, plan, t + 0.5 * h, n, c, u, xp, k3);
                for (int i = 0; i < NX; i++) xt[i] = x[i] + h * k3[i];
                Derivative(xt, plan, t + h, n, c, u, xp, k4);
                for (int i = 0; i < NX; i++) x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
                int q = Dynamics6Dof.IQ;
                double qn = Math.Sqrt(x[q] * x[q] + x[q + 1] * x[q + 1] + x[q + 2] * x[q + 2] + x[q + 3] * x[q + 3]);
                for (int i = q; i < q + 4; i++) x[i] /= qn;
                t += h;
                traj.Add((t, (double[])x.Clone()));
            }
            return x;
        }

        private void Derivative(double[] x, FlownPlan plan, double t, int n, int c, double[] u, double[] xp, double[] xdot)
        {
            double rel = t - plan.T;
            int j = 0;
            while (j < n - 2 && Scvx6DofSolver.NodeTime(j + 1, n, c, plan.Sigma, plan.Coast) <= rel)
                j++;
            double a = Scvx6DofSolver.NodeTime(j, n, c, plan.Sigma, plan.Coast), b = Scvx6DofSolver.NodeTime(j + 1, n, c, plan.Sigma, plan.Coast);
            double f = b - a > 1e-9 ? Math.Clamp((rel - a) / (b - a), 0.0, 1.0) : 0.0;
            int nu = u.Length;
            for (int i = 0; i < nu; i++)
                u[i] = plan.U[j * nu + i] + f * (plan.U[(j + 1) * nu + i] - plan.U[j * nu + i]);
            bool lit = rel >= plan.Coast;
            int q = Dynamics6Dof.IQ, w = Dynamics6Dof.IW, rc = Dynamics6Dof.IRCS;
            double[] tau = [u[rc], u[rc + 1], u[rc + 2]];
            if (o.Feedback)
            {
                for (int i = 0; i < NX; i++)
                    xp[i] = plan.X[j * NX + i] + f * (plan.X[(j + 1) * NX + i] - plan.X[j * NX + i]);
                double pn = Math.Sqrt(xp[q] * xp[q] + xp[q + 1] * xp[q + 1] + xp[q + 2] * xp[q + 2] + xp[q + 3] * xp[q + 3]);
                double pw = xp[q] / pn, px = -xp[q + 1] / pn, py = -xp[q + 2] / pn, pz = -xp[q + 3] / pn;
                double cw = x[q], cx = x[q + 1], cy = x[q + 2], cz = x[q + 3];
                double dw = pw * cw - px * cx - py * cy - pz * cz;
                double dx = pw * cx + px * cw + py * cz - pz * cy;
                double dy = pw * cy - px * cz + py * cw + pz * cx;
                double dz = pw * cz + px * cy - py * cx + pz * cw;
                double sgn = dw < 0.0 ? -2.0 : 2.0;
                double[] theta = [sgn * dx, sgn * dy, sgn * dz];
                double[] inertia = [_burn.Ixx, _burn.Iyy, _burn.Izz];
                for (int ax = 0; ax < 3; ax++)
                    tau[ax] += -inertia[ax] * (BandwidthRadS * BandwidthRadS * theta[ax] + 2.0 * Damping * BandwidthRadS * (x[w + ax] - xp[w + ax]));
            }
            // The thrusters: a joint limit on pitch and yaw, the roll its own.
            double[] rcs = [tau[0], tau[1], Math.Clamp(tau[2], -o.TruthRollNm, o.TruthRollNm)];
            double l1 = Math.Abs(rcs[0]) + Math.Abs(rcs[1]);
            if (l1 > o.TruthL1Nm)
            {
                rcs[0] *= o.TruthL1Nm / l1;
                rcs[1] *= o.TruthL1Nm / l1;
            }
            // Lit, the rest of the demand on the gimbals' margin past the plan's own deflection (a pure torque here).
            if (lit)
            {
                double thrust = Math.Max(u[Dynamics6Dof.IT], 0.0);
                for (int ax = 0; ax < 2; ax++)
                {
                    double planTan = thrust > 1.0 ? Math.Abs(u[ax == 0 ? Dynamics6Dof.ITDY : Dynamics6Dof.ITDX]) / thrust : 0.0;
                    double margin = thrust * _burn.LArm * Math.Max(Math.Tan(FlipHardwareGimbalDeg * Math.PI / 180.0) - planTan, 0.0);
                    rcs[ax] += Math.Clamp(tau[ax] - rcs[ax], -margin, margin);
                }
            }
            for (int ax = 0; ax < 3; ax++)
                u[rc + ax] = rcs[ax];
            Dynamics6Dof.Eval(x, u, lit ? _burn : _coast, xdot);
        }
    }

    /// <summary>A plan resampled <paramref name="elapsed"/> s on onto a grid of <paramref name="cNew"/> coast intervals (Ksa6DofGuidance.ResamplePlan across a rebuild).</summary>
    private static void FlipResample(double[] xo, double[] uo, int n, int cOld, double coastO, double burnO, double elapsed, int cNew, double coastN, double burnN, double[] xs, double[] us)
    {
        int nu = uo.Length / n;
        var to = new double[n];
        for (int k = 0; k < n; k++) to[k] = NodeTime(k, n, cOld, coastO, burnO);
        Span<double> p = stackalloc double[3];
        Span<double> v = stackalloc double[3];
        Span<double> q = stackalloc double[4];
        for (int k = 0; k < n; k++)
        {
            double t = Math.Min(elapsed + NodeTime(k, n, cNew, coastN, burnN), to[n - 1]);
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

    /// <summary>The start <paramref name="from"/> fallen on, belly first as bellyflop holds it (its attitude kept, no turn), the engine off, to <paramref name="altM"/>: a hand-over that comes there.</summary>
    private static double[] FallFlat(double[] from, double altM, Dynamics6Dof.Params dyn)
        => FallFlat(from, altM, double.PositiveInfinity, dyn);

    /// <summary>As above, for <paramref name="forS"/> s at the most (backed up the fall, to a height above the start, when <paramref name="altM"/> is above it).</summary>
    private static double[] FallFlat(double[] from, double altM, double forS, Dynamics6Dof.Params dyn)
    {
        Dynamics6Dof.Params coast = dyn.WithEngineOff();
        var x = (double[])from.Clone();
        for (int i = 10; i < 13; i++) x[i] = 0.0;
        var u = new double[coast.NU];
        double[] k1 = new double[NX], k2 = new double[NX], k3 = new double[NX], k4 = new double[NX], xt = new double[NX];
        bool up = altM > x[2];
        double h, t = 0.0;
        void F(double[] s, double[] d)
        {
            Dynamics6Dof.Eval(s, u, coast, d);
            for (int i = 6; i < 13; i++) d[i] = 0.0;
        }
        while ((up ? x[2] < altM : x[2] > altM) && t < forS - 1e-9)
        {
            h = (up ? -1.0 : 1.0) * Math.Min(0.01, forS - t);
            t += Math.Abs(h);
            F(x, k1);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * h * k1[i];
            F(xt, k2);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + 0.5 * h * k2[i];
            F(xt, k3);
            for (int i = 0; i < NX; i++) xt[i] = x[i] + h * k3[i];
            F(xt, k4);
            for (int i = 0; i < NX; i++) x[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
        }
        return x;
    }

    private static double FlipTiltDeg(double[] x)
        => Math.Acos(Math.Clamp(1.0 - 2.0 * (x[7] * x[7] + x[8] * x[8]), -1.0, 1.0)) * 180.0 / Math.PI;

    /// <summary>The fitting's place along the open side (Ey) and across it (Ez), m, and its height above where the plan ends it (pin dz), m.</summary>
    private static (double Ey, double Ez, double Dz) FlipPins(double[] x, double[] open)
    {
        (double ax, double ay, double az) = CatchLean.Axis(x[6], x[7], x[8], x[9]);
        double px = x[0] + FittingAboveCom * ax, py = x[1] + FittingAboveCom * ay, pz = x[2] + FittingAboveCom * az;
        return (px * open[0] + py * open[1], -px * open[1] + py * open[0], pz - (Zf + FittingAboveCom));
    }

    private static Dynamics6Dof.Params FlipParams(double trimY, double[] open)
    {
        Dynamics6Dof.Params p = Params();
        p.ThrustMomentX = -Arm * trimY;
        p.Isp = FlownIsp;
        p.MassFlowOffset = FlownMdot0;
        p.Gx = -FlipBiasTower * open[0];
        p.Gy = -FlipBiasTower * open[1];
        p.Gz = -G + FlipBiasUp;
        return p;
    }

    private static FlipRun FlipFly(FlipOptions o, CatchCorridorSpec specIn, double[] open)
    {
        const int n = ReplayNodes;
        int c = ReplayCoastIntervals;
        var r = new FlipRun { Label = o.Label };
        double savedRcs = RcsPitchNm;
        RcsPitchNm = o.PlanRcsNm;
        var solvers = new List<Scvx6DofSolver>();
        try
        {
            double trimX = 0.0, trimY = -Math.Tan(FlipTrimDeg * Math.PI / 180.0);
            double yaw = Math.Atan2(-open[0], open[1]);
            CatchCorridorSpec spec = specIn with { AxisAimBelowFittingM = FlipAimBelowM };
            CatchLean lean = CatchCorridorBuilder.LeanWithin(spec, CatchLean.FromTrim(trimX, trimY, 1.0, 0.0), out _);
            Dynamics6Dof.Params dyn = FlipParams(trimY, open);
            double[] x0 = double.IsFinite(o.StartAltM) ? FallFlat(o.Start, o.StartAltM, dyn) : (double[])o.Start.Clone();
            double massFloor = FlownDryKg + 0.01 * (x0[13] - FlownDryKg);
            var notes = new List<string>();
            CatchCorridorValues values = CatchCorridorBuilder.Build(spec, Hull, Zf, FlownCraftTiltDeg, 0.0, massFloor, notes, CatchAimRules.ApproachClearanceM,
                                                                    uprightAtIntervalLow: true, lean: lean);
            foreach (string note in notes.Distinct())
                r.Steps.Add("corridor: " + note);
            double[] xf = new double[NX];
            xf[2] = Zf;
            xf[5] = -TrimEndSinkMs;
            (xf[6], xf[7], xf[8], xf[9]) = lean.After(Math.Cos(0.5 * yaw), Math.Sin(0.5 * yaw));
            {
                (double ax, double ay, _) = CatchLean.Axis(xf[6], xf[7], xf[8], xf[9]);
                xf[0] = -(FittingAboveCom - FlipAimBelowM) * ax;
                xf[1] = -(FittingAboveCom - FlipAimBelowM) * ay;
            }
            Scvx6DofConfig Build(double[] from, int coastIntervals, double burn)
            {
                Scvx6DofConfig cfg = Config(from, xf, n, coastIntervals, burn, CatchCorridorLayout.Of(values), FlownTmax, FlownFloorEngine, trimX: trimX, trimY: trimY);
                cfg.TerminalAttitudeWeight = 2.0e3;
                cfg.TerminalRateWeight = 2.0e3;
                cfg.TerminalPhaseS = 3.0;
                cfg.TerminalPhaseTiltWeight = 30.0;
                cfg.TerminalPhaseRateWeight = 7.5;
                return cfg;
            }
            Scvx6DofSolver NewSolver(Scvx6DofConfig cfg)
            {
                var s = new Scvx6DofSolver(cfg, dyn)
                {
                    SubproblemEps = Scvx6DofSolver.RealTimeEpsFor(dyn, n),
                    MaxSubproblemIterations = 20000,
                    EscalatedSubproblemIterations = 40000,
                };
                solvers.Add(s);
                return s;
            }

            double now = 0.0;
            Scvx6DofConfig flyCfg;
            Scvx6DofSolver fly;
            FlightPricing pricing;
            FlownPlan flying;
            if (double.IsFinite(o.LeadS))
            {
                // THE STANDBY as Ksa6DofGuidance.Track flies it along bellyflop's fall (the hull held flat): a cold solve on the tightened corridor, then every 0.2 s the
                // reference resampled onto the craft with its end kept, 2 iterations through the gate, a stage up for a plan through it; handed over once a plan
                // through the gate lights LeadS s from now or sooner (Bellyflop's THREE-DOF TAKEOVER BEFORE IGNITION, or a catch's lead).
                // Above the start the fall is moved up as it is (it is at its terminal speed; backed up the drag diverges), under it fallen to there.
                double[] xs = (double[])o.Start.Clone();
                if (o.StandbyFromM > xs[2])
                    xs[2] = o.StandbyFromM;
                else
                    xs = FallFlat(xs, o.StandbyFromM, dyn);
                CatchCorridorValues standbyValues = CatchCorridorBuilder.Build(spec, Hull, Zf, FlownCraftTiltDeg, 1.0, massFloor, null, CatchAimRules.ApproachClearanceM, lean: lean);
                double coast0 = Math.Max((xs[2] - 380.0) / Math.Max(-xs[5], 1.0), 2.0), burn0 = 14.0;
                flyCfg = Build(xs, c, burn0);
                fly = NewSolver(flyCfg);
                ColdSeed6Dof.BuildWithCoast(xs, xf, coast0, burn0, n, c, flyCfg, dyn, out double[] xss, out double[] uss);
                fly.Initialize(xs, xf, xss, uss, burn0, trustRegion: fly.TrustRegionMax, coastSigmaSeed: coast0);
                fly.SetCatchValues(standbyValues);
                pricing = new FlightPricing(flyCfg, xs[13], true);
                pricing.Apply(fly, n, c, burn0 + coast0, burn0, coast0);
                FlownPlan? published = null;
                for (int i = 0; i < 40 && published == null; i++)
                {
                    ScvxIteration it = fly.Iterate();
                    if (it.Accepted && FlightGate(fly, xs[13], out double[]? st, out _) <= 1.0)
                        published = Publish(fly, 0.0, st!);
                }
                double t = 0.0, solverT = 0.0;
                double[] sx = (double[])xs.Clone();
                while (sx[2] > 250.0)
                {
                    if (published != null && published.T + published.Coast - t <= o.LeadS && t - published.T <= 0.5)
                        break;
                    t += 0.2;
                    sx = FallFlat(sx, double.NegativeInfinity, 0.2, dyn);
                    double elapsed = t - solverT, coastOld = fly.CoastSigma, burnOld = fly.Sigma;
                    double coastNew = Math.Max(coastOld - elapsed, 0.0), burnNew = Math.Max(burnOld - Math.Max(elapsed - coastOld, 0.0), 0.15 * burnOld);
                    var xr = new double[n * NX];
                    var ur = new double[fly.ReferenceU.Length];
                    Resample(fly.ReferenceX, fly.ReferenceU, n, c, coastOld, burnOld, elapsed, coastNew, burnNew, xr, ur);
                    ColdReferenceShift.Apply(xr, n, burnNew, sx, c, coastNew, keepEnd: true);
                    fly.Reseed(sx, xr, ur, burnNew, trustRegion: Math.Clamp(fly.TrustRegion, 0.05, fly.TrustRegionMax), coastSigma: coastNew);
                    pricing.Apply(fly, n, c, burnNew + coastNew, burnNew, coastNew);
                    ScvxStatus status = fly.Solve(2);
                    solverT = t;
                    bool okS = FlightGate(fly, xs[13], out double[]? stS, out _) <= 1.0;
                    if (okS || status is ScvxStatus.Failed or ScvxStatus.TrustRegionCollapsed)
                        pricing.Stage = Math.Clamp(pricing.Stage + (okS ? 1 : -1), 0, FlightPricing.Stages);
                    if (okS)
                        published = Publish(fly, t, stS!);
                    if (_verbose && published != null && Math.Abs(t / 2.0 - Math.Round(t / 2.0)) < 1e-6)
                        r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                            $"standby t {t:F1} z {sx[2]:F0}: {(okS ? "published" : "refused ")} ignition in {published.T + published.Coast - t:F2} s at {published.X[c * NX + 2]:F0} m, burn {published.Sigma:F2} s, end {published.EndMass - massFloor:+0;-0} kg"));
                }
                if (published == null || sx[2] <= 250.0)
                {
                    r.Steps.Add("the standby never handed over");
                    return r;
                }
                x0 = sx;
                now = t;
                // Engaged: the corridor as flown, on the standby's own solver and plan.
                fly.SetCatchValues(values);
                flying = published;
            }
            else
            {
                // THE HAND-OVER PLAN: cold from the hand-over state on the standby's seed, through the gate, at the refined price as the standby's warm plans were.
                flyCfg = Build(x0, c, o.BurnSeedS);
                fly = NewSolver(flyCfg);
                ColdSeed6Dof.BuildWithCoast(x0, xf, o.CoastSeedS, o.BurnSeedS, n, c, flyCfg, dyn, out double[] xs0, out double[] us0);
                fly.Initialize(x0, xf, xs0, us0, o.BurnSeedS, trustRegion: fly.TrustRegionMax, coastSigmaSeed: o.CoastSeedS);
                fly.SetCatchValues(values);
                pricing = new FlightPricing(flyCfg, x0[13], true);
                double[]? gs = null;
                bool through = false;
                for (int i = 0; i < 60; i++)
                {
                    pricing.Stage = Math.Min(i / 6, FlightPricing.Stages);
                    pricing.Apply(fly, n, c, fly.Sigma + fly.CoastSigma, fly.Sigma, fly.CoastSigma);
                    ScvxIteration it = fly.Iterate();
                    if (it.Accepted && pricing.Stage == FlightPricing.Stages && FlightGate(fly, x0[13], out gs, out _) <= 1.0 && it.Step < 10.0 * fly.StepTolerance)
                    {
                        through = true;
                        break;
                    }
                }
                if (!through && !(FlightGate(fly, x0[13], out gs, out _) <= 1.0))
                {
                    r.Steps.Add("the hand-over plan never came through the gate");
                    return r;
                }
                pricing.Stage = FlightPricing.Stages;
                flying = Publish(fly, now, gs!);
            }
            r.ColdOk = true;
            r.HandoverZ = x0[2];
            r.HandoverIgnitionZ = flying.X[c * NX + 2];
            r.HandoverBurnS = flying.Sigma;
            r.HandoverLeadS = flying.T + flying.Coast - now;
            r.HandoverT = now;
            r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                $"hand-over at {x0[2]:F0} m: ignition in {r.HandoverLeadS:F2} s at {flying.X[c * NX + 2]:F0} m, its tilt there {FlipTiltDeg(flying.X[(c * NX)..((c + 1) * NX)]):F1} deg, burn {flying.Sigma:F2} s, end {flying.EndMass - massFloor:+0;-0} kg over the floor"));

            // The craft's own air and bias: the plans' with what they do not know (TruthTowerMs2 more toward the tower, TruthUpMs2 more up).
            Dynamics6Dof.Params truth = FlipParams(trimY, open);
            truth.Gx -= o.TruthTowerMs2 * open[0];
            truth.Gy -= o.TruthTowerMs2 * open[1];
            truth.Gz += o.TruthUpMs2;
            var craft = new FlipCraft(truth, o);
            var traj = new List<(double T, double[] X)> { (now, (double[])x0.Clone()) };
            double[] state = (double[])x0.Clone();
            double earliestIgnitionAt = flying.T + flying.Coast, lockedAt = double.NaN, coastMaxBuilt = flyCfg.CoastSigmaMax;
            bool lit = false, stepped = false;
            double stepFailSpeed = double.NaN;
            int refusedRun = 0;
            double sumLit = 0.0;
            int nLit = 0;
            for (int cycle = 0; cycle < 600; cycle++)
            {
                double next = now + o.DtS;
                double planEnd = flying.T + flying.Coast + flying.Sigma;
                bool last = planEnd - next < 0.5 || state[2] - Zf < 0.3 || next > 60.0;
                double to = last ? Math.Max(planEnd, now + 0.01) : next;
                state = craft.Step(state, flying, now, to, n, c, traj);
                if (!lit && to >= flying.T + flying.Coast - 1e-9)
                {
                    lit = true;
                    r.IgnitionT = flying.T + flying.Coast;
                    // The craft where it lit.
                    double[] at = traj.MinBy(p => Math.Abs(p.T - r.IgnitionT)).X;
                    r.IgnitionZ = at[2];
                    r.IgnitionTiltDeg = FlipTiltDeg(at);
                }
                now = to;
                if (last)
                    break;

                double elapsed = now - flying.T;
                double coastNew = Math.Max(flying.Coast - elapsed, 0.0);
                double burnNew = flying.Sigma - Math.Max(elapsed - flying.Coast, 0.0);
                if (lit)
                    coastNew = 0.0;

                // THE NODE STEP once lit (SixDof.StepNodeGates for a catch: the same 25 nodes without the coast's): the plan from its burn on, shifted onto the craft,
                // judged at the warm gate; refused, again once the speed is a third down.
                double speed = Math.Sqrt(state[3] * state[3] + state[4] * state[4] + state[5] * state[5]);
                if (lit && !stepped && c > 0 && (!double.IsFinite(stepFailSpeed) || speed < 0.67 * stepFailSpeed))
                {
                    r.NodeStepTries++;
                    Scvx6DofConfig cfg0 = Build(state, 0, burnNew);
                    Scvx6DofSolver s0 = NewSolver(cfg0);
                    var xsN = new double[n * NX];
                    var usN = new double[flying.U.Length];
                    FlipResample(flying.X, flying.U, n, c, flying.Coast, flying.Sigma, elapsed, 0, 0.0, burnNew, xsN, usN);
                    ColdReferenceShift.Apply(xsN, n, burnNew, state, 0, 0.0, keepEnd: true);
                    s0.Initialize(state, xf, xsN, usN, burnNew);
                    s0.SetCatchValues(values);
                    var p0 = new FlightPricing(cfg0, x0[13], true) { Stage = pricing.Stage };
                    p0.Apply(s0, n, 0, burnNew, burnNew, 0.0);
                    s0.Solve(o.NodeStepIterations);
                    double g0 = FlightGate(s0, x0[13], out double[]? st0, out string w0);
                    if (g0 <= 1.0)
                    {
                        stepped = true;
                        r.NodeStep = string.Create(CultureInfo.InvariantCulture, $"stepped at {state[2]:F0} m (try {r.NodeStepTries})");
                        r.Steps.Add($"NODE STEP at {state[2]:F0} m: 25 -> 25 nodes, the coast's intervals dropped (gate {g0:F2}x)");
                        fly = s0;
                        flyCfg = cfg0;
                        pricing = p0;
                        c = 0;
                        flying = Publish(fly, now, st0!);
                        r.Plans++;
                        refusedRun = 0;
                        now += 0.0;
                        continue;
                    }
                    stepFailSpeed = speed;
                    r.NodeStep = string.Create(CultureInfo.InvariantCulture, $"FAILED x{r.NodeStepTries} (first at {r.IgnitionZ:F0} m: {w0}, {g0:F2}x)");
                    r.Steps.Add(string.Create(CultureInfo.InvariantCulture, $"NODE STEP at {state[2]:F0} m FAILED: {w0}, {g0:F2}x"));
                }

                var xs = new double[n * NX];
                var us = new double[flying.U.Length];
                Resample(flying.X, flying.U, n, c, flying.Coast, flying.Sigma, elapsed, coastNew, burnNew, xs, us);
                ColdReferenceShift.Apply(xs, n, burnNew, state, c, coastNew, keepEnd: true);
                // The ignition lock and NO LATER IGNITION (Ksa6DofGuidance.CoastNow).
                if (c > 0)
                {
                    if (lit)
                        flyCfg.CoastSigmaFixed = 0.0;
                    else
                    {
                        if (!double.IsFinite(lockedAt) && coastNew < 1.0)
                            lockedAt = now + coastNew;
                        if (double.IsFinite(lockedAt))
                        {
                            flyCfg.CoastSigmaFixed = Math.Max(lockedAt - now, 0.0);
                            coastNew = flyCfg.CoastSigmaFixed.Value;
                        }
                        else
                            flyCfg.CoastSigmaMax = Math.Max(Math.Min(coastMaxBuilt, earliestIgnitionAt + 0.2 - now), flyCfg.CoastSigmaMin + 1e-3);
                    }
                }
                bool ok = false;
                // THE WARM RESTART after RestartAfter refusals in a row (Ksa6DofGuidance's): the plan shifted onto the craft at the wide trust region, RestartIterations.
                if (refusedRun >= o.RestartAfter)
                {
                    r.Restarts++;
                    fly.Reseed(state, xs, us, burnNew, trustRegion: fly.TrustRegionMax, coastSigma: coastNew);
                    pricing.Apply(fly, n, c, burnNew + coastNew, burnNew, coastNew);
                    fly.Solve(o.RestartIterations);
                    ok = FlightGate(fly, x0[13], out double[]? stR, out _) <= 1.0;
                    if (ok)
                        flying = Publish(fly, now, stR!);
                    refusedRun = 0;
                }
                for (int attempt = 0; attempt < 2 && !ok; attempt++)
                {
                    if (attempt == 1 && refusedRun >= 2)
                        break;
                    fly.Reseed(state, xs, us, burnNew, trustRegion: attempt == 0 ? 0.05 : fly.TrustRegionMax, coastSigma: coastNew);
                    pricing.Apply(fly, n, c, burnNew + coastNew, burnNew, coastNew);
                    fly.Solve(attempt == 0 ? (refusedRun > 0 ? o.RecoverIterations : o.Iterations) : o.RetryIterations);
                    ok = FlightGate(fly, x0[13], out double[]? stF, out _) <= 1.0;
                    if (ok)
                    {
                        flying = Publish(fly, now, stF!);
                        if (!lit)
                            earliestIgnitionAt = Math.Min(earliestIgnitionAt, now + flying.Coast);
                    }
                }
                if (ok)
                {
                    r.Plans++;
                    refusedRun = 0;
                    (_, _, _, double ph) = fly.PhantomVelocity(flying.X);
                    if (!lit)
                        r.PhantomCoastWorst = Math.Max(r.PhantomCoastWorst, ph);
                    else
                    {
                        r.PhantomLitWorst = Math.Max(r.PhantomLitWorst, ph);
                        sumLit += ph;
                        nLit++;
                    }
                    if (lit && c > 0)
                    {
                        double jx = flying.X[c * NX + 3] - flying.X[3], jy = flying.X[c * NX + 4] - flying.X[4];
                        r.ZeroLengthJumpWorst = Math.Max(r.ZeroLengthJumpWorst, Math.Sqrt(jx * jx + jy * jy));
                    }
                }
                else
                {
                    r.Refused++;
                    refusedRun++;
                }
                if (_verbose && cycle % 3 == 0)
                    r.Steps.Add(string.Create(CultureInfo.InvariantCulture,
                        $"t {now,5:F2} z {state[2],6:F1} tilt {FlipTiltDeg(state),5:F1} r ({state[0]:+0.0;-0.0}, {state[1]:+0.0;-0.0}) v ({state[3]:+0.00;-0.00}, {state[4]:+0.00;-0.00}, {state[5]:+0.0;-0.0}) {(ok ? "published" : "REFUSED  ")} coast {flying.Coast:F2} burn {flying.Sigma:F2} lit at {flying.X[c * NX + 2]:F0} m, c {c}, phantom {fly.PhantomVelocity(flying.X).Horizontal:F2} m/s"));
            }
            r.PhantomLitMean = nLit > 0 ? sumLit / nLit : 0.0;

            // The flight read off the craft's path.
            double[]? prev = null;
            double vhMax = 0.0;
            foreach ((double t, double[] x) in traj)
            {
                double z = x[2];
                double tilt = FlipTiltDeg(x);
                if (double.IsFinite(r.IgnitionT) && t >= r.IgnitionT)
                {
                    vhMax = Math.Max(vhMax, Math.Sqrt(x[3] * x[3] + x[4] * x[4]));
                    // The flip done: the first height after the ignition with the hull under 10 deg.
                    if (double.IsNaN(r.FlipDoneZ) && tilt < 10.0)
                        r.FlipDoneZ = z;
                }
                if (prev != null && prev[2] >= 100.0 && z < 100.0)
                {
                    r.At100Off = Math.Sqrt(x[0] * x[0] + x[1] * x[1]);
                    r.At100Vh = Math.Sqrt(x[3] * x[3] + x[4] * x[4]);
                }
                (double ey, double ez, double dz) = FlipPins(x, open);
                if (prev != null && double.IsNaN(r.TrackEy) && FlipPins(prev, open).Dz >= FlipPinDzTrack && dz < FlipPinDzTrack)
                {
                    r.TrackEy = ey;
                    r.TrackEz = ez;
                    r.TrackVz = x[5];
                    r.TrackT = t;
                }
                if (dz < 2.0)
                    r.LowEyWorst = Math.Max(double.IsNaN(r.LowEyWorst) ? 0.0 : r.LowEyWorst, Math.Abs(ey));
                prev = x;
            }
            // Under 10 and 5 deg for good: the highest point from which the hull stays under it.
            for (int i = traj.Count - 1; i >= 0; i--)
            {
                double tilt = FlipTiltDeg(traj[i].X);
                if (tilt >= 10.0) break;
                r.Under10Z = traj[i].X[2];
            }
            for (int i = traj.Count - 1; i >= 0; i--)
            {
                double tilt = FlipTiltDeg(traj[i].X);
                if (tilt >= 5.0) break;
                r.Under5Z = traj[i].X[2];
            }
            r.ThrowMs = vhMax;
            double[] end = traj[^1].X;
            (r.EndEy, r.EndEz, _) = FlipPins(end, open);
            r.EndZ = end[2] - Zf;
            r.EndVz = end[5];
            r.EndMassOver = end[13] - massFloor;
            return r;
        }
        finally
        {
            RcsPitchNm = savedRcs;
            foreach (Scvx6DofSolver s in solvers)
                s.Dispose();
        }
    }

    private static void PrintFlip(FlipRun r)
    {
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  {r.Label}"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     hand-over at {r.HandoverZ:F0} m, its plan lit {r.HandoverLeadS:F1} s on at {r.HandoverIgnitionZ:F0} m on {r.HandoverBurnS:F1} s; the craft lit at {r.IgnitionZ:F0} m at {r.IgnitionTiltDeg:F1} deg ({r.IgnitionT - r.HandoverT:F2} s after the hand-over), the flip done (under 10 deg) at {r.FlipDoneZ:F0} m, under 10 deg for good from {r.Under10Z:F0} m, under 5 from {r.Under5Z:F0} m; sideways up to {r.ThrowMs:F1} m/s lit; at 100 m {r.At100Off:F1} m off at {r.At100Vh:F1} m/s"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     {r.Plans} plans, {r.Refused} refused, {r.Restarts} restarts; phantom (summed horizontal) worst {r.PhantomCoastWorst:F2} m/s in the coast, {r.PhantomLitWorst:F2} lit (mean {r.PhantomLitMean:F2}), zero-length jump up to {r.ZeroLengthJumpWorst:F2} m/s; node step {r.NodeStep}"));
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"     pins at dz {FlipPinDzTrack:F0}: Ey {r.TrackEy:+0.00;-0.00} Ez {r.TrackEz:+0.00;-0.00} m, vz {r.TrackVz:F2} m/s; |Ey| below dz 2 up to {r.LowEyWorst:F2} m; end {r.EndZ:F2} m above the plan's end at {r.EndVz:F2} m/s, pins Ey {r.EndEy:+0.00;-0.00} Ez {r.EndEz:+0.00;-0.00} m, {r.EndMassOver:+0;-0} kg over the mass floor"));
        if (_verbose)
            foreach (string s in r.Steps)
                Console.WriteLine("        " + s);
    }

    /// <summary>On the axis at the tower's TRACK: the pins within 1 m along and across the arms at pin dz 6, at 5 m/s or less there, over the mass floor.</summary>
    private static bool FlipCaught(FlipRun r)
        => double.IsFinite(r.TrackEy) && Math.Abs(r.TrackEy) <= 1.0 && Math.Abs(r.TrackEz) <= 1.0 && Math.Abs(r.TrackVz) <= 5.0 && r.EndMassOver > 0.0;

    internal static int Flip(bool verbose)
    {
        _verbose = verbose;
        KsaStarshipCatchFixture.Loaded file = KsaStarshipCatchFixture.Load();
        KsaStarshipCatchFixture.Placed placed = KsaStarshipCatchFixture.Place(file);
        CatchCorridorSpec spec = placed.Spec;
        Console.WriteLine("CATCH FLIP: the 2026-11-29 trim build's catch from its hand-over to the arms, the craft turning on the torque its thrusters deliver");
        string[] argv = Environment.GetCommandLineArgs();
        FlipOptions FromArgs(FlipOptions o)
        {
            o.PlanRcsNm = Arg("--plan-rcs", o.PlanRcsNm);
            o.TruthL1Nm = Arg("--truth-l1", o.TruthL1Nm);
            o.NodeStepIterations = (int)Arg("--node-step-its", o.NodeStepIterations);
            o.Iterations = (int)Arg("--fly-its", o.Iterations);
            o.CoastSeedS = Arg("--coast-seed", o.CoastSeedS);
            o.BurnSeedS = Arg("--burn-seed", o.BurnSeedS);
            if (argv.Contains("--from-d305")) o.Start = FlipStartD305;
            o.StartAltM = Arg("--start-alt", o.StartAltM);
            o.LeadS = Arg("--lead", o.LeadS);
            o.TruthTowerMs2 = Arg("--truth-tower", o.TruthTowerMs2);
            o.TruthUpMs2 = Arg("--truth-up", o.TruthUpMs2);
            o.StandbyFromM = Arg("--standby-from", o.StandbyFromM);
            if (double.IsFinite(o.LeadS) && !argv.Contains("--from-trim")) o.Start = FlipStartD305;
            if (argv.Contains("--no-feedback")) o.Feedback = false;
            return o;
        }
        if (argv.Contains("--flip-one"))
        {
            FlipRun one = FlipFly(FromArgs(new FlipOptions { Label = "command line" }), spec, placed.Open);
            PrintFlip(one);
            return 0;
        }
        bool ok = true;
        bool Hold(bool pass, string what)
        {
            Console.WriteLine($"     {(pass ? "PASS" : "FAIL")} {what}");
            ok &= pass;
            return pass;
        }
        static bool Thrown(FlipRun r) => !FlipCaught(r) && r.IgnitionZ < 320.0 && r.At100Off > 10.0 && r.FlipDoneZ < 110.0;

        Console.WriteLine();
        Console.WriteLine("  1. the flights' own hand-overs, the plan cold from the craft there");
        FlipRun f92 = FlipFly(new FlipOptions { Label = "f92f3d55 p5 05:43 (521 m, ignition 5 s on)", Start = FlipStartTrim }, spec, placed.Open);
        PrintFlip(f92);
        Hold(Thrown(f92), "REPRODUCED: lit under 320 m, the flip done under 110 m and thrown past the axis (over 10 m off at 100 m), not on it at TRACK, as the flights were");
        FlipRun d305 = FlipFly(new FlipOptions { Label = "d305b9f4 p5 03:36 (795 m, ignition 9.7 s on)", Start = FlipStartD305, CoastSeedS = 9.7, BurnSeedS = 14.4 }, spec, placed.Open);
        PrintFlip(d305);
        Hold(FlipCaught(d305), "REPRODUCED: on the axis at TRACK, as d305b9f4's flights were (within 3.4 m)");

        Console.WriteLine();
        Console.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"  2. the standby along the flights' fall from {new FlipOptions().StandbyFromM:F0} m, handed over by the rule: THREE-DOF TAKEOVER BEFORE IGNITION's 5 s (OLD), and a catch's {CatchApproachRules.HandoverLeadS(5.0, true):F0} s (NEW)"));
        FlipRun old = FlipFly(new FlipOptions { Label = "OLD: 5 s before the ignition", Start = FlipStartD305, LeadS = CatchApproachRules.HandoverLeadS(5.0, false) }, spec, placed.Open);
        PrintFlip(old);
        Hold(Thrown(old) && old.HandoverZ < 600.0, "REPRODUCED: handed over under 600 m (the flights: 520 m), lit under 320 m, the flip done under 110 m and thrown past the axis");
        double lead = CatchApproachRules.HandoverLeadS(5.0, true);
        FlipRun neu = FlipFly(new FlipOptions { Label = string.Create(CultureInfo.InvariantCulture, $"NEW: {lead:F0} s before the ignition"), Start = FlipStartD305, LeadS = lead }, spec, placed.Open);
        PrintFlip(neu);
        Hold(FlipCaught(neu) && neu.FlipDoneZ >= 120.0 && neu.Refused == 0,
             "the pins within 1 m of the axis at TRACK at 5 m/s or less, over the mass floor, the flip done (under 10 deg) at 120 m or higher, no plan refused");

        Console.WriteLine();
        Console.WriteLine("  3. NEW against what the plans do not know (held unless REPORTED)");
        (string Name, Action<FlipOptions> Set, bool Held)[] cases =
        [
            ("the thrusters 300 kN m jointly", o => o.TruthL1Nm = 3.0e5, true),
            ("the plans' RCS box 390 kN m (the flights' own)", o => o.PlanRcsNm = 3.9e5, true),
            ("0.3 m/s^2 more down than the plans' bias", o => o.TruthUpMs2 = -0.3, true),
            ("the standby from 1400 m", o => o.StandbyFromM = 1400.0, true),
            ("REPORTED: the thrusters 250 kN m jointly", o => o.TruthL1Nm = 2.5e5, false),
            ("REPORTED: 0.3 m/s^2 more up than the plans' bias", o => o.TruthUpMs2 = 0.3, false),
            ("REPORTED: the standby from 2600 m", o => o.StandbyFromM = 2600.0, false),
            ("REPORTED: 0.15 m/s^2 more toward the tower", o => o.TruthTowerMs2 = 0.15, false),
            ("REPORTED: 0.15 m/s^2 less toward the tower", o => o.TruthTowerMs2 = -0.15, false),
            ("REPORTED: the lead 1 s shorter", o => o.LeadS = lead - 1.0, false),
            ("REPORTED: the lead 1 s longer", o => o.LeadS = lead + 1.0, false),
        ];
        foreach ((string name, Action<FlipOptions> set, bool held) in cases)
        {
            var o = new FlipOptions { Label = "NEW, " + name, Start = FlipStartD305, LeadS = lead };
            set(o);
            FlipRun r = FlipFly(o, spec, placed.Open);
            PrintFlip(r);
            if (held)
                Hold(FlipCaught(r), "on the axis at TRACK");
            else
                Console.WriteLine($"     {(FlipCaught(r) ? "on" : "NOT on")} the axis at TRACK");
        }
        Console.WriteLine();
        Console.WriteLine(ok ? "PASS - the catch's flip: the flights' throw-off reproduced, and the catch's hand-over lead holds the axis" : "FAIL - see above");
        return ok ? 0 : 1;
    }
}
